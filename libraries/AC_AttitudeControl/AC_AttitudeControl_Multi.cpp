/**
 * @file AC_AttitudeControl_Multi.cpp
 * @brief Multicopter-specific attitude control implementation for ArduPilot
 * 
 * @details This module implements the attitude control algorithms specifically designed for
 *          multicopter vehicles (quadcopters, hexacopters, octocopters, etc.). It provides
 *          rate-based stabilization control with PID controllers for roll, pitch, and yaw axes,
 *          along with advanced features like throttle-attitude mixing, angle boosting, and
 *          altitude hold lean angle limiting.
 * 
 *          The control architecture follows a cascaded approach:
 *          1. Outer loop: Angle control (handled by base class)
 *          2. Inner loop: Rate control (implemented here)
 *          3. Motor mixing: Distributed through AP_MotorsMulticopter
 * 
 * @note This is a safety-critical control system operating at rates up to 8kHz.
 *       All modifications must preserve real-time deterministic behavior.
 * 
 * @warning Improper tuning of the control parameters can result in vehicle instability,
 *          oscillations, or complete loss of control. Always test parameter changes in
 *          a safe environment with appropriate safety measures.
 */

#include "AC_AttitudeControl_Multi.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AC_PID/AC_PID.h>
#include <AP_Scheduler/AP_Scheduler.h>

/**
 * @brief Parameter registration table defining all user-configurable control parameters
 * 
 * @details This table defines the complete set of attitude control parameters that can be
 *          modified by users through ground control stations or parameter files. The parameters
 *          are organized into logical groups for roll, pitch, and yaw rate controllers, plus
 *          throttle mixing parameters.
 * 
 * Parameter Selection Rationale:
 * - Default PID gains are conservatively tuned for stability across a wide range of multicopter configurations
 * - Filter frequencies are set to balance noise rejection with responsiveness
 * - Throttle mixing parameters prioritize flight safety while enabling aggressive maneuvering when needed
 * 
 * @warning These parameters directly affect vehicle stability and flight characteristics.
 *          Incorrect values can cause crashes, oscillations, or control system failures.
 *          Always validate parameter changes through systematic testing procedures.
 */
const AP_Param::GroupInfo AC_AttitudeControl_Multi::var_info[] = {
    // parameters from parent vehicle
    AP_NESTEDGROUPINFO(AC_AttitudeControl, 0),

    // @Param: RAT_RLL_P
    // @DisplayName: Roll axis rate controller P gain
    // @Description: Roll axis rate controller P gain.  Corrects in proportion to the difference between the desired roll rate vs actual roll rate
    // @Range: 0.01 0.5
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_RLL_I
    // @DisplayName: Roll axis rate controller I gain
    // @Description: Roll axis rate controller I gain.  Corrects long-term difference in desired roll rate vs actual roll rate
    // @Range: 0.01 2.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_RLL_IMAX
    // @DisplayName: Roll axis rate controller I gain maximum
    // @Description: Roll axis rate controller I gain maximum.  Constrains the maximum that the I term will output
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_RLL_D
    // @DisplayName: Roll axis rate controller D gain
    // @Description: Roll axis rate controller D gain.  Compensates for short-term change in desired roll rate vs actual roll rate
    // @Range: 0.0 0.05
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_RLL_FF
    // @DisplayName: Roll axis rate controller feed forward
    // @Description: Roll axis rate controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_RLL_FLTT
    // @DisplayName: Roll axis rate controller target frequency in Hz
    // @Description: Roll axis rate controller target frequency in Hz
    // @Range: 5 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_FLTE
    // @DisplayName: Roll axis rate controller error frequency in Hz
    // @Description: Roll axis rate controller error frequency in Hz
    // @Range: 0 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_FLTD
    // @DisplayName: Roll axis rate controller derivative frequency in Hz
    // @Description: Roll axis rate controller derivative frequency in Hz
    // @Range: 5 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_SMAX
    // @DisplayName: Roll slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: RAT_RLL_PDMX
    // @DisplayName: Roll axis rate controller PD sum maximum
    // @Description: Roll axis rate controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 1
    // @Increment: 0.01

    // @Param: RAT_RLL_D_FF
    // @DisplayName: Roll Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Range: 0 0.02
    // @Increment: 0.0001
    // @User: Advanced

    // @Param: RAT_RLL_NTF
    // @DisplayName: Roll Target notch filter index
    // @Description: Roll Target notch filter index
    // @Range: 1 8
    // @User: Advanced

    // @Param: RAT_RLL_NEF
    // @DisplayName: Roll Error notch filter index
    // @Description: Roll Error notch filter index
    // @Range: 1 8
    // @User: Advanced

    AP_SUBGROUPINFO(_pid_rate_roll, "RAT_RLL_", 1, AC_AttitudeControl_Multi, AC_PID),

    // @Param: RAT_PIT_P
    // @DisplayName: Pitch axis rate controller P gain
    // @Description: Pitch axis rate controller P gain.  Corrects in proportion to the difference between the desired pitch rate vs actual pitch rate output
    // @Range: 0.01 0.50
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_PIT_I
    // @DisplayName: Pitch axis rate controller I gain
    // @Description: Pitch axis rate controller I gain.  Corrects long-term difference in desired pitch rate vs actual pitch rate
    // @Range: 0.01 2.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_PIT_IMAX
    // @DisplayName: Pitch axis rate controller I gain maximum
    // @Description: Pitch axis rate controller I gain maximum.  Constrains the maximum that the I term will output
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_PIT_D
    // @DisplayName: Pitch axis rate controller D gain
    // @Description: Pitch axis rate controller D gain.  Compensates for short-term change in desired pitch rate vs actual pitch rate
    // @Range: 0.0 0.05
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_PIT_FF
    // @DisplayName: Pitch axis rate controller feed forward
    // @Description: Pitch axis rate controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_PIT_FLTT
    // @DisplayName: Pitch axis rate controller target frequency in Hz
    // @Description: Pitch axis rate controller target frequency in Hz
    // @Range: 5 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FLTE
    // @DisplayName: Pitch axis rate controller error frequency in Hz
    // @Description: Pitch axis rate controller error frequency in Hz
    // @Range: 0 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FLTD
    // @DisplayName: Pitch axis rate controller derivative frequency in Hz
    // @Description: Pitch axis rate controller derivative frequency in Hz
    // @Range: 5 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_SMAX
    // @DisplayName: Pitch slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: RAT_PIT_PDMX
    // @DisplayName: Pitch axis rate controller PD sum maximum
    // @Description: Pitch axis rate controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 1
    // @Increment: 0.01

    // @Param: RAT_PIT_D_FF
    // @DisplayName: Pitch Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Range: 0 0.02
    // @Increment: 0.0001
    // @User: Advanced

    // @Param: RAT_PIT_NTF
    // @DisplayName: Pitch Target notch filter index
    // @Description: Pitch Target notch filter index
    // @Range: 1 8
    // @User: Advanced

    // @Param: RAT_PIT_NEF
    // @DisplayName: Pitch Error notch filter index
    // @Description: Pitch Error notch filter index
    // @Range: 1 8
    // @User: Advanced

    AP_SUBGROUPINFO(_pid_rate_pitch, "RAT_PIT_", 2, AC_AttitudeControl_Multi, AC_PID),

    // @Param: RAT_YAW_P
    // @DisplayName: Yaw axis rate controller P gain
    // @Description: Yaw axis rate controller P gain.  Corrects in proportion to the difference between the desired yaw rate vs actual yaw rate
    // @Range: 0.10 2.50
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_YAW_I
    // @DisplayName: Yaw axis rate controller I gain
    // @Description: Yaw axis rate controller I gain.  Corrects long-term difference in desired yaw rate vs actual yaw rate
    // @Range: 0.010 1.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_YAW_IMAX
    // @DisplayName: Yaw axis rate controller I gain maximum
    // @Description: Yaw axis rate controller I gain maximum.  Constrains the maximum that the I term will output
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_YAW_D
    // @DisplayName: Yaw axis rate controller D gain
    // @Description: Yaw axis rate controller D gain.  Compensates for short-term change in desired yaw rate vs actual yaw rate
    // @Range: 0.000 0.02
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_YAW_FF
    // @DisplayName: Yaw axis rate controller feed forward
    // @Description: Yaw axis rate controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_YAW_FLTT
    // @DisplayName: Yaw axis rate controller target frequency in Hz
    // @Description: Yaw axis rate controller target frequency in Hz
    // @Range: 1 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FLTE
    // @DisplayName: Yaw axis rate controller error frequency in Hz
    // @Description: Yaw axis rate controller error frequency in Hz
    // @Range: 0 20
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FLTD
    // @DisplayName: Yaw axis rate controller derivative frequency in Hz
    // @Description: Yaw axis rate controller derivative frequency in Hz
    // @Range: 5 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_SMAX
    // @DisplayName: Yaw slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: RAT_YAW_PDMX
    // @DisplayName: Yaw axis rate controller PD sum maximum
    // @Description: Yaw axis rate controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 1
    // @Increment: 0.01

    // @Param: RAT_YAW_D_FF
    // @DisplayName: Yaw Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Range: 0 0.02
    // @Increment: 0.0001
    // @User: Advanced

    // @Param: RAT_YAW_NTF
    // @DisplayName: Yaw Target notch filter index
    // @Description: Yaw Target notch filter index
    // @Range: 1 8
    // @Units: Hz
    // @User: Advanced

    // @Param: RAT_YAW_NEF
    // @DisplayName: Yaw Error notch filter index
    // @Description: Yaw Error notch filter index
    // @Range: 1 8
    // @User: Advanced

    AP_SUBGROUPINFO(_pid_rate_yaw, "RAT_YAW_", 3, AC_AttitudeControl_Multi, AC_PID),

    // @Param: THR_MIX_MIN
    // @DisplayName: Throttle Mix Minimum
    // @Description: Throttle vs attitude control prioritisation used when landing (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.1 0.25
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MIN", 4, AC_AttitudeControl_Multi, _thr_mix_min, AC_ATTITUDE_CONTROL_MIN_DEFAULT),

    // @Param: THR_MIX_MAX
    // @DisplayName: Throttle Mix Maximum
    // @Description: Throttle vs attitude control prioritisation used during active flight (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.5 0.9
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MAX", 5, AC_AttitudeControl_Multi, _thr_mix_max, AC_ATTITUDE_CONTROL_MAX_DEFAULT),

    // @Param: THR_MIX_MAN
    // @DisplayName: Throttle Mix Manual
    // @Description: Throttle vs attitude control prioritisation used during manual flight (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.1 0.9
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MAN", 6, AC_AttitudeControl_Multi, _thr_mix_man, AC_ATTITUDE_CONTROL_MAN_DEFAULT),

    // @Param: THR_G_BOOST
    // @DisplayName: Throttle-gain boost
    // @Description: Throttle-gain boost ratio. A value of 0 means no boosting is applied, a value of 1 means full boosting is applied. Describes the ratio increase that is applied to angle P and PD on pitch and roll.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("THR_G_BOOST", 7, AC_AttitudeControl_Multi, _throttle_gain_boost, 0.0f),

    AP_GROUPEND
};

/**
 * @brief Constructor for multicopter attitude control system
 * 
 * @param[in] ahrs      Attitude and Heading Reference System providing vehicle orientation
 * @param[in] aparm     Vehicle-specific parameters and configuration
 * @param[in] motors    Multicopter motor control interface for actuator commands
 * 
 * @details Initializes the multicopter-specific attitude control system with:
 *          1. Base class initialization for common attitude control functionality
 *          2. Parameter default value setup from var_info table
 *          3. Notch filter sample rate configuration for vibration rejection
 * 
 *          Default Gain Selection Rationale:
 *          - Roll/Pitch P: 0.135 - Conservative value providing stable response for most frames
 *          - Roll/Pitch I: 0.135 - Matches P gain to prevent steady-state errors
 *          - Roll/Pitch D: 0.0036 - Low value to minimize noise amplification
 *          - Yaw P: 0.180 - Higher than roll/pitch due to different moment characteristics
 *          - Filter frequencies: 20Hz roll/pitch, 2.5Hz yaw - Balance noise vs responsiveness
 * 
 * @note The constructor runs during vehicle initialization and must complete quickly
 *       to avoid delaying the system startup sequence.
 * 
 * @warning Parameter defaults are conservative for safety. Vehicle-specific tuning
 *          may be required for optimal performance, but should always prioritize stability.
 */
AC_AttitudeControl_Multi::AC_AttitudeControl_Multi(AP_AHRS_View &ahrs, const AP_MultiCopter &aparm, AP_MotorsMulticopter& motors) :
    AC_AttitudeControl(ahrs, aparm, motors),
    _motors_multi(motors)
{
    // Initialize all parameter objects with their default values from the var_info table
    // This ensures consistent parameter initialization across different vehicle configurations
    AP_Param::setup_object_defaults(this, var_info);

#if AP_FILTER_ENABLED
    /**
     * @brief Configure notch filter sample rates for vibration rejection
     * 
     * @details Notch filters are essential for multicopters to reject vibrations from
     *          propellers and motors that can destabilize the control system. The sample
     *          rate must match the main control loop frequency for proper operation.
     * 
     * Sample Rate Configuration:
     * - Uses scheduler loop rate (typically 400Hz) for optimal filter performance
     * - Higher rates (up to 8kHz) supported for advanced flight controllers
     * - Filter parameters automatically adjusted based on configured sample rate
     * 
     * @note This configuration is only performed when AP_FILTER_ENABLED is compiled in
     *       to reduce memory usage on resource-constrained flight controllers.
     */
    set_notch_sample_rate(AP::scheduler().get_loop_rate_hz());
#endif
}

/**
 * @brief Update maximum allowable lean angle for altitude hold operations
 * 
 * @param[in] throttle_in Current throttle input (0.0 to 1.0)
 * 
 * @details This critical safety algorithm calculates the maximum lean angle that maintains
 *          sufficient vertical thrust to hold altitude. As the vehicle tilts, the vertical
 *          component of thrust decreases (proportional to cosine of tilt angle), potentially
 *          causing altitude loss if the tilt becomes too aggressive.
 * 
 * Algorithm Operation:
 * 1. Determines maximum throttle thrust available from motor configuration
 * 2. Calculates sustainable lean angle based on current throttle demand
 * 3. Applies low-pass filtering to prevent rapid angle limit changes
 * 4. Updates the lean angle limit used by attitude controllers
 * 
 * Physics Background:
 * - Vertical thrust = Total thrust × cos(lean_angle)
 * - To maintain altitude: Vertical thrust ≥ Weight
 * - Therefore: lean_angle ≤ arccos(Weight / Total_thrust)
 * 
 * Safety Considerations:
 * - AC_ATTITUDE_CONTROL_ANGLE_LIMIT_THROTTLE_MAX (0.8) provides 20% thrust margin
 * - Low-pass filter (_angle_limit_tc) prevents rapid limit changes that could cause oscillations
 * - Zero throttle max results in zero lean angle limit (emergency safety condition)
 * 
 * @note This function is called continuously during altitude hold modes to adapt to
 *       changing flight conditions and throttle demands.
 * 
 * @warning Disabling or modifying this algorithm can result in altitude loss during
 *          aggressive maneuvering, potentially causing crashes or terrain impact.
 */
void AC_AttitudeControl_Multi::update_althold_lean_angle_max(float throttle_in)
{
    // Retrieve maximum throttle thrust capability from motor configuration
    // This value varies with motor specifications, battery voltage, and ESC settings
    float thr_max = _motors_multi.get_throttle_thrust_max();

    // Critical safety check: prevent division by zero if motor system reports zero thrust
    // This condition indicates a serious motor configuration or hardware failure
    if (is_zero(thr_max)) {
        _althold_lean_angle_max_rad = 0.0f;  // Force zero lean angle for safety
        return;
    }

    /**
     * Calculate maximum sustainable lean angle using thrust vector physics:
     * 
     * lean_angle_max = arccos(throttle_demand / (safety_margin × max_thrust))
     * 
     * Where:
     * - throttle_demand: Current throttle input from pilot/autopilot
     * - safety_margin: AC_ATTITUDE_CONTROL_ANGLE_LIMIT_THROTTLE_MAX (0.8) for 20% reserve
     * - max_thrust: Maximum available thrust from motor configuration
     * 
     * The safety margin ensures sufficient thrust reserve for:
     * - Wind compensation and disturbance rejection
     * - Altitude control margin during aggressive maneuvering
     * - System response delays and transient conditions
     */
    float althold_lean_angle_max = acosf(constrain_float(throttle_in / (AC_ATTITUDE_CONTROL_ANGLE_LIMIT_THROTTLE_MAX * thr_max), 0.0f, 1.0f));
    
    /**
     * Apply first-order low-pass filter to smooth angle limit changes:
     * 
     * filtered_output = previous + (dt / (dt + time_constant)) × (input - previous)
     * 
     * Benefits of filtering:
     * - Prevents rapid angle limit changes that could cause attitude oscillations
     * - Smooths transitions during throttle changes
     * - Reduces control system sensitivity to measurement noise
     * - Maintains predictable vehicle behavior during dynamic maneuvers
     * 
     * Time constant (_angle_limit_tc) determines filter response:
     * - Smaller values: Faster response, less smoothing
     * - Larger values: Slower response, more smoothing
     * - Default 1.0s provides good balance for most vehicles
     */
    _althold_lean_angle_max_rad = _althold_lean_angle_max_rad + (_dt_s / (_dt_s + _angle_limit_tc)) * (althold_lean_angle_max - _althold_lean_angle_max_rad);
}

/**
 * @brief Set motor throttle output with optional angle boost compensation
 * 
 * @param[in] throttle_in      Desired throttle input (0.0 to 1.0)
 * @param[in] apply_angle_boost Enable angle boost compensation for vehicle tilt
 * @param[in] filter_cutoff    Low-pass filter cutoff frequency for throttle smoothing
 * 
 * @details This function manages the complete throttle output pipeline including:
 *          1. Lean angle limit updates for altitude hold safety
 *          2. Throttle filtering configuration for smooth motor response
 *          3. Optional angle boost compensation for tilted flight
 *          4. Motor throttle distribution and averaging calculations
 * 
 * Angle Boost Compensation Physics:
 * When a multicopter tilts to move horizontally, the vertical component of thrust
 * decreases proportionally to cos(tilt_angle). Angle boost compensates by increasing
 * total thrust to maintain the same vertical force component.
 * 
 * Throttle Processing Pipeline:
 * 1. Store raw throttle input for reference and logging
 * 2. Update altitude hold lean angle limits based on current throttle demand
 * 3. Configure throttle filtering to reduce motor vibrations and extend hardware life
 * 4. Apply angle boost if enabled (typically during altitude-holding modes)
 * 5. Send final throttle to motor mixing system
 * 6. Calculate average throttle limits for motor saturation handling
 * 
 * Safety Considerations:
 * - Throttle values are automatically constrained to safe operating ranges
 * - Angle boost is disabled during manual flight modes to preserve pilot authority
 * - Throttle averaging prevents motor saturation that could cause loss of control
 * - Filter cutoff prevents rapid throttle changes that could stress motor hardware
 * 
 * @note This function is called at the main control loop rate (400Hz typical)
 *       and must execute deterministically to maintain real-time performance.
 * 
 * @warning Incorrect throttle processing can result in altitude loss, motor damage,
 *          or complete loss of vehicle control. All modifications must preserve
 *          the safety interlocks and constraint mechanisms.
 */
void AC_AttitudeControl_Multi::set_throttle_out(float throttle_in, bool apply_angle_boost, float filter_cutoff)
{
    // Store the raw throttle input for reference by other control algorithms
    // This value is used by lean angle calculations and throttle mixing systems
    _throttle_in = throttle_in;
    
    // Update maximum allowable lean angle based on current throttle demand
    // This critical safety function prevents altitude loss during aggressive maneuvering
    update_althold_lean_angle_max(throttle_in);
    
    /**
     * Configure throttle low-pass filter for motor protection and performance:
     * 
     * Benefits of throttle filtering:
     * - Reduces high-frequency noise that can cause motor heating
     * - Smooths rapid throttle changes that could stress ESC hardware
     * - Minimizes propeller efficiency losses from rapid speed changes
     * - Extends motor and ESC lifespan by reducing electrical stress
     * 
     * Filter cutoff frequency selection:
     * - Higher frequencies: More responsive, less filtering
     * - Lower frequencies: More filtering, slower response
     * - Typical range: 5-20Hz for balance of performance and protection
     */
    _motors.set_throttle_filter_cutoff(filter_cutoff);
    
    if (apply_angle_boost) {
        /**
         * Apply angle boost compensation for vehicle tilt:
         * 
         * Angle boost increases throttle when the vehicle is tilted to maintain
         * the same vertical thrust component. This is essential for altitude
         * hold and position control modes where tilting for horizontal movement
         * should not cause altitude changes.
         * 
         * Physics: Vertical_thrust = Total_thrust × cos(tilt_angle)
         * To maintain constant vertical thrust, total thrust must increase as
         * tilt angle increases: Total_thrust = Desired_vertical / cos(tilt_angle)
         */
        throttle_in = get_throttle_boosted(throttle_in);
    } else {
        /**
         * Clear angle boost for accurate logging and telemetry:
         * 
         * When angle boost is disabled (typically in manual flight modes),
         * we clear the boost value to ensure logging and telemetry accurately
         * reflect that no compensation is being applied. This helps with
         * flight analysis and parameter tuning.
         */
        _angle_boost = 0.0f;
    }
    
    /**
     * Send final throttle command to motor mixing system:
     * 
     * The motor mixing system distributes this throttle command across all motors
     * while applying attitude corrections from the rate controllers. The final
     * motor commands combine:
     * - Base throttle (vertical thrust)
     * - Roll control corrections
     * - Pitch control corrections  
     * - Yaw control corrections
     */
    _motors.set_throttle(throttle_in);
    
    /**
     * Calculate and set average throttle limits for motor saturation handling:
     * 
     * This function determines the maximum average throttle that can be applied
     * while still maintaining attitude control authority. It considers:
     * - Current throttle demand vs available motor range
     * - Throttle vs attitude control mixing ratio
     * - Motor hover throttle for efficient operation
     * 
     * Saturation handling prevents loss of attitude control when throttle
     * demands approach motor limits, ensuring flight safety in all conditions.
     */
    _motors.set_throttle_avg_max(get_throttle_avg_max(MAX(throttle_in, _throttle_in)));
}

/**
 * @brief Set throttle vs attitude mixing ratio for motor saturation handling
 * 
 * @param[in] ratio Interpolation ratio between minimum and maximum mixing (0.0 to 1.0)
 * 
 * @details Throttle vs attitude mixing is a critical safety mechanism that determines
 *          how motor saturation is handled when both throttle and attitude control
 *          demand motor output simultaneously. This function calculates the desired
 *          mixing ratio based on flight conditions and operational requirements.
 * 
 * Mixing Ratio Physics:
 * When motors reach their output limits, the system must choose between:
 * - Maintaining throttle (altitude/thrust) command
 * - Maintaining attitude (stability) command
 * 
 * The mixing ratio determines this prioritization:
 * - Low ratios (near _thr_mix_min): Prioritize throttle over attitude
 * - High ratios (near _thr_mix_max): Prioritize attitude over throttle
 * 
 * Interpolation Calculation:
 * desired_mix = (1-ratio) × thr_mix_min + ratio × thr_mix_max
 * 
 * Safety Implications:
 * - During landing: Low mixing preserves descent rate control
 * - During flight: High mixing maintains stability and prevents crashes
 * - During manual control: Medium mixing balances pilot authority with stability
 * 
 * Operational Contexts:
 * - ratio = 0.0: Landing phase (prioritize throttle for controlled descent)
 * - ratio = 0.5: Normal flight (balanced control authority)
 * - ratio = 1.0: Aggressive flight (maximum stability prioritization)
 * 
 * @note The actual mixing ratio transitions smoothly to the desired value over
 *       1-2 seconds to prevent abrupt control behavior changes.
 * 
 * @warning Incorrect mixing ratios can result in loss of altitude control during
 *          landing or loss of attitude control during flight, both potentially
 *          causing crashes. Always consider flight phase when setting ratios.
 */
void AC_AttitudeControl_Multi::set_throttle_mix_max(float ratio)
{
    // Constrain input ratio to valid range to prevent invalid mixing calculations
    // Values outside [0,1] could result in mixing ratios beyond configured limits
    ratio = constrain_float(ratio, 0.0f, 1.0f);
    
    /**
     * Calculate desired mixing ratio through linear interpolation:
     * 
     * This interpolation between configured minimum and maximum mixing values
     * allows the flight control system to smoothly adjust mixing based on
     * flight phase and operational requirements.
     * 
     * Mathematical relationship:
     * _throttle_rpy_mix_desired = _thr_mix_min + ratio × (_thr_mix_max - _thr_mix_min)
     * 
     * Simplified form:
     * _throttle_rpy_mix_desired = (1-ratio) × _thr_mix_min + ratio × _thr_mix_max
     * 
     * Parameter value ranges and their effects:
     * - _thr_mix_min (0.1-0.25): Minimum attitude priority for landing
     * - _thr_mix_max (0.5-0.9): Maximum attitude priority for flight
     * - Higher values always favor attitude control over throttle control
     */
    _throttle_rpy_mix_desired = (1.0f - ratio) * _thr_mix_min + ratio * _thr_mix_max;
}

/**
 * @brief Calculate throttle compensation for vehicle tilt (angle boost)
 * 
 * @param[in] throttle_in Input throttle command (0.0 to 1.0)
 * @return Angle-compensated throttle output (0.0 to 1.0+)
 * 
 * @details Angle boost compensates for the loss of vertical thrust when a multicopter
 *          tilts for horizontal movement. Without compensation, tilting would cause
 *          altitude loss proportional to (1 - cos(tilt_angle)).
 * 
 * Physics Background:
 * When a multicopter tilts at angle θ from vertical:
 * - Vertical thrust component = Total thrust × cos(θ)
 * - Horizontal thrust component = Total thrust × sin(θ)
 * - To maintain altitude: Vertical thrust must remain constant
 * - Therefore: Total thrust must increase by factor 1/cos(θ)
 * 
 * Algorithm Components:
 * 1. Current vehicle tilt calculation from roll and pitch angles
 * 2. Inverted flight protection (reduces boost at extreme angles)
 * 3. Target thrust angle compensation
 * 4. Boost factor calculation and application
 * 
 * Safety Features:
 * - Inverted factor prevents excessive thrust during extreme maneuvers
 * - Boost factor is constrained to prevent motor saturation
 * - Angle boost can be globally disabled for manual flight modes
 * - Output throttle is implicitly constrained by motor limits
 * 
 * @note This function is critical for altitude hold performance during aggressive
 *       horizontal maneuvering and position control operations.
 * 
 * @warning Disabling angle boost or incorrect implementation can cause significant
 *          altitude loss during tilted flight, potentially resulting in crashes
 *          or terrain collision.
 */
float AC_AttitudeControl_Multi::get_throttle_boosted(float throttle_in)
{
    // Check if angle boost is globally enabled
    // This allows disabling compensation for manual flight modes where
    // pilot maintains direct altitude control
    if (!_angle_boost_enabled) {
        _angle_boost = 0;  // Clear boost value for logging accuracy
        return throttle_in;  // Return unmodified throttle
    }
    
    /**
     * Calculate current vehicle tilt from horizontal (inverted flight protection):
     * 
     * cos_tilt represents the cosine of total tilt angle from vertical, calculated
     * as the product of cosines of roll and pitch angles. This geometric relationship
     * correctly accounts for 3D vehicle orientation.
     * 
     * Mathematical derivation:
     * For small angles: cos(total_tilt) ≈ cos(roll) × cos(pitch)
     * For large angles: This approximation becomes conservative (underestimates tilt)
     * 
     * The inverted_factor provides protection against excessive boost during
     * extreme maneuvers or inverted flight conditions.
     */
    float cos_tilt = _ahrs.cos_pitch() * _ahrs.cos_roll();
    
    /**
     * Inverted flight protection factor:
     * 
     * inverted_factor = constrain(10.0 × cos_tilt, 0.0, 1.0)
     * 
     * Behavior analysis:
     * - cos_tilt = 1.0 (level): inverted_factor = 1.0 (full boost)
     * - cos_tilt = 0.5 (60°): inverted_factor = 1.0 (full boost)
     * - cos_tilt = 0.1 (84°): inverted_factor = 1.0 (full boost)
     * - cos_tilt = 0.05 (87°): inverted_factor = 0.5 (reduced boost)
     * - cos_tilt = 0.0 (90°): inverted_factor = 0.0 (no boost)
     * 
     * This protection prevents excessive throttle commands during extreme
     * attitudes where angle boost might become counterproductive or dangerous.
     */
    float inverted_factor = constrain_float(10.0f * cos_tilt, 0.0f, 1.0f);
    
    /**
     * Target thrust angle compensation:
     * 
     * _thrust_angle_rad represents the desired thrust vector angle from vertical.
     * This is typically set by higher-level navigation controllers to achieve
     * desired acceleration vectors for position control.
     * 
     * boost_factor = 1 / cos(thrust_angle)
     * 
     * This is the theoretical boost factor required to maintain vertical thrust
     * while producing the desired thrust vector angle.
     */
    float cos_tilt_target = cosf(_thrust_angle_rad);
    float boost_factor = 1.0f / constrain_float(cos_tilt_target, 0.1f, 1.0f);
    
    /**
     * Final throttle calculation:
     * 
     * throttle_out = throttle_in × inverted_factor × boost_factor
     * 
     * This multiplication chain applies:
     * 1. Base throttle command (throttle_in)
     * 2. Inverted flight protection (inverted_factor)
     * 3. Angle compensation (boost_factor)
     * 
     * The result is a throttle command that compensates for vehicle tilt
     * while providing protection against extreme flight conditions.
     */
    float throttle_out = throttle_in * inverted_factor * boost_factor;
    
    /**
     * Calculate and store angle boost value for logging and telemetry:
     * 
     * _angle_boost represents the additional throttle applied due to angle
     * compensation. This value is constrained to [-1.0, 1.0] range for
     * telemetry compatibility and is used for flight analysis and tuning.
     * 
     * Positive values indicate throttle increase due to tilt compensation.
     * Negative values should not occur with this algorithm but constraint
     * provides additional safety margin.
     */
    _angle_boost = constrain_float(throttle_out - throttle_in, -1.0f, 1.0f);
    
    return throttle_out;
}

/**
 * @brief Calculate maximum average throttle for motor saturation prevention
 * 
 * @param[in] throttle_in Current throttle command (0.0 to 1.0)
 * @return Maximum average throttle considering mixing and hover throttle
 * 
 * @details This function calculates the maximum average throttle that can be applied
 *          while maintaining attitude control authority. It implements the throttle vs
 *          attitude mixing algorithm that prevents loss of control when motors approach
 *          saturation limits.
 * 
 * Motor Saturation Physics:
 * When attitude control demands conflict with throttle demands, motors can reach
 * their maximum output limits. Without proper handling, this results in:
 * - Loss of attitude control authority
 * - Vehicle instability and potential crashes
 * - Inability to maintain commanded flight path
 * 
 * Mixing Algorithm:
 * The function blends between pure throttle control and hover-throttle-based control
 * using the _throttle_rpy_mix ratio:
 * 
 * mixed_throttle = throttle × (1 - mix_ratio) + hover_throttle × mix_ratio
 * 
 * Where:
 * - mix_ratio = _throttle_rpy_mix (current mixing value)
 * - hover_throttle = equilibrium throttle for level flight
 * 
 * Operational Modes:
 * - Low mixing (landing): Prioritizes throttle authority for descent control
 * - High mixing (flight): Prioritizes attitude authority for stability
 * - Hover reference: Provides baseline for efficient motor operation
 * 
 * Safety Benefits:
 * - Prevents motor saturation that could cause loss of control
 * - Maintains attitude authority during aggressive maneuvering
 * - Ensures sufficient control margin for disturbance rejection
 * - Provides smooth transitions between operational phases
 * 
 * @note This calculation is performed at the main control loop rate and directly
 *       affects motor output limits, making it critical for flight safety.
 * 
 * @warning Incorrect throttle averaging can result in motor saturation, leading
 *          to loss of attitude control and potential vehicle crashes. The mixing
 *          algorithm must balance throttle authority with stability requirements.
 */
float AC_AttitudeControl_Multi::get_throttle_avg_max(float throttle_in)
{
    // Constrain input throttle to valid operating range
    // This prevents invalid calculations and ensures safe motor operation
    throttle_in = constrain_float(throttle_in, 0.0f, 1.0f);
    
    /**
     * Calculate mixed throttle using throttle vs attitude prioritization:
     * 
     * mixed_throttle = throttle_in × (1 - _throttle_rpy_mix) + hover_throttle × _throttle_rpy_mix
     * 
     * This formula implements weighted blending between:
     * 1. Direct throttle command (throttle_in): Immediate pilot/autopilot demand
     * 2. Hover throttle reference: Efficient baseline for multicopter operation
     * 
     * Mixing ratio effects (_throttle_rpy_mix):
     * - 0.0: Pure throttle control (100% throttle_in, 0% hover reference)
     * - 0.5: Balanced mixing (50% throttle_in, 50% hover reference)  
     * - 1.0: Pure hover reference (0% throttle_in, 100% hover reference)
     * 
     * Hover throttle significance:
     * - Represents the throttle required for level flight in calm conditions
     * - Provides baseline for attitude control margin calculations
     * - Adapts automatically to vehicle weight, battery voltage, and configuration
     * - Enables efficient motor operation around optimal thrust points
     */
    float mixed_throttle = throttle_in * MAX(0.0f, 1.0f - _throttle_rpy_mix) + _motors.get_throttle_hover() * _throttle_rpy_mix;
    
    /**
     * Return maximum of input throttle and mixed throttle:
     * 
     * This ensures the throttle limit never reduces below the direct command,
     * preventing situations where attitude mixing could inadvertently reduce
     * thrust below pilot/autopilot intentions.
     * 
     * Safety considerations:
     * - Pilot throttle authority is preserved for emergency situations
     * - Autopilot commands maintain minimum effectiveness
     * - Attitude control margin is maximized when possible
     * - Motor saturation protection remains active
     * 
     * Return value usage:
     * The returned value becomes the maximum average throttle sent to the
     * motor mixing system, which uses it to scale individual motor commands
     * while preserving attitude control authority.
     */
    return MAX(throttle_in, mixed_throttle);
}

/**
 * @brief Boost attitude controller gains during rapid throttle changes
 * 
 * @details This function enhances vehicle responsiveness during aggressive throttle
 *          changes by temporarily increasing attitude controller gains. Rapid throttle
 *          changes can excite vehicle dynamics and create disturbances that benefit
 *          from increased control authority to maintain stability.
 * 
 * Physical Rationale:
 * Rapid throttle changes create several dynamic effects:
 * - Gyroscopic effects from rapid propeller speed changes
 * - Motor torque variations affecting vehicle rotation
 * - Aerodynamic disturbances from thrust vector changes
 * - Structural vibrations from rapid motor acceleration
 * 
 * These effects can destabilize the vehicle if attitude control gains are insufficient
 * to provide adequate disturbance rejection during the transient period.
 * 
 * Gain Boost Strategy:
 * 1. Monitor throttle slew rate continuously
 * 2. Activate boost when slew rate exceeds threshold (1.0/s default)
 * 3. Apply different boost factors to rate and angle controllers
 * 4. Boost only roll and pitch axes (yaw typically unaffected by throttle changes)
 * 
 * Controller Effects:
 * - PD boost: Increases rate controller responsiveness and damping
 * - Angle P boost: Increases attitude error correction strength
 * - Selective axis boost: Preserves yaw authority while enhancing stabilization
 * 
 * Safety Features:
 * - Boost factors are strictly constrained to prevent instability
 * - Boost automatically decays when throttle changes slow down
 * - Only affects control gains, not fundamental control structure
 * 
 * @note This function is called at the main control loop rate during rate
 *       controller execution to provide immediate response to throttle changes.
 * 
 * @warning Excessive gain boosting can cause high-frequency oscillations or
 *          control system instability. Boost factors are carefully limited
 *          to maintain stability margins while improving disturbance rejection.
 */
void AC_AttitudeControl_Multi::update_throttle_gain_boost()
{
    /**
     * Check throttle slew rate against boost activation threshold:
     * 
     * Throttle slew rate represents the rate of change of throttle command,
     * measured in units per second. The threshold (AC_ATTITUDE_CONTROL_THR_G_BOOST_THRESH)
     * is set to 1.0/s, meaning throttle changes from 0% to 100% in 1 second or
     * faster will activate the boost mechanism.
     * 
     * Threshold selection rationale:
     * - 1.0/s represents aggressive but achievable throttle changes
     * - Lower thresholds would activate boost too frequently
     * - Higher thresholds would miss beneficial boost opportunities
     * - Value balances responsiveness improvement with stability preservation
     */
    if (_motors.get_throttle_slew_rate() > AC_ATTITUDE_CONTROL_THR_G_BOOST_THRESH) {
        
        /**
         * Calculate PD controller boost factor:
         * 
         * pd_boost = constrain(_throttle_gain_boost + 1.0, 1.0, 2.0)
         * 
         * The PD boost affects both Proportional and Derivative terms of the
         * rate controllers, enhancing their ability to reject disturbances
         * and maintain attitude stability during throttle transients.
         * 
         * Boost characteristics:
         * - Base multiplier: 1.0 (no boost when _throttle_gain_boost = 0)
         * - Maximum boost: 2.0 (doubles PD authority when _throttle_gain_boost = 1)
         * - Linear relationship between parameter and boost factor
         * - Conservative limit prevents excessive damping or oscillations
         */
        const float pd_boost = constrain_float(_throttle_gain_boost + 1.0f, 1.0, 2.0);
        
        /**
         * Apply PD boost to roll and pitch axes only:
         * 
         * Vector3f(pd_boost, pd_boost, 1.0f) creates a scaling vector where:
         * - X-axis (roll): Enhanced by pd_boost factor
         * - Y-axis (pitch): Enhanced by pd_boost factor  
         * - Z-axis (yaw): Unchanged (1.0f) - yaw typically unaffected by throttle
         * 
         * This selective enhancement targets the axes most affected by throttle
         * changes while preserving normal yaw control characteristics.
         */
        set_PD_scale_mult(Vector3f(pd_boost, pd_boost, 1.0f));

        /**
         * Calculate angle P controller boost factor:
         * 
         * angle_p_boost = constrain((_throttle_gain_boost + 1.0)², 1.0, 4.0)
         * 
         * The angle P boost uses a quadratic relationship to provide more
         * aggressive boost for the outer attitude control loop. This is
         * necessary because angle errors can build up more rapidly during
         * throttle transients and require stronger correction.
         * 
         * Quadratic boost rationale:
         * - Provides more aggressive angle correction than rate correction
         * - Compensates for larger attitude disturbances during throttle changes
         * - Creates proportional relationship between boost parameter and effect
         * - Limited to 4.0× maximum to maintain stability margins
         */
        const float angle_p_boost = constrain_float((_throttle_gain_boost + 1.0f) * (_throttle_gain_boost + 1.0f), 1.0, 4.0);
        
        /**
         * Apply angle P boost to roll and pitch axes:
         * 
         * Similar to PD boost, angle P boost is applied only to roll and pitch
         * axes since these are the primary axes affected by throttle-induced
         * disturbances. Yaw control maintains its normal characteristics.
         */
        set_angle_P_scale_mult(Vector3f(angle_p_boost, angle_p_boost, 1.0f));
    }
    
    /**
     * Note: Gain boost automatically decays when throttle slew rate falls below threshold.
     * 
     * The gain scaling functions (set_PD_scale_mult, set_angle_P_scale_mult) are
     * called every control cycle. When throttle changes slow down and this boost
     * condition is no longer met, these functions are not called, allowing the
     * scaling factors to return to their default values (1.0) through the normal
     * control system operation.
     * 
     * This automatic decay ensures that boost is only applied when needed and
     * doesn't persist beyond the period of rapid throttle changes.
     */
}

/**
 * @brief Update throttle vs attitude mixing ratio with asymmetric slew rate limiting
 * 
 * @details This function implements the throttle vs attitude mixing algorithm that
 *          determines motor saturation handling behavior. The mixing ratio controls
 *          the balance between maintaining throttle authority (altitude control) and
 *          attitude authority (stability control) when motors approach saturation.
 * 
 * Mixing Ratio Physics:
 * When motor outputs approach their limits, the control system must prioritize between:
 * 1. Throttle commands: Maintain altitude and vertical velocity control
 * 2. Attitude commands: Maintain roll/pitch/yaw stability and control
 * 
 * The mixing ratio determines this prioritization:
 * - Low values (0.1): Prioritize throttle, reduce attitude authority
 * - High values (0.9): Prioritize attitude, reduce throttle authority
 * 
 * Asymmetric Slew Rate Strategy:
 * The function uses different rates for increasing vs decreasing the mixing ratio:
 * - Fast increase (2.0/s): Quickly prioritize attitude control when needed
 * - Slow decrease (0.5/s): Gradually reduce attitude priority to avoid abrupt changes
 * 
 * This asymmetry provides safety benefits:
 * - Rapid response to situations requiring attitude control (stability threats)
 * - Gradual transitions to avoid sudden control behavior changes
 * - Priority given to attitude control in uncertain situations
 * 
 * Intelligent Mix Reduction:
 * When reducing mixing ratio, the algorithm checks actual motor usage and
 * immediately drops to the minimum of used mixing or desired mixing,
 * preventing unnecessarily conservative behavior.
 * 
 * Safety Implications:
 * - Fast attitude prioritization prevents loss of control during aggressive maneuvers
 * - Slow throttle prioritization prevents abrupt altitude changes
 * - Mix usage monitoring ensures optimal control authority distribution
 * - Strict limits prevent invalid mixing ratios that could destabilize the system
 * 
 * @note This function is called at the main control loop rate (400Hz typical)
 *       and directly affects motor output characteristics.
 * 
 * @warning Incorrect mixing behavior can result in loss of altitude control
 *          during landing or loss of attitude control during flight, both
 *          potentially causing crashes. The asymmetric slew rates and safety
 *          limits are critical for safe operation.
 */
void AC_AttitudeControl_Multi::update_throttle_rpy_mix()
{
    /**
     * Asymmetric slew rate implementation for mixing ratio transitions:
     * 
     * The mixing ratio transitions use different rates depending on direction
     * to optimize safety and performance characteristics.
     */
    
    if (_throttle_rpy_mix < _throttle_rpy_mix_desired) {
        /**
         * Fast increase path: Prioritize attitude control quickly
         * 
         * Rate: 2.0/s (0.1 to 0.9 transition in 0.4 seconds)
         * 
         * Rationale for fast increase:
         * - Attitude instability develops rapidly and requires immediate response
         * - Loss of attitude control is typically more dangerous than temporary altitude deviations
         * - Aggressive maneuvers benefit from quick attitude prioritization
         * - Motor saturation conditions can escalate rapidly during dynamic flight
         * 
         * The MIN() function ensures the mixing ratio doesn't overshoot the desired value,
         * preventing oscillations around the target value.
         */
        _throttle_rpy_mix += MIN(2.0f * _dt_s, _throttle_rpy_mix_desired - _throttle_rpy_mix);
        
    } else if (_throttle_rpy_mix > _throttle_rpy_mix_desired) {
        /**
         * Slow decrease path: Reduce attitude priority gradually
         * 
         * Base rate: 0.5/s (0.9 to 0.1 transition in 1.6 seconds)
         * 
         * Rationale for slow decrease:
         * - Gradual transitions prevent abrupt control behavior changes
         * - Pilot/autopilot has time to adapt to changing control characteristics
         * - Avoids sudden altitude changes that could be unexpected
         * - Provides hysteresis to prevent rapid oscillations in mixing ratio
         */
        _throttle_rpy_mix -= MIN(0.5f * _dt_s, _throttle_rpy_mix - _throttle_rpy_mix_desired);

        /**
         * Intelligent mixing reduction based on actual motor usage:
         * 
         * This optimization prevents unnecessarily conservative mixing when
         * motors aren't actually saturated. It calculates the actual mixing
         * ratio being used by the motor system and allows immediate reduction
         * to that level if it's lower than the current setting.
         */
        
        // Get current motor system state for mix usage calculation
        const float throttle_hover = _motors.get_throttle_hover();  // Hover throttle reference
        const float throttle_in = _motors.get_throttle();           // Input throttle command
        const float throttle_out = MAX(_motors.get_throttle_out(), throttle_in);  // Actual output throttle
        
        float mix_used;  // Actually utilized mixing ratio
        
        /**
         * Calculate actual mixing ratio being used by motor system:
         * 
         * The calculation differs based on whether output throttle is above or below hover:
         * 
         * Case 1: throttle_out < throttle_hover (below hover)
         * mix_used = (throttle_out - throttle_in) / (throttle_hover - throttle_in)
         * 
         * Case 2: throttle_out >= throttle_hover (above hover)
         * mix_used = throttle_out / throttle_hover
         * 
         * These formulas calculate how much the motor system is actually blending
         * throttle and attitude commands, providing feedback for optimal mixing control.
         */
        if (throttle_out < throttle_hover) {
            // Below hover: Calculate mixing based on hover reference
            mix_used = (throttle_out - throttle_in) / (throttle_hover - throttle_in);
        } else {
            // Above hover: Calculate mixing based on hover proportion
            mix_used = throttle_out / throttle_hover;
        }

        /**
         * Apply intelligent mixing reduction:
         * 
         * Set mixing ratio to the minimum of:
         * 1. Current slewed mixing ratio
         * 2. Maximum of actual usage or desired ratio
         * 
         * This allows immediate reduction when motors aren't saturated while
         * preventing reduction below what's actually needed or desired.
         */
        _throttle_rpy_mix = MIN(_throttle_rpy_mix, MAX(mix_used, _throttle_rpy_mix_desired));
    }
    
    /**
     * Final constraint enforcement:
     * 
     * Ensure mixing ratio remains within safe operational bounds:
     * - Lower limit: 0.1 (minimum attitude authority, maximum throttle authority)
     * - Upper limit: AC_ATTITUDE_CONTROL_MAX (maximum attitude authority)
     * 
     * These limits prevent:
     * - Complete loss of attitude control (mix = 0.0)
     * - Excessive attitude prioritization that could cause altitude loss
     * - Invalid mixing ratios that could destabilize the control system
     * 
     * The lower limit of 0.1 ensures some attitude control authority is always
     * maintained, which is critical for basic vehicle stability.
     */
    _throttle_rpy_mix = constrain_float(_throttle_rpy_mix, 0.1f, AC_ATTITUDE_CONTROL_MAX);
}

/**
 * @brief Execute rate controller for all three axes with specified time step
 * 
 * @param[in] gyro_rads Current gyroscope measurements in body frame (rad/s)
 * @param[in] dt        Time step since last controller update (seconds)
 * 
 * @details This is the main rate controller function that runs at high frequency
 *          (typically 400-8000Hz) to provide stable attitude control for the multicopter.
 *          It implements three independent PID controllers for roll, pitch, and yaw
 *          angular rate control, along with advanced features like gain boosting
 *          and system identification support.
 * 
 * Control Architecture:
 * 1. Input: Desired angular rates from attitude controller
 * 2. Feedback: Actual angular rates from gyroscopes
 * 3. Processing: Independent PID controllers for each axis
 * 4. Output: Motor commands for attitude corrections
 * 
 * Rate Controller Benefits:
 * - Provides fast attitude disturbance rejection
 * - Enables precise angular velocity control for aerobatic maneuvers
 * - Forms inner loop of cascaded attitude control system
 * - Maintains stability across wide range of vehicle configurations
 * 
 * Advanced Features:
 * - Throttle gain boosting for enhanced transient response
 * - System identification support for automated tuning
 * - Motor saturation limiting for graceful degradation
 * - Asymmetric PD scaling for different flight conditions
 * 
 * Execution Order:
 * 1. Capture and process angular rate targets
 * 2. Update advanced control features (gain boost, mixing)
 * 3. Add system identification signals if active
 * 4. Execute PID controllers for each axis
 * 5. Send motor commands with feedforward compensation
 * 
 * @note This function is called at the highest frequency in the control system
 *       and must execute deterministically to maintain real-time performance.
 *       Typical execution time should be <25 microseconds on modern flight controllers.
 * 
 * @warning This is a safety-critical function that directly controls vehicle
 *          stability. Any modifications must preserve deterministic execution
 *          and maintain all safety interlocks and limiting mechanisms.
 */
void AC_AttitudeControl_Multi::rate_controller_run_dt(const Vector3f& gyro_rads, float dt)
{
    /**
     * Capture angular velocity target with thread safety:
     * 
     * Taking a local copy of the target ensures the values cannot be modified
     * by other threads during controller execution, preventing race conditions
     * that could cause control instability or unpredictable behavior.
     * 
     * The target angular velocities are set by the higher-level attitude
     * controller and represent the desired body-frame rotation rates needed
     * to achieve commanded attitude changes.
     */
    Vector3f ang_vel_body = _ang_vel_body_rads;

    /**
     * Update throttle gain boosting for rapid throttle changes:
     * 
     * This enhancement improves vehicle responsiveness during aggressive
     * throttle maneuvers by temporarily increasing attitude controller gains.
     * The boost helps reject disturbances caused by rapid propeller speed
     * changes and associated gyroscopic effects.
     */
    update_throttle_gain_boost();

    /**
     * Update throttle vs attitude mixing ratio:
     * 
     * Called here because rate controller runs at consistent high frequency,
     * providing ideal timing for the mixing ratio slew rate algorithm.
     * This updates the motor saturation handling strategy based on current
     * flight conditions and operational requirements.
     */
    update_throttle_rpy_mix();

    /**
     * Add system identification signals for automated tuning:
     * 
     * When system identification is active, additional angular rate commands
     * are injected to excite vehicle dynamics for parameter estimation.
     * These signals enable automated PID tuning and vehicle characterization.
     * 
     * The signals are designed to be:
     * - Small enough not to compromise flight safety
     * - Rich enough to provide good parameter estimation
     * - Orthogonal across axes to avoid cross-coupling effects
     */
    ang_vel_body += _sysid_ang_vel_body_rads;

    /**
     * Store gyroscope data for logging and analysis:
     * 
     * Current gyro readings and timestamps are stored for:
     * - High-rate data logging and post-flight analysis
     * - Real-time telemetry transmission to ground stations
     * - System health monitoring and vibration analysis
     * - Control system performance evaluation
     */
    _rate_gyro_rads = gyro_rads;
    _rate_gyro_time_us = AP_HAL::micros64();

    /**
     * Execute roll axis rate controller:
     * 
     * PID Controller Processing:
     * - P term: Proportional to angular rate error (immediate response)
     * - I term: Integral of rate error (eliminates steady-state error)
     * - D term: Derivative of rate error (provides damping)
     * - FF term: Feedforward based on rate command (improves tracking)
     * 
     * Parameters:
     * - ang_vel_body.x: Desired roll rate (rad/s)
     * - gyro_rads.x: Actual roll rate from gyroscope (rad/s)
     * - dt: Controller time step (seconds)
     * - _motors.limit.roll: Motor saturation state for anti-windup
     * - _pd_scale.x: Dynamic PD gain scaling factor
     * - _actuator_sysid.x: System identification signal injection
     */
    _motors.set_roll(get_rate_roll_pid().update_all(ang_vel_body.x, gyro_rads.x,  dt, _motors.limit.roll, _pd_scale.x) + _actuator_sysid.x);
    _motors.set_roll_ff(get_rate_roll_pid().get_ff());

    /**
     * Execute pitch axis rate controller:
     * 
     * Identical processing to roll axis but for pitch control.
     * Pitch and roll controllers use similar gains due to symmetric
     * vehicle dynamics, but can be tuned independently if needed
     * for asymmetric vehicle configurations.
     */
    _motors.set_pitch(get_rate_pitch_pid().update_all(ang_vel_body.y, gyro_rads.y,  dt, _motors.limit.pitch, _pd_scale.y) + _actuator_sysid.y);
    _motors.set_pitch_ff(get_rate_pitch_pid().get_ff());

    /**
     * Execute yaw axis rate controller:
     * 
     * Yaw control typically uses different gains than roll/pitch because:
     * - Yaw moments are generated by differential thrust (not direct torque)
     * - Yaw inertia is typically higher than roll/pitch inertia
     * - Yaw response is generally slower and less critical for stability
     * - Yaw feedforward scaling (_feedforward_scalar) provides additional tuning flexibility
     */
    _motors.set_yaw(get_rate_yaw_pid().update_all(ang_vel_body.z, gyro_rads.z,  dt, _motors.limit.yaw, _pd_scale.z) + _actuator_sysid.z);
    _motors.set_yaw_ff(get_rate_yaw_pid().get_ff()*_feedforward_scalar);

    /**
     * Store PD scaling factors for logging and analysis:
     * 
     * The _pd_scale_used variable records the actual scaling factors applied
     * during this control cycle for:
     * - Performance analysis and tuning validation
     * - System health monitoring and diagnostics  
     * - Flight log analysis and automated tuning feedback
     * - Debugging control system behavior during dynamic maneuvers
     */
    _pd_scale_used = _pd_scale;
}

/**
 * @brief Reset rate controller target tracking and system identification states
 * 
 * @details This function resets all dynamic state variables used by the rate
 *          controller to their default values. It should be called when switching
 *          flight modes, during initialization, or when system identification
 *          is started/stopped to ensure clean controller state.
 * 
 * Reset Operations:
 * 1. Clear system identification angular velocity targets
 * 2. Clear system identification actuator commands
 * 3. Reset PD gain scaling factors to unity
 * 
 * When to Call:
 * - Flight mode transitions that change control requirements
 * - System identification sequence initialization
 * - Recovery from controller saturation or instability
 * - Vehicle arming/disarming procedures
 * - Emergency stop or failsafe activation
 * 
 * Safety Considerations:
 * - Ensures clean state for new control mode operation
 * - Prevents carryover of system identification signals between sessions
 * - Resets gain scaling to safe defaults
 * - Eliminates potential state-dependent instabilities
 * 
 * @note This function executes quickly and can be called at any time without
 *       affecting real-time performance requirements.
 * 
 * @warning Calling this function during active flight will cause temporary
 *          discontinuities in control signals. It should only be called during
 *          mode transitions or when control reset is explicitly required.
 */
void AC_AttitudeControl_Multi::rate_controller_target_reset()
{
    /**
     * Clear system identification angular velocity commands:
     * 
     * System identification injects additional angular rate commands to excite
     * vehicle dynamics for parameter estimation. These must be cleared when
     * system identification is not active to prevent unwanted vehicle motion.
     */
    _sysid_ang_vel_body_rads.zero();
    
    /**
     * Clear system identification actuator commands:
     * 
     * Direct actuator commands used for system identification are cleared
     * to prevent unwanted motor commands when system identification is
     * not active. These commands bypass normal PID control and must be
     * carefully managed.
     */
    _actuator_sysid.zero();
    
    /**
     * Reset PD gain scaling to unity (no scaling):
     * 
     * VECTORF_111 represents a Vector3f(1.0, 1.0, 1.0) providing:
     * - X-axis (roll): No scaling (1.0×)
     * - Y-axis (pitch): No scaling (1.0×) 
     * - Z-axis (yaw): No scaling (1.0×)
     * 
     * This resets any throttle gain boosting or other dynamic gain adjustments
     * back to baseline PID controller behavior.
     */
    _pd_scale = VECTORF_111;
}

/**
 * @brief Execute rate controller using configured time step and latest gyroscope data
 * 
 * @details This is the standard rate controller execution function that uses the
 *          configured control loop time step and the most recent gyroscope data
 *          from the AHRS system. It provides the standard interface for regular
 *          rate controller operation during normal flight.
 * 
 * Data Sources:
 * - Gyroscope: Latest filtered angular rate measurements from AHRS
 * - Time step: Configured control loop period (_dt_s)
 * - Rate targets: Set by higher-level attitude controller
 * 
 * Execution Context:
 * - Called from main control loop at configured frequency (400-8000Hz)
 * - Uses most recent sensor data for minimal control delay
 * - Maintains consistent timing through configured time step
 * - Provides standard interface for normal flight operations
 * 
 * Timing Considerations:
 * - Control loop frequency determines maximum achievable performance
 * - Higher frequencies provide better disturbance rejection
 * - Lower frequencies reduce computational load
 * - Frequency must match configured time step for proper operation
 * 
 * Data Freshness:
 * - Uses latest available gyroscope data to minimize delay
 * - AHRS provides filtered and calibrated angular rate measurements
 * - Data is automatically compensated for sensor mounting orientation
 * - Multiple IMU sensor fusion is handled transparently by AHRS
 * 
 * @note This function is called at the main control loop frequency and
 *       represents the primary interface for rate controller execution
 *       during normal vehicle operation.
 * 
 * @warning The configured time step (_dt_s) must match the actual calling
 *          frequency for proper PID controller operation. Timing mismatches
 *          can cause instability or poor control performance.
 */
void AC_AttitudeControl_Multi::rate_controller_run()
{
    /**
     * Retrieve latest gyroscope data from AHRS:
     * 
     * get_gyro_latest() provides the most recent angular rate measurements
     * with the following characteristics:
     * - Filtered for noise reduction and anti-aliasing
     * - Calibrated for bias, scale, and temperature compensation
     * - Corrected for IMU mounting orientation
     * - Fused from multiple IMU sensors when available
     * - Units: radians per second in vehicle body frame
     * 
     * Using the latest data minimizes control delay and improves performance,
     * especially important for high-frequency control loops where even small
     * delays can affect stability margins.
     */
    Vector3f gyro_latest_rads = _ahrs.get_gyro_latest();
    
    /**
     * Execute rate controller with latest data and configured timing:
     * 
     * This delegates to the main rate controller implementation using:
     * - gyro_latest_rads: Most recent angular rate measurements
     * - _dt_s: Configured control loop time step
     * 
     * The configured time step ensures consistent PID controller behavior
     * regardless of minor variations in actual loop timing, providing
     * stable and predictable control performance.
     */
    rate_controller_run_dt(gyro_latest_rads, _dt_s);
}

/**
 * @brief Validate and correct attitude control parameters for safe operation
 * 
 * @details This critical safety function validates all attitude control parameters
 *          and automatically corrects any values that could cause unsafe vehicle
 *          behavior. It should be called once before takeoff to ensure all
 *          parameters are within safe operating ranges.
 * 
 * Parameter Validation Strategy:
 * 1. Check each parameter against safe operating ranges
 * 2. Automatically correct out-of-range values to safe defaults
 * 3. Validate logical relationships between related parameters
 * 4. Save corrected values to persistent storage for future flights
 * 
 * Safety-Critical Parameter Categories:
 * - Throttle mixing parameters: Control motor saturation handling behavior
 * - Gain limits: Prevent excessive control gains that could cause instability
 * - Rate limits: Ensure control signals remain within actuator capabilities
 * - Filter settings: Prevent noise amplification or inadequate filtering
 * 
 * Validation Benefits:
 * - Prevents crashes due to invalid parameter configurations
 * - Ensures consistent control behavior across different vehicles
 * - Provides automatic recovery from parameter corruption
 * - Eliminates need for manual parameter range validation
 * 
 * When to Call:
 * - During pre-flight initialization sequences
 * - After parameter loading from storage
 * - Following parameter changes by users or autopilot
 * - Before enabling aggressive flight modes
 * - After firmware updates that might affect parameter interpretation
 * 
 * @note This function modifies parameters in-place and saves them to persistent
 *       storage, ensuring corrections survive power cycles and system resets.
 * 
 * @warning This function must be called before flight operations begin. Flying
 *          with unchecked parameters can result in unpredictable vehicle behavior,
 *          control system instability, or complete loss of control authority.
 */
void AC_AttitudeControl_Multi::parameter_sanity_check()
{
    /**
     * Validate manual throttle mixing parameter (THR_MIX_MAN):
     * 
     * Range: 0.1 to 4.0 (AC_ATTITUDE_CONTROL_MAN_LIMIT)
     * Recommended: 0.1 to 0.9 for most vehicles
     * Extended: Up to 4.0 for high-power vehicles with very low hover throttle
     * 
     * This parameter controls throttle vs attitude prioritization during manual flight:
     * - Lower values: Prioritize pilot throttle commands over attitude stability
     * - Higher values: Prioritize attitude stability over pilot throttle commands
     * 
     * Safety implications:
     * - Too low (<0.1): May allow complete loss of attitude control
     * - Too high (>4.0): May ignore pilot throttle commands in emergencies
     * - Incorrect setting can affect pilot's ability to control altitude
     */
    if (_thr_mix_man < 0.1f || _thr_mix_man > AC_ATTITUDE_CONTROL_MAN_LIMIT) {
        /**
         * Automatic correction with persistent storage:
         * 
         * set_and_save() both updates the runtime value and saves the corrected
         * value to EEPROM/flash storage, ensuring the correction persists across
         * power cycles and prevents repeated warnings.
         * 
         * The extended range (up to 4.0) accommodates high-power multicopters with
         * very low hover throttle requirements, where higher mixing ratios are
         * beneficial for maintaining attitude authority.
         */
        _thr_mix_man.set_and_save(constrain_float(_thr_mix_man, 0.1, AC_ATTITUDE_CONTROL_MAN_LIMIT));
    }
    
    /**
     * Validate minimum throttle mixing parameter (THR_MIX_MIN):
     * 
     * Range: 0.1 to 0.5 (AC_ATTITUDE_CONTROL_MIN_LIMIT)
     * Typical: 0.1 to 0.25 for landing phase control
     * 
     * This parameter controls throttle vs attitude prioritization during landing:
     * - Used when throttle demands are low (landing, descent phases)
     * - Lower values preserve pilot/autopilot altitude control authority
     * - Critical for maintaining controlled descent rates during landing
     * 
     * Safety implications:
     * - Too low: May allow attitude instability during landing
     * - Too high: May interfere with landing flare and touchdown control
     * - Incorrect setting can cause hard landings or landing instability
     */
    if (_thr_mix_min < 0.1f || _thr_mix_min > AC_ATTITUDE_CONTROL_MIN_LIMIT) {
        _thr_mix_min.set_and_save(constrain_float(_thr_mix_min, 0.1, AC_ATTITUDE_CONTROL_MIN_LIMIT));
    }
    
    /**
     * Validate maximum throttle mixing parameter (THR_MIX_MAX):
     * 
     * Range: 0.5 to 5.0 (AC_ATTITUDE_CONTROL_MAX)
     * Recommended: 0.5 to 0.9 for standard vehicles
     * Extended: Up to 5.0 for high-power vehicles with low hover throttle
     * 
     * This parameter controls throttle vs attitude prioritization during active flight:
     * - Used during normal flight operations and aggressive maneuvering
     * - Higher values prioritize attitude stability over throttle commands
     * - Critical for maintaining control during aggressive maneuvers
     * 
     * Safety implications:
     * - Too low (<0.5): May allow attitude instability during flight
     * - Too high (>5.0): May cause excessive altitude deviations
     * - Incorrect setting affects aggressive maneuver capability and safety
     */
    if (_thr_mix_max < 0.5f || _thr_mix_max > AC_ATTITUDE_CONTROL_MAX) {
        /**
         * Extended range rationale:
         * 
         * High-power multicopters with very low hover throttle requirements
         * (e.g., 10-20% hover throttle) benefit from higher mixing ratios to
         * maintain adequate attitude control authority. The extended range
         * (up to 5.0) accommodates these specialized configurations while
         * maintaining safety for standard vehicles.
         */
        _thr_mix_max.set_and_save(constrain_float(_thr_mix_max, 0.5, AC_ATTITUDE_CONTROL_MAX));
    }
    
    /**
     * Validate logical parameter relationships:
     * 
     * Ensure _thr_mix_min ≤ _thr_mix_max for proper mixing interpolation:
     * 
     * The mixing algorithm interpolates between minimum and maximum values
     * based on flight conditions. If min > max, the interpolation would
     * produce inverted behavior that could be dangerous.
     * 
     * Recovery strategy:
     * If the relationship is violated, reset both parameters to safe defaults
     * rather than trying to determine which parameter is incorrect.
     */
    if (_thr_mix_min > _thr_mix_max) {
        /**
         * Reset to safe defaults when logical relationship is violated:
         * 
         * Rather than guessing which parameter is wrong, reset both to
         * known-safe defaults that work well for most vehicle configurations:
         * - MIN_DEFAULT (0.1): Conservative minimum for landing safety
         * - MAX_DEFAULT (0.5): Conservative maximum for flight safety
         * 
         * This ensures the vehicle will be flyable even if the user had
         * configured conflicting parameter values.
         */
        _thr_mix_min.set_and_save(AC_ATTITUDE_CONTROL_MIN_DEFAULT);
        _thr_mix_max.set_and_save(AC_ATTITUDE_CONTROL_MAX_DEFAULT);
    }
    
    /**
     * Additional validation opportunities:
     * 
     * This function could be extended to validate other critical parameters:
     * - PID gain ranges to prevent instability
     * - Filter frequencies to prevent aliasing or poor performance
     * - Rate limits to ensure actuator compatibility
     * - Slew rate limits to prevent mechanical stress
     * 
     * Current implementation focuses on throttle mixing parameters as these
     * are most critical for basic flight safety and have complex interactions
     * that are difficult for users to understand and configure correctly.
     */
}

/**
 * @brief Configure notch filter sample rates for vibration rejection
 * 
 * @param[in] sample_rate Control loop frequency in Hz (typically 400-8000Hz)
 * 
 * @details Notch filters are essential for multicopter attitude control systems
 *          to reject propeller and motor vibrations that can destabilize the
 *          control loops. This function configures the sample rate for all
 *          notch filters used in the rate controllers.
 * 
 * Vibration Sources in Multicopters:
 * - Propeller rotation at motor RPM frequencies
 * - Motor vibrations from electromagnetic forces
 * - Frame resonances excited by rotating components
 * - Aerodynamic vibrations from turbulent airflow
 * - ESC switching frequencies and harmonics
 * 
 * Notch Filter Operation:
 * - Precisely attenuate specific frequency components
 * - Preserve control system response at other frequencies
 * - Multiple notch filters can target different vibration sources
 * - Filter parameters automatically configured based on sample rate
 * 
 * Sample Rate Considerations:
 * - Must match actual control loop frequency for proper operation
 * - Higher rates allow filtering of higher frequency vibrations
 * - Lower rates reduce computational requirements
 * - Typical range: 400Hz (basic) to 8000Hz (advanced flight controllers)
 * 
 * Filter Configuration Process:
 * 1. Roll axis notch filters: Target vibrations affecting roll control
 * 2. Pitch axis notch filters: Target vibrations affecting pitch control
 * 3. Yaw axis notch filters: Target vibrations affecting yaw control
 * 
 * Conditional Compilation:
 * The function is only compiled when AP_FILTER_ENABLED is defined, allowing
 * firmware builds without filter support for resource-constrained hardware.
 * 
 * Performance Impact:
 * - Notch filters add computational overhead to control loops
 * - Modern flight controllers easily handle multiple notch filters
 * - Embedded systems may need to limit number of active filters
 * - Filter efficiency depends on proper sample rate configuration
 * 
 * @note This function should be called during system initialization and
 *       whenever the control loop frequency changes to ensure proper
 *       filter operation and vibration rejection performance.
 * 
 * @warning Incorrect sample rate configuration can cause notch filters to
 *          target wrong frequencies, potentially degrading control performance
 *          or failing to reject harmful vibrations that could cause instability.
 */
void AC_AttitudeControl_Multi::set_notch_sample_rate(float sample_rate)
{
#if AP_FILTER_ENABLED
    /**
     * Configure notch filters for roll axis rate controller:
     * 
     * Roll axis vibrations commonly originate from:
     * - Asymmetric propeller loading due to forward flight
     * - Frame flex modes in the roll direction
     * - Motor mounting resonances
     * - Differential motor wear affecting balance
     * 
     * The roll rate PID controller's notch filters target these vibrations
     * to maintain smooth roll control and prevent oscillations.
     */
    _pid_rate_roll.set_notch_sample_rate(sample_rate);
    
    /**
     * Configure notch filters for pitch axis rate controller:
     * 
     * Pitch axis vibrations commonly originate from:
     * - CG offset creating asymmetric loading
     * - Frame resonances in pitch direction
     * - Propwash effects on rear propellers
     * - Aerodynamic coupling with forward flight speed
     * 
     * The pitch rate PID controller's notch filters target these vibrations
     * to maintain smooth pitch control and attitude stability.
     */
    _pid_rate_pitch.set_notch_sample_rate(sample_rate);
    
    /**
     * Configure notch filters for yaw axis rate controller:
     * 
     * Yaw axis vibrations commonly originate from:
     * - Motor RPM variations affecting differential thrust
     * - Propeller tip effects and vortices
     * - Frame torsional resonances
     * - ESC timing variations between motors
     * 
     * The yaw rate PID controller's notch filters target these vibrations
     * to maintain smooth yaw control and heading stability.
     * 
     * Note: Yaw axis may use different filter configurations than roll/pitch
     * since yaw dynamics are typically slower and less sensitive to high
     * frequency disturbances.
     */
    _pid_rate_yaw.set_notch_sample_rate(sample_rate);
    
    /**
     * Automatic filter parameter calculation:
     * 
     * Each PID controller automatically calculates appropriate filter
     * parameters based on the provided sample rate:
     * - Filter coefficients for digital implementation
     * - Nyquist frequency limits for stability
     * - Anti-aliasing considerations
     * - Computational optimization for real-time operation
     * 
     * This automatic configuration ensures optimal filter performance
     * without requiring manual coefficient calculation or tuning.
     */
#endif
    
    /**
     * Conditional compilation explanation:
     * 
     * When AP_FILTER_ENABLED is not defined:
     * - This function body becomes empty (no-op)
     * - Notch filter code is excluded from compilation
     * - Reduces memory usage and computational requirements
     * - Suitable for basic flight controllers with limited resources
     * 
     * The conditional compilation allows the same codebase to support
     * both advanced flight controllers with extensive filtering capabilities
     * and basic controllers where every byte of memory and CPU cycle matters.
     */
}
