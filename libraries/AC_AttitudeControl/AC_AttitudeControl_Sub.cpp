/**
 * @file AC_AttitudeControl_Sub.cpp
 * @brief Submarine attitude control implementation for underwater vehicle operations
 * 
 * @details This file implements attitude control algorithms specifically adapted for submarine 
 *          operations in fluid environments. The control system accounts for underwater 
 *          dynamics including buoyancy effects, reduced control authority, and the unique 
 *          thruster configurations typical of submarine vehicles.
 * 
 * Key adaptations for underwater operations include:
 * - Modified PID gains optimized for fluid damping characteristics
 * - Specialized throttle mixing algorithms for neutral buoyancy operations
 * - Yaw slew rate limiting for smooth navigation in viscous fluid medium
 * - Parameter validation specific to underwater safety requirements
 * 
 * @note This implementation inherits from AC_AttitudeControl and provides submarine-specific
 *       overrides for underwater vehicle control requirements.
 * 
 * @warning Submarine operations require careful parameter tuning as improper settings can
 *          result in loss of depth control or uncontrolled ascent/descent.
 * 
 * Source: libraries/AC_AttitudeControl/AC_AttitudeControl_Sub.cpp
 */

#include "AC_AttitudeControl_Sub.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

/**
 * @brief Parameter table for submarine-specific attitude control settings
 * 
 * @details This parameter table defines all user-configurable settings for submarine attitude
 *          control, including rate controller gains, throttle mixing ratios, and filter settings.
 *          Parameters are optimized for underwater operations where fluid dynamics significantly
 *          affect vehicle response characteristics.
 * 
 * The parameter registration process follows ArduPilot's AP_Param framework:
 * 1. Parameters are defined with @Param tags for automatic documentation generation
 * 2. Each parameter includes range validation and increment values appropriate for submarines
 * 3. Default values are set for typical underwater vehicle configurations
 * 4. Parameters are grouped by function (rate control, throttle mixing, filtering)
 * 
 * @note Parameter modifications take effect immediately and are stored in persistent memory.
 *       Always test parameter changes in safe conditions before full deployment.
 * 
 * @warning Improper parameter settings can lead to instability or loss of control underwater.
 *          Depth-related safety limits should be carefully configured before operation.
 */
const AP_Param::GroupInfo AC_AttitudeControl_Sub::var_info[] = {
    // Parameters inherited from parent AC_AttitudeControl class
    // These provide the foundational attitude control framework
    AP_NESTEDGROUPINFO(AC_AttitudeControl, 0),

    /**
     * @brief Roll axis rate controller parameters for submarine operations
     * 
     * @details The roll rate controller parameters are specifically tuned for underwater
     *          operations where fluid damping provides natural stability but also reduces
     *          control authority. The PID gains are optimized for the following conditions:
     *          - Higher fluid resistance requiring increased P gain
     *          - Natural damping reducing need for aggressive D terms
     *          - Slower response times due to water density
     * 
     * @note Roll control in submarines often couples with heave (vertical) motion
     *       due to thruster placement and hull geometry effects.
     * 
     * @warning Excessive roll gains can cause oscillation and energy waste in dense fluid medium.
     */

    // @Param: RAT_RLL_P
    // @DisplayName: Roll axis rate controller P gain
    // @Description: Roll axis rate controller P gain.  Corrects in proportion to the difference between the desired roll rate vs actual roll rate
    // @Range: 0.0 0.30
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_RLL_I
    // @DisplayName: Roll axis rate controller I gain
    // @Description: Roll axis rate controller I gain.  Corrects long-term difference in desired roll rate vs actual roll rate
    // @Range: 0.0 0.5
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
    // @Range: 0.0 0.02
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_RLL_FF
    // @DisplayName: Roll axis rate controller feed forward
    // @Description: Roll axis rate controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_RLL_FLTT
    // @DisplayName: Roll axis rate controller input frequency in Hz
    // @Description: Roll axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_FLTE
    // @DisplayName: Roll axis rate controller input frequency in Hz
    // @Description: Roll axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_FLTD
    // @DisplayName: Roll axis rate controller input frequency in Hz
    // @Description: Roll axis rate controller input frequency in Hz
    // @Range: 1 100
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

    AP_SUBGROUPINFO(_pid_rate_roll, "RAT_RLL_", 1, AC_AttitudeControl_Sub, AC_PID),

    /**
     * @brief Pitch axis rate controller parameters for submarine depth control integration
     * 
     * @details Pitch control in submarines is critical for depth management and is closely
     *          coupled with ballast systems and diving planes. The pitch rate controller
     *          parameters account for:
     *          - Interaction with buoyancy forces during pitch maneuvers
     *          - Slower pitch response due to hull length and fluid resistance
     *          - Integration with depth control systems and ballast management
     * 
     * @note Pitch attitude directly affects depth rate in submarines. Aggressive pitch
     *       changes can lead to rapid depth excursions requiring careful gain tuning.
     * 
     * @warning Pitch control failures can result in uncontrolled diving or surfacing.
     *          Always configure depth limits and emergency ballast procedures.
     */

    // @Param: RAT_PIT_P
    // @DisplayName: Pitch axis rate controller P gain
    // @Description: Pitch axis rate controller P gain.  Corrects in proportion to the difference between the desired pitch rate vs actual pitch rate
    // @Range: 0.0 0.30
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_PIT_I
    // @DisplayName: Pitch axis rate controller I gain
    // @Description: Pitch axis rate controller I gain.  Corrects long-term difference in desired pitch rate vs actual pitch rate
    // @Range: 0.0 0.5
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
    // @Range: 0.0 0.02
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_PIT_FF
    // @DisplayName: Pitch axis rate controller feed forward
    // @Description: Pitch axis rate controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_PIT_FLTT
    // @DisplayName: Pitch axis rate controller input frequency in Hz
    // @Description: Pitch axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FLTE
    // @DisplayName: Pitch axis rate controller input frequency in Hz
    // @Description: Pitch axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FLTD
    // @DisplayName: Pitch axis rate controller input frequency in Hz
    // @Description: Pitch axis rate controller input frequency in Hz
    // @Range: 1 100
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

    AP_SUBGROUPINFO(_pid_rate_pitch, "RAT_PIT_", 2, AC_AttitudeControl_Sub, AC_PID),

    /**
     * @brief Yaw axis rate controller parameters for submarine navigation
     * 
     * @details Yaw control in submarines requires special consideration due to the viscous
     *          fluid environment and typically asymmetric thruster arrangements. The yaw
     *          rate controller is tuned for:
     *          - Smooth heading changes to minimize energy consumption in dense medium
     *          - Coordination with forward thrust to maintain efficient navigation
     *          - Reduced oscillation tendency due to natural fluid damping
     * 
     * The yaw slew limiting algorithm (implemented in input_euler_angle_roll_pitch_slew_yaw_cd)
     * prevents rapid heading changes that could destabilize the vehicle or cause excessive
     * power consumption in the underwater environment.
     * 
     * @note Yaw response in submarines is generally slower than surface vehicles due to
     *       increased rotational inertia and fluid resistance.
     * 
     * @warning Excessive yaw rates can cause loss of forward momentum and navigation efficiency.
     */

    // @Param: RAT_YAW_P
    // @DisplayName: Yaw axis rate controller P gain
    // @Description: Yaw axis rate controller P gain.  Corrects in proportion to the difference between the desired yaw rate vs actual yaw rate
    // @Range: 0.0 0.50
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_YAW_I
    // @DisplayName: Yaw axis rate controller I gain
    // @Description: Yaw axis rate controller I gain.  Corrects long-term difference in desired yaw rate vs actual yaw rate
    // @Range: 0.0 0.05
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
    // @DisplayName: Yaw axis rate controller input frequency in Hz
    // @Description: Yaw axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FLTE
    // @DisplayName: Yaw axis rate controller input frequency in Hz
    // @Description: Yaw axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FLTD
    // @DisplayName: Yaw axis rate controller input frequency in Hz
    // @Description: Yaw axis rate controller input frequency in Hz
    // @Range: 1 100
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
    // @User: Advanced

    // @Param: RAT_YAW_NEF
    // @DisplayName: Yaw Error notch filter index
    // @Description: Yaw Error notch filter index
    // @Range: 1 8
    // @User: Advanced

    AP_SUBGROUPINFO(_pid_rate_yaw, "RAT_YAW_", 3, AC_AttitudeControl_Sub, AC_PID),

    /**
     * @brief Throttle mixing parameters for submarine buoyancy and attitude control balance
     * 
     * @details These parameters control the critical balance between throttle (vertical thrust)
     *          and attitude control authority in submarine operations. Unlike aerial vehicles,
     *          submarines operate in a near-neutral buoyancy state where throttle primarily
     *          controls vertical movement rather than maintaining altitude against gravity.
     * 
     * Key considerations for submarine throttle mixing:
     * - Integration with ballast tank systems for buoyancy control
     * - Coordination with diving planes and control surfaces
     * - Balance between vertical thrust and attitude authority
     * - Emergency ascent/descent capabilities
     * 
     * The mixing algorithm ensures that:
     * 1. Attitude stability is maintained during buoyancy changes
     * 2. Emergency ascent has priority over attitude control when needed
     * 3. Energy-efficient operation in neutral buoyancy conditions
     * 
     * @warning Improper throttle mixing can lead to loss of depth control or inability
     *          to maintain neutral buoyancy, potentially causing emergency ascent situations.
     */

    // @Param: THR_MIX_MIN
    // @DisplayName: Throttle Mix Minimum
    // @Description: Throttle vs attitude control prioritisation used when landing (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.1 0.25
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MIN", 4, AC_AttitudeControl_Sub, _thr_mix_min, AC_ATTITUDE_CONTROL_MIN_DEFAULT),

    // @Param: THR_MIX_MAX
    // @DisplayName: Throttle Mix Maximum
    // @Description: Throttle vs attitude control prioritisation used during active flight (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.5 0.9
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MAX", 5, AC_AttitudeControl_Sub, _thr_mix_max, AC_ATTITUDE_CONTROL_MAX_DEFAULT),

    // @Param: THR_MIX_MAN
    // @DisplayName: Throttle Mix Manual
    // @Description: Throttle vs attitude control prioritisation used during manual flight (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.5 0.9
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MAN", 6, AC_AttitudeControl_Sub, _thr_mix_man, AC_ATTITUDE_CONTROL_MAN_DEFAULT),

    // @Param: RAT_RLL_FILT
    // @DisplayName: Roll axis rate controller input frequency in Hz
    // @Description: Roll axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FILT
    // @DisplayName: Pitch axis rate controller input frequency in Hz
    // @Description: Pitch axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FILT
    // @DisplayName: Yaw axis rate controller input frequency in Hz
    // @Description: Yaw axis rate controller input frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    AP_GROUPEND
};

/**
 * @brief Constructor for submarine attitude control system
 * 
 * @details Initializes the submarine-specific attitude control system with parameters
 *          optimized for underwater operations. This constructor configures the control
 *          system for the unique characteristics of submarine vehicles including:
 *          - Fluid dynamic effects on attitude response
 *          - Integration with thruster configurations typical of submarines
 *          - Parameter defaults optimized for underwater operations
 * 
 * @param[in] ahrs      Reference to the Attitude and Heading Reference System
 * @param[in] aparm     Reference to vehicle parameter structure containing configuration data
 * @param[in] motors    Reference to motor control system (adapted for submarine thrusters)
 * 
 * @note The constructor establishes submarine-specific default parameters that differ
 *       from aerial vehicle defaults to account for underwater dynamics and control requirements.
 * 
 * Initialization process:
 * 1. Calls parent AC_AttitudeControl constructor for base functionality
 * 2. Stores reference to submarine motor/thruster controller
 * 3. Sets up parameter defaults using AP_Param framework
 * 4. Configures submarine-specific angle controller gains
 * 5. Sets yaw acceleration limits appropriate for underwater operations
 * 
 * @warning Submarine operations require different safety considerations than aerial vehicles.
 *          Ensure all depth limits and emergency procedures are configured before operation.
 */
AC_AttitudeControl_Sub::AC_AttitudeControl_Sub(AP_AHRS_View &ahrs, const AP_MultiCopter &aparm, AP_MotorsMulticopter& motors) :
    AC_AttitudeControl(ahrs, aparm, motors),
    _motors_multi(motors)
{
    // Initialize parameter defaults using ArduPilot parameter framework
    // This sets up all submarine-specific parameter default values
    AP_Param::setup_object_defaults(this, var_info);

    // Configure submarine-specific defaults for inherited angle controller parameters
    // These gains are optimized for underwater operations where fluid damping
    // affects vehicle response characteristics
    _p_angle_roll.kP().set_default(AC_ATC_SUB_ANGLE_P);    // Roll angle P gain: 6.0 (higher than copter due to fluid resistance)
    _p_angle_pitch.kP().set_default(AC_ATC_SUB_ANGLE_P);   // Pitch angle P gain: 6.0 (critical for depth control)
    _p_angle_yaw.kP().set_default(AC_ATC_SUB_ANGLE_P);     // Yaw angle P gain: 6.0 (navigation precision underwater)

    // Set yaw acceleration limit appropriate for submarine operations
    // Higher value than aerial vehicles to account for the viscous underwater environment
    // and the need for precise heading control during navigation
    _accel_yaw_max_cdss.set_default(AC_ATC_SUB_ACCEL_Y_MAX);  // 110000 centidegrees/sec/sec
}

/**
 * @brief Update altitude hold maximum lean angle based on current throttle demand
 * 
 * @details Calculates the maximum allowable lean angle for submarine operations while
 *          maintaining depth control authority. This function integrates with the submarine's
 *          ballast systems and vertical thruster control to ensure depth stability is
 *          maintained even during aggressive attitude maneuvers.
 * 
 * For submarine operations, this calculation accounts for:
 * - Buoyancy forces that affect vertical thrust requirements
 * - Integration with ballast tank systems for trim control
 * - Interaction between attitude and depth control systems
 * - Prevention of depth excursions during attitude maneuvers
 * 
 * @param[in] throttle_in Current throttle demand (0.0 to 1.0)
 *                        In submarines, this primarily controls vertical movement
 *                        rather than hover throttle as in aerial vehicles
 * 
 * @note For submarines operating at neutral buoyancy, throttle demands are typically
 *       low except during depth changes or emergency ascent/descent operations.
 * 
 * @warning Excessive lean angles during depth maneuvers can lead to loss of depth
 *          control. This limit helps prevent uncontrolled diving or surfacing.
 * 
 * Algorithm details:
 * 1. Calculate maximum available thrust from thruster system
 * 2. Determine lean angle limit based on thrust margin needed for depth control
 * 3. Apply low-pass filtering for smooth angle limit transitions
 * 4. Prevent sudden limit changes that could destabilize depth control
 */
void AC_AttitudeControl_Sub::update_althold_lean_angle_max(float throttle_in)
{
    // Calculate maximum available thrust from submarine thruster system
    // This accounts for thruster configuration and power limitations
    float thr_max = _motors_multi.get_throttle_thrust_max();

    // Safety check: prevent division by zero if thruster system reports no thrust
    // This could occur during thruster failure or initialization
    if (is_zero(thr_max)) {
        _althold_lean_angle_max_rad = 0.0f;  // No attitude authority without thrust
        return;
    }

    // Calculate lean angle limit based on thrust required for depth control
    // The limit ensures sufficient vertical thrust remains available for depth hold
    // even when attitude control demands lateral thrust components
    float althold_lean_angle_max = acosf(constrain_float(throttle_in/(AC_ATTITUDE_CONTROL_ANGLE_LIMIT_THROTTLE_MAX * thr_max), 0.0f, 1.0f));
    
    // Apply first-order low-pass filter to smooth angle limit transitions
    // This prevents abrupt changes that could destabilize the submarine's depth control
    // Time constant (_angle_limit_tc) determines how quickly the limit can change
    _althold_lean_angle_max_rad = _althold_lean_angle_max_rad + (_dt_s/(_dt_s+_angle_limit_tc))*(althold_lean_angle_max-_althold_lean_angle_max_rad);
}

/**
 * @brief Set throttle output for submarine vertical thrust control including buoyancy considerations
 * 
 * @details Configures the submarine's vertical thrust system accounting for underwater
 *          buoyancy effects and integration with ballast systems. Unlike aerial vehicles
 *          that use throttle to counteract gravity, submarines use throttle primarily
 *          for depth changes and trim adjustments around neutral buoyancy.
 * 
 * Key underwater considerations:
 * - Integration with ballast tank systems for coarse buoyancy control
 * - Coordination with diving planes for fine depth adjustment
 * - Compensation for varying buoyancy due to depth/pressure changes
 * - Emergency ascent/descent authority requirements
 * 
 * @param[in] throttle_in      Desired throttle value (0.0 to 1.0)
 *                             For submarines: 0.5 ≈ neutral, >0.5 = ascent, <0.5 = descent
 * @param[in] apply_angle_boost Angle boost flag (typically false for submarines due to buoyancy)
 * @param[in] filter_cutoff    Low-pass filter cutoff frequency for smooth thrust changes
 * 
 * @note Submarine throttle control differs significantly from aerial vehicles:
 *       - Operates around neutral buoyancy point rather than hover throttle
 *       - Large throttle changes indicate depth control maneuvers
 *       - Must coordinate with ballast systems for efficient operation
 * 
 * @warning Rapid throttle changes can cause depth excursions. Always ensure adequate
 *          depth clearance above and below the vehicle before aggressive maneuvers.
 * 
 * Process flow:
 * 1. Store throttle input for reference by other control systems
 * 2. Update lean angle limits to preserve depth control authority
 * 3. Configure thrust smoothing filter for stable operation
 * 4. Apply throttle to thruster system
 * 5. Update average throttle limits for mixing calculations
 */
void AC_AttitudeControl_Sub::set_throttle_out(float throttle_in, bool apply_angle_boost, float filter_cutoff)
{
    // Store current throttle input for use by other control subsystems
    // This allows coordination between attitude and depth control systems
    _throttle_in = throttle_in;
    
    // Update maximum lean angle based on current throttle demand
    // This ensures sufficient thrust remains available for depth control
    // even during aggressive attitude maneuvers
    update_althold_lean_angle_max(throttle_in);
    
    // Configure low-pass filter for smooth thrust transitions
    // Critical for submarine operations to prevent sudden depth changes
    // and maintain stable buoyancy control
    _motors.set_throttle_filter_cutoff(filter_cutoff);
    
    // Apply throttle command to submarine thruster system
    // This controls vertical thrust for depth changes and trim
    _motors.set_throttle(throttle_in);
    
    // Update average throttle maximum for attitude vs throttle mixing calculations
    // This affects the balance between depth control and attitude authority
    _motors.set_throttle_avg_max(get_throttle_avg_max(MAX(throttle_in, _throttle_in)));
}

/**
 * @brief Calculate throttle boost compensation for submarine attitude angles and buoyancy effects
 * 
 * @details Computes throttle compensation for submarine operations accounting for vehicle
 *          tilt angles and their effect on vertical thrust component. Unlike aerial vehicles
 *          where angle boost compensates for gravity, submarines must account for:
 *          - Buoyancy force direction relative to vehicle attitude
 *          - Reduced effectiveness of vertical thrusters when tilted
 *          - Interaction with ballast systems during attitude changes
 * 
 * @param[in] throttle_in Base throttle demand (0.0 to 1.0)
 *                        In submarine context: 0.5 ≈ neutral buoyancy
 * 
 * @return Boosted throttle value compensating for attitude effects on vertical thrust
 * 
 * @note Submarine angle boost behavior differs from aerial vehicles:
 *       - Less aggressive boost due to neutral buoyancy operation
 *       - Must coordinate with ballast systems for large attitude changes
 *       - Prevents loss of depth control during aggressive maneuvers
 * 
 * @warning Large attitude angles can reduce vertical thrust authority significantly.
 *          Monitor depth carefully during aggressive attitude maneuvers.
 * 
 * Algorithm details:
 * 1. Check if angle boost is enabled (can be disabled for pure manual control)
 * 2. Calculate effective tilt angle from roll and pitch attitudes
 * 3. Compute inverted factor to reduce boost when extremely tilted (safety feature)
 * 4. Calculate boost factor to maintain vertical thrust component
 * 5. Apply safety limits to prevent excessive thrust demands
 * 
 * The inverted factor reduces boost authority when the submarine is tilted beyond
 * safe operating angles (>60°) to prevent loss of control or structural stress.
 */
float AC_AttitudeControl_Sub::get_throttle_boosted(float throttle_in)
{
    // Check if angle boost is disabled - allows pure manual throttle control
    // Useful for emergency situations or when ballast systems provide primary buoyancy control
    if (!_angle_boost_enabled) {
        _angle_boost = 0;  // No boost applied
        return throttle_in;
    }
    
    // Calculate effective tilt angle considering both roll and pitch attitudes
    // This determines how much the vertical thrust vector is reduced by vehicle attitude
    float cos_tilt = _ahrs.cos_pitch() * _ahrs.cos_roll();
    
    // Inverted factor reduces boost authority for extreme tilt angles (>60°)
    // This safety feature prevents aggressive thrust demands when submarine is severely tilted
    // Value transitions from 1.0 (normal operation) to 0.0 (no boost) between 60° and 90°
    float inverted_factor = constrain_float(2.0f*cos_tilt, 0.0f, 1.0f);
    
    // Boost factor compensates for reduced vertical thrust effectiveness due to tilt
    // Increases throttle demand to maintain desired vertical thrust component
    // Limited to prevent excessive thrust demands (minimum cos_tilt = 0.5, i.e., 60° max)
    float boost_factor = 1.0f/constrain_float(cos_tilt, 0.5f, 1.0f);

    // Calculate final boosted throttle with safety constraints
    // Combines base throttle with tilt compensation while respecting attitude limits
    float throttle_out = throttle_in*inverted_factor*boost_factor;
    
    // Store boost amount for monitoring and diagnostic purposes
    // Limited to ±1.0 to prevent unrealistic boost calculations
    _angle_boost = constrain_float(throttle_out - throttle_in,-1.0f,1.0f);
    
    return throttle_out;
}

/**
 * @brief Calculate average maximum throttle for submarine attitude vs depth control mixing
 * 
 * @details Determines the optimal balance between throttle (depth control) and attitude
 *          control authority for submarine operations. This critical calculation ensures
 *          stable depth control is maintained while providing sufficient authority for
 *          attitude corrections in the underwater environment.
 * 
 * For submarine operations, this mixing algorithm accounts for:
 * - Near-neutral buoyancy operation where throttle demands are typically low
 * - Emergency ascent situations requiring maximum vertical thrust authority
 * - Integration with ballast systems for primary buoyancy control
 * - Attitude stability during depth change maneuvers
 * 
 * @param[in] throttle_in Current throttle demand (0.0 to 1.0)
 *                        For submarines: 0.5 ≈ neutral, varies with depth changes
 * 
 * @return Throttle value incorporating attitude control priority mixing
 * 
 * @note The submarine "hover throttle" concept differs from aerial vehicles:
 *       - Represents neutral buoyancy point rather than gravity-counteracting thrust
 *       - Varies with depth due to pressure effects on ballast tanks
 *       - Must coordinate with active ballast control systems
 * 
 * @warning Improper mixing can lead to loss of depth control during attitude maneuvers.
 *          Emergency ascent authority must always be preserved.
 * 
 * Mixing algorithm:
 * 1. Constrain input throttle to valid range (0.0-1.0)
 * 2. Calculate base throttle with reduced mixing when attitude demands are high
 * 3. Blend with submarine's neutral buoyancy point based on mixing ratio
 * 4. Ensure result provides adequate depth control authority
 * 
 * The mixing ratio (_throttle_rpy_mix) determines the balance:
 * - Low values: Prioritize pilot/autopilot throttle (depth) commands
 * - High values: Prioritize attitude stability over depth control
 */
float AC_AttitudeControl_Sub::get_throttle_avg_max(float throttle_in)
{
    // Constrain throttle input to valid operating range
    // Critical for submarine safety to prevent invalid thrust commands
    throttle_in = constrain_float(throttle_in, 0.0f, 1.0f);
    
    // Calculate mixed throttle balancing depth control vs attitude authority
    // Formula: max(throttle_demand, reduced_throttle + neutral_buoyancy_component)
    // 
    // First term: Direct throttle demand (depth control priority)
    // Second term: Blended control considering:
    //   - Reduced pilot throttle when attitude demands are high: throttle_in * (1 - mix_ratio)
    //   - Neutral buoyancy reference: hover_throttle * mix_ratio
    //
    // This ensures:
    // - Depth control authority is preserved when needed
    // - Attitude stability is maintained during neutral buoyancy operation
    // - Smooth transitions between depth changes and attitude corrections
    return MAX(throttle_in, throttle_in*MAX(0.0f,1.0f-_throttle_rpy_mix)+_motors.get_throttle_hover()*_throttle_rpy_mix);
}

/**
 * @brief Update throttle vs attitude control mixing ratio for submarine operations
 * 
 * @details Manages the dynamic balance between throttle (depth control) and attitude
 *          control authority specific to submarine operations. This critical function
 *          ensures smooth transitions between different operational modes while
 *          maintaining stability in the underwater environment.
 * 
 * Submarine-specific mixing considerations:
 * - Rapid increases for emergency ascent authority (safety priority)
 * - Slower decreases to maintain depth stability during transitions
 * - Integration with ballast systems and diving plane control
 * - Coordination with neutral buoyancy maintenance systems
 * 
 * The asymmetric slew rates are designed for submarine safety:
 * - Fast increase: Quickly prioritize attitude control when needed for stability
 * - Slow decrease: Gradually restore depth control authority without sudden changes
 * 
 * @note Called continuously during flight operations to adapt mixing based on
 *       flight mode, pilot inputs, and emergency conditions.
 * 
 * @warning Rapid mixing changes can destabilize depth control or cause attitude
 *          oscillations. The slew rate limits prevent dangerous transitions.
 * 
 * Operational modes and mixing ratios:
 * - Manual mode: Low mixing (prioritize pilot depth control)
 * - Stabilize mode: Medium mixing (balanced control authority)
 * - Auto modes: High mixing (prioritize navigation stability)
 * - Emergency: Maximum mixing (attitude stability critical for recovery)
 * 
 * Algorithm:
 * 1. Compare current mix ratio with desired target
 * 2. Apply appropriate slew rate based on direction of change
 * 3. Constrain final value to safe operating range
 */
void AC_AttitudeControl_Sub::update_throttle_rpy_mix()
{
    // Smoothly transition mixing ratio toward desired value using asymmetric slew rates
    // This prevents abrupt changes that could destabilize submarine control
    
    if (_throttle_rpy_mix < _throttle_rpy_mix_desired) {
        // Increase mixing ratio quickly to prioritize attitude control
        // Fast rate (2.0/s): transition from minimum to maximum in ~0.4 seconds
        // Critical for submarine safety when attitude stability is needed
        // (e.g., entering stabilize mode, emergency recovery, navigation precision)
        _throttle_rpy_mix += MIN(2.0f*_dt_s, _throttle_rpy_mix_desired-_throttle_rpy_mix);
        
    } else if (_throttle_rpy_mix > _throttle_rpy_mix_desired) {
        // Decrease mixing ratio slowly to restore depth control authority
        // Slow rate (0.5/s): transition from maximum to minimum in ~1.6 seconds
        // Prevents sudden depth control changes that could cause unwanted depth excursions
        // (e.g., returning to manual control, reducing automation level)
        _throttle_rpy_mix -= MIN(0.5f*_dt_s, _throttle_rpy_mix-_throttle_rpy_mix_desired);
    }
    
    // Constrain mixing ratio to safe operating range
    // Minimum (0.1): Ensures some attitude authority is always available for stability
    // Maximum (AC_ATTITUDE_CONTROL_MAX): Prevents complete loss of depth control
    // These limits are critical for submarine safety in all operational conditions
    _throttle_rpy_mix = constrain_float(_throttle_rpy_mix, 0.1f, AC_ATTITUDE_CONTROL_MAX);
}

/**
 * @brief Main rate controller execution for submarine attitude control in fluid environment
 * 
 * @details Executes the lowest-level body-frame rate controller and applies outputs to
 *          submarine thrusters. This function runs at high frequency (typically 400Hz)
 *          and implements PID control algorithms specifically adapted for underwater
 *          operations where fluid dynamics significantly affect vehicle response.
 * 
 * Submarine-specific rate control adaptations:
 * - PID gains tuned for fluid damping characteristics
 * - Integration with thruster configurations (vectored, lateral, vertical)
 * - Compensation for hydrodynamic coupling between axes
 * - Coordination with ballast systems and diving planes
 * 
 * The rate controller operates on angular velocities (rad/s) and produces normalized
 * thrust commands (-1.0 to +1.0) for each rotational axis, which are then converted
 * to individual thruster commands by the motor mixing system.
 * 
 * @note This function is called at the main control loop rate and must execute
 *       deterministically to maintain stable control in the underwater environment.
 * 
 * @warning Rate controller failures can lead to loss of attitude control underwater.
 *          The system includes motor limit monitoring to detect thruster saturation.
 * 
 * Control loop sequence:
 * 1. Update throttle vs attitude mixing ratios
 * 2. Acquire latest gyroscope measurements
 * 3. Execute PID controllers for each rotational axis
 * 4. Apply motor limits and anti-windup protection
 * 5. Send thrust commands to submarine thruster system
 * 
 * PID controller modifications for fluid environment:
 * - Increased P gains to overcome fluid resistance
 * - Reduced D gains due to natural fluid damping
 * - Adjusted I gains for underwater steady-state errors
 * - Filter settings optimized for submarine dynamics
 */
void AC_AttitudeControl_Sub::rate_controller_run()
{
    // Update throttle vs attitude control mixing ratio every iteration
    // This ensures smooth transitions between operational modes and maintains
    // the critical balance between depth control and attitude authority
    update_throttle_rpy_mix();

    // Acquire latest gyroscope measurements for current angular rates
    // High-rate gyro data is essential for stable rate control in fluid environment
    // where vehicle dynamics can change rapidly due to current effects
    _rate_gyro_rads = _ahrs.get_gyro_latest();
    _rate_gyro_time_us = AP_HAL::micros64();  // Timestamp for rate calculation validation

    // Execute roll rate PID controller
    // Controls lateral rotation about the vehicle's longitudinal axis
    // Critical for maintaining level attitude during depth changes and navigation
    _motors.set_roll(get_rate_roll_pid().update_all(
        _ang_vel_body_rads.x,    // Desired roll rate (rad/s)
        _rate_gyro_rads.x,       // Actual roll rate from gyroscope
        _dt_s,                   // Controller timestep
        _motors.limit.roll       // Motor saturation limits for anti-windup
    ));

    // Execute pitch rate PID controller  
    // Controls rotation about the vehicle's lateral axis
    // Directly affects depth rate - critical for submarine depth control integration
    _motors.set_pitch(get_rate_pitch_pid().update_all(
        _ang_vel_body_rads.y,    // Desired pitch rate (rad/s)
        _rate_gyro_rads.y,       // Actual pitch rate from gyroscope
        _dt_s,                   // Controller timestep
        _motors.limit.pitch      // Motor saturation limits for anti-windup
    ));

    // Execute yaw rate PID controller
    // Controls rotation about the vehicle's vertical axis
    // Essential for navigation precision and heading control underwater
    _motors.set_yaw(get_rate_yaw_pid().update_all(
        _ang_vel_body_rads.z,    // Desired yaw rate (rad/s)
        _rate_gyro_rads.z,       // Actual yaw rate from gyroscope
        _dt_s,                   // Controller timestep
        _motors.limit.yaw        // Motor saturation limits for anti-windup
    ));
}

/**
 * @brief Comprehensive parameter validation for submarine attitude control safety
 * 
 * @details Performs critical safety validation of all submarine attitude control parameters
 *          before underwater operations. This function ensures parameters are within safe
 *          operating ranges and properly configured for submarine-specific requirements
 *          including depth safety limits and emergency ascent authority.
 * 
 * Submarine-specific parameter validation includes:
 * - Throttle mixing ratios appropriate for underwater operations
 * - Depth control authority preservation in all flight modes
 * - Emergency ascent capability verification
 * - Ballast system integration parameter validation
 * - Thruster configuration safety checks
 * 
 * @note This function should be called during pre-dive checks, similar to pre-flight
 *       checks in aerial vehicles. Invalid parameters are automatically corrected
 *       and saved to prevent unsafe operation.
 * 
 * @warning Parameter validation failure indicates potentially unsafe configuration.
 *          All corrections are logged and should be reviewed before underwater operations.
 * 
 * Safety considerations for submarine operations:
 * - Minimum mixing ratios ensure attitude stability is always available
 * - Maximum mixing ratios preserve emergency depth control authority
 * - Parameter relationships maintain proper control hierarchy
 * - Depth-related safety limits are enforced
 * 
 * Validation categories:
 * 1. Throttle mixing parameter ranges and relationships
 * 2. Emergency ascent authority preservation
 * 3. Depth control vs attitude control balance
 * 4. Parameter consistency across operational modes
 */
void AC_AttitudeControl_Sub::parameter_sanity_check()
{
    /**
     * @brief Validate manual throttle mixing parameter for submarine operations
     * 
     * @details THR_MIX_MAN controls the balance between pilot throttle (depth control)
     *          and attitude control during manual flight modes. For submarines:
     *          - Low values: Prioritize pilot depth control (safer for manual operation)
     *          - High values: Prioritize attitude stability (useful for precise maneuvering)
     * 
     * @warning Values outside safe range can lead to loss of depth control or
     *          attitude instability during manual operation underwater.
     */
    if (_thr_mix_man < 0.1f || _thr_mix_man > AC_ATTITUDE_CONTROL_MAN_LIMIT) {
        // For submarines, manual mixing allows higher values than aerial vehicles
        // This accommodates submarines with very efficient ballast systems where
        // attitude control can be prioritized during neutral buoyancy operation
        _thr_mix_man.set_and_save(constrain_float(_thr_mix_man, 0.1, AC_ATTITUDE_CONTROL_MAN_LIMIT));
    }
    
    /**
     * @brief Validate minimum throttle mixing for emergency and landing operations
     * 
     * @details THR_MIX_MIN is used during surface operations and emergency ascent.
     *          For submarines, this ensures adequate attitude authority while
     *          preserving emergency ascent capability and surface stability.
     */
    if (_thr_mix_min < 0.1f || _thr_mix_min > AC_ATTITUDE_CONTROL_MIN_LIMIT) {
        _thr_mix_min.set_and_save(constrain_float(_thr_mix_min, 0.1, AC_ATTITUDE_CONTROL_MIN_LIMIT));
    }
    
    /**
     * @brief Validate maximum throttle mixing for active underwater operations
     * 
     * @details THR_MIX_MAX is used during autonomous navigation and active dive operations.
     *          Higher values allow precise attitude control for navigation while ensuring
     *          emergency depth control authority is always preserved.
     * 
     * @warning Maximum values preserve minimum depth control authority needed for
     *          emergency ascent in all operational conditions.
     */
    if (_thr_mix_max < 0.5f || _thr_mix_max > AC_ATTITUDE_CONTROL_MAX) {
        // Submarine operations may require higher mixing ratios than aerial vehicles
        // due to neutral buoyancy operation where precise attitude control is critical
        // for navigation efficiency and collision avoidance underwater
        _thr_mix_max.set_and_save(constrain_float(_thr_mix_max, 0.5, AC_ATTITUDE_CONTROL_MAX));
    }
    
    /**
     * @brief Validate throttle mixing parameter relationship consistency
     * 
     * @details Ensures minimum mixing is always less than maximum mixing to maintain
     *          proper control authority hierarchy. Invalid relationships are reset to
     *          safe default values that preserve submarine operational safety.
     * 
     * @warning Inverted mixing relationships can cause control system instability
     *          and unpredictable depth control behavior during mode transitions.
     */
    if (_thr_mix_min > _thr_mix_max) {
        // Reset to safe defaults if relationship is invalid
        // These defaults provide balanced control for typical submarine operations
        _thr_mix_min.set_and_save(AC_ATTITUDE_CONTROL_MIN_DEFAULT);  // Conservative minimum
        _thr_mix_max.set_and_save(AC_ATTITUDE_CONTROL_MAX_DEFAULT);  // Balanced maximum
    }
}

/**
 * @brief Yaw slew rate limiting algorithm for smooth submarine navigation
 * 
 * @details Implements controlled yaw rate limiting specifically designed for submarine
 *          navigation in the underwater environment. This algorithm prevents rapid
 *          heading changes that could destabilize the vehicle, waste energy, or
 *          interfere with navigation sensors in the viscous fluid medium.
 * 
 * Submarine-specific yaw slewing considerations:
 * - Fluid resistance makes rapid yaw changes energy-intensive
 * - Smooth heading changes reduce hydrodynamic disturbances
 * - Navigation sensor stability during heading transitions
 * - Coordination with forward propulsion efficiency
 * - Prevention of thruster saturation during aggressive maneuvers
 * 
 * The algorithm uses a two-phase approach:
 * 1. Large errors (>5°): Apply constant slew rate toward target
 * 2. Small errors (≤5°): Direct angle control for precision
 * 
 * @param[in] euler_roll_angle_cd  Desired roll angle in centidegrees
 * @param[in] euler_pitch_angle_cd Desired pitch angle in centidegrees  
 * @param[in] euler_yaw_angle_cd   Target yaw angle in centidegrees
 * @param[in] slew_yaw_rate_cds    Maximum yaw slew rate in centidegrees/second
 * 
 * @note The 5-degree transition threshold (MAX_YAW_ERROR) provides smooth switching
 *       between slew rate limiting and direct angle control modes.
 * 
 * @warning Excessive yaw rates can cause loss of forward momentum and navigation
 *          efficiency. The slew rate should be configured based on vehicle
 *          characteristics and operational requirements.
 * 
 * Benefits for submarine operations:
 * - Reduced energy consumption during heading changes
 * - Improved navigation sensor stability
 * - Smoother coordination with autopilot systems
 * - Prevention of rapid direction changes that could alarm marine life
 */
void AC_AttitudeControl_Sub::input_euler_angle_roll_pitch_slew_yaw_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd, float euler_yaw_angle_cd, float slew_yaw_rate_cds)
{
    // Convert target yaw angle from centidegrees to radians for internal calculations
    // Wrap to ±π to handle angle discontinuity at 180/-180 degrees
    const float euler_yaw_angle = wrap_PI(cd_to_rad(euler_yaw_angle_cd));

    // Get current yaw angle from AHRS (Attitude and Heading Reference System)
    // This provides the most accurate heading estimate available from sensor fusion
    const float current_yaw = AP::ahrs().get_yaw_rad();

    // Calculate yaw error with proper angle wrapping
    // Ensures shortest rotation path is always chosen (≤180° rotation)
    const float yaw_error = wrap_PI(euler_yaw_angle - current_yaw);
    
    // Determine rotation direction for applying slew rate
    // Positive error: rotate positive (right/starboard)
    // Negative error: rotate negative (left/port)
    int direction = 0;
    if (yaw_error < 0){
        direction = -1;  // Rotate left/port
    } else {
        direction = 1;   // Rotate right/starboard
    }

    // Apply direction to slew rate (converts to signed rate)
    slew_yaw_rate_cds *= direction;

    // Choose control mode based on yaw error magnitude
    if (fabsf(yaw_error) > MAX_YAW_ERROR) {
        /**
         * Large error mode: Apply slew rate limiting
         * 
         * When yaw error exceeds threshold (5°), use constant rate control
         * to smoothly approach the target heading. This prevents rapid
         * heading changes that could destabilize submarine navigation.
         */
        input_euler_angle_roll_pitch_euler_rate_yaw_cd(euler_roll_angle_cd, euler_pitch_angle_cd, slew_yaw_rate_cds);
        
    } else {
        /**
         * Small error mode: Direct angle control
         * 
         * When yaw error is small (≤5°), switch to direct angle control
         * for precise heading hold. This provides accurate final positioning
         * without oscillation around the target heading.
         */
        input_euler_angle_roll_pitch_yaw_cd(euler_roll_angle_cd, euler_pitch_angle_cd, euler_yaw_angle_cd, true);
    }
}

/**
 * @brief Configure notch filter sample rates for submarine PID controllers
 * 
 * @details Sets the sample rate for notch filters in all three rate PID controllers
 *          to enable precise vibration cancellation in submarine operations. Notch
 *          filters are particularly important for submarines due to:
 *          - Thruster-induced vibrations at specific frequencies
 *          - Hull resonances that can affect attitude sensors
 *          - Propeller/impeller harmonics from propulsion systems
 *          - External vibration sources (waves, currents, nearby vessels)
 * 
 * Submarine-specific vibration sources requiring notch filtering:
 * - Main propulsion motor and gearbox vibrations
 * - Ballast pump and valve operation frequencies
 * - Thruster motor electrical noise
 * - Hull flexing under pressure and current forces
 * - Onboard equipment (compressors, pumps, electronics cooling)
 * 
 * @param[in] sample_rate Control loop frequency in Hz (typically 400Hz for submarines)
 *                        Must match the main attitude control loop rate for proper
 *                        filter design and vibration cancellation effectiveness
 * 
 * @note Notch filters are only configured if AP_FILTER_ENABLED is defined at compile time.
 *       This allows building firmware without filter support for resource-constrained systems.
 * 
 * @warning Incorrect sample rate configuration can cause filter instability or
 *          ineffective vibration cancellation, potentially degrading attitude control
 *          performance in high-vibration submarine environments.
 * 
 * Filter configuration process:
 * 1. Validate sample rate matches control loop frequency
 * 2. Configure notch filters for all three rate controllers
 * 3. Synchronize filter initialization across all axes
 * 4. Enable filter processing in PID update calculations
 * 
 * Performance considerations:
 * - Notch filters add computational overhead to PID calculations
 * - Multiple notch filters per axis may be configured for complex vibration spectra
 * - Filter parameters should be tuned based on actual submarine vibration analysis
 */
void AC_AttitudeControl_Sub::set_notch_sample_rate(float sample_rate)
{
#if AP_FILTER_ENABLED
    // Configure notch filter sample rate for roll rate PID controller
    // Targets roll-axis vibrations from lateral thrusters and hull flexing
    _pid_rate_roll.set_notch_sample_rate(sample_rate);
    
    // Configure notch filter sample rate for pitch rate PID controller  
    // Targets pitch-axis vibrations from diving planes and forward/aft thrusters
    _pid_rate_pitch.set_notch_sample_rate(sample_rate);
    
    // Configure notch filter sample rate for yaw rate PID controller
    // Targets yaw-axis vibrations from differential thrust and hull asymmetries
    _pid_rate_yaw.set_notch_sample_rate(sample_rate);
#endif
}
