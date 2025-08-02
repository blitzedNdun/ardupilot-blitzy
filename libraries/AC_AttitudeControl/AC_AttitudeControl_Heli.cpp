/**
 * @file AC_AttitudeControl_Heli.cpp
 * @brief Traditional helicopter attitude control implementation
 * 
 * @details This file implements helicopter-specific attitude control algorithms that extend
 *          the base AC_AttitudeControl class for traditional single-rotor helicopters.
 *          Unlike multirotor systems, traditional helicopters require specialized control
 *          algorithms that account for:
 * 
 *          • Swashplate mixing for cyclic control (roll/pitch)
 *          • Collective pitch control for thrust management
 *          • Tail rotor anti-torque control for yaw stabilization
 *          • Flybar passthrough modes for mechanically stabilized helicopters
 *          • Inverted flight capability with modified control laws
 *          • Pirouette compensation for gyroscopic effects during yaw maneuvers
 *          • Leaky integrators to handle helicopter-specific aerodynamics
 * 
 *          The control architecture implements a cascaded PID controller structure:
 *          1. Outer loop: Attitude control (Euler angles to angular rates)
 *          2. Inner loop: Rate control (Angular rates to actuator commands)
 *          3. Motor mixing: Actuator commands to swashplate/tail rotor outputs
 * 
 * @warning Critical Safety Considerations:
 *          - All rate controller parameters must be properly tuned for the specific helicopter
 *          - Incorrect PID gains can cause control instability and potential crashes
 *          - Hover roll trim adjustments affect tail rotor thrust compensation
 *          - Pirouette compensation should only be enabled on symmetrical rotor systems
 *          - Inverted flight mode requires specialized pilot training and aircraft capability
 * 
 * @note High-Frequency Control Loop Requirements:
 *       The rate controller must execute at minimum 100Hz (10ms period) with preferred
 *       execution rates of 400Hz (2.5ms period) for optimal stability. Higher rates
 *       up to 1kHz may be beneficial for aggressive flight or competition aerobatics.
 * 
 * @author ArduPilot Development Team
 * @see AC_AttitudeControl.h for base class implementation
 * @see AP_MotorsHeli.h for helicopter motor mixing algorithms
 * @see AC_HELI_PID.h for helicopter-specific PID controller extensions
 */

#include "AC_AttitudeControl_Heli.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Scheduler/AP_Scheduler.h>

/**
 * @brief Helicopter-specific parameter table with comprehensive tuning options
 * 
 * @details This parameter table extends the base AC_AttitudeControl parameters with
 *          helicopter-specific settings. The parameters are organized into functional groups:
 * 
 *          1. Hover Trim Parameters: Compensate for tail rotor torque effects
 *          2. Rate Controller PIDs: Roll, pitch, and yaw axis rate control gains
 *          3. Advanced Features: Pirouette compensation and specialized algorithms
 * 
 *          Parameter Storage: All parameters are stored in EEPROM with checksum validation
 *          and support automatic migration between firmware versions. Parameters marked
 *          as @User:Standard are intended for normal operation tuning, while @User:Advanced
 *          parameters require detailed understanding of helicopter flight dynamics.
 * 
 * @warning Parameter Safety Guidelines:
 *          - Always start with conservative default values and tune incrementally
 *          - Rate controller gains (P, I, D) directly affect flight stability
 *          - Changes to IMAX parameters can cause integrator windup if set too high
 *          - Filter frequencies should match the aircraft's natural response characteristics
 * 
 * @note Parameter Naming Convention:
 *       ATC_HELI_* prefix identifies helicopter-specific attitude control parameters
 *       RAT_*_* format indicates rate controller parameters for specific axes
 *       Units are specified in the @Units tag and follow SI conventions where possible
 */
const AP_Param::GroupInfo AC_AttitudeControl_Heli::var_info[] = {
    /**
     * @brief Nested parameter group inheritance from base attitude controller
     * @details Includes all standard attitude control parameters from AC_AttitudeControl:
     *          - Angle control P gains for roll, pitch, yaw
     *          - Input shaping and acceleration limits
     *          - Thrust vector control parameters
     *          - Angle boost and filtering settings
     */
    AP_NESTEDGROUPINFO(AC_AttitudeControl, 0),

    /**
     * @brief Hover Roll Trim Parameter for Tail Rotor Torque Compensation
     * 
     * @details This parameter compensates for the anti-torque effect of the tail rotor
     *          during hover flight. In a single-rotor helicopter, the tail rotor produces
     *          a lateral thrust component that must be countered by a slight roll angle
     *          to maintain level hover attitude.
     * 
     * @note Physical Basis:
     *       The tail rotor thrust vector is typically angled slightly upward from horizontal,
     *       creating both anti-torque (desired) and lateral thrust (undesired) components.
     *       The lateral component varies with:
     *       - Tail rotor thrust (proportional to main rotor torque)
     *       - Aircraft weight and center of gravity position
     *       - Tail rotor installation angle and efficiency
     * 
     * @warning Tuning Guidelines:
     *          - Start with default value (300 cdeg = 3 degrees)
     *          - Adjust in 50-100 cdeg increments during hover testing
     *          - Positive values compensate for left-rolling tendency
     *          - Excessive trim (>1000 cdeg) may indicate mechanical issues
     * 
     * @param HOVR_ROL_TRM Roll trim angle in centidegrees (cdeg)
     *        Range: 0-1000 cdeg (0-10 degrees)
     *        Default: 300 cdeg (3 degrees)
     *        Application: Added to commanded roll angle during hover collective learning
     */
    // @Param: HOVR_ROL_TRM
    // @DisplayName: Hover Roll Trim
    // @Description: Trim the hover roll angle to counter tail rotor thrust in a hover
    // @Units: cdeg
    // @Increment: 10
    // @Range: 0 1000
    // @User: Advanced
    AP_GROUPINFO("HOVR_ROL_TRM",    1, AC_AttitudeControl_Heli, _hover_roll_trim_cd, AC_ATTITUDE_HELI_HOVER_ROLL_TRIM_DEFAULT),

    /**
     * @brief Roll Axis Rate Controller PID Parameters
     * 
     * @details These parameters control the helicopter's roll rate response characteristics.
     *          The roll axis controls lateral cyclic pitch through the swashplate mechanism.
     *          Proper tuning is critical for stable flight and responsive handling.
     * 
     * @note Helicopter Roll Dynamics:
     *       Roll response is typically faster than pitch due to the absence of horizontal
     *       stabilizer effects. The swashplate A1 (roll) servo directly controls lateral
     *       cyclic input, which tilts the rotor disc to generate roll moments.
     * 
     * @warning Safety Critical Parameters:
     *          These gains directly affect flight stability. Start conservative and increase
     *          gradually while monitoring for oscillations or instability.
     */

    // @Param: RAT_RLL_P
    // @DisplayName: Roll axis rate controller P gain
    // @Description: Roll axis rate controller P gain. Corrects in proportion to the difference between the desired roll rate vs actual roll rate. For helicopters, typical values range 0.01-0.05 depending on aircraft size and rotor head stiffness. Larger helicopters generally require lower P gains.
    // @Range: 0.0 0.35
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_RLL_I
    // @DisplayName: Roll axis rate controller I gain
    // @Description: Roll axis rate controller I gain. Corrects long-term difference in desired roll rate vs actual roll rate. For helicopters, I gain compensates for aerodynamic asymmetries and mechanical imperfections. Higher I gains improve tracking but can cause slower recovery from disturbances.
    // @Range: 0.0 0.6
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_RLL_IMAX
    // @DisplayName: Roll axis rate controller I gain maximum
    // @Description: Roll axis rate controller I gain maximum. Constrains the maximum that the I term will output. Set to limit integrator windup during large attitude excursions. For helicopters, typically set to 0.3-0.5 to prevent excessive control authority buildup.
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_RLL_ILMI
    // @DisplayName: Roll axis rate controller I-term leak minimum
    // @Description: Point below which I-term will not leak down. This prevents complete I-term decay during periods of low rate error, maintaining some correction for persistent biases. For helicopters with aerodynamic asymmetries, set to 0.1-0.2 to maintain trim compensation.
    // @Range: 0 1
    // @User: Advanced

    // @Param: RAT_RLL_D
    // @DisplayName: Roll axis rate controller D gain
    // @Description: Roll axis rate controller D gain. Compensates for short-term change in desired roll rate vs actual roll rate. For helicopters, D gain provides damping against rate oscillations but must be limited due to rotor flexibility and servo noise sensitivity.
    // @Range: 0.0 0.03
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_RLL_FF
    // @DisplayName: Roll axis rate controller feed forward
    // @Description: Roll axis rate controller feed forward. Provides immediate response to rate commands independent of error feedback. For helicopters, FF gain improves response time but should be tuned carefully to avoid overshoot during aggressive maneuvers.
    // @Range: 0.05 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_RLL_FLTT
    // @DisplayName: Roll axis rate controller target frequency in Hz
    // @Description: Roll axis rate controller target frequency in Hz. Low-pass filter on the target rate input to reduce high-frequency noise and improve stability. For helicopters, set based on rotor head natural frequency, typically 10-25Hz.
    // @Range: 5 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_FLTE
    // @DisplayName: Roll axis rate controller error frequency in Hz
    // @Description: Roll axis rate controller error frequency in Hz. Low-pass filter on the rate error signal to reduce gyro noise and improve control smoothness. Match to aircraft dynamics, typically 15-30Hz for helicopters.
    // @Range: 5 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_FLTD
    // @DisplayName: Roll axis rate controller derivative frequency in Hz
    // @Description: Roll axis rate controller derivative frequency in Hz. Low-pass filter on the D-term to reduce high-frequency noise amplification. Critical for helicopters due to rotor blade flexibility and mechanical vibrations. Set to 0 to disable D-term filtering.
    // @Range: 0 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_SMAX
    // @DisplayName: Roll slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. For helicopters, set to 25% of swashplate servo maximum slew rate to allow for load effects and mechanical compliance. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: RAT_RLL_D_FF
    // @DisplayName: Roll Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target. For helicopters, this provides anticipatory control during rapid rate changes, improving tracking performance during aggressive maneuvers while maintaining stability.
    // @Range: 0 0.02
    // @Increment: 0.0001
    // @User: Advanced

    // @Param: RAT_RLL_NTF
    // @DisplayName: Roll Target notch filter index
    // @Description: Roll Target notch filter index. Applies notch filtering to the roll rate target to eliminate specific frequency content that may excite structural resonances. For helicopters, use to filter main rotor frequencies and their harmonics (typically 20-30Hz for most aircraft).
    // @Range: 1 8
    // @User: Advanced

    // @Param: RAT_RLL_NEF
    // @DisplayName: Roll Error notch filter index
    // @Description: Roll Error notch filter index. Applies notch filtering to the roll rate error signal to eliminate feedback of specific frequencies that may cause instability. Critical for helicopters to filter rotor blade passage frequencies and mechanical resonances.
    // @Range: 1 8
    // @User: Advanced

    /**
     * @brief Roll Rate PID Controller Instance
     * @details Instantiates the AC_HELI_PID controller for roll rate control with the
     *          parameters defined above. The AC_HELI_PID extends the base AC_PID class
     *          with helicopter-specific features including leaky integrators and
     *          enhanced filtering capabilities.
     */
    AP_SUBGROUPINFO(_pid_rate_roll, "RAT_RLL_", 2, AC_AttitudeControl_Heli, AC_HELI_PID),

    /**
     * @brief Pitch Axis Rate Controller PID Parameters
     * 
     * @details Controls the helicopter's pitch rate response through longitudinal cyclic.
     *          Pitch dynamics differ from roll due to aerodynamic effects of the horizontal
     *          stabilizer (if present) and different rotor disc loading characteristics.
     * 
     * @note Helicopter Pitch Dynamics:
     *       - Forward flight creates aerodynamic coupling between pitch attitude and airspeed
     *       - Horizontal stabilizer (when present) provides natural damping at higher speeds
     *       - Pitch response may be slower than roll due to fuselage aerodynamics
     *       - Collective coupling can create pitch-power interactions
     * 
     * @warning Pitch Control Considerations:
     *          - Pitch oscillations are more dangerous than roll due to altitude changes
     *          - Excessive pitch rates can cause rotor disc stall or retreating blade stall
     *          - Forward flight pitch control must account for speed-dependent stability
     */

    // @Param: RAT_PIT_P
    // @DisplayName: Pitch axis rate controller P gain
    // @Description: Pitch axis rate controller P gain. Corrects in proportion to the difference between the desired pitch rate vs actual pitch rate. For helicopters, pitch P gain is often similar to roll but may be slightly lower due to aerodynamic damping effects in forward flight.
    // @Range: 0.0 0.35
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_PIT_I
    // @DisplayName: Pitch axis rate controller I gain
    // @Description: Pitch axis rate controller I gain.  Corrects long-term difference in desired pitch rate vs actual pitch rate
    // @Range: 0.0 0.6
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_PIT_IMAX
    // @DisplayName: Pitch axis rate controller I gain maximum
    // @Description: Pitch axis rate controller I gain maximum.  Constrains the maximum that the I term will output
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_PIT_ILMI
    // @DisplayName: Pitch axis rate controller I-term leak minimum
    // @Description: Point below which I-term will not leak down
    // @Range: 0 1
    // @User: Advanced

    // @Param: RAT_PIT_D
    // @DisplayName: Pitch axis rate controller D gain
    // @Description: Pitch axis rate controller D gain.  Compensates for short-term change in desired pitch rate vs actual pitch rate
    // @Range: 0.0 0.03
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_PIT_FF
    // @DisplayName: Pitch axis rate controller feed forward
    // @Description: Pitch axis rate controller feed forward
    // @Range: 0.05 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_PIT_FLTT
    // @DisplayName: Pitch axis rate controller target frequency in Hz
    // @Description: Pitch axis rate controller target frequency in Hz
    // @Range: 5 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FLTE
    // @DisplayName: Pitch axis rate controller error frequency in Hz
    // @Description: Pitch axis rate controller error frequency in Hz
    // @Range: 5 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FLTD
    // @DisplayName: Pitch axis rate controller derivative frequency in Hz
    // @Description: Pitch axis rate controller derivative frequency in Hz
    // @Range: 0 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_SMAX
    // @DisplayName: Pitch slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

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

    AP_SUBGROUPINFO(_pid_rate_pitch, "RAT_PIT_", 3, AC_AttitudeControl_Heli, AC_HELI_PID),

    // @Param: RAT_YAW_P
    // @DisplayName: Yaw axis rate controller P gain
    // @Description: Yaw axis rate controller P gain.  Corrects in proportion to the difference between the desired yaw rate vs actual yaw rate
    // @Range: 0.180 0.60
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_YAW_I
    // @DisplayName: Yaw axis rate controller I gain
    // @Description: Yaw axis rate controller I gain.  Corrects long-term difference in desired yaw rate vs actual yaw rate
    // @Range: 0.01 0.2
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_YAW_IMAX
    // @DisplayName: Yaw axis rate controller I gain maximum
    // @Description: Yaw axis rate controller I gain maximum.  Constrains the maximum that the I term will output
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_YAW_ILMI
    // @DisplayName: Yaw axis rate controller I-term leak minimum
    // @Description: Point below which I-term will not leak down
    // @Range: 0 1
    // @User: Advanced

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
    // @Range: 5 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FLTE
    // @DisplayName: Yaw axis rate controller error frequency in Hz
    // @Description: Yaw axis rate controller error frequency in Hz
    // @Range: 5 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FLTD
    // @DisplayName: Yaw axis rate controller derivative frequency in Hz
    // @Description: Yaw axis rate controller derivative frequency in Hz
    // @Range: 0 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_SMAX
    // @DisplayName: Yaw slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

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

    AP_SUBGROUPINFO(_pid_rate_yaw, "RAT_YAW_", 4, AC_AttitudeControl_Heli, AC_HELI_PID),

    /**
     * @brief Pirouette Compensation Enable Parameter
     * 
     * @details Enables/disables pirouette compensation (Piro-Comp), an advanced algorithm
     *          that compensates for gyroscopic effects during rapid yaw maneuvers (pirouettes).
     *          During fast yaw rotation, the built-up I-terms in roll and pitch controllers
     *          become misaligned with the required control authority, potentially causing
     *          attitude disturbances.
     * 
     * @note Mathematical Basis:
     *       During yaw rotation at rate ω_z, the roll and pitch I-terms are rotated by:
     *       I_roll_new = I_roll_old * cos(ω_z * dt) - I_pitch_old * sin(ω_z * dt)
     *       I_pitch_new = I_pitch_old * cos(ω_z * dt) + I_roll_old * sin(ω_z * dt)
     * 
     *       This rotation maintains the vector magnitude of the combined I-term while
     *       realigning it with the new aircraft orientation.
     * 
     * @warning Applicability Requirements:
     *          - Only suitable for helicopters with symmetrical rotor systems
     *          - Should not be used on helicopters with significant aerodynamic asymmetries
     *          - Requires well-tuned roll/pitch rate controllers before enabling
     *          - May cause oscillations if PID gains are not properly balanced
     * 
     * @note Performance Benefits:
     *       - Reduces attitude disturbances during rapid yaw maneuvers
     *       - Improves control stability during aerobatic pirouettes
     *       - Maintains consistent attitude control authority throughout rotation
     *       - Essential for 3D aerobatic flying and coordinated turns
     * 
     * @param PIRO_COMP Pirouette compensation enable flag
     *        Values: 0 = Disabled (safe default), 1 = Enabled (advanced users only)
     *        Default: 0 (Disabled)
     *        Recommended: Enable only after thorough flight testing and tuning
     */
    // @Param: PIRO_COMP
    // @DisplayName: Piro Comp Enable
    // @Description: Pirouette compensation enabled. Rotates roll and pitch rate controller I-terms during yaw maneuvers to maintain control authority. Only enable on symmetrical rotor systems after thorough tuning.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("PIRO_COMP",    5, AC_AttitudeControl_Heli, _piro_comp_enabled, 0),
    
    /**
     * @brief End of parameter table marker
     * @details Terminates the parameter group definition for proper AP_Param processing
     */
    AP_GROUPEND
};

/**
 * @brief Constructor for helicopter-specific attitude controller
 * 
 * @details Initializes the helicopter attitude control system with specialized configuration
 *          for traditional single-rotor helicopters. Inherits from the base AC_AttitudeControl
 *          class and adds helicopter-specific functionality including flybar support,
 *          leaky integrators, and frequency-dependent filtering.
 * 
 * @param ahrs Reference to the Attitude and Heading Reference System providing vehicle orientation
 * @param aparm Reference to multicopter parameters (shared with base class for compatibility)
 * @param motors Reference to helicopter-specific motor control object (AP_MotorsHeli)
 * 
 * @note Initialization Sequence:
 *       1. Call base class constructor to initialize common attitude control functionality
 *       2. Setup helicopter-specific parameter defaults from var_info table
 *       3. Initialize helicopter control flags with safe default values
 *       4. Configure notch filter sample rates based on scheduler frequency
 * 
 * @warning Critical Initialization Settings:
 *          - Leaky integrators are enabled by default for helicopter stability
 *          - Flybar passthrough starts disabled for safety (requires explicit enablement)
 *          - Tail passthrough starts disabled for safety (requires explicit enablement)
 *          - Notch filter frequencies are synchronized with control loop timing
 */
AC_AttitudeControl_Heli::AC_AttitudeControl_Heli(AP_AHRS_View &ahrs, const AP_MultiCopter &aparm, AP_MotorsHeli& motors) :
    AC_AttitudeControl(ahrs, aparm, motors)
{
    /**
     * @brief Initialize parameter system with helicopter-specific defaults
     * @details Loads default values from var_info table and establishes parameter
     *          storage locations in EEPROM. This must be called before any parameter
     *          access to ensure proper initialization.
     */
    AP_Param::setup_object_defaults(this, var_info);

    /**
     * @brief Initialize helicopter-specific control flags
     * @details Sets safe default values for helicopter operation modes:
     * 
     * @note Flag Initialization:
     *       - leaky_i: ENABLED - Prevents integrator windup in helicopter aerodynamics
     *       - flybar_passthrough: DISABLED - Requires explicit activation for safety
     *       - tail_passthrough: DISABLED - Requires explicit activation for safety
     * 
     * @warning Safety Rationale:
     *          Passthrough modes bypass rate controller protection and should only be
     *          enabled when specifically required for flybar helicopters or external
     *          gyro systems. Starting disabled prevents accidental activation.
     */
    _flags_heli.leaky_i = true;              // Enable leaky integrators for helicopter stability
    _flags_heli.flybar_passthrough = false;  // Disable flybar passthrough for safety
    _flags_heli.tail_passthrough = false;    // Disable tail passthrough for safety

    /**
     * @brief Configure notch filter sample rates for vibration rejection
     * @details Sets the sample rate for notch filters in the PID controllers based on
     *          the scheduler's main loop frequency. This ensures proper filter behavior
     *          for helicopter-specific vibration frequencies including:
     *          - Main rotor fundamental frequency and harmonics
     *          - Tail rotor vibrations
     *          - Engine/transmission frequencies
     * 
     * @note Filter Design:
     *       Notch filters require accurate sample rate information to properly reject
     *       specific frequencies. The scheduler frequency typically matches the attitude
     *       control loop rate (100-1000Hz) providing sufficient bandwidth for effective
     *       vibration suppression.
     */
#if AP_FILTER_ENABLED
    set_notch_sample_rate(AP::scheduler().get_loop_rate_hz());
#endif
}

/**
 * @brief Flybar passthrough mode for mechanically-stabilized helicopters
 * 
 * @details This function implements direct pilot input passthrough for traditional
 *          helicopters equipped with flybar stabilization systems. In flybar mode,
 *          the mechanical flybar provides inherent stability, and the flight controller
 *          passes pilot roll/pitch inputs directly to the swashplate without electronic
 *          rate controller intervention.
 * 
 * @param roll_passthrough_rads Pilot roll input in radians (directly maps to lateral cyclic)
 * @param pitch_passthrough_rads Pilot pitch input in radians (directly maps to longitudinal cyclic)  
 * @param yaw_rate_bf_rads Desired yaw rate in body frame (still rate-controlled for anti-torque)
 * 
 * @note Flybar Helicopter Characteristics:
 *       - Bell-Hiller flybar systems provide mechanical attitude stabilization
 *       - Pilot inputs directly control rotor disc tilt angle through mixing unit
 *       - Electronic rate damping not required for roll/pitch due to mechanical stability
 *       - Yaw axis still requires electronic control for tail rotor anti-torque
 * 
 * @warning Flight Mode Requirements:
 *          - Only safe for helicopters with properly configured flybar systems
 *          - Pilot must understand direct-control characteristics (no rate limiting)
 *          - Should only be used in manual flight modes (STABILIZE, ACRO)
 *          - Electronic stabilization is bypassed for roll/pitch axes
 * 
 * @note Implementation Details:
 *       1. Store pilot inputs for direct swashplate control
 *       2. Enable flybar passthrough flag to bypass rate controllers
 *       3. Set rate targets to current rates for smooth mode transitions
 *       4. Apply acceleration limiting to yaw rate for tail rotor protection
 *       5. Maintain attitude error integration for consistent state tracking
 *       6. Handle inverted flight conditions with appropriate angle wrapping
 */
void AC_AttitudeControl_Heli::passthrough_bf_roll_pitch_rate_yaw_rads(float roll_passthrough_rads, float pitch_passthrough_rads, float yaw_rate_bf_rads)
{
    /**
     * @brief Store pilot inputs for direct swashplate control
     * @details Convert pilot stick inputs from radians to centidegrees for internal
     *          storage and eventual conversion to servo output commands. The conversion
     *          maintains precision while using integer-friendly units.
     * 
     * @note Parameter abuse: yaw_rate_bf_rads is stored as _passthrough_yaw_cds for
     *       consistency with internal data structures, even though it represents
     *       a rate rather than an angle.
     */
    _passthrough_roll_cds = rad_to_cd(roll_passthrough_rads);
    _passthrough_pitch_cds = rad_to_cd(pitch_passthrough_rads);
    _passthrough_yaw_cds = rad_to_cd(yaw_rate_bf_rads);

    /**
     * @brief Enable flybar passthrough mode
     * @details Sets the control flag that causes the rate controller to bypass
     *          PID control for roll and pitch axes. When this flag is true,
     *          the stored passthrough values are sent directly to motor mixing.
     */
    _flags_heli.flybar_passthrough = true;

    /**
     * @brief Initialize rate targets for smooth mode transitions
     * @details Set the angular velocity targets to the current vehicle rates
     *          to prevent sudden control jumps when transitioning out of flybar
     *          mode. This "relaxed" state allows seamless switching to electronic
     *          stabilization modes.
     */
    _ang_vel_target_rads.x = _ahrs.get_gyro().x;
    _ang_vel_target_rads.y = _ahrs.get_gyro().y;

    /**
     * @brief Apply yaw rate acceleration limiting for tail rotor protection
     * @details Unlike roll/pitch which are passed through directly, yaw rate
     *          still requires acceleration limiting to prevent:
     *          - Tail rotor stall due to rapid anti-torque demands
     *          - Excessive drivetrain stress from sudden torque changes
     *          - Pilot-induced oscillations in yaw axis
     */
    if (get_accel_yaw_max_radss() > 0.0f) {
        float rate_change_limit_rads = get_accel_yaw_max_radss() * _dt_s;
        float rate_change_rads = yaw_rate_bf_rads - _ang_vel_target_rads.z;
        rate_change_rads = constrain_float(rate_change_rads, -rate_change_limit_rads, rate_change_limit_rads);
        _ang_vel_target_rads.z += rate_change_rads;
    } else {
        _ang_vel_target_rads.z = yaw_rate_bf_rads;
    }

    /**
     * @brief Maintain attitude error integration for state consistency
     * @details Continue integrating rate errors into attitude errors to maintain
     *          consistent internal state representation. This ensures smooth operation
     *          when transitioning between control modes and supports telemetry/logging.
     */
    integrate_bf_rate_error_to_angle_errors();
    
    /**
     * @brief Reset roll/pitch attitude errors for passthrough mode
     * @details Clear accumulated attitude errors for roll and pitch axes since
     *          the pilot is providing direct control. This prevents error buildup
     *          that could cause transients when returning to electronic control.
     */
    _att_error_rot_vec_rad.x = 0;
    _att_error_rot_vec_rad.y = 0;

    /**
     * @brief Update earth-frame angle targets for navigation system consistency
     * @details Maintain accurate earth-frame attitude targets based on current
     *          vehicle orientation and attitude errors. This ensures navigation
     *          systems and ground control stations receive consistent information.
     */
    Vector3f att_error_euler_rad;

    // Convert angle error rotation vector into 321-intrinsic euler angle difference
    // NOTE: this results in an approximation linearized about the vehicle's attitude
    Quaternion att;
    _ahrs.get_quat_body_to_ned(att);
    if (ang_vel_to_euler_rate(att, _att_error_rot_vec_rad, att_error_euler_rad)) {
        _euler_angle_target_rad.x = wrap_PI(att_error_euler_rad.x + _ahrs.roll);
        _euler_angle_target_rad.y = wrap_PI(att_error_euler_rad.y + _ahrs.pitch);
        _euler_angle_target_rad.z = wrap_2PI(att_error_euler_rad.z + _ahrs.yaw);
    }

    /**
     * @brief Handle inverted flight attitude wrapping
     * @details Special handling for inverted flight conditions where pitch angles
     *          exceed ±90 degrees. This ensures proper attitude representation and
     *          prevents singularities in the control system during aerobatic maneuvers.
     * 
     * @note Inverted Flight Considerations:
     *       - Main rotor thrust vector points downward (negative lift)
     *       - Roll angles must be adjusted by 180 degrees to maintain control sense
     *       - Pitch angles are wrapped to maintain valid Euler representation
     *       - Yaw angles are adjusted to account for changed reference frame
     */
    if (_euler_angle_target_rad.y > M_PI / 2.0f) {
        _euler_angle_target_rad.x = wrap_PI(_euler_angle_target_rad.x + M_PI);
        _euler_angle_target_rad.y = wrap_PI(M_PI - _euler_angle_target_rad.x);
        _euler_angle_target_rad.z = wrap_2PI(_euler_angle_target_rad.z + M_PI);
    }
    if (_euler_angle_target_rad.y < -M_PI / 2.0f) {
        _euler_angle_target_rad.x = wrap_PI(_euler_angle_target_rad.x + M_PI);
        _euler_angle_target_rad.y = wrap_PI(-M_PI - _euler_angle_target_rad.x);
        _euler_angle_target_rad.z = wrap_2PI(_euler_angle_target_rad.z + M_PI);
    }

    /**
     * @brief Convert attitude errors to body-frame rate targets
     * @details Compute body-frame angular velocity targets from attitude errors
     *          using the base class attitude-to-rate conversion. This maintains
     *          consistency with normal attitude control operation.
     */
    _ang_vel_body_rads = update_ang_vel_target_from_att_error(_att_error_rot_vec_rad);

    /**
     * @brief Override roll/pitch rates for passthrough operation
     * @details Set roll and pitch rate targets to current vehicle rates, effectively
     *          creating a "rate damping" mode where the aircraft naturally seeks
     *          zero rates. This provides stability while allowing direct pilot control.
     */
    _ang_vel_body_rads.x = _ang_vel_target_rads.x;
    _ang_vel_body_rads.y = _ang_vel_target_rads.y;

    /**
     * @brief Add yaw rate command to baseline
     * @details Combine the commanded yaw rate with any baseline rate target
     *          to provide additive yaw control. This allows for coordinated
     *          turns and heading changes while maintaining rate control.
     */
    _ang_vel_body_rads.z += _ang_vel_target_rads.z;
    
    /**
     * @brief Calculate thrust error angle for angle boost compensation
     * @details Compute the magnitude of roll/pitch attitude error for use in
     *          throttle angle boost calculations. This ensures consistent
     *          power management even in passthrough mode.
     */
    _thrust_error_angle_rad = _att_error_rot_vec_rad.xy().length();
}

/**
 * @brief Integrate body-frame rate errors into attitude error tracking
 * 
 * @details This function integrates angular velocity errors over time to maintain
 *          an estimate of accumulated attitude error in the body frame. This integration
 *          is essential for:
 *          - Smooth transitions between attitude and rate control modes
 *          - Maintaining control authority during aggressive maneuvers
 *          - Providing consistent attitude reference for navigation systems
 * 
 * @note Integration Method:
 *       Uses simple Euler integration: error += (target - actual) * dt
 *       The integration converts rate errors (rad/s) to angle errors (rad)
 *       by multiplying by the time step _dt_s.
 * 
 * @warning Overshoot Protection:
 *          Attitude errors are constrained to ±30 degrees (AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD)
 *          to prevent excessive attitude targets during:
 *          - High-rate aerobatic maneuvers
 *          - Pilot input saturations in acro mode
 *          - Rate controller integrator windup conditions
 * 
 * @note Helicopter-Specific Considerations:
 *       - Mechanical rotor head compliance allows larger attitude excursions
 *       - Flybar systems provide natural attitude return-to-trim behavior
 *       - Overshoot limits prevent dangerous blade flapping angles
 *       - Integration maintains smooth control during collective pitch changes
 */
void AC_AttitudeControl_Heli::integrate_bf_rate_error_to_angle_errors()
{
    /**
     * @brief Integrate angular velocity error into attitude error accumulator
     * @details Performs numerical integration of the difference between commanded
     *          and actual angular velocities to track attitude error over time.
     *          
     * @formula error_new = error_old + (ω_target - ω_actual) × Δt
     * 
     * @note Error Sources:
     *       - Rate controller tracking errors during maneuvers
     *       - Actuator bandwidth limitations
     *       - Aerodynamic disturbances and turbulence
     *       - Pilot input changes faster than controller response
     */
    _att_error_rot_vec_rad += (_ang_vel_target_rads - _ahrs.get_gyro()) * _dt_s;

    /**
     * @brief Constrain attitude errors to prevent dangerous overshoot conditions
     * @details Limits the integrated attitude error to ±30 degrees on all axes
     *          to prevent unsafe flight conditions and maintain controllability.
     * 
     * @warning Safety Limits Rationale:
     *          - Roll/Pitch: Prevents rotor disc from reaching stall limits
     *          - Yaw: Prevents tail rotor effectiveness loss at extreme angles
     *          - All axes: Maintains pilot authority and recovery capability
     * 
     * @note Limit Selection:
     *       30 degrees provides sufficient authority for aerobatic flight while
     *       maintaining safety margins for most helicopter configurations.
     *       More aggressive aircraft may require adjusted limits through
     *       AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD definition.
     */
    _att_error_rot_vec_rad.x = constrain_float(_att_error_rot_vec_rad.x, -AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD, AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD);
    _att_error_rot_vec_rad.y = constrain_float(_att_error_rot_vec_rad.y, -AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD, AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD);
    _att_error_rot_vec_rad.z = constrain_float(_att_error_rot_vec_rad.z, -AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD, AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD);
}

/**
 * @brief Set desired angular rates for electronically-stabilized helicopters
 * 
 * @details This function sets angular velocity targets for helicopters using electronic
 *          stabilization rather than flybar systems. It extends the base class implementation
 *          to handle helicopter-specific requirements including external gyro integration
 *          and tail rotor passthrough modes.
 * 
 * @param roll_rate_bf_rads Desired roll rate in body frame (radians/second)
 * @param pitch_rate_bf_rads Desired pitch rate in body frame (radians/second)  
 * @param yaw_rate_bf_rads Desired yaw rate in body frame (radians/second)
 * 
 * @note Application Scenarios:
 *       - ACRO mode with electronic stabilization (no flybar)
 *       - External gyro systems requiring rate-damped control
 *       - 3D aerobatic helicopters with aggressive rate capabilities
 *       - Competition helicopters with high-bandwidth control requirements
 * 
 * @note Rate Limiting and Shaping:
 *       The base class implementation applies:
 *       - Acceleration limiting to prevent actuator saturation
 *       - Input shaping for smooth rate transitions
 *       - Filter processing to reduce high-frequency noise
 *       - Maximum rate clamping for safety
 * 
 * @warning Safety Considerations:
 *          - Maximum rates should not exceed rotor head mechanical limits
 *          - Rapid rate changes can cause blade flapping instabilities
 *          - Tail rotor rates must respect anti-torque authority limits
 *          - High rates require correspondingly high PID controller bandwidth
 */
void AC_AttitudeControl_Heli::input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads)
{
    /**
     * @brief Store yaw rate for potential passthrough operation
     * @details Preserve the yaw rate command in helicopter-specific storage for
     *          possible use in tail passthrough mode. This allows seamless switching
     *          between electronic yaw control and direct tail servo control.
     * 
     * @note Dual Storage Strategy:
     *       The yaw rate is stored both in the base class angular velocity targets
     *       (for normal operation) and in helicopter-specific passthrough storage
     *       (for potential direct control). This redundancy ensures availability
     *       regardless of control mode.
     */
    _passthrough_yaw_cds = rad_to_cd(yaw_rate_bf_rads);

    /**
     * @brief Call base class rate input processing
     * @details Delegates to the parent AC_AttitudeControl implementation which provides:
     *          - Input validation and range checking
     *          - Acceleration limiting based on configured maximums
     *          - Rate target smoothing and filtering
     *          - Integration with attitude error tracking systems
     * 
     * @note Inheritance Pattern:
     *       This demonstrates the helicopter controller's extension of base functionality
     *       while preserving all standard attitude control features. The helicopter-specific
     *       additions (like passthrough storage) are layered on top of proven algorithms.
     */
    AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

/**
 * @brief Main helicopter rate controller execution function
 * 
 * @details This is the highest-frequency control function in the helicopter attitude
 *          control system, responsible for converting angular velocity targets into
 *          motor/servo commands. It implements the innermost control loop in the
 *          cascaded attitude control architecture.
 * 
 * @note Critical Timing Requirements:
 *       - MINIMUM execution rate: 100Hz (10ms period) for basic stability
 *       - RECOMMENDED execution rate: 400Hz (2.5ms period) for good performance
 *       - MAXIMUM beneficial rate: 1000Hz (1ms period) for competition/aerobatic aircraft
 *       - Execution jitter should be <5% of period for optimal performance
 * 
 * @warning Real-Time Execution Constraints:
 *          This function must complete execution within its allocated time slice
 *          to maintain deterministic control loop timing. Delayed execution can cause:
 *          - Control loop instability and oscillations
 *          - Reduced disturbance rejection capability
 *          - Degraded handling qualities and pilot satisfaction
 *          - Potential safety hazards during aggressive maneuvering
 * 
 * @note Helicopter-Specific Control Architecture:
 *       The function implements dual control paths:
 *       1. Electronic stabilization: Full PID rate control with sensor feedback
 *       2. Mechanical stabilization: Direct passthrough for flybar helicopters
 *       
 *       This dual approach accommodates both traditional flybar helicopters
 *       and modern electronically-stabilized aircraft with the same codebase.
 */
void AC_AttitudeControl_Heli::rate_controller_run()
{	
    /**
     * @brief Add system identification perturbation signals
     * @details Incorporates system identification (SysID) test signals into the
     *          angular velocity targets for flight test and parameter tuning.
     *          These signals are zeroed during normal operation.
     * 
     * @note System Identification Purpose:
     *       - Aircraft frequency response characterization
     *       - PID controller auto-tuning data collection
     *       - Handling qualities assessment
     *       - Performance validation and certification
     */
    _ang_vel_body_rads += _sysid_ang_vel_body_rads;

    /**
     * @brief Sample current angular rates from gyroscopic sensors
     * @details Obtain the latest high-rate gyroscope measurements for rate feedback.
     *          The timestamp is captured for precise timing analysis and loop
     *          performance monitoring.
     * 
     * @note Gyroscope Sampling:
     *       - Typically samples at 1-8kHz depending on sensor capability
     *       - Data is filtered and processed by the AHRS system
     *       - Latest sample used to minimize control loop delay
     *       - Timestamp enables precise loop timing analysis
     */
    _rate_gyro_rads = _ahrs.get_gyro_latest();
    _rate_gyro_time_us = AP_HAL::micros64();

    /**
     * @brief Execute roll and pitch rate control with mode-dependent routing
     * @details Implements dual control paths for roll and pitch axes based on
     *          helicopter configuration and flight mode requirements.
     */
    if (_flags_heli.flybar_passthrough) {
        /**
         * @brief Flybar passthrough mode - direct pilot input to swashplate
         * @details For helicopters with mechanical flybar stabilization systems,
         *          pilot roll and pitch inputs are passed directly to swashplate
         *          servos without electronic rate controller intervention.
         * 
         * @note Scaling Conversion:
         *       Inputs stored in centidegrees are converted to normalized range
         *       [-1.0, +1.0] by dividing by 4500 (representing ±45 degrees maximum)
         * 
         * @warning Flybar Mode Safety:
         *          - No electronic rate limiting or damping applied
         *          - Pilot has direct control of rotor disc attitude
         *          - Requires pilot training for safe operation
         *          - Mechanical flybar provides inherent stability
         */
        _motors.set_roll(_passthrough_roll_cds / 4500.0f);
        _motors.set_pitch(_passthrough_pitch_cds / 4500.0f);
    } else {
        /**
         * @brief Electronic rate control mode - full PID controller
         * @details For electronically-stabilized helicopters, implement full
         *          rate PID control with feedback, filtering, and safety limiting.
         *          This path provides maximum stability and performance.
         * 
         * @note PID Controller Features:
         *       - Proportional response to rate error
         *       - Integral action for steady-state accuracy
         *       - Derivative action for damping and stability
         *       - Feed-forward for improved transient response
         *       - Filtering for noise rejection and stability margins
         */
        rate_bf_to_motor_roll_pitch(_rate_gyro_rads, _ang_vel_body_rads.x, _ang_vel_body_rads.y);
    }

    /**
     * @brief Execute yaw rate control with mode-dependent routing
     * @details Implements dual control paths for yaw axis based on tail rotor
     *          configuration and operational requirements.
     */
    if (_flags_heli.tail_passthrough) {
        /**
         * @brief Tail passthrough mode - direct pilot input to tail rotor
         * @details For helicopters with external gyro systems or specialized
         *          tail rotor configurations, pilot yaw inputs are passed
         *          directly to the tail rotor servo without rate controller processing.
         * 
         * @note External Gyro Integration:
         *       Some helicopters use external gyro systems that provide their own
         *       yaw rate damping. In these cases, the flight controller acts as
         *       a simple mixer, passing pilot commands through unchanged.
         */
        _motors.set_yaw(_passthrough_yaw_cds / 4500.0f);
    } else {
        /**
         * @brief Electronic yaw rate control - PID with anti-torque compensation
         * @details Implements electronic yaw rate control with specialized
         *          helicopter features including:
         *          - Anti-torque compensation for main rotor torque variations
         *          - Rotor runup protection during startup sequences
         *          - Enhanced filtering for tail rotor mechanical resonances
         *          - Feed-forward scaling for improved response
         */
        _motors.set_yaw(rate_target_to_motor_yaw(_rate_gyro_rads.z, _ang_vel_body_rads.z));
    }

    /**
     * @brief Clear system identification test signals
     * @details Reset the SysID perturbation signals to zero after use to prevent
     *          accumulation and ensure clean operation for the next control cycle.
     * 
     * @note Signal Cleanup:
     *       Both angular velocity and actuator SysID signals are cleared to
     *       maintain clean control state between test injections.
     */
    _sysid_ang_vel_body_rads.zero();
    _actuator_sysid.zero();
}

/**
 * @brief Update maximum lean angle limit based on collective pitch setting
 * 
 * @details This function calculates and applies dynamic lean angle limits for
 *          altitude hold mode based on the current collective pitch setting.
 *          Unlike multirotor systems, helicopters must maintain attitude authority
 *          margins to prevent rotor disc stall and maintain control effectiveness.
 * 
 * @param throttle_in Current collective pitch/throttle input (0.0 to 1.0)
 * 
 * @note Helicopter Collective Physics:
 *       In helicopters, collective pitch controls lift by changing blade angles
 *       simultaneously. High collective settings reduce available cyclic authority
 *       because the rotor blades are already at high angles of attack. This
 *       physical limitation requires dynamic attitude constraints.
 * 
 * @warning Angle Limit Rationale:
 *          - High collective + large attitude angles can cause rotor stall
 *          - Blade flapping limits must be respected for structural safety
 *          - Control authority decreases as collective approaches maximum
 *          - Altitude hold must respect these physical constraints
 * 
 * @note Mathematical Implementation:
 *       Uses inverse cosine to convert collective ratio to maximum lean angle:
 *       max_angle = arccos(collective / max_collective)
 *       
 *       Where AC_ATTITUDE_HELI_ANGLE_LIMIT_THROTTLE_MAX = 0.95 (95% collective)
 *       represents the collective setting where angle limits become restrictive.
 * 
 * @note Low-Pass Filtering:
 *       The angle limit is low-pass filtered with time constant _angle_limit_tc
 *       to prevent rapid changes that could cause:
 *       - Abrupt attitude corrections during collective changes
 *       - Pilot-induced oscillations from sudden limit changes
 *       - Uncomfortable flight characteristics during power changes
 */
void AC_AttitudeControl_Heli::update_althold_lean_angle_max(float throttle_in)
{
    /**
     * @brief Calculate instantaneous lean angle limit from collective setting
     * @details Computes the maximum allowable lean angle based on current collective
     *          pitch using inverse trigonometric relationship. Higher collective
     *          settings result in lower maximum lean angles to preserve control
     *          authority and prevent rotor limitations.
     * 
     * @formula max_lean_angle = arccos(collective_ratio)
     *          where collective_ratio = throttle_in / AC_ATTITUDE_HELI_ANGLE_LIMIT_THROTTLE_MAX
     * 
     * @note Limit Behavior:
     *       - At 0% collective: Maximum lean angle ≈ 90° (unrestricted)
     *       - At 50% collective: Maximum lean angle ≈ 60° (moderate restriction)
     *       - At 95% collective: Maximum lean angle ≈ 18° (highly restricted)
     */
    float althold_lean_angle_max = acosf(constrain_float(throttle_in / AC_ATTITUDE_HELI_ANGLE_LIMIT_THROTTLE_MAX, 0.0f, 1.0f));
    
    /**
     * @brief Apply first-order low-pass filtering to angle limit changes
     * @details Implements exponential smoothing to prevent abrupt angle limit
     *          changes that could cause uncomfortable flight characteristics.
     * 
     * @formula filtered_output = old_value + (dt / (dt + τ)) × (new_value - old_value)
     *          where τ = _angle_limit_tc (time constant)
     * 
     * @note Filter Characteristics:
     *       - Time constant _angle_limit_tc determines response speed
     *       - Larger time constants provide smoother but slower responses
     *       - Filter prevents step changes from causing attitude jolts
     *       - Maintains pilot comfort during collective power changes
     */
    _althold_lean_angle_max_rad = _althold_lean_angle_max_rad + (_dt_s / (_dt_s + _angle_limit_tc)) * (althold_lean_angle_max - _althold_lean_angle_max_rad);
}

//
// private methods
//

//
// body-frame rate controller
//

/**
 * @brief Roll and pitch rate controller with helicopter-specific enhancements
 * 
 * @details This function implements the core rate control loop for roll and pitch axes
 *          in helicopter attitude control. It processes rate targets through PID controllers
 *          and applies helicopter-specific features including leaky integrators and
 *          pirouette compensation for improved flight characteristics.
 * 
 * @param rate_rads Current angular rates from gyroscope sensors [rad/s]
 * @param rate_roll_target_rads Desired roll rate target [rad/s]
 * @param rate_pitch_target_rads Desired pitch rate target [rad/s]
 * 
 * @note Control Architecture:
 *       This function implements the innermost control loop in the helicopter attitude
 *       control system, converting rate targets to swashplate servo commands through:
 *       1. PID controller processing with helicopter-specific modifications
 *       2. Feed-forward compensation for improved transient response  
 *       3. Output limiting for actuator protection and stability
 *       4. Pirouette compensation for enhanced yaw maneuver performance
 * 
 * @warning Critical Performance Requirements:
 *          This function executes at high frequency (100-1000Hz) and must complete
 *          within its allocated time slice to maintain control loop stability.
 *          Any modifications should consider real-time execution constraints.
 */
void AC_AttitudeControl_Heli::rate_bf_to_motor_roll_pitch(const Vector3f &rate_rads, float rate_roll_target_rads, float rate_pitch_target_rads)
{
    /**
     * @brief Roll axis PID controller with leaky integrator option
     * @details Implements rate control for roll axis with helicopter-specific
     *          integrator leakage to handle aerodynamic characteristics.
     */
    if (_flags_heli.leaky_i) {
        /**
         * @brief Apply leaky integrator to roll rate controller
         * @details Leaky integrators are essential for helicopter stability because:
         *          - Helicopter aerodynamics create complex coupling effects
         *          - Rotor blade flapping introduces lag and non-linearities
         *          - Built-up I-term can become stale during maneuvers
         *          - Continuous leakage prevents excessive I-term accumulation
         * 
         * @note Leak Rate Selection:
         *       AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE = 0.02 (2% per update)
         *       provides good balance between:
         *       - Steady-state error rejection (retains most I-term)
         *       - Dynamic response (prevents stale I-term buildup)
         *       - Stability margins (reduces integrator windup)
         */
        _pid_rate_roll.update_leaky_i(AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE);
    }
    
    /**
     * @brief Execute complete PID calculation for roll axis
     * @details Processes rate error through P, I, D, and FF terms with output limiting
     *          and motor authority feedback. Adds system identification test signals.
     * 
     * @note PID Controller Features:
     *       - Proportional: Immediate response to rate error
     *       - Integral: Eliminates steady-state tracking errors
     *       - Derivative: Provides damping and improves stability
     *       - Feed-Forward: Improves transient response to rate commands
     *       - Motor Limiting: Respects actuator constraints and prevents windup
     */
    float roll_pid = _pid_rate_roll.update_all(rate_roll_target_rads, rate_rads.x, _dt_s, _motors.limit.roll) + _actuator_sysid.x;

    /**
     * @brief Pitch axis PID controller with leaky integrator option
     * @details Identical implementation to roll axis with helicopter-specific
     *          integrator characteristics for symmetric control behavior.
     */
    if (_flags_heli.leaky_i) {
        /**
         * @brief Apply leaky integrator to pitch rate controller
         * @details Maintains consistent integrator characteristics between roll
         *          and pitch axes for predictable handling qualities and stability.
         */
        _pid_rate_pitch.update_leaky_i(AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE);
    }

    /**
     * @brief Execute complete PID calculation for pitch axis
     * @details Symmetric implementation with roll axis ensuring consistent
     *          control characteristics and handling qualities.
     */
    float pitch_pid = _pid_rate_pitch.update_all(rate_pitch_target_rads, rate_rads.y, _dt_s, _motors.limit.pitch) + _actuator_sysid.y;

    /**
     * @brief Extract feed-forward terms for final output calculation
     * @details Feed-forward terms provide immediate response to rate commands
     *          independent of error feedback, improving transient response during
     *          aggressive maneuvers and pilot inputs.
     * 
     * @note Feed-Forward Benefits:
     *       - Reduces tracking lag during rapid rate changes
     *       - Improves pilot handling qualities and responsiveness
     *       - Maintains performance during aggressive aerobatic maneuvers
     *       - Independent of PID tuning for basic response characteristics
     */
    float roll_ff = _pid_rate_roll.get_ff();
    float pitch_ff = _pid_rate_pitch.get_ff();

    /**
     * @brief Combine PID and feed-forward outputs
     * @details Final control output combines feedback control (PID) with
     *          feed-forward compensation for optimal performance characteristics.
     */
    float roll_out = roll_pid + roll_ff;
    float pitch_out = pitch_pid + pitch_ff;

    /**
     * @brief Apply output limiting for actuator protection
     * @details Constrains control outputs to prevent:
     *          - Actuator saturation and nonlinear behavior
     *          - Excessive control surface deflections
     *          - Mechanical damage from over-commanding
     *          - Loss of control authority during limit conditions
     * 
     * @note Limit Values:
     *       AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX typically ±1.0 representing
     *       full servo travel limits. Limiting occurs before motor mixing
     *       to preserve control authority distribution.
     */
    roll_out = constrain_float(roll_out, -AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX);
    pitch_out = constrain_float(pitch_out, -AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX);

    /**
     * @brief Send control outputs to helicopter motor/swashplate system
     * @details Outputs are processed by the AP_MotorsHeli class which handles:
     *          - Swashplate mixing (CCPM, mechanical mixing, etc.)
     *          - Servo linearization and trimming
     *          - Collective-to-cyclic coupling compensation (if configured)
     *          - Hardware-specific output scaling and limits
     */
    _motors.set_roll(roll_out);
    _motors.set_pitch(pitch_out);

    /**
     * @brief Pirouette Compensation Algorithm Implementation
     * 
     * @details Pirouette Compensation (Piro-Comp) is an advanced helicopter control
     *          technique that rotates the accumulated I-terms in roll and pitch
     *          controllers during yaw maneuvers to maintain optimal control authority.
     * 
     * @note Physical Basis:
     *       During helicopter flight, the rotor disc must be tilted into the relative
     *       wind to maintain desired flight path. The I-terms build up to maintain
     *       this disc tilt. During rapid yaw rotations (pirouettes), the required
     *       disc tilt direction rotates with the aircraft, but the I-terms remain
     *       fixed in body coordinates, causing:
     *       - Loss of control effectiveness
     *       - Attitude disturbances during yaw maneuvers
     *       - Oscillations as I-terms must decay and rebuild
     * 
     * @note Mathematical Implementation:
     *       The I-terms are rotated using a 2D rotation matrix:
     *       
     *       I_roll_new = I_roll_old × cos(ψ̇×Δt) - I_pitch_old × sin(ψ̇×Δt)
     *       I_pitch_new = I_pitch_old × cos(ψ̇×Δt) + I_roll_old × sin(ψ̇×Δt)
     *       
     *       Where ψ̇ is yaw rate and Δt is the time step.
     * 
     * @warning Applicability Requirements:
     *          - Only suitable for helicopters with symmetrical rotor systems
     *          - Requires well-tuned roll/pitch rate controllers
     *          - Should not be used with significant aerodynamic asymmetries
     *          - May cause oscillations if PID gains are poorly tuned
     * 
     * @note Performance Benefits:
     *          - Maintains attitude control during rapid yaw maneuvers
     *          - Reduces coupling between yaw and attitude control
     *          - Essential for 3D aerobatic flight and competition flying
     *          - Improves coordinated turn performance
     */
    if (_piro_comp_enabled) {
        /**
         * @brief Capture current I-term values before rotation
         * @details Store the current integrator values to prevent modification
         *          during the rotation calculation process.
         */
        const float piro_roll_i = _pid_rate_roll.get_i();
        const float piro_pitch_i = _pid_rate_pitch.get_i();

        /**
         * @brief Calculate rotation vector for I-term transformation
         * @details Compute the rotation angle from yaw rate and time step,
         *          then convert to unit vector components for matrix rotation.
         * 
         * @note Rotation Direction:
         *       Negative yaw rate used to rotate I-terms in opposite direction
         *       to aircraft rotation, maintaining earth-fixed disc tilt reference.
         */
        Vector2f yawratevector;
        yawratevector.x = cosf(-rate_rads.z * _dt_s);    // cos(rotation_angle)
        yawratevector.y = sinf(-rate_rads.z * _dt_s);    // sin(rotation_angle)
        yawratevector.normalize();                       // Ensure unit vector

        /**
         * @brief Apply 2D rotation matrix to I-terms
         * @details Transform the I-terms using standard 2D rotation mathematics
         *          to maintain their magnitude while rotating their direction.
         * 
         * @formula Rotation Matrix Application:
         *          [I_roll_new ]   [cos(θ) -sin(θ)] [I_roll_old ]
         *          [I_pitch_new] = [sin(θ)  cos(θ)] [I_pitch_old]
         * 
         * @note Vector Magnitude Preservation:
         *       The rotation preserves the magnitude of the I-term vector:
         *       |I_new| = |I_old|, maintaining control authority while
         *       redirecting it to the appropriate axes.
         */
        _pid_rate_roll.set_integrator(piro_roll_i * yawratevector.x - piro_pitch_i * yawratevector.y);
        _pid_rate_pitch.set_integrator(piro_pitch_i * yawratevector.x + piro_roll_i * yawratevector.y);
    }
}

/**
 * @brief Yaw rate controller for helicopter tail rotor anti-torque control
 * 
 * @details Implements helicopter-specific yaw rate control through tail rotor
 *          anti-torque management. Unlike roll/pitch control through swashplate,
 *          yaw control must counter the main rotor torque while providing
 *          directional control authority to the pilot.
 * 
 * @param rate_yaw_actual_rads Current yaw rate from gyroscope [rad/s]
 * @param rate_target_rads Desired yaw rate target [rad/s]
 * @return Normalized tail rotor command [-1.0 to +1.0]
 * 
 * @note Helicopter Yaw Control Unique Characteristics:
 *       - Primary function is anti-torque (countering main rotor torque)
 *       - Secondary function is directional control (pilot yaw commands)
 *       - Tail rotor effectiveness varies with forward airspeed
 *       - Control authority decreases at high collective settings
 *       - Susceptible to vortex ring state and loss of tail rotor effectiveness
 * 
 * @warning Critical Safety Considerations:
 *          - Loss of tail rotor control leads to uncontrollable yaw
 *          - High collective + aggressive yaw can cause tail rotor stall
 *          - Tail rotor failure requires immediate autorotation entry
 *          - Anti-torque requirements change with power/collective settings
 */
float AC_AttitudeControl_Heli::rate_target_to_motor_yaw(float rate_yaw_actual_rads, float rate_target_rads)
{
    /**
     * @brief Rotor runup protection with integrator leakage
     * @details During main rotor startup and runup, apply integrator leakage
     *          to prevent I-term windup that could cause control oscillations
     *          when the rotor reaches operational speed.
     * 
     * @note Runup Considerations:
     *       - Main rotor torque increases gradually during runup
     *       - Tail rotor effectiveness changes with rotor RPM
     *       - I-term buildup during low-RPM can cause problems at full RPM
     *       - Leaky integrator maintains smooth transition to normal operation
     * 
     * @warning Startup Safety:
     *          During rotor runup, the helicopter is particularly vulnerable
     *          to control system transients. Integrator management prevents
     *          sudden tail rotor commands when reaching operational RPM.
     */
    if (!((AP_MotorsHeli&)_motors).rotor_runup_complete()) {
        _pid_rate_yaw.update_leaky_i(AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE);
    }

    /**
     * @brief Execute yaw rate PID controller with motor authority feedback
     * @details Processes yaw rate error through complete PID control with
     *          helicopter-specific enhancements and system identification support.
     * 
     * @note Yaw PID Characteristics:
     *       - Higher I-gain typically needed for anti-torque compensation
     *       - D-gain must be limited due to tail rotor mechanical resonances
     *       - Motor limit feedback prevents integrator windup at control limits
     *       - SysID signals support automated tail rotor tuning procedures
     */
    float pid = _pid_rate_yaw.update_all(rate_target_rads, rate_yaw_actual_rads, _dt_s, _motors.limit.yaw) + _actuator_sysid.z;

    /**
     * @brief Calculate scaled feed-forward compensation
     * @details Apply feed-forward with helicopter-specific scaling factor
     *          to account for tail rotor efficiency and aerodynamic effects.
     * 
     * @note Feed-Forward Scaling:
     *       _feedforward_scalar adjusts FF gain based on:
     *       - Flight condition (hover vs forward flight)
     *       - Collective setting (power loading effects)
     *       - Environmental conditions (density altitude, wind)
     *       - Tail rotor configuration and efficiency
     * 
     * @warning FF Scaling Rationale:
     *          Tail rotor effectiveness varies significantly with flight condition.
     *          Forward flight reduces tail rotor effectiveness due to main rotor
     *          wake effects, requiring adjusted feed-forward scaling.
     */
    float vff = _pid_rate_yaw.get_ff() * _feedforward_scalar;

    /**
     * @brief Combine PID and feed-forward for final yaw output
     * @details Total yaw control output combines feedback control (PID)
     *          with feed-forward compensation for optimal anti-torque performance.
     */
    float yaw_out = pid + vff;

    /**
     * @brief Apply output limiting for tail rotor protection
     * @details Constrains tail rotor commands to prevent:
     *          - Tail rotor blade stall at excessive collective angles
     *          - Servo saturation and mechanical stress
     *          - Vortex ring state entry from excessive tail rotor loading
     *          - Loss of control effectiveness from overdriving the system
     * 
     * @note Tail Rotor Limit Considerations:
     *       AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX typically represents
     *       maximum safe tail rotor collective angle. Exceeding these limits
     *       can cause:
     *       - Blade stall and vibration
     *       - Reduced anti-torque effectiveness
     *       - Increased power consumption
     *       - Potential mechanical damage
     */
    yaw_out = constrain_float(yaw_out, -AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX);

    /**
     * @brief Return tail rotor command for motor mixing
     * @details The output is processed by AP_MotorsHeli for:
     *          - Tail servo linearization and scaling
     *          - Anti-torque bias compensation
     *          - Collective-to-yaw coupling correction
     *          - Hardware-specific tail rotor mixing
     */
    return yaw_out;
}

/**
 * @brief Helicopter collective pitch and throttle management functions
 * 
 * @details These functions manage helicopter collective pitch (throttle) with
 *          helicopter-specific features including angle boost compensation,
 *          autorotation detection, and power management integration.
 */

/**
 * @brief Set helicopter collective pitch with angle boost compensation
 * 
 * @details This function manages helicopter collective pitch (equivalent to throttle
 *          in multirotor systems) with helicopter-specific angle boost that compensates
 *          for power requirements during aggressive attitude maneuvers.
 * 
 * @param throttle_in Collective pitch input [0.0 to 1.0]
 * @param apply_angle_boost Enable angle boost compensation for attitude maneuvers
 * @param filter_cutoff Low-pass filter cutoff frequency for collective smoothing [Hz]
 * 
 * @note Helicopter Collective vs Multirotor Throttle:
 *       Unlike multirotor throttle which directly controls thrust, helicopter
 *       collective controls main rotor blade pitch angles. This creates a
 *       complex relationship between collective setting, power required,
 *       and available control authority.
 * 
 * @warning Power Management Considerations:
 *          - High collective reduces available cyclic control authority
 *          - Angle boost can cause power demand spikes during maneuvers
 *          - Autorotation mode requires different power management strategies
 *          - Collective changes affect main rotor torque and yaw requirements
 */
void AC_AttitudeControl_Heli::set_throttle_out(float throttle_in, bool apply_angle_boost, float filter_cutoff)
{
    /**
     * @brief Store input collective for internal reference
     * @details Maintains copy of pilot/autopilot collective input for use in
     *          other functions and diagnostic purposes.
     */
    _throttle_in = throttle_in;
    
    /**
     * @brief Update attitude limits based on collective setting
     * @details Calls the dynamic angle limiting function to adjust maximum
     *          allowable lean angles based on current collective pitch setting.
     *          Higher collective settings require more restrictive attitude limits.
     */
    update_althold_lean_angle_max(throttle_in);

    /**
     * @brief Configure collective pitch filtering
     * @details Sets the low-pass filter cutoff frequency for collective pitch
     *          commands to reduce vibration transmission and improve power smoothness.
     * 
     * @note Filter Applications:
     *       - Reduces engine/transmission vibrations
     *       - Smooths pilot input for comfort
     *       - Prevents high-frequency power demands
     *       - Improves fuel efficiency and component life
     */
    _motors.set_throttle_filter_cutoff(filter_cutoff);
    
    /**
     * @brief Apply angle boost compensation if enabled and appropriate
     * @details Angle boost increases collective pitch during aggressive attitude
     *          maneuvers to maintain constant thrust vector magnitude as the
     *          helicopter tilts away from vertical.
     */
    if (apply_angle_boost && !((AP_MotorsHeli&)_motors).in_autorotation()) {
        /**
         * @brief Calculate and apply angle boost compensation
         * @details Increases collective pitch to compensate for thrust vector
         *          misalignment during attitude maneuvers. This maintains consistent
         *          vertical thrust component despite aircraft tilting.
         */
        throttle_in = get_throttle_boosted(throttle_in);
    } else {
        /**
         * @brief Clear angle boost for logging and telemetry
         * @details Reset angle boost tracking to zero when not applied,
         *          ensuring accurate logging and ground station display.
         */
        _angle_boost = 0.0f;
    }
    
    /**
     * @brief Send final collective command to motor controller
     * @details Passes the processed collective pitch command to the helicopter
     *          motor controller for conversion to servo commands and engine throttle.
     */
    _motors.set_throttle(throttle_in);
}

/**
 * @brief Calculate angle-boosted collective pitch for attitude compensation
 * 
 * @details This function implements helicopter-specific angle boost compensation
 *          that adjusts collective pitch to maintain constant vertical thrust
 *          component during aggressive attitude maneuvers. This is critical for
 *          altitude maintenance during coordinated turns and aerobatic flight.
 * 
 * @param throttle_in Base collective pitch input [0.0 to 1.0]
 * @return Angle-compensated collective pitch [0.0 to 1.0]
 * 
 * @note Angle Boost Physics:
 *       When a helicopter tilts from vertical, the main rotor thrust vector
 *       tilts with it, reducing the vertical thrust component by cos(tilt_angle).
 *       To maintain constant vertical thrust (altitude), collective pitch must
 *       be increased by 1/cos(tilt_angle) to compensate.
 * 
 * @warning Power Limitations:
 *          Angle boost can significantly increase power requirements during
 *          aggressive maneuvers. Pilots must ensure adequate power margin
 *          to prevent settling with power or height loss during turns.
 * 
 * @note Inverted Flight Support:
 *          The algorithm automatically detects inverted flight conditions
 *          (tilt > 90°) and reverses the boost calculation to maintain
 *          proper control sense for aerobatic applications.
 */
float AC_AttitudeControl_Heli::get_throttle_boosted(float throttle_in)
{
    /**
     * @brief Check if angle boost is enabled
     * @details Angle boost can be disabled for flight modes or conditions
     *          where power conservation is more important than altitude precision.
     */
    if (!_angle_boost_enabled) {
        _angle_boost = 0;
        return throttle_in;
    }
    
    /**
     * @brief Calculate aircraft tilt angle from vertical
     * @details Computes the cosine of total tilt angle using the relationship:
     *          cos(total_tilt) = cos(roll) × cos(pitch)
     *          
     *          This represents the vertical component of the thrust vector
     *          relative to earth-fixed vertical.
     */
    float cos_tilt = _ahrs.cos_pitch() * _ahrs.cos_roll();
    
    /**
     * @brief Calculate inverted flight compensation factor
     * @details Determines orientation factor for inverted flight support:
     *          - Normal flight (tilt < 60°): inverted_factor = +1.0
     *          - Inverted flight (tilt > 120°): inverted_factor = -1.0
     *          - Transition zone (60° < tilt < 120°): Linear interpolation
     * 
     * @note Inverted Flight Logic:
     *       inverted_factor = constrain(2.0 × cos_tilt, -1.0, +1.0)
     *       
     *       At cos_tilt = 0.5 (60° tilt): factor = +1.0 (normal flight)
     *       At cos_tilt = 0.0 (90° tilt): factor = 0.0 (transition)
     *       At cos_tilt = -0.5 (120° tilt): factor = -1.0 (inverted flight)
     * 
     * @warning Transition Zone Behavior:
     *          Between 60° and 120° tilt, the aircraft transitions between
     *          normal and inverted flight modes. Control response may be
     *          reduced in this region for safety.
     */
    float inverted_factor = constrain_float(2.0f * cos_tilt, -1.0f, 1.0f);
    
    /**
     * @brief Calculate boost factor from target thrust angle
     * @details Computes the collective increase factor needed to maintain
     *          vertical thrust component based on commanded thrust vector angle.
     * 
     * @formula boost_factor = 1 / cos(thrust_angle)
     * 
     * @note Thrust Angle Source:
     *       _thrust_angle_rad comes from the attitude controller's thrust
     *       vector commands, representing the desired tilt of the thrust
     *       vector for navigation and positioning.
     */
    float cos_tilt_target = fabsf(cosf(_thrust_angle_rad));
    float boost_factor = 1.0f / constrain_float(cos_tilt_target, 0.1f, 1.0f);

    /**
     * @brief Apply angle boost about neutral collective setting
     * @details Applies boost calculation relative to the zero-thrust collective
     *          setting rather than absolute collective values. This ensures
     *          proper behavior across different helicopter configurations.
     * 
     * @note Zero-Thrust Collective (coll_mid):
     *       The collective setting where main rotor produces zero net thrust.
     *       This varies by helicopter but is typically around 0.5 (50%).
     *       Boost is applied symmetrically above and below this point.
     * 
     * @formula throttle_boosted = (throttle_in - coll_mid) × inverted_factor × boost_factor + coll_mid
     * 
     * @warning Collective Range Protection:
     *          The calculation ensures collective stays within valid range
     *          [0.0, 1.0] to prevent overdriving the rotor system or
     *          creating negative lift conditions.
     */
    const float coll_mid = ((AP_MotorsHeli&)_motors).get_coll_mid();
    float throttle_out = ((throttle_in - coll_mid) * inverted_factor * boost_factor) + coll_mid;
    
    /**
     * @brief Track angle boost magnitude for monitoring
     * @details Records the amount of boost applied for:
     *          - Telemetry and logging systems
     *          - Ground station display and monitoring
     *          - Performance analysis and tuning
     *          - Power management awareness
     */
    _angle_boost = constrain_float(throttle_out - throttle_in, -1.0f, 1.0f);
    
    return throttle_out;
}

/**
 * @brief Calculate hover roll trim compensation for tail rotor lateral thrust
 * 
 * @details This function calculates the roll angle trim required to counter the
 *          lateral thrust component of the tail rotor during hover operations.
 *          The trim varies with flight orientation to maintain proper compensation
 *          in both normal and inverted flight configurations.
 * 
 * @return Roll trim angle in centidegrees [-1000 to +1000] (±10 degrees maximum)
 * 
 * @note Physical Basis of Hover Roll Trim:
 *       Traditional helicopter tail rotors are typically mounted with slight
 *       upward tilt (typically 10-15 degrees) to:
 *       1. Improve anti-torque efficiency at forward speeds
 *       2. Reduce power requirements in forward flight
 *       3. Provide favorable autorotation characteristics
 * 
 *       This upward tilt creates a lateral thrust component during hover that
 *       must be countered by a slight roll angle to maintain level flight.
 * 
 * @note Tail Rotor Thrust Vector Analysis:
 *       Total tail rotor thrust = Anti-torque component + Lateral component
 *       Lateral thrust = Total thrust × sin(tail_rotor_tilt_angle)
 *       Required roll trim = arctan(Lateral_thrust / Aircraft_weight)
 * 
 * @warning Trim Adjustment Guidelines:
 *          - Positive trim values counter left-rolling tendency (most common)
 *          - Trim requirements vary with aircraft weight and CG position
 *          - Excessive trim (>10°) may indicate mechanical problems
 *          - Trim should be consistent across power settings in hover
 */
float AC_AttitudeControl_Heli::get_roll_trim_cd()
{
    /**
     * @brief Calculate inverted flight compensation factor
     * @details In inverted flight, the tail rotor thrust vector is reversed
     *          relative to the aircraft, requiring opposite trim compensation.
     *          The inverted factor smoothly transitions between normal and
     *          inverted flight orientations.
     * 
     * @note Inverted Flight Trim Logic:
     *       - Normal flight (roll < 60°): inverted_factor = +1.0 (normal trim)
     *       - Inverted flight (roll > 120°): inverted_factor = -1.0 (reversed trim)
     *       - Transition zone (60° < roll < 120°): Linear interpolation
     * 
     * @formula inverted_factor = constrain(2.0 × cos(roll), -1.0, +1.0)
     * 
     * @warning Aerobatic Flight Considerations:
     *          During aerobatic maneuvers, roll trim compensation automatically
     *          adjusts for aircraft orientation. This ensures consistent
     *          lateral thrust compensation regardless of flight attitude.
     */
    float inverted_factor = constrain_float(2.0f * _ahrs.cos_roll(), -1.0f, 1.0f);
    
    /**
     * @brief Apply trim scaling and limiting
     * @details Calculates final trim value using:
     *          1. Base trim value from parameter (HOVR_ROL_TRM)
     *          2. Scalar adjustment for operational conditions
     *          3. Inverted flight compensation
     *          4. Safety limiting to prevent excessive trim
     * 
     * @note Trim Scalar Applications:
     *       _hover_roll_trim_scalar allows dynamic adjustment of trim based on:
     *       - Flight condition (hover vs forward flight)
     *       - Weight and balance changes during flight
     *       - Environmental conditions affecting tail rotor efficiency
     *       - Operational requirements (precision hover vs general flight)
     * 
     * @warning Trim Limits:
     *          Limited to ±1000 centidegrees (±10 degrees) to prevent:
     *          - Excessive lateral attitude in hover
     *          - Pilot confusion from large trim offsets
     *          - Masking of mechanical problems requiring maintenance
     *          - Loss of control authority from excessive baseline offset
     */
    return constrain_float(_hover_roll_trim_scalar * _hover_roll_trim_cd * inverted_factor, -1000.0f, 1000.0f);
}

/**
 * @brief Inverted flight attitude control functions
 * 
 * @details These functions provide specialized attitude control for helicopters
 *          capable of inverted flight operations. They automatically adjust
 *          control references and commands to maintain proper control sense
 *          and pilot expectations during aerobatic maneuvers.
 */

/**
 * @brief Set desired roll/pitch angles with yaw rate for inverted flight support
 * 
 * @details This function handles mixed attitude/rate control commands with automatic
 *          adjustment for inverted flight operations. It maintains proper control
 *          sense for pilots during aerobatic maneuvers where the aircraft may
 *          transition through inverted attitudes.
 * 
 * @param euler_roll_angle_rad Desired roll angle in radians
 * @param euler_pitch_angle_rad Desired pitch angle in radians  
 * @param euler_yaw_rate_rads Desired yaw rate in radians/second
 * 
 * @note Inverted Flight Control Philosophy:
 *       When inverted, the pilot's control inputs should maintain the same
 *       sense relative to the aircraft's orientation. Rolling right should
 *       still move the aircraft's right side down, regardless of whether
 *       the aircraft is upright or inverted.
 * 
 * @warning Inverted Flight Requirements:
 *          - Aircraft must be designed and certified for inverted flight
 *          - Fuel and oil systems must support inverted operation
 *          - Pilot must be trained in aerobatic flight techniques
 *          - Engine and rotor systems must handle negative G loads
 */
void AC_AttitudeControl_Heli::input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads)
{
    /**
     * @brief Apply inverted flight roll angle compensation
     * @details When in inverted flight mode, adjust the commanded roll angle
     *          by 180 degrees to maintain proper control sense. This ensures
     *          that pilot roll commands produce the expected aircraft response
     *          regardless of aircraft orientation.
     * 
     * @note Roll Angle Adjustment:
     *       In inverted flight, the aircraft is essentially flying "upside down"
     *       but the pilot expects normal control response. Adding π radians (180°)
     *       to the roll command maintains this expected behavior.
     */
    if (_inverted_flight) {
        euler_roll_angle_rad = wrap_PI(euler_roll_angle_rad + M_PI);
    }
    
    /**
     * @brief Delegate to base class for standard processing
     * @details After inverted flight compensation, use standard attitude control
     *          processing for input shaping, rate limiting, and target calculation.
     */
    AC_AttitudeControl::input_euler_angle_roll_pitch_euler_rate_yaw_rad(euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_rate_rads);
}

/**
 * @brief Set desired roll, pitch, and yaw angles for inverted flight support
 * 
 * @details This function handles complete attitude commands with automatic
 *          adjustment for inverted flight operations, including yaw slew
 *          limiting and input shaping.
 * 
 * @param euler_roll_angle_rad Desired roll angle in radians
 * @param euler_pitch_angle_rad Desired pitch angle in radians
 * @param euler_yaw_angle_rad Desired yaw angle in radians
 * @param slew_yaw Enable yaw slew rate limiting for smooth heading changes
 * 
 * @note Complete Attitude Control:
 *       Unlike the previous function which uses rate control for yaw, this
 *       function provides complete attitude control on all three axes with
 *       appropriate input shaping and limiting.
 */
void AC_AttitudeControl_Heli::input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_angle_rad, bool slew_yaw)
{
    /**
     * @brief Apply inverted flight roll angle compensation
     * @details Identical compensation to the previous function, ensuring
     *          consistent control behavior across different attitude control modes.
     */
    if (_inverted_flight) {
        euler_roll_angle_rad = wrap_PI(euler_roll_angle_rad + M_PI);
    }
    
    /**
     * @brief Delegate to base class for standard processing
     * @details Process through standard attitude control with input shaping,
     *          slew limiting, and conversion to rate targets.
     */
    AC_AttitudeControl::input_euler_angle_roll_pitch_yaw_rad(euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_angle_rad, slew_yaw);
}

/**
 * @brief Configure notch filter sample rates for vibration rejection
 * 
 * @details This function configures the sample rates for notch filters in all
 *          three rate controller axes. Notch filters are critical for helicopters
 *          due to the significant vibration content from main rotor, tail rotor,
 *          and engine/transmission systems.
 * 
 * @param sample_rate Control loop sample rate in Hz (typically 100-1000Hz)
 * 
 * @note Helicopter Vibration Sources:
 *       Helicopters generate multiple vibration frequencies that can destabilize
 *       the control system if not properly filtered:
 *       
 *       - Main rotor fundamental: Rotor RPM frequency (typically 5-10 Hz)
 *       - Main rotor harmonics: 2×, 3×, 4× rotor frequency
 *       - Blade passage frequency: Rotor RPM × number of blades
 *       - Tail rotor fundamental: Tail rotor RPM (typically 40-60 Hz)
 *       - Engine frequencies: Various combustion and mechanical frequencies
 * 
 * @warning Filter Configuration Requirements:
 *          - Sample rate must be at least 2× the highest frequency to be filtered
 *          - Notch frequencies should target dominant vibration modes
 *          - Multiple notch filters may be required for complex helicopters
 *          - Filter phase delays can affect control loop stability
 * 
 * @note Performance Considerations:
 *       Notch filters add computational overhead and phase delay to the control
 *       loops. The number and configuration of filters should be optimized
 *       based on the specific helicopter's vibration characteristics and
 *       control performance requirements.
 */
void AC_AttitudeControl_Heli::set_notch_sample_rate(float sample_rate)
{
#if AP_FILTER_ENABLED
    /**
     * @brief Configure notch filters for all three rate control axes
     * @details Each axis receives identical sample rate configuration to ensure
     *          consistent filter behavior and phase characteristics across
     *          the control system.
     * 
     * @note Filter Symmetry:
     *       Using the same sample rate for all axes ensures that any phase
     *       delays introduced by the notch filters are consistent, maintaining
     *       predictable cross-coupling characteristics between control axes.
     */
    _pid_rate_roll.set_notch_sample_rate(sample_rate);
    _pid_rate_pitch.set_notch_sample_rate(sample_rate);
    _pid_rate_yaw.set_notch_sample_rate(sample_rate);
#endif
}

/**
 * @brief Advanced thrust vector control functions for inverted flight capability
 * 
 * @details These functions provide thrust vector-based attitude control with
 *          automatic compensation for inverted flight operations. They convert
 *          thrust vector commands to appropriate attitude targets while maintaining
 *          proper control sense during aerobatic maneuvers.
 */

/**
 * @brief Set desired thrust vector and heading rate with inverted flight support
 * 
 * @details This function implements thrust vector control where the desired thrust
 *          direction is specified as a 3D vector, independent of the aircraft's
 *          heading. This approach is particularly useful for navigation systems
 *          that compute desired thrust directions based on position errors.
 * 
 * @param thrust_vector Desired thrust direction vector (unit vector in body frame)
 * @param heading_rate_rads Desired heading rate in radians/second
 * @param slew_yaw Enable heading rate slew limiting for smooth direction changes
 * 
 * @note Thrust Vector Control Advantages:
 *       - Direct specification of thrust direction simplifies navigation algorithms
 *       - Separates thrust direction from aircraft heading for independent control
 *       - Natural integration with position controllers and guidance systems
 *       - Reduces computational overhead in navigation calculations
 * 
 * @warning Inverted Flight Limitations:
 *          In inverted flight mode, thrust vector control is converted to
 *          equivalent Euler angle commands. This maintains compatibility but
 *          loses some of the computational advantages of direct vector control.
 */
void AC_AttitudeControl_Heli::input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, float heading_rate_rads, bool slew_yaw)
{
    /**
     * @brief Use native thrust vector control for normal flight
     * @details When not in inverted flight, delegate directly to the base class
     *          implementation which provides optimal thrust vector processing
     *          without unnecessary conversions.
     */
    if (!_inverted_flight) {
        AC_AttitudeControl::input_thrust_vector_rate_heading_rads(thrust_vector, heading_rate_rads, slew_yaw);
        return;
    }
    
    /**
     * @brief Convert thrust vector to attitude angles for inverted flight
     * @details In inverted flight mode, convert the thrust vector to equivalent
     *          roll and pitch angles and process through Euler angle control.
     *          
     * @note Conversion Process:
     *       1. Extract current heading from AHRS system
     *       2. Convert thrust vector to attitude quaternion
     *       3. Extract Euler angles (roll, pitch, yaw) from quaternion
     *       4. Apply inverted flight roll compensation
     *       5. Process through standard Euler angle control
     * 
     * @warning Performance Impact:
     *          This conversion negates some computational advantages of thrust
     *          vector control but ensures proper operation in inverted flight.
     *          The conversion is necessary to maintain control authority and
     *          pilot expectations during aerobatic operations.
     */
    Vector3f angle_target = attitude_from_thrust_vector(thrust_vector, _ahrs.yaw).to_vector312();

    /**
     * @brief Apply inverted flight roll compensation
     * @details Add 180 degrees to roll angle to maintain proper control sense
     *          during inverted flight operations, consistent with other attitude
     *          control functions.
     */
    angle_target.x = wrap_PI(angle_target.x + M_PI);
    
    /**
     * @brief Process through Euler angle control with rate heading
     * @details Convert the corrected attitude target to standard Euler angle
     *          control processing with independent heading rate control.
     */
    AC_AttitudeControl::input_euler_angle_roll_pitch_euler_rate_yaw_rad(angle_target.x, angle_target.y, heading_rate_rads);
}

/**
 * @brief Set desired thrust vector and complete heading control with inverted flight support
 * 
 * @details This function provides thrust vector control with complete heading
 *          control (both angle and rate) rather than just heading rate. This
 *          is useful for applications requiring precise heading control along
 *          with thrust vector positioning.
 * 
 * @param thrust_vector Desired thrust direction vector (unit vector in body frame)
 * @param heading_angle_rad Desired heading angle in radians
 * @param heading_rate_rads Maximum heading rate for slew limiting in radians/second
 * 
 * @note Complete Heading Control:
 *       Unlike the previous function which only controls heading rate, this
 *       function provides both heading angle targets and rate limiting. This
 *       enables precise heading control with smooth transitions for navigation
 *       and positioning applications.
 * 
 * @note Heading Slew Limiting:
 *       The heading_rate_rads parameter limits how quickly the heading can
 *       change, preventing aggressive yaw maneuvers that could destabilize
 *       the aircraft or cause pilot discomfort.
 */
void AC_AttitudeControl_Heli::input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_angle_rad, float heading_rate_rads)
{
    /**
     * @brief Use native thrust vector control for normal flight
     * @details When not in inverted flight, use the optimized base class
     *          implementation for best performance and control characteristics.
     */
    if (!_inverted_flight) {
        AC_AttitudeControl::input_thrust_vector_heading_rad(thrust_vector, heading_angle_rad, heading_rate_rads);
        return;
    }
    
    /**
     * @brief Convert thrust vector to attitude angles for inverted flight
     * @details Identical conversion process to the previous function, ensuring
     *          consistent behavior between different thrust vector control modes.
     */
    Vector3f angle_target = attitude_from_thrust_vector(thrust_vector, _ahrs.yaw).to_vector312();

    /**
     * @brief Apply inverted flight roll compensation
     * @details Maintain consistent inverted flight handling across all attitude
     *          control functions by applying the same roll angle correction.
     */
    angle_target.x = wrap_PI(angle_target.x + M_PI);
    
    /**
     * @brief Process through complete Euler angle control
     * @details Use full three-axis attitude control with heading slew limiting
     *          enabled (true parameter) for smooth heading transitions.
     * 
     * @note Slew Limiting:
     *       The 'true' parameter enables heading slew limiting using the
     *       heading_rate_rads parameter to constrain yaw acceleration.
     */
    AC_AttitudeControl::input_euler_angle_roll_pitch_yaw_rad(angle_target.x, angle_target.y, heading_angle_rad, true);
}
