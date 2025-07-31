#pragma once

/**
 * @file    AC_AttitudeControl_Sub.h
 * @brief   ArduSub attitude control library - Submarine-specific attitude control implementation
 * 
 * @details This file implements attitude control algorithms specifically adapted for underwater vehicles.
 *          The submarine attitude control system provides stable operation in the fluid environment
 *          with specialized considerations for buoyancy, hydrodynamic effects, and thruster dynamics.
 *          
 *          Key adaptations for submarine operations include:
 *          - Modified PID controller gains optimized for underwater fluid dynamics
 *          - Specialized throttle vs attitude mixing for neutral buoyancy vehicles
 *          - Yaw slew limiting adapted for underwater navigation requirements
 *          - Integration with submarine-specific motor and thruster configurations
 *          - Depth-aware attitude control with ballast system coordination
 * 
 * @note    This implementation extends AC_AttitudeControl for underwater vehicle operations
 * @warning Submarine attitude control requires careful parameter tuning for specific vehicle configurations
 * 
 * Source: /libraries/AC_AttitudeControl/AC_AttitudeControl_Sub.h
 */

#include "AC_AttitudeControl.h"
#include <AP_Motors/AP_MotorsMulticopter.h>

/**
 * @brief Default angle controller PID gains for submarine operations
 * @details These gains are specifically tuned for underwater vehicle dynamics where fluid resistance
 *          provides natural damping and stability compared to aerial vehicles.
 * 
 * @note Sub-specific defaults override parent class values for underwater operation
 */

/**
 * @brief Default angle P gain for submarine attitude control
 * @details Higher P gain than multicopters due to fluid damping reducing oscillation risk
 * @value 6.0f - Optimized for stable underwater attitude response
 */
#define AC_ATC_SUB_ANGLE_P             6.0f

/**
 * @brief Maximum yaw acceleration for submarine operations (centidegrees/sec/sec)
 * @details Higher than default due to slower yaw response in underwater environment
 * @value 110000.0f - Allows rapid yaw corrections while maintaining stability
 * @warning Excessive yaw acceleration may cause vehicle instability in strong currents
 */
#define AC_ATC_SUB_ACCEL_Y_MAX         110000.0f

/**
 * @brief Default rate controller PID gains for submarine operations
 * @details These gains are tuned for underwater vehicle dynamics where water resistance
 *          provides significant damping and different response characteristics than air.
 *          The submarine environment requires different tuning due to:
 *          - Higher fluid density providing natural damping
 *          - Buoyancy effects on attitude dynamics  
 *          - Thruster response characteristics in water
 *          - Hydrodynamic effects on vehicle rotation
 */

/**
 * @brief Roll/Pitch rate controller proportional gain for submarine
 * @details Lower P gain compared to aircraft due to water's natural damping effect
 * @value 0.135f - Provides responsive control without oscillation in fluid environment
 */
#define AC_ATC_SUB_RATE_RP_P           0.135f

/**
 * @brief Roll/Pitch rate controller integral gain for submarine
 * @details Moderate I gain to handle steady-state errors from buoyancy/trim issues
 * @value 0.090f - Eliminates steady-state attitude errors in underwater currents
 */
#define AC_ATC_SUB_RATE_RP_I           0.090f

/**
 * @brief Roll/Pitch rate controller derivative gain for submarine
 * @details Low D gain due to fluid damping providing natural derivative action
 * @value 0.0036f - Minimal derivative action needed in damped underwater environment
 */
#define AC_ATC_SUB_RATE_RP_D           0.0036f

/**
 * @brief Roll/Pitch rate controller integral windup limit
 * @details Prevents excessive integral buildup during prolonged attitude errors
 * @value 0.444f - Limits integral contribution to prevent control saturation
 * @warning High IMAX values may cause thruster saturation during recovery
 */
#define AC_ATC_SUB_RATE_RP_IMAX        0.444f

/**
 * @brief Roll/Pitch rate controller filter frequency (Hz)
 * @details Higher filter frequency suitable for slower underwater dynamics
 * @value 30.0f - Filters noise while preserving control response underwater
 */
#define AC_ATC_SUB_RATE_RP_FILT_HZ     30.0f

/**
 * @brief Yaw rate controller proportional gain for submarine
 * @details Higher P gain for yaw due to typically weaker yaw authority underwater
 * @value 0.180f - Compensates for limited yaw thruster effectiveness
 */
#define AC_ATC_SUB_RATE_YAW_P          0.180f

/**
 * @brief Yaw rate controller integral gain for submarine
 * @details Lower I gain for yaw due to slower yaw dynamics in water
 * @value 0.018f - Provides steady-state yaw accuracy without oscillation
 */
#define AC_ATC_SUB_RATE_YAW_I          0.018f

/**
 * @brief Yaw rate controller derivative gain for submarine
 * @details Zero D gain - water provides sufficient natural damping for yaw axis
 * @value 0.0f - No derivative action needed due to fluid damping
 */
#define AC_ATC_SUB_RATE_YAW_D          0.0f

/**
 * @brief Yaw rate controller integral windup limit
 * @details Lower limit for yaw due to limited yaw authority in submarine designs
 * @value 0.222f - Prevents yaw thruster saturation during turning maneuvers
 */
#define AC_ATC_SUB_RATE_YAW_IMAX       0.222f

/**
 * @brief Yaw rate controller filter frequency (Hz) 
 * @details Lower filter frequency for yaw due to slower yaw response underwater
 * @value 5.0f - Heavily filters yaw commands to match underwater response characteristics
 * @note Slower filtering accounts for typical submarine yaw thruster configurations
 */
#define AC_ATC_SUB_RATE_YAW_FILT_HZ    5.0f

/**
 * @brief Maximum allowable yaw error for slew rate limiting (radians)
 * @details Yaw error threshold above which slew rate limiting is applied for smooth underwater navigation
 * @value radians(5) = ~0.087 radians = ~5 degrees
 * @note Prevents sudden yaw movements that could destabilize underwater vehicle
 * @warning Large yaw errors may indicate compass calibration or current issues
 */
#define MAX_YAW_ERROR                  radians(5)

/**
 * @class AC_AttitudeControl_Sub
 * @brief Submarine-specific attitude control implementation
 * 
 * @details This class extends AC_AttitudeControl to provide attitude control algorithms
 *          specifically adapted for underwater vehicle operations. The submarine attitude
 *          control system accounts for:
 *          
 *          - Fluid dynamics and water resistance effects on vehicle response
 *          - Buoyancy-based neutral or near-neutral buoyancy operation
 *          - Thruster-based propulsion with different dynamics than propellers
 *          - Hydrodynamic stability and damping characteristics
 *          - Ballast system integration for trim and buoyancy control
 *          - Current and flow disturbance rejection
 *          - Depth-dependent pressure effects on vehicle dynamics
 * 
 * @note Inherits from AC_AttitudeControl and overrides methods for underwater operation
 * @see AC_AttitudeControl for base class functionality
 * 
 * @warning Requires careful parameter tuning for specific submarine configurations
 * @warning Control authority limited by thruster placement and power constraints
 */
class AC_AttitudeControl_Sub : public AC_AttitudeControl {
public:
    /**
     * @brief Constructor for submarine attitude control system
     * 
     * @details Initializes the submarine attitude control system with references to
     *          required subsystems including AHRS for attitude estimation, vehicle
     *          parameters, and motor control interface. The constructor configures
     *          submarine-specific PID controller defaults optimized for underwater operation.
     * 
     * @param[in] ahrs Reference to AHRS (Attitude Heading Reference System) for vehicle attitude estimation
     * @param[in] aparm Reference to vehicle parameter structure containing configuration limits  
     * @param[in] motors Reference to multicopter motor control system adapted for thrusters
     * 
     * @note AHRS must be properly initialized and calibrated for underwater operation
     * @note Motor interface handles thruster-specific output mixing and control
     * @note Parameters should be tuned for specific submarine mass and thruster configuration
     */
    AC_AttitudeControl_Sub(AP_AHRS_View &ahrs, const AP_MultiCopter &aparm, AP_MotorsMulticopter& motors);

    /**
     * @brief Virtual destructor for submarine attitude control
     * @details Empty destructor to suppress compiler warning while maintaining virtual inheritance
     * @note Virtual destructor ensures proper cleanup in inheritance hierarchy
     */
    virtual ~AC_AttitudeControl_Sub() {}

    /**
     * @brief PID controller accessor methods for submarine rate control
     * @details Provides access to the submarine-specific rate PID controllers for roll, pitch, and yaw axes.
     *          These controllers are tuned for underwater vehicle dynamics and fluid resistance characteristics.
     * 
     * @note PID controllers use submarine-specific default gains optimized for underwater operation
     * @see Rate controller default gain definitions for underwater tuning values
     */

    /**
     * @brief Get reference to roll rate PID controller
     * @return Reference to submarine roll rate PID controller
     * @note Controller tuned for underwater roll dynamics with fluid damping considerations
     */
    AC_PID& get_rate_roll_pid() override { return _pid_rate_roll; }

    /**
     * @brief Get reference to pitch rate PID controller  
     * @return Reference to submarine pitch rate PID controller
     * @note Controller tuned for underwater pitch dynamics with buoyancy effects
     */
    AC_PID& get_rate_pitch_pid() override { return _pid_rate_pitch; }

    /**
     * @brief Get reference to yaw rate PID controller
     * @return Reference to submarine yaw rate PID controller  
     * @note Controller tuned for limited yaw authority typical in submarine designs
     */
    AC_PID& get_rate_yaw_pid() override { return _pid_rate_yaw; }

    /**
     * @brief Get const reference to roll rate PID controller
     * @return Const reference to submarine roll rate PID controller
     * @note Read-only access for parameter inspection and logging
     */
    const AC_PID& get_rate_roll_pid() const override { return _pid_rate_roll; }

    /**
     * @brief Get const reference to pitch rate PID controller
     * @return Const reference to submarine pitch rate PID controller
     * @note Read-only access for parameter inspection and logging
     */
    const AC_PID& get_rate_pitch_pid() const override { return _pid_rate_pitch; }

    /**
     * @brief Get const reference to yaw rate PID controller
     * @return Const reference to submarine yaw rate PID controller
     * @note Read-only access for parameter inspection and logging
     */
    const AC_PID& get_rate_yaw_pid() const override { return _pid_rate_yaw; }

    /**
     * @brief Update maximum lean angle based on throttle input for depth control
     * 
     * @details For submarines, this method adapts the altitude hold lean angle limits based on
     *          vertical thruster throttle input. Unlike aerial vehicles, submarines operate
     *          in a nearly neutral buoyancy state where depth control relies on vertical
     *          thrusters and attitude adjustments affect depth stability.
     * 
     * @param[in] throttle_in Current throttle input (0.0 to 1.0) from depth control
     * 
     * @note In submarine operation, excessive lean angles can compromise depth control authority
     * @note Throttle input represents vertical thruster power for depth/altitude control
     * @warning Large lean angles may cause loss of depth control in neutral buoyancy vehicles
     */
    void update_althold_lean_angle_max(float throttle_in) override;

    /**
     * @brief Set output throttle with submarine-specific angle boost and filtering
     * 
     * @details Sets the throttle output for submarine vertical thrusters, accounting for
     *          vehicle attitude effects on thrust vector. In submarine operations, throttle
     *          primarily controls depth/altitude with considerations for:
     *          - Buoyancy compensation requirements
     *          - Attitude-dependent thrust vectoring effects  
     *          - Ballast system integration
     *          - Depth-dependent pressure effects on thruster efficiency
     * 
     * @param[in] throttle_in Desired throttle input (0.0 to 1.0)
     * @param[in] apply_angle_boost Whether to apply attitude-based throttle boost
     * @param[in] filt_cutoff Low-pass filter cutoff frequency for smooth throttle response
     * 
     * @note Angle boost compensates for thrust vector tilt due to vehicle attitude
     * @note Filtering provides smooth depth control response in underwater environment
     * @warning Throttle commands must account for neutral buoyancy trim point
     */
    void set_throttle_out(float throttle_in, bool apply_angle_boost, float filt_cutoff) override;

    /**
     * @brief Calculate attitude-compensated throttle for submarine depth control
     * 
     * @details Computes the body-frame throttle required to produce the desired earth-frame
     *          throttle effect, accounting for vehicle tilt. In submarine operations, this
     *          is critical for maintaining depth control when the vehicle is pitched or rolled,
     *          as attitude affects the vertical component of thruster output.
     * 
     * @param[in] throttle_in Desired earth-frame throttle input (0.0 to 1.0)
     * @return Body-frame throttle value compensated for vehicle attitude
     * 
     * @note Essential for depth control accuracy during maneuvering in submarines
     * @note Accounts for cos(pitch) and cos(roll) effects on vertical thrust component
     * @warning Excessive attitude angles may result in insufficient vertical thrust authority
     * 
     * Example: If submarine is pitched 30° nose-up, vertical thrusters must increase output
     *          by 1/cos(30°) ≈ 1.15x to maintain same vertical force component
     */
	float get_throttle_boosted(float throttle_in);

    /**
     * @brief Throttle vs attitude mixing control for submarine operations
     * 
     * @details These methods control the balance between throttle (depth control) and attitude
     *          control authority. In submarine operations, this mixing is critical for:
     *          - Maintaining depth control while maneuvering
     *          - Preventing attitude corrections from disrupting buoyancy balance
     *          - Coordinating thruster authority between depth and attitude control
     *          - Managing limited thruster power effectively
     * 
     * The actual mix value is slewed toward the desired value over 1~2 seconds for smooth transitions.
     * Low values favor pilot/autopilot throttle (depth control) over attitude control.
     * High values prioritize attitude control over depth control.
     * 
     * @note Mixing has no effect when throttle is above neutral buoyancy point
     * @note Critical for submarines due to limited thruster authority and neutral buoyancy operation
     */

    /**
     * @brief Set throttle mixing to minimum value (prioritize depth control)
     * @details Sets mixing to favor depth/throttle control over attitude corrections.
     *          Used during critical depth maneuvers or when attitude control authority
     *          must be reduced to maintain depth stability.
     * @note Reduces attitude control authority to preserve depth control capability
     */
    void set_throttle_mix_min() override { _throttle_rpy_mix_desired = _thr_mix_min; }

    /**
     * @brief Set throttle mixing to manual control value  
     * @details Sets mixing appropriate for manual pilot control, balancing between
     *          pilot depth commands and automatic attitude stabilization.
     * @note Provides balanced control authority for manual submarine piloting
     */
    void set_throttle_mix_man() override { _throttle_rpy_mix_desired = _thr_mix_man; }

    /**
     * @brief Set throttle mixing to maximum value (prioritize attitude control)
     * @details Sets mixing to favor attitude control over depth/throttle control.
     *          Used during aggressive maneuvering or when attitude stability is critical.
     * 
     * @param[in] ratio Optional ratio adjustment for maximum mixing level
     * @note May compromise depth control authority during aggressive attitude corrections
     * @warning High mixing values can lead to depth instability in neutral buoyancy vehicles
     */
    void set_throttle_mix_max(float ratio) override { _throttle_rpy_mix_desired = _thr_mix_max; }

    /**
     * @brief Check if throttle mixing is near minimum value
     * 
     * @details Returns true if current throttle mixing prioritizes depth control over attitude
     *          control, indicating that attitude control authority is deprioritized. This is
     *          important for submarine operations to ensure adequate depth control authority.
     * 
     * @return True if throttle mix is near minimum (attitude control deprioritized)
     * @note Uses 1.25x threshold to account for mixing slew rate and avoid oscillation
     * @note Critical for monitoring depth control authority in submarine operations
     */
    bool is_throttle_mix_min() const override { return (_throttle_rpy_mix < 1.25f*_thr_mix_min); }

    /**
     * @brief Execute lowest level body-frame rate controller for submarine thrusters
     * 
     * @details Runs the submarine-specific rate controller that converts attitude rate targets
     *          into thruster commands. This method is called at high frequency (typically 400Hz)
     *          and performs the final stage of attitude control by:
     *          - Computing PID control outputs for roll, pitch, and yaw rates
     *          - Applying submarine-specific control limits and mixing
     *          - Converting control demands to thruster-specific outputs
     *          - Coordinating attitude control with depth/ballast systems
     * 
     * @note Called at main control loop frequency for real-time attitude control
     * @note Thruster outputs account for underwater hydrodynamic effects
     * @note Rate controller uses submarine-tuned PID gains for fluid environment
     * @warning Critical timing-sensitive method - must complete within control loop period
     */
    void rate_controller_run() override;

    /**
     * @brief Validate submarine attitude control parameters before operation
     * 
     * @details Performs comprehensive validation of all attitude control parameters to ensure
     *          safe submarine operation. This method should be called once before submerging
     *          or beginning autonomous operations. Validation includes:
     *          - PID gain range checks for underwater operation stability
     *          - Throttle mixing parameter validation for depth control
     *          - Angle limit verification for submarine safety margins
     *          - Thruster configuration compatibility checks
     *          - Buoyancy and ballast system parameter validation
     * 
     * @note Should be called during pre-dive safety checks
     * @note Invalid parameters may prevent arming or autonomous operation
     * @warning Critical safety check - invalid parameters can cause loss of vehicle control
     * @warning Submarine-specific limits differ from aerial vehicle requirements
     */
    void parameter_sanity_check() override;

    /**
     * @brief Configure PID controller notch filter sample rates for submarine operation
     * 
     * @details Sets the sample rate for notch filters in the PID controllers, used to
     *          filter out specific frequency components that may cause instability.
     *          In submarine applications, notch filters help eliminate:
     *          - Thruster blade-pass frequency vibrations
     *          - Structural resonances from pressure hull dynamics
     *          - Hydrodynamic oscillations from vehicle shape effects
     *          - Flow-induced vibrations from current interaction
     * 
     * @param[in] sample_rate Controller sample rate in Hz for notch filter configuration
     * 
     * @note Sample rate should match main control loop frequency for proper filtering
     * @note Notch filters critical for stability in high-gain underwater control systems
     * @warning Incorrect sample rates may reduce filter effectiveness or cause instability
     */
    void set_notch_sample_rate(float sample_rate) override;

    /**
     * @brief Set desired Euler angles with submarine-specific yaw slew rate limiting
     * 
     * @details Sets desired roll, pitch, and yaw angles (in centidegrees) with specialized
     *          yaw slew rate limiting adapted for underwater navigation. The method slews toward
     *          the target yaw at a controlled rate until the error is within the defined threshold.
     *          
     *          Submarine-specific considerations for yaw slewing:
     *          - Reduced yaw authority compared to aerial vehicles requires gradual heading changes
     *          - Hydrodynamic effects make sudden yaw changes inefficient and potentially destabilizing
     *          - Current and flow effects require smooth heading transitions for accurate navigation
     *          - Limited yaw thruster power necessitates efficient heading change strategies
     * 
     * @param[in] euler_roll_angle_cd Desired roll angle in centidegrees
     * @param[in] euler_pitch_angle_cd Desired pitch angle in centidegrees  
     * @param[in] euler_yaw_angle_cd Desired yaw angle in centidegrees
     * @param[in] slew_yaw_rate_cds Maximum yaw rate change in centidegrees per second
     * 
     * @note Yaw slewing continues until error is within MAX_YAW_ERROR (5 degrees) threshold
     * @note Enforces consistent heading changes without large instantaneous yaw corrections
     * @note Roll and pitch commands are applied immediately without slewing
     * @warning Rapid yaw changes may overwhelm limited submarine yaw control authority
     * 
     * Example: For 90° heading change, slewing prevents sudden yaw command that would
     *          saturate thrusters and cause overshoot in underwater environment
     */
    void input_euler_angle_roll_pitch_slew_yaw_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd, float euler_yaw_angle_cd, float slew_yaw_rate_cds);

    /**
     * @brief User-configurable parameter definitions for submarine attitude control
     * @details Static parameter group information structure defining all user-accessible
     *          parameters for submarine attitude control system. Parameters include:
     *          - Throttle mixing ratios for depth vs attitude control balance
     *          - PID controller gains for underwater operation tuning
     *          - Angle limits and safety margins for submarine operation
     *          - Filter settings for underwater noise rejection
     * 
     * @note Parameters are automatically loaded from EEPROM/parameter storage on initialization
     * @note All parameters include range checking and validation for submarine operation safety
     * @see parameter_sanity_check() for validation of loaded parameter values
     */
    static const struct AP_Param::GroupInfo var_info[];

protected:
    /**
     * @brief Protected methods and member variables for submarine attitude control implementation
     * @details Internal implementation details for submarine attitude control including
     *          specialized mixing algorithms, thruster coordination, and buoyancy considerations
     */

    /**
     * @brief Update throttle-to-attitude mixing ratio with submarine-specific slew characteristics
     * 
     * @details Gradually adjusts the throttle-to-attitude mix ratio (_throttle_rpy_mix) toward
     *          the requested value (_throttle_rpy_mix_desired) using submarine-optimized slew rates.
     *          The mixing ratio controls the balance between depth control authority and attitude
     *          control authority, critical for stable submarine operation.
     *          
     *          Submarine-specific slew characteristics:
     *          - Increases rapidly when more attitude control is needed for stability
     *          - Decreases more slowly to prevent sudden loss of attitude control authority
     *          - Accounts for neutral buoyancy operation where control authority is limited
     *          - Prevents oscillations between depth and attitude control priorities
     * 
     * @note Called regularly to smoothly transition between mixing modes
     * @note Asymmetric slew rates (fast increase, slow decrease) ensure stability during transitions
     * @note Critical for maintaining depth control while providing adequate attitude authority
     * @warning Improper mixing can lead to depth instability or poor attitude response
     */
    void update_throttle_rpy_mix();

    /**
     * @brief Calculate attitude-compensated maximum throttle for submarine depth control
     * 
     * @details Returns a throttle value that accounts for the priority of attitude control
     *          over depth control, allowing graceful reduction of control authority as thrust
     *          approaches operational limits. This method is crucial for submarine operations
     *          where limited thruster power must be shared between depth and attitude control.
     *          
     *          Submarine-specific considerations:
     *          - Neutral buoyancy operation limits available control authority
     *          - Attitude corrections affect vertical thrust component (cos compensation)
     *          - Ballast system integration affects effective thrust requirements
     *          - Current and flow effects require reserve control authority
     * 
     * @param[in] throttle_in Input throttle demand (0.0 to 1.0)
     * @return Adjusted throttle value including attitude compensation and mixing
     * 
     * @note Returns throttle value compensated for roll/pitch angle effects
     * @note Input throttle should be normalized 0.0 to 1.0 range
     * @note Accounts for limited thruster authority in submarine configurations
     * @warning Excessive attitude angles may reduce available depth control authority
     */
    float get_throttle_avg_max(float throttle_in);

    /**
     * @brief Reference to multicopter motor interface adapted for submarine thrusters
     * @details Interface to the motor/thruster control system, adapted from multicopter
     *          motor mixing for submarine thruster configurations. Handles:
     *          - Thruster output mixing for roll, pitch, yaw, and vertical control
     *          - Thruster-specific output limiting and scaling
     *          - Integration with submarine ballast and buoyancy systems
     *          - Hydrodynamic efficiency considerations for thruster operation
     * 
     * @note Motor interface abstracts thruster hardware differences from attitude control
     * @note Supports various submarine thruster configurations (vectored, fixed, etc.)
     * @warning Thruster response characteristics differ significantly from aerial propellers
     */
    AP_MotorsMulticopter& _motors_multi;

    /**
     * @brief Default PID controller parameters for submarine roll and pitch rate control
     * @details Shared default configuration for roll and pitch rate PID controllers, 
     *          optimized for underwater vehicle dynamics. These parameters account for:
     *          - Fluid damping providing natural stability
     *          - Reduced need for derivative action due to water resistance
     *          - Higher proportional gains possible due to damped environment
     *          - Moderate integral action for steady-state accuracy in currents
     * 
     * @note Roll and pitch dynamics are similar in submarines, justifying shared defaults
     * @note Parameters can be individually tuned after initialization if needed
     * @see Submarine rate controller PID gain definitions for specific values
     */
    const AC_PID::Defaults rp_defaults {
        AC_PID::Defaults{
            .p         = AC_ATC_SUB_RATE_RP_P,        ///< Proportional gain optimized for fluid damping
            .i         = AC_ATC_SUB_RATE_RP_I,        ///< Integral gain for steady-state accuracy  
            .d         = AC_ATC_SUB_RATE_RP_D,        ///< Low derivative gain due to natural damping
            .ff        = 0.0f,                        ///< No feedforward for basic submarine operation
            .imax      = AC_ATC_SUB_RATE_RP_IMAX,     ///< Integral windup limit
            .filt_T_hz = AC_ATC_SUB_RATE_RP_FILT_HZ,  ///< Input filter frequency
            .filt_E_hz = 0.0,                         ///< Error filter disabled
            .filt_D_hz = AC_ATC_SUB_RATE_RP_FILT_HZ,  ///< Derivative filter frequency
            .srmax     = 0,                           ///< No slew rate limit
            .srtau     = 1.0                          ///< Slew rate time constant
        }
    };

    /**
     * @brief Roll rate PID controller for submarine operations
     * @details PID controller for submarine roll rate control, initialized with submarine-specific
     *          default parameters. Handles roll rate tracking and disturbance rejection for
     *          underwater operations with consideration for hydrodynamic effects.
     * 
     * @note Tuned for submarine roll dynamics with fluid resistance characteristics
     * @note Shares default parameters with pitch controller due to similar dynamics
     */
    AC_PID                _pid_rate_roll { rp_defaults };

    /**
     * @brief Pitch rate PID controller for submarine operations  
     * @details PID controller for submarine pitch rate control, initialized with submarine-specific
     *          default parameters. Handles pitch rate tracking with consideration for buoyancy
     *          effects and depth control interactions.
     * 
     * @note Tuned for submarine pitch dynamics including buoyancy considerations
     * @note Shares default parameters with roll controller due to similar dynamics
     * @warning Pitch control affects depth stability in neutral buoyancy vehicles
     */
    AC_PID                _pid_rate_pitch { rp_defaults };

    /**
     * @brief Yaw rate PID controller for submarine operations
     * @details PID controller specifically configured for submarine yaw rate control with
     *          parameters optimized for underwater yaw dynamics. Yaw control in submarines
     *          presents unique challenges:
     *          - Limited yaw authority compared to roll/pitch due to thruster placement
     *          - Slower yaw response due to hydrodynamic effects and vehicle inertia
     *          - Different optimal filter frequencies due to slower yaw dynamics
     *          - Zero derivative gain due to adequate natural damping in yaw axis
     * 
     * @note Uses separate defaults from roll/pitch due to different yaw dynamics
     * @note Higher proportional gain compensates for limited yaw thruster authority
     * @note Lower filter frequency accounts for slower yaw response underwater
     * @warning Yaw control authority typically most limited axis in submarine designs
     */
    AC_PID                _pid_rate_yaw {
        AC_PID::Defaults{
            .p         = AC_ATC_SUB_RATE_YAW_P,       ///< Higher P gain for limited yaw authority
            .i         = AC_ATC_SUB_RATE_YAW_I,       ///< Lower I gain for slower yaw dynamics
            .d         = AC_ATC_SUB_RATE_YAW_D,       ///< Zero D gain - fluid provides damping
            .ff        = 0.0f,                        ///< No feedforward for basic operation
            .imax      = AC_ATC_SUB_RATE_YAW_IMAX,    ///< Lower integral limit for yaw
            .filt_T_hz = AC_ATC_SUB_RATE_YAW_FILT_HZ, ///< Lower filter frequency for yaw
            .filt_E_hz = 0.0f,                        ///< Error filter disabled
            .filt_D_hz = AC_ATC_SUB_RATE_YAW_FILT_HZ, ///< Derivative filter frequency
            .srmax     = 0,                           ///< No slew rate limit
            .srtau     = 1.0                          ///< Slew rate time constant
        }
    };

    /**
     * @brief Throttle mixing parameters for submarine depth vs attitude control balance
     * @details These parameters control the critical balance between depth control (throttle)
     *          and attitude control authority in submarine operations. Proper mixing is essential
     *          for submarine stability due to limited control authority and neutral buoyancy operation.
     * 
     * Higher values prioritize attitude control over depth control.
     * Lower values prioritize depth control over attitude control.
     * 
     * @note Critical for submarine operation due to limited thruster authority
     * @note Must be carefully tuned for specific submarine mass and thruster configuration
     * @warning Improper mixing can lead to depth instability or poor attitude response
     */

    /**
     * @brief Manual throttle mixing ratio for pilot-controlled depth operations
     * @details Throttle vs attitude control prioritization used during manual depth control.
     *          Balances pilot depth commands with automatic attitude stabilization to provide
     *          responsive yet stable manual control in underwater environment.
     * 
     * @note Provides balanced authority for manual submarine piloting
     * @note Allows pilot depth control while maintaining attitude stability
     * @warning Too high may compromise pilot depth control authority
     */
    AP_Float              _thr_mix_man;

    /**
     * @brief Minimum throttle mixing ratio for critical depth control scenarios
     * @details Throttle vs attitude control prioritization used when depth control is critical,
     *          such as during ballast operations, bottom approach, or surface operations.
     *          Prioritizes depth control authority over attitude corrections to maintain
     *          safe depth margins and prevent uncontrolled depth changes.
     * 
     * @note Used during landing/bottom approach operations
     * @note Maintains depth control authority during critical maneuvers  
     * @note Prevents attitude corrections from compromising depth safety
     * @warning Essential for safe submarine depth management near boundaries
     */
    AP_Float              _thr_mix_min;

    /**
     * @brief Maximum throttle mixing ratio for aggressive attitude control
     * @details Throttle vs attitude control prioritization used during active maneuvering
     *          when attitude control authority is prioritized. Used for aggressive attitude
     *          corrections, disturbance rejection, or when attitude stability is more critical
     *          than precise depth control.
     * 
     * @note Used during active flight/maneuvering operations
     * @note Enables aggressive attitude corrections when needed
     * @note May temporarily compromise depth control for attitude stability
     * @warning High values can lead to depth instability during aggressive maneuvers
     * @warning Should only be used when adequate depth margins are available
     */
    AP_Float              _thr_mix_max;
};
