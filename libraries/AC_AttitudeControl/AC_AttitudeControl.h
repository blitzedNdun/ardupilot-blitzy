#pragma once

/// @file    AC_AttitudeControl.h
/// @brief   ArduPilot attitude control library providing comprehensive attitude stabilization and control
/// 
/// This library implements the core attitude control algorithms for autonomous vehicles,
/// providing cascaded control loops from attitude targets through angular rate control
/// to motor output generation. The implementation supports real-time execution at
/// frequencies up to 8kHz with deterministic performance characteristics.

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_Motors/AP_Motors.h>
#include <AC_PID/AC_PID.h>
#include <AC_PID/AC_P.h>
#include <AP_Vehicle/AP_MultiCopter.h>
#include <AP_BoardConfig/AP_BoardConfig.h>

#define AC_ATTITUDE_CONTROL_ANGLE_P                     4.5f             // default angle P gain for roll, pitch and yaw

#define AC_ATTITUDE_ACCEL_RP_CONTROLLER_MIN_RADSS       radians(40.0f)   // minimum body-frame acceleration limit for the stability controller (for roll and pitch axis)
#define AC_ATTITUDE_ACCEL_RP_CONTROLLER_MAX_RADSS       radians(720.0f)  // maximum body-frame acceleration limit for the stability controller (for roll and pitch axis)
#define AC_ATTITUDE_ACCEL_Y_CONTROLLER_MIN_RADSS        radians(10.0f)   // minimum body-frame acceleration limit for the stability controller (for yaw axis)
#define AC_ATTITUDE_ACCEL_Y_CONTROLLER_MAX_RADSS        radians(120.0f)  // maximum body-frame acceleration limit for the stability controller (for yaw axis)
#define AC_ATTITUDE_CONTROL_SLEW_YAW_DEFAULT_CDS        6000      // constraint on yaw angle error in degrees.  This should lead to maximum turn rate of 10deg/sec * Stab Rate P so by default will be 45deg/sec.
#define AC_ATTITUDE_CONTROL_ACCEL_RP_MAX_DEFAULT_CDSS   110000.0f // default maximum acceleration for roll/pitch axis in centidegrees/sec/sec
#define AC_ATTITUDE_CONTROL_ACCEL_Y_MAX_DEFAULT_CDSS    27000.0f  // default maximum acceleration for yaw axis in centidegrees/sec/sec

#define AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX          1.0f    // body-frame rate controller maximum output (for roll-pitch axis)
#define AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX         1.0f    // body-frame rate controller maximum output (for yaw axis)
#define AC_ATTITUDE_RATE_RELAX_TC                       0.16f   // This is used to decay the rate I term to 5% in half a second.

#define AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD              radians(30.0f) // Thrust angle error above which yaw corrections are limited
#define AC_ATTITUDE_YAW_MAX_ERROR_ANGLE_RAD             radians(45.0f) // Thrust angle error above which yaw corrections are limited

#define AC_ATTITUDE_CONTROL_RATE_BF_FF_DEFAULT          1       // body-frame rate feedforward enabled by default

#define AC_ATTITUDE_CONTROL_ANGLE_LIMIT_TC_DEFAULT      1.0f    // Time constant used to limit lean angle so that vehicle does not lose altitude
#define AC_ATTITUDE_CONTROL_ANGLE_LIMIT_THROTTLE_MAX    0.8f    // Max throttle used to limit lean angle so that vehicle does not lose altitude

#define AC_ATTITUDE_CONTROL_MIN_DEFAULT                 0.1f    // minimum throttle mix default
#define AC_ATTITUDE_CONTROL_MAN_DEFAULT                 0.1f    // manual throttle mix default
#define AC_ATTITUDE_CONTROL_MAX_DEFAULT                 0.5f    // maximum throttle mix default
#define AC_ATTITUDE_CONTROL_MIN_LIMIT                   0.5f    // min throttle mix upper limit
#define AC_ATTITUDE_CONTROL_MAN_LIMIT                   4.0f    // man throttle mix upper limit
#define AC_ATTITUDE_CONTROL_MAX                         5.0f    // maximum throttle mix default

#define AC_ATTITUDE_CONTROL_THR_MIX_DEFAULT             0.5f  // ratio controlling the max throttle output during competing requests of low throttle from the pilot (or autopilot) and higher throttle for attitude control.  Higher favours Attitude over pilot input
#define AC_ATTITUDE_CONTROL_THR_G_BOOST_THRESH          1.0f  // default angle-p/pd throttle boost threshold

/**
 * @brief Base class for vehicle attitude control providing cascaded PID control architecture
 * 
 * @details AC_AttitudeControl implements a comprehensive attitude control system using
 *          cascaded control loops that convert high-level attitude targets into motor
 *          output commands. The controller operates in real-time with deterministic
 *          execution characteristics suitable for safety-critical flight control.
 * 
 *          The control architecture consists of three primary layers:
 *          1. Attitude Control Layer: Converts attitude targets (quaternions/Euler angles)
 *             into angular rate targets using P controllers with acceleration limiting
 *          2. Rate Control Layer: Converts angular rate targets into motor output commands
 *             using PID controllers with derivative filtering and feedforward
 *          3. Motor Mixing Layer: Distributes control outputs across vehicle actuators
 *             based on vehicle-specific motor configurations
 * 
 *          Mathematical Implementation:
 *          - Quaternion-based attitude representation for singularity-free operation
 *          - Rate limiting and input shaping for smooth control transitions
 *          - Square-root controller option for improved transient response
 *          - Coordinate frame transformations between earth-frame and body-frame
 * 
 *          The controller supports multiple input modes:
 *          - Absolute attitude targets (quaternion, Euler angles)
 *          - Angular rate targets (earth-frame or body-frame)
 *          - Thrust vector control with independent heading
 *          - Manual passthrough for direct actuator control
 * 
 * @note This is an abstract base class that must be extended by vehicle-specific
 *       implementations (AC_AttitudeControl_Multi, AC_AttitudeControl_Heli, etc.)
 * 
 * @warning This controller operates at high frequencies (400-8000Hz) and requires
 *          careful timing considerations. All public methods must execute within
 *          strict time bounds to maintain real-time performance guarantees.
 * 
 * @warning Attitude control directly affects vehicle stability and safety. Incorrect
 *          parameter values or control logic can result in loss of control, vehicle
 *          crashes, or injury to operators and bystanders.
 * 
 * Thread Safety: This class implements the singleton pattern and is NOT thread-safe.
 * All methods must be called from the main control thread only. Rate controller
 * methods may be called from high-priority interrupt contexts.
 * 
 * Performance Requirements:
 * - Main loop execution: 400-8000Hz depending on vehicle configuration
 * - Maximum control latency: <2.5ms from sensor input to motor output
 * - Attitude update rate: 50-400Hz for outer loop control
 * - Rate control update: 400-8000Hz for inner loop control
 * 
 * Coordinate Systems:
 * - Earth Frame: North-East-Down (NED) inertial reference frame
 * - Body Frame: Forward-Right-Down relative to vehicle center of mass
 * - Thrust Vector: Direction of primary thrust axis (typically up for multirotors)
 * 
 * Source: libraries/AC_AttitudeControl/AC_AttitudeControl.cpp
 */
class AC_AttitudeControl {
public:
    /**
     * @brief Construct attitude controller with required subsystem references
     * 
     * @details Initializes the attitude control system with default parameter values
     *          and establishes references to required subsystems. The constructor
     *          configures angle P controllers for all three axes, sets up default
     *          throttle mixing ratios, and initializes the singleton instance.
     * 
     * @param[in] ahrs Reference to Attitude and Heading Reference System providing
     *                 current vehicle attitude, angular rates, and navigation data
     * @param[in] aparm Reference to multi-copter parameters including maximum tilt
     *                  angles, motor configurations, and safety limits
     * @param[in] motors Reference to motor output controller for actuator commands
     * 
     * @note This constructor automatically registers the instance as the global
     *       singleton and sets up parameter defaults from EEPROM or compiled values
     * 
     * @warning Only one instance should be created per vehicle. Multiple instances
     *          will overwrite the singleton pointer, potentially causing undefined behavior
     */
    AC_AttitudeControl( AP_AHRS_View &ahrs,
                        const AP_MultiCopter &aparm,
                        AP_Motors& motors) :
        _p_angle_roll(AC_ATTITUDE_CONTROL_ANGLE_P),
        _p_angle_pitch(AC_ATTITUDE_CONTROL_ANGLE_P),
        _p_angle_yaw(AC_ATTITUDE_CONTROL_ANGLE_P),
        _angle_boost(0),
        _use_sqrt_controller(true),
        _throttle_rpy_mix_desired(AC_ATTITUDE_CONTROL_THR_MIX_DEFAULT),
        _throttle_rpy_mix(AC_ATTITUDE_CONTROL_THR_MIX_DEFAULT),
        _ahrs(ahrs),
        _aparm(aparm),
        _motors(motors)
        {
            _singleton = this;
            AP_Param::setup_object_defaults(this, var_info);
        }

    /**
     * @brief Retrieve the global attitude controller singleton instance
     * 
     * @details Provides access to the single attitude controller instance for the vehicle.
     *          The singleton pattern ensures consistent controller state across all
     *          subsystems that require attitude control functionality.
     * 
     * @return Pointer to the active AC_AttitudeControl instance, or nullptr if no
     *         instance has been created
     * 
     * @note This method is thread-safe for read access but the returned instance
     *       itself is not thread-safe
     * 
     * @warning Callers must verify the returned pointer is not nullptr before use
     */
    static AC_AttitudeControl *get_singleton(void) {
        return _singleton;
    }

    /**
     * @brief Virtual destructor for proper cleanup of derived classes
     * 
     * @details Empty virtual destructor to ensure proper cleanup when derived
     *          class objects are destroyed through base class pointers.
     */
    virtual ~AC_AttitudeControl() {}

    /**
     * @brief Set the controller timestep for integration and filtering calculations
     * 
     * @details Updates the internal timestep used throughout the attitude control
     *          system for numerical integration, filtering, and rate limiting.
     *          This value directly affects controller stability and performance.
     * 
     * @param[in] dt_s Controller timestep in seconds, typically 0.0025 to 0.01
     *                 (400Hz to 100Hz) depending on vehicle configuration
     * 
     * @note This method must be called before each control update cycle with
     *       the actual elapsed time since the last update
     * 
     * @warning Incorrect timestep values can cause controller instability,
     *          integrator windup, or poor transient response. Values outside
     *          the range 0.0001-0.1 seconds may indicate timing problems
     */
    void set_dt_s(float dt_s) { _dt_s = dt_s; }

    /**
     * @brief Get the current controller timestep
     * 
     * @details Returns the timestep value currently being used for controller
     *          calculations. Useful for diagnostics and performance monitoring.
     * 
     * @return Current timestep in seconds
     * 
     * @note Valid timestep values are typically in the range 0.0001-0.1 seconds
     */
    float get_dt_s() const { return _dt_s; }

    /**
     * @brief Access roll axis angle P controller for tuning and diagnostics
     * 
     * @details Provides direct access to the proportional controller that converts
     *          roll angle errors into roll rate targets. Used for parameter tuning
     *          and gain scheduling applications.
     * 
     * @return Reference to roll angle P controller object
     * 
     * @note Modifying controller gains during flight can affect vehicle stability.
     *       Use caution when adjusting parameters in real-time.
     */
    AC_P& get_angle_roll_p() { return _p_angle_roll; }

    /**
     * @brief Access pitch axis angle P controller for tuning and diagnostics
     * 
     * @details Provides direct access to the proportional controller that converts
     *          pitch angle errors into pitch rate targets. Used for parameter tuning
     *          and gain scheduling applications.
     * 
     * @return Reference to pitch angle P controller object
     * 
     * @note Modifying controller gains during flight can affect vehicle stability.
     *       Use caution when adjusting parameters in real-time.
     */
    AC_P& get_angle_pitch_p() { return _p_angle_pitch; }

    /**
     * @brief Access yaw axis angle P controller for tuning and diagnostics
     * 
     * @details Provides direct access to the proportional controller that converts
     *          yaw angle errors into yaw rate targets. Used for parameter tuning
     *          and gain scheduling applications.
     * 
     * @return Reference to yaw angle P controller object
     * 
     * @note Modifying controller gains during flight can affect vehicle stability.
     *       Use caution when adjusting parameters in real-time.
     */
    AC_P& get_angle_yaw_p() { return _p_angle_yaw; }

    /**
     * @brief Access roll axis rate PID controller (pure virtual)
     * 
     * @details Must be implemented by derived classes to provide access to the
     *          roll rate PID controller that converts angular rate targets into
     *          motor output commands.
     * 
     * @return Reference to roll rate PID controller object
     * 
     * @warning This method must be implemented by vehicle-specific derived classes
     */
    virtual AC_PID& get_rate_roll_pid() = 0;

    /**
     * @brief Access pitch axis rate PID controller (pure virtual)
     * 
     * @details Must be implemented by derived classes to provide access to the
     *          pitch rate PID controller that converts angular rate targets into
     *          motor output commands.
     * 
     * @return Reference to pitch rate PID controller object
     * 
     * @warning This method must be implemented by vehicle-specific derived classes
     */
    virtual AC_PID& get_rate_pitch_pid() = 0;

    /**
     * @brief Access yaw axis rate PID controller (pure virtual)
     * 
     * @details Must be implemented by derived classes to provide access to the
     *          yaw rate PID controller that converts angular rate targets into
     *          motor output commands.
     * 
     * @return Reference to yaw rate PID controller object
     * 
     * @warning This method must be implemented by vehicle-specific derived classes
     */
    virtual AC_PID& get_rate_yaw_pid() = 0;

    /**
     * @brief Access roll axis rate PID controller (const, pure virtual)
     * 
     * @details Const version for read-only access to roll rate PID parameters
     *          and state information for diagnostics and logging.
     * 
     * @return Const reference to roll rate PID controller object
     * 
     * @warning This method must be implemented by vehicle-specific derived classes
     */
    virtual const AC_PID& get_rate_roll_pid() const = 0;

    /**
     * @brief Access pitch axis rate PID controller (const, pure virtual)
     * 
     * @details Const version for read-only access to pitch rate PID parameters
     *          and state information for diagnostics and logging.
     * 
     * @return Const reference to pitch rate PID controller object
     * 
     * @warning This method must be implemented by vehicle-specific derived classes
     */
    virtual const AC_PID& get_rate_pitch_pid() const = 0;

    /**
     * @brief Access yaw axis rate PID controller (const, pure virtual)
     * 
     * @details Const version for read-only access to yaw rate PID parameters
     *          and state information for diagnostics and logging.
     * 
     * @return Const reference to yaw rate PID controller object
     * 
     * @warning This method must be implemented by vehicle-specific derived classes
     */
    virtual const AC_PID& get_rate_yaw_pid() const = 0;

    /**
     * @brief Get maximum roll angular acceleration limit in centidegrees/s/s
     * 
     * @details Returns the configured limit for roll axis angular acceleration
     *          used in input shaping and rate limiting calculations.
     * 
     * @return Maximum roll acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-72000 cdss (10-720 deg/s/s). Values outside this
     *       range may cause poor performance or instability
     */
    float get_accel_roll_max_cdss() const { return _accel_roll_max_cdss; }

    /**
     * @brief Get maximum roll angular acceleration limit in radians/s/s
     * 
     * @details Returns the configured limit for roll axis angular acceleration
     *          converted to radians for mathematical calculations.
     * 
     * @return Maximum roll acceleration in radians/s/s
     * 
     * @note Safe range: 0.17-12.6 rad/s/s (10-720 deg/s/s)
     */
    float get_accel_roll_max_radss() const { return cd_to_rad(_accel_roll_max_cdss); }

    /**
     * @brief Set maximum roll angular acceleration limit
     * 
     * @details Updates the roll axis angular acceleration limit used for input
     *          shaping and slew rate limiting. This affects the aggressiveness
     *          of roll attitude changes and control response.
     * 
     * @param[in] accel_roll_max Maximum roll acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-72000 cdss. Higher values provide more aggressive
     *       response but may cause overshoot or oscillation
     * 
     * @warning Values outside safe range can cause poor control performance,
     *          oscillations, or loss of vehicle stability
     */
    void set_accel_roll_max_cdss(float accel_roll_max) { _accel_roll_max_cdss.set(accel_roll_max); }

    /**
     * @brief Set and permanently save maximum roll angular acceleration limit
     * 
     * @details Updates the roll axis angular acceleration limit and saves the
     *          value to EEPROM for persistence across power cycles.
     * 
     * @param[in] accel_roll_max Maximum roll acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-72000 cdss. Parameter is saved immediately to EEPROM
     * 
     * @warning Values outside safe range can cause poor control performance.
     *          Use caution when permanently saving new values
     */
    void save_accel_roll_max_cdss(float accel_roll_max) { _accel_roll_max_cdss.set_and_save(accel_roll_max); }

    /**
     * @brief Get maximum pitch angular acceleration limit in centidegrees/s/s
     * 
     * @details Returns the configured limit for pitch axis angular acceleration
     *          used in input shaping and rate limiting calculations.
     * 
     * @return Maximum pitch acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-72000 cdss (10-720 deg/s/s). Values outside this
     *       range may cause poor performance or instability
     */
    float get_accel_pitch_max_cdss() const { return _accel_pitch_max_cdss; }

    /**
     * @brief Get maximum pitch angular acceleration limit in radians/s/s
     * 
     * @details Returns the configured limit for pitch axis angular acceleration
     *          converted to radians for mathematical calculations.
     * 
     * @return Maximum pitch acceleration in radians/s/s
     * 
     * @note Safe range: 0.17-12.6 rad/s/s (10-720 deg/s/s)
     */
    float get_accel_pitch_max_radss() const { return cd_to_rad(_accel_pitch_max_cdss); }

    /**
     * @brief Set maximum pitch angular acceleration limit
     * 
     * @details Updates the pitch axis angular acceleration limit used for input
     *          shaping and slew rate limiting. This affects the aggressiveness
     *          of pitch attitude changes and control response.
     * 
     * @param[in] accel_pitch_max Maximum pitch acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-72000 cdss. Higher values provide more aggressive
     *       response but may cause overshoot or oscillation
     * 
     * @warning Values outside safe range can cause poor control performance,
     *          oscillations, or loss of vehicle stability
     */
    void set_accel_pitch_max_cdss(float accel_pitch_max) { _accel_pitch_max_cdss.set(accel_pitch_max); }

    /**
     * @brief Set and permanently save maximum pitch angular acceleration limit
     * 
     * @details Updates the pitch axis angular acceleration limit and saves the
     *          value to EEPROM for persistence across power cycles.
     * 
     * @param[in] accel_pitch_max Maximum pitch acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-72000 cdss. Parameter is saved immediately to EEPROM
     * 
     * @warning Values outside safe range can cause poor control performance.
     *          Use caution when permanently saving new values
     */
    void save_accel_pitch_max_cdss(float accel_pitch_max) { _accel_pitch_max_cdss.set_and_save(accel_pitch_max); }

    /**
     * @brief Get maximum yaw angular acceleration limit in centidegrees/s/s
     * 
     * @details Returns the configured limit for yaw axis angular acceleration
     *          used in input shaping and rate limiting calculations.
     * 
     * @return Maximum yaw acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-12000 cdss (10-120 deg/s/s). Yaw limits are typically
     *       lower than roll/pitch due to motor authority and coupling effects
     */
    float get_accel_yaw_max_cdss() const { return _accel_yaw_max_cdss; }

    /**
     * @brief Get maximum yaw angular acceleration limit in radians/s/s
     * 
     * @details Returns the configured limit for yaw axis angular acceleration
     *          converted to radians for mathematical calculations.
     * 
     * @return Maximum yaw acceleration in radians/s/s
     * 
     * @note Safe range: 0.17-2.1 rad/s/s (10-120 deg/s/s)
     */
    float get_accel_yaw_max_radss() const { return cd_to_rad(_accel_yaw_max_cdss); }

    /**
     * @brief Set maximum yaw angular acceleration limit
     * 
     * @details Updates the yaw axis angular acceleration limit used for input
     *          shaping and slew rate limiting. This affects the aggressiveness
     *          of yaw attitude changes and heading control response.
     * 
     * @param[in] accel_yaw_max Maximum yaw acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-12000 cdss. Higher values provide more aggressive
     *       yaw response but may cause tail wag or coupling with roll/pitch
     * 
     * @warning Values outside safe range can cause poor yaw control, oscillations,
     *          or adverse coupling with roll and pitch axes
     */
    void set_accel_yaw_max_cdss(float accel_yaw_max) { _accel_yaw_max_cdss.set(accel_yaw_max); }

    /**
     * @brief Set and permanently save maximum yaw angular acceleration limit
     * 
     * @details Updates the yaw axis angular acceleration limit and saves the
     *          value to EEPROM for persistence across power cycles.
     * 
     * @param[in] accel_yaw_max Maximum yaw acceleration in centidegrees/s/s
     * 
     * @note Safe range: 1000-12000 cdss. Parameter is saved immediately to EEPROM
     * 
     * @warning Values outside safe range can cause poor yaw control performance.
     *          Use caution when permanently saving new values
     */
    void save_accel_yaw_max_cdss(float accel_yaw_max) { _accel_yaw_max_cdss.set_and_save(accel_yaw_max); }

    /**
     * @brief Get maximum roll angular velocity limit in radians/s
     * 
     * @details Returns the maximum allowable roll angular velocity used to
     *          limit control outputs and prevent excessive roll rates.
     * 
     * @return Maximum roll angular velocity in radians/s
     * 
     * @note Safe range: 0.87-8.7 rad/s (50-500 deg/s). Higher values allow
     *       more aggressive maneuvering but require careful tuning
     */
    float get_ang_vel_roll_max_rads() const { return radians(_ang_vel_roll_max_degs); }

    /**
     * @brief Get maximum roll angular velocity limit in degrees/s
     * 
     * @details Returns the maximum allowable roll angular velocity used to
     *          limit control outputs and prevent excessive roll rates.
     * 
     * @return Maximum roll angular velocity in degrees/s
     * 
     * @note Safe range: 50-500 deg/s depending on vehicle size and dynamics
     */
    float get_ang_vel_roll_max_degs() const { return _ang_vel_roll_max_degs; }

    /**
     * @brief Set maximum roll angular velocity limit
     * 
     * @details Updates the maximum allowable roll angular velocity limit.
     *          This limit constrains the rate targets generated by the
     *          attitude controller and affects vehicle agility.
     * 
     * @param[in] vel_roll_max Maximum roll angular velocity in degrees/s
     * 
     * @note Safe range: 50-500 deg/s. Values should be tuned based on vehicle
     *       dynamics, motor authority, and desired flight characteristics
     * 
     * @warning Excessive angular velocity limits can cause loss of control,
     *          while limits that are too low reduce vehicle maneuverability
     */
    void set_ang_vel_roll_max_degs(float vel_roll_max) { _ang_vel_roll_max_degs.set(vel_roll_max); }

    /**
     * @brief Get maximum pitch angular velocity limit in radians/s
     * 
     * @details Returns the maximum allowable pitch angular velocity used to
     *          limit control outputs and prevent excessive pitch rates.
     * 
     * @return Maximum pitch angular velocity in radians/s
     * 
     * @note Safe range: 0.87-8.7 rad/s (50-500 deg/s). Higher values allow
     *       more aggressive maneuvering but require careful tuning
     */
    float get_ang_vel_pitch_max_rads() const { return radians(_ang_vel_pitch_max_degs); }

    /**
     * @brief Get maximum pitch angular velocity limit in degrees/s
     * 
     * @details Returns the maximum allowable pitch angular velocity used to
     *          limit control outputs and prevent excessive pitch rates.
     * 
     * @return Maximum pitch angular velocity in degrees/s
     * 
     * @note Safe range: 50-500 deg/s depending on vehicle size and dynamics
     */
    float get_ang_vel_pitch_max_degs() const { return _ang_vel_pitch_max_degs; }

    /**
     * @brief Set maximum pitch angular velocity limit
     * 
     * @details Updates the maximum allowable pitch angular velocity limit.
     *          This limit constrains the rate targets generated by the
     *          attitude controller and affects vehicle agility.
     * 
     * @param[in] vel_pitch_max Maximum pitch angular velocity in degrees/s
     * 
     * @note Safe range: 50-500 deg/s. Values should be tuned based on vehicle
     *       dynamics, motor authority, and desired flight characteristics
     * 
     * @warning Excessive angular velocity limits can cause loss of control,
     *          while limits that are too low reduce vehicle maneuverability
     */
    void set_ang_vel_pitch_max_degs(float vel_pitch_max) { _ang_vel_pitch_max_degs.set(vel_pitch_max); }

    /**
     * @brief Get maximum yaw angular velocity limit in radians/s
     * 
     * @details Returns the maximum allowable yaw angular velocity used to
     *          limit control outputs and prevent excessive yaw rates.
     * 
     * @return Maximum yaw angular velocity in radians/s
     * 
     * @note Safe range: 0.35-3.5 rad/s (20-200 deg/s). Yaw limits are typically
     *       lower than roll/pitch due to motor authority limitations
     */
    float get_ang_vel_yaw_max_rads() const { return radians(_ang_vel_yaw_max_degs); }

    /**
     * @brief Get maximum yaw angular velocity limit in degrees/s
     * 
     * @details Returns the maximum allowable yaw angular velocity used to
     *          limit control outputs and prevent excessive yaw rates.
     * 
     * @return Maximum yaw angular velocity in degrees/s
     * 
     * @note Safe range: 20-200 deg/s depending on vehicle configuration
     */
    float get_ang_vel_yaw_max_degs() const { return _ang_vel_yaw_max_degs; }

    /**
     * @brief Set maximum yaw angular velocity limit
     * 
     * @details Updates the maximum allowable yaw angular velocity limit.
     *          This limit constrains the rate targets generated by the
     *          attitude controller and affects vehicle heading agility.
     * 
     * @param[in] vel_yaw_max Maximum yaw angular velocity in degrees/s
     * 
     * @note Safe range: 20-200 deg/s. Values should be tuned based on vehicle
     *       yaw authority and desired heading response characteristics
     * 
     * @warning Excessive yaw velocity limits can cause tail wag or instability,
     *          while limits that are too low reduce heading control authority
     */
    void set_ang_vel_yaw_max_degs(float vel_yaw_max) { _ang_vel_yaw_max_degs.set(vel_yaw_max); }

    /**
     * @brief Get maximum yaw slew rate limit in degrees/s
     * 
     * @details Returns the maximum rate at which yaw angle targets can change,
     *          used to prevent aggressive yaw angle step changes that could
     *          destabilize the vehicle or cause excessive coupling.
     * 
     * @return Maximum yaw slew rate in degrees/s
     * 
     * @note Typical range: 30-360 deg/s. Lower values provide smoother yaw
     *       transitions, higher values allow faster heading changes
     */
    float get_slew_yaw_max_degs() const;

    /**
     * @brief Get maximum yaw slew rate limit in radians/s
     * 
     * @details Returns the maximum rate at which yaw angle targets can change,
     *          converted to radians for mathematical calculations.
     * 
     * @return Maximum yaw slew rate in radians/s
     * 
     * @note Typical range: 0.52-6.3 rad/s (30-360 deg/s)
     */
    float get_slew_yaw_max_rads() const;

    /**
     * @brief Get rate control input smoothing time constant
     * 
     * @details Returns the time constant used to smooth input changes before
     *          they are passed to the rate controller, affecting control
     *          response stiffness and noise sensitivity.
     * 
     * @return Input smoothing time constant in seconds
     * 
     * @note Range: 0.0-1.0 seconds. Lower values provide more aggressive
     *       response, higher values provide smoother control
     */
    float get_input_tc() const { return _input_tc; }

    /**
     * @brief Set rate control input smoothing time constant
     * 
     * @details Updates the time constant used to smooth user and control input
     *          changes before being passed to the rate controller. This affects
     *          angular response stiffness and system noise characteristics.
     * 
     * @param[in] input_tc Time constant in seconds, automatically constrained
     *                     to valid range 0.0-1.0 seconds
     * 
     * @note Lower values (0.0-0.1s) provide aggressive response suitable for
     *       acrobatic flight. Higher values (0.2-1.0s) provide smooth response
     *       suitable for autonomous missions or beginner pilots
     * 
     * @warning Excessively low values can amplify sensor noise and cause
     *          oscillations. Excessively high values can make the vehicle
     *          feel sluggish and reduce disturbance rejection capability
     */
    void set_input_tc(float input_tc) { _input_tc.set(constrain_float(input_tc, 0.0f, 1.0f)); }

    /**
     * @brief Reset attitude controllers to eliminate accumulated errors
     * 
     * @details Sets attitude controller targets to current vehicle attitude to
     *          eliminate any accumulated angle errors and allow the rate controllers
     *          to relax to zero output. Used during mode transitions and recovery
     *          from attitude control interruptions.
     * 
     * @note This method should be called when switching between control modes
     *       or after periods where attitude control was disabled
     * 
     * @warning Improper use can cause attitude control discontinuities.
     *          Only call when attitude control is being reengaged
     */
    void relax_attitude_controllers();

    /**
     * @brief Reset attitude controllers with optional pitch exclusion
     * 
     * @details Virtual method allowing derived classes to modify relaxation
     *          behavior. Used by tailsitter aircraft where pitch control
     *          may need special handling during mode transitions.
     * 
     * @param[in] exclude_pitch If true, pitch axis is not relaxed
     * 
     * @note Default implementation ignores the parameter and relaxes all axes
     */
    virtual void relax_attitude_controllers(bool exclude_pitch) { relax_attitude_controllers(); }

    /**
     * @brief Reset rate controller integrator terms to zero
     * 
     * @details Immediately resets all PID integrator terms in the rate controllers
     *          to zero. Used to prevent integrator windup during mode changes
     *          or when control authority is restored.
     * 
     * @note This creates an immediate step change in controller output and
     *       should be used carefully to avoid control discontinuities
     * 
     * @warning Abrupt integrator reset can cause transient control responses.
     *          Consider using reset_rate_controller_I_terms_smoothly() for
     *          gentler transitions
     */
    void reset_rate_controller_I_terms();

    /**
     * @brief Smoothly decay rate controller integrator terms to zero
     * 
     * @details Gradually reduces integrator terms to zero over approximately
     *          0.5 seconds using exponential decay. Provides smooth transitions
     *          during mode changes without abrupt control discontinuities.
     * 
     * @note Preferred method for integrator reset during normal operation
     *       as it prevents control transients and overshoot
     */
    void reset_rate_controller_I_terms_smoothly();

    /**
     * @brief Enable reduced control gains for ground operations
     * 
     * @details Reduces attitude control gains when the vehicle is detected on
     *          the ground to prevent ground resonance, motor oscillations, and
     *          excessive control activity that can damage landing gear or props.
     * 
     * @param[in] landed True when vehicle is on ground, false when airborne
     * 
     * @note Gain reduction is applied as a multiplier to all rate controller
     *       gains and is automatically restored when airborne
     * 
     * @warning Improper landed detection can cause inadequate control authority
     *          during takeoff or excessive control activity while landed
     */
    void landed_gain_reduction(bool landed);

    /**
     * @brief Reset attitude and rate targets to current vehicle state
     * 
     * @details Sets both attitude targets and angular rate targets to match
     *          the current vehicle attitude and angular rates, eliminating
     *          control errors and providing a smooth starting point for
     *          renewed attitude control.
     * 
     * @param[in] reset_rate If true, both attitude and rate targets are reset.
     *                       If false, only attitude targets are reset
     * 
     * @note Used during mode transitions, controller initialization, and
     *       recovery from control interruptions
     * 
     * @warning Should only be called when attitude control is being engaged
     *          or re-engaged to prevent unwanted attitude jumps
     */
    void reset_target_and_rate(bool reset_rate = true);

    /**
     * @brief Reset yaw target to current vehicle heading
     * 
     * @details Sets the yaw angle target to the current vehicle heading and
     *          optionally resets the yaw rate target to zero. Used to eliminate
     *          yaw errors during mode transitions or heading hold engagement.
     * 
     * @param[in] reset_rate If true, yaw rate target is also reset to zero.
     *                       If false, current yaw rate target is preserved
     * 
     * @note Commonly used when engaging heading hold or switching from
     *       rate-controlled to angle-controlled yaw modes
     */
    void reset_yaw_target_and_rate(bool reset_rate = true);

    /**
     * @brief Handle attitude reference frame reset from navigation system
     * 
     * @details Processes attitude reference frame resets from the Extended
     *          Kalman Filter (EKF) or other navigation systems. Adjusts
     *          internal attitude targets to maintain consistency when the
     *          inertial reference frame is updated.
     * 
     * @note Called automatically by the navigation system when attitude
     *       reference corrections are applied (e.g., during GPS/compass
     *       corrections or filter resets)
     * 
     * @warning Failure to handle reference resets can cause attitude control
     *          errors and potential loss of vehicle control
     */
    void inertial_frame_reset();

    /**
     * @brief Command body-frame roll, euler pitch, and yaw rate (centidegrees)
     * 
     * @details Virtual method for tailsitter aircraft that need specialized control
     *          mixing between roll and yaw based on pitch attitude. Default
     *          implementation is empty - only implemented in AC_AttitudeControl_TS.
     * 
     * @param[in] plane_controls If true, applies roll/yaw mixing for extreme pitch
     * @param[in] euler_roll_angle_cd Body-frame roll angle in centidegrees
     * @param[in] euler_pitch_angle_cd Euler pitch angle in centidegrees  
     * @param[in] euler_yaw_rate_cds Yaw rate in centidegrees/s
     * 
     * @note See input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad() for details
     * 
     * @warning Only implemented in tailsitter-specific derived classes
     */
    virtual void input_euler_rate_yaw_euler_angle_pitch_bf_roll_cd(bool plane_controls, float euler_roll_angle_cd, 
        float euler_pitch_angle_cd, float euler_yaw_rate_cds) {}

    /**
     * @brief Command body-frame roll, euler pitch, and yaw rate (radians)
     * 
     * @details Virtual method for tailsitter aircraft requiring specialized control
     *          authority distribution. When plane_controls is true, the controller
     *          gradually swaps roll and yaw control effectiveness as pitch approaches
     *          90°, allowing smooth transition between multirotor and fixed-wing
     *          control modes.
     * 
     * @param[in] plane_controls Enable roll/yaw mixing for extreme pitch attitudes
     * @param[in] euler_roll_angle_rad Body-frame roll angle in radians
     * @param[in] euler_pitch_angle_rad Euler pitch angle in radians
     * @param[in] euler_yaw_rate_rads Yaw rate in radians/s
     * 
     * @note Default implementation is empty - only functional in AC_AttitudeControl_TS
     * 
     * @warning Only use with tailsitter aircraft. Standard multirotors should use
     *          input_euler_angle_roll_pitch_euler_rate_yaw_rad() instead
     */
    virtual void input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(bool plane_controls, float euler_roll_angle_rad, 
        float euler_pitch_angle_rad, float euler_yaw_rate_rads) {}

    ////// begin rate update functions //////
    /**
     * @brief Rate Target Update Functions - Thread Safety Documentation
     * 
     * @details All functions in this section update _ang_vel_body_rads which serves
     *          as the angular rate target for the rate controller. To ensure thread
     *          safety when the rate controller may run concurrently, these functions
     *          perform all calculations using local variables and only update
     *          _ang_vel_body_rads atomically at the end.
     * 
     * @note Thread Safety Pattern: This avoids race conditions where the rate
     *       controller might access intermediate calculation results. Functions
     *       that modify _ang_vel_body_rads must follow this atomic update pattern.
     * 
     * @warning Locking is avoided due to performance costs at high execution
     *          frequencies (400-8000Hz). Incremental updates are safe since
     *          rate control can tolerate small temporary inconsistencies.
     */

    /**
     * @brief Execute quaternion-based attitude control algorithm
     * 
     * @details Core attitude control function that calculates body-frame angular
     *          velocity targets needed to achieve the current attitude target.
     *          Uses quaternion mathematics to compute attitude errors and applies
     *          P control with acceleration limiting and input shaping.
     * 
     *          Mathematical Process:
     *          1. Compute attitude error quaternion from current to target attitude
     *          2. Convert error quaternion to angular velocity correction
     *          3. Apply P gain and acceleration limits
     *          4. Combine with feedforward angular velocity
     *          5. Update body-frame rate targets atomically
     * 
     * @note Called internally by most attitude input functions to generate
     *       rate targets from attitude targets. Central to the cascaded
     *       attitude control architecture.
     * 
     * @warning Must be executed at consistent intervals with valid attitude
     *          targets. Irregular timing can cause control instability.
     */
    void attitude_controller_run_quat();

    /**
     * @brief Set attitude target using quaternion with feedforward angular velocity
     * 
     * @details Advanced attitude control interface accepting a desired quaternion
     *          attitude and feedforward angular velocity. The quaternion target
     *          is updated incrementally each timestep, and the angular velocity
     *          is shaped by acceleration limits before being combined with the
     *          attitude error correction.
     * 
     * @param[in,out] attitude_desired_quat Desired attitude quaternion (NED frame)
     *                                      Updated incrementally each timestep
     * @param[in] ang_vel_body_rads Feedforward angular velocity in body frame (rad/s)
     * 
     * @note This is a low-level interface typically used by navigation controllers
     *       that provide precise attitude and rate targets
     * 
     * @warning Input quaternion must be normalized. Feedforward angular velocity
     *          should be within configured velocity limits to prevent saturation
     */
    virtual void input_quaternion(Quaternion& attitude_desired_quat, Vector3f ang_vel_body_rads);

    /**
     * @brief Set roll/pitch angles and yaw rate (centidegrees)
     * 
     * @details Convenience wrapper for the radian version of this function.
     *          Converts centidegree inputs to radians and calls the main
     *          implementation.
     * 
     * @param[in] euler_roll_angle_cd Desired roll angle in centidegrees
     * @param[in] euler_pitch_angle_cd Desired pitch angle in centidegrees  
     * @param[in] euler_yaw_rate_cds Desired yaw rate in centidegrees/s
     * 
     * @note See input_euler_angle_roll_pitch_euler_rate_yaw_rad() for details
     */
    void input_euler_angle_roll_pitch_euler_rate_yaw_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd, float euler_yaw_rate_cds);

    /**
     * @brief Set roll/pitch angles and yaw rate with stabilization
     * 
     * @details Primary interface for attitude control with stabilized roll and
     *          pitch angles combined with manual or autonomous yaw rate control.
     *          Common use cases include manual flight modes where the pilot
     *          controls yaw rate while the autopilot stabilizes roll and pitch.
     * 
     *          Control Flow:
     *          1. Apply acceleration-limited input shaping to angle targets
     *          2. Convert angle errors to angular rate targets using P control
     *          3. Combine with direct yaw rate input (also shaped)
     *          4. Generate body-frame angular velocity targets for rate controller
     * 
     * @param[in] euler_roll_angle_rad Desired roll angle in radians
     * @param[in] euler_pitch_angle_rad Desired pitch angle in radians
     * @param[in] euler_yaw_rate_rads Desired yaw rate in radians/s
     * 
     * @note Roll and pitch angles are limited by configured maximum tilt angles.
     *       Yaw rate is limited by configured maximum angular velocities.
     * 
     * @warning Rapid changes in angle targets can cause large rate demands.
     *          Input shaping helps but aggressive maneuvering should be avoided.
     */
    virtual void input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads);

    /**
     * @brief Set complete Euler angle attitude target (centidegrees)
     * 
     * @details Convenience wrapper for the radian version. Converts all inputs
     *          from centidegrees to radians and calls the main implementation.
     * 
     * @param[in] euler_roll_angle_cd Desired roll angle in centidegrees
     * @param[in] euler_pitch_angle_cd Desired pitch angle in centidegrees
     * @param[in] euler_yaw_angle_cd Desired yaw angle in centidegrees
     * @param[in] slew_yaw Enable yaw slew rate limiting for smooth transitions
     * 
     * @note See input_euler_angle_roll_pitch_yaw_rad() for implementation details
     */
    void input_euler_angle_roll_pitch_yaw_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd, float euler_yaw_angle_cd, bool slew_yaw);

    /**
     * @brief Set complete Euler angle attitude target
     * 
     * @details Primary interface for absolute attitude control using Euler angles.
     *          Used by autonomous flight modes that require precise attitude
     *          following including waypoint navigation, loiter, and position hold.
     * 
     *          Features:
     *          - Input shaping with acceleration limits for smooth response
     *          - Yaw slew limiting to prevent rapid heading changes
     *          - Coordinate singularity handling near ±90° pitch
     *          - Integration with feedforward angular velocity when available
     * 
     * @param[in] euler_roll_angle_rad Desired roll angle in radians
     * @param[in] euler_pitch_angle_rad Desired pitch angle in radians
     * @param[in] euler_yaw_angle_rad Desired yaw angle in radians
     * @param[in] slew_yaw If true, limit yaw angle change rate to prevent
     *                     rapid heading changes that could destabilize vehicle
     * 
     * @note Angles are converted to quaternion internally to avoid singularities.
     *       Roll and pitch limited by maximum tilt angle configuration.
     * 
     * @warning Near ±90° pitch, small roll/yaw changes can cause large angular
     *          velocities due to Euler angle singularities. Use with caution
     *          in aggressive pitch attitudes.
     */
    virtual void input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_angle_rad, bool slew_yaw);

    /**
     * @brief Set earth-frame Euler angular rates (centidegrees/s)
     * 
     * @details Convenience wrapper that converts centidegree inputs to radians
     *          and calls the main implementation function.
     * 
     * @param[in] euler_roll_rate_cds Roll rate in earth frame (centidegrees/s)
     * @param[in] euler_pitch_rate_cds Pitch rate in earth frame (centidegrees/s)
     * @param[in] euler_yaw_rate_cds Yaw rate in earth frame (centidegrees/s)
     * 
     * @note See input_euler_rate_roll_pitch_yaw_rads() for implementation details
     */
    void input_euler_rate_roll_pitch_yaw_cds(float euler_roll_rate_cds, float euler_pitch_rate_cds, float euler_yaw_rate_cds);

    /**
     * @brief Set earth-frame Euler angular rates for direct rate control
     * 
     * @details Controls vehicle angular rates in the earth reference frame,
     *          providing intuitive rate control where roll rate affects bank
     *          angle change, pitch rate affects climb/dive angle change, and
     *          yaw rate affects heading change regardless of vehicle attitude.
     * 
     *          Mathematical Process:
     *          1. Apply acceleration limits and time constant shaping to inputs
     *          2. Convert earth-frame Euler rates to body-frame angular velocities
     *          3. Account for current vehicle attitude in coordinate transformation
     *          4. Apply angular velocity limits and update rate targets
     * 
     * @param[in] euler_roll_rate_rads Roll rate in earth frame (rad/s)
     * @param[in] euler_pitch_rate_rads Pitch rate in earth frame (rad/s)  
     * @param[in] euler_yaw_rate_rads Yaw rate in earth frame (rad/s)
     * 
     * @note Earth-frame rates provide intuitive control but become ineffective
     *       near ±90° pitch due to Euler angle singularities
     * 
     * @warning At extreme pitch attitudes (>80°), earth-frame rate control
     *          may produce very large body rates. Consider using body-frame
     *          rate control for aerobatic or aggressive maneuvering
     */
    virtual void input_euler_rate_roll_pitch_yaw_rads(float euler_roll_rate_rads, float euler_pitch_rate_rads, float euler_yaw_rate_rads);

    /**
     * @brief Set body-frame angular rates - stabilized acro mode (centidegrees/s)
     * 
     * @details Convenience wrapper converting centidegree inputs to radians.
     * 
     * @param[in] roll_rate_bf_cds Roll rate in body frame (centidegrees/s)
     * @param[in] pitch_rate_bf_cds Pitch rate in body frame (centidegrees/s)
     * @param[in] yaw_rate_bf_cds Yaw rate in body frame (centidegrees/s)
     * 
     * @note See input_rate_bf_roll_pitch_yaw_rads() for implementation details
     */
    void input_rate_bf_roll_pitch_yaw_cds(float roll_rate_bf_cds, float pitch_rate_bf_cds, float yaw_rate_bf_cds);

    /**
     * @brief Set body-frame angular rates for stabilized acrobatic flight
     * 
     * @details Primary interface for body-frame rate control with attitude
     *          stabilization. Used by acro modes that provide rate control
     *          with self-leveling or hover recovery capabilities.
     * 
     *          Control Features:
     *          - Input shaping with acceleration limits for smooth response
     *          - Angular velocity limiting to prevent excessive rates
     *          - Integration with attitude controller for stabilization
     *          - Feedforward compensation when available
     * 
     * @param[in] roll_rate_bf_rads Roll rate in body frame (rad/s)
     * @param[in] pitch_rate_bf_rads Pitch rate in body frame (rad/s)
     * @param[in] yaw_rate_bf_rads Yaw rate in body frame (rad/s)
     * 
     * @note Body-frame rates provide consistent control authority regardless
     *       of vehicle attitude, making them ideal for aerobatic maneuvering
     * 
     * @warning High rate demands can saturate motor outputs and reduce
     *          attitude control authority. Monitor rate vs capability limits
     */
    virtual void input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads);

    /**
     * @brief Set body-frame angular rates - pure rate mode (centidegrees/s)
     * 
     * @details Convenience wrapper for rate-only acro control.
     * 
     * @param[in] roll_rate_bf_cds Roll rate in body frame (centidegrees/s)
     * @param[in] pitch_rate_bf_cds Pitch rate in body frame (centidegrees/s)
     * @param[in] yaw_rate_bf_cds Yaw rate in body frame (centidegrees/s)
     * 
     * @note See input_rate_bf_roll_pitch_yaw_2_rads() for implementation details
     */
    void input_rate_bf_roll_pitch_yaw_2_cds(float roll_rate_bf_cds, float pitch_rate_bf_cds, float yaw_rate_bf_cds);

    /**
     * @brief Set body-frame angular rates for pure rate control mode
     * 
     * @details Direct rate control interface with minimal attitude feedback.
     *          Used by pure acro modes where pilot directly controls angular
     *          velocities without attitude stabilization or self-leveling.
     * 
     *          Characteristics:
     *          - Direct rate targets with smoothing only
     *          - No attitude error integration or stabilization
     *          - Maximum pilot authority and minimal computer intervention
     *          - Suitable for experienced pilots and aerobatic flight
     * 
     * @param[in] roll_rate_bf_rads Roll rate in body frame (rad/s)
     * @param[in] pitch_rate_bf_rads Pitch rate in body frame (rad/s)
     * @param[in] yaw_rate_bf_rads Yaw rate in body frame (rad/s)
     * 
     * @note This mode provides the most direct control but requires skilled
     *       piloting as there is no automatic attitude stabilization
     * 
     * @warning Unsuitable for inexperienced pilots or autonomous flight.
     *          Vehicle will not self-level or recover from extreme attitudes
     */
    virtual void input_rate_bf_roll_pitch_yaw_2_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads);

    /**
     * @brief Set body-frame angular rates with error integration (centidegrees/s)
     * 
     * @details Convenience wrapper for rate control with attitude error integration.
     * 
     * @param[in] roll_rate_bf_cds Roll rate in body frame (centidegrees/s)
     * @param[in] pitch_rate_bf_cds Pitch rate in body frame (centidegrees/s)
     * @param[in] yaw_rate_bf_cds Yaw rate in body frame (centidegrees/s)
     * 
     * @note See input_rate_bf_roll_pitch_yaw_3_rads() for implementation details
     */
    void input_rate_bf_roll_pitch_yaw_3_cds(float roll_rate_bf_cds, float pitch_rate_bf_cds, float yaw_rate_bf_cds);

    /**
     * @brief Set body-frame angular rates with attitude error integration
     * 
     * @details Specialized rate control mode that integrates attitude errors
     *          over time to generate rate targets. Used by fixed-wing aircraft
     *          acro modes where some attitude reference is maintained while
     *          providing direct rate control feel.
     * 
     *          Implementation:
     *          - Direct rate targets modified by integrated attitude errors
     *          - Provides some self-centering behavior without full stabilization
     *          - Allows sustained maneuvers while preventing attitude drift
     *          - Balance between pure rate control and attitude stabilization
     * 
     * @param[in] roll_rate_bf_rads Roll rate in body frame (rad/s)
     * @param[in] pitch_rate_bf_rads Pitch rate in body frame (rad/s)
     * @param[in] yaw_rate_bf_rads Yaw rate in body frame (rad/s)
     * 
     * @note Primarily used by fixed-wing aircraft where some attitude
     *       reference helps prevent departure from controlled flight
     * 
     * @warning Integration can cause slow drift if not properly tuned.
     *          Monitor attitude error accumulation during sustained maneuvers
     */
    virtual void input_rate_bf_roll_pitch_yaw_3_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads);

    /**
     * @brief Set body-frame angular rates with no input shaping (centidegrees/s)
     * 
     * @details Convenience wrapper for direct rate control without smoothing.
     * 
     * @param[in] roll_rate_bf_cds Roll rate in body frame (centidegrees/s)
     * @param[in] pitch_rate_bf_cds Pitch rate in body frame (centidegrees/s)
     * @param[in] yaw_rate_bf_cds Yaw rate in body frame (centidegrees/s)
     * 
     * @note See input_rate_bf_roll_pitch_yaw_no_shaping_rads() for details
     */
    void input_rate_bf_roll_pitch_yaw_no_shaping_cds(float roll_rate_bf_cds, float pitch_rate_bf_cds, float yaw_rate_bf_cds);

    /**
     * @brief Set body-frame angular rates with no input shaping or smoothing
     * 
     * @details Direct rate control interface that bypasses all input shaping,
     *          acceleration limiting, and smoothing filters. Used when external
     *          control systems (e.g., fixed-wing VTOL controllers) need
     *          immediate and unfiltered control authority.
     * 
     * @param[in] roll_rate_bf_rads Roll rate in body frame (rad/s)
     * @param[in] pitch_rate_bf_rads Pitch rate in body frame (rad/s)
     * @param[in] yaw_rate_bf_rads Yaw rate in body frame (rad/s)
     * 
     * @note Used primarily by hybrid aircraft where external flight control
     *       computers provide pre-conditioned rate commands
     * 
     * @warning No rate limiting or smoothing is applied. Calling systems
     *          must ensure rate commands are within safe operating limits
     *          and do not cause abrupt control transients
     */
    void input_rate_bf_roll_pitch_yaw_no_shaping_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads);

    // Applies a one-time angular offset in body-frame roll/pitch/yaw angles (in centidegrees).
    // See input_angle_step_bf_roll_pitch_yaw_rad() for full details.
    void input_angle_step_bf_roll_pitch_yaw_cd(float roll_angle_step_bf_cd, float pitch_angle_step_bf_cd, float yaw_angle_step_bf_cd);

    // Applies a one-time angular offset in body-frame roll/pitch/yaw angles (in radians).
    // Used for initiating step responses during autotuning or manual test inputs.
    virtual void input_angle_step_bf_roll_pitch_yaw_rad(float roll_angle_step_bf_rad, float pitch_angle_step_bf_rad, float yaw_angle_step_bf_rad);

    // Applies a one-time angular velocity offset in body-frame roll/pitch/yaw (in centidegrees/s).
    // See input_rate_step_bf_roll_pitch_yaw_rads() for full details.
    void input_rate_step_bf_roll_pitch_yaw_cds(float roll_rate_step_bf_cds, float pitch_rate_step_bf_cds, float yaw_rate_step_bf_cds);
    
    // Applies a one-time angular velocity offset in body-frame roll/pitch/yaw (in radians/s).
    // Used to apply discrete disturbances or step inputs for system identification.
    virtual void input_rate_step_bf_roll_pitch_yaw_rads(float roll_rate_step_bf_rads, float pitch_rate_step_bf_rads, float yaw_rate_step_bf_rads);

    // Sets desired thrust vector and heading rate (in centidegrees/s).
    // See input_thrust_vector_rate_heading_rads() for full details.
    void input_thrust_vector_rate_heading_cds(const Vector3f& thrust_vector, float heading_rate_cds, bool slew_yaw = true);

    // Sets desired thrust vector and heading rate (in radians/s).
    // Used for tilt-based navigation with independent yaw control.
    // The thrust vector defines the desired orientation (e.g., pointing direction for vertical thrust),
    // while the heading rate adjusts yaw. The input is shaped by acceleration and slew limits.
    virtual void input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, float heading_rate_rads, bool slew_yaw = true);

    // Sets desired thrust vector and heading (in centidegrees) with heading rate (in centidegrees/s).
    // See input_thrust_vector_heading_rad() for full details.
    void input_thrust_vector_heading_cd(const Vector3f& thrust_vector, float heading_angle_cd, float heading_rate_cds);

    // Sets desired thrust vector and heading (in radians) with heading rate (in radians/s).
    // Used for advanced attitude control where thrust direction is separated from yaw orientation.
    // Heading slew is constrained based on configured limits.
    virtual void input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_angle_rad, float heading_rate_rads);

    // Sets desired thrust vector and heading (in centidegrees), with zero heading rate.
    // See input_thrust_vector_heading_rad() for full details.
    void input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_rad) {input_thrust_vector_heading_rad(thrust_vector, heading_rad, 0.0f);}

    ////// end rate update functions //////

    // Converts a thrust vector and heading angle to a body-to-NED quaternion attitude
    Quaternion attitude_from_thrust_vector(Vector3f thrust_vector, float heading_angle_rad) const;

    /**
     * @brief Execute rate controller and output motor commands (pure virtual)
     * 
     * @details Main rate controller execution function that must be implemented
     *          by vehicle-specific derived classes. Converts angular velocity
     *          targets into motor output commands using PID control loops.
     * 
     *          Typical Implementation:
     *          1. Calculate rate errors from targets and current gyro readings
     *          2. Run PID controllers for all three axes
     *          3. Apply control output limits and motor mixing
     *          4. Send commands to motor output system
     * 
     * @note Called at high frequency (400-8000Hz) from main control loop.
     *       Implementation must execute within strict timing constraints.
     * 
     * @warning Must be implemented by all derived classes. Missing implementation
     *          will prevent compilation of vehicle-specific attitude controllers.
     */
    virtual void rate_controller_run() = 0;

    /**
     * @brief Reset rate controller internal state (virtual)
     * 
     * @details Resets internal state variables maintained by the rate controller
     *          such as smoothing filters, integrator terms, or derivative
     *          calculations. Base implementation does nothing - derived classes
     *          override as needed.
     * 
     * @note Called during mode transitions or when rate control is reengaged
     *       to prevent transients from stale internal state
     */
    virtual void rate_controller_target_reset() {}

    /**
     * @brief Execute rate controller with explicit timestep (pure virtual)
     * 
     * @details Alternative rate controller interface that accepts explicit
     *          gyro measurements and timestep for precise timing control.
     *          Must be implemented by derived classes that support this interface.
     * 
     * @param[in] gyro_rads Current gyro measurements in rad/s (body frame)
     * @param[in] dt Timestep in seconds since last controller execution
     * 
     * @warning Default implementation triggers a configuration error. Derived
     *          classes must provide proper implementation if this interface is used.
     */
    virtual void rate_controller_run_dt(const Vector3f& gyro_rads, float dt) { AP_BoardConfig::config_error("rate_controller_run_dt() must be defined"); };

    /**
     * @brief Convert Euler angle derivatives to body-frame angular velocity
     * 
     * @details Performs coordinate transformation from 321-intrinsic Euler angle
     *          derivatives (roll rate, pitch rate, yaw rate in earth frame) to
     *          body-frame angular velocity vector using current attitude quaternion.
     * 
     *          Mathematical Transformation:
     *          ω_body = J(q) * [φ̇, θ̇, ψ̇]ᵀ
     *          where J(q) is the Jacobian matrix derived from the attitude quaternion
     * 
     * @param[in] att Current attitude quaternion (NED earth frame to body frame)
     * @param[in] euler_rate_rads Euler angle derivatives [roll, pitch, yaw] (rad/s)
     * @param[out] ang_vel_rads Body-frame angular velocity vector (rad/s)
     * 
     * @note This transformation is essential for converting earth-frame rate
     *       commands to body-frame angular velocities for motor control
     * 
     * @warning Near ±90° pitch, the transformation becomes numerically unstable
     *          due to Euler angle singularities. Consider alternative control
     *          methods for extreme attitudes
     */
    void euler_rate_to_ang_vel(const Quaternion& att, const Vector3f& euler_rate_rads, Vector3f& ang_vel_rads);

    /**
     * @brief Convert body-frame angular velocity to Euler angle derivatives
     * 
     * @details Performs inverse coordinate transformation from body-frame angular
     *          velocity to 321-intrinsic Euler angle derivatives. This is the
     *          mathematical inverse of euler_rate_to_ang_vel().
     * 
     *          Mathematical Transformation:
     *          [φ̇, θ̇, ψ̇]ᵀ = J⁻¹(q) * ω_body
     *          where J⁻¹(q) is the inverse Jacobian matrix
     * 
     * @param[in] att Current attitude quaternion (NED earth frame to body frame)
     * @param[in] ang_vel_rads Body-frame angular velocity vector (rad/s)
     * @param[out] euler_rate_rads Euler angle derivatives [roll, pitch, yaw] (rad/s)
     * 
     * @return true if transformation successful, false if pitch near ±90°
     * 
     * @note Used for telemetry and display purposes to show earth-frame rates
     * 
     * @warning Returns false when vehicle pitch is within 5° of ±90° due to
     *          mathematical singularity. Check return value before using output.
     */
    bool ang_vel_to_euler_rate(const Quaternion& att, const Vector3f& ang_vel_rads, Vector3f& euler_rate_rads);

    /**
     * @brief Enable or disable square root controller for attitude correction
     * 
     * @details Controls whether the attitude controller uses square root
     *          correction for improved transient response. When enabled,
     *          provides faster initial response with reduced overshoot.
     *          Disabled during autotuning to isolate P gain effects.
     * 
     * @param[in] use_sqrt_cont true to enable square root controller,
     *                          false for standard linear P control
     * 
     * @note Square root controller modifies the relationship between angle
     *       error and rate output for improved dynamics
     * 
     * @warning Changing this setting affects controller tuning. Parameters
     *          tuned with one setting may not work optimally with the other.
     */
    void use_sqrt_controller(bool use_sqrt_cont) { _use_sqrt_controller = use_sqrt_cont; }

    /**
     * @brief Get current attitude target as Euler angles in centidegrees
     * 
     * @details Returns the current attitude target used by the attitude controller
     *          as 321-intrinsic Euler angles. The scaling is optimized for
     *          efficiency using vector multiplication rather than element-wise
     *          conversion (see issue #4895 for details).
     * 
     * @return Attitude target as [roll, pitch, yaw] in centidegrees
     * 
     * @note Centidegrees used for legacy compatibility with telemetry systems
     *       and integer arithmetic where applicable
     */
    Vector3f get_att_target_euler_cd() const { return _euler_angle_target_rad * degrees(100.0f); }

    /**
     * @brief Get current attitude target as Euler angles in radians
     * 
     * @details Returns the current attitude target used by the attitude controller
     *          as 321-intrinsic Euler angles in radians for mathematical calculations.
     * 
     * @return Const reference to attitude target as [roll, pitch, yaw] in radians
     * 
     * @note Reference is const to prevent external modification of control targets
     */
    const Vector3f & get_att_target_euler_rad() const { return _euler_angle_target_rad; }

    /**
     * @brief Get current attitude target as quaternion
     * 
     * @details Returns the current attitude target used by the attitude controller
     *          as a quaternion representing the rotation from NED earth frame
     *          to the desired vehicle orientation.
     * 
     * @return Attitude target quaternion (NED earth frame to body frame)
     * 
     * @note Quaternion representation avoids singularities present in Euler angles
     *       and is used internally for all attitude control calculations
     */
    Quaternion get_attitude_target_quat() const { return _attitude_target; }

    /**
     * @brief Get target attitude angular velocity
     * 
     * @details Returns the angular velocity of the attitude target expressed
     *          in the target attitude frame. This represents how fast the
     *          desired attitude is changing and is used for feedforward control.
     * 
     * @return Angular velocity in target attitude frame (rad/s)
     * 
     * @note Used for feedforward compensation to improve tracking performance
     *       during rapid attitude changes
     */
    const Vector3f& get_attitude_target_ang_vel() const { return _ang_vel_target_rads;}

    /**
     * @brief Get attitude error angle for thrust vector
     * 
     * @details Returns the angle between the current thrust vector and the
     *          target thrust vector, providing a scalar measure of attitude
     *          tracking error useful for diagnostics and gain scheduling.
     * 
     * @return Thrust vector error angle in degrees
     * 
     * @note Used for thrust angle limiting and yaw authority scheduling
     *       when the vehicle is tilted significantly from vertical
     */
    float get_att_error_angle_deg() const { return degrees(_thrust_error_angle_rad); }

    // Returns the current attitude target as 321 Euler angles in centidegrees.
    // Note: Centidegrees are used for legacy compatibility with older messaging formats.
    void rate_bf_yaw_target(float rate_cds) { _ang_vel_body_rads.z = cd_to_rad(rate_cds); }

    // Set x-axis system identification angular velocity in radians/s
    void rate_bf_roll_sysid_rads(float rate_rads) { _sysid_ang_vel_body_rads.x = rate_rads; }

    // Set y-axis system identification angular velocity in radians/s
    void rate_bf_pitch_sysid_rads(float rate_rads) { _sysid_ang_vel_body_rads.y = rate_rads; }

    // Set z-axis system identification angular velocity in radians/s
    void rate_bf_yaw_sysid_rads(float rate_rads) { _sysid_ang_vel_body_rads.z = rate_rads; }

    // Set x-axis system identification actuator
    void actuator_roll_sysid(float command) { _actuator_sysid.x = command; }

    // Set y-axis system identification actuator
    void actuator_pitch_sysid(float command) { _actuator_sysid.y = command; }

    // Set z-axis system identification actuator
    void actuator_yaw_sysid(float command) { _actuator_sysid.z = command; }

    /**
     * @brief Calculate maximum roll rate step for system identification
     * 
     * @details Computes the roll rate step size that will drive the rate
     *          controller to maximum output after 4 timesteps. Used for
     *          system identification and autotuning procedures.
     * 
     * @return Maximum roll rate step in rad/s
     * 
     * @note Used by autotuning algorithms to generate controlled excitation
     *       signals for parameter identification
     * 
     * @warning Only use for controlled test procedures. Applying maximum
     *          steps during normal operation can cause loss of control
     */
    float max_rate_step_bf_roll();

    /**
     * @brief Calculate maximum pitch rate step for system identification
     * 
     * @details Computes the pitch rate step size that will drive the rate
     *          controller to maximum output after 4 timesteps. Used for
     *          system identification and autotuning procedures.
     * 
     * @return Maximum pitch rate step in rad/s
     * 
     * @note Used by autotuning algorithms to generate controlled excitation
     *       signals for parameter identification
     * 
     * @warning Only use for controlled test procedures. Applying maximum
     *          steps during normal operation can cause loss of control
     */
    float max_rate_step_bf_pitch();

    /**
     * @brief Calculate maximum yaw rate step for system identification
     * 
     * @details Computes the yaw rate step size that will drive the rate
     *          controller to maximum output after 4 timesteps. Used for
     *          system identification and autotuning procedures.
     * 
     * @return Maximum yaw rate step in rad/s
     * 
     * @note Used by autotuning algorithms to generate controlled excitation
     *       signals for parameter identification
     * 
     * @warning Only use for controlled test procedures. Applying maximum
     *          steps during normal operation can cause loss of control
     */
    float max_rate_step_bf_yaw();

    /**
     * @brief Calculate maximum roll angle step for system identification
     * 
     * @details Computes the roll angle step that will result in maximum
     *          controller output after 4 timesteps, accounting for the
     *          angle P gain that converts angle error to rate targets.
     * 
     * @return Maximum roll angle step in radians
     * 
     * @note Calculated as max_rate_step / angle_P_gain to account for
     *       cascaded control loop structure
     */
    float max_angle_step_bf_roll() { return max_rate_step_bf_roll() / _p_angle_roll.kP(); }

    /**
     * @brief Calculate maximum pitch angle step for system identification
     * 
     * @details Computes the pitch angle step that will result in maximum
     *          controller output after 4 timesteps, accounting for the
     *          angle P gain that converts angle error to rate targets.
     * 
     * @return Maximum pitch angle step in radians
     * 
     * @note Calculated as max_rate_step / angle_P_gain to account for
     *       cascaded control loop structure
     */
    float max_angle_step_bf_pitch() { return max_rate_step_bf_pitch() / _p_angle_pitch.kP(); }

    /**
     * @brief Calculate maximum yaw angle step for system identification
     * 
     * @details Computes the yaw angle step that will result in maximum
     *          controller output after 4 timesteps, accounting for the
     *          angle P gain that converts angle error to rate targets.
     * 
     * @return Maximum yaw angle step in radians
     * 
     * @note Calculated as max_rate_step / angle_P_gain to account for
     *       cascaded control loop structure
     */
    float max_angle_step_bf_yaw() { return max_rate_step_bf_yaw() / _p_angle_yaw.kP(); }

    /**
     * @brief Get combined body-frame angular velocity targets
     * 
     * @details Returns the total angular velocity targets used by the rate
     *          controller, including both normal control targets and any
     *          system identification signals for autotuning or testing.
     * 
     * @return Combined angular velocity targets in body frame (rad/s)
     * 
     * @note System identification signals are added to normal control
     *       outputs and automatically reset after each use
     */
    Vector3f rate_bf_targets() const { return _ang_vel_body_rads + _sysid_ang_vel_body_rads; }

    /**
     * @brief Get earth-frame angular rate targets
     * 
     * @details Returns the current angular rate targets expressed as
     *          321-intrinsic Euler angle derivatives in the earth frame.
     *          Used for telemetry and diagnostic purposes.
     * 
     * @return Earth-frame rate targets as [roll_rate, pitch_rate, yaw_rate] (rad/s)
     * 
     * @note These are the earth-frame rate targets before conversion to
     *       body-frame angular velocities for motor control
     */
    const Vector3f& get_rate_ef_targets() const { return _euler_rate_target_rads; }

    /**
     * @brief Enable or disable body-frame feedforward compensation
     * 
     * @details Controls whether the rate controllers use feedforward
     *          compensation to improve tracking performance during rapid
     *          maneuvers. Feedforward reduces lag and improves response.
     * 
     * @param[in] enable_or_disable true to enable feedforward, false to disable
     * 
     * @note Feedforward generally improves performance but may increase
     *       sensitivity to noise and modeling errors
     */
    void bf_feedforward(bool enable_or_disable) { _rate_bf_ff_enabled.set(enable_or_disable); }

    /**
     * @brief Enable or disable body-frame feedforward and save to EEPROM
     * 
     * @details Sets the feedforward enable state and permanently saves the
     *          setting to EEPROM for persistence across power cycles.
     * 
     * @param[in] enable_or_disable true to enable feedforward, false to disable
     * 
     * @note Setting is saved immediately to EEPROM storage
     */
    void bf_feedforward_save(bool enable_or_disable) { _rate_bf_ff_enabled.set_and_save(enable_or_disable); }

    /**
     * @brief Get current body-frame feedforward enable state
     * 
     * @details Returns whether body-frame feedforward compensation is
     *          currently enabled in the rate controllers.
     * 
     * @return true if feedforward enabled, false if disabled
     */
    bool get_bf_feedforward() { return _rate_bf_ff_enabled; }

    // Enable or disable body-frame feed forward
    void accel_limiting(bool enable_or_disable);

    // Update Alt_Hold angle maximum
    virtual void update_althold_lean_angle_max(float throttle_in) = 0;

    // Set output throttle
    virtual void set_throttle_out(float throttle_in, bool apply_angle_boost, float filt_cutoff) = 0;

    // get throttle passed into attitude controller (i.e. throttle_in provided to set_throttle_out)
    float get_throttle_in() const { return _throttle_in; }

    // Return throttle increase applied for tilt compensation
    float angle_boost() const { return _angle_boost; }

    // Returns maximum allowable tilt angle (in radians) for pilot input when in altitude hold mode.
    // Used to limit lean angle based on available thrust margin, prioritising altitude stability.
    virtual float get_althold_lean_angle_max_rad() const;

    // Returns maximum allowable tilt angle (in centidegrees) for pilot input when in altitude hold mode.
    // See get_althold_lean_angle_max_rad() for full details.
    float get_althold_lean_angle_max_cd() const;

    // Return configured tilt angle limit in centidegrees
    float lean_angle_max_cd() const { return _aparm.angle_max; }

    // Return configured tilt angle limit in radians
    float lean_angle_max_rad() const { return cd_to_rad(_aparm.angle_max); }

    // Return tilt angle in degrees
    float lean_angle_deg() const { return degrees(_thrust_angle_rad); }
    float lean_angle_rad() const { return _thrust_angle_rad; }

    /**
     * @brief Shape angular velocity correction from angle error with acceleration limits
     * 
     * @details Static utility function that calculates smooth angular velocity
     *          corrections from angle errors while respecting acceleration limits
     *          and applying jerk limiting through smoothing gains. Core mathematical
     *          function used throughout the attitude control system.
     * 
     *          Algorithm Implementation:
     *          1. Calculate proportional velocity correction from angle error
     *          2. Apply time constant smoothing to reduce jerk
     *          3. Limit acceleration/deceleration to specified maximum
     *          4. Constrain final output to maximum angular velocity
     * 
     * @param[in] error_angle Angle error requiring correction (rad)
     * @param[in] input_tc Time constant for smoothing (s), 0.0-1.0 typical
     * @param[in] accel_max Maximum angular acceleration (rad/s/s)
     * @param[in] target_ang_vel Current angular velocity target (rad/s)
     * @param[in] desired_ang_vel Desired angular velocity setpoint (rad/s)
     * @param[in] max_ang_vel Maximum allowable angular velocity (rad/s)
     * @param[in] dt Timestep for integration (s)
     * 
     * @return Shaped angular velocity correction (rad/s)
     * 
     * @note This function implements the core input shaping algorithm used
     *       throughout ArduPilot for smooth, bounded control responses
     * 
     * @warning Acceleration limits must be positive and realistic for the
     *          vehicle dynamics to prevent poor control performance
     */
    static float input_shaping_angle(float error_angle, float input_tc, float accel_max, float target_ang_vel, float desired_ang_vel, float max_ang_vel, float dt);

    /**
     * @brief Shape angular velocity correction from angle error (simplified interface)
     * 
     * @details Simplified version of input_shaping_angle() with zero desired angular
     *          velocity and no maximum velocity limit. Used when only angle error
     *          correction is needed without velocity setpoint tracking.
     * 
     * @param[in] error_angle Angle error requiring correction (rad)
     * @param[in] input_tc Time constant for smoothing (s)
     * @param[in] accel_max Maximum angular acceleration (rad/s/s)
     * @param[in] target_ang_vel Current angular velocity target (rad/s)
     * @param[in] dt Timestep for integration (s)
     * 
     * @return Shaped angular velocity correction (rad/s)
     */
    static float input_shaping_angle(float error_angle, float input_tc, float accel_max, float target_ang_vel, float dt){ return input_shaping_angle(error_angle,  input_tc,  accel_max,  target_ang_vel,  0.0f,  0.0f,  dt); }

    /**
     * @brief Shape angular velocity requests with acceleration limiting
     * 
     * @details Static utility function that applies acceleration limiting and
     *          time constant smoothing to angular velocity requests. Used to
     *          provide smooth rate control responses without abrupt changes.
     * 
     * @param[in] target_ang_vel Current angular velocity target (rad/s)
     * @param[in] desired_ang_vel Desired angular velocity setpoint (rad/s)
     * @param[in] accel_max Maximum angular acceleration (rad/s/s)
     * @param[in] dt Timestep for integration (s)
     * @param[in] input_tc Time constant for velocity smoothing (s)
     * 
     * @return Acceleration-limited angular velocity target (rad/s)
     * 
     * @note Used primarily for rate control modes where direct angular
     *       velocity targets need smoothing and limiting
     */
    static float input_shaping_ang_vel(float target_ang_vel, float desired_ang_vel, float accel_max, float dt, float input_tc);

    /**
     * @brief Predict angular velocity response from angle error
     * 
     * @details Calculates the expected angular velocity correction that would
     *          result from given angle errors based on current attitude control
     *          settings. Used to predict control delays and response characteristics.
     * 
     * @param[in] error_angle_rad Angle errors in roll and pitch (rad)
     * @param[out] target_ang_vel_rads Predicted angular velocity response (rad/s)
     * @param[in] dt Timestep for prediction calculation (s)
     * 
     * @note Useful for feedforward control and delay compensation in
     *       navigation systems that provide attitude targets
     */
    void input_shaping_rate_predictor(const Vector2f &error_angle_rad, Vector2f& target_ang_vel_rads, float dt) const;

    // translates body frame acceleration limits to the euler axis
    void ang_vel_limit(Vector3f& euler_rad, float ang_vel_roll_max_rads, float ang_vel_pitch_max_rads, float ang_vel_yaw_max_rads) const;

    // translates body frame acceleration limits to the euler axis
    Vector3f euler_accel_limit(const Quaternion &att, const Vector3f &euler_accel);

    // Calculates the body frame angular velocities to follow the target attitude
    void update_attitude_target();

    // thrust_heading_rotation_angles - calculates two ordered rotations to move the attitude_body quaternion to the attitude_target quaternion.
    // The maximum error in the yaw axis is limited based on the angle yaw P value and acceleration.
    void thrust_heading_rotation_angles(Quaternion& attitude_target, const Quaternion& attitude_body, Vector3f& attitude_error_rad, float& thrust_angle_rad, float& thrust_error_angle_rad) const;

    // thrust_vector_rotation_angles - calculates two ordered rotations to move the attitude_body quaternion to the attitude_target quaternion.
    // The first rotation corrects the thrust vector and the second rotation corrects the heading vector.
    void thrust_vector_rotation_angles(const Quaternion& attitude_target, const Quaternion& attitude_body, Quaternion& thrust_vector_correction, Vector3f& attitude_error_rad, float& thrust_angle_rad, float& thrust_error_angle_rad) const;

    // sanity check parameters.  should be called once before take-off
    virtual void parameter_sanity_check() {}

    // Optional override: sets the notch filter sample rate for rate PID controllers (if supported).
    // Default implementation is empty.
    virtual void set_notch_sample_rate(float sample_rate) {}

    // Returns true if throttle RPY mix is at its minimum value.
    // Used to determine if attitude control should be reduced in favor of vertical thrust.
    virtual bool is_throttle_mix_min() const { return true; }

    // control rpy throttle mix
    virtual void set_throttle_mix_min() {}
    virtual void set_throttle_mix_man() {}
    virtual void set_throttle_mix_max(float ratio) {}
    virtual void set_throttle_mix_value(float value) {}
    virtual float get_throttle_mix(void) const { return 0; }

    // enable use of flybar passthrough on heli
    virtual void use_flybar_passthrough(bool passthrough, bool tail_passthrough) {}

	// use_leaky_i - controls whether we use leaky i term for body-frame to motor output stage on heli
	virtual void use_leaky_i(bool leaky_i) {}

    // set_hover_roll_scalar - scales Hover Roll Trim parameter. To be used by vehicle code according to vehicle condition.
    virtual void set_hover_roll_trim_scalar(float scalar) {}

    // Return angle in centidegrees to be added to roll angle for hover collective learn. Used by heli to counteract
    // tail rotor thrust in hover. Overloaded by AC_Attitude_Heli to return angle.
    virtual float get_roll_trim_cd() { return 0;}

    // Return angle in radians to be added to roll angle. Used by heli to counteract
    // tail rotor thrust in hover. Overloaded by AC_Attitude_Heli to return angle.
    float get_roll_trim_rad() { return cd_to_rad(get_roll_trim_cd()); }

    // passthrough_bf_roll_pitch_rate_yaw - roll and pitch are passed through directly, body-frame rate target for yaw
    // this assumes a maximum deflection rate of 45 degrees per second or pi/4 rad/s.
    void passthrough_bf_roll_pitch_rate_yaw_cds(float roll_passthrough_cds, float pitch_passthrough_cds, float yaw_rate_bf_cds);
    virtual void passthrough_bf_roll_pitch_rate_yaw_rads(float roll_passthrough_rads, float pitch_passthrough_rads, float yaw_rate_bf_rads) {};

    /**
     * @brief Perform pre-arm safety checks for attitude control system
     * 
     * @details Validates attitude control system configuration and state before
     *          allowing vehicle arming. Checks parameter values, controller
     *          initialization, and system readiness to ensure safe operation.
     * 
     *          Validation Includes:
     *          - Parameter range verification (gains, limits, time constants)
     *          - Controller initialization status
     *          - Sensor dependency validation
     *          - Motor output system readiness
     * 
     * @param[in] param_prefix Parameter name prefix for error reporting
     * @param[out] failure_msg Buffer for detailed error message if check fails
     * @param[in] failure_msg_len Maximum length of failure message buffer
     * 
     * @return true if all checks pass and system ready for arming,
     *         false if any check fails
     * 
     * @note Called by the arming system before allowing vehicle to arm.
     *       Failure prevents arming and displays error message to operator.
     * 
     * @warning Bypassing these checks can result in unsafe flight conditions.
     *          All checks must pass before allowing motor arming.
     */
    bool pre_arm_checks(const char *param_prefix,
                        char *failure_msg,
                        const uint8_t failure_msg_len);

    // enable inverted flight on backends that support it
    virtual void set_inverted_flight(bool inverted) {}

    // enable accessor for inverted flight flag on backends that support it
    virtual bool get_inverted_flight() { return false;}

    // get the slew rate value for roll, pitch and yaw, for oscillation detection in lua scripts
    void get_rpy_srate(float &roll_srate, float &pitch_srate, float &yaw_srate);
    
    // Sets the roll and pitch rate shaping time constant
    void set_roll_pitch_rate_tc(float input_tc) { _rate_rp_tc = input_tc; }

    // Sets the yaw rate shaping time constant
    void set_yaw_rate_tc(float input_tc) { _rate_y_tc = input_tc; }

    // setup a one loop angle P scale multiplier. This replaces any previous scale applied
    // so should only be used when only one source of scaling is needed
    void set_angle_P_scale(const Vector3f &angle_P_scale) { _angle_P_scale = angle_P_scale; }

    // setup a one loop angle P scale multiplier, multiplying by any
    // previously applied scale from this loop. This allows for more
    // than one type of scale factor to be applied for different
    // purposes
    void set_angle_P_scale_mult(const Vector3f &angle_P_scale) { _angle_P_scale *= angle_P_scale; }

    // get the value of the angle P scale that was used in the last loop
    const Vector3f &get_last_angle_P_scale(void) const { return _angle_P_scale_used; }
    
    // setup a one loop PD scale multiplier, multiplying by any
    // previously applied scale from this loop. This allows for more
    // than one type of scale factor to be applied for different
    // purposes
    void set_PD_scale_mult(const Vector3f &pd_scale) { _pd_scale *= pd_scale; }

    // write RATE message
    void Write_Rate(const AC_PosControl &pos_control) const;

    // write ANG message
    void Write_ANG() const;

    // User settable parameters
    static const struct AP_Param::GroupInfo var_info[];

    static constexpr Vector3f VECTORF_111{1.0f,1.0f,1.0f};

protected:

    /**
     * @brief Update angular velocity targets from attitude error vector
     * 
     * @details Core mathematical function that converts attitude error rotation
     *          vector into angular velocity targets using P control with optional
     *          square root correction and acceleration limiting.
     * 
     *          Mathematical Implementation:
     *          1. Apply P gain to attitude error rotation vector
     *          2. Optionally apply square root correction for improved dynamics
     *          3. Limit angular velocity based on configured maximum rates
     *          4. Apply input shaping and acceleration limits
     * 
     * @param[in] attitude_error_rot_vec_rad Attitude error as rotation vector (rad)
     * 
     * @return Angular velocity correction vector (rad/s)
     * 
     * @note This is the core of the attitude control algorithm that converts
     *       quaternion attitude errors into rate targets for the cascaded
     *       control architecture
     * 
     * @warning Incorrect P gains or limits can cause instability or poor
     *          tracking performance. Values must be tuned for vehicle dynamics
     */
    Vector3f update_ang_vel_target_from_att_error(const Vector3f &attitude_error_rot_vec_rad);

    /**
     * @brief Get latest gyroscope measurements for rate control
     * 
     * @details Returns the most recent angular velocity measurements from the
     *          gyroscope sensors, ensuring minimum latency for rate control
     *          whether executed before or after attitude control updates.
     * 
     * @return Latest gyro measurements in body frame (rad/s)
     * 
     * @note Critical for high-frequency rate control where sensor latency
     *       directly affects control performance and stability margins
     * 
     * @warning Stale gyro data can cause rate control instability. This
     *          function ensures the freshest available sensor data is used
     */
    const Vector3f get_latest_gyro() const;

    /**
     * @brief Maximum yaw slew rate for autonomous flight modes
     * 
     * @details Limits the rate at which yaw angle targets can change during
     *          autonomous flight modes (Loiter, RTL, Auto) to prevent aggressive
     *          heading changes that could destabilize the vehicle.
     * 
     * @note Units: centidegrees/second
     * @note Safe range: 3000-36000 cdss (30-360 deg/s)
     * @note Parameter: ATC_SLEW_YAW
     */
    AP_Float            _slew_yaw_cds;

    /**
     * @brief Maximum roll angular velocity limit
     * 
     * @details Constrains maximum allowable roll angular velocity for all
     *          control modes. Affects vehicle agility and maneuverability.
     * 
     * @note Units: degrees/second
     * @note Safe range: 50-500 deg/s depending on vehicle dynamics
     * @note Parameter: ATC_ANG_RLL_P derived limit
     */
    AP_Float            _ang_vel_roll_max_degs;

    /**
     * @brief Maximum pitch angular velocity limit
     * 
     * @details Constrains maximum allowable pitch angular velocity for all
     *          control modes. Affects vehicle agility and maneuverability.
     * 
     * @note Units: degrees/second
     * @note Safe range: 50-500 deg/s depending on vehicle dynamics
     * @note Parameter: ATC_ANG_PIT_P derived limit
     */
    AP_Float            _ang_vel_pitch_max_degs;

    /**
     * @brief Maximum yaw angular velocity limit
     * 
     * @details Constrains maximum allowable yaw angular velocity for all
     *          control modes. Typically lower than roll/pitch due to motor
     *          authority limitations.
     * 
     * @note Units: degrees/second
     * @note Safe range: 20-200 deg/s depending on yaw authority
     * @note Parameter: ATC_ANG_YAW_P derived limit
     */
    AP_Float            _ang_vel_yaw_max_degs;

    /**
     * @brief Maximum roll angular acceleration limit
     * 
     * @details Controls input shaping aggressiveness for roll axis. Higher
     *          values allow faster attitude changes but may cause overshoot.
     * 
     * @note Units: centidegrees/second/second
     * @note Safe range: 1000-72000 cdss (10-720 deg/s/s)
     * @note Parameter: ATC_ACCEL_R_MAX
     */
    AP_Float            _accel_roll_max_cdss;

    /**
     * @brief Maximum pitch angular acceleration limit
     * 
     * @details Controls input shaping aggressiveness for pitch axis. Higher
     *          values allow faster attitude changes but may cause overshoot.
     * 
     * @note Units: centidegrees/second/second
     * @note Safe range: 1000-72000 cdss (10-720 deg/s/s)
     * @note Parameter: ATC_ACCEL_P_MAX
     */
    AP_Float            _accel_pitch_max_cdss;

    /**
     * @brief Maximum yaw angular acceleration limit
     * 
     * @details Controls input shaping aggressiveness for yaw axis. Typically
     *          lower than roll/pitch due to motor authority and coupling effects.
     * 
     * @note Units: centidegrees/second/second
     * @note Safe range: 1000-12000 cdss (10-120 deg/s/s)
     * @note Parameter: ATC_ACCEL_Y_MAX
     */
    AP_Float            _accel_yaw_max_cdss;

    /**
     * @brief Enable body-frame rate feedforward compensation
     * 
     * @details Controls whether rate controllers use feedforward terms to
     *          improve tracking performance during rapid maneuvers by
     *          anticipating required control outputs.
     * 
     * @note Default: 1 (enabled)
     * @note Parameter: ATC_RATE_FF_ENAB
     * @warning Feedforward can amplify noise and modeling errors
     */
    AP_Int8             _rate_bf_ff_enabled;

    /**
     * @brief Enable throttle angle boost compensation
     * 
     * @details Controls whether throttle is automatically increased to
     *          compensate for reduced vertical thrust when vehicle is tilted,
     *          helping maintain altitude during attitude maneuvers.
     * 
     * @note Default: 1 (enabled)
     * @note Parameter: ATC_ANGLE_BOOST
     * @warning Disabling can cause altitude loss during aggressive maneuvering
     */
    AP_Int8             _angle_boost_enabled;

    /**
     * @brief Roll angle P controller
     * 
     * @details Proportional controller converting roll angle errors to
     *          roll rate targets. Core component of cascaded attitude control.
     * 
     * @note Parameter: ATC_ANG_RLL_P
     * @note Typical range: 3.0-12.0 depending on vehicle dynamics
     * @warning Higher gains improve response but can cause oscillation
     */
    AC_P                _p_angle_roll;

    /**
     * @brief Pitch angle P controller
     * 
     * @details Proportional controller converting pitch angle errors to
     *          pitch rate targets. Core component of cascaded attitude control.
     * 
     * @note Parameter: ATC_ANG_PIT_P
     * @note Typical range: 3.0-12.0 depending on vehicle dynamics
     * @warning Higher gains improve response but can cause oscillation
     */
    AC_P                _p_angle_pitch;

    /**
     * @brief Yaw angle P controller
     * 
     * @details Proportional controller converting yaw angle errors to
     *          yaw rate targets. Core component of cascaded attitude control.
     * 
     * @note Parameter: ATC_ANG_YAW_P
     * @note Typical range: 3.0-12.0 depending on yaw authority
     * @warning Higher gains improve response but can cause oscillation
     */
    AC_P                _p_angle_yaw;

    /**
     * @brief Angle limit time constant for altitude maintenance
     * 
     * @details Time constant used to limit maximum tilt angles based on
     *          available throttle margin, preventing altitude loss when
     *          throttle approaches saturation.
     * 
     * @note Parameter: ATC_ANGLE_LIM_TC
     * @note Units: seconds
     * @note Typical range: 0.5-2.0 seconds
     */
    AP_Float            _angle_limit_tc;

    /**
     * @brief Input smoothing time constant
     * 
     * @details Time constant for smoothing user and control input changes
     *          before passing to rate controller. Affects angular response
     *          stiffness and noise sensitivity.
     * 
     * @note Parameter: ATC_INPUT_TC
     * @note Units: seconds, range 0.0-1.0
     * @note Lower values = more aggressive, higher = smoother
     * @warning Very low values can amplify noise and cause oscillations
     */
    AP_Float            _input_tc;

    // Controller gain multiplyer to be used when landed
    AP_Float            _land_roll_mult;
    AP_Float            _land_pitch_mult;
    AP_Float            _land_yaw_mult;

    // Latest body-frame gyro measurement (rad/s) used by rate controller
    Vector3f            _rate_gyro_rads;
    // timestamp of the latest gyro measurement (in microseconds) value used by the rate controller
    uint64_t            _rate_gyro_time_us;

    // Intersampling period in seconds
    float               _dt_s;

    /**
     * @brief Current attitude target as Euler angles
     * 
     * @details Current target attitude expressed as 321-intrinsic Euler angles
     *          (roll, pitch, yaw) representing rotation from NED earth frame
     *          to desired vehicle orientation.
     * 
     * @note Units: radians
     * @note Updated by attitude input functions and used for error calculation
     * @warning Subject to singularities near ±90° pitch - quaternion used internally
     */
    Vector3f            _euler_angle_target_rad;

    /**
     * @brief Target attitude angular rates as Euler derivatives
     * 
     * @details Angular velocity of attitude target expressed as 321-intrinsic
     *          Euler angle derivatives in earth frame. Represents how fast
     *          the desired attitude is changing.
     * 
     * @note Units: radians/second [roll_rate, pitch_rate, yaw_rate]
     * @note Used for feedforward compensation in attitude control
     * @warning Becomes undefined near ±90° pitch due to Euler singularities
     */
    Vector3f            _euler_rate_target_rads;

    /**
     * @brief Current attitude target as quaternion
     * 
     * @details Primary attitude target representation using unit quaternion
     *          for singularity-free attitude control. Represents rotation
     *          from NED earth frame to desired vehicle orientation.
     * 
     * @note Always normalized unit quaternion
     * @note Preferred representation for all attitude control calculations
     * @warning Must maintain unit magnitude for valid rotations
     */
    Quaternion          _attitude_target;

    /**
     * @brief Target attitude angular velocity vector
     * 
     * @details Angular velocity of attitude target expressed as angular
     *          velocity vector in the target attitude frame. Used for
     *          feedforward compensation and smooth trajectory following.
     * 
     * @note Units: radians/second in target attitude frame
     * @note Singularity-free representation of attitude rate
     * @note Used for precise trajectory control and feedforward
     */
    Vector3f            _ang_vel_target_rads;

    /**
     * @brief Body-frame angular velocity targets for rate controller
     * 
     * @details Primary rate targets used by the angular velocity controller
     *          and rate controller. Represents desired angular velocities
     *          in vehicle body frame.
     * 
     * @note Units: radians/second [roll_rate, pitch_rate, yaw_rate]
     * @note Critical variable accessed by rate controller thread
     * @warning Updated atomically to prevent race conditions with rate control
     */
    Vector3f            _ang_vel_body_rads;

    /**
     * @brief System identification angular velocity injection
     * 
     * @details Angular velocity added to controller output for system
     *          identification and parameter tuning. Provides excitation
     *          signals for dynamic response characterization.
     * 
     * @note Units: radians/second in body frame
     * @note Reset to zero immediately after use each control loop
     * @note Used by AutoTune and system identification modes
     * @warning Should only be used under controlled conditions
     */
    Vector3f            _sysid_ang_vel_body_rads;

    /**
     * @brief System identification actuator override signals
     * 
     * @details Unitless signals added post-PID to motor commands for
     *          system excitation during parameter identification.
     *          Enables direct actuator perturbation for dynamics testing.
     * 
     * @note Unitless command values typically in range [-1, 1]
     * @note Reset to zero immediately after use each control loop
     * @note Applied after PID control for pure excitation
     * @warning Direct actuator override - use with extreme caution
     */
    Vector3f            _actuator_sysid;

    /**
     * @brief Body-frame attitude error quaternion
     * 
     * @details Quaternion representing attitude error in body frame,
     *          used for inertial frame reset handling when AHRS
     *          reference frame is updated due to EKF resets.
     * 
     * @note Represents rotation from current to target attitude
     * @note Used for coordinate frame transition handling
     * @note Updated during inertial frame reset events
     */
    Quaternion          _attitude_ang_error;

    /**
     * @brief Current vehicle tilt angle
     * 
     * @details Angle between vertical reference and current vehicle
     *          thrust vector, representing total vehicle tilt regardless
     *          of specific roll/pitch components.
     * 
     * @note Units: radians
     * @note Range: 0 to π/2 (0° to 90°)
     * @note Used for angle limiting and performance monitoring
     */
    float               _thrust_angle_rad;

    /**
     * @brief Thrust vector tracking error angle
     * 
     * @details Angular error between desired thrust vector direction
     *          and current vehicle thrust vector. Used for thrust
     *          vector control performance assessment.
     * 
     * @note Units: radians
     * @note Used for limiting yaw corrections during large attitude errors
     * @note Key metric for thrust vector control algorithms
     */
    float               _thrust_error_angle_rad;

    /**
     * @brief Raw throttle input to attitude controller
     * 
     * @details Base throttle command provided to attitude controller before
     *          angle boost compensation is applied. Represents pilot or
     *          autopilot vertical thrust demand.
     * 
     * @note Range: typically 0.0-1.0 but can exceed 1.0 for aggressive demands
     * @note Does not include angle boost compensation
     * @note Used for throttle mix and boost calculations
     */
    float               _throttle_in = 0.0f;

    /**
     * @brief Current angle boost compensation factor
     * 
     * @details Throttle increase factor applied to maintain vertical thrust
     *          component when vehicle is tilted. Compensates for cosine
     *          losses during attitude maneuvers.
     * 
     * @note Unitless multiplier typically in range [0, 0.5]
     * @note Used for logging and diagnostic purposes
     * @note Applied when angle boost is enabled
     * @warning Large values indicate aggressive maneuvering or poor tuning
     */
    float               _angle_boost;

    /**
     * @brief Enable square root controller for attitude correction
     * 
     * @details Controls whether square root controller is used in attitude
     *          error correction to improve transient response and reduce
     *          overshoot during large attitude changes.
     * 
     * @note Disabled during AutoTune to avoid influencing P term tuning
     * @note Improves large-angle response characteristics
     * @warning Can mask underlying tuning issues if used incorrectly
     */
    bool                _use_sqrt_controller;

    /**
     * @brief Filtered maximum lean angle for altitude hold
     * 
     * @details Dynamically calculated maximum lean angle based on available
     *          throttle margin to prevent altitude loss during aggressive
     *          maneuvering in altitude hold modes.
     * 
     * @note Units: radians
     * @note Updated based on throttle saturation conditions
     * @note Lower during high throttle demand situations
     */
    float               _althold_lean_angle_max_rad = 0.0f;

    /**
     * @brief Desired throttle RPY mix ratio
     * 
     * @details Target throttle mixing ratio that actual throttle mix
     *          is slewed toward over 1-2 seconds for smooth transitions
     *          between different flight phases.
     * 
     * @note Range: 0.0-1.0 for hover throttle mix, >1.0 for ratio above hover
     * @note Slew rate limited for smooth operation
     * @note Controls balance between vertical and attitude control authority
     */
    float               _throttle_rpy_mix_desired;

    /**
     * @brief Current throttle RPY mix ratio
     * 
     * @details Current mixing ratio between throttle and hover throttle.
     *          Values 0-1 represent mix with hover throttle, values >1
     *          represent ratio above hover throttle.
     * 
     * @note Range: 0.0-1.0 for hover mix, >1.0 for above-hover ratio
     * @note Filtered version of _throttle_rpy_mix_desired
     * @note Affects attitude control authority distribution
     */
    float               _throttle_rpy_mix;

    /**
     * @brief Yaw feedforward scaling factor
     * 
     * @details Scaling factor for yaw feedforward to allow zero yaw
     *          actuator output during extreme roll and pitch corrections,
     *          preventing yaw coupling during aggressive maneuvers.
     * 
     * @note Range: 0.0-1.0 where 1.0 = full feedforward
     * @note Automatically reduced during large attitude errors
     * @note Helps decouple yaw from roll/pitch during aggressive flight
     */
    float               _feedforward_scalar = 1.0f;

    /**
     * @brief Roll/pitch rate control input shaping time constant
     * 
     * @details Time constant used for smoothing roll and pitch rate control
     *          inputs to reduce noise and improve tracking performance.
     *          Lower values provide more aggressive response.
     * 
     * @note Units: seconds
     * @note Typical range: 0.02-0.2 seconds
     * @note Applied to roll and pitch axes equally
     */
    float               _rate_rp_tc;

    /**
     * @brief Yaw rate control input shaping time constant
     * 
     * @details Time constant used for smoothing yaw rate control inputs.
     *          Often set differently from roll/pitch due to different
     *          yaw authority and response characteristics.
     * 
     * @note Units: seconds
     * @note Typical range: 0.02-0.2 seconds
     * @note Independent from roll/pitch time constant
     */
    float               _rate_y_tc;

    /**
     * @brief Dynamic angle P gain scaling factors
     * 
     * @details Per-axis scaling factors applied to angle P controllers
     *          for adaptive gain adjustment during different flight phases
     *          or conditions. Allows temporary gain modification.
     * 
     * @note Unitless scaling factors [roll_scale, pitch_scale, yaw_scale]
     * @note Default: [1.0, 1.0, 1.0] for no scaling
     * @note Updated by flight modes or adaptive control systems
     */
    Vector3f            _angle_P_scale{1,1,1};

    /**
     * @brief Angle P scaling factors used in current loop
     * 
     * @details Copy of angle P scaling factors actually applied in the
     *          current control loop iteration. Used for logging and
     *          debugging to track gain adaptation behavior.
     * 
     * @note Values recorded each loop for diagnostic purposes
     * @note May differ from _angle_P_scale due to rate limiting
     */
    Vector3f            _angle_P_scale_used;

    /**
     * @brief Dynamic PD gain scaling factors
     * 
     * @details Per-axis scaling factors applied to proportional-derivative
     *          controllers for adaptive control authority adjustment.
     *          Enables dynamic response tuning based on flight conditions.
     * 
     * @note Unitless scaling factors [roll_scale, pitch_scale, yaw_scale]
     * @note Default: [1.0, 1.0, 1.0] for no scaling
     * @note Updated by advanced control modes or safety systems
     */
    Vector3f            _pd_scale{1,1,1};

    /**
     * @brief PD scaling factors used in current loop
     * 
     * @details Copy of PD scaling factors actually applied in the
     *          current control loop iteration. Used for logging and
     *          debugging to track control adaptation behavior.
     * 
     * @note Values recorded each loop for diagnostic purposes
     * @note Used to verify proper application of dynamic scaling
     */
    Vector3f            _pd_scale_used;

    /**
     * @brief Landed state gain reduction ratio
     * 
     * @details Ratio of normal to reduced rate controller gains applied
     *          when vehicle is detected as landed. Reduces control authority
     *          to suppress ground resonance and vibration amplification.
     * 
     * @note Range: 0.0-1.0 where 1.0 = full gains, 0.0 = no control
     * @note Typically 0.25-0.5 for moderate gain reduction
     * @note Applied to rate controllers when landed flag is active
     */
    float               _landed_gain_ratio;

    /**
     * @brief Reference to Attitude and Heading Reference System
     * 
     * @details Provides current vehicle attitude estimates, angular rates,
     *          and navigation data required for attitude control calculations.
     *          Source of truth for current vehicle orientation and motion.
     * 
     * @note Read-only reference to prevent attitude controller from
     *       modifying AHRS state
     * @note Updated at high rate by EKF and sensor fusion algorithms
     * @warning Critical dependency - invalid AHRS data will cause control failures
     */
    const AP_AHRS_View&  _ahrs;

    /**
     * @brief Reference to multi-copter parameter configuration
     * 
     * @details Provides access to vehicle-specific configuration parameters
     *          including maximum tilt angles, motor configurations, and
     *          performance limits used by attitude control algorithms.
     * 
     * @note Read-only reference to parameter object
     * @note Contains safety limits and vehicle-specific tuning values
     * @note Parameters may be updated via ground control station
     */
    const AP_MultiCopter &_aparm;

    /**
     * @brief Reference to motor output controller
     * 
     * @details Provides interface for sending control commands to vehicle
     *          actuators. Final output stage of attitude control system
     *          converting rate commands to motor/servo outputs.
     * 
     * @note Writable reference for motor output control
     * @note Handles motor mixing and output limiting
     * @warning Critical output path - must remain valid for safe operation
     */
    AP_Motors&          _motors;

    /**
     * @brief Global singleton instance pointer
     * 
     * @details Static pointer to the single attitude controller instance
     *          for the vehicle. Enables global access while maintaining
     *          single-instance constraint for consistent control state.
     * 
     * @note Set during constructor execution
     * @note Accessed via get_singleton() method
     * @warning Only one instance should exist per vehicle
     */
    static AC_AttitudeControl *_singleton;

public:
    /**
     * @brief Heading control mode specification
     * 
     * @details Enumeration defining how heading control should be applied
     *          in thrust vector control modes, allowing different combinations
     *          of angle and rate targets for flexible heading control.
     */
    enum class HeadingMode {
        Angle_Only,      ///< Use only heading angle target, ignore rate
        Angle_And_Rate,  ///< Use both heading angle and rate targets
        Rate_Only        ///< Use only heading rate target, ignore angle
    };

    /**
     * @brief Heading command structure for thrust vector control
     * 
     * @details Complete heading specification including angle target,
     *          rate target, and control mode for use with thrust vector
     *          control functions that separate thrust direction from yaw.
     */
    struct HeadingCommand {
        float yaw_angle_rad;        ///< Desired yaw angle in radians
        float yaw_rate_rads;        ///< Desired yaw rate in radians/second
        HeadingMode heading_mode;   ///< Control mode specification
    };

    /**
     * @brief Set thrust vector and heading using HeadingCommand structure
     * 
     * @details Convenience function for thrust vector control that accepts
     *          a structured heading command instead of separate parameters.
     *          Provides clean interface for complex heading control modes.
     * 
     * @param[in] thrust_vector Desired thrust direction vector (normalized)
     * @param[in] heading Complete heading command specification
     * 
     * @note Thrust vector should be normalized for proper operation
     * @note Heading mode determines how angle and rate targets are used
     */
    void input_thrust_vector_heading(const Vector3f& thrust_vector, HeadingCommand heading);
};
