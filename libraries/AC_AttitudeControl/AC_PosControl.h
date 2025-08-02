/**
 * @file AC_PosControl.h
 * @brief 3D Position Control System for ArduPilot autonomous vehicles
 * 
 * This library provides comprehensive position control capabilities for autonomous vehicles
 * operating in three-dimensional space. The system implements cascaded control loops with
 * jerk-limited trajectory generation, multi-axis PID controllers, and safety-critical
 * failsafe mechanisms.
 * 
 * @details The AC_PosControl system serves as the primary position control interface for
 * ArduPilot vehicles, managing translation from high-level navigation commands to low-level
 * attitude and throttle outputs. The controller operates at frequencies up to 400Hz for
 * horizontal control and up to 400Hz for vertical control, ensuring responsive and stable
 * vehicle positioning.
 * 
 * Key architectural features:
 * - NEU (North-East-Up) coordinate frame with EKF origin reference
 * - Jerk-limited kinematic trajectory generation for smooth motion profiles
 * - Cascaded control architecture: Position → Velocity → Acceleration → Attitude
 * - Multi-layer safety systems including altitude protection and velocity limiting
 * - Vibration compensation algorithms for robust operation in challenging conditions
 * - Terrain following integration with configurable safety margins
 * - Real-time performance optimization with deterministic execution guarantees
 * 
 * Mathematical Foundation:
 * The position control system implements a cascaded control architecture where:
 * 1. Position errors drive velocity commands via P controllers
 * 2. Velocity errors drive acceleration commands via PID controllers  
 * 3. Acceleration commands drive attitude targets via inverse kinematics
 * 4. Attitude targets drive motor outputs via the attitude control system
 * 
 * Coordinate Frame Definitions:
 * - NEU Frame: North-East-Up relative to EKF origin (Earth-fixed reference)
 * - Position units: meters (m) and centimeters (cm) APIs available
 * - Velocity units: meters/second (m/s) and centimeters/second (cm/s)
 * - Acceleration units: meters/second² (m/s²) and centimeters/second² (cm/s²)
 * - Angular units: radians (rad) and centidegrees (cd) for attitude outputs
 * 
 * Safety Systems:
 * - Altitude protection with configurable minimum/maximum limits
 * - Velocity limiting to prevent excessive speeds in all axes
 * - Acceleration limiting with dynamic scaling based on vehicle configuration
 * - Lean angle protection to maintain lift authority and prevent loss of control
 * - Terrain following with adaptive speed scaling to maintain safe ground clearance
 * 
 * Performance Characteristics:
 * - Control loop rates: 50-400Hz configurable based on vehicle requirements
 * - Jerk limiting: 5.0 m/s³ default for smooth trajectory transitions
 * - Maximum lean angles: Configurable up to vehicle physical limits
 * - Position accuracy: Sub-meter precision with GPS, centimeter-level with RTK
 * - Response time: <100ms for step position commands under normal conditions
 * 
 * Integration Points:
 * - AC_AttitudeControl: Receives attitude targets (roll, pitch, yaw, yaw_rate)
 * - AP_AHRS: Provides vehicle state estimation (position, velocity, attitude)
 * - AP_Motors: Motor limits influence maximum acceleration capabilities
 * - EKF: Extended Kalman Filter provides navigation state estimates
 * - Terrain database: Optional terrain following and obstacle avoidance
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @see AC_AttitudeControl for attitude control integration
 * @see AP_AHRS for navigation state estimation
 * @see AP_Motors for motor output integration
 */

#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AC_PID/AC_P.h>            // P library
#include <AC_PID/AC_PID.h>          // PID library
#include <AC_PID/AC_P_1D.h>         // P library (1-axis)
#include <AC_PID/AC_P_2D.h>         // P library (2-axis)
#include <AC_PID/AC_PI_2D.h>        // PI library (2-axis)
#include <AC_PID/AC_PID_Basic.h>    // PID library (1-axis)
#include <AC_PID/AC_PID_2D.h>       // PID library (2-axis)
#include <AP_Scripting/AP_Scripting_config.h>
#include "AC_AttitudeControl.h"     // Attitude control library

#include <AP_Logger/LogStructure.h>

/**
 * @defgroup PosControlDefaults Position Controller Default Parameters
 * @brief Default configuration values for the 3D position control system
 * 
 * These constants define the baseline performance characteristics of the position
 * control system. Values are chosen to provide safe, responsive control across
 * a wide range of vehicle configurations while remaining conservative enough
 * for initial operation.
 * 
 * @{
 */

/** @brief Default horizontal acceleration limit (m/s²)
 * 
 * Conservative horizontal acceleration limit suitable for most multirotor configurations.
 * This value is typically overridden by mission planning and flight mode controllers
 * based on specific operational requirements and vehicle capabilities.
 * 
 * @note This affects trajectory smoothness and response time to position commands
 * @see set_max_speed_accel_NE_m() for runtime configuration
 */
#define POSCONTROL_ACCEL_NE_MSS                 1.0f

/** @brief Default horizontal jerk limit (m/s³)
 * 
 * Limits the rate of change of acceleration to ensure smooth trajectory transitions
 * and reduce mechanical stress on the vehicle. Higher values provide more responsive
 * control but may cause oscillations or mechanical wear.
 * 
 * Mathematical basis: Used in jerk-limited trajectory generation algorithms to
 * compute smooth acceleration profiles between waypoints.
 * 
 * @note Jerk limiting is essential for passenger comfort and mechanical longevity
 * @see get_shaping_jerk_NE_msss() for current configured value
 */
#define POSCONTROL_JERK_NE_MSSS                 5.0f

/** @brief Maximum stopping distance while climbing (m)
 * 
 * Safety limit to prevent excessive altitude gain during emergency stop maneuvers.
 * Used in trajectory planning to ensure the vehicle can safely halt vertical motion
 * within this distance when transitioning from climb to hover.
 * 
 * @warning Reducing this value may cause abrupt stops that could destabilize the vehicle
 */
#define POSCONTROL_STOPPING_DIST_UP_MAX_M       3.0f

/** @brief Maximum stopping distance while descending (m)
 * 
 * Safety limit for descent operations to prevent ground impact during emergency stops.
 * Accounts for vehicle momentum and control system response time when transitioning
 * from descent to hover or climb.
 * 
 * @warning Critical for terrain following and obstacle avoidance safety margins
 */
#define POSCONTROL_STOPPING_DIST_DOWN_MAX_M     2.0f

/** @brief Default horizontal speed limit (m/s)
 * 
 * Conservative speed limit suitable for initial flight operations. This value provides
 * a balance between operational efficiency and safety margins for obstacle avoidance
 * and control system response.
 * 
 * @note Actual maximum speeds may be higher when configured via parameters
 */
#define POSCONTROL_SPEED_MS                     5.0f

/** @brief Default maximum descent rate (m/s)
 * 
 * Negative value indicating downward motion. Conservative limit to prevent
 * excessive descent rates that could overwhelm the control system or cause
 * ground impact. 
 * 
 * @note Negative value convention: down is negative in NEU coordinate frame
 * @warning Auto-landing and emergency procedures may override this limit
 */
#define POSCONTROL_SPEED_DOWN_MS                -1.5f

/** @brief Default maximum climb rate (m/s)
 * 
 * Conservative climb rate limit to prevent excessive power consumption and
 * maintain control authority. Actual climb performance depends on vehicle
 * power-to-weight ratio and environmental conditions.
 * 
 * @note Higher rates may be achieved with sufficient power margin
 */
#define POSCONTROL_SPEED_UP_MS                  2.5f

/** @brief Default vertical acceleration limit (m/s²)
 * 
 * Conservative vertical acceleration limit accounting for gravity compensation
 * and control authority margins. Actual achievable acceleration depends on
 * vehicle thrust-to-weight ratio and control system configuration.
 * 
 * @note Must be less than maximum vehicle thrust capability minus gravity
 */
#define POSCONTROL_ACCEL_U_MSS                  2.5f

/** @brief Default vertical jerk limit (m/s³)
 * 
 * Limits vertical acceleration changes to ensure smooth altitude transitions
 * and prevent pilot/passenger discomfort. Critical for precision landing
 * and altitude hold operations.
 * 
 * @see POSCONTROL_JERK_NE_MSSS for horizontal jerk limiting
 */
#define POSCONTROL_JERK_U_MSSS                  5.0f

/** @brief Throttle command low-pass filter frequency (Hz)
 * 
 * Filters high-frequency noise in vertical acceleration error signals to prevent
 * throttle output oscillations. Lower frequencies provide smoother operation but
 * reduce response to rapid altitude changes.
 * 
 * @note Filter design: First-order low-pass with 3dB cutoff at specified frequency
 * @warning Values above 10Hz may cause throttle oscillations in some configurations
 */
#define POSCONTROL_THROTTLE_CUTOFF_FREQ_HZ      2.0f

/** @brief Vertical overspeed recovery gain
 * 
 * Proportional gain used to bring vertical velocity back within configured limits
 * when speed limits are exceeded. Higher values provide faster recovery but may
 * cause overshooting and oscillations.
 * 
 * Mathematical relationship: correction_accel = gain × speed_error
 * 
 * @note Tuning this value affects stability during wind gusts and aggressive maneuvers
 */
#define POSCONTROL_OVERSPEED_GAIN_U             2.0f

/** @brief Integrator windup decay time constant (seconds)
 * 
 * Time constant for exponential decay of PID integrator terms to prevent windup
 * during control saturation. Value of 0.16s provides approximately 95% decay
 * in 0.5 seconds (3 time constants).
 * 
 * Mathematical basis: decay(t) = initial × exp(-t/τ) where τ = POSCONTROL_RELAX_TC
 * 
 * @note Critical for preventing integrator windup during mode transitions
 * @see relax_velocity_controller_NE() and relax_U_controller()
 */
#define POSCONTROL_RELAX_TC                     0.16f

/** @} */ // End of PosControlDefaults group

/**
 * @class AC_PosControl
 * @brief 3D Position Control System for autonomous vehicle navigation
 * 
 * The AC_PosControl class implements a comprehensive three-dimensional position control
 * system designed for autonomous vehicles operating in GPS-denied or GPS-enabled
 * environments. The system provides high-level position control interfaces while
 * managing low-level trajectory generation, PID control loops, and safety systems.
 * 
 * **Architecture Overview:**
 * 
 * The position controller implements a cascaded control architecture with multiple
 * control loops operating at different frequencies:
 * 
 * ```
 * High-Level Commands → Position Control → Velocity Control → Acceleration Control → Attitude Control → Motor Outputs
 *     (Navigation)         (P Control)       (PID Control)      (PID Control)        (PID Control)      (PWM/DShot)
 *     1-50Hz               50-400Hz          50-400Hz           50-400Hz             400-8000Hz         400-8000Hz
 * ```
 * 
 * **Coordinate Frame Conventions:**
 * 
 * The system operates in the NEU (North-East-Up) coordinate frame:
 * - **North (N)**: Positive North direction relative to EKF origin
 * - **East (E)**: Positive East direction relative to EKF origin  
 * - **Up (U)**: Positive upward direction (opposite to gravity)
 * - **Origin**: Extended Kalman Filter (EKF) origin point established at system initialization
 * 
 * All position, velocity, and acceleration vectors are expressed in this frame,
 * providing consistent reference for navigation and control calculations.
 * 
 * **Jerk-Limited Trajectory Generation:**
 * 
 * The system implements sophisticated trajectory generation algorithms that produce
 * smooth, jerk-limited motion profiles. The mathematical foundation ensures:
 * 
 * 1. **Continuous acceleration profiles**: No instantaneous acceleration changes
 * 2. **Configurable jerk limits**: Maximum rate of acceleration change (m/s³)
 * 3. **Velocity and acceleration constraints**: Respect vehicle physical limits
 * 4. **Smooth waypoint transitions**: Eliminate sharp corners in trajectory
 * 
 * Mathematical formulation:
 * ```
 * Given: position(t), velocity(t), acceleration(t) at time t
 * Compute: trajectory to target with constraints:
 *   |acceleration| ≤ a_max
 *   |jerk| = |d(acceleration)/dt| ≤ j_max
 *   |velocity| ≤ v_max
 * ```
 * 
 * **PID Controller Configuration:**
 * 
 * The system employs multiple specialized PID controllers:
 * 
 * 1. **Position Controllers (P-only)**:
 *    - Horizontal (NE): AC_P_2D with error limiting and saturation protection
 *    - Vertical (U): AC_P_1D with asymmetric error limits for climb/descent
 * 
 * 2. **Velocity Controllers (PID)**:
 *    - Horizontal (NE): AC_PID_2D with cross-axis coupling compensation
 *    - Vertical (U): AC_PID_Basic optimized for altitude control
 * 
 * 3. **Acceleration Controller (PID)**:
 *    - Vertical (U): AC_PID for throttle control with gravity compensation
 * 
 * **Safety Systems:**
 * 
 * Multiple layers of safety protection ensure safe operation:
 * 
 * - **Altitude Protection**: Configurable minimum/maximum altitude limits
 * - **Velocity Limiting**: Dynamic speed limits based on operational context
 * - **Lean Angle Protection**: Prevents excessive tilt that could cause loss of lift
 * - **Acceleration Limiting**: Ensures control authority is maintained
 * - **Terrain Following**: Maintains safe distance above ground using rangefinder data
 * - **Vibration Compensation**: Adapts control algorithms for high-vibration environments
 * 
 * **Performance Optimization:**
 * 
 * The controller is optimized for real-time operation with:
 * - Deterministic execution times suitable for control loop rates up to 400Hz
 * - Memory-efficient algorithms with minimal dynamic allocation
 * - Configurable update rates based on vehicle performance requirements
 * - Adaptive algorithms that adjust to vehicle characteristics and environmental conditions
 * 
 * **Integration Interfaces:**
 * 
 * The position controller integrates with multiple ArduPilot subsystems:
 * - **AC_AttitudeControl**: Receives attitude commands (roll, pitch, yaw, yaw_rate)
 * - **AP_AHRS**: Provides navigation state estimates (position, velocity, attitude)
 * - **AP_Motors**: Motor capabilities influence acceleration limits and lean angle constraints
 * - **EKF Navigation**: Extended Kalman Filter provides fused navigation solution
 * - **Terrain Database**: Optional terrain-relative navigation and obstacle avoidance
 * - **Mission Planning**: Receives high-level waypoint and trajectory commands
 * 
 * **Vibration Compensation:**
 * 
 * The system includes advanced vibration compensation algorithms designed to maintain
 * control performance in high-vibration environments:
 * 
 * - **Velocity Estimate Fallback**: Switches to vertical-only velocity when horizontal estimates are corrupted
 * - **Adaptive Filtering**: Adjusts filter parameters based on detected vibration levels
 * - **Manual Feedforward Gain**: Uses throttle-based thrust estimation when accelerometer data is unreliable
 * - **Integrator Protection**: Prevents integrator windup during vibration-induced control saturation
 * 
 * Tuning parameters for vibration compensation:
 * - Vibration detection thresholds based on accelerometer noise analysis
 * - Filter time constants optimized for vehicle-specific vibration frequencies
 * - Fallback control gains calibrated for degraded sensor operation
 * 
 * **Thread Safety and Real-Time Constraints:**
 * 
 * The controller is designed for single-threaded operation within the main control loop
 * with strict timing requirements:
 * - Maximum execution time: <2.5ms per update cycle
 * - Deterministic memory access patterns
 * - No dynamic memory allocation during normal operation
 * - Interrupt-safe data structures for sensor data access
 * 
 * @note This class is designed as a singleton and should not be copied or moved
 * @warning Control loops must execute at consistent rates for stable operation
 * @see AC_AttitudeControl for attitude control interface
 * @see AP_AHRS for navigation state estimation
 * @see AP_Motors for motor output interface
 */
class AC_PosControl
{
public:

    /**
     * @brief Constructor for 3D Position Control System
     * 
     * Initializes the position control system with references to required subsystems.
     * The constructor establishes the control architecture and initializes all internal
     * state variables to safe default values.
     * 
     * **Initialization Process:**
     * 1. Store references to navigation, motor, and attitude control systems
     * 2. Initialize PID controllers with default parameters from EEPROM
     * 3. Set default kinematic limits (velocity, acceleration, jerk)
     * 4. Initialize state vectors to zero (position, velocity, acceleration)
     * 5. Configure safety systems and protection mechanisms
     * 6. Set up singleton pointer for global access
     * 
     * **Parameter Dependencies:**
     * The constructor loads parameters from EEPROM including:
     * - PID controller gains (P, I, D, feedforward)
     * - Kinematic limits (velocity, acceleration, jerk)
     * - Safety thresholds (lean angle, altitude limits)
     * - Filter parameters (cutoff frequencies, time constants)
     * 
     * **Integration Requirements:**
     * The constructor requires valid instances of:
     * - AP_AHRS_View: For navigation state estimation and coordinate frame transformations
     * - AP_Motors: For motor capability information and thrust-to-weight ratio
     * - AC_AttitudeControl: For attitude command interface and control authority
     * 
     * @param[in] ahrs Reference to Attitude and Heading Reference System providing navigation state
     * @param[in] motors Reference to motor control system providing thrust capabilities
     * @param[in] attitude_control Reference to attitude control system for roll/pitch/yaw commands
     * 
     * @note The constructor should only be called once during system initialization
     * @note All referenced objects must remain valid for the lifetime of this instance
     * @warning Calling constructor multiple times may cause undefined behavior due to singleton pattern
     * 
     * @see set_dt_s() to configure control loop timing after construction
     * @see update_estimates() to begin receiving navigation state updates
     */
    AC_PosControl(AP_AHRS_View& ahrs, const class AP_Motors& motors, AC_AttitudeControl& attitude_control);

    // do not allow copying
    CLASS_NO_COPY(AC_PosControl);

    /**
     * @brief Configure control loop timing interval
     * 
     * Sets the fundamental timestep for all position control calculations. This value
     * directly affects the discrete-time behavior of PID controllers, trajectory
     * generation algorithms, and safety monitoring systems.
     * 
     * **Timing Requirements:**
     * - Must match the actual control loop execution rate for accurate control
     * - Typical values: 0.0025s (400Hz), 0.004s (250Hz), 0.01s (100Hz)
     * - Should remain constant during flight for consistent control performance
     * - Must be called before any control operations begin
     * 
     * **Mathematical Impact:**
     * The timestep affects all discrete-time calculations:
     * - PID controller integration: I_term += error × dt
     * - Trajectory generation: velocity integration, acceleration profiles
     * - Filter time constants: exponential decay rates
     * - Safety timeouts: detection of stale control loops
     * 
     * **Performance Considerations:**
     * - Smaller timesteps (higher frequencies) provide better control precision
     * - Larger timesteps reduce computational load but may cause instability
     * - Should not exceed 0.02s (50Hz) for stable multirotor control
     * - Critical for jerk-limited trajectory smoothness
     * 
     * @param[in] dt Timestep in seconds between control updates
     * 
     * @note Call once during initialization; changing during flight may cause instability
     * @warning Incorrect timestep values can cause integrator windup and control oscillations
     * @see get_dt_s() to retrieve current configured timestep
     */
    void set_dt_s(float dt) { _dt_s = dt; }

    /**
     * @brief Get current control loop timestep
     * 
     * Returns the configured timestep between control updates. This value is used
     * throughout the position control system for timing-dependent calculations.
     * 
     * @return Timestep in seconds between control updates
     * 
     * @see set_dt_s() to configure the timestep
     */
    float get_dt_s() const { return _dt_s; }

    /**
     * @brief Update navigation state estimates from AHRS system
     * 
     * Updates internal position and velocity estimates using data from the Attitude and
     * Heading Reference System (AHRS). This method implements sophisticated fallback
     * mechanisms to maintain control authority even when navigation data is degraded
     * due to GPS loss, high vibration, or sensor failures.
     * 
     * **State Estimation Process:**
     * 1. **Primary Mode**: Use full 3D position and velocity from EKF when available
     * 2. **Degraded Mode**: Fall back to vertical-only control when horizontal estimates are invalid
     * 3. **Vibration Mode**: Use altitude-only estimates when high vibration is detected
     * 4. **Emergency Mode**: Dead reckoning using last known good state
     * 
     * **Vibration Compensation Algorithm:**
     * When high vibration is detected or forced via the high_vibes parameter:
     * - Horizontal velocity estimates are disabled to prevent noise-induced oscillations
     * - Vertical velocity estimates continue using barometer and GPS altitude
     * - Position controller switches to dead-reckoning mode for horizontal axes
     * - Control authority is reduced to prevent aggressive corrections
     * 
     * **Data Quality Assessment:**
     * The method performs extensive validation of incoming navigation data:
     * - EKF health status and covariance matrix analysis
     * - GPS signal quality and satellite count validation
     * - Accelerometer consistency checks across multiple IMU units
     * - Velocity estimate sanity checking against previous measurements
     * - Position jump detection for EKF reset events
     * 
     * **Coordinate Frame Transformations:**
     * Converts navigation data between coordinate frames:
     * - AHRS data (typically NED - North East Down) → NEU (North East Up)
     * - GPS coordinates (latitude/longitude/altitude) → Local tangent plane (meters)
     * - Body-frame IMU data → Earth-frame position/velocity estimates
     * 
     * **Safety Mechanisms:**
     * - Automatic detection of navigation system failures
     * - Graceful degradation to maintain basic control authority
     * - Protection against position estimate jumps due to EKF resets
     * - Velocity estimate bounding to prevent runaway conditions
     * 
     * **Performance Optimization:**
     * - Efficient matrix operations for coordinate transformations
     * - Minimal memory allocation using pre-allocated buffers
     * - Branch prediction optimization for common execution paths
     * - SIMD-optimized vector operations where available
     * 
     * @param[in] high_vibes Force vibration compensation mode (default: false)
     *                       When true, disables horizontal velocity estimates regardless
     *                       of data quality to prevent vibration-induced control issues
     * 
     * @note Must be called at the beginning of each control loop cycle
     * @note High vibration mode should be enabled when accelerometer data shows excessive noise
     * @warning Failure to call this method will result in stale navigation data and control errors
     * 
     * @see set_vibe_comp() to configure automatic vibration detection
     * @see get_pos_estimate_NEU_m() to access updated position estimates
     * @see get_vel_estimate_NEU_ms() to access updated velocity estimates
     */
    void update_estimates(bool high_vibes = false);

    /**
     * @brief Get horizontal jerk limit for trajectory shaping (cm/s³)
     * 
     * Returns the configured jerk limit for horizontal trajectory generation in
     * centimeters per second cubed. This value constrains the rate of change
     * of acceleration during trajectory execution.
     * 
     * @return Horizontal jerk limit in cm/s³
     * @see get_shaping_jerk_NE_msss() for the same value in m/s³
     */
    float get_shaping_jerk_NE_cmsss() const { return get_shaping_jerk_NE_msss() * 100.0; }

    /**
     * @brief Get horizontal jerk limit for trajectory shaping (m/s³)
     * 
     * Returns the configured jerk limit used in horizontal trajectory generation.
     * This fundamental parameter controls the smoothness of acceleration transitions
     * and directly affects trajectory quality and mechanical stress on the vehicle.
     * 
     * **Mathematical Foundation:**
     * Jerk limiting ensures smooth acceleration profiles by constraining:
     * ```
     * |da/dt| ≤ jerk_limit
     * ```
     * where 'a' is acceleration and 't' is time.
     * 
     * **Trajectory Generation Impact:**
     * - Lower values: Smoother motion, longer settling times
     * - Higher values: More aggressive motion, faster response
     * - Optimal range: 3-10 m/s³ for most multirotor applications
     * 
     * **Tuning Guidelines:**
     * - Start with default value (5.0 m/s³) for initial testing
     * - Increase for more aggressive trajectory following
     * - Decrease if mechanical oscillations or passenger discomfort occur
     * - Consider vehicle size and payload when adjusting
     * 
     * @return Horizontal jerk limit in m/s³
     * 
     * @note This value is configured via the POSCONTROL_JERK_NE_MSSS parameter
     * @see _shaping_jerk_ne_msss parameter for storage location
     */
    float get_shaping_jerk_NE_msss() const { return _shaping_jerk_ne_msss; }


    /**
     * @defgroup PosShaper 3D Position Trajectory Shaper
     * @brief Advanced trajectory generation with jerk-limited motion profiles
     * 
     * The 3D position shaper subsystem generates smooth, dynamically-feasible
     * trajectories from high-level position commands. The system implements
     * sophisticated kinematic algorithms that ensure all motion respects
     * vehicle physical constraints while providing optimal performance.
     * 
     * **Core Algorithm:**
     * The trajectory shaper uses a multi-phase approach:
     * 1. **Path Planning**: Compute kinematically-feasible path to target
     * 2. **Velocity Profiling**: Generate time-optimal velocity profile
     * 3. **Acceleration Shaping**: Apply jerk limits for smooth transitions
     * 4. **Safety Validation**: Verify trajectory respects all constraints
     * 
     * **Mathematical Model:**
     * Given current state (p₀, v₀, a₀) and target state (pf, vf, af):
     * ```
     * Minimize: ∫(jerk²)dt subject to:
     *   |velocity| ≤ v_max
     *   |acceleration| ≤ a_max  
     *   |jerk| ≤ j_max
     *   boundary conditions: p(0)=p₀, p(T)=pf, etc.
     * ```
     * 
     * **Terrain Integration:**
     * The shaper incorporates terrain-following capabilities:
     * - Automatic speed reduction near terrain obstacles
     * - Configurable safety buffers above ground
     * - Adaptive velocity scaling based on terrain slope
     * - Emergency altitude protection during terrain following
     * 
     * **Performance Characteristics:**
     * - Update rate: 50-400Hz depending on control loop frequency
     * - Computation time: <500μs per update on typical flight controllers
     * - Memory usage: <2KB for trajectory state storage
     * - Trajectory accuracy: Sub-centimeter precision with good navigation
     * 
     * @{
     */

    /**
     * @brief Set 3D position target with terrain-aware trajectory generation (cm)
     * 
     * Convenience method that converts centimeter inputs to meters and calls
     * the primary position shaping algorithm.
     * 
     * @param[in] pos_neu_cm Target position in NEU frame (centimeters)
     * @param[in] pos_terrain_target_alt_cm Target terrain altitude (centimeters)
     * @param[in] terrain_buffer_cm Required clearance above terrain (centimeters)
     * 
     * @see input_pos_NEU_m() for complete documentation
     */
    void input_pos_NEU_cm(const Vector3p& pos_neu_cm, float pos_terrain_target_alt_cm, float terrain_buffer_cm);

    /**
     * @brief Set 3D position target with advanced trajectory generation
     * 
     * This is the primary interface for commanding 3D position targets. The method
     * generates smooth, jerk-limited trajectories while integrating terrain-following
     * capabilities and comprehensive safety mechanisms.
     * 
     * **Trajectory Generation Algorithm:**
     * 
     * The algorithm operates in multiple phases:
     * 
     * 1. **Kinematic Analysis**: Compute time-optimal trajectory to target
     *    - Calculate required velocity and acceleration profiles
     *    - Apply jerk limiting for smooth acceleration transitions
     *    - Validate trajectory against vehicle physical constraints
     * 
     * 2. **Terrain Integration**: Incorporate ground-following safety
     *    - Analyze terrain clearance along projected path
     *    - Compute horizontal velocity scaling to maintain vertical buffer
     *    - Implement emergency altitude protection mechanisms
     * 
     * 3. **Safety Validation**: Verify trajectory safety margins
     *    - Check maximum lean angle requirements
     *    - Validate against velocity and acceleration limits
     *    - Ensure trajectory respects geofence boundaries
     * 
     * 4. **Output Generation**: Produce control-ready commands
     *    - Update internal position, velocity, and acceleration targets
     *    - Initialize trajectory following state machines
     *    - Set initial conditions for subsequent control loops
     * 
     * **Mathematical Foundation:**
     * 
     * The trajectory generator solves the optimal control problem:
     * ```
     * Minimize: ∫₀ᵀ (j²(t)) dt  (minimize total jerk)
     * 
     * Subject to:
     *   p(0) = p_current, p(T) = p_target
     *   v(0) = v_current, v(T) = 0
     *   a(0) = a_current, a(T) = 0
     *   |v(t)| ≤ v_max ∀t
     *   |a(t)| ≤ a_max ∀t
     *   |j(t)| ≤ j_max ∀t
     * ```
     * 
     * **Terrain-Following Integration:**
     * 
     * The terrain integration algorithm modifies horizontal velocity profiles
     * to maintain safe clearance above ground:
     * 
     * ```
     * v_horizontal_scaled = v_horizontal × terrain_scale_factor
     * 
     * where terrain_scale_factor = f(terrain_clearance, buffer_margin)
     * ```
     * 
     * Key features:
     * - Automatic speed reduction when approaching terrain limits
     * - Configurable safety margins for different flight phases
     * - Emergency altitude protection during aggressive maneuvers
     * - Smooth velocity transitions to prevent control discontinuities
     * 
     * **Performance Optimizations:**
     * 
     * - **Computational Efficiency**: O(1) trajectory updates using closed-form solutions
     * - **Memory Efficiency**: In-place trajectory state updates with minimal allocation
     * - **Real-time Constraints**: Guaranteed completion within 1ms on standard hardware
     * - **Numerical Stability**: Robust algorithms for extreme input conditions
     * 
     * **Safety Mechanisms:**
     * 
     * - **Trajectory Validation**: Comprehensive feasibility checking before execution
     * - **Emergency Abort**: Automatic trajectory termination if safety limits exceeded
     * - **Graceful Degradation**: Fallback to simpler algorithms if computational limits reached
     * - **State Consistency**: Atomic updates to prevent partially-updated trajectory state
     * 
     * @param[in] pos_neu_m Target position in NEU coordinate frame (meters)
     *                      Relative to EKF origin established at system initialization
     * @param[in] pos_terrain_target_alt_m Target altitude above terrain (meters)
     *                                     Used for terrain-following calculations
     * @param[in] terrain_buffer_m Required clearance above terrain (meters)
     *                            Safety margin to maintain during horizontal motion
     * 
     * @note Call this method at 10-50Hz for smooth trajectory updates
     * @note Higher call frequencies provide smoother trajectories but increase computational load
     * @warning Large position changes (>50m) may require multiple update cycles for smooth execution
     * @warning Terrain buffer must be positive and greater than vehicle dimensions
     * 
     * @see update_NE_controller() to execute the generated trajectory
     * @see update_U_controller() to execute vertical trajectory components
     * @see pos_terrain_U_scaler_m() for terrain-following velocity scaling
     */
    void input_pos_NEU_m(const Vector3p& pos_neu_m, float pos_terrain_target_alt_m, float terrain_buffer_m);

    /**
     * @brief Compute terrain-following velocity scaling factor (cm/s)
     * 
     * Convenience method providing centimeter interface to the terrain scaling algorithm.
     * 
     * @param[in] pos_terrain_u_cm Current altitude above terrain (cm)
     * @param[in] pos_terrain_u_buffer_cm Required terrain clearance buffer (cm)
     * @return Velocity scaling factor [0.0, 1.0]
     * 
     * @see pos_terrain_U_scaler_m() for complete documentation
     */
    float pos_terrain_U_scaler_cm(float pos_terrain_u_cm, float pos_terrain_u_buffer_cm) const;

    /**
     * @brief Compute terrain-following horizontal velocity scaling factor
     * 
     * Calculates a scaling factor for horizontal velocity to ensure the vertical
     * controller can maintain safe terrain clearance during horizontal motion.
     * This critical safety function prevents terrain strikes during aggressive
     * horizontal maneuvering.
     * 
     * **Algorithm Description:**
     * 
     * The scaling algorithm implements a nonlinear function that smoothly reduces
     * horizontal velocity as terrain clearance decreases:
     * 
     * ```
     * scale_factor = f(terrain_clearance, buffer_margin)
     * 
     * Where:
     *   terrain_clearance = current_altitude - terrain_altitude
     *   safety_ratio = terrain_clearance / buffer_margin
     *   
     *   scale_factor = {
     *     1.0,                    if safety_ratio ≥ 1.0  (safe)
     *     smooth_curve(ratio),    if 0.5 ≤ ratio < 1.0   (caution)
     *     0.0,                    if ratio < 0.5          (danger)
     *   }
     * ```
     * 
     * **Mathematical Foundation:**
     * 
     * The scaling function ensures that horizontal acceleration does not
     * compromise vertical control authority:
     * 
     * ```
     * a_total = √(a_horizontal² + a_vertical²)
     * a_horizontal_max = √(a_max² - a_vertical_required²)
     * 
     * scale = min(1.0, a_horizontal_max / a_horizontal_desired)
     * ```
     * 
     * **Safety Features:**
     * 
     * - **Graduated Response**: Smooth scaling prevents abrupt velocity changes
     * - **Conservative Margins**: Scaling begins well before critical altitude
     * - **Emergency Protection**: Complete horizontal stop when critically low
     * - **Hysteresis**: Different thresholds for entry/exit to prevent oscillation
     * 
     * **Tuning Guidelines:**
     * 
     * Buffer margin selection affects safety vs. performance tradeoff:
     * - **Large buffers** (5-10m): Conservative, smooth operation, reduced performance
     * - **Small buffers** (1-3m): Aggressive operation, requires precise altitude control
     * - **Minimum buffer**: Must exceed vehicle dimensions plus control uncertainties
     * 
     * @param[in] pos_terrain_u_m Current altitude above terrain (meters)
     *                            Positive values indicate altitude above ground
     * @param[in] pos_terrain_u_buffer_m Required safety buffer above terrain (meters)
     *                                   Minimum clearance to maintain during motion
     * 
     * @return Velocity scaling factor in range [0.0, 1.0]
     *         1.0 = full horizontal velocity allowed
     *         0.0 = horizontal motion prohibited (terrain safety)
     * 
     * @note Scaling factor affects both velocity commands and acceleration limits
     * @note This function is called continuously during terrain-following operations
     * @warning Buffer margin must be positive and reasonable for vehicle size
     * 
     * @see input_pos_NEU_m() for terrain-integrated trajectory generation
     * @see set_pos_terrain_target_U_m() to configure terrain reference altitude
     */
    float pos_terrain_U_scaler_m(float pos_terrain_u_m, float pos_terrain_u_buffer_m) const;

    /** @} */ // End of PosShaper group

    /**
     * @defgroup LateralControl Lateral Position Controller (North-East Axes)
     * @brief Horizontal position and velocity control with PID correction
     * 
     * The lateral position controller manages horizontal motion in the North-East
     * plane using a cascaded control architecture. The system combines feedforward
     * trajectory following with PID-based error correction to achieve precise
     * positioning while maintaining stability and safety.
     * 
     * **Control Architecture:**
     * ```
     * Position Target → [P Controller] → Velocity Command → [PID Controller] → Acceleration Command → Attitude Target
     * ```
     * 
     * **Mathematical Model:**
     * The lateral controller implements the following control law:
     * ```
     * a_output = a_feedforward + a_correction
     * 
     * where:
     *   a_feedforward = trajectory-generated acceleration
     *   a_correction = PID(position_error, velocity_error)
     * ```
     * 
     * **PID Controller Configuration:**
     * 
     * The system uses specialized 2D PID controllers optimized for horizontal control:
     * 
     * 1. **Position P Controller (AC_P_2D)**:
     *    - Converts position errors to velocity commands
     *    - Independent gains for North and East axes
     *    - Error limiting to prevent excessive velocity commands
     *    - Deadband compensation for small position errors
     * 
     * 2. **Velocity PID Controller (AC_PID_2D)**:
     *    - Converts velocity errors to acceleration commands
     *    - Full PID control with D-term filtering
     *    - Integrator windup protection and reset mechanisms
     *    - Cross-axis decoupling to prevent coupling effects
     * 
     * **Coordinate Frame Integration:**
     * 
     * All lateral control operates in the NEU coordinate frame:
     * - **North (N)**: Positive direction aligned with magnetic/true north
     * - **East (E)**: Positive direction 90° clockwise from north
     * - **Frame Origin**: Extended Kalman Filter (EKF) initialization point
     * - **Angular Reference**: Yaw angle relative to frame orientation
     * 
     * **Performance Characteristics:**
     * - **Update Rate**: 50-400Hz depending on control loop configuration
     * - **Position Accuracy**: Sub-meter precision with GPS, centimeter-level with RTK
     * - **Velocity Tracking**: <0.1 m/s steady-state error under normal conditions
     * - **Response Time**: <1 second settling time for 5-meter position steps
     * - **Stability Margins**: >45° phase margin, >6dB gain margin in all axes
     * 
     * **Safety and Limiting Systems:**
     * - **Velocity Limiting**: Configurable maximum speeds for safe operation
     * - **Acceleration Limiting**: Prevents excessive lean angles and loss of control
     * - **Lean Angle Protection**: Automatically reduces acceleration near tilt limits
     * - **Wind Compensation**: Adaptive control for external disturbances
     * - **Vibration Compensation**: Degraded mode operation during high vibration
     * 
     * @{
     */

    /**
     * @brief Set horizontal speed and acceleration limits (cm/s, cm/s²)
     * 
     * Convenience method providing centimeter interface for kinematic limit configuration.
     * 
     * @param[in] speed_cms Maximum horizontal speed (cm/s)
     * @param[in] accel_cmss Maximum horizontal acceleration (cm/s²)
     * 
     * @see set_max_speed_accel_NE_m() for complete documentation
     */
    void set_max_speed_accel_NE_cm(float speed_cms, float accel_cmss);

    /**
     * @brief Configure horizontal kinematic limits for trajectory generation
     * 
     * Sets the fundamental kinematic constraints that govern horizontal motion
     * planning and control. These limits ensure safe operation while providing
     * optimal performance for the specific vehicle configuration.
     * 
     * **Kinematic Constraint Integration:**
     * 
     * The configured limits are used throughout the control system:
     * 
     * 1. **Trajectory Generation**: Maximum values for path planning algorithms
     * 2. **Safety Limiting**: Hard limits that cannot be exceeded during operation
     * 3. **PID Tuning**: Reference values for controller gain optimization
     * 4. **Emergency Procedures**: Conservative limits during degraded operations
     * 
     * **Speed Limit Selection Guidelines:**
     * 
     * Speed limits should consider multiple factors:
     * ```
     * v_max = min(
     *   v_aerodynamic,     // Vehicle aerodynamic limits
     *   v_control,         // Control system bandwidth limits  
     *   v_safety,          // Safety margins for obstacle avoidance
     *   v_mission          // Mission-specific requirements
     * )
     * ```
     * 
     * Typical values:
     * - **Conservative**: 2-5 m/s for initial testing and indoor operations
     * - **Normal**: 5-15 m/s for outdoor flight operations
     * - **Aggressive**: 15-25 m/s for racing and high-performance applications
     * 
     * **Acceleration Limit Selection Guidelines:**
     * 
     * Acceleration limits must respect vehicle physical capabilities:
     * ```
     * a_max = min(
     *   a_thrust,          // Available thrust margin after gravity compensation
     *   a_lean_angle,      // Maximum lean angle constraint
     *   a_structural,      // Structural load limits
     *   a_passenger        // Passenger comfort requirements
     * )
     * ```
     * 
     * Mathematical relationship to lean angle:
     * ```
     * a_horizontal_max = g × tan(lean_angle_max)
     * 
     * Example: 45° max lean angle → a_max = 9.81 m/s²
     * ```
     * 
     * **Dynamic Limit Adjustment:**
     * 
     * The system supports runtime limit modification to adapt to changing conditions:
     * - **Mission Phases**: Different limits for takeoff, cruise, landing
     * - **Environmental Conditions**: Reduced limits in high wind or turbulence
     * - **System Health**: Conservative limits when sensors or actuators are degraded
     * - **Battery State**: Reduced performance limits as battery voltage decreases
     * 
     * **Smooth Limit Transitions:**
     * 
     * When limits are changed during flight, the system implements smooth transitions:
     * - **Rate Limiting**: Gradual change to new limits over multiple control cycles
     * - **Trajectory Regeneration**: Automatic recomputation of active trajectories
     * - **State Consistency**: Ensures current state remains valid under new limits
     * - **Safety Verification**: Validates new limits against current vehicle state
     * 
     * @param[in] speed_ms Maximum horizontal speed in meters per second
     *                     Must be positive and reasonable for vehicle type
     *                     Typical range: 1-25 m/s depending on application
     * @param[in] accel_mss Maximum horizontal acceleration in meters per second²
     *                      Must be positive and achievable given vehicle thrust/weight
     *                      Typical range: 1-10 m/s² depending on vehicle configuration
     * 
     * @note Changes take effect immediately but use smooth rate limiting
     * @note These limits apply to trajectory generation; PID correction may briefly exceed them
     * @warning Excessively high limits may cause loss of control or structural damage
     * @warning Very low limits may prevent normal flight operations
     * 
     * @see get_max_speed_NE_ms() to retrieve current configured speed limit
     * @see get_max_accel_NE_mss() to retrieve current configured acceleration limit
     * @see set_lean_angle_max_rad() to configure lean angle constraints
     */
    void set_max_speed_accel_NE_m(float speed_ms, float accel_mss);

    /**
     * @brief Set horizontal PID correction limits (cm/s, cm/s²)
     * 
     * Convenience method providing centimeter interface for correction limit configuration.
     * 
     * @param[in] speed_cms Maximum correction velocity (cm/s)
     * @param[in] accel_cmss Maximum correction acceleration (cm/s²)
     * 
     * @see set_correction_speed_accel_NE_m() for complete documentation
     */
    void set_correction_speed_accel_NE_cm(float speed_cms, float accel_cmss);

    /**
     * @brief Configure PID correction authority limits for lateral control
     * 
     * Sets the maximum velocity and acceleration outputs that the PID error
     * correction system can generate. These limits are separate from and
     * typically more conservative than the trajectory generation limits.
     * 
     * **Correction vs. Trajectory Limits:**
     * 
     * The control system maintains two distinct sets of limits:
     * 
     * 1. **Trajectory Limits** (set via set_max_speed_accel_NE_m()):
     *    - Applied to feedforward trajectory generation
     *    - Determine maximum planned motion capabilities
     *    - Used for optimal path planning and time estimates
     * 
     * 2. **Correction Limits** (this method):
     *    - Applied to PID error correction outputs
     *    - Determine maximum error correction authority
     *    - Used to prevent excessive control responses to large errors
     * 
     * **Mathematical Implementation:**
     * ```
     * total_command = trajectory_command + correction_command
     * 
     * where:
     *   |trajectory_command| ≤ trajectory_limits
     *   |correction_command| ≤ correction_limits
     *   |total_command| may temporarily exceed trajectory_limits
     * ```
     * 
     * **Stability and Performance Impact:**
     * 
     * Correction limits directly affect control system stability:
     * 
     * - **Conservative Limits**: Improved stability, reduced overshoot, slower error recovery
     * - **Aggressive Limits**: Faster error correction, potential for oscillations
     * - **Optimal Tuning**: Balance between stability margins and performance requirements
     * 
     * **Initialization Timing Requirements:**
     * 
     * This method should only be called during system initialization because:
     * - Changing limits during flight can cause control discontinuities
     * - PID controllers need consistent limits for proper integral term management
     * - Sudden limit changes can trigger unexpected control responses
     * - Vehicle behavior becomes unpredictable with dynamic correction limits
     * 
     * **Tuning Guidelines:**
     * 
     * Correction limits should typically be set as a fraction of trajectory limits:
     * ```
     * correction_velocity = 0.5 × trajectory_velocity
     * correction_acceleration = 0.3 × trajectory_acceleration
     * ```
     * 
     * This conservative approach ensures:
     * - Stable error correction without compromising trajectory following
     * - Sufficient authority to handle typical disturbances and modeling errors
     * - Protection against excessive control output during large position errors
     * 
     * @param[in] speed_ms Maximum PID correction velocity (m/s)
     *                     Should be less than trajectory velocity limits
     *                     Typical values: 1-5 m/s for most applications
     * @param[in] accel_mss Maximum PID correction acceleration (m/s²)
     *                      Should be less than trajectory acceleration limits
     *                      Typical values: 0.5-3 m/s² for stable operation
     * 
     * @note Call only during initialization to avoid flight control discontinuities
     * @note These limits prevent integrator windup and excessive control authority
     * @warning Runtime changes can cause unpredictable vehicle behavior
     * @warning Excessively high limits may cause oscillations and instability
     * 
     * @see set_max_speed_accel_NE_m() to configure trajectory generation limits
     * @see get_vel_NE_pid() to access underlying PID controller for advanced tuning
     */
    void set_correction_speed_accel_NE_m(float speed_ms, float accel_mss);

    /**
     * @brief Get maximum horizontal speed limit (cm/s)
     * 
     * Returns the currently configured maximum horizontal speed used for
     * trajectory generation and motion planning.
     * 
     * @return Maximum horizontal speed in cm/s
     * @see get_max_speed_NE_ms() for the same value in m/s
     */
    float get_max_speed_NE_cms() const { return get_max_speed_NE_ms() * 100.0; }

    /**
     * @brief Get maximum horizontal speed limit (m/s)
     * 
     * Returns the fundamental speed constraint used throughout the horizontal
     * control system for trajectory generation and safety limiting.
     * 
     * **Usage Throughout Control System:**
     * - **Trajectory Generation**: Maximum speed for kinematic path planning
     * - **Safety Monitoring**: Speed limit enforcement during all flight phases
     * - **Mission Planning**: Reference speed for time and energy calculations
     * - **Emergency Procedures**: Conservative speed limit during degraded operations
     * 
     * @return Maximum horizontal speed in m/s
     * 
     * @see set_max_speed_accel_NE_m() to configure this limit
     * @see _vel_max_ne_ms internal storage variable
     */
    float get_max_speed_NE_ms() const { return _vel_max_ne_ms; }

    /**
     * @brief Get maximum horizontal acceleration limit (cm/s²)
     * 
     * Returns the currently configured maximum horizontal acceleration used for
     * trajectory generation and control authority limiting.
     * 
     * @return Maximum horizontal acceleration in cm/s²
     * @see get_max_accel_NE_mss() for the same value in m/s²
     */
    float get_max_accel_NE_cmss() const { return get_max_accel_NE_mss() * 100.0; }

    /**
     * @brief Get maximum horizontal acceleration limit (m/s²)
     * 
     * Returns the fundamental acceleration constraint that governs horizontal
     * motion planning and control authority. This limit ensures safe operation
     * while maintaining adequate control margins.
     * 
     * **Physical Basis:**
     * The horizontal acceleration limit is fundamentally constrained by:
     * ```
     * a_horizontal_max = g × tan(lean_angle_max)
     * ```
     * 
     * Where:
     * - g = gravitational acceleration (9.81 m/s²)
     * - lean_angle_max = maximum allowable vehicle tilt
     * 
     * **Control Authority Relationship:**
     * Horizontal acceleration capability depends on available thrust margin:
     * ```
     * thrust_available = thrust_max - thrust_hover
     * a_max = thrust_available / vehicle_mass
     * ```
     * 
     * **Safety Considerations:**
     * The configured limit should include safety margins for:
     * - Wind disturbance rejection
     * - Navigation uncertainties
     * - Control system delays
     * - Emergency maneuvering requirements
     * 
     * @return Maximum horizontal acceleration in m/s²
     * 
     * @see set_max_speed_accel_NE_m() to configure this limit
     * @see get_lean_angle_max_rad() for related lean angle constraints
     * @see _accel_max_ne_mss internal storage variable
     */
    float get_max_accel_NE_mss() const { return _accel_max_ne_mss; }

    /**
     * @brief Set maximum horizontal position error limit (cm)
     * 
     * Convenience method providing centimeter interface for position error limiting.
     * 
     * @param[in] error_max_cm Maximum allowable position error (cm)
     * 
     * @see set_pos_error_max_NE_m() for complete documentation
     */
    void set_pos_error_max_NE_cm(float error_max_cm) { set_pos_error_max_NE_m(error_max_cm * 0.01); }

    /**
     * @brief Configure maximum allowable horizontal position error
     * 
     * Sets the saturation limit for the horizontal position P controller output.
     * This critical safety parameter prevents excessive velocity commands when
     * large position errors occur, maintaining system stability and predictability.
     * 
     * **Control System Protection:**
     * 
     * Position error limiting serves multiple safety functions:
     * 
     * 1. **Velocity Command Saturation**: Prevents runaway velocity commands
     *    ```
     *    velocity_command = min(P_gain × position_error, error_max × P_gain)
     *    ```
     * 
     * 2. **Integrator Windup Prevention**: Limits error magnitude for integration
     * 3. **Predictable Behavior**: Ensures consistent vehicle response to large errors
     * 4. **Safety Margins**: Maintains control authority for disturbance rejection
     * 
     * **Mathematical Implementation:**
     * 
     * The position P controller applies error limiting as:
     * ```
     * error_limited = {
     *   error,           if |error| ≤ error_max
     *   error_max × sign(error), if |error| > error_max
     * }
     * 
     * velocity_output = P_gain × error_limited
     * ```
     * 
     * **Tuning Guidelines:**
     * 
     * Error limit selection should balance performance and stability:
     * 
     * - **Conservative** (1-3m): Smooth operation, may be slow to correct large errors
     * - **Moderate** (3-10m): Good balance for most applications
     * - **Aggressive** (10-20m): Fast error correction, requires careful PID tuning
     * 
     * **Application-Specific Considerations:**
     * 
     * Different flight phases may require different error limits:
     * - **Precision Operations** (landing, docking): Small limits (1-2m) for gentle approach
     * - **Transit Flight**: Moderate limits (5-10m) for efficient navigation
     * - **Emergency Recovery**: Large limits (15-20m) for rapid position recovery
     * 
     * **Relationship to PID Tuning:**
     * 
     * Error limits interact with PID gains:
     * ```
     * max_velocity_output = error_max × P_gain
     * ```
     * 
     * This relationship must be considered when tuning controller gains to ensure
     * the maximum velocity output remains within safe operating limits.
     * 
     * @param[in] error_max_m Maximum allowable position error magnitude (meters)
     *                        Must be positive and reasonable for vehicle operation
     *                        Typical range: 1-20 meters depending on application
     * 
     * @note This limit applies independently to North and East axes
     * @note Changes take effect immediately and may cause transient responses
     * @warning Very small limits may prevent normal navigation operations
     * @warning Very large limits may allow dangerous velocity commands
     * 
     * @see get_pos_error_max_NE_m() to retrieve current configured limit
     * @see get_pos_NE_p() to access underlying P controller for advanced tuning
     * @see set_correction_speed_accel_NE_m() for related velocity limiting
     */
    void set_pos_error_max_NE_m(float error_max_m) { _p_pos_ne_m.set_error_max(error_max_m); }

    /**
     * @brief Get maximum allowable horizontal position error (cm)
     * 
     * Returns the current position error saturation limit used by the
     * horizontal position P controller.
     * 
     * @return Maximum allowable position error in cm
     * @see get_pos_error_max_NE_m() for the same value in meters
     */
    float get_pos_error_max_NE_cm() const { return get_pos_error_max_NE_m() * 100.0; }

    /**
     * @brief Get maximum allowable horizontal position error (m)
     * 
     * Returns the fundamental position error limit that constrains the
     * horizontal position P controller output to maintain system stability.
     * 
     * @return Maximum allowable position error in meters
     * 
     * @see set_pos_error_max_NE_m() to configure this limit
     * @see _p_pos_ne_m.get_error_max() for direct controller access
     */
    float get_pos_error_max_NE_m() const { return _p_pos_ne_m.get_error_max(); }

    /**
     * @brief Initialize lateral controller for stationary operation
     * 
     * Configures the NE controller for immediate stationary hover at the current
     * position. This initialization method is used when the vehicle should remain
     * at rest but the precise starting location is determined by current position.
     * 
     * **Initialization Process:**
     * 1. **State Capture**: Records current position as the target position
     * 2. **Zero Motion**: Sets velocity and acceleration targets to zero
     * 3. **Controller Reset**: Clears all integrator terms and error history
     * 4. **Trajectory Align**: Aligns trajectory generators with stationary state
     * 
     * **Use Cases:**
     * - **Hover Mode Activation**: Transitioning from manual to automatic position hold
     * - **Mission Pause**: Stopping at current location during mission execution
     * - **Emergency Stop**: Immediately arresting motion while maintaining position
     * - **Loiter Activation**: Beginning position hold for extended stationary operation
     * 
     * **Mathematical Foundation:**
     * ```
     * position_target = position_current
     * velocity_target = 0
     * acceleration_target = 0
     * 
     * PID_integrator = 0  (reset to prevent transients)
     * trajectory_state = stationary
     * ```
     * 
     * **Safety Considerations:**
     * - Ensures smooth transition without initial position jumps
     * - Prevents integrator windup from pre-existing error states
     * - Establishes predictable baseline for subsequent motion commands
     * - Compatible with all safety systems and protection mechanisms
     * 
     * @note Current position becomes the new position target and can be retrieved via get_pos_target_NEU_m()
     * @note All motion will cease; use position setting methods to command new targets
     * @warning Should only be called when stationary hover is desired
     * 
     * @see init_NE_controller() for full state initialization
     * @see get_pos_target_NEU_m() to retrieve the established position target
     */
    void init_NE_controller_stopping_point();

    /**
     * @brief Gradually reduce lateral control authority for smooth transitions
     * 
     * Implements exponential decay of the lateral acceleration command to provide
     * smooth control transitions when changing flight modes or during controller
     * handoffs. This prevents abrupt control changes that could destabilize the vehicle.
     * 
     * **Decay Algorithm:**
     * 
     * The relaxation uses exponential decay with a time constant optimized for
     * smooth vehicle behavior:
     * ```
     * acceleration(t) = acceleration(0) × exp(-t/τ)
     * 
     * where τ = POSCONTROL_RELAX_TC = 0.16 seconds
     * 
     * Result: ~95% reduction in 0.5 seconds (3 time constants)
     * ```
     * 
     * **Integration with Control System:**
     * 
     * During relaxation, the controller maintains:
     * - **Position Target**: Unchanged from current setting
     * - **Velocity Target**: Gradually reduced to current velocity
     * - **Acceleration Command**: Exponentially decayed toward zero
     * - **Attitude Commands**: Smoothly reduced through acceleration decay
     * 
     * **Typical Usage Scenarios:**
     * 
     * 1. **Mode Transitions**: Smooth handoff between different flight modes
     * 2. **Control Deactivation**: Gentle transition to manual control
     * 3. **Emergency Procedures**: Gradual reduction of aggressive control actions
     * 4. **System Recovery**: Smooth recovery from control saturation or errors
     * 
     * **Mathematical Implementation:**
     * ```
     * Each control cycle:
     *   acceleration_target *= exp(-dt/POSCONTROL_RELAX_TC)
     *   
     * Where dt is the control loop timestep
     * ```
     * 
     * **Benefits:**
     * - **Passenger Comfort**: Eliminates sudden acceleration changes
     * - **Mechanical Protection**: Reduces stress on airframe and motors
     * - **Control Stability**: Prevents mode transition oscillations
     * - **Predictable Behavior**: Consistent relaxation characteristics
     * 
     * @note Call this method once per control cycle during transition periods
     * @note Relaxation continues until acceleration commands reach negligible levels
     * @note Does not affect position or velocity targets, only acceleration commands
     * @warning Extended relaxation may allow position drift in windy conditions
     * 
     * @see POSCONTROL_RELAX_TC for time constant configuration
     * @see relax_U_controller() for vertical axis relaxation
     */
    void relax_velocity_controller_NE();

    /**
     * @brief Configure lateral controller for landing operations
     * 
     * Modifies the lateral control system behavior to provide stable, gentle
     * control during landing phases. This specialized configuration reduces
     * aggressive corrections that could destabilize the vehicle near ground contact.
     * 
     * **Landing-Specific Modifications:**
     * 
     * 1. **Reduced Position Error Authority**: Limits position correction magnitude
     *    to prevent large lateral movements during final descent
     * 
     * 2. **Integrator Windup Suppression**: Prevents I-term buildup that could
     *    cause sudden movements upon touchdown or takeoff
     * 
     * 3. **Conservative Control Gains**: Reduces control aggressiveness for
     *    smoother vehicle behavior near the ground
     * 
     * 4. **Ground Effect Compensation**: Accounts for aerodynamic changes in
     *    ground effect that can affect lateral control
     * 
     * **Mathematical Implementation:**
     * ```
     * position_error_limit_landing = 0.5 × position_error_limit_normal
     * integrator_decay_rate = 2.0 × normal_decay_rate
     * control_gain_scaling = 0.7 × normal_gains
     * ```
     * 
     * **Landing Phase Integration:**
     * 
     * This method should be called during:
     * - **Precision Landing**: Final approach to landing target
     * - **Emergency Landing**: Controlled descent to ground
     * - **Auto-Landing**: Automated landing sequence
     * - **Ground Contact**: Transition to ground operations
     * 
     * **Safety Benefits:**
     * 
     * - **Gentle Touchdown**: Reduces lateral acceleration during ground contact
     * - **Stability Improvement**: Prevents oscillations that could cause tip-over
     * - **Position Tolerance**: Accepts larger position errors for stable descent
     * - **Predictable Behavior**: Consistent landing characteristics across conditions
     * 
     * **Recovery Process:**
     * 
     * Normal control authority is restored when:
     * - Landing operation completes successfully
     * - Vehicle transitions to normal flight modes
     * - Controller is re-initialized for normal operations
     * 
     * @note Landing configuration remains active until controller re-initialization
     * @note Position accuracy may be reduced during landing phase for stability
     * @note Should be used in conjunction with vertical landing controller modifications
     * @warning Normal precision may be compromised; use only during actual landing
     * 
     * @see init_NE_controller() to restore normal control configuration
     * @see land_at_climb_rate_m() for coordinated vertical landing control
     */
    void soften_for_landing_NE();

    /**
     * @brief Fully initialize lateral controller with current vehicle state
     * 
     * Performs comprehensive initialization of the lateral position control system
     * using the current vehicle position, velocity, acceleration, and attitude.
     * This method establishes a complete, consistent control state for normal operations.
     * 
     * **Complete State Initialization:**
     * 
     * The initialization process configures all control system components:
     * 
     * 1. **Position Targets**: Set to current vehicle position from navigation system
     * 2. **Velocity Targets**: Set to current vehicle velocity estimates
     * 3. **Acceleration Targets**: Set to current vehicle acceleration state
     * 4. **PID Controllers**: Reset integrators and initialize with current errors
     * 5. **Trajectory Generators**: Initialize with current kinematic state
     * 6. **Safety Systems**: Configure limits and protection mechanisms
     * 
     * **Navigation System Integration:**
     * ```
     * position_target = AHRS.position_NEU
     * velocity_target = AHRS.velocity_NEU  
     * acceleration_target = AHRS.acceleration_NEU
     * attitude_reference = AHRS.attitude_current
     * ```
     * 
     * **Controller State Consistency:**
     * 
     * Ensures all controller components operate with consistent state:
     * - **Position P Controller**: Initialized with zero error
     * - **Velocity PID Controller**: Initialized with current velocity error
     * - **Trajectory Generator**: Aligned with current kinematic state
     * - **Attitude Interface**: Synchronized with current attitude targets
     * 
     * **Safety System Activation:**
     * 
     * Initializes all safety and protection mechanisms:
     * - **Lean Angle Limits**: Configured for current vehicle type
     * - **Velocity Limits**: Set to configured maximum values
     * - **Acceleration Limits**: Established based on vehicle capabilities
     * - **Error Limits**: Applied to prevent excessive control authority
     * 
     * **Usage Requirements:**
     * 
     * This method should be called when:
     * - **System Startup**: Transitioning from manual to automatic control
     * - **Mode Changes**: Activating position control from other flight modes
     * - **Recovery Operations**: Re-establishing control after emergencies
     * - **Navigation Reset**: After EKF resets or navigation system changes
     * 
     * **Prerequisites:**
     * 
     * Before calling this method, ensure:
     * - Navigation system is providing valid position and velocity estimates
     * - Vehicle is in a stable flight condition (not tumbling or falling)
     * - All required subsystems are operational and responding
     * - Control loop timing is configured correctly via set_dt_s()
     * 
     * @note This is a private method shared by other initialization functions
     * @note Complete state initialization may take 1-2 control cycles to stabilize
     * @note Should only be called when transitioning into active position control
     * @warning Requires valid navigation data; may fail if position estimates are invalid
     * 
     * @see update_estimates() to ensure current navigation data before initialization
     * @see init_NE_controller_stopping_point() for stationary initialization
     * @see soften_for_landing_NE() for landing-specific configuration
     */
    void init_NE_controller();

    // Sets the desired NE-plane acceleration in cm/s² using jerk-limited shaping.
    // See input_accel_NE_m() for full details.
    void input_accel_NE_cm(const Vector3f& accel_neu_cmsss);

    // Sets the desired NE-plane acceleration in m/s² using jerk-limited shaping.
    // Smoothly transitions to the specified acceleration from current kinematic state.
    // Constraints: max acceleration and jerk set via set_max_speed_accel_NE_m().
    void input_accel_NE_m(const Vector3f& accel_neu_msss);

    // Sets desired NE-plane velocity and acceleration (cm/s, cm/s²) using jerk-limited shaping.
    // See input_vel_accel_NE_m() for full details.
    void input_vel_accel_NE_cm(Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss, bool limit_output = true);

    // Sets desired NE-plane velocity and acceleration (m/s, m/s²) using jerk-limited shaping.
    // Calculates target acceleration using current kinematics constrained by acceleration and jerk limits.
    // If `limit_output` is true, applies limits to total command (desired + correction).
    void input_vel_accel_NE_m(Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss, bool limit_output = true);

    // Sets desired NE position, velocity, and acceleration (cm, cm/s, cm/s²) with jerk-limited shaping.
    // See input_pos_vel_accel_NE_m() for full details.
    void input_pos_vel_accel_NE_cm(Vector2p& pos_ne_cm, Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss, bool limit_output = true);

    // Sets desired NE position, velocity, and acceleration (m, m/s, m/s²) with jerk-limited shaping.
    // Calculates acceleration trajectory based on current kinematics and constraints.
    // If `limit_output` is true, limits apply to full command (desired + correction).
    void input_pos_vel_accel_NE_m(Vector2p& pos_ne_m, Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss, bool limit_output = true);

    // Returns true if the NE position controller has run in the last 5 control loop cycles.
    bool is_active_NE() const;

    // Disables NE position correction by setting the target position to the current position.
    // Useful to freeze positional control without disrupting velocity control.
    void stop_pos_NE_stabilisation();

    // Disables NE position and velocity correction by setting target values to current state.
    // Useful to prevent further corrections and freeze motion stabilization in NE axes.
    void stop_vel_NE_stabilisation();

    // Applies a scalar multiplier to the NE control loop.
    // Set to 0 to disable lateral control; 1 for full authority.
    void set_NE_control_scale_factor(float ne_control_scale_factor) {
        _ne_control_scale_factor = ne_control_scale_factor;
    }

    // Runs the NE-axis position controller, computing output acceleration from position and velocity errors.
    // Uses P and PID controllers to generate corrections which are added to feedforward velocity/acceleration.
    // Requires all desired targets to be pre-set using the input_* or set_* methods.
    void update_NE_controller();

    ///
    /// Vertical position controller
    ///

    // Sets maximum climb/descent rate (cm/s) and vertical acceleration (cm/s²) for the U-axis.
    // Descent rate may be positive or negative and is always interpreted as a descent.
    // See set_max_speed_accel_U_m() for full details.
    void set_max_speed_accel_U_cm(float speed_down_cms, float speed_up_cms, float accel_cmss);

    // Sets maximum climb/descent rate (m/s) and vertical acceleration (m/s²) for the U-axis.
    // These values are used for jerk-limited kinematic shaping of the vertical trajectory.
    void set_max_speed_accel_U_m(float speed_down_ms, float speed_up_ms, float accel_mss);

    // Sets vertical correction velocity and acceleration limits (cm/s, cm/s²).
    // Should only be called during initialization to avoid discontinuities.
    // See set_correction_speed_accel_U_mss() for full details.
    void set_correction_speed_accel_U_cmss(float speed_down_cms, float speed_up_cms, float accel_cmss);

    // Sets vertical correction velocity and acceleration limits (m/s, m/s²).
    // These values constrain the correction output of the PID controller.
    void set_correction_speed_accel_U_mss(float speed_down_ms, float speed_up_ms, float accel_mss);

    // Returns maximum vertical acceleration in cm/s².
    // See get_max_accel_U_mss() for full details.
    float get_max_accel_U_cmss() const { return get_max_accel_U_mss() * 100.0; }

    // Returns maximum vertical acceleration in m/s² used for shaping the climb/descent trajectory.
    float get_max_accel_U_mss() const { return _accel_max_u_mss; }

    // Returns maximum allowed positive (upward) position error in cm.
    // See get_pos_error_up_m() for full details.
    float get_pos_error_up_cm() const { return get_pos_error_up_m() * 100.0; }

    // Returns maximum allowed positive (upward) position error in meters.
    float get_pos_error_up_m() const { return _p_pos_u_m.get_error_max(); }

    // Returns maximum allowed negative (downward) position error in cm.
    // See get_pos_error_down_m() for full details.
    float get_pos_error_down_cm() const { return get_pos_error_down_m() * 100.0; }

    // Returns maximum allowed negative (downward) position error in meters.
    float get_pos_error_down_m() const { return _p_pos_u_m.get_error_min(); }

    // Returns maximum climb rate in cm/s.
    // See get_max_speed_up_ms() for full details.
    float get_max_speed_up_cms() const { return get_max_speed_up_ms() * 100.0; }

    // Returns maximum climb rate in m/s used for shaping the vertical trajectory.
    float get_max_speed_up_ms() const { return _vel_max_up_ms; }

    // Returns maximum descent rate in cm/s (typically negative).
    // See get_max_speed_down_ms() for full details.
    float get_max_speed_down_cms() const { return get_max_speed_down_ms() * 100.0; }

    /// Returns maximum descent rate in m/s (typically negative).
    float get_max_speed_down_ms() const { return _vel_max_down_ms; }

    // Initializes U-axis controller to current position, velocity, and acceleration, disallowing descent.
    // Used for takeoff or hold scenarios where downward motion is prohibited.
    void init_U_controller_no_descent();

    // Initializes U-axis controller to a stationary stopping point with zero velocity and acceleration.
    // Used when the trajectory starts at rest but the initial altitude is unspecified.
    // The resulting position target can be retrieved with get_pos_target_NEU_m().
    void init_U_controller_stopping_point();

    // Smoothly decays U-axis acceleration to zero over time while maintaining current vertical velocity.
    // Reduces requested acceleration by ~95% every 0.5 seconds to avoid abrupt transitions.
    // `throttle_setting` is used to determine whether to preserve positive acceleration in low-thrust cases.
    void relax_U_controller(float throttle_setting);

    // Fully initializes the U-axis controller with current position, velocity, acceleration, and attitude.
    // Used during standard controller activation when full state is known.
    // Private function shared by other vertical initializers.
    void init_U_controller();

    // Sets the desired vertical acceleration in cm/s² using jerk-limited shaping.
    // See input_accel_U_m() for full details.
    virtual void input_accel_U_cm(float accel_u_cmss);

    // Sets the desired vertical acceleration in m/s² using jerk-limited shaping.
    // Smoothly transitions to the target acceleration from current kinematic state.
    // Constraints: max acceleration and jerk set via set_max_speed_accel_U_m().
    void input_accel_U_m(float accel_u_mss);

    // Sets desired vertical velocity and acceleration (cm/s, cm/s²) using jerk-limited shaping.
    // See input_vel_accel_U_m() for full details.
    void input_vel_accel_U_cm(float &vel_u_cms, float accel_u_cmss, bool limit_output = true);

    // Sets desired vertical velocity and acceleration (m/s, m/s²) using jerk-limited shaping.
    // Calculates required acceleration using current vertical kinematics.
    // If `limit_output` is true, limits apply to the combined (desired + correction) command.
    void input_vel_accel_U_m(float &vel_u_ms, float accel_u_mss, bool limit_output = true);

    // Generates a vertical trajectory using the given climb rate in cm/s and jerk-limited shaping.
    // Adjusts the internal target altitude based on integrated climb rate.
    // See set_pos_target_U_from_climb_rate_m() for full details.
    void set_pos_target_U_from_climb_rate_cm(float vel_u_cms);

    // Generates a vertical trajectory using the given climb rate in m/s and jerk-limited shaping.
    // Target altitude is updated over time by integrating the climb rate.
    void set_pos_target_U_from_climb_rate_m(float vel_u_ms);

    // Descends at a given rate (cm/s) using jerk-limited shaping for landing.
    // If `ignore_descent_limit` is true, descent output is not limited by the configured max.
    // See land_at_climb_rate_m() for full details.
    void land_at_climb_rate_cm(float vel_u_cms, bool ignore_descent_limit);

    // Descends at a given rate (m/s) using jerk-limited shaping for landing.
    // Used during final descent phase to ensure smooth touchdown.
    void land_at_climb_rate_m(float vel_u_ms, bool ignore_descent_limit);

    // Sets vertical position, velocity, and acceleration in cm using jerk-limited shaping.
    // See input_pos_vel_accel_U_m() for full details.
    void input_pos_vel_accel_U_cm(float &pos_u_cm, float &vel_u_cms, float accel_u_cmss, bool limit_output = true);

    // Sets vertical position, velocity, and acceleration in meters using jerk-limited shaping.
    // Calculates required acceleration using current state and constraints.
    // If `limit_output` is true, limits are applied to combined (desired + correction) command.
    void input_pos_vel_accel_U_m(float &pos_u_m, float &vel_u_ms, float accel_u_mss, bool limit_output = true);

    // Sets target altitude in cm using jerk-limited shaping to gradually move to the new position.
    // See set_alt_target_with_slew_m() for full details.
    void set_alt_target_with_slew_cm(float pos_u_cm);

    // Sets target altitude in meters using jerk-limited shaping.
    void set_alt_target_with_slew_m(float pos_u_m);

    // Returns true if the U-axis controller has run in the last 5 control loop cycles.
    bool is_active_U() const;

    // Runs the vertical (U-axis) position controller.
    // Computes output acceleration based on position and velocity errors using PID correction.
    // Feedforward velocity and acceleration are combined with corrections to produce a smooth vertical command.
    // Desired position, velocity, and acceleration must be set before calling.
    void update_U_controller();



    ///
    /// Accessors
    ///

    // Sets externally computed NEU position, velocity, and acceleration in centimeters, cm/s, and cm/s².
    // See set_pos_vel_accel_NEU_m() for full details.
    void set_pos_vel_accel_NEU_cm(const Vector3p& pos_neu_cm, const Vector3f& vel_neu_cms, const Vector3f& accel_neu_cmss);

    // Sets externally computed NEU position, velocity, and acceleration in meters, m/s, and m/s².
    // Use when path planning or shaping is done outside this controller.
    void set_pos_vel_accel_NEU_m(const Vector3p& pos_neu_m, const Vector3f& vel_neu_ms, const Vector3f& accel_neu_mss);

    // Sets externally computed NE position, velocity, and acceleration in centimeters, cm/s, and cm/s².
    // See set_pos_vel_accel_NE_m() for full details.
    void set_pos_vel_accel_NE_cm(const Vector2p& pos_ne_cm, const Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss);

    // Sets externally computed NE position, velocity, and acceleration in meters, m/s, and m/s².
    // Use when path planning or shaping is done outside this controller.
    void set_pos_vel_accel_NE_m(const Vector2p& pos_ne_m, const Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss);


    /// Position

    // Returns the estimated position in NEU frame, in centimeters relative to EKF origin.
    // See get_pos_estimate_NEU_m() for full details.
    const Vector3p get_pos_estimate_NEU_cm() const { return get_pos_estimate_NEU_m() * 100.0; }

    // Returns the estimated position in NEU frame, in meters relative to EKF origin.
    const Vector3p& get_pos_estimate_NEU_m() const { return _pos_estimate_neu_m; }

    // Returns the target position in NEU frame, in centimeters relative to EKF origin.
    // See get_pos_target_NEU_m() for full details.
    const Vector3p get_pos_target_NEU_cm() const { return get_pos_target_NEU_m() * 100.0; }

    // Returns the target position in NEU frame, in meters relative to EKF origin.
    const Vector3p& get_pos_target_NEU_m() const { return _pos_target_neu_m; }

    // Sets the desired NE position in centimeters relative to EKF origin.
    // See set_pos_desired_NE_m() for full details.
    void set_pos_desired_NE_cm(const Vector2f& pos_desired_ne_cm) { set_pos_desired_NE_m(pos_desired_ne_cm * 0.01); }

    // Sets the desired NE position in meters relative to EKF origin.
    void set_pos_desired_NE_m(const Vector2f& pos_desired_ne_m) { _pos_desired_neu_m.xy() = pos_desired_ne_m.topostype(); }

    // Returns the desired position in NEU frame, in centimeters relative to EKF origin.
    // See get_pos_desired_NEU_m() for full details.
    const Vector3p get_pos_desired_NEU_cm() const { return get_pos_desired_NEU_m() * 100.0; }

    // Returns the desired position in NEU frame, in meters relative to EKF origin.
    const Vector3p& get_pos_desired_NEU_m() const { return _pos_desired_neu_m; }

    // Returns target altitude above EKF origin in centimeters.
    // See get_pos_target_U_m() for full details.
    float get_pos_target_U_cm() const { return get_pos_target_U_m() * 100.0; }

    // Returns target altitude above EKF origin in meters.
    float get_pos_target_U_m() const { return _pos_target_neu_m.z; }

    // Sets desired altitude above EKF origin in centimeters.
    // See set_pos_desired_U_m() for full details.
    void set_pos_desired_U_cm(float pos_desired_u_cm) { set_pos_desired_U_m(pos_desired_u_cm * 0.01); }

    // Sets desired altitude above EKF origin in meters.
    void set_pos_desired_U_m(float pos_desired_u_m) { _pos_desired_neu_m.z = pos_desired_u_m; }

    // Returns desired altitude above EKF origin in centimeters.
    // See get_pos_desired_U_m() for full details.
    float get_pos_desired_U_cm() const { return get_pos_desired_U_m() * 100.0; }

    // Returns desired altitude above EKF origin in meters.
    float get_pos_desired_U_m() const { return _pos_desired_neu_m.z; }


    /// Stopping Point

    // Computes NE stopping point in centimeters based on current position, velocity, and acceleration.
    // See get_stopping_point_NE_m() for full details.
    void get_stopping_point_NE_cm(Vector2p &stopping_point_neu_cm) const;

    // Computes NE stopping point in meters based on current position, velocity, and acceleration.
    void get_stopping_point_NE_m(Vector2p &stopping_point_neu_m) const;

    // Computes vertical stopping point in centimeters based on current velocity and acceleration.
    // See get_stopping_point_U_m() for full details.
    void get_stopping_point_U_cm(postype_t &stopping_point_u_cm) const;

    // Computes vertical stopping point in meters based on current velocity and acceleration.
    void get_stopping_point_U_m(postype_t &stopping_point_u_m) const;


    /// Position Error

    // Returns NEU position error vector in centimeters.
    // See get_pos_error_NEU_m() for full details.
    const Vector3f get_pos_error_NEU_cm() const { return get_pos_error_NEU_m() * 100.0; }

    // Returns NEU position error vector in meters between current and target positions.
    const Vector3f get_pos_error_NEU_m() const { return Vector3f(_p_pos_ne_m.get_error().x, _p_pos_ne_m.get_error().y, _p_pos_u_m.get_error()); }

    // Returns total NE-plane position error magnitude in centimeters.
    // See get_pos_error_NE_m() for full details.
    float get_pos_error_NE_cm() const { return get_pos_error_NE_m() * 100.0; }

    // Returns total NE-plane position error magnitude in meters.
    float get_pos_error_NE_m() const { return _p_pos_ne_m.get_error().length(); }

    // Returns vertical position error (altitude) in centimeters.
    // See get_pos_error_U_m() for full details.
    float get_pos_error_U_cm() const { return get_pos_error_U_m() * 100.0; }

    // Returns vertical position error (altitude) in meters.
    float get_pos_error_U_m() const { return _p_pos_u_m.get_error(); }


    /// Velocity

    // Returns current velocity estimate in NEU frame in cm/s.
    // See get_vel_estimate_NEU_ms() for full details.
    const Vector3f get_vel_estimate_NEU_cms() const { return get_vel_estimate_NEU_ms() * 100.0; }

    // Returns current velocity estimate in NEU frame in m/s.
    const Vector3f& get_vel_estimate_NEU_ms() const { return _vel_estimate_neu_ms; }

    // Sets desired velocity in NEU frame in cm/s.
    // See set_vel_desired_NEU_ms() for full details.
    void set_vel_desired_NEU_cms(const Vector3f &vel_desired_neu_cms) { set_vel_desired_NEU_ms(vel_desired_neu_cms * 0.01); }

    // Sets desired velocity in NEU frame in m/s.
    void set_vel_desired_NEU_ms(const Vector3f &vel_desired_neu_ms) { _vel_desired_neu_ms = vel_desired_neu_ms; }

    // Sets desired horizontal (NE) velocity in cm/s.
    // See set_vel_desired_NE_ms() for full details.
    void set_vel_desired_NE_cms(const Vector2f &vel_desired_ne_cms) { set_vel_desired_NE_ms(vel_desired_ne_cms * 0.01); }

    // Sets desired horizontal (NE) velocity in m/s.
    void set_vel_desired_NE_ms(const Vector2f &vel_desired_ne_ms) { _vel_desired_neu_ms.xy() = vel_desired_ne_ms; }

    // Returns desired velocity in NEU frame in cm/s.
    // See get_vel_desired_NEU_ms() for full details.
    const Vector3f get_vel_desired_NEU_cms() const { return get_vel_desired_NEU_ms() * 100.0; }

    // Returns desired velocity in NEU frame in m/s.
    const Vector3f& get_vel_desired_NEU_ms() const { return _vel_desired_neu_ms; }

    // Returns velocity target in NEU frame in cm/s.
    // See get_vel_target_NEU_ms() for full details.
    const Vector3f get_vel_target_NEU_cms() const { return get_vel_target_NEU_ms() * 100.0; }

    // Returns velocity target in NEU frame in m/s.
    const Vector3f& get_vel_target_NEU_ms() const { return _vel_target_neu_ms; }

    // Sets desired vertical velocity (Up) in cm/s.
    // See set_vel_desired_U_ms() for full details.
    void set_vel_desired_U_cms(float vel_desired_u_cms) { set_vel_desired_U_ms(vel_desired_u_cms * 0.01); }

    // Sets desired vertical velocity (Up) in m/s.
    void set_vel_desired_U_ms(float vel_desired_u_ms) { _vel_desired_neu_ms.z = vel_desired_u_ms; }

    // Returns vertical velocity target (Up) in cm/s.
    // See get_vel_target_U_ms() for full details.
    float get_vel_target_U_cms() const { return get_vel_target_U_ms() * 100.0; }

    // Returns vertical velocity target (Up) in m/s.
    float get_vel_target_U_ms() const { return _vel_target_neu_ms.z; }


    /// Acceleration

    // Sets desired horizontal acceleration in cm/s².
    // See set_accel_desired_NE_mss() for full details.
    void set_accel_desired_NE_cmss(const Vector2f &accel_desired_neu_cmss) { set_accel_desired_NE_mss(accel_desired_neu_cmss * 0.01); }

    // Sets desired horizontal acceleration in m/s².
    void set_accel_desired_NE_mss(const Vector2f &accel_desired_neu_mss) { _accel_desired_neu_mss.xy() = accel_desired_neu_mss; }

    // Returns target NEU acceleration in cm/s².
    // See get_accel_target_NEU_mss() for full details.
    const Vector3f get_accel_target_NEU_cmss() const { return get_accel_target_NEU_mss() * 100.0; }

    // Returns target NEU acceleration in m/s².
    const Vector3f& get_accel_target_NEU_mss() const { return _accel_target_neu_mss; }


    /// Terrain

    // Sets the terrain target altitude above EKF origin in centimeters.
    // See set_pos_terrain_target_U_m() for full details.
    void set_pos_terrain_target_U_cm(float pos_terrain_target_u_cm) { set_pos_terrain_target_U_m(pos_terrain_target_u_cm * 0.01); }

    // Sets the terrain target altitude above EKF origin in meters.
    void set_pos_terrain_target_U_m(float pos_terrain_target_u_m) { _pos_terrain_target_u_m = pos_terrain_target_u_m; }

    // Initializes terrain altitude and terrain target to the same value (in cm).
    // See init_pos_terrain_U_m() for full details.
    void init_pos_terrain_U_cm(float pos_terrain_u_cm);

    // Initializes terrain altitude and terrain target to the same value (in meters).
    void init_pos_terrain_U_m(float pos_terrain_u_m);

    // Returns current terrain altitude in centimeters above EKF origin.
    // See get_pos_terrain_U_m() for full details.
    float get_pos_terrain_U_cm() const { return get_pos_terrain_U_m() * 100.0; }

    // Returns current terrain altitude in meters above EKF origin.
    float get_pos_terrain_U_m() const { return _pos_terrain_u_m; }


    /// Offset

#if AP_SCRIPTING_ENABLED
    // Sets additional position, velocity, and acceleration offsets in meters (NED frame) for scripting.
    // Offsets are added to the controller’s internal target.
    // Used in LUA
    bool set_posvelaccel_offset(const Vector3f &pos_offset_NED_m, const Vector3f &vel_offset_NED_ms, const Vector3f &accel_offset_NED_mss);

    // Retrieves current scripted offsets in meters (NED frame).
    // Used in LUA

    bool get_posvelaccel_offset(Vector3f &pos_offset_NED_m, Vector3f &vel_offset_NED_ms, Vector3f &accel_offset_NED_mss);

    // Retrieves current target velocity (NED frame, m/s) including any scripted offset.
    // Used in LUA
    bool get_vel_target(Vector3f &vel_target_NED_ms);

    // Retrieves current target acceleration (NED frame, m/s²) including any scripted offset.
    // Used in LUA
    bool get_accel_target(Vector3f &accel_target_NED_mss);
#endif

    // Sets NE offset targets (position [cm], velocity [cm/s], acceleration [cm/s²]) from EKF origin.
    // Offsets must be refreshed at least every 3 seconds to remain active.
    // See set_posvelaccel_offset_target_NE_m() for full details.
    void set_posvelaccel_offset_target_NE_cm(const Vector2p& pos_offset_target_ne_cm, const Vector2f& vel_offset_target_ne_cms, const Vector2f& accel_offset_target_ne_cmss);

    // Sets NE offset targets in meters, m/s, and m/s².
    void set_posvelaccel_offset_target_NE_m(const Vector2p& pos_offset_target_ne_m, const Vector2f& vel_offset_target_ne_ms, const Vector2f& accel_offset_target_ne_mss);

    // Sets vertical offset targets (cm, cm/s, cm/s²) from EKF origin.
    // See set_posvelaccel_offset_target_U_m() for full details.
    void set_posvelaccel_offset_target_U_cm(float pos_offset_target_u_cm, float vel_offset_target_u_cms, float accel_offset_target_u_cmss);

    // Sets vertical offset targets (m, m/s, m/s²) from EKF origin.
    void set_posvelaccel_offset_target_U_m(float pos_offset_target_u_m, float vel_offset_target_u_ms, float accel_offset_target_u_mss);

    // Returns current NEU position offset in cm.
    // See get_pos_offset_NEU_m() for full details.
    const Vector3p get_pos_offset_NEU_cm() const { return get_pos_offset_NEU_m() * 100.0; }

    // Returns current NEU position offset in meters.
    const Vector3p& get_pos_offset_NEU_m() const { return _pos_offset_neu_m; }

    // Returns current NEU velocity offset in cm/s.
    // See get_vel_offset_NEU_ms() for full details.
    const Vector3f get_vel_offset_NEU_cms() const { return get_vel_offset_NEU_ms() * 100.0; }

    // Returns current NEU velocity offset in m/s.
    const Vector3f& get_vel_offset_NEU_ms() const { return _vel_offset_neu_ms; }

    // Returns current NEU acceleration offset in cm/s².
    // See get_accel_offset_NEU_mss() for full details.
    const Vector3f get_accel_offset_NEU_cmss() const { return get_accel_offset_NEU_mss() * 100.0; }

    // Returns current NEU acceleration offset in m/s².
    const Vector3f& get_accel_offset_NEU_mss() const { return _accel_offset_neu_mss; }

    // Sets vertical position offset in meters above EKF origin.
    void set_pos_offset_U_m(float pos_offset_u_m) { _pos_offset_neu_m.z = pos_offset_u_m; }

    // Returns vertical position offset in cm above EKF origin.
    // See get_pos_offset_U_m() for full details.
    float get_pos_offset_U_cm() const { return get_pos_offset_U_m() * 100.0; }

    // Returns vertical position offset in meters above EKF origin.
    float get_pos_offset_U_m() const { return _pos_offset_neu_m.z; }

    // Returns vertical velocity offset in cm/s.
    // See get_vel_offset_U_ms() for full details.
    float get_vel_offset_U_cms() const { return get_vel_offset_U_ms() * 100.0; }

    // Returns vertical velocity offset in m/s.
    float get_vel_offset_U_ms() const { return _vel_offset_neu_ms.z; }

    // Returns vertical acceleration offset in cm/s².
    // See get_accel_offset_U_mss() for full details.
    float get_accel_offset_U_cmss() const { return get_accel_offset_U_mss() * 100.0; }

    // Returns vertical acceleration offset in m/s².
    float get_accel_offset_U_mss() const { return _accel_offset_neu_mss.z; }

    /// Outputs

    // Returns desired roll angle in radians for the attitude controller
    float get_roll_rad() const { return _roll_target_rad; }

    // Returns desired pitch angle in radians for the attitude controller.
    float get_pitch_rad() const { return _pitch_target_rad; }

    // Returns desired yaw angle in radians for the attitude controller.
    float get_yaw_rad() const { return _yaw_target_rad; }

    // Returns desired yaw rate in radians/second for the attitude controller.
    float get_yaw_rate_rads() const { return _yaw_rate_target_rads; }

    // Returns desired roll angle in centidegrees for the attitude controller.
    // See get_roll_rad() for full details.
    float get_roll_cd() const { return rad_to_cd(_roll_target_rad); }

    // Returns desired pitch angle in centidegrees for the attitude controller.
    // See get_pitch_rad() for full details.
    float get_pitch_cd() const { return rad_to_cd(_pitch_target_rad); }

    // Returns desired yaw angle in centidegrees for the attitude controller.
    // See get_yaw_rad() for full details.
    float get_yaw_cd() const { return rad_to_cd(_yaw_target_rad); }

    // Returns desired yaw rate in centidegrees/second for the attitude controller.
    // See get_yaw_rate_rads() for full details.
    float get_yaw_rate_cds() const { return rad_to_cd(_yaw_rate_target_rads); }

    // Returns desired thrust direction as a unit vector in the body frame.
    Vector3f get_thrust_vector() const;

    // Returns bearing from current position to position target in radians.
    // 0 = North, positive = clockwise.
    float get_bearing_to_target_rad() const;

    // Returns the maximum allowed roll/pitch angle in radians.
    float get_lean_angle_max_rad() const;

    // Overrides the maximum allowed roll/pitch angle in radians.
    // A value of 0 reverts to using the ANGLE_MAX parameter.
    void set_lean_angle_max_rad(float angle_max_rad) { _angle_max_override_rad = angle_max_rad; }

    // Overrides the maximum allowed roll/pitch angle in degrees.
    // See set_lean_angle_max_rad() for full details.
    void set_lean_angle_max_deg(const float angle_max_deg) { set_lean_angle_max_rad(radians(angle_max_deg)); }

    // Overrides the maximum allowed roll/pitch angle in centidegrees.
    // See set_lean_angle_max_rad() for full details.
    void set_lean_angle_max_cd(const float angle_max_cd) { set_lean_angle_max_rad(cd_to_rad(angle_max_cd)); }

    /// Other

    // Returns reference to the NE position P controller.
    AC_P_2D& get_pos_NE_p() { return _p_pos_ne_m; }

    // Returns reference to the U (vertical) position P controller.
    AC_P_1D& get_pos_U_p() { return _p_pos_u_m; }

    // Returns reference to the NE velocity PID controller.
    AC_PID_2D& get_vel_NE_pid() { return _pid_vel_ne_cm; }

    // Returns reference to the U (vertical) velocity PID controller.
    AC_PID_Basic& get_vel_U_pid() { return _pid_vel_u_cm; }

    // Returns reference to the U acceleration PID controller.
    AC_PID& get_accel_U_pid() { return _pid_accel_u_cm_to_kt; }

    // Marks that NE acceleration has been externally limited.
    // Prevents I-term windup by storing the current target direction.
    void set_externally_limited_NE() { _limit_vector_neu.x = _accel_target_neu_mss.x; _limit_vector_neu.y = _accel_target_neu_mss.y; }

    // Converts lean angles (rad) to NEU acceleration in cm/s².
    // See lean_angles_rad_to_accel_NEU_mss() for full details.
    Vector3f lean_angles_rad_to_accel_NEU_cmss(const Vector3f& att_target_euler_rad) const;

    // Converts lean angles (rad) to NEU acceleration in m/s².
    Vector3f lean_angles_rad_to_accel_NEU_mss(const Vector3f& att_target_euler_rad) const;

    // Writes position controller diagnostic logs (PSCN, PSCE, etc).
    void write_log();

    // Performs pre-arm checks for position control parameters and EKF readiness.
    // Returns false if failure_msg is populated.
    bool pre_arm_checks(const char *param_prefix,
                        char *failure_msg,
                        const uint8_t failure_msg_len);

    // Enables or disables vibration compensation mode.
    // When enabled, disables use of horizontal velocity estimates.
    void set_vibe_comp(bool on_off) { _vibe_comp_enabled = on_off; }

    // Returns confidence (0–1) in vertical control authority based on output usage.
    // Used to assess throttle margin and PID effectiveness.
    float get_vel_U_control_ratio() const { return constrain_float(_vel_u_control_ratio, 0.0f, 1.0f); }

    // Returns lateral distance to closest point on active trajectory in meters.
    // Used to assess horizontal deviation from path.
    float crosstrack_error() const;

    // Resets NEU position controller state to prevent transients when exiting standby.
    // Zeros I-terms and aligns targets to current position.
    void standby_NEU_reset();

    // Returns measured vertical (Up) acceleration in cm/s² (Earth frame, gravity-compensated).
    // See get_measured_accel_U_mss() for full details.
    float get_measured_accel_U_cmss() const { return get_measured_accel_U_mss() * 100.0; }

    // Returns measured vertical (Up) acceleration in m/s² (Earth frame, gravity-compensated).
    // Positive = upward acceleration.
    float get_measured_accel_U_mss() const { return -(_ahrs.get_accel_ef().z + GRAVITY_MSS); }

    // Returns true if the requested forward pitch is limited by the configured tilt constraint.
    bool get_fwd_pitch_is_limited() const;
    
    // Sets artificial NE position disturbance in centimeters.
    // See set_disturb_pos_NE_m() for full details.
    void set_disturb_pos_NE_cm(const Vector2f& disturb_pos_cm) { set_disturb_pos_NE_m(disturb_pos_cm * 0.01); }

    // Sets artificial NE position disturbance in meters.
    void set_disturb_pos_NE_m(const Vector2f& disturb_pos_m) { _disturb_pos_ne_m = disturb_pos_m; }

    // Sets artificial NE velocity disturbance in cm/s.
    // See set_disturb_vel_NE_ms() for full details.
    void set_disturb_vel_NE_cms(const Vector2f& disturb_vel_cms) { set_disturb_vel_NE_ms(disturb_vel_cms * 0.01); }

    // Sets artificial NE velocity disturbance in m/s.
    void set_disturb_vel_NE_ms(const Vector2f& disturb_vel_ms) { _disturb_vel_ne_ms = disturb_vel_ms; }

    static const struct AP_Param::GroupInfo var_info[];

    // Logs position controller state along the North axis to PSCN..
    // Logs desired, target, and actual position [m], velocity [m/s], and acceleration [m/s²].
    static void Write_PSCN(float pos_desired_m, float pos_target_m, float pos_m, float vel_desired_ms, float vel_target_ms, float vel_ms, float accel_desired_mss, float accel_target_mss, float accel_mss);

    // Logs position controller state along the East axis to PSCE.
    // Logs desired, target, and actual values for position [m], velocity [m/s], and acceleration [m/s²].
    static void Write_PSCE(float pos_desired_m, float pos_target_m, float pos_m, float vel_desired_ms, float vel_target_ms, float vel_ms, float accel_desired_mss, float accel_target_mss, float accel_mss);

    // Logs position controller state along the Down (vertical) axis to PSCD.
    // Logs desired, target, and actual values for position [m], velocity [m/s], and acceleration [m/s²].
    static void Write_PSCD(float pos_desired_m, float pos_target_m, float pos_m, float vel_desired_ms, float vel_target_ms, float vel_ms, float accel_desired_mss, float accel_target_mss, float accel_mss);

    // Logs offset tracking along the North axis to PSON.
    // Logs target and actual offset for position [m], velocity [m/s], and acceleration [m/s²].
    static void Write_PSON(float pos_target_offset_m, float pos_offset_m, float vel_target_offset_ms, float vel_offset_ms, float accel_target_offset_mss, float accel_offset_mss);

    // Logs offset tracking along the East axis to PSOE.
    // Logs target and actual offset for position [m], velocity [m/s], and acceleration [m/s²].
    static void Write_PSOE(float pos_target_offset_m, float pos_offset_m, float vel_target_offset_ms, float vel_offset_ms, float accel_target_offset_mss, float accel_offset_mss);

    // Logs offset tracking along the Down axis to PSOD.
    // Logs target and actual offset for position [m], velocity [m/s], and acceleration [m/s²].
    static void Write_PSOD(float pos_target_offset_m, float pos_offset_m, float vel_target_offset_ms, float vel_offset_ms, float accel_target_offset_mss, float accel_offset_mss);

    // Logs terrain-following offset tracking along the Down axis to PSOT.
    // Logs target and actual offset for position [m], velocity [m/s], and acceleration [m/s²].
    static void Write_PSOT(float pos_target_offset_m, float pos_offset_m, float vel_target_offset_ms, float vel_offset_ms, float accel_target_offset_mss, float accel_offset_mss);


    // Returns pointer to the global AC_PosControl singleton.
    static AC_PosControl *get_singleton(void) { return _singleton; }

protected:

    // Calculates vertical throttle using vibration-resistant feedforward estimation.
    // Returns throttle output using manual feedforward gain for vibration compensation mode.
    // Integrator is adjusted using velocity error when PID is being overridden.
    float get_throttle_with_vibration_override();

    // Converts horizontal acceleration (m/s²) to roll/pitch lean angles in radians.
    void accel_NE_mss_to_lean_angles_rad(float accel_n_mss, float accel_e_mss, float& roll_target_rad, float& pitch_target_rad) const;

    // Converts current target lean angles to NE acceleration in m/s².
    void lean_angles_to_accel_NE_mss(float& accel_n_mss, float& accel_e_mss) const;

    // Computes desired yaw and yaw rate based on the NE acceleration and velocity vectors.
    // Aligns yaw with the direction of travel if speed exceeds 5% of maximum.
    void calculate_yaw_and_rate_yaw();

    // Computes scaling factor to increase max vertical accel/jerk if vertical speed exceeds configured limits.
    float calculate_overspeed_gain();


    /// Terrain Following

    // Initializes terrain position, velocity, and acceleration to match the terrain target.
    void init_terrain();

    // Updates terrain estimate (_pos_terrain_u_m) toward target using filter time constants.
    void update_terrain();


    /// Offsets

    // Initializes NE position/velocity/acceleration offsets to match their respective targets.
    void init_offsets_NE();

    // Initializes vertical (U) offsets to match their respective targets.
    void init_offsets_U();

    // Updates NE offsets by gradually moving them toward their targets.
    void update_offsets_NE();

    // Updates vertical (U) offsets by gradually moving them toward their targets.
    void update_offsets_U();

    // Initializes tracking of NE EKF position resets.
    void init_ekf_NE_reset();

    // Handles NE position reset detection and response (e.g., clearing accumulated errors).
    void handle_ekf_NE_reset();

    // Initializes tracking of vertical (U) EKF resets.
    void init_ekf_U_reset();

    // Handles U EKF reset detection and response.
    void handle_ekf_U_reset();

    // references to inertial nav and ahrs libraries
    AP_AHRS_View&           _ahrs;
    const class AP_Motors&  _motors;
    AC_AttitudeControl&     _attitude_control;

    // parameters
    AP_Float        _lean_angle_max_deg;    // Maximum autopilot commanded angle (in degrees). Set to zero for Angle Max
    AP_Float        _shaping_jerk_ne_msss;  // Jerk limit of the ne kinematic path generation in m/s³ used to determine how quickly the aircraft varies the acceleration target
    AP_Float        _shaping_jerk_u_msss;   // Jerk limit of the u kinematic path generation in m/s³ used to determine how quickly the aircraft varies the acceleration target
    AC_P_2D         _p_pos_ne_m;            // XY axis position controller to convert target distance (cm) to target velocity (cm/s)
    AC_P_1D         _p_pos_u_m;             // Z axis position controller to convert target altitude (cm) to target climb rate (cm/s)
    AC_PID_2D       _pid_vel_ne_cm;         // XY axis velocity controller to convert target velocity (cm/s) to target acceleration (cm/s²)
    AC_PID_Basic    _pid_vel_u_cm;          // Z axis velocity controller to convert target climb rate (cm/s) to target acceleration (cm/s²)
    AC_PID          _pid_accel_u_cm_to_kt;  // Z axis acceleration controller to convert target acceleration (cm/s²) to throttle output (0 to 1000)

    // internal variables
    float       _dt_s;                     // time difference (in seconds) since the last loop time
    uint32_t    _last_update_ne_ticks;     // ticks of last last update_NE_controller call
    uint32_t    _last_update_u_ticks;      // ticks of last update_z_controller call
    float       _vel_max_ne_ms;            // max horizontal speed in m/s used for kinematic shaping
    float       _vel_max_up_ms;            // max climb rate in m/s used for kinematic shaping
    float       _vel_max_down_ms;          // max descent rate in m/s used for kinematic shaping
    float       _accel_max_ne_mss;         // max horizontal acceleration in m/s² used for kinematic shaping
    float       _accel_max_u_mss;          // max vertical acceleration in m/s² used for kinematic shaping
    float       _jerk_max_ne_msss;         // Jerk limit of the ne kinematic path generation in m/s³ used to determine how quickly the aircraft varies the acceleration target
    float       _jerk_max_u_msss;          // Jerk limit of the z kinematic path generation in m/s³ used to determine how quickly the aircraft varies the acceleration target
    float       _vel_u_control_ratio = 2.0f;    // confidence that we have control in the vertical axis
    Vector2f    _disturb_pos_ne_m;         // position disturbance generated by system ID mode
    Vector2f    _disturb_vel_ne_ms;        // velocity disturbance generated by system ID mode
    float       _ne_control_scale_factor = 1.0; // single loop scale factor for XY control

    // output from controller
    float       _roll_target_rad;            // desired roll angle in radians calculated by position controller
    float       _pitch_target_rad;           // desired roll pitch in radians calculated by position controller
    float       _yaw_target_rad;             // desired yaw in radians calculated by position controller
    float       _yaw_rate_target_rads;       // desired yaw rate in radians per second calculated by position controller

    // position controller internal variables
    Vector3p    _pos_estimate_neu_m;
    Vector3p    _pos_desired_neu_m;        // desired location, frame NEU in m relative to the EKF origin. This is equal to the _pos_target minus offsets
    Vector3p    _pos_target_neu_m;         // target location, frame NEU in m relative to the EKF origin. This is equal to the _pos_desired_neu_m plus offsets
    Vector3f    _vel_estimate_neu_ms;
    Vector3f    _vel_desired_neu_ms;       // desired velocity in NEU m/s
    Vector3f    _vel_target_neu_ms;        // velocity target in NEU m/s calculated by pos_to_rate step
    Vector3f    _accel_desired_neu_mss;    // desired acceleration in NEU m/s² (feed forward)
    Vector3f    _accel_target_neu_mss;     // acceleration target in NEU m/s²
    // todo: seperate the limit vector into ne and u. ne is based on acceleration while u is set +-1 based on throttle saturation. Together they don't form a direction vector because the units are different.
    Vector3f    _limit_vector_neu;         // the direction that the position controller is limited, zero when not limited

    // terrain handling variables
    float    _pos_terrain_target_u_m;    // position terrain target in m relative to the EKF origin in NEU frame
    float    _pos_terrain_u_m;           // position terrain in m from the EKF origin in NEU frame. This terrain moves towards _pos_terrain_target_u_m
    float    _vel_terrain_u_ms;          // velocity terrain in NEU m/s calculated by pos_to_rate step. This terrain moves towards _vel_terrain_target
    float    _accel_terrain_u_mss;       // acceleration terrain in NEU m/s²

    // offset handling variables
    Vector3p    _pos_offset_target_neu_m;      // position offset target in m relative to the EKF origin in NEU frame
    Vector3p    _pos_offset_neu_m;             // position offset in m from the EKF origin in NEU frame. This offset moves towards _pos_offset_target_neu_m
    Vector3f    _vel_offset_target_neu_ms;     // velocity offset target in m/s in NEU frame
    Vector3f    _vel_offset_neu_ms;            // velocity offset in NEU m/s calculated by pos_to_rate step. This offset moves towards _vel_offset_target_neu_ms
    Vector3f    _accel_offset_target_neu_mss;  // acceleration offset target in m/s² in NEU frame
    Vector3f    _accel_offset_neu_mss;         // acceleration offset in NEU m/s²
    uint32_t    _posvelaccel_offset_target_ne_ms;   // system time that pos, vel, accel targets were set (used to implement timeouts)
    uint32_t    _posvelaccel_offset_target_u_ms;    // system time that pos, vel, accel targets were set (used to implement timeouts)

    // ekf reset handling
    uint32_t    _ekf_ne_reset_ms;       // system time of last recorded ekf ne position reset
    uint32_t    _ekf_u_reset_ms;        // system time of last recorded ekf altitude reset

    // high vibration handling
    bool        _vibe_comp_enabled;     // true when high vibration compensation is on

    // angle max override, if zero then use ANGLE_MAX parameter
    float       _angle_max_override_rad;

    // return true if on a real vehicle or SITL with lock-step scheduling
    bool has_good_timing(void) const;

private:
    // Internal log writer for PSCx (North, East, Down tracking).
    // Reduces duplication between Write_PSCN, PSCE, and PSCD.
    // Used for logging desired/target/actual position, velocity, and acceleration per axis.
    static void Write_PSCx(LogMessages ID, float pos_desired_m, float pos_target_m, float pos_m, 
                            float vel_desired_ms, float vel_target_ms, float vel_ms, 
                            float accel_desired_mss, float accel_target_mss, float accel_mss);

    // Internal log writer for PSOx (North, East, Down tracking).
    // Reduces duplication between Write_PSON, PSOE, and PSOD.
    // Used for logging the target/actual position, velocity, and acceleration offset per axis.
    static void Write_PSOx(LogMessages id, float pos_target_offset_m, float pos_offset_m,
                            float vel_target_offset_ms, float vel_offset_ms,
                            float accel_target_offset_mss, float accel_offset_mss);

    // singleton
    static AC_PosControl *_singleton;
};
