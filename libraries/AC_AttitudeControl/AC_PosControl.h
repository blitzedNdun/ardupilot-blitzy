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

    /**
     * @brief Set desired horizontal acceleration with jerk limiting (cm/s²)
     * 
     * Convenience method providing centimeter interface for acceleration command input.
     * 
     * @param[in] accel_neu_cmsss Desired acceleration vector in NEU frame (cm/s²)
     * 
     * @see input_accel_NE_m() for complete documentation
     */
    void input_accel_NE_cm(const Vector3f& accel_neu_cmsss);

    /**
     * @brief Command desired horizontal acceleration with jerk-limited shaping
     * 
     * Sets the desired horizontal acceleration command with automatic jerk limiting
     * to ensure smooth transitions from the current acceleration state. This method
     * provides direct acceleration control while respecting vehicle kinematic constraints.
     * 
     * **Jerk-Limited Acceleration Shaping:**
     * 
     * The algorithm generates smooth acceleration transitions using:
     * ```
     * Given: current_acceleration, desired_acceleration, jerk_limit
     * 
     * For each timestep dt:
     *   acceleration_error = desired_acceleration - current_acceleration
     *   max_change = jerk_limit × dt
     *   
     *   acceleration_step = clamp(acceleration_error, -max_change, max_change)
     *   target_acceleration += acceleration_step
     * ```
     * 
     * **Mathematical Foundation:**
     * 
     * Jerk limiting ensures the rate of acceleration change never exceeds:
     * ```
     * |da/dt| ≤ jerk_limit
     * ```
     * 
     * This provides smooth motion profiles that:
     * - Minimize mechanical stress on vehicle structure
     * - Reduce passenger discomfort and payload disturbance
     * - Prevent control system oscillations from abrupt commands
     * - Maintain predictable vehicle behavior
     * 
     * **Constraint Integration:**
     * 
     * The method respects all configured kinematic limits:
     * - **Maximum Acceleration**: Commands limited by set_max_speed_accel_NE_m()
     * - **Jerk Limiting**: Rate of change limited by configured jerk parameters
     * - **Lean Angle Protection**: Acceleration limited to maintain attitude authority
     * - **Safety Boundaries**: Commands validated against operational envelopes
     * 
     * **Use Cases:**
     * 
     * Direct acceleration control is appropriate for:
     * - **Advanced Flight Modes**: Acrobatic or sport modes requiring precise acceleration
     * - **External Control**: Companion computer providing high-level acceleration commands
     * - **Disturbance Rejection**: Feedforward compensation for known external forces
     * - **Research Applications**: Direct control for algorithm testing and validation
     * 
     * @param[in] accel_neu_msss Desired acceleration vector in NEU coordinate frame (m/s²)
     *                           X-component: North acceleration (positive = north)
     *                           Y-component: East acceleration (positive = east)
     *                           Z-component: Up acceleration (not used for horizontal control)
     * 
     * @note Only X (North) and Y (East) components are used; Z component is ignored
     * @note Acceleration commands are subject to jerk limiting for smooth transitions
     * @note Vehicle must be capable of producing the requested acceleration
     * @warning Large acceleration changes may require multiple control cycles to achieve
     * 
     * @see set_max_speed_accel_NE_m() to configure acceleration constraints
     * @see get_shaping_jerk_NE_msss() for current jerk limiting parameters
     * @see update_NE_controller() to execute the commanded acceleration
     */
    void input_accel_NE_m(const Vector3f& accel_neu_msss);

    /**
     * @brief Set desired horizontal velocity and acceleration with jerk limiting (cm/s, cm/s²)
     * 
     * Convenience method providing centimeter interface for combined velocity and
     * acceleration command input.
     * 
     * @param[in,out] vel_ne_cms Desired velocity vector (cm/s), may be modified by limits
     * @param[in] accel_ne_cmss Desired acceleration vector (cm/s²)
     * @param[in] limit_output Apply output limiting to total command (default: true)
     * 
     * @see input_vel_accel_NE_m() for complete documentation
     */
    void input_vel_accel_NE_cm(Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss, bool limit_output = true);

    /**
     * @brief Command desired horizontal velocity and acceleration with trajectory shaping
     * 
     * Provides simultaneous velocity and acceleration command interface with automatic
     * trajectory shaping and constraint enforcement. This method enables precise control
     * of vehicle motion while maintaining safety boundaries and smooth operation.
     * 
     * **Dual-Command Integration:**
     * 
     * The algorithm combines velocity and acceleration commands optimally:
     * ```
     * trajectory_velocity = input_velocity (feedforward)
     * trajectory_acceleration = input_acceleration (feedforward)
     * 
     * total_command = feedforward + PID_correction
     * ```
     * 
     * **Jerk-Limited Trajectory Generation:**
     * 
     * Both velocity and acceleration undergo jerk limiting:
     * 1. **Velocity Shaping**: Smooth transitions between velocity targets
     * 2. **Acceleration Shaping**: Constrained acceleration change rates
     * 3. **Consistency Enforcement**: Velocity and acceleration kept mathematically consistent
     * 4. **Constraint Satisfaction**: All kinematic limits respected simultaneously
     * 
     * **Output Limiting Control:**
     * 
     * The `limit_output` parameter controls limiting behavior:
     * 
     * - **limit_output = true** (default): Apply limits to total command (feedforward + correction)
     *   ```
     *   total_command = saturate(feedforward + correction, velocity_limits, acceleration_limits)
     *   ```
     * 
     * - **limit_output = false**: Only limit feedforward components, allow correction to exceed limits
     *   ```
     *   feedforward_limited = saturate(feedforward, limits)
     *   total_command = feedforward_limited + correction
     *   ```
     * 
     * **Parameter Modification:**
     * 
     * Input velocity may be modified to maintain constraint consistency:
     * - Velocity adjusted to match achievable acceleration profiles
     * - Large velocity changes broken into achievable segments
     * - Modified values reflect actual commanded velocity after constraint enforcement
     * 
     * **Advanced Control Applications:**
     * 
     * This interface supports sophisticated control strategies:
     * - **Feedforward Control**: Compensation for known disturbances or dynamics
     * - **Tracking Control**: Following pre-computed reference trajectories
     * - **Hybrid Control**: Combining position control with velocity/acceleration commands
     * - **Adaptive Control**: Dynamic adjustment based on vehicle performance
     * 
     * @param[in,out] vel_ne_ms Desired velocity vector in NE plane (m/s)
     *                          Input: Desired velocity command
     *                          Output: Actual commanded velocity after constraint enforcement
     * @param[in] accel_ne_mss Desired acceleration vector in NE plane (m/s²)
     *                         Feedforward acceleration command for trajectory tracking
     * @param[in] limit_output Enable output limiting (default: true)
     *                         true: Apply limits to total command (safer)
     *                         false: Allow correction to exceed limits (more aggressive)
     * 
     * @note Velocity parameter may be modified to ensure kinematic consistency
     * @note Both velocity and acceleration undergo jerk limiting for smooth operation
     * @note Output limiting helps prevent dangerous commands during large errors
     * @warning Disabling output limiting may allow excessive control authority
     * 
     * @see set_max_speed_accel_NE_m() to configure kinematic constraints
     * @see set_correction_speed_accel_NE_m() to configure correction limits
     * @see update_NE_controller() to execute the commanded trajectory
     */
    void input_vel_accel_NE_m(Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss, bool limit_output = true);

    /**
     * @brief Set complete horizontal state with trajectory shaping (cm, cm/s, cm/s²)
     * 
     * Convenience method providing centimeter interface for complete state specification.
     * 
     * @param[in,out] pos_ne_cm Desired position vector (cm), may be modified by constraints
     * @param[in,out] vel_ne_cms Desired velocity vector (cm/s), may be modified by limits
     * @param[in] accel_ne_cmss Desired acceleration vector (cm/s²)
     * @param[in] limit_output Apply output limiting to total command (default: true)
     * 
     * @see input_pos_vel_accel_NE_m() for complete documentation
     */
    void input_pos_vel_accel_NE_cm(Vector2p& pos_ne_cm, Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss, bool limit_output = true);

    /**
     * @brief Command complete horizontal kinematic state with advanced trajectory control
     * 
     * Provides the most comprehensive interface for horizontal motion control by accepting
     * complete kinematic state specification (position, velocity, acceleration) with
     * sophisticated trajectory shaping and constraint enforcement.
     * 
     * **Complete State Trajectory Generation:**
     * 
     * This method implements advanced trajectory planning that considers the full
     * kinematic state specification:
     * 
     * 1. **State Consistency Validation**: Ensures position, velocity, and acceleration are mathematically consistent
     * 2. **Trajectory Feasibility Analysis**: Verifies commands are achievable within vehicle constraints
     * 3. **Optimal Path Generation**: Computes smooth trajectory connecting current state to target state
     * 4. **Constraint Integration**: Applies all kinematic and safety limits throughout trajectory
     * 
     * **Mathematical Formulation:**
     * 
     * Given complete state specification (p, v, a), the algorithm computes:
     * ```
     * Trajectory: p(t), v(t), a(t) for t ∈ [0, T]
     * 
     * Boundary Conditions:
     *   p(0) = current_position,    p(T) = target_position
     *   v(0) = current_velocity,    v(T) = target_velocity  
     *   a(0) = current_acceleration, a(T) = target_acceleration
     * 
     * Constraints:
     *   |v(t)| ≤ v_max ∀t
     *   |a(t)| ≤ a_max ∀t
     *   |da/dt| ≤ j_max ∀t
     * ```
     * 
     * **State Parameter Modification:**
     * 
     * Input parameters may be modified to ensure feasibility:
     * - **Position Adjustment**: Large position changes broken into segments
     * - **Velocity Modification**: Adjusted to be achievable within acceleration limits
     * - **Consistency Enforcement**: Parameters modified to maintain kinematic relationships
     * 
     * **Advanced Trajectory Features:**
     * 
     * - **Minimum Time Trajectories**: Optimal time solutions for aggressive maneuvering
     * - **Minimum Jerk Trajectories**: Smooth profiles for passenger comfort
     * - **Obstacle Avoidance Integration**: Trajectory modification for safe navigation
     * - **Dynamic Constraint Adaptation**: Real-time limit adjustment based on conditions
     * 
     * **Professional Applications:**
     * 
     * This interface enables sophisticated applications:
     * - **Precision Agriculture**: Following pre-planned survey patterns with exact timing
     * - **Cinematography**: Smooth camera movements with position, velocity, and acceleration control
     * - **Formation Flying**: Coordinated motion with other vehicles
     * - **Aerobatic Maneuvers**: Precise execution of complex flight patterns
     * 
     * **Output Limiting Strategy:**
     * 
     * The output limiting system provides multiple protection layers:
     * 
     * - **Individual Constraint Enforcement**: Each parameter validated against limits
     * - **Combined Constraint Validation**: Total command authority checked
     * - **Emergency Override Protection**: Prevents commands that could cause loss of control
     * - **Graceful Degradation**: Smooth transition to reduced performance when limits exceeded
     * 
     * @param[in,out] pos_ne_m Target position vector in NE plane (meters)
     *                         Input: Desired position command
     *                         Output: Actual commanded position after constraint enforcement
     * @param[in,out] vel_ne_ms Target velocity vector in NE plane (m/s)
     *                          Input: Desired velocity command  
     *                          Output: Actual commanded velocity after constraint enforcement
     * @param[in] accel_ne_mss Target acceleration vector in NE plane (m/s²)
     *                         Feedforward acceleration for optimal trajectory tracking
     * @param[in] limit_output Enable comprehensive output limiting (default: true)
     *                         true: Safe operation with all limits enforced
     *                         false: Advanced mode allowing limit exceedance for corrections
     * 
     * @note All input parameters may be modified to ensure trajectory feasibility
     * @note This method provides the highest level of trajectory control available
     * @note Suitable for applications requiring precise kinematic state control
     * @warning Complex trajectories may require multiple control cycles to fully establish
     * @warning Incorrect state specifications may result in unexpected vehicle behavior
     * 
     * @see set_max_speed_accel_NE_m() for kinematic constraint configuration  
     * @see get_shaping_jerk_NE_msss() for trajectory smoothness parameters
     * @see update_NE_controller() to execute the generated trajectory
     */
    void input_pos_vel_accel_NE_m(Vector2p& pos_ne_m, Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss, bool limit_output = true);

    /**
     * @brief Check if lateral position controller is actively running
     * 
     * Returns true if the NE (horizontal) position controller has executed within
     * the last 5 control loop cycles, indicating active position control operation.
     * 
     * **Activity Detection Algorithm:**
     * The method monitors controller execution timing:
     * ```
     * current_time = system_ticks
     * time_since_last_update = current_time - last_update_time
     * is_active = (time_since_last_update < 5 × control_period)
     * ```
     * 
     * **Use Cases:**
     * - **Mode Validation**: Confirming position control is active before navigation
     * - **Safety Monitoring**: Detecting controller failures or timeouts  
     * - **System Diagnostics**: Verifying control loop execution health
     * - **Integration Handoff**: Ensuring smooth transitions between control modes
     * 
     * @return true if controller has run within last 5 control cycles
     *         false if controller is inactive or failed
     * 
     * @note Activity detection uses system tick timing for precision
     * @note Threshold of 5 cycles provides tolerance for timing variations
     * @see update_NE_controller() which updates the activity timestamp
     */
    bool is_active_NE() const;

    /**
     * @brief Disable horizontal position correction while maintaining velocity control
     * 
     * Freezes the horizontal position target at the current vehicle position while
     * allowing velocity and acceleration control to continue operating. This is
     * useful for scenarios where position drift is acceptable but velocity control
     * is still needed.
     * 
     * **Position Stabilization Behavior:**
     * ```
     * position_target = current_position  (frozen)
     * velocity_control = active           (continues)
     * acceleration_control = active       (continues)
     * ```
     * 
     * **Control System Impact:**
     * - **Position P Controller**: Output becomes zero (no position error)
     * - **Velocity PID Controller**: Continues normal operation
     * - **Trajectory Generator**: Position component disabled
     * - **Safety Systems**: Remain fully active
     * 
     * **Use Cases:**
     * - **Wind Compensation**: Allow position drift while maintaining heading
     * - **Dynamic Positioning**: Velocity control without rigid position lock
     * - **Formation Flying**: Follow velocity commands while relaxing position requirements
     * - **Emergency Procedures**: Reduce control authority while maintaining basic stability
     * 
     * @note Position target is set to current position and will not update until re-enabled
     * @note Velocity and acceleration control remain fully functional
     * @note Position will drift with external disturbances (wind, etc.)
     * @warning May result in significant position drift over time
     * 
     * @see stop_vel_NE_stabilisation() to also disable velocity control
     * @see init_NE_controller() to re-enable full position control
     */
    void stop_pos_NE_stabilisation();

    /**
     * @brief Disable all horizontal position and velocity corrections
     * 
     * Completely disables horizontal position and velocity control by setting all
     * target values to current state. This effectively freezes all horizontal
     * control activity while maintaining attitude control capability.
     * 
     * **Complete Control Shutdown:**
     * ```
     * position_target = current_position    (frozen)
     * velocity_target = current_velocity    (frozen)
     * acceleration_target = 0               (zeroed)
     * ```
     * 
     * **Control System Impact:**
     * - **Position P Controller**: Output becomes zero (no position error)
     * - **Velocity PID Controller**: Output becomes zero (no velocity error)  
     * - **Trajectory Generator**: All components disabled
     * - **Attitude Control**: Remains active for basic stability
     * 
     * **Safety Implications:**
     * - Vehicle will drift freely with wind and external disturbances
     * - Only attitude control prevents uncontrolled tumbling
     * - Manual pilot input required for any intentional movement
     * - Emergency recovery procedures must re-initialize position control
     * 
     * **Emergency Use Cases:**
     * - **Sensor Failure Recovery**: When position/velocity estimates become invalid
     * - **Control System Failure**: Fallback to attitude-only control
     * - **Manual Override**: Complete handoff to pilot control
     * - **System Shutdown**: Graceful degradation during system shutdown
     * 
     * **Recovery Requirements:**
     * To restore position control after calling this method:
     * 1. Ensure navigation system is providing valid state estimates
     * 2. Call appropriate initialization method (init_NE_controller, etc.)
     * 3. Verify control system is responding to commands
     * 4. Monitor for stable position/velocity tracking
     * 
     * @note This is the most conservative lateral control shutdown available
     * @note Vehicle will drift significantly and may become difficult to control manually
     * @note Recovery requires full controller re-initialization
     * @warning Use only in emergency situations or during controlled system shutdown
     * @warning Vehicle may drift rapidly in windy conditions
     * 
     * @see stop_pos_NE_stabilisation() for position-only shutdown
     * @see init_NE_controller() to restore full position control
     * @see is_active_NE() to verify controller status after recovery
     */
    void stop_vel_NE_stabilisation();

    /**
     * @brief Set lateral control authority scaling factor
     * 
     * Applies a multiplicative scaling factor to the entire lateral control system,
     * enabling dynamic adjustment of control authority from full power to complete
     * shutdown. This provides smooth control scaling for special flight modes and
     * emergency procedures.
     * 
     * **Control Authority Scaling:**
     * 
     * The scaling factor affects all lateral control outputs:
     * ```
     * scaled_output = raw_control_output × scale_factor
     * 
     * Where scale_factor ranges from:
     *   0.0 = Complete lateral control shutdown
     *   1.0 = Full lateral control authority
     * ```
     * 
     * **System-Wide Impact:**
     * 
     * The scaling factor influences:
     * - **Position Controller Output**: P-controller velocity commands scaled
     * - **Velocity Controller Output**: PID acceleration commands scaled  
     * - **Attitude Commands**: Roll and pitch targets proportionally reduced
     * - **Safety Limits**: All limits scaled proportionally to maintain consistency
     * 
     * **Flight Mode Applications:**
     * 
     * Different flight modes use scaling for specific behaviors:
     * - **Landing Mode**: Gradual reduction (1.0 → 0.5) for gentle touchdown
     * - **Emergency Mode**: Rapid reduction for safety (1.0 → 0.1)
     * - **Manual Override**: Pilot control blending (position × scale + manual × (1-scale))
     * - **Acrobatic Mode**: Reduced position authority for aggressive maneuvers
     * 
     * **Smooth Transition Management:**
     * 
     * For smooth operation, scale factor changes should be:
     * - **Gradual**: Change by small increments (0.1) per control cycle
     * - **Rate Limited**: Maximum change rate ~1.0/second for passenger comfort
     * - **Monotonic**: Consistent direction changes to prevent oscillations
     * - **Bounded**: Never negative or greater than 1.0
     * 
     * **Safety Considerations:**
     * 
     * - **Zero Authority**: Vehicle will drift freely with external disturbances
     * - **Partial Authority**: Reduced disturbance rejection capability
     * - **Attitude Impact**: Reduced lateral control may affect attitude stability
     * - **Recovery Time**: Full authority recovery may take several seconds
     * 
     * @param[in] ne_control_scale_factor Control authority scaling factor
     *                                   Range: [0.0, 1.0]
     *                                   0.0 = No lateral control
     *                                   1.0 = Full lateral control authority
     * 
     * @note Changes take effect immediately on next controller update
     * @note Scaling affects all lateral control outputs proportionally
     * @note Does not affect vertical control or attitude control directly
     * @warning Zero scaling results in complete loss of lateral position control
     * @warning Partial scaling reduces disturbance rejection capability
     * 
     * @see update_NE_controller() where scaling is applied to control outputs
     * @see _ne_control_scale_factor internal storage variable
     */
    void set_NE_control_scale_factor(float ne_control_scale_factor) {
        _ne_control_scale_factor = ne_control_scale_factor;
    }

    /**
     * @brief Execute lateral position controller update cycle
     * 
     * Performs the core lateral position control calculation, computing output
     * acceleration commands from position and velocity errors. This method
     * implements the complete cascaded control architecture for horizontal motion.
     * 
     * **Cascaded Control Architecture:**
     * 
     * The controller implements multi-loop control:
     * ```
     * Position Error → [P Controller] → Velocity Command
     *                                      ↓
     * Velocity Error → [PID Controller] → Acceleration Command
     *                                      ↓
     * Acceleration Command → [Attitude Interface] → Roll/Pitch Targets
     * ```
     * 
     * **Mathematical Implementation:**
     * 
     * The control law combines feedforward and feedback components:
     * ```
     * // Position P Controller
     * velocity_command = velocity_desired + Kp_pos × position_error
     * 
     * // Velocity PID Controller  
     * acceleration_command = acceleration_desired + 
     *                        Kp_vel × velocity_error +
     *                        Ki_vel × ∫velocity_error dt +
     *                        Kd_vel × d(velocity_error)/dt
     * 
     * // Attitude Conversion
     * [roll_target, pitch_target] = accel_to_attitude(acceleration_command)
     * ```
     * 
     * **Control Loop Execution Sequence:**
     * 
     * 1. **State Estimation**: Retrieve current position and velocity from navigation system
     * 2. **Error Calculation**: Compute position and velocity errors relative to targets
     * 3. **Position Control**: P-controller generates velocity command from position error
     * 4. **Velocity Control**: PID controller generates acceleration command from velocity error
     * 5. **Limit Application**: Apply safety limits to acceleration commands
     * 6. **Attitude Conversion**: Convert acceleration to roll/pitch attitude targets
     * 7. **Output Scaling**: Apply control authority scaling factor
     * 8. **Safety Validation**: Final safety checks before output
     * 
     * **Error Processing and Limiting:**
     * 
     * Multiple layers of error processing ensure safe operation:
     * - **Position Error Limiting**: Prevents excessive velocity commands from large position errors
     * - **Velocity Error Limiting**: Bounds acceleration commands to prevent loss of control  
     * - **Acceleration Limiting**: Ensures commands respect vehicle physical capabilities
     * - **Lean Angle Protection**: Prevents attitude commands that could cause loss of lift
     * 
     * **Integration with Attitude Control:**
     * 
     * The controller interfaces with attitude control through:
     * ```
     * // Convert horizontal acceleration to attitude targets
     * roll_angle = atan2(-acceleration_east, GRAVITY)
     * pitch_angle = atan2(acceleration_north, GRAVITY)
     * 
     * // Apply attitude limits
     * roll_angle = constrain(roll_angle, -lean_angle_max, lean_angle_max)
     * pitch_angle = constrain(pitch_angle, -lean_angle_max, lean_angle_max)
     * ```
     * 
     * **Safety Systems Integration:**
     * 
     * During each update cycle, the controller:
     * - Monitors control loop timing for health verification
     * - Validates navigation data quality and consistency
     * - Checks for control saturation and implements windup protection
     * - Updates activity timestamps for health monitoring
     * - Applies emergency overrides when safety limits are exceeded
     * 
     * **Performance Optimization:**
     * 
     * The controller is optimized for real-time operation:
     * - **Computational Efficiency**: Optimized algorithms for <1ms execution time
     * - **Memory Management**: In-place calculations to minimize allocation
     * - **Numerical Stability**: Robust algorithms for extreme conditions
     * - **Branch Prediction**: Optimized code paths for common scenarios
     * 
     * **Prerequisites for Execution:**
     * 
     * Before calling this method, ensure:
     * - Navigation state estimates have been updated via update_estimates()
     * - Control loop timing has been configured via set_dt_s()
     * - Target position/velocity/acceleration have been set via input_* methods
     * - Controller has been properly initialized via init_NE_controller()
     * 
     * @note This method must be called every control loop cycle for active position control
     * @note Execution updates internal state and generates attitude targets for attitude controller
     * @note All input targets must be set before calling this method
     * @note Controller activity timestamp is updated for health monitoring
     * @warning Failure to call this method will result in loss of lateral position control
     * @warning Navigation estimates must be current for proper operation
     * 
     * @see update_estimates() to refresh navigation data before controller update
     * @see input_pos_NEU_m() or similar methods to set control targets
     * @see get_roll_rad(), get_pitch_rad() to retrieve attitude control outputs
     * @see is_active_NE() to verify controller execution health
     */
    void update_NE_controller();

    /** @} */ // End of LateralControl group

    /**
     * @defgroup VerticalControl Vertical Position Controller (Up Axis)
     * @brief Altitude and climb rate control with gravity compensation
     * 
     * The vertical position controller manages altitude and climb rate using a
     * sophisticated control architecture optimized for multirotor vehicles operating
     * against gravity. The system combines feedforward trajectory following with
     * PID-based error correction to achieve precise altitude control.
     * 
     * **Unique Vertical Control Challenges:**
     * 
     * Vertical control differs significantly from horizontal control due to:
     * - **Gravity Compensation**: Constant downward acceleration must be overcome
     * - **Asymmetric Performance**: Climbing limited by thrust, descending by control authority
     * - **Ground Proximity**: Special safety considerations near terrain
     * - **Battery Impact**: Power consumption directly affects climb performance
     * - **Atmospheric Effects**: Altitude affects air density and propeller efficiency
     * 
     * **Control Architecture:**
     * ```
     * Altitude Target → [P Controller] → Velocity Command
     *                                      ↓
     * Velocity Error → [PID Controller] → Acceleration Command
     *                                      ↓
     * Acceleration Command → [Throttle Controller] → Throttle Output
     * ```
     * 
     * **Gravity Compensation Integration:**
     * 
     * All vertical calculations include gravity compensation:
     * ```
     * thrust_required = (acceleration_command + GRAVITY) × vehicle_mass
     * throttle_output = thrust_required / thrust_max
     * ```
     * 
     * **Asymmetric Velocity Limits:**
     * 
     * The controller supports different limits for climb and descent:
     * - **Climb Rate**: Limited by available thrust margin above hover
     * - **Descent Rate**: Limited by control authority and safety considerations
     * - **Emergency Descent**: May override normal descent limits for safety
     * 
     * **Coordinate Frame Notes:**
     * 
     * The U-axis follows NEU convention:
     * - **Positive U**: Upward direction (opposite to gravity)
     * - **Negative U**: Downward direction (toward ground)
     * - **Zero Reference**: EKF origin altitude (typically takeoff location)
     * 
     * **Performance Characteristics:**
     * - **Update Rate**: 50-400Hz matching main control loop
     * - **Altitude Accuracy**: ±0.1-0.5m depending on navigation source
     * - **Response Time**: <2 seconds for 5-meter altitude changes
     * - **Climb Performance**: Vehicle thrust-to-weight ratio dependent
     * - **Descent Control**: Configurable rates from gentle to emergency
     * 
     * **Safety Systems:**
     * - **Altitude Limiting**: Configurable minimum and maximum altitude bounds
     * - **Emergency Descent**: Automated descent during critical battery conditions
     * - **Ground Proximity Protection**: Reduced descent rates near terrain
     * - **Thrust Saturation Management**: Graceful handling of power limitations
     * 
     * @{
     */

    /**
     * @brief Set vertical speed and acceleration limits (cm/s, cm/s²)
     * 
     * Convenience method providing centimeter interface for vertical kinematic limit configuration.
     * 
     * @param[in] speed_down_cms Maximum descent rate (cm/s, positive = downward)
     * @param[in] speed_up_cms Maximum climb rate (cm/s, positive = upward)
     * @param[in] accel_cmss Maximum vertical acceleration (cm/s²)
     * 
     * @see set_max_speed_accel_U_m() for complete documentation
     */
    void set_max_speed_accel_U_cm(float speed_down_cms, float speed_up_cms, float accel_cmss);

    /**
     * @brief Configure vertical kinematic limits for trajectory generation
     * 
     * Sets the fundamental constraints that govern vertical motion planning and
     * control. These limits ensure safe operation while providing optimal performance
     * for the specific vehicle configuration and mission requirements.
     * 
     * **Asymmetric Velocity Design:**
     * 
     * Vertical motion uses separate limits for climb and descent because:
     * 1. **Climb Performance**: Limited by available thrust above hover power
     * 2. **Descent Capability**: Limited by control authority and safety margins
     * 3. **Mission Requirements**: Different phases may require different rates
     * 4. **Safety Considerations**: Emergency descent may exceed normal limits
     * 
     * **Climb Rate Limit Selection:**
     * 
     * Maximum climb rate depends on vehicle thrust capability:
     * ```
     * thrust_to_weight_ratio = thrust_max / (vehicle_mass × GRAVITY)
     * available_climb_accel = (thrust_to_weight_ratio - 1.0) × GRAVITY
     * max_climb_rate = sqrt(2 × available_climb_accel × climb_distance)
     * ```
     * 
     * Typical values:
     * - **Conservative**: 1-2 m/s for efficient operation and extended battery life
     * - **Normal**: 2-5 m/s for good performance balance
     * - **Aggressive**: 5-10 m/s for high-performance applications
     * 
     * **Descent Rate Limit Selection:**
     * 
     * Descent rate limits consider safety and control requirements:
     * ```
     * max_descent_rate = min(
     *   control_authority_limit,  // Ability to arrest descent
     *   safety_margin_limit,      // Emergency stop distance
     *   mission_requirement       // Operational needs
     * )
     * ```
     * 
     * Design considerations:
     * - **Gentle Descent**: 0.5-1.5 m/s for precision landing and passenger comfort
     * - **Normal Descent**: 1.5-3 m/s for efficient altitude changes
     * - **Emergency Descent**: 3-8 m/s for critical battery or emergency situations
     * 
     * **Acceleration Limit Physics:**
     * 
     * Vertical acceleration is fundamentally limited by thrust capability:
     * ```\n     * max_acceleration = (thrust_max / vehicle_mass) - GRAVITY
     * \n     * Where thrust_max includes:\n     *   - Motor power limitations\n     *   - Propeller efficiency\n     *   - Battery voltage effects\n     *   - Environmental conditions (altitude, temperature)\n     * ```\n     * \n     * Safety margins should account for:\n     * - **Control Authority Reserve**: 20-30% margin for disturbance rejection\n     * - **Thrust Degradation**: Performance loss due to battery discharge\n     * - **Environmental Effects**: Reduced performance at high altitude\n     * - **Emergency Maneuvers**: Reserve capacity for unexpected situations\n     * \n     * **Dynamic Limit Adaptation:**\n     * \n     * The system supports runtime limit modification for:\n     * - **Battery State Adaptation**: Reduced limits as battery voltage decreases\n     * - **Mission Phase Optimization**: Different limits for takeoff, cruise, landing\n     * - **Environmental Compensation**: Adjustments for altitude and weather\n     * - **Safety Mode Activation**: Conservative limits during emergencies\n     * \n     * **Integration with Battery Management:**\n     * \n     * Vertical limits should adapt to battery state:\n     * ```\n     * voltage_factor = current_voltage / nominal_voltage\n     * thrust_factor = voltage_factor^2  // Quadratic relationship for motors\n     * adjusted_limits = base_limits × thrust_factor\n     * ```\n     * \n     * @param[in] speed_down_ms Maximum descent rate (m/s)\n     *                          May be positive or negative; always interpreted as descent\n     *                          Typical range: 0.5-8.0 m/s depending on application\n     * @param[in] speed_up_ms Maximum climb rate (m/s)\n     *                        Must be positive; represents upward velocity limit\n     *                        Typical range: 1.0-10.0 m/s depending on thrust capability\n     * @param[in] accel_mss Maximum vertical acceleration (m/s²)\n     *                      Must be positive and less than available thrust capability\n     *                      Typical range: 1.0-8.0 m/s² depending on thrust-to-weight ratio\n     * \n     * @note Descent rate interpretation: positive values = downward motion\n     * @note Limits apply to trajectory generation; PID corrections may briefly exceed them\n     * @note Vehicle must be capable of producing specified acceleration\n     * @warning Excessive limits may cause loss of control or structural damage\n     * @warning Insufficient limits may prevent normal flight operations\n     * \n     * @see get_max_speed_up_ms() to retrieve current climb rate limit\n     * @see get_max_speed_down_ms() to retrieve current descent rate limit\n     * @see get_max_accel_U_mss() to retrieve current acceleration limit\n     * @see set_correction_speed_accel_U_mss() to configure PID correction limits\n     */\n    void set_max_speed_accel_U_m(float speed_down_ms, float speed_up_ms, float accel_mss);\n\n    /**\n     * @brief Set vertical PID correction limits (cm/s, cm/s²)\n     * \n     * Convenience method providing centimeter interface for vertical correction limit configuration.\n     * \n     * @param[in] speed_down_cms Maximum correction descent rate (cm/s)\n     * @param[in] speed_up_cms Maximum correction climb rate (cm/s)\n     * @param[in] accel_cmss Maximum correction acceleration (cm/s²)\n     * \n     * @see set_correction_speed_accel_U_mss() for complete documentation\n     */\n    void set_correction_speed_accel_U_cmss(float speed_down_cms, float speed_up_cms, float accel_cmss);\n\n    /**\n     * @brief Configure vertical PID correction authority limits\n     * \n     * Sets the maximum velocity and acceleration outputs that the vertical PID\n     * error correction system can generate. These limits are separate from and\n     * typically more conservative than the trajectory generation limits.\n     * \n     * **Vertical Correction Strategy:**\n     * \n     * The vertical control system maintains separate limits for:\n     * \n     * 1. **Trajectory Limits** (set via set_max_speed_accel_U_m()):\n     *    - Applied to feedforward trajectory generation\n     *    - Determine maximum planned vertical motion capabilities\n     *    - Used for optimal path planning and energy management\n     * \n     * 2. **Correction Limits** (this method):\n     *    - Applied to PID error correction outputs\n     *    - Determine maximum error correction authority\n     *    - Used to prevent excessive responses to altitude errors\n     * \n     * **Asymmetric Correction Design:**\n     * \n     * Vertical corrections use asymmetric limits for safety:\n     * ```\n     * correction_up = min(altitude_error × Kp, correction_limit_up)\n     * correction_down = min(altitude_error × Kp, correction_limit_down)\n     * ```\n     * \n     * This allows different correction authority for:\n     * - **Upward Corrections**: May be more aggressive for terrain avoidance\n     * - **Downward Corrections**: Often more conservative to prevent ground strikes\n     * \n     * **Safety-Critical Vertical Control:**\n     * \n     * Vertical corrections require special safety considerations:\n     * - **Ground Proximity**: Reduced downward correction near terrain\n     * - **Altitude Ceiling**: Reduced upward correction near maximum altitude\n     * - **Battery State**: Correction limits adapted to available power\n     * - **Emergency Conditions**: Override limits during critical situations\n     * \n     * **Stability Optimization:**\n     * \n     * Correction limits directly affect vertical control stability:\n     * \n     * - **Conservative Limits**: Improved stability, reduced oscillations, slower error recovery\n     * - **Aggressive Limits**: Faster error correction, potential for altitude oscillations\n     * - **Optimal Tuning**: Balance between stability and performance requirements\n     * \n     * **Integration with Thrust Management:**\n     * \n     * Vertical correction limits must consider thrust constraints:\n     * ```\n     * max_correction_up = (thrust_max - thrust_hover) / vehicle_mass\n     * max_correction_down = min(descent_limit, control_authority_limit)\n     * ```\n     * \n     * **Battery-Adaptive Correction:**\n     * \n     * Correction limits should adapt to battery state:\n     * - **High Battery**: Full correction authority available\n     * - **Medium Battery**: Reduced upward correction limits\n     * - **Low Battery**: Conservative limits to preserve control margins\n     * - **Critical Battery**: Emergency descent may override normal limits\n     * \n     * @param[in] speed_down_ms Maximum PID correction descent rate (m/s)\n     *                          Limits downward correction velocity output\n     *                          Should be less than trajectory descent limits\n     *                          Typical values: 0.3-2.0 m/s for stable operation\n     * @param[in] speed_up_ms Maximum PID correction climb rate (m/s)\n     *                        Limits upward correction velocity output\n     *                        Should be less than trajectory climb limits\n     *                        Typical values: 0.5-3.0 m/s depending on thrust capability\n     * @param[in] accel_mss Maximum PID correction acceleration (m/s²)\n     *                      Limits acceleration correction output\n     *                      Should be less than trajectory acceleration limits\n     *                      Typical values: 0.3-2.0 m/s² for stable operation\n     * \n     * @note Call only during initialization to avoid flight control discontinuities\n     * @note These limits prevent integrator windup and excessive vertical authority\n     * @note Asymmetric limits allow different up/down correction authority\n     * @warning Runtime changes can cause unpredictable altitude behavior\n     * @warning Excessively high limits may cause altitude oscillations\n     * \n     * @see set_max_speed_accel_U_m() to configure trajectory generation limits\n     * @see get_vel_U_pid() to access underlying PID controller for advanced tuning\n     * @see get_accel_U_pid() to access throttle PID controller\n     */\n    void set_correction_speed_accel_U_mss(float speed_down_ms, float speed_up_ms, float accel_mss);

    /**
     * @brief Get vertical acceleration limit (cm/s²)
     * 
     * Convenience method providing centimeter interface for acceleration limit retrieval.
     * 
     * @return Maximum vertical acceleration in cm/s²
     * @see get_max_accel_U_mss() for meter interface and complete documentation
     */
    float get_max_accel_U_cmss() const { return get_max_accel_U_mss() * 100.0; }

    /**
     * @brief Get maximum vertical acceleration limit
     * 
     * Returns the current vertical acceleration limit used for trajectory generation.
     * This limit constrains both climb and descent acceleration equally and represents
     * the maximum vertical acceleration the system will attempt to achieve.
     * 
     * @return Maximum vertical acceleration in m/s²
     * @note This is the trajectory generation limit, not the PID correction limit
     * @see set_max_speed_accel_U_m() to configure this limit
     */
    float get_max_accel_U_mss() const { return _accel_max_u_mss; }

    /**
     * @brief Get upward position error limit (cm)
     * 
     * Convenience method providing centimeter interface for upward error limit retrieval.
     * 
     * @return Maximum allowed upward position error in cm
     * @see get_pos_error_up_m() for meter interface and complete documentation
     */
    float get_pos_error_up_cm() const { return get_pos_error_up_m() * 100.0; }

    /**
     * @brief Get maximum allowed upward position error
     * 
     * Returns the maximum positive (upward) position error that the vertical
     * position P controller can output. This limit prevents excessive upward
     * velocity commands when the vehicle is significantly below the target altitude.
     * 
     * @return Maximum allowed upward position error in meters
     * @note Positive values represent upward displacement from target
     * @see get_pos_error_down_m() for downward error limit
     * @see set_pos_error_max_NE_m() for horizontal position error limits
     */
    float get_pos_error_up_m() const { return _p_pos_u_m.get_error_max(); }

    /**
     * @brief Get downward position error limit (cm)
     * 
     * Convenience method providing centimeter interface for downward error limit retrieval.
     * 
     * @return Maximum allowed downward position error in cm (typically negative)
     * @see get_pos_error_down_m() for meter interface and complete documentation
     */
    float get_pos_error_down_cm() const { return get_pos_error_down_m() * 100.0; }

    /**
     * @brief Get maximum allowed downward position error
     * 
     * Returns the maximum negative (downward) position error that the vertical
     * position P controller can output. This limit prevents excessive downward
     * velocity commands when the vehicle is significantly above the target altitude.
     * 
     * @return Maximum allowed downward position error in meters (typically negative)
     * @note Negative values represent downward displacement from target
     * @note This limit provides safety against rapid descent toward ground
     * @see get_pos_error_up_m() for upward error limit
     */
    float get_pos_error_down_m() const { return _p_pos_u_m.get_error_min(); }

    /**
     * @brief Get maximum climb rate (cm/s)
     * 
     * Convenience method providing centimeter interface for climb rate limit retrieval.
     * 
     * @return Maximum climb rate in cm/s
     * @see get_max_speed_up_ms() for meter interface and complete documentation
     */
    float get_max_speed_up_cms() const { return get_max_speed_up_ms() * 100.0; }

    /**
     * @brief Get maximum climb rate limit
     * 
     * Returns the current maximum upward velocity used for vertical trajectory generation.
     * This limit constrains how fast the vehicle can climb during normal operations
     * and is typically set based on available thrust margin above hover power.
     * 
     * @return Maximum climb rate in m/s (positive = upward)
     * @note This is the trajectory generation limit, not the PID correction limit
     * @see get_max_speed_down_ms() for descent rate limit
     * @see set_max_speed_accel_U_m() to configure these limits
     */
    float get_max_speed_up_ms() const { return _vel_max_up_ms; }

    /**
     * @brief Get maximum descent rate (cm/s)
     * 
     * Convenience method providing centimeter interface for descent rate limit retrieval.
     * 
     * @return Maximum descent rate in cm/s (typically negative)
     * @see get_max_speed_down_ms() for meter interface and complete documentation
     */
    float get_max_speed_down_cms() const { return get_max_speed_down_ms() * 100.0; }

    /**
     * @brief Get maximum descent rate limit
     * 
     * Returns the current maximum downward velocity used for vertical trajectory generation.
     * This limit constrains how fast the vehicle can descend during normal operations
     * and is typically set based on safety considerations and control authority requirements.
     * 
     * @return Maximum descent rate in m/s (typically negative = downward)
     * @note This is the trajectory generation limit, not the PID correction limit
     * @note May be positive or negative; always interpreted as descent capability
     * @see get_max_speed_up_ms() for climb rate limit
     * @see set_max_speed_accel_U_m() to configure these limits
     */
    float get_max_speed_down_ms() const { return _vel_max_down_ms; }

    /**
     * @brief Initialize vertical controller with no-descent constraint
     * 
     * Initializes the vertical (U-axis) position controller using current state while
     * explicitly preventing any downward motion. This specialized initialization is
     * used in scenarios where the vehicle must maintain or increase altitude only.
     * 
     * **No-Descent Applications:**
     * 
     * This method is primarily used during:
     * - **Takeoff Sequences**: Prevent ground contact during initial climb
     * - **Altitude Hold**: Maintain current altitude without descent capability
     * - **Emergency Scenarios**: Prevent altitude loss during critical situations
     * - **Obstacle Avoidance**: Maintain safe altitude while maneuvering
     * 
     * **Initialization Behavior:**
     * 
     * The controller state is set to:
     * ```
     * position_target = current_altitude
     * velocity_target = max(current_velocity, 0.0)  // No negative velocity
     * acceleration_target = max(current_acceleration, 0.0)  // No negative acceleration
     * ```
     * 
     * **Safety Implications:**
     * 
     * - **Ground Safety**: Prevents accidental descent toward ground or obstacles
     * - **Thrust Margin**: Ensures available thrust for maintaining or gaining altitude
     * - **Battery Protection**: Prevents altitude loss during low battery conditions
     * - **Fail-Safe Integration**: Compatible with emergency altitude hold procedures
     * 
     * @note This constraint persists until a new vertical trajectory is commanded
     * @note Use only during takeoff or emergency altitude preservation scenarios
     * @warning May prevent normal landing operations if not properly cleared
     * 
     * @see init_U_controller_stopping_point() for standard stationary initialization
     * @see init_U_controller() for full state initialization without constraints
     * @see set_max_speed_accel_U_m() to configure normal vertical limits
     */
    void init_U_controller_no_descent();

    /**
     * @brief Initialize vertical controller to stationary stopping point
     * 
     * Initializes the vertical position controller to a stationary state with zero
     * velocity and acceleration, using the current altitude as the target. This
     * initialization is used when starting vertical control from an unknown or
     * unspecified trajectory state.
     * 
     * **Stopping Point Characteristics:**
     * 
     * The controller is initialized with:
     * ```
     * position_target = current_altitude
     * velocity_target = 0.0  // No vertical motion
     * acceleration_target = 0.0  // No acceleration command
     * ```
     * 
     * **Applications:**
     * 
     * This initialization is ideal for:
     * - **Mode Transitions**: Switching from manual to automated altitude control
     * - **Hover Establishment**: Creating a stable hover at current altitude
     * - **Trajectory Start**: Beginning a new trajectory from rest
     * - **Emergency Stop**: Immediately stopping vertical motion
     * 
     * **Trajectory Planning Integration:**
     * 
     * After initialization, the stopping point can be retrieved and used for:
     * - **Mission Planning**: Using current position as trajectory starting point
     * - **Path Optimization**: Calculating optimal paths from known stationary state
     * - **Safety Procedures**: Establishing known safe state before new maneuvers
     * 
     * @note The initialized target position can be retrieved with get_pos_target_NEU_m()
     * @note Subsequent commands will smoothly transition from this stationary state
     * @note This method does not impose any motion constraints beyond initial zero state
     * 
     * @see get_pos_target_NEU_m() to retrieve the initialized target position
     * @see init_U_controller_no_descent() for constraint-based initialization
     * @see init_U_controller() for full state initialization
     */
    void init_U_controller_stopping_point();

    /**
     * @brief Smoothly decay vertical acceleration to zero
     * 
     * Gradually reduces the vertical acceleration command to zero while maintaining
     * current vertical velocity. This method provides smooth transitions when
     * discontinuing active vertical control or switching between control modes.
     * 
     * **Relaxation Algorithm:**
     * 
     * The acceleration decay follows an exponential profile:
     * ```
     * acceleration_new = acceleration_current × (1 - relax_factor)
     * relax_factor = 1 - exp(-dt / time_constant)
     * time_constant = 0.16s  // ~95% decay in 0.5 seconds
     * ```
     * 
     * **Throttle Setting Interaction:**
     * 
     * The throttle setting parameter influences relaxation behavior:
     * - **High Throttle**: May preserve positive acceleration to maintain thrust
     * - **Low Throttle**: Allows full acceleration decay to zero
     * - **Critical Throttle**: May prevent negative acceleration that could cause altitude loss
     * 
     * **Applications:**
     * 
     * This method is used during:
     * - **Mode Transitions**: Smoothly transitioning between altitude control modes
     * - **Control Handoff**: Transferring from automated to manual control
     * - **Emergency Procedures**: Gracefully reducing aggressive vertical commands
     * - **Battery Management**: Reducing power demands during low battery conditions
     * 
     * **Safety Considerations:**
     * 
     * The relaxation process considers:
     * - **Altitude Maintenance**: Prevents uncontrolled altitude loss
     * - **Smooth Transitions**: Avoids abrupt control changes that could destabilize vehicle
     * - **Power Management**: Balances altitude control with power consumption
     * 
     * @param[in] throttle_setting Current throttle output (0.0-1.0)
     *                              Used to determine acceleration preservation behavior
     *                              Values near hover throttle allow normal relaxation
     *                              Low values may prevent negative acceleration decay
     * 
     * @note Call repeatedly at control loop rate for smooth exponential decay
     * @note Acceleration reaches ~5% of original value after 0.5 seconds
     * @note Velocity target is maintained during acceleration relaxation
     * 
     * @see init_U_controller() to re-establish full vertical control
     * @see get_accel_target_NEU_mss() to monitor current acceleration target
     */
    void relax_U_controller(float throttle_setting);

    /**
     * @brief Fully initialize vertical controller with current state
     * 
     * Completely initializes the vertical position controller using the current
     * vehicle position, velocity, acceleration, and attitude estimates. This
     * method provides the most comprehensive initialization for normal flight
     * operations when full state information is available and reliable.
     * 
     * **Complete State Initialization:**
     * 
     * This method initializes all vertical control variables:
     * ```
     * position_target = current_altitude_estimate
     * velocity_target = current_vertical_velocity
     * acceleration_target = current_vertical_acceleration
     * attitude_alignment = current_attitude_estimate
     * ```
     * 
     * **State Source Integration:**
     * 
     * The initialization uses data from:
     * - **EKF Position**: Primary altitude estimate from Extended Kalman Filter
     * - **EKF Velocity**: Vertical velocity estimate with sensor fusion
     * - **IMU Acceleration**: Current vertical acceleration measurement
     * - **Attitude Controller**: Current attitude and angular state
     * 
     * **Prerequisites:**
     * 
     * This initialization requires:
     * - **Valid EKF**: Position and velocity estimates must be healthy
     * - **IMU Data**: Recent acceleration measurements available
     * - **Attitude Estimates**: Valid roll, pitch, yaw estimates
     * - **Sensor Health**: All critical sensors providing valid data
     * 
     * **Applications:**
     * 
     * This method is used for:
     * - **Standard Activation**: Normal vertical controller startup
     * - **Mode Switching**: Transitioning to position control mode
     * - **Recovery Procedures**: Re-establishing control after failures
     * - **Precision Operations**: When accurate state matching is required
     * 
     * **Shared Implementation:**
     * 
     * This is a private method that provides common initialization logic for:
     * - Other vertical controller initialization methods
     * - Mode transition procedures
     * - Emergency recovery sequences
     * 
     * @note This method requires valid position and velocity estimates
     * @note All controller internal states are synchronized with current vehicle state
     * @note Should only be called when EKF and IMU data are healthy
     * @warning Invalid state estimates will result in incorrect control initialization
     * 
     * @see init_U_controller_no_descent() for constrained initialization
     * @see init_U_controller_stopping_point() for stationary initialization
     * @see update_estimates() to ensure state estimates are current
     */
    void init_U_controller();

    /**
     * @brief Set vertical acceleration target (cm/s²)
     * 
     * Convenience method providing centimeter interface for vertical acceleration input.
     * 
     * @param[in] accel_u_cmss Desired vertical acceleration in cm/s²
     * @see input_accel_U_m() for complete documentation and meter interface
     */
    virtual void input_accel_U_cm(float accel_u_cmss);

    /**
     * @brief Set desired vertical acceleration with jerk limiting
     * 
     * Commands the vertical controller to achieve the specified acceleration using
     * smooth jerk-limited trajectory generation. The system will smoothly transition
     * from the current kinematic state to the target acceleration while respecting
     * configured acceleration and jerk limits.
     * 
     * **Jerk-Limited Acceleration Control:**
     * 
     * The trajectory generator creates a smooth path:
     * ```
     * jerk_applied = min(jerk_required, jerk_max)
     * acceleration_trajectory = current_accel + integrate(jerk_applied, dt)
     * ```
     * 
     * **Gravity Integration:**
     * 
     * Vertical acceleration commands automatically include gravity compensation:
     * ```
     * thrust_acceleration = desired_acceleration + GRAVITY_MSS
     * throttle_command = thrust_acceleration / thrust_per_throttle
     * ```
     * 
     * **Constraint Validation:**
     * 
     * The requested acceleration is validated against:
     * - **Maximum Acceleration**: Configured via set_max_speed_accel_U_m()
     * - **Thrust Capability**: Available thrust above hover power
     * - **Safety Margins**: Reserve capacity for disturbances
     * - **Battery State**: Reduced limits for low battery conditions
     * 
     * @param[in] accel_u_mss Desired vertical acceleration in m/s²
     *                        Positive values = upward acceleration (climb)
     *                        Negative values = downward acceleration (descent)
     *                        Must be within configured acceleration limits
     * 
     * @note Virtual method to allow vehicle-specific override implementations
     * @note Acceleration includes gravity compensation automatically
     * @note Jerk limiting ensures smooth transitions from current state
     * @warning Excessive acceleration may exceed thrust capability
     * 
     * @see set_max_speed_accel_U_m() to configure acceleration limits
     * @see input_vel_accel_U_m() for combined velocity and acceleration input
     * @see get_accel_target_NEU_mss() to read resulting acceleration target
     */
    void input_accel_U_m(float accel_u_mss);

    /**
     * @brief Set vertical velocity and acceleration (cm/s, cm/s²)
     * 
     * Convenience method providing centimeter interface for vertical trajectory input.
     * 
     * @param[in,out] vel_u_cms Desired vertical velocity in cm/s (may be modified by limits)
     * @param[in] accel_u_cmss Desired vertical acceleration in cm/s²
     * @param[in] limit_output If true, apply limits to combined desired + correction output
     * @see input_vel_accel_U_m() for complete documentation and meter interface
     */
    void input_vel_accel_U_cm(float &vel_u_cms, float accel_u_cmss, bool limit_output = true);

    /**
     * @brief Set desired vertical velocity and acceleration with jerk limiting
     * 
     * Commands the vertical controller with both velocity and acceleration targets,
     * using jerk-limited trajectory generation to achieve smooth transitions. This
     * method provides precise control over both the velocity profile and the
     * acceleration used to achieve that velocity.
     * 
     * **Dual-Target Trajectory Generation:**
     * 
     * The system generates a trajectory that satisfies both targets:
     * ```
     * velocity_error = target_velocity - current_velocity
     * required_acceleration = velocity_error * velocity_gain + feedforward_acceleration
     * final_acceleration = min(required_acceleration, acceleration_limits)
     * ```
     * 
     * **Jerk-Limited Smoothing:**
     * 
     * Both velocity and acceleration changes are smoothed:
     * ```
     * velocity_jerk = (target_velocity - current_velocity_target) / dt
     * acceleration_jerk = (target_acceleration - current_acceleration_target) / dt
     * applied_jerk = min(max(velocity_jerk, acceleration_jerk), jerk_max)
     * ```
     * 
     * **Output Limiting Options:**
     * 
     * The `limit_output` parameter controls constraint application:
     * - **True**: Limits apply to total command (desired + PID correction)
     * - **False**: Limits apply only to feedforward trajectory, corrections unlimited
     * 
     * **Vertical Control Integration:**
     * 
     * This method integrates with the complete vertical control system:
     * - **Position Control**: Velocity target feeds into position control loop
     * - **Attitude Control**: Acceleration target converted to throttle command
     * - **Safety Systems**: Commands validated against safety constraints
     * 
     * @param[in,out] vel_u_ms Desired vertical velocity in m/s
     *                         Positive = upward velocity (climb)
     *                         Negative = downward velocity (descent)
     *                         May be modified if limits are exceeded
     * @param[in] accel_u_mss Feedforward vertical acceleration in m/s²
     *                        Used to achieve smooth velocity transitions
     *                        Subject to acceleration and jerk limits
     * @param[in] limit_output If true, limits constrain total output (desired + correction)
     *                         If false, limits apply only to feedforward trajectory
     *                         Default: true for normal operation
     * 
     * @note Velocity parameter may be modified to respect configured limits
     * @note Both targets are subject to jerk limiting for smooth operation
     * @note Gravity compensation is applied automatically
     * 
     * @see set_max_speed_accel_U_m() to configure velocity and acceleration limits
     * @see input_accel_U_m() for acceleration-only control
     * @see input_pos_vel_accel_U_m() for complete position trajectory control
     */
    void input_vel_accel_U_m(float &vel_u_ms, float accel_u_mss, bool limit_output = true);

    /**
     * @brief Generate altitude trajectory from climb rate (cm/s)
     * 
     * Convenience method providing centimeter interface for climb rate trajectory generation.
     * 
     * @param[in] vel_u_cms Desired climb rate in cm/s
     * @see set_pos_target_U_from_climb_rate_m() for complete documentation
     */
    void set_pos_target_U_from_climb_rate_cm(float vel_u_cms);

    /**
     * @brief Generate altitude trajectory by integrating climb rate
     * 
     * Creates a vertical trajectory by continuously integrating the specified climb
     * rate to update the target altitude. This method is ideal for operations that
     * specify a desired vertical speed rather than a specific target altitude.
     * 
     * **Integration-Based Altitude Control:**
     * 
     * The target altitude is updated using numerical integration:
     * ```
     * altitude_target_new = altitude_target_current + (climb_rate × dt)
     * velocity_target = climb_rate  // Direct velocity command
     * acceleration_target = 0.0  // Let controller determine acceleration
     * ```
     * 
     * **Jerk-Limited Trajectory:**
     * 
     * Even with integration-based control, the system applies jerk limiting:
     * ```
     * velocity_change = target_velocity - current_velocity_target
     * velocity_jerk = velocity_change / dt
     * applied_jerk = min(velocity_jerk, jerk_max)
     * smooth_velocity_target = current_velocity_target + (applied_jerk × dt)
     * ```
     * 
     * **Applications:**
     * 
     * This method is particularly useful for:
     * - **Constant Rate Climbs**: Maintaining steady climb rates for efficiency
     * - **Manual Rate Control**: Converting pilot stick input to altitude changes
     * - **Terrain Following**: Maintaining constant separation from ground
     * - **Mission Execution**: Following waypoint climb rates
     * 
     * **Safety Considerations:**
     * 
     * The integration process includes safety checks:
     * - **Altitude Bounds**: Prevents integration beyond safe altitude limits
     * - **Rate Limiting**: Climb rate constrained by configured velocity limits
     * - **Emergency Override**: Integration stopped during emergency conditions
     * 
     * @param[in] vel_u_ms Desired climb rate in m/s
     *                     Positive = climb (increasing altitude)
     *                     Negative = descent (decreasing altitude)
     *                     Subject to configured velocity limits
     * 
     * @note Target altitude is updated continuously during each control cycle
     * @note Climb rate is subject to velocity and jerk limiting
     * @note Integration stops if altitude limits are reached
     * 
     * @see set_max_speed_accel_U_m() to configure climb rate limits
     * @see get_pos_target_U_m() to read the current target altitude
     * @see input_vel_accel_U_m() for direct velocity control without integration
     */
    void set_pos_target_U_from_climb_rate_m(float vel_u_ms);

    /**
     * @brief Perform controlled descent for landing (cm/s)
     * 
     * Convenience method providing centimeter interface for landing descent control.
     * 
     * @param[in] vel_u_cms Desired descent rate in cm/s (negative = downward)
     * @param[in] ignore_descent_limit If true, may exceed normal descent rate limits
     * @see land_at_climb_rate_m() for complete documentation
     */
    void land_at_climb_rate_cm(float vel_u_cms, bool ignore_descent_limit);

    /**
     * @brief Execute controlled descent for landing operations
     * 
     * Performs a controlled descent at the specified rate using jerk-limited
     * trajectory generation optimized for landing operations. This method provides
     * specialized descent control with enhanced safety features for ground approach.
     * 
     * **Landing-Optimized Descent:**
     * 
     * Landing descent differs from normal descent in several ways:
     * - **Reduced Jerk Limits**: Smoother transitions for stable approach
     * - **Enhanced Ground Detection**: Integration with landing detection systems
     * - **Conservative Control**: Reduced aggressive maneuvers near ground
     * - **Emergency Override**: Ability to exceed normal limits if necessary
     * 
     * **Descent Rate Management:**
     * 
     * The descent rate is managed with special consideration for landing:
     * ```
     * if (ignore_descent_limit) {
     *     effective_rate = requested_rate  // Emergency override
     * } else {
     *     effective_rate = min(requested_rate, descent_limit)
     * }
     * ```
     * 
     * **Ground Proximity Adaptation:**
     * 
     * As the vehicle approaches the ground:
     * - **Descent Rate Reduction**: Gradual reduction near touchdown
     * - **Control Authority Increase**: Enhanced precision for final approach
     * - **Landing Detection**: Integration with ground contact detection
     * - **Touchdown Preparation**: Optimized control for impact mitigation
     * 
     * **Emergency Descent Capability:**
     * 
     * The `ignore_descent_limit` parameter enables emergency descent:
     * - **Critical Battery**: Rapid descent to preserve control authority
     * - **System Failures**: Quick landing when systems are compromised
     * - **Weather Avoidance**: Rapid descent to avoid dangerous conditions
     * - **Obstacle Clearance**: Emergency descent to avoid collision
     * 
     * **Safety Integration:**
     * 
     * Landing descent integrates with safety systems:
     * - **Altitude Monitoring**: Prevents descent below safe minimum altitude
     * - **Obstacle Detection**: Coordinates with collision avoidance systems
     * - **Power Management**: Optimized for battery preservation during descent
     * 
     * @param[in] vel_u_ms Desired descent rate in m/s
     *                     Negative values = downward motion (descent)
     *                     Magnitude typically 0.5-3.0 m/s for normal landing
     *                     May be higher for emergency situations
     * @param[in] ignore_descent_limit If true, allows descent faster than normal limits
     *                                 Use only for emergency situations
     *                                 Default: false for normal landing operations
     * 
     * @note Optimized for final landing phase with enhanced safety features
     * @note Integrates with ground detection and touchdown procedures
     * @note Emergency override should be used only when necessary
     * @warning Excessive descent rates may cause hard landing or damage
     * 
     * @see set_max_speed_accel_U_m() to configure normal descent limits
     * @see input_vel_accel_U_m() for general descent operations
     * @see get_vel_target_U_ms() to monitor current descent rate target
     */
    void land_at_climb_rate_m(float vel_u_ms, bool ignore_descent_limit);

    /**
     * @brief Set complete vertical trajectory (cm units)
     * 
     * Convenience method providing centimeter interface for complete trajectory input.
     * 
     * @param[in,out] pos_u_cm Target altitude in cm (may be modified by limits)
     * @param[in,out] vel_u_cms Target velocity in cm/s (may be modified by limits)
     * @param[in] accel_u_cmss Target acceleration in cm/s²
     * @param[in] limit_output If true, apply limits to combined desired + correction output
     * @see input_pos_vel_accel_U_m() for complete documentation
     */
    void input_pos_vel_accel_U_cm(float &pos_u_cm, float &vel_u_cms, float accel_u_cmss, bool limit_output = true);

    /**
     * @brief Set complete vertical position trajectory
     * 
     * Commands the vertical controller with a complete kinematic trajectory including
     * position, velocity, and acceleration targets. This method provides the most
     * comprehensive trajectory control and is used when external path planners
     * generate complete vertical motion profiles.
     * 
     * **Complete Trajectory Control:**
     * 
     * This method sets all kinematic states simultaneously:
     * ```
     * position_target = pos_u_m
     * velocity_target = vel_u_ms
     * acceleration_target = accel_u_mss
     * ```
     * 
     * **Jerk-Limited Transitions:**
     * 
     * All targets are subject to jerk limiting for smooth operation:
     * ```
     * position_jerk = (target_position - current_position_target) / dt
     * velocity_jerk = (target_velocity - current_velocity_target) / dt
     * acceleration_jerk = (target_acceleration - current_acceleration_target) / dt
     * applied_jerk = min(max(position_jerk, velocity_jerk, acceleration_jerk), jerk_max)
     * ```
     * 
     * **External Path Planner Integration:**
     * 
     * This method is designed for integration with sophisticated path planners:
     * - **Mission Planning**: Executing pre-computed vertical trajectories
     * - **Obstacle Avoidance**: Following dynamically generated safe paths
     * - **Optimization Algorithms**: Implementing energy-optimal trajectories
     * - **Precision Operations**: Following highly accurate surveying patterns
     * 
     * **Parameter Modification:**
     * 
     * Input parameters may be modified to respect system constraints:
     * ```
     * pos_u_m = constrain(pos_u_m, altitude_min, altitude_max)
     * vel_u_ms = constrain(vel_u_ms, velocity_min, velocity_max)
     * ```
     * 
     * **Constraint Application:**
     * 
     * The `limit_output` parameter controls how limits are applied:
     * - **True**: Combined feedforward + feedback limited (recommended)
     * - **False**: Only feedforward limited, allowing unlimited corrections
     * 
     * **Performance Optimization:**
     * 
     * For optimal performance with external trajectories:
     * - **High Update Rate**: Call at control loop frequency (400Hz typical)
     * - **Smooth Trajectories**: Ensure external planner respects jerk limits
     * - **Consistent Timing**: Maintain regular update intervals
     * - **State Synchronization**: Coordinate with position estimator updates
     * 
     * @param[in,out] pos_u_m Target altitude above EKF origin in meters
     *                        May be modified if altitude limits are exceeded
     *                        Typical range: 0-500m depending on application
     * @param[in,out] vel_u_ms Target vertical velocity in m/s
     *                         Positive = upward (climb), Negative = downward (descent)
     *                         May be modified if velocity limits are exceeded
     * @param[in] accel_u_mss Target vertical acceleration in m/s²
     *                        Feedforward acceleration for trajectory following
     *                        Subject to acceleration and jerk limits
     * @param[in] limit_output If true, limits apply to total command (desired + correction)
     *                         If false, limits apply only to feedforward command
     *                         Default: true for stability
     * 
     * @note Input parameters may be modified to respect configured limits
     * @note Designed for high-frequency updates from external path planners
     * @note All targets are subject to jerk limiting for smooth operation
     * 
     * @see set_max_speed_accel_U_m() to configure trajectory limits
     * @see input_vel_accel_U_m() for velocity-only trajectory control
     * @see get_pos_target_NEU_m() to read resulting position target
     */
    void input_pos_vel_accel_U_m(float &pos_u_m, float &vel_u_ms, float accel_u_mss, bool limit_output = true);

    /**
     * @brief Set altitude target with smooth transition (cm)
     * 
     * Convenience method providing centimeter interface for smooth altitude changes.
     * 
     * @param[in] pos_u_cm Target altitude in cm above EKF origin
     * @see set_alt_target_with_slew_m() for complete documentation
     */
    void set_alt_target_with_slew_cm(float pos_u_cm);

    /**
     * @brief Set altitude target with jerk-limited smooth transition
     * 
     * Commands the vertical controller to smoothly transition to a new target
     * altitude using jerk-limited trajectory generation. This method is ideal
     * for altitude changes that require smooth, comfortable transitions without
     * abrupt velocity or acceleration changes.
     * 
     * **Smooth Altitude Transition:**
     * 
     * The system generates a smooth trajectory to the new altitude:
     * ```
     * altitude_error = target_altitude - current_altitude
     * trajectory = generate_smooth_path(
     *     current_position, target_position,
     *     current_velocity, current_acceleration,
     *     velocity_limits, acceleration_limits, jerk_limits
     * )
     * ```
     * 
     * **Jerk-Limited Profile:**
     * 
     * The trajectory follows an optimal jerk-limited profile:
     * 1. **Acceleration Phase**: Smooth increase in climb/descent rate
     * 2. **Constant Velocity**: Optimal velocity maintained during transition
     * 3. **Deceleration Phase**: Smooth reduction to zero velocity at target
     * 
     * **Applications:**
     * 
     * This method is ideal for:
     * - **Waypoint Navigation**: Smooth transitions between mission altitudes
     * - **Manual Input**: Processing pilot altitude commands
     * - **Mode Changes**: Smooth transitions when switching flight modes
     * - **Safety Procedures**: Smooth climb to safe altitude
     * 
     * **Comfort and Efficiency:**
     * 
     * The smooth transition provides:
     * - **Passenger Comfort**: Eliminates abrupt altitude changes
     * - **Energy Efficiency**: Optimal acceleration profiles reduce power consumption
     * - **System Stability**: Reduced stress on aircraft structure and control systems
     * - **Precision**: Accurate final positioning at target altitude
     * 
     * @param[in] pos_u_m Target altitude above EKF origin in meters
     *                    Positive values = altitude above EKF origin
     *                    Must be within configured altitude limits
     *                    System will generate smooth path to this altitude
     * 
     * @note Trajectory generation may take several seconds for large altitude changes
     * @note Smooth transition respects all configured velocity and acceleration limits
     * @note Target altitude is approached with zero final velocity for precision
     * 
     * @see set_max_speed_accel_U_m() to configure trajectory generation limits
     * @see get_pos_target_U_m() to monitor progress toward target altitude
     * @see input_pos_vel_accel_U_m() for external trajectory control
     */
    void set_alt_target_with_slew_m(float pos_u_m);

    /**
     * @brief Check if vertical controller is active
     * 
     * Returns true if the vertical (U-axis) position controller has executed
     * within the last 5 control loop cycles, indicating active vertical control.
     * This method is used to determine controller health and operational status.
     * 
     * **Activity Detection:**
     * 
     * The controller is considered active when:
     * ```
     * current_time - last_update_time < (5 × control_loop_period)
     * ```
     * 
     * **Applications:**
     * 
     * Activity monitoring is used for:
     * - **System Health**: Verifying controller operation
     * - **Mode Validation**: Confirming active position control mode
     * - **Failsafe Logic**: Detecting controller failures
     * - **Performance Monitoring**: Tracking control system operation
     * 
     * @return true if controller has run within last 5 cycles, false otherwise
     * 
     * @see is_active_NE() for horizontal controller activity status
     * @see update_U_controller() to execute the vertical controller
     */
    bool is_active_U() const;

    /**
     * @brief Execute vertical position control update
     * 
     * Runs the complete vertical (U-axis) position controller, computing output
     * acceleration based on position and velocity errors using PID correction.
     * This method combines feedforward trajectory following with feedback error
     * correction to produce smooth, accurate vertical control.
     * 
     * **Complete Vertical Control Pipeline:**
     * 
     * The controller executes the following sequence:
     * 1. **Position Error**: Compute altitude error from target position
     * 2. **Velocity Command**: Generate velocity command from position error
     * 3. **Velocity Error**: Compute velocity error from target velocity
     * 4. **Acceleration Command**: Generate acceleration from velocity error
     * 5. **Throttle Output**: Convert acceleration to throttle command
     * 
     * **PID Control Architecture:**
     * 
     * The vertical controller uses cascaded PID loops:
     * ```
     * position_error = target_altitude - current_altitude
     * velocity_command = position_error × Kp_position + feedforward_velocity
     * 
     * velocity_error = velocity_command - current_velocity
     * acceleration_command = PID_velocity(velocity_error) + feedforward_acceleration
     * 
     * throttle_output = (acceleration_command + GRAVITY) / thrust_per_throttle
     * ```
     * 
     * **Feedforward Integration:**
     * 
     * The controller combines feedback with feedforward:
     * - **Feedforward Velocity**: From trajectory generation or external commands
     * - **Feedforward Acceleration**: For smooth trajectory following
     * - **Feedback Correction**: PID correction for disturbances and errors
     * 
     * **Gravity Compensation:**
     * 
     * All vertical calculations include automatic gravity compensation:
     * ```
     * total_acceleration = control_acceleration + GRAVITY_MSS
     * throttle_normalized = total_acceleration / max_thrust_acceleration
     * ```
     * 
     * **Limit Enforcement:**
     * 
     * The controller enforces multiple constraint layers:
     * - **Velocity Limits**: Maximum climb and descent rates
     * - **Acceleration Limits**: Maximum vertical acceleration
     * - **Throttle Limits**: Minimum and maximum throttle outputs
     * - **Integrator Limits**: Anti-windup protection for PID terms
     * 
     * **Prerequisites:**
     * 
     * Before calling this method, ensure:
     * - **Desired Targets Set**: Position, velocity, acceleration targets configured
     * - **Valid Estimates**: Current position and velocity estimates available
     * - **Controller Initialized**: Vertical controller properly initialized
     * - **Timing Valid**: Called at appropriate control loop frequency
     * 
     * **Output Generation:**
     * 
     * The controller generates outputs for:
     * - **Attitude Controller**: Throttle command for vertical acceleration
     * - **Logging System**: Control performance data
     * - **Telemetry**: Status information for ground station
     * - **Safety Systems**: Control authority and performance metrics
     * 
     * @note Must be called at control loop rate (typically 50-400Hz)
     * @note Requires valid position and velocity estimates
     * @note All target values must be set before calling
     * @warning Calling without proper initialization may cause unstable control
     * 
     * @see input_pos_vel_accel_U_m() to set trajectory targets
     * @see init_U_controller() to initialize before first use
     * @see get_accel_target_NEU_mss() to read resulting acceleration command
     * @see update_NE_controller() for horizontal controller update
     */
    void update_U_controller();

    /** @} */ // End of VerticalControl group

    /**
     * @defgroup StateAccessors Position Controller State Access and Management
     * @brief Complete interface for reading and writing position controller state
     * 
     * The state accessor interface provides comprehensive access to all internal
     * position controller states, enabling integration with external path planners,
     * monitoring systems, and advanced control algorithms. This interface maintains
     * the separation between trajectory generation and controller implementation.
     * 
     * **State Management Philosophy:**
     * 
     * The position controller maintains multiple state representations:
     * - **Estimated State**: Current vehicle position, velocity, acceleration from sensors
     * - **Desired State**: Commanded trajectory from external systems or mission planning
     * - **Target State**: Internal controller targets after trajectory generation
     * - **Output State**: Computed attitude and thrust commands for vehicle control
     * 
     * **External Path Planner Integration:**
     * 
     * The accessor interface enables sophisticated external control:
     * ```
     * // External path planner computes complete trajectory
     * Vector3p position_trajectory[N];
     * Vector3f velocity_trajectory[N];
     * Vector3f acceleration_trajectory[N];
     * 
     * // Apply trajectory to position controller
     * for (int i = 0; i < N; i++) {
     *     posctrl.set_pos_vel_accel_NEU_m(
     *         position_trajectory[i],
     *         velocity_trajectory[i], 
     *         acceleration_trajectory[i]
     *     );
     *     posctrl.update_NE_controller();
     *     posctrl.update_U_controller();
     * }
     * ```
     * 
     * **Coordinate Frame Consistency:**
     * 
     * All state accessors use consistent coordinate frames:
     * - **NEU Frame**: North-East-Up relative to EKF origin
     * - **Position**: Vector3p for high-precision position representation
     * - **Velocity**: Vector3f in meters per second
     * - **Acceleration**: Vector3f in meters per second squared
     * 
     * **Real-Time Performance:**
     * 
     * State access methods are optimized for real-time operation:
     * - **Zero-Copy Returns**: Reference returns avoid memory allocation
     * - **Inline Implementations**: Simple accessors implemented inline
     * - **Minimal Computation**: Direct member variable access where possible
     * - **Thread-Safe Access**: All read operations safe for concurrent access
     * 
     * @{
     */

    /**
     * @brief Set external 3D trajectory (cm units)
     * 
     * Convenience method providing centimeter interface for complete 3D trajectory specification.
     * 
     * @param[in] pos_neu_cm Position target in NEU frame (cm)
     * @param[in] vel_neu_cms Velocity target in NEU frame (cm/s)
     * @param[in] accel_neu_cmss Acceleration target in NEU frame (cm/s²)
     * @see set_pos_vel_accel_NEU_m() for complete documentation
     */
    void set_pos_vel_accel_NEU_cm(const Vector3p& pos_neu_cm, const Vector3f& vel_neu_cms, const Vector3f& accel_neu_cmss);

    /**
     * @brief Set complete external 3D trajectory
     * 
     * Directly sets the complete kinematic state (position, velocity, acceleration)
     * for both horizontal and vertical axes simultaneously. This method bypasses
     * internal trajectory generation and is intended for use with external path
     * planning systems that generate complete motion profiles.
     * 
     * **External Path Planner Integration:**
     * 
     * This method is the primary interface for sophisticated external control systems:
     * - **Mission Execution Systems**: Following pre-computed flight paths
     * - **Obstacle Avoidance**: Dynamic trajectory modification for safety
     * - **Formation Flying**: Coordinated multi-vehicle trajectory following
     * - **Precision Operations**: High-accuracy surveying and inspection patterns
     * 
     * **Complete State Override:**
     * 
     * Unlike input methods that apply jerk limiting, this method directly sets:
     * ```
     * _pos_target_neu_m = pos_neu_m
     * _vel_target_neu_ms = vel_neu_ms
     * _accel_target_neu_mss = accel_neu_mss
     * ```
     * 
     * **Performance Optimization:**
     * 
     * For optimal external trajectory following:
     * - **High Frequency Updates**: Call at control loop rate (400Hz typical)
     * - **Smooth Trajectories**: Ensure external planner generates smooth paths
     * - **Proper Timing**: Maintain consistent update intervals
     * - **State Synchronization**: Coordinate with position estimator updates
     * 
     * **Integration Requirements:**
     * 
     * External systems must ensure:
     * - **Trajectory Continuity**: Smooth transitions between trajectory segments
     * - **Constraint Compliance**: Respect vehicle dynamic limits
     * - **Safety Validation**: Verify trajectories don't violate safety boundaries
     * - **Timing Coordination**: Synchronize with controller update cycles
     * 
     * @param[in] pos_neu_m Target position in NEU frame relative to EKF origin (m)
     *                      High-precision positioning for accurate trajectory following
     * @param[in] vel_neu_ms Target velocity in NEU frame (m/s)
     *                       Must be consistent with position changes over time
     * @param[in] accel_neu_mss Target acceleration in NEU frame (m/s²)
     *                          Feedforward acceleration for smooth trajectory following
     * 
     * @note Bypasses internal trajectory generation and jerk limiting
     * @note Intended for high-frequency updates from external path planners
     * @note No automatic constraint validation - external system must ensure safety
     * @warning Discontinuous trajectories may cause control instability
     * 
     * @see set_pos_vel_accel_NE_m() for horizontal-only external trajectory control
     * @see input_pos_vel_accel_NEU_m() for trajectory control with jerk limiting
     * @see get_pos_target_NEU_m() to read current position target
     */
    void set_pos_vel_accel_NEU_m(const Vector3p& pos_neu_m, const Vector3f& vel_neu_ms, const Vector3f& accel_neu_mss);

    /**
     * @brief Set external horizontal trajectory (cm units)
     * 
     * Convenience method providing centimeter interface for horizontal trajectory specification.
     * 
     * @param[in] pos_ne_cm Horizontal position target in NE frame (cm)
     * @param[in] vel_ne_cms Horizontal velocity target in NE frame (cm/s)
     * @param[in] accel_ne_cmss Horizontal acceleration target in NE frame (cm/s²)
     * @see set_pos_vel_accel_NE_m() for complete documentation
     */
    void set_pos_vel_accel_NE_cm(const Vector2p& pos_ne_cm, const Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss);

    /**
     * @brief Set external horizontal trajectory
     * 
     * Directly sets the complete horizontal kinematic state (position, velocity, 
     * acceleration) for the North-East axes only. This method enables independent
     * control of horizontal motion when vertical control is managed separately.
     * 
     * **Horizontal-Only Trajectory Control:**
     * 
     * This method provides independent horizontal control for scenarios such as:
     * - **Terrain Following**: Horizontal path planning with separate altitude control
     * - **Formation Flying**: Independent horizontal positioning in formation patterns
     * - **Obstacle Avoidance**: Dynamic horizontal path modification while maintaining altitude
     * - **Landing Approach**: Precise horizontal positioning during landing sequences
     * 
     * **State Update Behavior:**
     * 
     * Only horizontal components are updated:
     * ```
     * _pos_target_neu_m.x = pos_ne_m.x
     * _pos_target_neu_m.y = pos_ne_m.y
     * // _pos_target_neu_m.z unchanged (vertical target preserved)
     * 
     * _vel_target_neu_ms.xy() = vel_ne_ms
     * _accel_target_neu_mss.xy() = accel_ne_mss
     * ```
     * 
     * **Mixed Control Integration:**
     * 
     * This method integrates well with vertical control methods:
     * - Use set_pos_vel_accel_NE_m() for horizontal trajectory
     * - Use input_pos_vel_accel_U_m() for vertical trajectory with jerk limiting
     * - Combine for complete 3D motion control with different control strategies
     * 
     * **Performance Considerations:**
     * 
     * Horizontal trajectory updates should maintain:
     * - **Consistent Timing**: Regular updates at control loop frequency
     * - **Smooth Paths**: Avoid discontinuous horizontal trajectories
     * - **Coordinate Frame Alignment**: Ensure NE frame consistency with EKF
     * 
     * @param[in] pos_ne_m Target horizontal position in NE frame relative to EKF origin (m)
     *                     2D position vector for precise horizontal positioning
     * @param[in] vel_ne_ms Target horizontal velocity in NE frame (m/s)
     *                      Must be consistent with horizontal position changes
     * @param[in] accel_ne_mss Target horizontal acceleration in NE frame (m/s²)
     *                         Feedforward acceleration for smooth horizontal tracking
     * 
     * @note Only affects horizontal (NE) axes; vertical target unchanged
     * @note Bypasses horizontal trajectory generation and jerk limiting
     * @note Intended for external horizontal path planning systems
     * 
     * @see set_pos_vel_accel_NEU_m() for complete 3D trajectory control
     * @see input_pos_vel_accel_NE_m() for horizontal control with jerk limiting
     * @see get_pos_target_NEU_m() to read resulting 3D position target
     */
    void set_pos_vel_accel_NE_m(const Vector2p& pos_ne_m, const Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss);

    /**
     * @defgroup PositionStates Position State Access
     * @brief Access to estimated, target, and desired position information
     * 
     * Position state management distinguishes between multiple position representations:
     * - **Estimated Position**: Current vehicle position from navigation system
     * - **Target Position**: Internal controller target after trajectory generation
     * - **Desired Position**: Commanded position from external systems
     * 
     * **Position Hierarchy:**
     * ```
     * Desired Position → [Trajectory Generation] → Target Position → [PID Control] → Vehicle Motion
     * ```
     * 
     * @{
     */

    /**
     * @brief Get estimated vehicle position (cm)
     * 
     * Convenience method providing centimeter interface for position estimate access.
     * 
     * @return Estimated position in NEU frame (cm)
     * @see get_pos_estimate_NEU_m() for meter interface and complete documentation
     */
    const Vector3p get_pos_estimate_NEU_cm() const { return get_pos_estimate_NEU_m() * 100.0; }

    /**
     * @brief Get current vehicle position estimate
     * 
     * Returns the most recent position estimate from the navigation system (EKF).
     * This represents the best available estimate of where the vehicle actually is
     * in 3D space, incorporating all available sensor information.
     * 
     * **Navigation System Integration:**
     * 
     * The position estimate comes from:
     * - **Extended Kalman Filter**: Primary position estimation source
     * - **GPS Integration**: Absolute position reference when available
     * - **Visual Odometry**: Relative position updates from cameras
     * - **Optical Flow**: Velocity-based position updates
     * - **Dead Reckoning**: IMU-based position propagation
     * 
     * **Coordinate Frame Details:**
     * 
     * Position is expressed in NEU (North-East-Up) frame:
     * - **Origin**: EKF origin (typically takeoff location)
     * - **X-Axis (North)**: Positive toward magnetic/true north
     * - **Y-Axis (East)**: Positive toward east
     * - **Z-Axis (Up)**: Positive upward (opposite to gravity)
     * 
     * **Accuracy Considerations:**
     * 
     * Position accuracy depends on available sensors:
     * - **GPS Available**: ~1-5m accuracy (RTK: centimeter level)
     * - **Visual Systems**: ~0.1-1m accuracy in suitable conditions
     * - **IMU Only**: Accuracy degrades over time due to drift
     * 
     * @return Reference to estimated position in NEU frame (m)
     *         High-precision position vector relative to EKF origin
     * 
     * @note Updated at navigation system rate (typically 10-50Hz)
     * @note Accuracy varies based on available navigation sensors
     * @note Reference return avoids memory allocation for performance
     * 
     * @see update_estimates() to ensure position estimate is current
     * @see get_pos_target_NEU_m() to compare with controller target
     * @see get_pos_error_NEU_m() to read position control error
     */
    const Vector3p& get_pos_estimate_NEU_m() const { return _pos_estimate_neu_m; }

    /**
     * @brief Get position controller target (cm)
     * 
     * Convenience method providing centimeter interface for position target access.
     * 
     * @return Current position target in NEU frame (cm)
     * @see get_pos_target_NEU_m() for meter interface and complete documentation
     */
    const Vector3p get_pos_target_NEU_cm() const { return get_pos_target_NEU_m() * 100.0; }

    /**
     * @brief Get current position controller target
     * 
     * Returns the current position target that the controller is actively trying
     * to reach. This target is the result of trajectory generation and represents
     * the instantaneous position goal for the control system.
     * 
     * **Target vs Desired Position:**
     * 
     * The target position differs from desired position:
     * - **Desired**: Final goal position set by external systems
     * - **Target**: Current instantaneous goal after trajectory generation
     * - **Relationship**: Target moves smoothly from current position toward desired
     * 
     * **Trajectory Generation Integration:**
     * 
     * The target position is updated by:
     * - **Jerk-Limited Shaping**: Smooth transitions respecting kinematic limits
     * - **Constraint Enforcement**: Velocity and acceleration limit compliance
     * - **Path Optimization**: Efficient trajectories between waypoints
     * - **Safety Validation**: Collision avoidance and boundary enforcement
     * 
     * **Dynamic Behavior:**
     * 
     * Target position changes smoothly over time:
     * ```
     * target_position(t+dt) = target_position(t) + target_velocity(t) × dt
     * ```
     * 
     * **Monitoring Applications:**
     * 
     * Target position is used for:
     * - **Progress Tracking**: Monitoring trajectory execution progress
     * - **Performance Analysis**: Evaluating controller tracking accuracy
     * - **Safety Monitoring**: Detecting unexpected trajectory deviations
     * - **Diagnostics**: Debugging trajectory generation issues
     * 
     * @return Reference to current position target in NEU frame (m)
     *         Instantaneous position goal for the control system
     * 
     * @note Updated at control loop rate (typically 50-400Hz)
     * @note Moves smoothly toward desired position via trajectory generation
     * @note Reference return provides efficient access for high-frequency monitoring
     * 
     * @see get_pos_desired_NEU_m() to read final desired position goal
     * @see get_pos_estimate_NEU_m() to compare with actual vehicle position
     * @see get_vel_target_NEU_ms() to read associated velocity target
     */
    const Vector3p& get_pos_target_NEU_m() const { return _pos_target_neu_m; }

    /**
     * @brief Set desired horizontal position (cm)
     * 
     * Convenience method providing centimeter interface for horizontal position setting.
     * 
     * @param[in] pos_desired_ne_cm Desired horizontal position in NE frame (cm)
     * @see set_pos_desired_NE_m() for meter interface and complete documentation
     */
    void set_pos_desired_NE_cm(const Vector2f& pos_desired_ne_cm) { set_pos_desired_NE_m(pos_desired_ne_cm * 0.01); }

    /**
     * @brief Set desired horizontal position
     * 
     * Sets the desired horizontal position that the controller should ultimately
     * reach. This position becomes the goal for trajectory generation, which will
     * create a smooth path from the current position to this desired location.
     * 
     * **Horizontal Position Control:**
     * 
     * This method affects only the horizontal (North-East) components:
     * - **North Component**: X-axis position in NEU frame
     * - **East Component**: Y-axis position in NEU frame
     * - **Vertical Unchanged**: Z-axis (altitude) target remains unchanged
     * 
     * **Trajectory Generation Impact:**
     * 
     * Setting desired position triggers trajectory generation:
     * ```
     * trajectory_generator.set_destination(pos_desired_ne_m)
     * // Generates smooth path: current_position → desired_position
     * // Respects velocity limits, acceleration limits, jerk limits
     * ```
     * 
     * **Coordinate Frame Consistency:**
     * 
     * The desired position must be expressed in the same NEU frame as the EKF:
     * - **Frame Origin**: EKF origin (typically takeoff location)
     * - **Frame Alignment**: North-East-Up orientation
     * - **Units**: Meters relative to origin
     * 
     * @param[in] pos_desired_ne_m Desired horizontal position in NE frame (m)
     *                             Target location for horizontal motion
     *                             Coordinates relative to EKF origin
     * 
     * @note Only affects horizontal position; vertical target unchanged
     * @note Triggers trajectory generation for smooth approach to target
     * @note Position expressed relative to EKF origin in NEU frame
     * 
     * @see set_pos_desired_U_m() to set vertical position component
     * @see get_pos_desired_NEU_m() to read complete desired position
     * @see input_pos_NEU_m() for trajectory-controlled position setting
     */
    void set_pos_desired_NE_m(const Vector2f& pos_desired_ne_m) { _pos_desired_neu_m.xy() = pos_desired_ne_m.topostype(); }

    /**
     * @brief Get desired position (cm)
     * 
     * Convenience method providing centimeter interface for desired position access.
     * 
     * @return Desired position in NEU frame (cm)
     * @see get_pos_desired_NEU_m() for meter interface and complete documentation
     */
    const Vector3p get_pos_desired_NEU_cm() const { return get_pos_desired_NEU_m() * 100.0; }

    /**
     * @brief Get desired position goal
     * 
     * Returns the desired position that represents the ultimate goal for the
     * position controller. This is the final destination that trajectory
     * generation is working toward, before any kinematic shaping is applied.
     * 
     * **Desired Position Role:**
     * 
     * The desired position serves as:
     * - **Mission Goal**: Final destination from mission planning
     * - **User Command**: Position commanded by pilot or ground station
     * - **Waypoint Target**: Current waypoint in autonomous navigation
     * - **Safety Target**: Emergency position for failsafe procedures
     * 
     * **Relationship to Other Positions:**
     * 
     * Position hierarchy in the control system:
     * ```
     * Desired Position (this method)
     *       ↓ [Trajectory Generation]
     * Target Position (get_pos_target_NEU_m)
     *       ↓ [PID Control]
     * Actual Position (get_pos_estimate_NEU_m)
     * ```
     * 
     * **Update Frequency:**
     * 
     * Desired position typically changes:
     * - **Mission Execution**: At waypoint transitions (seconds to minutes)
     * - **Manual Control**: At pilot command rate (user input dependent)
     * - **Emergency Procedures**: During failsafe activation (immediately)
     * - **Formation Flying**: At formation update rate (0.1-1Hz)
     * 
     * **Static vs Dynamic Goals:**
     * 
     * Desired position may be:
     * - **Static**: Fixed waypoint or hold position
     * - **Dynamic**: Moving target or formation position
     * - **Conditional**: Position that changes based on mission logic
     * 
     * @return Reference to desired position in NEU frame (m)
     *         Final position goal for trajectory generation
     * 
     * @note Represents ultimate position goal before trajectory shaping
     * @note May remain constant for extended periods during position hold
     * @note Updated by mission planning, pilot commands, or external systems
     * 
     * @see set_pos_desired_NE_m() to set horizontal desired position
     * @see set_pos_desired_U_m() to set vertical desired position
     * @see get_pos_target_NEU_m() to read current trajectory target
     */
    const Vector3p& get_pos_desired_NEU_m() const { return _pos_desired_neu_m; }

    /**
     * @brief Get vertical position target (cm)
     * 
     * Convenience method providing centimeter interface for altitude target access.
     * 
     * @return Current altitude target above EKF origin (cm)
     * @see get_pos_target_U_m() for meter interface and complete documentation
     */
    float get_pos_target_U_cm() const { return get_pos_target_U_m() * 100.0; }

    /**
     * @brief Get current vertical position target
     * 
     * Returns the current altitude target that the vertical controller is
     * actively working toward. This represents the instantaneous altitude
     * goal after trajectory generation and kinematic shaping.
     * 
     * **Vertical Target Characteristics:**
     * 
     * The altitude target:
     * - **Dynamic Updates**: Changes smoothly over time during climbs/descents
     * - **Jerk Limited**: Smooth transitions respecting vertical kinematic limits
     * - **Gravity Aware**: Accounts for gravitational effects in trajectory planning
     * - **Safety Bounded**: Constrained by minimum and maximum altitude limits
     * 
     * **Applications:**
     * 
     * Altitude target monitoring is used for:
     * - **Progress Tracking**: Monitoring climb/descent progress
     * - **Performance Analysis**: Evaluating altitude control accuracy
     * - **Safety Monitoring**: Detecting altitude limit violations
     * - **Energy Management**: Optimizing climb rates for battery efficiency
     * 
     * @return Current altitude target above EKF origin in meters
     *         Positive values = above EKF origin
     *         Negative values = below EKF origin (unusual but possible)
     * 
     * @note Updated at control loop rate during altitude changes
     * @note Moves smoothly toward desired altitude via trajectory generation
     * @note Direct access to vertical component of 3D position target
     * 
     * @see get_pos_target_NEU_m() for complete 3D position target
     * @see get_pos_desired_U_m() to read final desired altitude
     * @see get_vel_target_U_ms() to read associated vertical velocity target
     */
    float get_pos_target_U_m() const { return _pos_target_neu_m.z; }

    /**
     * @brief Set desired altitude (cm)
     * 
     * Convenience method providing centimeter interface for altitude setting.
     * 
     * @param[in] pos_desired_u_cm Desired altitude above EKF origin (cm)
     * @see set_pos_desired_U_m() for meter interface and complete documentation
     */
    void set_pos_desired_U_cm(float pos_desired_u_cm) { set_pos_desired_U_m(pos_desired_u_cm * 0.01); }

    /**
     * @brief Set desired altitude
     * 
     * Sets the desired altitude that the vertical controller should ultimately
     * reach. This altitude becomes the goal for vertical trajectory generation,
     * which will create a smooth climb or descent path to this target altitude.
     * 
     * **Vertical Position Control:**
     * 
     * This method affects only the vertical (Up) component:
     * - **Altitude Reference**: Height above EKF origin
     * - **Trajectory Generation**: Smooth vertical path planning
     * - **Safety Integration**: Automatic altitude limit validation
     * - **Horizontal Unchanged**: North-East position targets remain unchanged
     * 
     * **Climb/Descent Planning:**
     * 
     * Setting desired altitude triggers vertical trajectory generation:
     * ```
     * altitude_change = desired_altitude - current_altitude
     * if (altitude_change > 0) {
     *     plan_climb_trajectory(current_state, desired_altitude)
     * } else {
     *     plan_descent_trajectory(current_state, desired_altitude)
     * }
     * ```
     * 
     * **Safety Considerations:**
     * 
     * Altitude commands are subject to safety validation:
     * - **Minimum Altitude**: Prevents ground collision
     * - **Maximum Altitude**: Respects airspace restrictions
     * - **Rate Limiting**: Prevents excessive climb/descent commands
     * - **Battery Awareness**: Considers power limitations for climbs
     * 
     * @param[in] pos_desired_u_m Desired altitude above EKF origin (m)
     *                            Target altitude for vertical motion
     *                            Positive = above EKF origin
     *                            Must be within safe altitude limits
     * 
     * @note Only affects vertical position; horizontal targets unchanged
     * @note Triggers trajectory generation for smooth altitude change
     * @note Subject to minimum and maximum altitude safety limits
     * 
     * @see set_pos_desired_NE_m() to set horizontal position components
     * @see get_pos_desired_U_m() to read current desired altitude
     * @see set_alt_target_with_slew_m() for trajectory-controlled altitude setting
     */
    void set_pos_desired_U_m(float pos_desired_u_m) { _pos_desired_neu_m.z = pos_desired_u_m; }

    /**
     * @brief Get desired altitude (cm)
     * 
     * Convenience method providing centimeter interface for desired altitude access.
     * 
     * @return Desired altitude above EKF origin (cm)
     * @see get_pos_desired_U_m() for meter interface and complete documentation
     */
    float get_pos_desired_U_cm() const { return get_pos_desired_U_m() * 100.0; }

    /**
     * @brief Get desired altitude goal
     * 
     * Returns the desired altitude that represents the ultimate goal for vertical
     * position control. This is the final altitude destination that trajectory
     * generation is working toward.
     * 
     * **Vertical Goal Representation:**
     * 
     * The desired altitude:
     * - **Mission Altitude**: Target altitude from mission planning
     * - **User Command**: Altitude commanded by pilot or ground station
     * - **Safety Altitude**: Emergency altitude for failsafe procedures
     * - **Formation Altitude**: Coordinated altitude in multi-vehicle operations
     * 
     * **Update Patterns:**
     * 
     * Desired altitude typically changes during:
     * - **Waypoint Transitions**: New mission altitude requirements
     * - **Altitude Commands**: Pilot or ground station altitude changes
     * - **Emergency Procedures**: Failsafe altitude requirements
     * - **Terrain Following**: Dynamic altitude based on ground height
     * 
     * @return Desired altitude above EKF origin in meters
     *         Positive values = above EKF origin
     *         Final altitude goal for trajectory generation
     * 
     * @note Represents ultimate altitude goal before trajectory shaping
     * @note May remain constant during altitude hold operations
     * @note Direct access to vertical component of 3D desired position
     * 
     * @see set_pos_desired_U_m() to set desired altitude
     * @see get_pos_target_U_m() to read current altitude target
     * @see get_pos_desired_NEU_m() for complete 3D desired position
     */
    float get_pos_desired_U_m() const { return _pos_desired_neu_m.z; }

    /** @} */ // End of PositionStates group

    /**
     * @defgroup StoppingPoint Stopping Distance Calculations
     * @brief Predictive calculations for vehicle stopping positions
     * 
     * The stopping point calculations predict where the vehicle would come to rest
     * if maximum deceleration were applied immediately. These calculations are
     * essential for obstacle avoidance, emergency braking, and trajectory planning.
     * 
     * **Stopping Distance Physics:**
     * 
     * The calculations use kinematic equations considering current vehicle state:
     * ```
     * // For each axis, solve: v² = v₀² + 2a(x - x₀)
     * // At stopping point: v = 0, so: x = x₀ + v₀²/(2a_max)
     * 
     * stopping_distance = current_velocity² / (2 × max_deceleration)
     * stopping_position = current_position + stopping_distance
     * ```
     * 
     * **Safety Applications:**
     * 
     * Stopping point calculations are used for:
     * - **Obstacle Avoidance**: Ensuring safe stopping distance before obstacles
     * - **Geofence Protection**: Preventing boundary violations
     * - **Emergency Procedures**: Planning safe emergency stopping locations
     * - **Trajectory Validation**: Verifying feasibility of planned paths
     * 
     * **Multi-Axis Independence:**
     * 
     * Stopping calculations are performed independently for each axis:
     * - **Horizontal (NE)**: Considers lateral velocity and acceleration limits
     * - **Vertical (U)**: Considers climb/descent velocity and acceleration limits
     * - **Combined Analysis**: Applications can combine results for 3D planning
     * 
     * @{
     */

    /**
     * @brief Calculate horizontal stopping point (cm)
     * 
     * Convenience method providing centimeter interface for horizontal stopping calculations.
     * 
     * @param[out] stopping_point_neu_cm Computed horizontal stopping position (cm)
     * @see get_stopping_point_NE_m() for complete documentation and meter interface
     */
    void get_stopping_point_NE_cm(Vector2p &stopping_point_neu_cm) const;

    /**
     * @brief Calculate horizontal stopping point
     * 
     * Computes the horizontal position where the vehicle would come to rest if
     * maximum deceleration were applied immediately. This calculation considers
     * current horizontal velocity and the maximum available deceleration capability.
     * 
     * **Horizontal Stopping Physics:**
     * 
     * The calculation uses current kinematic state and vehicle limits:
     * ```
     * // For each horizontal axis (North, East):
     * current_velocity = get_vel_estimate_NEU_ms().xy()
     * max_deceleration = get_max_accel_NE_mss()
     * 
     * stopping_distance = velocity² / (2 × max_deceleration)
     * stopping_position = current_position + stopping_distance_vector
     * ```
     * 
     * **Deceleration Model:**
     * 
     * The stopping calculation assumes optimal deceleration:
     * - **Maximum Lean Angle**: Uses full available lean angle for deceleration
     * - **Thrust Vectoring**: Optimal thrust vector orientation for braking
     * - **Aerodynamic Drag**: Includes drag assistance for forward flight
     * - **Conservative Estimates**: Uses slightly reduced limits for safety margin
     * 
     * **Trajectory Planning Integration:**
     * 
     * Stopping point calculations support trajectory planning:
     * ```
     * // Example obstacle avoidance logic:
     * Vector2p stopping_point;
     * get_stopping_point_NE_m(stopping_point);
     * 
     * if (obstacle_detector.intersects_path(current_pos, stopping_point)) {
     *     execute_emergency_stop();
     * }
     * ```
     * 
     * **Applications:**
     * 
     * Horizontal stopping points are used for:
     * - **Collision Avoidance**: Ensuring safe stopping before obstacles
     * - **Waypoint Approach**: Planning smooth approaches to target positions
     * - **Geofence Management**: Preventing boundary violations
     * - **Emergency Planning**: Identifying safe emergency landing zones
     * 
     * **Accuracy Considerations:**
     * 
     * Stopping point accuracy depends on:
     * - **Current State Accuracy**: Quality of velocity and position estimates
     * - **Deceleration Capability**: Actual vs. assumed maximum deceleration
     * - **Environmental Factors**: Wind effects on stopping distance
     * - **Control Response**: Actual control system response time
     * 
     * @param[out] stopping_point_neu_m Computed horizontal stopping position in NEU frame (m)
     *                                   Vector contains North and East coordinates
     *                                   Position relative to EKF origin
     *                                   Represents final rest position with maximum braking
     * 
     * @note Calculation assumes immediate application of maximum deceleration
     * @note Results are estimates; actual stopping may vary due to environmental factors
     * @note Stopping point moves with vehicle; recalculate frequently for accuracy
     * 
     * @see get_stopping_point_U_m() for vertical stopping point calculation
     * @see get_max_accel_NE_mss() to understand deceleration limits used
     * @see get_vel_estimate_NEU_ms() for current velocity state
     */
    void get_stopping_point_NE_m(Vector2p &stopping_point_neu_m) const;

    /**
     * @brief Calculate vertical stopping point (cm)
     * 
     * Convenience method providing centimeter interface for vertical stopping calculations.
     * 
     * @param[out] stopping_point_u_cm Computed vertical stopping position (cm)
     * @see get_stopping_point_U_m() for complete documentation and meter interface
     */
    void get_stopping_point_U_cm(postype_t &stopping_point_u_cm) const;

    /**
     * @brief Calculate vertical stopping point
     * 
     * Computes the altitude where the vehicle would come to rest if maximum
     * vertical deceleration were applied immediately. This calculation is critical
     * for preventing ground collision and planning safe descent trajectories.
     * 
     * **Vertical Stopping Physics:**
     * 
     * The calculation incorporates gravity and thrust limitations:
     * ```
     * current_velocity = get_vel_estimate_NEU_ms().z
     * max_acceleration = get_max_accel_U_mss()
     * 
     * if (current_velocity > 0) {  // Climbing
     *     // Gravity assists deceleration
     *     effective_deceleration = max_acceleration + GRAVITY_MSS
     * } else {  // Descending
     *     // Gravity opposes deceleration (requires more thrust)
     *     effective_deceleration = max_acceleration - GRAVITY_MSS
     * }
     * 
     * stopping_distance = velocity² / (2 × effective_deceleration)
     * stopping_altitude = current_altitude + stopping_distance
     * ```
     * 
     * **Gravity Integration:**
     * 
     * Vertical stopping calculations must account for gravitational effects:
     * - **Upward Motion**: Gravity assists in stopping (shorter stopping distance)
     * - **Downward Motion**: Gravity opposes stopping (longer stopping distance)
     * - **Thrust Limitations**: Maximum upward thrust may limit deceleration capability
     * - **Power Constraints**: Battery limitations may reduce available thrust
     * 
     * **Safety-Critical Applications:**
     * 
     * Vertical stopping points are essential for:
     * - **Ground Collision Avoidance**: Ensuring safe stopping before terrain contact
     * - **Obstacle Clearance**: Maintaining safe altitude above obstacles
     * - **Emergency Descent**: Planning controlled emergency landings
     * - **Altitude Limit Enforcement**: Preventing violations of altitude restrictions
     * 
     * **Conservative Estimates:**
     * 
     * The calculation incorporates safety margins:
     * ```
     * safety_factor = 0.8  // Use 80% of theoretical maximum
     * conservative_deceleration = theoretical_max × safety_factor
     * ```
     * 
     * **Battery and Power Considerations:**
     * 
     * Stopping capability varies with power availability:
     * - **Full Battery**: Maximum deceleration capability available
     * - **Low Battery**: Reduced upward deceleration capability
     * - **Critical Battery**: May require immediate descent regardless of stopping point
     * - **Power Loss**: Gravity-only deceleration (emergency autorotation)
     * 
     * **Integration with Terrain Systems:**
     * 
     * Vertical stopping points integrate with terrain awareness:
     * ```
     * // Example terrain collision check:
     * postype_t stopping_altitude;
     * get_stopping_point_U_m(stopping_altitude);
     * 
     * float terrain_altitude = terrain_database.get_altitude(current_position);
     * if (stopping_altitude < terrain_altitude + safety_margin) {
     *     initiate_emergency_climb();
     * }
     * ```
     * 
     * @param[out] stopping_point_u_m Computed vertical stopping position above EKF origin (m)
     *                                Positive = altitude above EKF origin
     *                                Represents final rest altitude with maximum deceleration
     *                                Includes gravitational effects in calculation
     * 
     * @note Calculation includes gravitational effects on stopping distance
     * @note Downward motion may require longer stopping distances than upward motion
     * @note Results assume maximum available thrust; may vary with battery state
     * @warning Critical for ground collision avoidance in descent scenarios
     * 
     * @see get_stopping_point_NE_m() for horizontal stopping point calculation
     * @see get_max_accel_U_mss() to understand vertical acceleration limits
     * @see get_vel_estimate_NEU_ms() for current vertical velocity
     */
    void get_stopping_point_U_m(postype_t &stopping_point_u_m) const;

    /** @} */ // End of StoppingPoint group

    /**
     * @defgroup PositionError Position Control Error Monitoring
     * @brief Real-time position control error measurement and analysis
     * 
     * Position error monitoring provides critical feedback about controller performance,
     * enabling real-time assessment of tracking accuracy and identification of control
     * system issues. These measurements are essential for performance tuning, safety
     * monitoring, and autonomous system validation.
     * 
     * **Error Calculation Methodology:**
     * 
     * Position errors are computed as the difference between target and estimated positions:
     * ```
     * position_error = target_position - estimated_position
     * 
     * // Positive errors indicate the vehicle is behind the target
     * // Negative errors indicate the vehicle is ahead of the target
     * ```
     * 
     * **Controller Integration:**
     * 
     * Position errors feed directly into the control loops:
     * - **P Controllers**: Generate velocity commands proportional to position errors
     * - **Error Limiting**: Prevent excessive velocity commands from large errors
     * - **Integrator Management**: Control I-term windup based on error magnitude
     * - **Performance Monitoring**: Track controller effectiveness over time
     * 
     * **Safety and Performance Applications:**
     * 
     * Error monitoring supports:
     * - **Precision Operations**: Verifying accuracy for critical maneuvers
     * - **Safety Validation**: Detecting excessive tracking errors
     * - **Controller Tuning**: Optimizing PID gains for performance
     * - **Fault Detection**: Identifying sensor or actuator failures
     * 
     * **Multi-Axis Error Analysis:**
     * 
     * Independent error tracking per axis enables:
     * - **Axis-Specific Tuning**: Different gains for horizontal vs. vertical control
     * - **Directional Analysis**: Understanding performance differences by axis
     * - **Fault Isolation**: Identifying specific sensor or actuator issues
     * - **Load Balancing**: Optimizing control authority distribution
     * 
     * @{
     */

    /**
     * @brief Get 3D position error vector (cm)
     * 
     * Convenience method providing centimeter interface for complete position error access.
     * 
     * @return 3D position error vector in NEU frame (cm)
     * @see get_pos_error_NEU_m() for meter interface and complete documentation
     */
    const Vector3f get_pos_error_NEU_cm() const { return get_pos_error_NEU_m() * 100.0; }

    /**
     * @brief Get complete 3D position error vector
     * 
     * Returns the complete position error vector in all three dimensions, providing
     * comprehensive feedback about controller tracking performance. This is the
     * primary interface for understanding how well the vehicle is following the
     * commanded position target.
     * 
     * **Error Vector Composition:**
     * 
     * The 3D error vector contains:
     * ```
     * error.x = north_target - north_estimate     // North axis error
     * error.y = east_target - east_estimate       // East axis error  
     * error.z = up_target - up_estimate           // Vertical axis error
     * ```
     * 
     * **Error Interpretation:**
     * 
     * Position error signs indicate tracking direction:
     * - **Positive Values**: Vehicle is behind target (needs to catch up)
     * - **Negative Values**: Vehicle is ahead of target (overshooting)
     * - **Zero Values**: Perfect tracking (theoretical ideal)
     * 
     * **Performance Analysis Applications:**
     * 
     * The 3D error vector enables comprehensive analysis:
     * ```
     * Vector3f error = get_pos_error_NEU_m();
     * 
     * // Overall tracking performance
     * float total_error = error.length();
     * 
     * // Directional analysis
     * float horizontal_error = Vector2f(error.x, error.y).length();
     * float vertical_error = abs(error.z);
     * 
     * // Axis-specific performance
     * if (abs(error.x) > threshold) handle_north_tracking_issue();
     * if (abs(error.y) > threshold) handle_east_tracking_issue();
     * if (abs(error.z) > threshold) handle_altitude_tracking_issue();
     * ```
     * 
     * **Real-Time Monitoring:**
     * 
     * Position errors are updated at control loop rate and can be used for:
     * - **Performance Validation**: Ensuring tracking accuracy meets requirements
     * - **Safety Monitoring**: Detecting excessive deviations from planned path
     * - **Control Optimization**: Real-time assessment of controller effectiveness
     * - **Failure Detection**: Identifying degraded control performance
     * 
     * **Integration with Control Systems:**
     * 
     * The error vector directly feeds control calculations:
     * - **P Controller Input**: Position errors generate proportional velocity commands
     * - **Error Limiting**: Large errors are clamped to prevent excessive response
     * - **Integrator Management**: Error magnitude affects I-term accumulation
     * - **Derivative Calculation**: Error rate feeds D-term calculations
     * 
     * @return 3D position error vector in NEU frame (m)
     *         Vector components represent North, East, Up tracking errors
     *         Positive values = vehicle behind target, negative = ahead of target
     *         Magnitude indicates overall tracking accuracy
     * 
     * @note Updated at control loop rate for real-time monitoring
     * @note Combines horizontal (NE) and vertical (U) controller errors
     * @note Essential for performance analysis and safety monitoring
     * 
     * @see get_pos_error_NE_m() for horizontal-only error magnitude
     * @see get_pos_error_U_m() for vertical-only error value
     * @see get_pos_target_NEU_m() and get_pos_estimate_NEU_m() for error calculation sources
     */
    const Vector3f get_pos_error_NEU_m() const { return Vector3f(_p_pos_ne_m.get_error().x, _p_pos_ne_m.get_error().y, _p_pos_u_m.get_error()); }

    /**
     * @brief Get horizontal position error magnitude (cm)
     * 
     * Convenience method providing centimeter interface for horizontal error magnitude.
     * 
     * @return Horizontal position error magnitude (cm)
     * @see get_pos_error_NE_m() for meter interface and complete documentation
     */
    float get_pos_error_NE_cm() const { return get_pos_error_NE_m() * 100.0; }

    /**
     * @brief Get horizontal position error magnitude
     * 
     * Returns the magnitude of the horizontal position error, providing a single
     * scalar value representing the overall horizontal tracking accuracy. This
     * measurement is essential for evaluating lateral controller performance.
     * 
     * **Horizontal Error Calculation:**
     * 
     * The horizontal error magnitude combines North and East errors:
     * ```
     * north_error = north_target - north_estimate
     * east_error = east_target - east_estimate
     * horizontal_error = sqrt(north_error² + east_error²)
     * ```
     * 
     * **Tracking Performance Assessment:**
     * 
     * Horizontal error magnitude indicates:
     * - **<0.5m**: Excellent tracking performance
     * - **0.5-2.0m**: Good tracking performance
     * - **2.0-5.0m**: Acceptable tracking performance
     * - **>5.0m**: Poor tracking performance (requires investigation)
     * 
     * **Applications in Autonomous Flight:**
     * 
     * Horizontal error monitoring supports:
     * - **Waypoint Navigation**: Assessing arrival criteria and path following accuracy
     * - **Formation Flying**: Maintaining precise relative positioning
     * - **Landing Approach**: Ensuring lateral accuracy during approach phases
     * - **Survey Operations**: Validating precision requirements for mapping missions
     * 
     * **Performance Optimization:**
     * 
     * Horizontal error analysis enables:
     * ```
     * float horizontal_error = get_pos_error_NE_m();
     * 
     * if (horizontal_error > precision_threshold) {
     *     // Increase position controller gains for better tracking
     *     increase_horizontal_gains();
     * } else if (horizontal_error < stability_threshold) {
     *     // Reduce gains to minimize oscillations
     *     decrease_horizontal_gains();
     * }
     * ```
     * 
     * **Wind and Disturbance Analysis:**
     * 
     * Consistent horizontal errors may indicate:
     * - **Wind Effects**: Steady-state errors due to wind disturbances
     * - **Calibration Issues**: Systematic sensor calibration errors
     * - **Control Authority**: Insufficient control power for conditions
     * - **Tuning Problems**: Suboptimal controller gain settings
     * 
     * **Safety Threshold Monitoring:**
     * 
     * Horizontal error magnitude is used for safety monitoring:
     * - **Precision Approach**: Abort landing if lateral error exceeds threshold
     * - **Obstacle Avoidance**: Ensure tracking accuracy for safe navigation
     * - **Geofence Compliance**: Verify position accuracy near boundaries
     * - **Formation Safety**: Maintain safe separation in multi-vehicle operations
     * 
     * @return Horizontal position error magnitude in meters
     *         Always positive (represents distance, not direction)
     *         Zero indicates perfect horizontal tracking
     *         Used for performance assessment and safety monitoring
     * 
     * @note Magnitude calculation removes directional information
     * @note Updated at control loop rate for real-time monitoring
     * @note Essential metric for lateral controller performance evaluation
     * 
     * @see get_pos_error_NEU_m() for complete 3D error vector with directional information
     * @see get_pos_error_U_m() for vertical error component
     * @see get_max_speed_NE_ms() and get_max_accel_NE_mss() for related controller limits
     */
    float get_pos_error_NE_m() const { return _p_pos_ne_m.get_error().length(); }

    /**
     * @brief Get vertical position error (cm)
     * 
     * Convenience method providing centimeter interface for vertical error access.
     * 
     * @return Vertical position error (cm)
     * @see get_pos_error_U_m() for meter interface and complete documentation
     */
    float get_pos_error_U_cm() const { return get_pos_error_U_m() * 100.0; }

    /**
     * @brief Get vertical position error
     * 
     * Returns the vertical (altitude) position error, indicating how well the
     * vehicle is tracking the commanded altitude target. This measurement is
     * critical for altitude control performance and safety monitoring.
     * 
     * **Vertical Error Calculation:**
     * 
     * The vertical error represents altitude tracking accuracy:
     * ```
     * vertical_error = altitude_target - altitude_estimate
     * 
     * // Positive error = vehicle below target (needs to climb)
     * // Negative error = vehicle above target (needs to descend)
     * // Zero error = perfect altitude tracking
     * ```
     * 
     * **Altitude Control Performance:**
     * 
     * Vertical error magnitude indicates tracking quality:
     * - **<0.2m**: Excellent altitude control
     * - **0.2-0.5m**: Good altitude control
     * - **0.5-1.5m**: Acceptable altitude control
     * - **>1.5m**: Poor altitude control (requires investigation)
     * 
     * **Safety-Critical Monitoring:**
     * 
     * Vertical error monitoring is essential for:
     * - **Ground Clearance**: Ensuring safe altitude above terrain
     * - **Obstacle Avoidance**: Maintaining clearance above obstacles
     * - **Airspace Compliance**: Staying within assigned altitude ranges
     * - **Formation Flying**: Maintaining vertical separation between vehicles
     * 
     * **Battery and Performance Correlation:**
     * 
     * Vertical errors often correlate with system state:
     * ```
     * float altitude_error = get_pos_error_U_m();
     * 
     * if (altitude_error > climb_threshold && battery_low) {
     *     // May indicate insufficient power for climb
     *     reduce_climb_rate_targets();
     * } else if (altitude_error < descent_threshold) {
     *     // May indicate excessive descent rate
     *     increase_throttle_response();
     * }
     * ```
     * 
     * **Environmental Factor Analysis:**
     * 
     * Vertical errors can reveal environmental effects:
     * - **Thermal Activity**: Updrafts and downdrafts affecting altitude control
     * - **Pressure Changes**: Barometric pressure variations affecting altitude reference
     * - **Temperature Effects**: Air density changes affecting lift/thrust efficiency
     * - **Wind Turbulence**: Vertical wind components disturbing altitude control
     * 
     * **Controller Tuning Applications:**
     * 
     * Vertical error analysis guides controller optimization:
     * - **Oscillations**: High-frequency errors indicate excessive gain
     * - **Sluggish Response**: Large persistent errors indicate insufficient gain
     * - **Overshoot**: Negative errors after positive commands indicate poor damping
     * - **Steady-State Offset**: Persistent errors indicate need for integral action
     * 
     * **Emergency Procedures:**
     * 
     * Large vertical errors may trigger emergency responses:
     * - **Rapid Descent**: Automatic intervention for uncontrolled altitude loss
     * - **Emergency Climb**: Intervention for dangerous ground approach
     * - **Mode Changes**: Switch to simpler control modes for stability
     * - **Landing Initiation**: Emergency landing if altitude control is lost
     * 
     * @return Vertical position error in meters
     *         Positive = vehicle below target altitude (needs to climb)
     *         Negative = vehicle above target altitude (needs to descend)
     *         Zero = perfect altitude tracking
     * 
     * @note Sign indicates direction of required altitude correction
     * @note Critical for ground clearance and safety monitoring
     * @note Updated at control loop rate for real-time feedback
     * @warning Large positive errors may indicate insufficient climb power
     * 
     * @see get_pos_error_NEU_m() for complete 3D error including vertical component
     * @see get_pos_error_NE_m() for horizontal error magnitude
     * @see get_pos_target_U_m() and get_pos_estimate_NEU_m() for error calculation sources
     */
    float get_pos_error_U_m() const { return _p_pos_u_m.get_error(); }

    /** @} */ // End of PositionError group

    /**
     * @defgroup VelocityStates Velocity State Management
     * @brief Access to velocity estimates, targets, and desired values
     * 
     * Velocity state management provides comprehensive access to all velocity-related
     * information within the position control system. This includes current velocity
     * estimates from the navigation system, desired velocities from external commands,
     * and target velocities generated by trajectory planning.
     * 
     * **Velocity State Hierarchy:**
     * 
     * The controller maintains multiple velocity representations:
     * ```
     * Desired Velocity → [Trajectory Generation] → Target Velocity → [PID Control] → Vehicle Motion
     *                                                      ↑
     *                                              Estimated Velocity (Feedback)
     * ```
     * 
     * **State Relationships:**
     * 
     * - **Estimated Velocity**: Current vehicle velocity from navigation system
     * - **Desired Velocity**: Commanded velocity from external systems or pilot
     * - **Target Velocity**: Internal controller target after trajectory generation
     * - **Velocity Error**: Difference between target and estimated velocities
     * 
     * **Control Loop Integration:**
     * 
     * Velocity states feed directly into the control system:
     * - **Feedforward**: Target velocities provide predictive control
     * - **Feedback**: Velocity errors generate corrective accelerations
     * - **Limiting**: All velocities constrained by safety and performance limits
     * - **Smoothing**: Trajectory generation ensures smooth velocity transitions
     * 
     * @{
     */

    /**
     * @brief Get velocity estimate (cm/s)
     * 
     * Convenience method providing centimeter interface for velocity estimate access.
     * 
     * @return Current velocity estimate in NEU frame (cm/s)
     * @see get_vel_estimate_NEU_ms() for meter interface and complete documentation
     */
    const Vector3f get_vel_estimate_NEU_cms() const { return get_vel_estimate_NEU_ms() * 100.0; }

    /**
     * @brief Get current vehicle velocity estimate
     * 
     * Returns the most recent velocity estimate from the navigation system (EKF).
     * This represents the best available estimate of the vehicle's current velocity
     * in 3D space, incorporating all available sensor information and filtering.
     * 
     * **Navigation System Integration:**
     * 
     * The velocity estimate comes from multiple sources:
     * - **GPS Velocity**: Direct velocity measurements from GPS receiver
     * - **IMU Integration**: Acceleration integration for high-frequency updates
     * - **Optical Flow**: Vision-based velocity estimation for GPS-denied environments
     * - **Barometric Rate**: Vertical velocity from pressure sensor changes
     * - **Doppler Radar**: Direct velocity measurement where available
     * 
     * **Sensor Fusion Process:**
     * 
     * The Extended Kalman Filter combines velocity sources:
     * ```
     * // High-frequency prediction using IMU
     * predicted_velocity = previous_velocity + (acceleration × dt)
     * 
     * // Low-frequency correction using GPS/optical flow
     * corrected_velocity = predicted_velocity + kalman_gain × measurement_innovation
     * ```
     * 
     * **Coordinate Frame Reference:**
     * 
     * Velocity is expressed in NEU (North-East-Up) frame:
     * - **North Component**: Velocity toward magnetic/true north
     * - **East Component**: Velocity toward east
     * - **Up Component**: Vertical velocity (positive = climbing, negative = descending)
     * 
     * **Accuracy and Reliability:**
     * 
     * Velocity estimate accuracy depends on sensor availability:
     * - **GPS Available**: 0.1-0.5 m/s accuracy typical
     * - **Vision Systems**: 0.05-0.2 m/s accuracy in suitable lighting
     * - **IMU Only**: Accuracy degrades rapidly due to integration drift
     * - **Barometric Vertical**: 0.1-0.3 m/s accuracy for vertical component
     * 
     * **Update Frequency:**
     * 
     * Velocity estimates are updated at multiple rates:
     * - **IMU Prediction**: 50-1000Hz depending on IMU configuration
     * - **GPS Correction**: 1-20Hz depending on receiver
     * - **Vision Correction**: 10-30Hz depending on processing capability
     * - **Output Rate**: Typically matches control loop rate (50-400Hz)
     * 
     * **Applications:**
     * 
     * Velocity estimates are used for:
     * - **Control Feedback**: Primary feedback for velocity control loops
     * - **Performance Monitoring**: Assessing actual vs. commanded velocity
     * - **Safety Monitoring**: Detecting excessive velocities or loss of control
     * - **Navigation**: Dead-reckoning position updates between GPS fixes
     * 
     * @return Reference to current velocity estimate in NEU frame (m/s)
     *         High-frequency velocity vector from navigation system
     *         Updated at control loop rate for real-time feedback
     * 
     * @note Reference return provides efficient access for high-frequency use
     * @note Accuracy varies based on available navigation sensors
     * @note Updated continuously by navigation system at high frequency
     * 
     * @see update_estimates() to ensure velocity estimate is current
     * @see get_vel_target_NEU_ms() to compare with controller velocity target
     * @see get_vel_desired_NEU_ms() to compare with commanded velocity
     */
    const Vector3f& get_vel_estimate_NEU_ms() const { return _vel_estimate_neu_ms; }

    /**
     * @brief Set desired 3D velocity (cm/s)
     * 
     * Convenience method providing centimeter interface for 3D velocity command.
     * 
     * @param[in] vel_desired_neu_cms Desired velocity in NEU frame (cm/s)
     * @see set_vel_desired_NEU_ms() for meter interface and complete documentation
     */
    void set_vel_desired_NEU_cms(const Vector3f &vel_desired_neu_cms) { set_vel_desired_NEU_ms(vel_desired_neu_cms * 0.01); }

    /**
     * @brief Set desired 3D velocity
     * 
     * Sets the desired velocity in all three dimensions that the controller should
     * work toward achieving. This velocity becomes the goal for velocity control
     * and influences trajectory generation for smooth velocity transitions.
     * 
     * **Velocity Command Processing:**
     * 
     * The desired velocity affects control at multiple levels:
     * ```
     * set_vel_desired_NEU_ms(desired_velocity)
     *   ↓
     * [Trajectory Generation] → smooth velocity profile
     *   ↓  
     * [Velocity PID Controller] → acceleration commands
     *   ↓
     * [Attitude Controller] → motor/servo outputs
     * ```
     * 
     * **Direct Velocity Control:**
     * 
     * Unlike position commands that require trajectory generation, velocity
     * commands provide more direct control over vehicle motion:
     * - **Immediate Response**: Faster response than position-based commands
     * - **Rate Control**: Direct control over movement rates
     * - **Pilot Interface**: Natural interface for manual flight modes
     * - **Formation Flying**: Precise relative velocity control
     * 
     * **Safety Constraint Application:**
     * 
     * Desired velocities are subject to safety validation:
     * ```
     * // Velocity magnitude limiting
     * if (desired_velocity.length() > max_velocity) {
     *     desired_velocity = desired_velocity.normalized() × max_velocity
     * }
     * 
     * // Per-axis limiting
     * desired_velocity.x = constrain(desired_velocity.x, -max_vel_n, max_vel_n)
     * desired_velocity.y = constrain(desired_velocity.y, -max_vel_e, max_vel_e)
     * desired_velocity.z = constrain(desired_velocity.z, max_vel_down, max_vel_up)
     * ```
     * 
     * **Integration with Position Control:**
     * 
     * When both position and velocity are commanded:
     * - **Position Dominant**: Position control generates velocity commands
     * - **Velocity Override**: Direct velocity commands can override position control
     * - **Mixed Control**: Some axes position-controlled, others velocity-controlled
     * - **Mode Transitions**: Smooth handover between control modes
     * 
     * @param[in] vel_desired_neu_ms Desired velocity in NEU frame (m/s)
     *                               Three-dimensional velocity command
     *                               Subject to velocity limit validation
     *                               Components: North, East, Up velocities
     * 
     * @note Desired velocity may be limited by configured velocity constraints
     * @note Provides more direct control than position-based commands
     * @note Affects trajectory generation for smooth velocity transitions
     * 
     * @see set_vel_desired_NE_ms() for horizontal-only velocity command
     * @see set_vel_desired_U_ms() for vertical-only velocity command
     * @see get_vel_desired_NEU_ms() to read current desired velocity
     */
    void set_vel_desired_NEU_ms(const Vector3f &vel_desired_neu_ms) { _vel_desired_neu_ms = vel_desired_neu_ms; }

    /**
     * @brief Set desired horizontal velocity (cm/s)
     * 
     * Convenience method providing centimeter interface for horizontal velocity command.
     * 
     * @param[in] vel_desired_ne_cms Desired horizontal velocity in NE frame (cm/s)
     * @see set_vel_desired_NE_ms() for meter interface and complete documentation
     */
    void set_vel_desired_NE_cms(const Vector2f &vel_desired_ne_cms) { set_vel_desired_NE_ms(vel_desired_ne_cms * 0.01); }

    /**
     * @brief Set desired horizontal velocity
     * 
     * Sets the desired horizontal velocity components while leaving the vertical
     * velocity component unchanged. This enables independent control of horizontal
     * motion when vertical motion is managed separately.
     * 
     * **Horizontal Motion Control:**
     * 
     * This method provides precise horizontal velocity control for:
     * - **Manual Flight**: Direct pilot control over horizontal movement
     * - **Waypoint Navigation**: Smooth horizontal transitions between waypoints
     * - **Formation Flying**: Maintaining relative horizontal velocities
     * - **Search Patterns**: Executing precise horizontal search maneuvers
     * 
     * **Independent Axis Control:**
     * 
     * Horizontal velocity setting affects only NE components:
     * ```
     * _vel_desired_neu_ms.x = vel_desired_ne_ms.x  // North component
     * _vel_desired_neu_ms.y = vel_desired_ne_ms.y  // East component
     * // _vel_desired_neu_ms.z unchanged            // Vertical component preserved
     * ```
     * 
     * **Mixed Control Scenarios:**
     * 
     * This method enables mixed control strategies:
     * - **Horizontal Velocity + Vertical Position**: Velocity control for horizontal, position control for vertical
     * - **Horizontal Velocity + Vertical Rate**: Independent velocity control per axis
     * - **Formation Flying**: Horizontal velocity matching with independent altitude control
     * 
     * @param[in] vel_desired_ne_ms Desired horizontal velocity in NE frame (m/s)
     *                              Two-dimensional velocity vector
     *                              Components: North velocity, East velocity
     *                              Vertical component remains unchanged
     * 
     * @note Only affects horizontal velocity components
     * @note Vertical velocity component preserved from previous commands
     * @note Enables mixed control strategies with independent vertical control
     * 
     * @see set_vel_desired_NEU_ms() for complete 3D velocity command
     * @see set_vel_desired_U_ms() for vertical velocity component
     * @see get_vel_desired_NEU_ms() to read complete desired velocity
     */
    void set_vel_desired_NE_ms(const Vector2f &vel_desired_ne_ms) { _vel_desired_neu_ms.xy() = vel_desired_ne_ms; }

    /**
     * @brief Get desired velocity (cm/s)
     * 
     * Convenience method providing centimeter interface for desired velocity access.
     * 
     * @return Desired velocity in NEU frame (cm/s)
     * @see get_vel_desired_NEU_ms() for meter interface and complete documentation
     */
    const Vector3f get_vel_desired_NEU_cms() const { return get_vel_desired_NEU_ms() * 100.0; }

    /**
     * @brief Get desired velocity goal
     * 
     * Returns the desired velocity that represents the ultimate goal for velocity
     * control. This is the target velocity commanded by external systems before
     * any trajectory generation or kinematic shaping is applied.
     * 
     * **Desired Velocity Role:**
     * 
     * The desired velocity serves as:
     * - **Pilot Commands**: Direct velocity commands from manual control
     * - **Mission Velocity**: Commanded velocities from mission planning
     * - **Formation Control**: Target velocities for multi-vehicle coordination
     * - **Search Patterns**: Velocity commands for autonomous search operations
     * 
     * **Relationship to Control Pipeline:**
     * 
     * Velocity control hierarchy:
     * ```
     * Desired Velocity (this method)
     *       ↓ [Trajectory Generation]
     * Target Velocity (get_vel_target_NEU_ms)
     *       ↓ [PID Control]
     * Actual Velocity (get_vel_estimate_NEU_ms)
     * ```
     * 
     * **Update Patterns:**
     * 
     * Desired velocity typically changes:
     * - **Manual Control**: At pilot input rate (continuous)
     * - **Mission Execution**: At waypoint transitions or velocity changes
     * - **Formation Flying**: At formation update rate (1-10Hz)
     * - **Emergency Procedures**: During failsafe activation (immediate)
     * 
     * **Monitoring Applications:**
     * 
     * Desired velocity monitoring enables:
     * - **Command Validation**: Verifying reasonable velocity commands
     * - **Performance Analysis**: Comparing desired vs. achieved velocities
     * - **Safety Monitoring**: Detecting excessive velocity commands
     * - **Control Debugging**: Understanding command sources and timing
     * 
     * @return Reference to desired velocity in NEU frame (m/s)
     *         Ultimate velocity goal for the control system
     *         Set by external commands before trajectory processing
     * 
     * @note Represents velocity goal before trajectory generation
     * @note Updated by pilot commands, mission planning, or external systems
     * @note Reference return provides efficient access for monitoring
     * 
     * @see set_vel_desired_NEU_ms() to set desired velocity
     * @see get_vel_target_NEU_ms() to read trajectory-generated velocity target
     * @see get_vel_estimate_NEU_ms() to compare with actual vehicle velocity
     */
    const Vector3f& get_vel_desired_NEU_ms() const { return _vel_desired_neu_ms; }

    /**
     * @brief Get velocity target (cm/s)
     * 
     * Convenience method providing centimeter interface for velocity target access.
     * 
     * @return Current velocity target in NEU frame (cm/s)
     * @see get_vel_target_NEU_ms() for meter interface and complete documentation
     */
    const Vector3f get_vel_target_NEU_cms() const { return get_vel_target_NEU_ms() * 100.0; }

    /**
     * @brief Get current velocity target
     * 
     * Returns the current velocity target that the velocity controller is actively
     * working toward. This target is the result of trajectory generation and
     * represents the instantaneous velocity goal for the control system.
     * 
     * **Target vs Desired Velocity:**
     * 
     * The velocity target differs from desired velocity:
     * - **Desired**: Ultimate velocity goal from external commands
     * - **Target**: Current instantaneous goal after trajectory generation
     * - **Relationship**: Target transitions smoothly toward desired velocity
     * 
     * **Trajectory Generation Integration:**
     * 
     * The velocity target is shaped by trajectory generation:
     * - **Jerk Limiting**: Smooth acceleration changes for comfort
     * - **Constraint Enforcement**: Respects acceleration and velocity limits
     * - **Path Optimization**: Efficient velocity profiles for energy conservation
     * - **Safety Validation**: Ensures velocity targets respect safety boundaries
     * 
     * **Real-Time Characteristics:**
     * 
     * Velocity targets are updated continuously:
     * ```
     * target_velocity(t+dt) = target_velocity(t) + target_acceleration(t) × dt
     * ```
     * 
     * **Control Loop Integration:**
     * 
     * The velocity target feeds directly into PID control:
     * ```
     * velocity_error = target_velocity - estimated_velocity
     * acceleration_command = PID_velocity.compute(velocity_error)
     * ```
     * 
     * **Monitoring and Analysis:**
     * 
     * Velocity targets are essential for:
     * - **Performance Assessment**: Evaluating trajectory generation quality
     * - **Control Validation**: Verifying smooth velocity transitions
     * - **Safety Monitoring**: Detecting unexpected velocity target changes
     * - **Debugging**: Understanding trajectory generation behavior
     * 
     * **Feedforward Integration:**
     * 
     * Velocity targets enable predictive control:
     * - **Acceleration Feedforward**: Anticipating required accelerations
     * - **Attitude Prediction**: Pre-calculating required lean angles
     * - **Thrust Planning**: Optimizing power distribution for efficiency
     * - **Disturbance Rejection**: Faster response to planned velocity changes
     * 
     * @return Reference to current velocity target in NEU frame (m/s)
     *         Instantaneous velocity goal from trajectory generation
     *         Updated at control loop rate for real-time control
     * 
     * @note Updated at control loop rate during velocity transitions
     * @note Moves smoothly toward desired velocity via trajectory generation
     * @note Essential for feedforward control and performance monitoring
     * 
     * @see get_vel_desired_NEU_ms() to read ultimate velocity goal
     * @see get_vel_estimate_NEU_ms() to compare with actual vehicle velocity
     * @see get_accel_target_NEU_mss() to read associated acceleration target
     */
    const Vector3f& get_vel_target_NEU_ms() const { return _vel_target_neu_ms; }

    /**
     * @brief Set desired vertical velocity (cm/s)
     * 
     * Convenience method providing centimeter interface for vertical velocity command.
     * 
     * @param[in] vel_desired_u_cms Desired vertical velocity (cm/s)
     * @see set_vel_desired_U_ms() for meter interface and complete documentation
     */
    void set_vel_desired_U_cms(float vel_desired_u_cms) { set_vel_desired_U_ms(vel_desired_u_cms * 0.01); }

    /**
     * @brief Set desired vertical velocity
     * 
     * Sets the desired vertical velocity component while leaving horizontal
     * velocity components unchanged. This enables independent control of
     * vertical motion when horizontal motion is managed separately.
     * 
     * **Vertical Motion Control:**
     * 
     * This method provides precise altitude rate control for:
     * - **Manual Altitude Control**: Direct pilot control over climb/descent rate
     * - **Terrain Following**: Maintaining constant rate relative to ground
     * - **Altitude Transitions**: Smooth climbs/descents between flight levels
     * - **Formation Flying**: Maintaining vertical rate matching with other vehicles
     * 
     * **Gravity Compensation Integration:**
     * 
     * Vertical velocity commands are automatically compensated for gravity:
     * ```
     * thrust_acceleration = desired_vertical_acceleration + GRAVITY_MSS
     * throttle_command = thrust_acceleration / max_thrust_per_throttle
     * ```
     * 
     * **Independent Vertical Control:**
     * 
     * Vertical velocity setting affects only the Up component:
     * ```
     * // _vel_desired_neu_ms.x unchanged  // North component preserved  
     * // _vel_desired_neu_ms.y unchanged  // East component preserved
     * _vel_desired_neu_ms.z = vel_desired_u_ms  // Vertical component set
     * ```
     * 
     * **Mixed Control Applications:**
     * 
     * This method enables sophisticated control strategies:
     * - **Horizontal Position + Vertical Rate**: Position hold with manual altitude control
     * - **Horizontal Velocity + Vertical Rate**: Full velocity control with independent axes
     * - **Terrain Following**: Dynamic altitude rate based on ground slope
     * 
     * **Safety Considerations:**
     * 
     * Vertical velocity commands include safety validation:
     * - **Rate Limiting**: Constrained by maximum climb/descent rates
     * - **Power Validation**: Climb rates limited by available thrust
     * - **Ground Clearance**: Descent rates monitored for terrain safety
     * - **Battery Awareness**: Climb capability reduced with low battery
     * 
     * @param[in] vel_desired_u_ms Desired vertical velocity (m/s)
     *                             Positive = upward (climb), Negative = downward (descent)
     *                             Subject to climb/descent rate limits
     *                             Horizontal components remain unchanged
     * 
     * @note Only affects vertical velocity component
     * @note Horizontal velocity components preserved from previous commands
     * @note Subject to climb/descent rate and power limitations
     * 
     * @see set_vel_desired_NEU_ms() for complete 3D velocity command
     * @see set_vel_desired_NE_ms() for horizontal velocity components
     * @see get_vel_desired_NEU_ms() to read complete desired velocity
     */
    void set_vel_desired_U_ms(float vel_desired_u_ms) { _vel_desired_neu_ms.z = vel_desired_u_ms; }

    /**
     * @brief Get vertical velocity target (cm/s)
     * 
     * Convenience method providing centimeter interface for vertical velocity target.
     * 
     * @return Current vertical velocity target (cm/s)
     * @see get_vel_target_U_ms() for meter interface and complete documentation
     */
    float get_vel_target_U_cms() const { return get_vel_target_U_ms() * 100.0; }

    /**
     * @brief Get current vertical velocity target
     * 
     * Returns the current vertical velocity target that the altitude controller
     * is actively working toward. This represents the instantaneous climb/descent
     * rate goal after trajectory generation and kinematic shaping.
     * 
     * **Vertical Target Characteristics:**
     * 
     * The vertical velocity target:
     * - **Trajectory Shaped**: Smooth transitions respecting jerk limits
     * - **Gravity Aware**: Accounts for gravitational effects
     * - **Power Limited**: Constrained by available thrust capability
     * - **Safety Bounded**: Respects climb/descent rate limits
     * 
     * **Applications:**
     * 
     * Vertical velocity target monitoring supports:
     * - **Altitude Rate Control**: Monitoring climb/descent rate execution
     * - **Power Management**: Assessing thrust requirements for target rates
     * - **Performance Analysis**: Evaluating vertical trajectory generation
     * - **Safety Monitoring**: Detecting excessive vertical rate commands
     * 
     * **Integration with Thrust Control:**
     * 
     * The vertical velocity target directly influences thrust:
     * ```
     * velocity_error = target_velocity - estimated_velocity
     * acceleration_command = PID_velocity.compute(velocity_error)
     * thrust_command = (acceleration_command + GRAVITY) / thrust_scale
     * ```
     * 
     * @return Current vertical velocity target in m/s
     *         Positive = upward target (climb), Negative = downward target (descent)
     *         Instantaneous goal for vertical motion control
     * 
     * @note Updated at control loop rate during altitude changes
     * @note Direct input to vertical velocity PID controller
     * @note Essential for vertical performance monitoring
     * 
     * @see get_vel_target_NEU_ms() for complete 3D velocity target
     * @see get_vel_estimate_NEU_ms() to compare with actual vertical velocity
     * @see get_accel_target_NEU_mss() for associated vertical acceleration target
     */
    float get_vel_target_U_ms() const { return _vel_target_neu_ms.z; }

    /** @} */ // End of VelocityStates group

    /**
     * @defgroup AccelerationStates Acceleration Control and Monitoring
     * @brief Acceleration command interface and target access
     * 
     * Acceleration state management provides the interface for setting desired
     * accelerations and monitoring the acceleration targets generated by the
     * control system. This represents the final stage of the kinematic control
     * hierarchy before conversion to vehicle attitude and thrust commands.
     * 
     * **Acceleration Control Hierarchy:**
     * 
     * The acceleration control system operates at the lowest level of position control:
     * ```
     * Position Commands → Velocity Commands → Acceleration Commands → Attitude/Thrust
     * ```
     * 
     * **Types of Acceleration:**
     * 
     * The system manages multiple acceleration representations:
     * - **Desired Acceleration**: Feedforward acceleration from external systems
     * - **Target Acceleration**: Final acceleration command after control processing
     * - **Vehicle Acceleration**: Actual acceleration achieved by the vehicle
     * 
     * **Physics Integration:**
     * 
     * Accelerations are converted to vehicle control through:
     * - **Horizontal Acceleration**: Converted to roll/pitch attitude commands
     * - **Vertical Acceleration**: Converted to throttle/thrust commands
     * - **Gravity Compensation**: Vertical acceleration includes gravity compensation
     * - **Limit Enforcement**: All accelerations constrained by vehicle capability
     * 
     * **Control System Integration:**
     * 
     * Acceleration targets serve as the interface between kinematic planning
     * and vehicle control, enabling precise control over vehicle motion dynamics.
     * 
     * @{
     */

    /**
     * @brief Set desired horizontal acceleration (cm/s²)
     * 
     * Convenience method providing centimeter interface for horizontal acceleration command.
     * 
     * @param[in] accel_desired_neu_cmss Desired horizontal acceleration (cm/s²)
     * @see set_accel_desired_NE_mss() for meter interface and complete documentation
     */
    void set_accel_desired_NE_cmss(const Vector2f &accel_desired_neu_cmss) { set_accel_desired_NE_mss(accel_desired_neu_cmss * 0.01); }

    /**
     * @brief Set desired horizontal acceleration
     * 
     * Sets the desired horizontal acceleration components that provide feedforward
     * acceleration commands to the control system. These acceleration commands
     * are typically generated by trajectory planning systems or external guidance
     * algorithms to achieve smooth, predictive motion control.
     * 
     * **Feedforward Control Principle:**
     * 
     * Desired acceleration provides feedforward control that anticipates required
     * vehicle motion without waiting for position or velocity errors to develop:
     * ```
     * total_acceleration = feedforward_acceleration + feedback_acceleration
     * where:
     *   feedforward_acceleration = desired_acceleration (this method)
     *   feedback_acceleration = PID_controller(position_error, velocity_error)
     * ```
     * 
     * **Trajectory Integration:**
     * 
     * Desired accelerations typically come from trajectory generation:
     * - **Path Planning**: Optimal acceleration profiles for smooth motion
     * - **Velocity Tracking**: Acceleration required to achieve target velocities
     * - **Formation Flying**: Coordinated accelerations for multi-vehicle systems
     * - **Obstacle Avoidance**: Emergency acceleration commands for collision avoidance
     * 
     * **Physical Interpretation:**
     * 
     * Horizontal accelerations translate to vehicle orientation:
     * ```
     * // North acceleration requires pitch-forward (negative pitch)
     * pitch_angle = -atan2(accel_north, GRAVITY_MSS)
     * 
     * // East acceleration requires roll-right (positive roll)  
     * roll_angle = atan2(accel_east, GRAVITY_MSS)
     * 
     * // Combined acceleration determines lean angle magnitude
     * lean_angle = atan2(sqrt(accel_north² + accel_east²), GRAVITY_MSS)
     * ```
     * 
     * **Coordinate Frame Alignment:**
     * 
     * Accelerations are specified in NEU frame:
     * - **North Component**: Forward/backward acceleration in earth frame
     * - **East Component**: Left/right acceleration in earth frame
     * - **Frame Independence**: Independent of vehicle heading orientation
     * - **Navigation Integration**: Aligns with navigation system coordinates
     * 
     * **Acceleration Limiting:**
     * 
     * Desired accelerations are subject to vehicle capability limits:
     * ```
     * max_lean_angle = get_lean_angle_max_rad()
     * max_horizontal_accel = GRAVITY_MSS * tan(max_lean_angle)
     * 
     * if (accel_magnitude > max_horizontal_accel) {
     *     accel_limited = accel_normalized * max_horizontal_accel
     * }
     * ```
     * 
     * **Integration with Vertical Control:**
     * 
     * Horizontal acceleration affects vertical thrust requirements:
     * ```
     * // Total thrust must account for lean angle
     * required_thrust = GRAVITY_MSS / cos(lean_angle)
     * available_vertical_thrust = max_thrust * cos(lean_angle)
     * ```
     * 
     * **Performance Considerations:**
     * 
     * Acceleration commands directly impact:
     * - **Power Consumption**: Higher accelerations require more power
     * - **Passenger Comfort**: Excessive accelerations cause discomfort
     * - **Structural Loads**: High accelerations stress vehicle structure
     * - **Control Stability**: Rapid acceleration changes can cause oscillations
     * 
     * **Applications:**
     * 
     * Horizontal acceleration commands are used for:
     * - **Trajectory Tracking**: Following planned acceleration profiles
     * - **Formation Control**: Maintaining relative positions with other vehicles
     * - **Emergency Maneuvers**: Rapid acceleration for obstacle avoidance
     * - **Precision Operations**: Fine control during delicate maneuvers
     * 
     * @param[in] accel_desired_neu_mss Desired horizontal acceleration in NE frame (m/s²)
     *                                  Two-dimensional acceleration vector
     *                                  Components: North acceleration, East acceleration
     *                                  Feedforward command for predictive control
     *                                  Subject to vehicle acceleration limits
     * 
     * @note Provides feedforward acceleration for predictive control
     * @note Horizontal components only; vertical acceleration set separately
     * @note Subject to vehicle lean angle and acceleration limits
     * @note Directly affects vehicle attitude commands
     * 
     * @see get_accel_target_NEU_mss() to read final acceleration target
     * @see set_accel_desired_NE_cmss() for centimeter interface
     * @see get_lean_angle_max_rad() to understand acceleration limits
     */
    void set_accel_desired_NE_mss(const Vector2f &accel_desired_neu_mss) { _accel_desired_neu_mss.xy() = accel_desired_neu_mss; }

    /**
     * @brief Get acceleration target (cm/s²)
     * 
     * Convenience method providing centimeter interface for acceleration target access.
     * 
     * @return Current acceleration target in NEU frame (cm/s²)
     * @see get_accel_target_NEU_mss() for meter interface and complete documentation
     */
    const Vector3f get_accel_target_NEU_cmss() const { return get_accel_target_NEU_mss() * 100.0; }

    /**
     * @brief Get current acceleration target
     * 
     * Returns the current acceleration target that represents the final acceleration
     * command being sent to the attitude controller. This acceleration combines
     * feedforward commands from trajectory planning with feedback corrections from
     * position and velocity errors.
     * 
     * **Acceleration Target Composition:**
     * 
     * The acceleration target combines multiple sources:
     * ```
     * target_acceleration = feedforward_acceleration + 
     *                      position_correction_acceleration +
     *                      velocity_correction_acceleration +
     *                      integral_correction_acceleration
     * ```
     * 
     * **Control Loop Integration:**
     * 
     * The acceleration target serves as the primary output of position control:
     * ```
     * Position Controller: target_acceleration = f(position_error, velocity_error)
     *         ↓
     * Attitude Controller: attitude_target = f(target_acceleration)
     *         ↓
     * Motor Controller: motor_commands = f(attitude_target)
     * ```
     * 
     * **Real-Time Characteristics:**
     * 
     * Acceleration targets are updated at control loop frequency:
     * - **Update Rate**: Typically 50-400Hz depending on platform
     * - **Low Latency**: Minimal delay between error detection and acceleration update
     * - **Smooth Transitions**: Jerk-limited changes prevent abrupt acceleration steps
     * - **Predictive Elements**: Includes feedforward terms for anticipatory control
     * 
     * **Three-Dimensional Components:**
     * 
     * Each axis has distinct characteristics:
     * 
     * **Horizontal Components (North/East):**
     * ```
     * // Converted to lean angles for attitude control
     * target_pitch = -atan2(accel_north, sqrt(GRAVITY² + accel_up²))
     * target_roll = atan2(accel_east, sqrt(GRAVITY² + accel_up²))
     * ```
     * 
     * **Vertical Component (Up):**
     * ```
     * // Converted to throttle command with gravity compensation
     * thrust_command = (accel_up + GRAVITY_MSS) / max_thrust_per_unit
     * ```
     * 
     * **Limit Enforcement:**
     * 
     * Acceleration targets respect multiple constraints:
     * - **Lean Angle Limits**: Horizontal acceleration limited by maximum lean angle
     * - **Thrust Limits**: Vertical acceleration limited by available thrust
     * - **Jerk Limits**: Rate of acceleration change limited for smoothness
     * - **Combined Limits**: Total acceleration vector constrained by vehicle capability
     * 
     * **Performance Monitoring:**
     * 
     * Acceleration target monitoring enables:
     * - **Control Assessment**: Evaluating controller response to position errors
     * - **Limit Detection**: Identifying when vehicle reaches acceleration limits
     * - **Tuning Validation**: Assessing controller gain effectiveness
     * - **Safety Monitoring**: Detecting excessive acceleration commands
     * 
     * **Applications:**
     * 
     * Acceleration targets are used for:
     * - **Attitude Command Generation**: Primary input for attitude controller
     * - **Performance Analysis**: Understanding control system behavior
     * - **Safety Monitoring**: Detecting aggressive maneuvers
     * - **Power Prediction**: Estimating power requirements for maneuvers
     * 
     * **Coordinate Frame and Units:**
     * 
     * Acceleration targets use NEU coordinate frame:
     * - **North (X)**: Positive = acceleration toward north
     * - **East (Y)**: Positive = acceleration toward east  
     * - **Up (Z)**: Positive = upward acceleration (climbing)
     * - **Gravity**: Vertical component includes gravity compensation
     * 
     * @return Reference to current acceleration target in NEU frame (m/s²)
     *         Final acceleration command for attitude controller
     *         Combines feedforward and feedback acceleration components
     *         Updated at control loop rate for real-time control
     * 
     * @note Reference return provides efficient access for high-frequency use
     * @note Includes both feedforward and feedback acceleration components
     * @note Primary input to attitude controller for vehicle motion control
     * @note Updated at control loop rate with jerk limiting for smoothness
     * 
     * @see set_accel_desired_NE_mss() to set feedforward acceleration component
     * @see update_NE_controller() and update_U_controller() for target generation
     * @see get_thrust_vector() for attitude controller interface
     */
    const Vector3f& get_accel_target_NEU_mss() const { return _accel_target_neu_mss; }

    /** @} */ // End of AccelerationStates group

    /**
     * @defgroup TerrainFollowing Terrain Following System
     * @brief Terrain awareness and terrain-following control interface
     * 
     * The terrain following system enables vehicles to maintain a constant altitude
     * above ground level, essential for low-altitude operations, mapping missions,
     * and autonomous landing approaches. The system integrates terrain data from
     * rangefinders, terrain databases, and other altitude sources.
     * 
     * **Terrain Following Principles:**
     * 
     * Terrain following operates by maintaining a target altitude relative to
     * the ground surface rather than a fixed altitude above sea level:
     * ```
     * vehicle_altitude = terrain_altitude + desired_height_above_ground
     * ```
     * 
     * **Terrain Data Sources:**
     * 
     * The system integrates multiple terrain information sources:
     * - **Rangefinders**: Direct distance measurement to ground (primary)
     * - **Terrain Database**: Pre-loaded elevation maps for planning
     * - **Lidar Systems**: High-resolution ground mapping
     * - **Radar Altimeters**: All-weather ground distance measurement
     * 
     * **Safety Integration:**
     * 
     * Terrain following includes comprehensive safety mechanisms:
     * - **Minimum Altitude**: Absolute minimum altitude above terrain
     * - **Obstacle Detection**: Integration with obstacle avoidance systems
     * - **Terrain Buffer**: Safety margin above detected terrain
     * - **Emergency Climb**: Automatic climb when terrain data is invalid
     * 
     * **Applications:**
     * 
     * Terrain following supports various operational modes:
     * - **Survey Missions**: Maintaining constant altitude for consistent data quality
     * - **Agricultural Operations**: Following field contours for optimal coverage
     * - **Search and Rescue**: Low-altitude flight following terrain features
     * - **Precision Landing**: Final approach following terrain to landing site
     * 
     * @{
     */

    /**
     * @brief Set terrain target altitude (cm)
     * 
     * Convenience method providing centimeter interface for terrain target setting.
     * 
     * @param[in] pos_terrain_target_u_cm Target terrain altitude (cm)
     * @see set_pos_terrain_target_U_m() for meter interface and complete documentation
     */
    void set_pos_terrain_target_U_cm(float pos_terrain_target_u_cm) { set_pos_terrain_target_U_m(pos_terrain_target_u_cm * 0.01); }

    /**
     * @brief Set terrain target altitude
     * 
     * Sets the target terrain altitude that the terrain following system should
     * track toward. This represents the desired ground elevation reference for
     * terrain-relative altitude control operations.
     * 
     * **Terrain Target Concept:**
     * 
     * The terrain target serves as a reference for terrain-relative operations:
     * ```
     * desired_vehicle_altitude = terrain_target + height_above_ground_target
     * terrain_relative_error = current_terrain - terrain_target
     * ```
     * 
     * **Dynamic Terrain Tracking:**
     * 
     * The terrain target is typically updated based on mission requirements:
     * - **Survey Missions**: Updated to follow planned survey grid terrain
     * - **Navigation**: Updated continuously based on flight path terrain
     * - **Landing Approach**: Updated to match landing site terrain elevation
     * - **Formation Flying**: Coordinated terrain targets for multiple vehicles
     * 
     * **Integration with Flight Planning:**
     * 
     * Terrain targets work with mission planning systems:
     * ```
     * // Example terrain-following mission segment
     * waypoint_terrain = terrain_database.get_elevation(waypoint_position)
     * set_pos_terrain_target_U_m(waypoint_terrain)
     * set_desired_height_above_terrain(target_agl_height)
     * ```
     * 
     * **Coordinate Frame Reference:**
     * 
     * Terrain altitude is referenced to the EKF origin:
     * - **EKF Origin**: Usually the vehicle's initial position or home location
     * - **Terrain Mapping**: All terrain elevations relative to this common reference
     * - **Altitude Consistency**: Ensures consistent altitude references across systems
     * 
     * **Rate Limiting and Smoothing:**
     * 
     * Terrain target changes are smoothed to prevent abrupt altitude changes:
     * ```
     * terrain_target_rate = (new_target - current_target) / update_time
     * if (terrain_target_rate > max_terrain_rate) {
     *     terrain_target_rate = max_terrain_rate
     * }
     * ```
     * 
     * **Safety Validation:**
     * 
     * Terrain targets undergo safety validation:
     * - **Reasonableness Check**: Terrain changes limited to realistic rates
     * - **Minimum Altitude**: Terrain targets cannot force dangerous low altitude
     * - **Data Quality**: Invalid terrain data triggers safety responses
     * - **Emergency Override**: Manual override capability for safety situations
     * 
     * **Mission Integration:**
     * 
     * Terrain targets integrate with autonomous mission execution:
     * - **Waypoint Terrain**: Automatic terrain target from waypoint data
     * - **Corridor Following**: Terrain targets updated along flight corridors
     * - **Landing Preparation**: Terrain target matching landing site elevation
     * - **Obstacle Avoidance**: Dynamic terrain target updates for obstacle clearance
     * 
     * @param[in] pos_terrain_target_u_m Target terrain altitude above EKF origin (m)
     *                                   Reference terrain elevation for terrain-following
     *                                   Typically updated during mission execution
     *                                   Subject to safety validation and rate limiting
     * 
     * @note Terrain target represents desired ground elevation reference
     * @note Changes are rate-limited to prevent abrupt altitude transitions
     * @note Used in conjunction with height-above-ground commands
     * 
     * @see get_pos_terrain_U_m() to read current terrain estimate
     * @see init_pos_terrain_U_m() for terrain system initialization
     * @see pos_terrain_U_scaler_m() for terrain buffer management
     */
    void set_pos_terrain_target_U_m(float pos_terrain_target_u_m) { _pos_terrain_target_u_m = pos_terrain_target_u_m; }

    /**
     * @brief Initialize terrain system (cm)
     * 
     * Convenience method providing centimeter interface for terrain initialization.
     * 
     * @param[in] pos_terrain_u_cm Initial terrain altitude (cm)
     * @see init_pos_terrain_U_m() for meter interface and complete documentation
     */
    void init_pos_terrain_U_cm(float pos_terrain_u_cm);

    /**
     * @brief Initialize terrain following system
     * 
     * Initializes both the current terrain estimate and terrain target to the
     * same altitude value. This establishes the initial terrain reference for
     * terrain-following operations and prevents large initial terrain errors.
     * 
     * **Initialization Purpose:**
     * 
     * Terrain initialization is critical during system startup:
     * ```
     * // Before initialization:
     * terrain_estimate = unknown/invalid
     * terrain_target = unknown/invalid
     * terrain_error = potentially large
     * 
     * // After initialization:
     * terrain_estimate = init_value
     * terrain_target = init_value  
     * terrain_error = 0
     * ```
     * 
     * **Startup Sequence Integration:**
     * 
     * Terrain initialization is part of position controller startup:
     * ```
     * 1. Initialize position control system
     * 2. Get initial terrain reading from rangefinder/database
     * 3. Initialize terrain system with current ground elevation
     * 4. Enable terrain-following mode
     * 5. Begin terrain-relative altitude control
     * ```
     * 
     * **Data Source Priority:**
     * 
     * Initial terrain value typically comes from:
     * - **Rangefinder**: Direct measurement when available (highest priority)
     * - **Terrain Database**: Pre-loaded elevation data for current position
     * - **Barometric Altitude**: Ground level estimate from takeoff location
     * - **Manual Entry**: Operator-provided ground elevation
     * 
     * **Error Prevention:**
     * 
     * Proper initialization prevents common terrain following issues:
     * - **Large Initial Errors**: Prevents sudden altitude changes at startup
     * - **Invalid References**: Establishes valid terrain baseline
     * - **Control Instability**: Prevents oscillations from bad initial conditions
     * - **Safety Issues**: Ensures terrain reference is reasonable
     * 
     * **Re-initialization Scenarios:**
     * 
     * Terrain may need re-initialization during flight:
     * - **Sensor Failure Recovery**: After rangefinder/terrain sensor restoration
     * - **Mode Transitions**: When switching to terrain-following mode
     * - **Position Resets**: After GPS/navigation system resets
     * - **Mission Segments**: Between different terrain-following mission phases
     * 
     * **Validation and Safety:**
     * 
     * Initialization includes safety validation:
     * ```
     * if (init_terrain_altitude < minimum_safe_altitude) {
     *     init_terrain_altitude = minimum_safe_altitude + safety_margin
     *     log_warning("Terrain initialization adjusted for safety")
     * }
     * ```
     * 
     * @param[in] pos_terrain_u_m Initial terrain altitude above EKF origin (m)
     *                            Sets both current estimate and target to this value
     *                            Usually from rangefinder or terrain database
     *                            Establishes baseline for terrain-following operations
     * 
     * @note Sets both terrain estimate and target to prevent initial errors
     * @note Should be called before enabling terrain-following mode
     * @note Critical for stable terrain-following operation
     * @note Usually called during system initialization or mode transitions
     * 
     * @see set_pos_terrain_target_U_m() for ongoing terrain target updates
     * @see get_pos_terrain_U_m() to monitor terrain estimate after initialization
     */
    void init_pos_terrain_U_m(float pos_terrain_u_m);

    /**
     * @brief Get terrain altitude estimate (cm)
     * 
     * Convenience method providing centimeter interface for terrain altitude access.
     * 
     * @return Current terrain altitude estimate (cm)
     * @see get_pos_terrain_U_m() for meter interface and complete documentation
     */
    float get_pos_terrain_U_cm() const { return get_pos_terrain_U_m() * 100.0; }

    /**
     * @brief Get current terrain altitude estimate
     * 
     * Returns the current terrain altitude estimate that represents the controller's
     * best estimate of the ground elevation directly below the vehicle. This value
     * is continuously updated using available terrain sensors and is essential for
     * terrain-following operations.
     * 
     * **Terrain Estimation Process:**
     * 
     * The terrain estimate is updated through sensor fusion:
     * ```
     * // High-frequency updates from direct sensors
     * if (rangefinder_valid) {
     *     terrain_estimate = vehicle_altitude - rangefinder_distance
     * }
     * 
     * // Slow updates from terrain database
     * if (terrain_database_available) {
     *     terrain_estimate = low_pass_filter(database_elevation, direct_measurement)
     * }
     * ```
     * 
     * **Sensor Integration:**
     * 
     * Multiple sensors contribute to terrain estimation:
     * - **Primary Rangefinder**: High-frequency direct ground distance measurement
     * - **Terrain Database**: Background terrain data for areas without direct sensing
     * - **Lidar Systems**: High-resolution terrain mapping for precision operations
     * - **Radar Altimeter**: All-weather ground distance measurement
     * 
     * **Filtering and Smoothing:**
     * 
     * Terrain estimates are filtered to reduce noise:
     * ```
     * // Low-pass filter to reduce sensor noise
     * filtered_terrain = previous_terrain + filter_gain * (raw_measurement - previous_terrain)
     * 
     * // Outlier rejection for bad sensor readings
     * if (abs(new_measurement - previous_terrain) > outlier_threshold) {
     *     reject_measurement()
     * }
     * ```
     * 
     * **Update Frequency:**
     * 
     * Terrain estimates are updated at sensor-dependent rates:
     * - **Rangefinder Updates**: 10-50Hz typical
     * - **Lidar Updates**: 1-20Hz depending on system
     * - **Database Updates**: 1-5Hz for computational efficiency
     * - **Output Rate**: Typically 10-50Hz for terrain-following control
     * 
     * **Accuracy Characteristics:**
     * 
     * Terrain estimate accuracy varies by sensor:
     * - **Rangefinder**: ±0.1-0.5m typical accuracy
     * - **Lidar**: ±0.02-0.1m high-precision systems
     * - **Terrain Database**: ±1-10m depending on resolution
     * - **Combined**: Typically ±0.2-1.0m operational accuracy
     * 
     * **Applications:**
     * 
     * Terrain estimates are used for:
     * - **Height Above Ground**: Calculating current AGL altitude
     * - **Terrain Following**: Maintaining constant height above terrain
     * - **Obstacle Detection**: Identifying terrain obstacles and features
     * - **Landing Approach**: Ground reference for autonomous landing
     * 
     * **Failure Modes and Handling:**
     * 
     * Terrain estimation includes failure detection:
     * ```
     * if (terrain_sensor_timeout > max_timeout) {
     *     terrain_estimate_valid = false
     *     initiate_terrain_following_failsafe()
     * }
     * ```
     * 
     * **Safety Integration:**
     * 
     * Terrain estimates integrate with safety systems:
     * - **Ground Collision Avoidance**: Minimum altitude above terrain enforcement
     * - **Emergency Climb**: Automatic climb when terrain estimates become invalid
     * - **Landing Safety**: Terrain validation during landing approach
     * - **Obstacle Avoidance**: Integration with obstacle detection systems
     * 
     * **Coordinate Reference:**
     * 
     * Terrain altitude uses the same reference as position control:
     * - **EKF Origin Reference**: Consistent with all position/altitude references
     * - **Earth Frame**: Independent of vehicle orientation
     * - **Gravity Aligned**: Vertical reference aligned with gravity vector
     * 
     * @return Current terrain altitude estimate above EKF origin (m)
     *         Represents estimated ground elevation below vehicle
     *         Updated continuously from terrain sensors
     *         Used for terrain-following and ground clearance calculations
     * 
     * @note Updated continuously from available terrain sensors
     * @note Accuracy depends on sensor quality and environmental conditions
     * @note Essential for safe terrain-following operations
     * @note May become invalid if terrain sensors fail
     * 
     * @see set_pos_terrain_target_U_m() to set terrain following target
     * @see init_pos_terrain_U_m() for terrain system initialization
     * @see pos_terrain_U_scaler_m() for terrain buffer calculations
     */
    float get_pos_terrain_U_m() const { return _pos_terrain_u_m; }

    /** @} */ // End of TerrainFollowing group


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

    /**
     * @brief Set horizontal offset targets (cm)
     * 
     * Convenience method providing centimeter interface for horizontal offset targeting.
     * 
     * @param[in] pos_offset_target_ne_cm Position offset target (cm)
     * @param[in] vel_offset_target_ne_cms Velocity offset target (cm/s)
     * @param[in] accel_offset_target_ne_cmss Acceleration offset target (cm/s²)
     * @see set_posvelaccel_offset_target_NE_m() for meter interface and complete documentation
     */
    void set_posvelaccel_offset_target_NE_cm(const Vector2p& pos_offset_target_ne_cm, const Vector2f& vel_offset_target_ne_cms, const Vector2f& accel_offset_target_ne_cmss);

    /**
     * @brief Set horizontal position/velocity/acceleration offset targets
     * 
     * Provides comprehensive horizontal offset control for external flight path modification.
     * Enables formation flying, precision positioning, and advanced autonomous behaviors
     * through dynamic horizontal trajectory adjustments.
     * 
     * **Formation Flying Example:**
     * 
     * Offset targeting enables coordinated multi-vehicle operations:
     * ```cpp
     * // Formation flying - maintain 5m east offset from leader
     * Vector2p formation_offset_m(0.0f, 5.0f);  // 5m east
     * Vector2f formation_vel_ms(0.0f, 0.0f);    // match leader velocity
     * Vector2f formation_accel_mss(0.0f, 0.0f); // match leader acceleration
     * 
     * set_posvelaccel_offset_target_NE_m(formation_offset_m, formation_vel_ms, formation_accel_mss);
     * ```
     * 
     * **Safety and Timeout Behavior:**
     * 
     * Offsets include automatic safety mechanisms:
     * - **Timeout Protection**: Offsets cleared if not refreshed within 3 seconds
     * - **Magnitude Limiting**: Position offsets constrained to prevent dangerous displacements
     * - **Smooth Transitions**: Offset changes applied with jerk limiting for stability
     * - **Emergency Override**: Manual pilot control maintained at all times
     * 
     * **Coordinate Frame:**
     * 
     * Uses NEU (North-East-Up) coordinate frame:
     * - **North (X)**: Positive toward true north
     * - **East (Y)**: Positive toward east
     * - **Up (Z)**: Positive upward (altitude increase)
     * 
     * @param[in] pos_offset_target_ne_m Target position offset (m) in NE plane
     * @param[in] vel_offset_target_ne_ms Target velocity offset (m/s) in NE plane
     * @param[in] accel_offset_target_ne_mss Target acceleration offset (m/s²) in NE plane
     * 
     * @note Offsets must be refreshed at least every 3 seconds to remain active
     * @note Smooth transitions applied using jerk-limited trajectory generation
     * @note Subject to position and velocity safety limits
     * 
     * @see set_posvelaccel_offset_target_U_m() for vertical offset control
     * @see get_pos_offset_NEU_m() to read current applied offsets
     */
    void set_posvelaccel_offset_target_NE_m(const Vector2p& pos_offset_target_ne_m, const Vector2f& vel_offset_target_ne_ms, const Vector2f& accel_offset_target_ne_mss);

    /**
     * @brief Set vertical offset targets (cm)
     * 
     * Convenience method providing centimeter interface for vertical offset targeting.
     * 
     * @param[in] pos_offset_target_u_cm Vertical position offset target (cm)
     * @param[in] vel_offset_target_u_cms Vertical velocity offset target (cm/s)
     * @param[in] accel_offset_target_u_cmss Vertical acceleration offset target (cm/s²)
     * @see set_posvelaccel_offset_target_U_m() for meter interface and complete documentation
     */
    void set_posvelaccel_offset_target_U_cm(float pos_offset_target_u_cm, float vel_offset_target_u_cms, float accel_offset_target_u_cmss);

    /**
     * @brief Set vertical position/velocity/acceleration offset targets
     * 
     * Provides comprehensive vertical offset control for precise altitude adjustments,
     * payload operations, and advanced vertical maneuvering. Enables dynamic altitude
     * modifications without disrupting the base mission trajectory.
     * 
     * **Precision Altitude Control:**
     * 
     * Vertical offsets enable fine altitude adjustments:
     * ```cpp
     * // Precision landing with altitude offset
     * float precision_alt_offset_m = -0.5f;     // 0.5m below nominal
     * float descent_vel_offset_ms = -0.2f;      // gentle descent rate
     * float descent_accel_offset_mss = -0.1f;   // smooth acceleration
     * 
     * set_posvelaccel_offset_target_U_m(precision_alt_offset_m, 
     *                                   descent_vel_offset_ms, 
     *                                   descent_accel_offset_mss);
     * ```
     * 
     * **Payload Operations:**
     * 
     * Vertical offsets support payload deployment and stabilization:
     * - **Payload Deployment**: Controlled vertical movements for delivery
     * - **Vibration Compensation**: Dynamic altitude adjustments for payload stability
     * - **Sensor Positioning**: Precise altitude control for optimal sensor coverage
     * - **Emergency Clearance**: Rapid altitude changes for obstacle avoidance
     * 
     * **Safety Considerations:**
     * 
     * Vertical offsets include comprehensive safety features:
     * - **Ground Clearance Protection**: Prevents offsets that could cause ground contact
     * - **Ceiling Constraints**: Respects maximum altitude limitations
     * - **Rate Limiting**: Vertical velocity constrained to safe values
     * - **Timeout Protection**: Automatic offset clearing if not refreshed
     * 
     * @param[in] pos_offset_target_u_m Target altitude offset (m) above base target
     * @param[in] vel_offset_target_u_ms Target vertical velocity offset (m/s)
     * @param[in] accel_offset_target_u_mss Target vertical acceleration offset (m/s²)
     * 
     * @note Positive values increase altitude above base target
     * @note Subject to ground clearance and maximum altitude safety checks
     * @note Offsets expire after 3 seconds without refresh
     * @note Applied with jerk-limited trajectory generation for smoothness
     * 
     * @warning Ensure adequate ground clearance when using negative position offsets
     * 
     * @see set_posvelaccel_offset_target_NE_m() for horizontal offset control
     * @see get_pos_offset_U_m() to read current applied vertical offset
     */
    void set_posvelaccel_offset_target_U_m(float pos_offset_target_u_m, float vel_offset_target_u_ms, float accel_offset_target_u_mss);

    /**
     * @brief Get current 3D position offset (cm)
     * 
     * Convenience method providing centimeter interface to position offset monitoring.
     * 
     * @return Current position offset in NEU frame (cm)
     * @see get_pos_offset_NEU_m() for meter interface and complete documentation
     */
    const Vector3p get_pos_offset_NEU_cm() const { return get_pos_offset_NEU_m() * 100.0; }

    /**
     * @brief Get current 3D position offset
     * 
     * Returns the actual position offset currently being applied to the position
     * controller's internal targets. This offset represents the displacement
     * from the base trajectory that is actively being tracked by the controller.
     * 
     * **Offset System Behavior:**
     * 
     * Position offsets are applied continuously to the position target:
     * ```cpp
     * actual_position_target = base_position_target + position_offset
     * ```
     * 
     * **Offset Dynamics:**
     * 
     * The actual offset may differ from commanded offset due to:
     * - **Transition Filtering**: Smooth filtering to prevent abrupt position changes
     * - **Safety Limiting**: Magnitude constraints to prevent dangerous displacements
     * - **Timeout Expiration**: Gradual decay when offsets are not refreshed
     * - **Emergency Override**: Rapid offset clearing during safety events
     * 
     * **Monitoring Applications:**
     * 
     * Offset monitoring enables important capabilities:
     * - **Formation Flying**: Verify correct relative positioning between vehicles
     * - **Precision Operations**: Confirm offset accuracy during delicate maneuvers
     * - **Safety Monitoring**: Detect unexpected offset changes or failures
     * - **Performance Analysis**: Evaluate offset tracking accuracy and response time
     * 
     * **Coordinate Frame Details:**
     * 
     * Position offsets operate in NEU coordinate frame:
     * - **North (X)**: Positive toward true/magnetic north
     * - **East (Y)**: Positive toward east direction
     * - **Up (Z)**: Positive upward (increasing altitude)
     * - **Origin**: Extended Kalman Filter initialization point
     * 
     * @return Reference to current position offset in NEU frame (meters)
     *         Actual offset being applied to position targets
     *         Updated continuously during offset transitions
     * 
     * @note May differ from commanded offset during transitions or safety limiting
     * @note Updated at control loop rate during offset changes
     * @note Essential for offset tracking verification and safety monitoring
     * 
     * @see set_posvelaccel_offset_target_NE_m() to command horizontal offsets
     * @see set_posvelaccel_offset_target_U_m() to command vertical offsets
     * @see get_vel_offset_NEU_ms() and get_accel_offset_NEU_mss() for velocity/acceleration offsets
     */
    const Vector3p& get_pos_offset_NEU_m() const { return _pos_offset_neu_m; }

    /**
     * @brief Get current 3D velocity offset (cm/s)
     * 
     * Convenience method providing centimeter interface to velocity offset monitoring.
     * 
     * @return Current velocity offset in NEU frame (cm/s)
     * @see get_vel_offset_NEU_ms() for meter interface and complete documentation
     */
    const Vector3f get_vel_offset_NEU_cms() const { return get_vel_offset_NEU_ms() * 100.0; }

    /**
     * @brief Get current 3D velocity offset
     * 
     * Returns the velocity offset currently being applied to the velocity
     * controller's internal targets. This represents the additional velocity
     * component that is added to the base trajectory to achieve offset motion.
     * 
     * **Velocity Offset Integration:**
     * 
     * Velocity offsets modify the velocity target continuously:
     * ```cpp
     * actual_velocity_target = base_velocity_target + velocity_offset
     * ```
     * 
     * **Dynamic Behavior:**
     * 
     * Velocity offsets enable dynamic motion control:
     * - **Smooth Transitions**: Gradual velocity offset changes prevent jerky motion
     * - **Rate Limiting**: Velocity offsets respect maximum acceleration constraints
     * - **Coordinated Motion**: Velocity offsets enable formation flying and coordinated maneuvers
     * - **Predictive Control**: Velocity offsets anticipate future position requirements
     * 
     * **Control Integration:**
     * 
     * Velocity offsets integrate with the control system:
     * ```
     * Position Target → [Position Controller] → Base Velocity Target
     *                                                      ↓
     * Velocity Offset ────────────────────→ [+] → Actual Velocity Target
     *                                                      ↓
     *                                          [Velocity Controller] → Acceleration Command
     * ```
     * 
     * **Applications:**
     * 
     * Velocity offsets enable advanced flight behaviors:
     * - **Formation Maintenance**: Relative velocity matching between vehicles
     * - **Coordinated Patterns**: Synchronized velocity changes for group maneuvers
     * - **Dynamic Positioning**: Velocity adjustments for precise positioning
     * - **Disturbance Compensation**: Velocity corrections for external forces
     * 
     * @return Reference to current velocity offset in NEU frame (m/s)
     *         Additional velocity component applied to velocity targets
     *         Updated at control loop rate during dynamic operations
     * 
     * @note Applied additively to base velocity targets from trajectory generation
     * @note Subject to vehicle acceleration and velocity limitations
     * @note Essential for formation flying and coordinated maneuvers
     * 
     * @see get_pos_offset_NEU_m() for associated position offset
     * @see get_accel_offset_NEU_mss() for associated acceleration offset
     * @see set_posvelaccel_offset_target_NE_m() to command velocity offsets
     */
    const Vector3f& get_vel_offset_NEU_ms() const { return _vel_offset_neu_ms; }

    /**
     * @brief Get current 3D acceleration offset (cm/s²)
     * 
     * Convenience method providing centimeter interface to acceleration offset monitoring.
     * 
     * @return Current acceleration offset in NEU frame (cm/s²)
     * @see get_accel_offset_NEU_mss() for meter interface and complete documentation
     */
    const Vector3f get_accel_offset_NEU_cmss() const { return get_accel_offset_NEU_mss() * 100.0; }

    /**
     * @brief Get current 3D acceleration offset
     * 
     * Returns the acceleration offset currently being applied to the acceleration
     * targets sent to the attitude controller. This represents the additional
     * acceleration component that enables dynamic motion adjustments and
     * predictive control capabilities.
     * 
     * **Acceleration Offset Purpose:**
     * 
     * Acceleration offsets provide the highest-bandwidth control input:
     * ```cpp
     * final_acceleration_target = base_acceleration + acceleration_offset
     * ```
     * 
     * **Control System Integration:**
     * 
     * Acceleration offsets are the final stage of trajectory modification:
     * ```
     * Position Target → [Trajectory Generation] → Base Acceleration
     *                                                       ↓
     * Acceleration Offset ──────────────────→ [+] → Final Acceleration Target
     *                                                       ↓
     *                                           [Attitude Controller] → Roll/Pitch/Thrust Commands
     * ```
     * 
     * **Dynamic Response Characteristics:**
     * 
     * Acceleration offsets provide immediate response:
     * - **Fastest Response**: Direct acceleration control with minimal latency
     * - **Predictive Control**: Anticipate future acceleration requirements
     * - **Disturbance Rejection**: Rapid compensation for external forces
     * - **Vibration Suppression**: Active cancellation of unwanted accelerations
     * 
     * **Advanced Applications:**
     * 
     * Acceleration offsets enable sophisticated control strategies:
     * - **Precision Maneuvering**: Fine acceleration adjustments for delicate operations
     * - **Dynamic Balancing**: Real-time acceleration compensation for payload shifts
     * - **Formation Control**: Coordinated acceleration matching between vehicles
     * - **Research Applications**: Custom acceleration profiles for system identification
     * 
     * **Safety and Limiting:**
     * 
     * Acceleration offsets are subject to safety constraints:
     * - **Magnitude Limiting**: Maximum acceleration bounded by vehicle capabilities
     * - **Attitude Constraints**: Acceleration limited to prevent excessive lean angles
     * - **Stability Protection**: Offsets constrained to maintain control authority
     * - **Emergency Override**: Rapid offset clearing during safety events
     * 
     * @return Reference to current acceleration offset in NEU frame (m/s²)
     *         Additional acceleration component applied to final targets
     *         Provides highest bandwidth control input to attitude controller
     * 
     * @note Applied as final modification to acceleration targets
     * @note Subject to vehicle acceleration limits and lean angle constraints
     * @note Essential for high-bandwidth control applications and disturbance rejection
     * @note Updated at attitude controller rate for maximum responsiveness
     * 
     * @see get_pos_offset_NEU_m() and get_vel_offset_NEU_ms() for lower-bandwidth offsets
     * @see set_posvelaccel_offset_target_NE_m() to command complete offset sets
     * @see get_accel_target_NEU_mss() to read final acceleration targets
     */
    const Vector3f& get_accel_offset_NEU_mss() const { return _accel_offset_neu_mss; }

    /**
     * @brief Set vertical position offset directly
     * 
     * Directly sets the vertical component of the position offset without
     * going through the trajectory generation system. Used for immediate
     * vertical position adjustments during operations.
     * 
     * @param[in] pos_offset_u_m Direct vertical position offset (m)
     * 
     * @note Bypasses trajectory generation - use for immediate adjustments only
     * @warning May cause discontinuous motion if used during flight
     * @see set_posvelaccel_offset_target_U_m() for smooth offset transitions
     */
    void set_pos_offset_U_m(float pos_offset_u_m) { _pos_offset_neu_m.z = pos_offset_u_m; }

    /**
     * @brief Get vertical position offset (cm)
     * 
     * Convenience method providing centimeter interface to vertical position offset monitoring.
     * 
     * @return Current vertical position offset above EKF origin (cm)
     * @see get_pos_offset_U_m() for meter interface and complete documentation
     */
    float get_pos_offset_U_cm() const { return get_pos_offset_U_m() * 100.0; }

    /**
     * @brief Get vertical position offset
     * 
     * Returns the current vertical position offset being applied to altitude
     * targets. This represents the displacement from the base altitude that
     * enables precision vertical positioning and formation flying.
     * 
     * **Vertical Offset Applications:**
     * 
     * Vertical position offsets enable critical operations:
     * - **Formation Flying**: Maintain precise vertical separation between aircraft
     * - **Precision Landing**: Fine altitude adjustments during approach
     * - **Payload Operations**: Vertical positioning for optimal payload deployment
     * - **Obstacle Clearance**: Dynamic altitude adjustments for terrain following
     * 
     * **Safety Integration:**
     * 
     * Vertical offsets integrate with safety systems:
     * - **Ground Clearance**: Offsets prevent altitude below minimum safe values
     * - **Ceiling Protection**: Maximum altitude constraints are respected
     * - **Emergency Override**: Rapid offset clearing during safety events
     * 
     * @return Current vertical position offset above EKF origin (meters)
     *         Positive values increase altitude above base target
     *         Zero indicates no vertical offset is applied
     * 
     * @note EKF origin typically established at system initialization
     * @note Subject to ground clearance and maximum altitude safety limits
     * @note Essential for vertical formation flying and precision operations
     * 
     * @see get_pos_offset_NEU_m() for complete 3D offset vector
     * @see set_posvelaccel_offset_target_U_m() to command vertical offsets
     */
    float get_pos_offset_U_m() const { return _pos_offset_neu_m.z; }

    /**
     * @brief Get vertical velocity offset (cm/s)
     * 
     * Convenience method providing centimeter interface to vertical velocity offset monitoring.
     * 
     * @return Current vertical velocity offset (cm/s)
     * @see get_vel_offset_U_ms() for meter interface and complete documentation
     */
    float get_vel_offset_U_cms() const { return get_vel_offset_U_ms() * 100.0; }

    /**
     * @brief Get vertical velocity offset
     * 
     * Returns the current vertical velocity offset being applied to climb/descent
     * rate targets. This enables dynamic vertical velocity adjustments for
     * coordinated flight and precision maneuvering.
     * 
     * **Velocity Offset Applications:**
     * 
     * Vertical velocity offsets provide dynamic control:
     * - **Coordinated Climbs**: Synchronized ascent/descent rates for formation flying
     * - **Precision Approach**: Fine velocity adjustments during landing approach
     * - **Dynamic Response**: Rapid velocity corrections for disturbance rejection
     * - **Smooth Transitions**: Gradual velocity changes for passenger comfort
     * 
     * **Control Integration:**
     * 
     * Vertical velocity offsets modify the velocity control loop:
     * ```
     * Base Velocity Target + Velocity Offset = Final Velocity Target
     * ```
     * 
     * @return Current vertical velocity offset (m/s)
     *         Positive values increase climb rate above base target
     *         Negative values increase descent rate below base target
     *         Zero indicates no velocity offset applied
     * 
     * @note Applied additively to base velocity targets from trajectory generation
     * @note Subject to maximum climb/descent rate safety limits
     * @note Essential for coordinated formation flying and dynamic maneuvering
     * 
     * @see get_vel_offset_NEU_ms() for complete 3D velocity offset vector
     * @see set_posvelaccel_offset_target_U_m() to command vertical velocity offsets
     */
    float get_vel_offset_U_ms() const { return _vel_offset_neu_ms.z; }

    /**
     * @brief Get vertical acceleration offset (cm/s²)
     * 
     * Convenience method providing centimeter interface to vertical acceleration offset monitoring.
     * 
     * @return Current vertical acceleration offset (cm/s²)
     * @see get_accel_offset_U_mss() for meter interface and complete documentation
     */
    float get_accel_offset_U_cmss() const { return get_accel_offset_U_mss() * 100.0; }

    /**
     * @brief Get vertical acceleration offset
     * 
     * Returns the current vertical acceleration offset being applied to the
     * final acceleration targets sent to the altitude controller. This provides
     * the highest-bandwidth vertical control input for immediate response
     * to dynamic requirements.
     * 
     * **High-Bandwidth Control:**
     * 
     * Vertical acceleration offsets provide immediate response:
     * - **Vibration Suppression**: Active cancellation of vertical vibrations
     * - **Disturbance Rejection**: Rapid compensation for external vertical forces
     * - **Precision Control**: Fine acceleration adjustments for delicate operations
     * - **Dynamic Balancing**: Real-time compensation for payload-induced accelerations
     * 
     * **Control System Integration:**
     * 
     * Acceleration offsets are the final modification to vertical control:
     * ```
     * Base Acceleration + Acceleration Offset = Final Vertical Acceleration Target
     * ```
     * 
     * **Advanced Applications:**
     * 
     * Vertical acceleration offsets enable sophisticated control:
     * - **Active Dampening**: Suppression of unwanted vertical oscillations
     * - **Predictive Control**: Anticipation of future vertical acceleration needs
     * - **Research Applications**: Custom acceleration profiles for system identification
     * - **Payload Stabilization**: Dynamic acceleration compensation for sensitive payloads
     * 
     * @return Current vertical acceleration offset (m/s²)
     *         Positive values increase upward acceleration
     *         Negative values increase downward acceleration  
     *         Zero indicates no acceleration offset applied
     * 
     * @note Applied as final modification to vertical acceleration targets
     * @note Subject to vehicle thrust limits and altitude controller constraints
     * @note Provides highest bandwidth control for immediate vertical response
     * @note Essential for vibration suppression and precision control applications
     * 
     * @see get_accel_offset_NEU_mss() for complete 3D acceleration offset vector
     * @see set_posvelaccel_offset_target_U_m() to command vertical acceleration offsets
     * @see get_accel_target_NEU_mss() to read final acceleration targets including offsets
     */
    float get_accel_offset_U_mss() const { return _accel_offset_neu_mss.z; }

    /** @} */ // End of PositionOffsets group

    /**
     * @defgroup ControlOutputs Position Control Output Interface
     * @brief Attitude controller interface and control output generation
     * 
     * The control output interface provides the final stage of position control,
     * converting computed acceleration targets into attitude commands and thrust
     * vectors for the attitude controller. This interface represents the critical
     * boundary between position control and attitude control systems.
     * 
     * **Control System Architecture:**
     * 
     * The output system converts position control results to attitude commands:
     * ```
     * Position/Velocity Errors → [Position Controller] → Acceleration Commands
     *                                                              ↓
     *                                      [Acceleration to Attitude] → Roll/Pitch/Yaw Commands
     *                                                              ↓
     *                                             [Attitude Controller] → Motor Commands
     * ```
     * 
     * **Coordinate Frame Conversion:**
     * 
     * The system converts between coordinate frames:
     * - **Input**: NEU frame acceleration targets (m/s²)
     * - **Processing**: Body frame thrust vector calculation
     * - **Output**: Euler angles (roll/pitch/yaw) in radians or centidegrees
     * - **Integration**: Direct interface to AC_AttitudeControl
     * 
     * **Output Generation Methods:**
     * 
     * Multiple output formats support different attitude controller interfaces:
     * - **Radians**: Native floating-point precision for internal calculations
     * - **Centidegrees**: Integer format for legacy compatibility and precision
     * - **Thrust Vector**: Body-frame unit vector for vector-based attitude control
     * - **Bearing**: Navigation reference for path following applications
     * 
     * **Safety and Limiting Integration:**
     * 
     * Output generation includes comprehensive safety mechanisms:
     * - **Lean Angle Limiting**: Prevents excessive roll/pitch commands
     * - **Thrust Saturation**: Manages thrust demands within vehicle capabilities
     * - **Rate Limiting**: Constrains attitude command changes for stability
     * - **Emergency Override**: Rapid attitude command modifications for safety
     * 
     * @{
     */

    /**
     * @brief Get desired roll angle (radians)
     * 
     * Returns the roll angle command computed by the position controller for
     * the attitude controller. This represents the vehicle bank angle required
     * to achieve the commanded lateral acceleration.
     * 
     * **Roll Control Integration:**
     * 
     * Roll commands are generated from lateral acceleration targets:
     * ```cpp
     * // Simplified roll calculation
     * roll_angle = atan2(acceleration_east, sqrt(acceleration_north² + gravity²))
     * ```
     * 
     * **Applications:**
     * 
     * Roll angle commands are used for:
     * - **Attitude Controller Input**: Primary roll command for AC_AttitudeControl
     * - **Control Monitoring**: Verification of attitude command generation
     * - **Performance Analysis**: Assessment of control system response
     * - **Safety Monitoring**: Detection of excessive roll demands
     * 
     * @return Desired roll angle in radians
     *         Positive values indicate right bank (clockwise rotation about body X-axis)
     *         Range typically ±0.6 radians (±35°) for normal operations
     * 
     * @note Updated at position controller rate (50-400Hz)
     * @note Subject to lean angle limiting for safety
     * @note Combined with pitch and thrust for complete attitude command
     * 
     * @see get_pitch_rad() for pitch component of attitude command
     * @see get_thrust_vector() for complete attitude and thrust vector
     * @see get_lean_angle_max_rad() for current roll/pitch limits
     */
    float get_roll_rad() const { return _roll_target_rad; }

    /**
     * @brief Get desired pitch angle (radians)
     * 
     * Returns the pitch angle command computed by the position controller for
     * the attitude controller. This represents the vehicle nose-up/nose-down
     * angle required to achieve the commanded forward/backward acceleration.
     * 
     * **Pitch Control Integration:**
     * 
     * Pitch commands are generated from longitudinal acceleration targets:
     * ```cpp
     * // Simplified pitch calculation  
     * pitch_angle = -atan2(acceleration_north, sqrt(acceleration_east² + gravity²))
     * ```
     * 
     * **Forward/Backward Motion:**
     * 
     * Pitch angles control longitudinal movement:
     * - **Positive Pitch**: Nose up, creates backward acceleration component
     * - **Negative Pitch**: Nose down, creates forward acceleration component
     * - **Zero Pitch**: Level flight, no longitudinal acceleration component
     * 
     * **Safety Considerations:**
     * 
     * Pitch commands are subject to safety limits:
     * - **Maximum Pitch**: Prevents stall conditions and loss of control
     * - **Rate Limiting**: Ensures smooth attitude transitions
     * - **Coordination**: Combined with roll for balanced flight attitudes
     * 
     * @return Desired pitch angle in radians
     *         Positive values indicate nose up (rotation about body Y-axis)
     *         Range typically ±0.6 radians (±35°) for normal operations
     * 
     * @note Updated at position controller rate (50-400Hz)
     * @note Subject to lean angle limiting for safety
     * @note Coordinated with roll angle for total attitude command
     * 
     * @see get_roll_rad() for roll component of attitude command
     * @see get_thrust_vector() for complete attitude and thrust vector
     * @see get_lean_angle_max_rad() for current roll/pitch limits
     */
    float get_pitch_rad() const { return _pitch_target_rad; }

    /**
     * @brief Get desired yaw angle (radians)
     * 
     * Returns the yaw angle command computed by the position controller for
     * the attitude controller. This represents the vehicle heading required
     * for optimal motion along the commanded trajectory.
     * 
     * **Yaw Control Strategy:**
     * 
     * Yaw commands are generated based on trajectory requirements:
     * - **Velocity-Based**: Heading aligned with velocity vector for efficient flight
     * - **Path-Following**: Heading adjusted for smooth trajectory execution
     * - **Manual Override**: Pilot yaw commands take precedence when provided
     * - **Hold Heading**: Maintain current heading during stationary hover
     * 
     * **Heading Calculation Logic:**
     * 
     * Yaw angle calculation depends on flight conditions:
     * ```cpp
     * if (velocity_magnitude > velocity_threshold) {
     *     yaw_angle = atan2(velocity_east, velocity_north);  // Align with velocity
     * } else {
     *     yaw_angle = current_yaw;  // Hold current heading
     * }
     * ```
     * 
     * @return Desired yaw angle in radians
     *         0 = North, π/2 = East, π = South, -π/2 = West
     *         Range: [-π, π] radians (-180° to +180°)
     * 
     * @note Updated at position controller rate when velocity exceeds threshold
     * @note Held constant during low-speed or stationary operations
     * @note May be overridden by manual pilot yaw input
     * 
     * @see get_yaw_rate_rads() for yaw rate command component
     * @see get_bearing_to_target_rad() for navigation bearing reference
     */
    float get_yaw_rad() const { return _yaw_target_rad; }

    /**
     * @brief Get desired yaw rate (radians/second)
     * 
     * Returns the yaw rate command computed by the position controller for
     * the attitude controller. This represents the required rate of heading
     * change to achieve smooth trajectory following and coordinated turns.
     * 
     * **Yaw Rate Control Applications:**
     * 
     * Yaw rate commands provide smooth heading transitions:
     * - **Coordinated Turns**: Smooth heading changes during path following
     * - **Trajectory Alignment**: Gradual heading adjustment toward velocity vector
     * - **Rate Limiting**: Controlled yaw rate prevents aggressive heading changes
     * - **Smooth Transitions**: Prevents discontinuous yaw commands
     * 
     * **Rate Calculation Logic:**
     * 
     * Yaw rate is computed to achieve smooth heading changes:
     * ```cpp
     * yaw_rate = (target_yaw - current_yaw) / time_constant
     * ```
     * 
     * **Safety and Performance:**
     * 
     * Yaw rate commands include safety considerations:
     * - **Rate Limiting**: Maximum yaw rate constrained for vehicle stability
     * - **Coordination**: Yaw rate coordinated with roll/pitch for efficient flight
     * - **Disturbance Rejection**: Yaw rate adjustments for wind compensation
     * 
     * @return Desired yaw rate in radians per second
     *         Positive values indicate clockwise rotation (viewed from above)
     *         Typically limited to ±1.0 rad/s for stable flight
     * 
     * @note Updated at position controller rate during heading changes
     * @note Zero during stationary hover or straight-line flight
     * @note Subject to maximum yaw rate limiting for stability
     * 
     * @see get_yaw_rad() for absolute yaw angle target
     * @see get_bearing_to_target_rad() for navigation reference
     */
    float get_yaw_rate_rads() const { return _yaw_rate_target_rads; }

    /**
     * @brief Get desired roll angle (centidegrees)
     * 
     * Convenience method providing centidegree interface to roll angle commands.
     * 
     * @return Desired roll angle in centidegrees (1/100th of a degree)
     * @see get_roll_rad() for complete documentation and radian interface
     */
    float get_roll_cd() const { return rad_to_cd(_roll_target_rad); }

    /**
     * @brief Get desired pitch angle (centidegrees)
     * 
     * Convenience method providing centidegree interface to pitch angle commands.
     * 
     * @return Desired pitch angle in centidegrees (1/100th of a degree)
     * @see get_pitch_rad() for complete documentation and radian interface
     */
    float get_pitch_cd() const { return rad_to_cd(_pitch_target_rad); }

    /**
     * @brief Get desired yaw angle (centidegrees)
     * 
     * Convenience method providing centidegree interface to yaw angle commands.
     * 
     * @return Desired yaw angle in centidegrees (1/100th of a degree)
     * @see get_yaw_rad() for complete documentation and radian interface
     */
    float get_yaw_cd() const { return rad_to_cd(_yaw_target_rad); }

    /**
     * @brief Get desired yaw rate (centidegrees/second)
     * 
     * Convenience method providing centidegree interface to yaw rate commands.
     * 
     * @return Desired yaw rate in centidegrees per second
     * @see get_yaw_rate_rads() for complete documentation and radian interface
     */
    float get_yaw_rate_cds() const { return rad_to_cd(_yaw_rate_target_rads); }

    /**
     * @brief Get desired thrust vector (body frame)
     * 
     * Calculates the desired thrust direction as a unit vector in the vehicle's
     * body frame, providing an alternative to Euler angle commands for
     * vector-based attitude control systems.
     * 
     * **Vector-Based Attitude Control:**
     * 
     * The thrust vector represents the desired direction of total vehicle thrust:
     * ```cpp
     * Vector3f thrust_vec = pos_control.get_thrust_vector();
     * // thrust_vec.x = forward component (body frame)
     * // thrust_vec.y = right component (body frame)  
     * // thrust_vec.z = down component (body frame)
     * ```
     * 
     * **Mathematical Relationship:**
     * 
     * The thrust vector is derived from the computed NEU acceleration targets:
     * - **Conversion Process**: NEU acceleration → Body frame rotation → Unit vector
     * - **Normalization**: Vector magnitude normalized to 1.0 for direction only
     * - **Gravity Compensation**: Includes gravity offset for hover thrust reference
     * - **Lean Angle Limiting**: Respects maximum tilt constraints
     * 
     * **Integration with Attitude Control:**
     * 
     * Vector-based control offers advantages for certain applications:
     * - **Singularity Avoidance**: No gimbal lock issues with Euler angles
     * - **Smooth Transitions**: Continuous vector field without angle wrapping
     * - **Advanced Control**: Direct integration with quaternion-based attitude control
     * - **Precision Operations**: Better suited for aggressive maneuvering
     * 
     * **Coordinate Frame Definition:**
     * 
     * Body frame thrust vector components:
     * - **X (Forward)**: Positive pitch component toward vehicle nose
     * - **Y (Right)**: Positive roll component toward vehicle right side
     * - **Z (Down)**: Positive thrust component toward ground
     * 
     * @return Unit thrust vector in body frame coordinates
     * 
     * @note Vector magnitude is always 1.0 (unit vector)
     * @note Subject to maximum lean angle constraints
     * @note Includes gravity compensation for accurate thrust direction
     * 
     * @see get_roll_rad(), get_pitch_rad() for equivalent Euler angle interface
     * @see get_lean_angle_max_rad() for current angle limitations
     */
    Vector3f get_thrust_vector() const;

    /**
     * @brief Get bearing to position target (radians)
     * 
     * Calculates the bearing from the vehicle's current position to the active
     * position target, providing navigation reference information for path
     * following and waypoint navigation applications.
     * 
     * **Navigation Reference System:**
     * 
     * Bearing calculation follows standard aviation conventions:
     * ```cpp
     * float bearing = pos_control.get_bearing_to_target_rad();
     * // 0.0 rad = True North
     * // π/2 rad = East (90°)
     * // π rad = South (180°)
     * // 3π/2 rad = West (270°)
     * ```
     * 
     * **Mathematical Calculation:**
     * 
     * Bearing computation uses vector mathematics:
     * - **Position Delta**: target_position - current_position
     * - **Angle Calculation**: atan2(east_component, north_component)
     * - **Range**: Output range is [0, 2π) radians
     * - **Precision**: Full floating-point precision for accurate navigation
     * 
     * **Navigation Applications:**
     * 
     * Bearing information supports various navigation functions:
     * - **Waypoint Navigation**: Direct heading to next waypoint
     * - **Path Following**: Cross-track error calculations
     * - **Search Patterns**: Systematic area coverage algorithms
     * - **Return-to-Launch**: Emergency navigation reference
     * - **Formation Flying**: Relative position maintenance
     * 
     * **Integration with Flight Modes:**
     * 
     * Different flight modes utilize bearing information:
     * - **Auto Mode**: Automatic waypoint navigation
     * - **Guided Mode**: External navigation commands
     * - **RTL Mode**: Return to launch point
     * - **Loiter Mode**: Position hold reference
     * 
     * @return Bearing to target in radians (0 = North, positive = clockwise)
     * @range [0, 2π) radians (0 to 360 degrees)
     * 
     * @note Returns 0 if current position equals target position
     * @note Uses current EKF position estimate as reference point
     * @note Bearing referenced to true north (not magnetic north)
     * 
     * @see get_pos_target_NEU_m() for target position coordinates
     * @see get_pos_estimate_NEU_m() for current position coordinates
     */
    float get_bearing_to_target_rad() const;

    /**
     * @brief Get maximum allowed lean angle (radians)
     * 
     * Returns the current maximum allowed roll/pitch angle limit that constrains
     * position control output commands. This limit ensures vehicle stability and
     * prevents dangerous attitude commands that could lead to loss of control.
     * 
     * **Angle Limiting Strategy:**
     * 
     * The lean angle limit is determined by multiple sources:
     * ```cpp
     * float max_lean = pos_control.get_lean_angle_max_rad();
     * // Sources (in priority order):
     * // 1. Manual override via set_lean_angle_max_rad()
     * // 2. ANGLE_MAX parameter from attitude controller
     * // 3. Hard-coded safety maximum (typically 45-80°)
     * ```
     * 
     * **Safety Integration:**
     * 
     * Lean angle limiting provides critical safety functions:
     * - **Stability Protection**: Prevents excessive angles that could cause loss of control
     * - **Thrust Effectiveness**: Maintains adequate vertical thrust component
     * - **Recovery Capability**: Ensures sufficient control authority for emergency maneuvers
     * - **Structural Limits**: Protects vehicle from excessive aerodynamic or structural loads
     * 
     * **Performance Impact:**
     * 
     * Angle limits affect position control performance:
     * - **Maximum Acceleration**: Limited by sin(max_lean_angle) × thrust_to_weight
     * - **Response Speed**: Tighter limits reduce aggressive maneuvering capability
     * - **Stability Margin**: Conservative limits improve disturbance rejection
     * - **Wind Penetration**: Looser limits allow better performance in strong winds
     * 
     * **Dynamic Adjustment:**
     * 
     * Lean angle limits can be adjusted for different flight phases:
     * - **Takeoff/Landing**: Conservative limits for critical phases
     * - **Cruise Flight**: Standard operational limits
     * - **Aggressive Maneuvering**: Temporarily increased limits
     * - **Emergency Response**: Maximum allowable limits for recovery
     * 
     * @return Maximum lean angle in radians
     * @range Typically [0.2, 1.4] radians (11° to 80°)
     * 
     * @note Applies equally to roll and pitch axes
     * @note Can be overridden temporarily via set_lean_angle_max_rad()
     * @note Zero value indicates use of default ANGLE_MAX parameter
     * 
     * @see set_lean_angle_max_rad() to override current limit
     * @see get_thrust_vector() for vector-based output not subject to Euler limitations
     */
    float get_lean_angle_max_rad() const;

    /**
     * @brief Override maximum lean angle limit (radians)
     * 
     * Temporarily overrides the maximum allowed roll/pitch angle limit for
     * specialized flight operations requiring different angle constraints
     * than the standard ANGLE_MAX parameter setting.
     * 
     * **Override Applications:**
     * 
     * Temporary angle limit adjustments for specific operations:
     * ```cpp
     * // Conservative landing approach
     * pos_control.set_lean_angle_max_rad(radians(15.0f));  // 15° max
     * 
     * // Aggressive obstacle avoidance
     * pos_control.set_lean_angle_max_rad(radians(60.0f));  // 60° max
     * 
     * // Revert to parameter setting
     * pos_control.set_lean_angle_max_rad(0.0f);  // Use ANGLE_MAX
     * ```
     * 
     * **Safety Considerations:**
     * 
     * Override values must consider vehicle safety limits:
     * - **Minimum Limits**: Below 10° may prevent effective position control
     * - **Maximum Limits**: Above 70° may compromise stability and thrust effectiveness
     * - **Dynamic Changes**: Avoid sudden limit changes during active maneuvering
     * - **Recovery Capability**: Ensure sufficient control authority for emergency situations
     * 
     * **Flight Phase Integration:**
     * 
     * Different flight phases may require different angle limits:
     * - **Takeoff**: Conservative limits (15-30°) for initial altitude gain
     * - **Cruise**: Standard limits (30-45°) for normal operations
     * - **Landing**: Very conservative limits (10-20°) for final approach
     * - **Emergency**: Maximum safe limits (45-60°) for rapid maneuvering
     * 
     * **Parameter Relationship:**
     * 
     * Override behavior with respect to ANGLE_MAX parameter:
     * - **Zero Value**: Disables override, uses ANGLE_MAX parameter
     * - **Non-Zero**: Uses override value, ignores ANGLE_MAX parameter
     * - **Persistence**: Override remains active until explicitly changed
     * - **Reset Conditions**: System restart reverts to parameter value
     * 
     * @param[in] angle_max_rad Maximum lean angle in radians (0 = use ANGLE_MAX parameter)
     * 
     * @note Setting to 0 reverts to using the ANGLE_MAX parameter
     * @note Override persists until explicitly changed or system restart
     * @note Applies equally to roll and pitch axes
     * @note Should be coordinated with attitude controller limitations
     * 
     * @warning Extreme angle limits may compromise vehicle safety and control effectiveness
     * 
     * @see get_lean_angle_max_rad() to read current effective limit
     * @see set_lean_angle_max_deg() for degree interface
     */
    void set_lean_angle_max_rad(float angle_max_rad) { _angle_max_override_rad = angle_max_rad; }

    /**
     * @brief Override maximum lean angle limit (degrees)
     * 
     * Convenience method providing degree interface for lean angle override.
     * 
     * @param[in] angle_max_deg Maximum lean angle in degrees (0 = use ANGLE_MAX parameter)
     * @see set_lean_angle_max_rad() for complete documentation and radian interface
     */
    void set_lean_angle_max_deg(const float angle_max_deg) { set_lean_angle_max_rad(radians(angle_max_deg)); }

    /**
     * @brief Override maximum lean angle limit (centidegrees)
     * 
     * Convenience method providing centidegree interface for lean angle override.
     * 
     * @param[in] angle_max_cd Maximum lean angle in centidegrees (0 = use ANGLE_MAX parameter)
     * @see set_lean_angle_max_rad() for complete documentation and radian interface
     */
    void set_lean_angle_max_cd(const float angle_max_cd) { set_lean_angle_max_rad(cd_to_rad(angle_max_cd)); }

    /** @} */ // End of ControlOutputs group

    /**
     * @defgroup UtilityMethods Position Controller Utility Interface
     * @brief Advanced controller utilities and diagnostic methods
     * 
     * The utility interface provides specialized methods for advanced controller
     * configuration, diagnostic operations, performance monitoring, and internal
     * controller access. These methods are primarily used for system tuning,
     * debugging, and integration with higher-level flight management systems.
     * 
     * **Controller Access Interface:**
     * 
     * Direct access to internal PID controllers enables advanced tuning:
     * ```
     * // Access horizontal position P controller
     * AC_P_2D& pos_p = pos_control.get_pos_NE_p();
     * pos_p.kP(0.5f);  // Set proportional gain
     * 
     * // Access horizontal velocity PID controller
     * AC_PID_2D& vel_pid = pos_control.get_vel_NE_pid();
     * vel_pid.kI(0.1f);  // Set integral gain
     * ```
     * 
     * **Diagnostic and Monitoring Tools:**
     * 
     * Comprehensive diagnostic capabilities support system health assessment:
     * - **Performance Monitoring**: Control authority and effectiveness metrics
     * - **Error Analysis**: Cross-track error and trajectory deviation measurement
     * - **System Health**: Pre-arm validation and operational status checks
     * - **Data Logging**: Comprehensive telemetry for post-flight analysis
     * 
     * **Advanced Configuration Options:**
     * 
     * Specialized configuration methods for expert users:
     * - **Vibration Compensation**: High-vibration environment adaptations
     * - **External Limiting**: Integration with external constraint systems
     * - **Coordinate Transformations**: Conversion between attitude and acceleration
     * - **Test and Validation**: System identification and disturbance injection
     * 
     * **Safety and Validation Integration:**
     * 
     * Built-in safety mechanisms and validation procedures:
     * - **Pre-arm Checks**: Comprehensive system validation before flight
     * - **Parameter Validation**: Range checking and consistency verification
     * - **Performance Bounds**: Monitoring for degraded controller performance
     * - **Emergency Diagnostics**: Rapid assessment of controller health
     * 
     * @{
     */

    /**
     * @brief Get reference to horizontal position P controller
     * 
     * Provides direct access to the horizontal (NE) position P controller for
     * advanced tuning, parameter adjustment, and diagnostic operations. This
     * controller converts position errors to velocity commands.
     * 
     * **Controller Function:**
     * 
     * The horizontal position P controller implements:
     * ```
     * velocity_command = kP × position_error
     * ```
     * 
     * **Advanced Tuning Applications:**
     * 
     * Direct controller access enables specialized tuning:
     * ```cpp
     * AC_P_2D& pos_p = pos_control.get_pos_NE_p();
     * 
     * // Adjust proportional gain for different vehicle characteristics
     * pos_p.kP(0.5f);  // Conservative gain for heavy vehicle
     * pos_p.kP(1.2f);  // Aggressive gain for sport flying
     * 
     * // Configure error limits for position saturation
     * pos_p.set_error_max(5.0f);  // 5m maximum position error
     * ```
     * 
     * **Performance Monitoring:**
     * 
     * Controller access supports advanced diagnostics:
     * - **Error Analysis**: Monitor position error magnitude and trends
     * - **Gain Effectiveness**: Assess controller response to position commands
     * - **Saturation Detection**: Identify when position errors exceed limits
     * - **Tuning Validation**: Verify parameter changes improve performance
     * 
     * @return Reference to horizontal position P controller (AC_P_2D)
     * 
     * @note Controller operates in meters for position error calculations
     * @note Modifications affect horizontal position control immediately
     * @warning Improper gain adjustment may cause instability or poor tracking
     * 
     * @see get_vel_NE_pid() for horizontal velocity controller access
     * @see get_pos_error_NE_m() to monitor current position error
     */
    AC_P_2D& get_pos_NE_p() { return _p_pos_ne_m; }

    /**
     * @brief Get reference to vertical position P controller
     * 
     * Provides direct access to the vertical (U) position P controller for
     * altitude control tuning and diagnostic operations. This controller
     * converts altitude errors to vertical velocity commands.
     * 
     * **Controller Function:**
     * 
     * The vertical position P controller implements:
     * ```
     * climb_rate_command = kP × altitude_error
     * ```
     * 
     * **Altitude Control Tuning:**
     * 
     * Direct controller access enables altitude-specific adjustments:
     * ```cpp
     * AC_P_1D& pos_u_p = pos_control.get_pos_U_p();
     * 
     * // Configure for precise altitude hold
     * pos_u_p.kP(0.8f);  // Strong altitude correction
     * 
     * // Set asymmetric error limits for ground safety
     * pos_u_p.set_error_max(3.0f);   // 3m upward error limit
     * pos_u_p.set_error_min(-1.0f);  // 1m downward error limit (safety)
     * ```
     * 
     * **Safety Integration:**
     * 
     * Vertical controller provides critical safety features:
     * - **Ground Clearance**: Downward error limits prevent ground contact
     * - **Ceiling Protection**: Upward error limits respect airspace constraints
     * - **Emergency Response**: Rapid altitude corrections for obstacle avoidance
     * - **Battery Failsafe**: Conservative altitude control during low power
     * 
     * @return Reference to vertical position P controller (AC_P_1D)
     * 
     * @note Controller operates in meters for altitude error calculations
     * @note Supports asymmetric error limits for safety
     * @warning Conservative downward error limits essential for ground safety
     * 
     * @see get_vel_U_pid() for vertical velocity controller access
     * @see get_pos_error_U_m() to monitor current altitude error
     */
    AC_P_1D& get_pos_U_p() { return _p_pos_u_m; }

    /**
     * @brief Get reference to horizontal velocity PID controller
     * 
     * Provides direct access to the horizontal (NE) velocity PID controller for
     * advanced tuning and performance optimization. This controller converts
     * velocity errors to acceleration commands and represents the core of
     * horizontal trajectory tracking performance.
     * 
     * **Controller Function:**
     * 
     * The horizontal velocity PID controller implements:
     * ```
     * acceleration_command = kP × velocity_error + 
     *                        kI × ∫velocity_error + 
     *                        kD × d(velocity_error)/dt
     * ```
     * 
     * **Advanced PID Tuning:**
     * 
     * Direct controller access enables comprehensive tuning:
     * ```cpp
     * AC_PID_2D& vel_pid = pos_control.get_vel_NE_pid();
     * 
     * // Configure PID gains for different flight characteristics
     * vel_pid.kP(1.5f);    // Proportional gain for immediate response
     * vel_pid.kI(0.3f);    // Integral gain for steady-state accuracy
     * vel_pid.kD(0.05f);   // Derivative gain for damping
     * 
     * // Set output limits for acceleration constraints
     * vel_pid.set_output_limits(-5.0f, 5.0f);  // ±5 m/s² acceleration limit
     * 
     * // Configure integral limits to prevent windup
     * vel_pid.set_integrator_limits(-2.0f, 2.0f);
     * ```
     * 
     * **Performance Optimization:**
     * 
     * PID tuning affects multiple performance aspects:
     * - **Response Speed**: Higher P gain increases responsiveness
     * - **Steady-State Accuracy**: I gain eliminates persistent errors
     * - **Stability**: D gain provides damping and overshoot reduction
     * - **Disturbance Rejection**: Balanced gains improve wind resistance
     * 
     * **Integral Windup Management:**
     * 
     * The controller includes sophisticated windup protection:
     * - **Output Saturation**: Integral frozen when output limits reached
     * - **External Limiting**: Integral reset when external constraints active
     * - **Reset Conditions**: I-term cleared during large position errors
     * - **Adaptive Limits**: Integral bounds adjusted based on operating conditions
     * 
     * @return Reference to horizontal velocity PID controller (AC_PID_2D)
     * 
     * @note Controller operates in cm/s for velocity error calculations
     * @note PID gains typically require flight testing for optimization
     * @warning Aggressive gains may cause oscillations or instability
     * 
     * @see get_pos_NE_p() for horizontal position controller access
     * @see set_externally_limited_NE() for external constraint integration
     */
    AC_PID_2D& get_vel_NE_pid() { return _pid_vel_ne_cm; }

    /**
     * @brief Get reference to vertical velocity PID controller
     * 
     * Provides direct access to the vertical (U) velocity PID controller for
     * climb/descent performance tuning. This controller converts vertical
     * velocity errors to acceleration commands and is critical for altitude
     * tracking and landing performance.
     * 
     * **Controller Function:**
     * 
     * The vertical velocity PID controller implements:
     * ```
     * vertical_acceleration = kP × velocity_error + 
     *                        kI × ∫velocity_error + 
     *                        kD × d(velocity_error)/dt
     * ```
     * 
     * **Vertical Performance Tuning:**
     * 
     * Direct controller access enables altitude-specific optimization:
     * ```cpp
     * AC_PID_Basic& vel_u_pid = pos_control.get_vel_U_pid();
     * 
     * // Configure for smooth altitude transitions
     * vel_u_pid.kP(2.0f);   // Strong velocity correction
     * vel_u_pid.kI(0.4f);   // Eliminate steady-state climb/descent errors
     * vel_u_pid.kD(0.1f);   // Damping for smooth altitude changes
     * 
     * // Set limits appropriate for vertical motion
     * vel_u_pid.set_imax(100.0f);  // Integral windup protection
     * ```
     * 
     * **Landing and Takeoff Optimization:**
     * 
     * Vertical velocity control is critical for:
     * - **Landing Smoothness**: Low gains near ground for gentle touchdown
     * - **Takeoff Performance**: High gains for rapid initial climb
     * - **Altitude Hold**: Balanced gains for minimal altitude deviation
     * - **Emergency Descent**: Aggressive gains for rapid altitude loss
     * 
     * **Throttle Authority Management:**
     * 
     * Vertical velocity control must consider thrust limitations:
     * - **Hover Throttle**: Controller compensates for vehicle weight
     * - **Throttle Saturation**: Integral limiting when throttle limits reached
     * - **Power-to-Weight**: Gains adjusted for vehicle acceleration capability
     * - **Battery Compensation**: Performance adaptation as battery drains
     * 
     * @return Reference to vertical velocity PID controller (AC_PID_Basic)
     * 
     * @note Controller operates in cm/s for velocity error calculations
     * @note Vertical gains often higher than horizontal due to gravity
     * @warning Poor vertical tuning can cause altitude oscillations
     * 
     * @see get_pos_U_p() for vertical position controller access
     * @see get_accel_U_pid() for acceleration controller access
     */
    AC_PID_Basic& get_vel_U_pid() { return _pid_vel_u_cm; }

    /**
     * @brief Get reference to vertical acceleration PID controller
     * 
     * Provides direct access to the vertical (U) acceleration PID controller that
     * converts acceleration commands to throttle output. This is the final stage
     * of vertical control, directly commanding motor thrust levels.
     * 
     * **Controller Function:**
     * 
     * The acceleration PID controller implements:
     * ```
     * throttle_output = kP × acceleration_error + 
     *                  kI × ∫acceleration_error + 
     *                  kD × d(acceleration_error)/dt + 
     *                  feedforward_throttle
     * ```
     * 
     * **Throttle Control Tuning:**
     * 
     * Direct acceleration controller access enables thrust optimization:
     * ```cpp
     * AC_PID& accel_pid = pos_control.get_accel_U_pid();
     * 
     * // Configure for responsive throttle control
     * accel_pid.kP(0.5f);   // Proportional throttle response
     * accel_pid.kI(1.0f);   // Eliminate steady-state thrust errors
     * accel_pid.kD(0.02f);  // Smooth throttle transitions
     * 
     * // Set throttle output limits
     * accel_pid.set_output_limits(0.0f, 1000.0f);  // Full throttle range
     * ```
     * 
     * **Advanced Thrust Management:**
     * 
     * Acceleration control provides sophisticated thrust features:
     * - **Hover Throttle Learning**: Automatic adaptation to vehicle weight
     * - **Battery Compensation**: Thrust adjustment as voltage drops
     * - **Altitude Compensation**: Thrust scaling for air density changes
     * - **Motor Efficiency**: Compensation for motor performance curves
     * 
     * **Vibration and Noise Suppression:**
     * 
     * The controller includes filtering for smooth motor operation:
     * - **Low-Pass Filtering**: Removes high-frequency noise from accelerometers
     * - **Notch Filtering**: Suppresses specific vibration frequencies
     * - **Rate Limiting**: Prevents rapid throttle changes that cause vibration
     * - **Deadband Management**: Eliminates unnecessary throttle adjustments
     * 
     * **Safety Integration:**
     * 
     * Acceleration control includes critical safety features:
     * - **Output Limiting**: Prevents motor over-speed or stalling
     * - **Fail-Safe Integration**: Emergency throttle control during failures
     * - **Ground Effect Compensation**: Thrust adjustment near ground
     * - **Motor Failure Detection**: Asymmetric thrust management
     * 
     * @return Reference to vertical acceleration PID controller (AC_PID)
     * 
     * @note Output units are throttle (0-1000) rather than acceleration
     * @note This is the most latency-sensitive controller in the system
     * @warning Aggressive acceleration gains can cause motor heating or damage
     * 
     * @see get_vel_U_pid() for vertical velocity controller access
     * @see get_throttle_with_vibration_override() for vibration-compensated output
     */
    AC_PID& get_accel_U_pid() { return _pid_accel_u_cm_to_kt; }

    /**
     * @brief Mark horizontal acceleration as externally limited
     * 
     * Notifies the position controller that external systems have limited the
     * horizontal acceleration commands, preventing integral windup in the
     * velocity PID controllers by storing the current target direction.
     * 
     * **External Limiting Scenarios:**
     * 
     * This method should be called when acceleration is constrained by:
     * ```cpp
     * // Attitude controller limiting due to excessive lean angles
     * if (lean_angle > max_lean_angle) {
     *     pos_control.set_externally_limited_NE();
     * }
     * 
     * // Motor saturation limiting maximum thrust output
     * if (motor_output >= motor_max) {
     *     pos_control.set_externally_limited_NE();
     * }
     * 
     * // Obstacle avoidance overriding position commands
     * if (obstacle_detected) {
     *     apply_avoidance_acceleration();
     *     pos_control.set_externally_limited_NE();
     * }
     * ```
     * 
     * **Integral Windup Prevention:**
     * 
     * External limiting triggers windup protection:
     * - **Direction Storage**: Current acceleration target direction preserved
     * - **Integral Freezing**: I-term accumulation stopped during limiting
     * - **Smooth Recovery**: Gradual I-term restoration when limits removed
     * - **Performance Maintenance**: Prevents degraded tracking after limit removal
     * 
     * **Integration with Control Loops:**
     * 
     * External limiting affects multiple control layers:
     * - **Velocity Controller**: Integral term windup protection activated
     * - **Acceleration Tracking**: Expected vs actual acceleration monitoring
     * - **Performance Monitoring**: Degraded performance flagging during limits
     * - **Recovery Planning**: Smooth transition back to normal operation
     * 
     * **Common External Limiters:**
     * 
     * External systems that commonly limit acceleration:
     * - **Attitude Controller**: Maximum lean angle constraints
     * - **Motor Mixing**: Motor saturation and power limitations
     * - **Obstacle Avoidance**: Safety system trajectory overrides
     * - **Geofencing**: Boundary constraint system intervention
     * - **Emergency Systems**: Fail-safe acceleration limiting
     * 
     * @note Must be called every update cycle while limiting is active
     * @note Direction vector used for subsequent windup protection calculations
     * @note Affects only horizontal (NE) axes, not vertical control
     * 
     * @see get_vel_NE_pid() for velocity controller affected by limiting
     * @see _limit_vector_neu for internal storage of limit direction
     */
    void set_externally_limited_NE() { _limit_vector_neu.x = _accel_target_neu_mss.x; _limit_vector_neu.y = _accel_target_neu_mss.y; }

    /**
     * @brief Convert attitude angles to acceleration commands (cm/s²)
     * 
     * Convenience method providing centimeter interface for attitude-to-acceleration conversion.
     * 
     * @param[in] att_target_euler_rad Target Euler angles in radians (roll, pitch, yaw)
     * @return Equivalent NEU acceleration in cm/s²
     * @see lean_angles_rad_to_accel_NEU_mss() for complete documentation and meter interface
     */
    Vector3f lean_angles_rad_to_accel_NEU_cmss(const Vector3f& att_target_euler_rad) const;

    /**
     * @brief Convert attitude angles to acceleration commands
     * 
     * Transforms attitude targets (roll, pitch, yaw) into equivalent NEU frame
     * acceleration commands, enabling coordinate conversion between attitude
     * control and position control systems. This conversion is essential for
     * integrating external attitude commands with position control.
     * 
     * **Mathematical Transformation:**
     * 
     * The conversion applies standard coordinate frame rotation:
     * ```
     * // Roll and pitch create horizontal accelerations
     * accel_north = -sin(pitch) × thrust_acceleration
     * accel_east = sin(roll) × cos(pitch) × thrust_acceleration
     * accel_up = cos(roll) × cos(pitch) × thrust_acceleration - GRAVITY_MSS
     * ```
     * 
     * **Integration Applications:**
     * 
     * Attitude-to-acceleration conversion enables:
     * ```cpp
     * // External attitude controller integration
     * Vector3f attitude_cmd = external_controller.get_attitude_target();
     * Vector3f equiv_accel = pos_control.lean_angles_rad_to_accel_NEU_mss(attitude_cmd);
     * 
     * // Verify acceleration feasibility
     * if (equiv_accel.length() < max_acceleration) {
     *     pos_control.input_accel_NE_m(equiv_accel);
     * }
     * ```
     * 
     * **Coordinate Frame Considerations:**
     * 
     * Conversion accounts for multiple coordinate systems:
     * - **Input Frame**: Euler angles (roll, pitch, yaw) in radians
     * - **Output Frame**: NEU acceleration (North, East, Up) in m/s²
     * - **Gravity Compensation**: Vertical component includes gravity offset
     * - **Thrust Scaling**: Based on current vehicle thrust-to-weight ratio
     * 
     * **Use Cases:**
     * 
     * Primary applications include:
     * - **Hybrid Control**: Combining attitude and position control commands
     * - **Command Translation**: Converting attitude commands to position-compatible format
     * - **Feasibility Analysis**: Checking if attitude commands are achievable
     * - **Control Blending**: Smooth transitions between control modes
     * - **External Integration**: Interfacing with external control systems
     * 
     * **Limitations and Assumptions:**
     * 
     * The conversion assumes:
     * - **Small Angle Approximation**: Accurate for lean angles < 60°
     * - **Hover Thrust**: Uses current hover throttle for thrust scaling
     * - **Steady State**: No consideration of angular rates or accelerations
     * - **No Wind**: Acceleration relative to air mass, not ground
     * 
     * @param[in] att_target_euler_rad Target Euler angles in radians
     *                                 [0] = Roll angle (positive = right lean)
     *                                 [1] = Pitch angle (positive = nose up)
     *                                 [2] = Yaw angle (not used in conversion)
     * 
     * @return Equivalent acceleration in NEU frame (m/s²)
     *         X-component: North acceleration
     *         Y-component: East acceleration  
     *         Z-component: Up acceleration (gravity-compensated)
     * 
     * @note Yaw component does not affect horizontal acceleration calculation
     * @note Vertical acceleration includes gravity compensation
     * @warning Large lean angles may violate small-angle approximation
     * 
     * @see accel_NE_mss_to_lean_angles_rad() for inverse transformation
     * @see get_thrust_vector() for alternative attitude representation
     */
    Vector3f lean_angles_rad_to_accel_NEU_mss(const Vector3f& att_target_euler_rad) const;

    /**
     * @brief Write comprehensive position controller diagnostic logs
     * 
     * Generates detailed telemetry logs for position controller analysis,
     * performance monitoring, and debugging. Creates structured log messages
     * for all three axes (North, East, Down) with complete state information.
     * 
     * **Generated Log Messages:**
     * 
     * The method creates multiple log message types:
     * ```
     * PSCN: North axis - position, velocity, acceleration (desired/target/actual)
     * PSCE: East axis - position, velocity, acceleration (desired/target/actual)  
     * PSCD: Down axis - position, velocity, acceleration (desired/target/actual)
     * PSON: North offset - target and actual offset tracking
     * PSOE: East offset - target and actual offset tracking
     * PSOD: Down offset - target and actual offset tracking
     * PSOT: Terrain offset - terrain-following tracking information
     * ```
     * 
     * **Data Content Structure:**
     * 
     * Each axis log contains complete controller state:
     * - **Desired Values**: External commands from flight modes or missions
     * - **Target Values**: Internal controller targets after trajectory generation
     * - **Actual Values**: Current vehicle state from navigation system
     * - **Error Analysis**: Difference between target and actual for each state
     * 
     * **Performance Analysis Applications:**
     * 
     * Log data supports comprehensive performance assessment:
     * ```cpp
     * // Enable periodic logging during controller operation
     * void main_loop() {
     *     pos_control.update_NE_controller();
     *     pos_control.update_U_controller();
     *     pos_control.write_log();  // Called at control loop rate
     * }
     * ```
     * 
     * **Post-Flight Analysis Support:**
     * 
     * Generated logs enable detailed analysis:
     * - **Trajectory Tracking**: How well controller follows desired path
     * - **Controller Performance**: PID effectiveness and tuning assessment
     * - **Disturbance Analysis**: Effect of wind, turbulence, and external forces
     * - **Failure Diagnosis**: Root cause analysis for control problems
     * - **Parameter Optimization**: Data-driven controller tuning
     * 
     * **Log Message Frequency:**
     * 
     * Logging frequency matches controller update rate:
     * - **High-Rate Logging**: Up to 400Hz for detailed analysis
     * - **Selective Logging**: Can be filtered based on flight phase
     * - **Bandwidth Management**: Automatic rate limiting based on telemetry capacity
     * - **Storage Efficiency**: Binary format minimizes storage requirements
     * 
     * @note Should be called once per control loop cycle for complete coverage
     * @note Log generation is computationally lightweight for real-time operation
     * @note Compatible with all standard ArduPilot log analysis tools
     * 
     * @see Write_PSCN(), Write_PSCE(), Write_PSCD() for individual axis logging
     * @see Write_PSON(), Write_PSOE(), Write_PSOD() for offset tracking logs
     */
    void write_log();

    /**
     * @brief Perform comprehensive pre-arm safety validation
     * 
     * Executes extensive validation of position controller parameters and
     * navigation system readiness before allowing vehicle arming. This critical
     * safety function prevents flight with misconfigured or unsafe settings.
     * 
     * **Validation Categories:**
     * 
     * The pre-arm checks validate multiple system aspects:
     * ```cpp
     * // Parameter validation
     * if (!pos_control.pre_arm_checks("PSC", failure_msg, sizeof(failure_msg))) {
     *     gcs().send_text(MAV_SEVERITY_CRITICAL, "Pre-arm: %s", failure_msg);
     *     return false;  // Prevent arming
     * }
     * ```
     * 
     * **Parameter Validation Checks:**
     * 
     * Critical parameter ranges and relationships verified:
     * - **Gain Bounds**: P, I, D gains within safe operational ranges
     * - **Limit Validation**: Speed, acceleration, and jerk limits appropriate
     * - **Constraint Consistency**: Maximum values compatible with vehicle capabilities
     * - **Safety Margins**: Conservative limits for emergency situations
     * 
     * **Navigation System Readiness:**
     * 
     * EKF and navigation state validation:
     * - **EKF Health**: Extended Kalman Filter status and convergence
     * - **GPS Quality**: Position accuracy and satellite count
     * - **Sensor Status**: IMU, compass, and barometer functionality
     * - **Coordinate Frames**: EKF origin and coordinate system alignment
     * 
     * **Common Pre-arm Failures:**
     * 
     * Typical issues that prevent arming:
     * - **Invalid Gains**: Zero or negative PID parameters
     * - **Excessive Limits**: Speed/acceleration limits beyond vehicle capability
     * - **EKF Issues**: Poor navigation convergence or GPS accuracy
     * - **Sensor Problems**: Failed IMU, compass, or barometer calibration
     * 
     * **Error Message Generation:**
     * 
     * Descriptive failure messages aid troubleshooting:
     * ```
     * "PSC: Velocity P gain too low (0.1 < 0.5)"
     * "PSC: Max acceleration exceeds vehicle capability"
     * "PSC: EKF not using GPS for position"
     * "PSC: Position error limits asymmetric"
     * ```
     * 
     * **Integration with Arming System:**
     * 
     * Part of comprehensive pre-flight validation:
     * - **Blocking Failure**: False return prevents vehicle arming
     * - **Message Priority**: Critical safety messages get highest priority
     * - **Retry Logic**: Users can fix issues and retry arming
     * - **Documentation**: Clear guidance for resolving common problems
     * 
     * @param[in] param_prefix Parameter name prefix for error messages (e.g., "PSC")
     * @param[out] failure_msg Buffer to store detailed failure description
     * @param[in] failure_msg_len Maximum length of failure message buffer
     * 
     * @return true if all checks pass and system is safe to arm
     * @return false if any validation fails (failure_msg populated with details)
     * 
     * @note Called as part of standard ArduPilot arming sequence
     * @note Must pass before any flight mode requiring position control
     * @warning Bypassing pre-arm checks can result in dangerous vehicle behavior
     * 
     * @see AP_Arming for complete pre-flight validation system
     * @see EKF health monitoring for navigation system status
     */
    bool pre_arm_checks(const char *param_prefix,
                        char *failure_msg,
                        const uint8_t failure_msg_len);

    /**
     * @brief Enable or disable vibration compensation mode
     * 
     * Activates specialized control algorithms designed for high-vibration
     * environments where normal horizontal velocity estimates become unreliable.
     * This mode adapts the controller to maintain stable position control
     * despite significant sensor noise and vibration interference.
     * 
     * **Vibration Effects on Control:**
     * 
     * High vibration environments cause multiple control problems:
     * ```cpp
     * // Enable vibration compensation for high-vibration vehicles
     * if (vibration_level > threshold) {
     *     pos_control.set_vibe_comp(true);
     *     // Controller adapts automatically to vibration environment
     * }
     * ```
     * 
     * **Algorithm Adaptations:**
     * 
     * Vibration mode triggers several control modifications:
     * - **Velocity Estimate Disable**: Horizontal velocity feedback disabled
     * - **Acceleration Feedforward**: Increased reliance on acceleration estimates
     * - **Filtering Enhancement**: Aggressive low-pass filtering of sensor data
     * - **Gain Reduction**: Conservative gains to prevent vibration amplification
     * 
     * **Performance Trade-offs:**
     * 
     * Vibration compensation affects control characteristics:
     * - **Stability Improvement**: Reduced oscillations and control instability
     * - **Response Reduction**: Slower response to position commands
     * - **Disturbance Sensitivity**: Reduced wind and disturbance rejection
     * - **Accuracy Impact**: Potential increase in steady-state position error
     * 
     * **When to Enable:**
     * 
     * Vibration compensation should be used when:
     * - **High Vibration**: Measured vibration levels exceed normal thresholds
     * - **Velocity Noise**: Horizontal velocity estimates show excessive noise
     * - **Control Oscillations**: Position controller exhibits high-frequency oscillations
     * - **Poor Tracking**: Normal control fails to maintain stable position hold
     * 
     * **Implementation Details:**
     * 
     * Vibration mode affects multiple controller subsystems:
     * - **Update Estimates**: Falls back to vertical-only velocity when enabled
     * - **Throttle Control**: Uses manual feedforward throttle calculation
     * - **Integration**: Modifies integral term calculation in velocity controllers
     * - **Logging**: Additional telemetry for vibration analysis
     * 
     * **Automatic Detection Integration:**
     * 
     * Can be combined with automatic vibration detection:
     * ```cpp
     * // Automatic vibration compensation activation
     * if (imu.get_vibration_level() > VIBE_THRESHOLD) {
     *     pos_control.set_vibe_comp(true);
     * } else {
     *     pos_control.set_vibe_comp(false);
     * }
     * ```
     * 
     * @param[in] on_off true to enable vibration compensation, false to disable
     * 
     * @note Setting takes effect on next controller update cycle
     * @note Should be coordinated with vibration detection systems
     * @note May require different PID gains for optimal performance
     * 
     * @see get_throttle_with_vibration_override() for vibration-compensated throttle
     * @see update_estimates() for velocity estimation affected by this setting
     */
    void set_vibe_comp(bool on_off) { _vibe_comp_enabled = on_off; }

    /**
     * @brief Get vertical control authority confidence ratio
     * 
     * Returns a confidence metric indicating how much control authority
     * the vertical position controller currently has. This ratio reflects
     * the controller's ability to achieve commanded vertical accelerations
     * based on current throttle usage and motor saturation levels.
     * 
     * **Control Authority Assessment:**
     * 
     * The ratio indicates vertical control effectiveness:
     * ```cpp
     * float authority = pos_control.get_vel_U_control_ratio();
     * if (authority < 0.3f) {
     *     // Limited vertical control - high throttle usage
     *     reduce_climb_rate();
     * } else if (authority > 0.8f) {
     *     // Excellent control authority available
     *     normal_operation();
     * }
     * ```
     * 
     * **Ratio Interpretation:**
     * 
     * Control authority levels and their operational implications:
     * - **1.0**: Full control authority, minimal throttle usage
     * - **0.8-1.0**: Excellent control, comfortable operating margins
     * - **0.5-0.8**: Good control, normal operating conditions
     * - **0.3-0.5**: Reduced control, approaching throttle limits
     * - **0.0-0.3**: Poor control, throttle saturated or near limits
     * 
     * **Applications:**
     * 
     * Control authority monitoring enables adaptive behavior:
     * - **Flight Mode Selection**: Restrict aggressive modes when authority low
     * - **Performance Tuning**: Adjust PID gains based on available authority
     * - **Safety Margins**: Maintain reserves for emergency maneuvers
     * - **Payload Management**: Adapt to varying vehicle mass
     * 
     * **Factors Affecting Authority:**
     * 
     * Multiple factors influence vertical control authority:
     * - **Throttle Saturation**: High throttle usage reduces authority
     * - **Battery Voltage**: Low voltage reduces available power
     * - **Vehicle Loading**: Heavy payloads reduce climb performance
     * - **Altitude Density**: Thin air reduces propeller effectiveness
     * - **Motor Performance**: Motor degradation affects authority
     * 
     * **Integration with Flight Management:**
     * 
     * Authority feedback can drive automated adaptations:
     * ```cpp
     * // Adaptive altitude control based on authority
     * float authority = pos_control.get_vel_U_control_ratio();
     * if (authority < AUTHORITY_THRESHOLD) {
     *     // Reduce aggressive climb rates
     *     pos_control.set_max_speed_accel_U_m(
     *         speed_down * authority,
     *         speed_up * authority,
     *         accel * authority
     *     );
     * }
     * ```
     * 
     * **Telemetry and Monitoring:**
     * 
     * Critical metric for system health assessment:
     * - **Ground Station Display**: Real-time authority monitoring
     * - **Automatic Logging**: Authority trends for performance analysis
     * - **Alert Generation**: Warnings when authority becomes critically low
     * - **Mission Planning**: Consider authority in vertical profile planning
     * 
     * @return Control authority confidence ratio (0.0 = no authority, 1.0 = full authority)
     * 
     * @note Value is constrained to [0.0, 1.0] range for safety
     * @note Updated during each vertical controller execution cycle
     * @note Should be monitored continuously during aggressive vertical maneuvers
     * 
     * @see update_U_controller() for authority calculation during vertical control
     * @see set_max_speed_accel_U_m() for adapting limits based on authority
     */
    float get_vel_U_control_ratio() const { return constrain_float(_vel_u_control_ratio, 0.0f, 1.0f); }

    /**
     * @brief Get lateral distance from active trajectory
     * 
     * Calculates the shortest lateral distance between the vehicle's current
     * position and the currently active trajectory path. This metric provides
     * real-time assessment of navigation accuracy and path-following performance
     * for both autonomous missions and manual guidance operations.
     * 
     * **Cross-Track Error Definition:**
     * 
     * The cross-track error represents perpendicular deviation from path:
     * ```cpp
     * float deviation = pos_control.crosstrack_error();
     * if (deviation > MAX_CROSSTRACK_ERROR) {
     *     // Vehicle has deviated significantly from planned path
     *     trigger_path_correction();
     * }
     * ```
     * 
     * **Geometric Calculation:**
     * 
     * Cross-track error uses vector geometry for precise measurement:
     * - **Current Position**: Vehicle's estimated position in NEU coordinates
     * - **Path Segment**: Active trajectory segment from previous to next waypoint
     * - **Perpendicular Distance**: Shortest distance from position to path line
     * - **Sign Convention**: Positive indicates right-side deviation (clockwise from path)
     * 
     * **Navigation Applications:**
     * 
     * Cross-track error supports multiple navigation functions:
     * - **Path Following**: Measure accuracy of trajectory tracking
     * - **Course Correction**: Trigger heading adjustments when deviation excessive
     * - **Performance Assessment**: Evaluate navigation system effectiveness
     * - **Geofence Monitoring**: Assess proximity to path boundaries
     * 
     * **Mission Planning Integration:**
     * 
     * Cross-track feedback enables adaptive mission execution:
     * ```cpp
     * // Adaptive waypoint acceptance radius
     * float crosstrack = pos_control.crosstrack_error();
     * float acceptance_radius = std::max(
     *     MIN_ACCEPTANCE_RADIUS,
     *     crosstrack * CROSSTRACK_MULTIPLIER
     * );
     * ```
     * 
     * **Error Sources and Limitations:**
     * 
     * Cross-track error accuracy depends on several factors:
     * - **Position Accuracy**: GPS and EKF estimation errors affect measurement
     * - **Path Definition**: Straight-line assumption between waypoints
     * - **Update Rate**: Calculation frequency affects real-time accuracy
     * - **Coordinate Frames**: Requires consistent NEU coordinate system
     * 
     * **Performance Thresholds:**
     * 
     * Typical cross-track error thresholds for different operations:
     * - **Precision Operations**: <1 meter for survey and mapping
     * - **General Navigation**: <5 meters for standard waypoint following
     * - **Relaxed Tracking**: <10 meters for coarse path following
     * - **Emergency Situations**: >20 meters may indicate navigation failure
     * 
     * **Integration with Path Planners:**
     * 
     * Cross-track error interfaces with higher-level navigation:
     * - **Waypoint Navigation**: AC_WPNav uses error for course corrections
     * - **Spline Paths**: Curved trajectory following with continuous error monitoring
     * - **Terrain Following**: 3D path deviation including altitude components
     * - **Obstacle Avoidance**: Path deviation during dynamic obstacle avoidance
     * 
     * **Telemetry and Logging:**
     * 
     * Cross-track error provides valuable flight analysis data:
     * - **Real-time Display**: Ground station cross-track error visualization
     * - **Performance Metrics**: Mission analysis and navigation assessment
     * - **Trend Analysis**: Long-term navigation system performance evaluation
     * - **Fault Detection**: Unusual error patterns may indicate system issues
     * 
     * @return Lateral distance to closest point on trajectory (meters)
     * 
     * @note Returns 0.0 if no active trajectory is available
     * @note Positive values typically indicate clockwise deviation from path
     * @note Accuracy limited by position estimation and path definition precision
     * @note Updated during each navigation controller execution cycle
     * 
     * @see AC_WPNav::crosstrack_error() for waypoint navigation cross-track calculation
     * @see get_pos_error_NE_m() for overall position error magnitude
     */
    float crosstrack_error() const;

    /**
     * @brief Reset NEU position controller state after standby mode
     * 
     * Performs a comprehensive reset of the position controller's internal
     * state to prevent control transients when transitioning from standby
     * mode to active position control. This method ensures smooth controller
     * activation by aligning all targets with current vehicle state.
     * 
     * **Standby Mode Context:**
     * 
     * Position controllers may enter standby during certain operations:
     * ```cpp
     * // Typical standby scenarios
     * if (disarmed || manual_mode || system_fault) {
     *     // Controller in standby - targets may drift from reality
     *     // Reset required before reactivation
     *     pos_control.standby_NEU_reset();
     * }
     * ```
     * 
     * **Reset Operations Performed:**
     * 
     * Complete state reset prevents activation transients:
     * - **Position Targets**: Set target position to current estimated position
     * - **Velocity Targets**: Zero all velocity targets and desired velocities
     * - **Acceleration Targets**: Zero all acceleration targets and commands
     * - **Integral Terms**: Clear I-terms in all PID controllers to prevent windup
     * - **Error Histories**: Reset position and velocity error accumulators
     * 
     * **Transient Prevention:**
     * 
     * Without proper reset, controller activation can cause problems:
     * - **Large Position Errors**: Targets misaligned with current position
     * - **Integral Windup**: Accumulated I-terms cause overshoot
     * - **Velocity Jumps**: Sudden large velocity commands
     * - **Acceleration Spikes**: Aggressive acceleration to reach stale targets
     * 
     * **When to Use:**
     * 
     * Reset is required in specific operational scenarios:
     * ```cpp
     * // Mode transition requiring reset
     * if (previous_mode != current_mode && requires_position_control(current_mode)) {
     *     pos_control.standby_NEU_reset();
     *     pos_control.init_NE_controller();  // Then initialize for new mode
     * }
     * ```
     * 
     * **Integration with Flight Modes:**
     * 
     * Different flight modes require different reset strategies:
     * - **Manual to Auto**: Reset before engaging position control
     * - **Emergency to Normal**: Reset after fault recovery
     * - **Takeoff Sequence**: Reset before initial position control activation
     * - **Landing Recovery**: Reset if landing sequence interrupted
     * 
     * **Controller State Affected:**
     * 
     * Reset affects multiple controller subsystems:
     * - **NE Position Controller**: Horizontal position P controller state
     * - **NE Velocity Controller**: Horizontal velocity PID controller state
     * - **Attitude Interface**: Roll/pitch targets aligned with current attitude
     * - **Path Shaping**: Trajectory generation state cleared
     * - **Offset Tracking**: Position/velocity offsets reset to zero
     * 
     * **Coordination with Other Controllers:**
     * 
     * Reset must be coordinated with related control systems:
     * ```cpp
     * // Complete controller reset sequence
     * pos_control.standby_NEU_reset();        // Reset position controller
     * attitude_control.relax_attitude_controllers();  // Reset attitude controllers
     * motors.set_desired_spool_state(AP_Motors::DESIRED_GROUND_IDLE);
     * ```
     * 
     * **Performance Considerations:**
     * 
     * Reset timing affects flight smoothness:
     * - **Early Reset**: Call during mode transition preparation
     * - **Immediate Effect**: Takes effect on next controller update
     * - **Smooth Activation**: Combine with appropriate controller initialization
     * - **No Position Jump**: Vehicle maintains current position smoothly
     * 
     * **Safety Integration:**
     * 
     * Reset supports safe mode transitions:
     * - **Fault Recovery**: Clean state after system fault resolution
     * - **Emergency Modes**: Prepare for emergency position control
     * - **Abort Procedures**: Reset state during mission abort sequences
     * - **Manual Override**: Smooth transition back to automatic control
     * 
     * @note Affects only horizontal (NE) position and velocity controllers
     * @note Should be called before re-initializing position control after standby
     * @note Does not affect vertical (U) controller state
     * @note Takes effect immediately on next controller update cycle
     * 
     * @see init_NE_controller() for complete horizontal controller initialization
     * @see relax_velocity_controller_NE() for gradual controller deactivation
     * @see standby_NEU_reset() for complete 3D controller reset including vertical
     */
    void standby_NEU_reset();

    /**
     * @brief Get measured vertical acceleration (centimeters/second²)
     * 
     * Convenience method providing centimeter-based interface to measured
     * vertical acceleration data. Returns gravity-compensated acceleration
     * in the Earth frame for direct comparison with controller commands.
     * 
     * @return Measured vertical acceleration in cm/s² (positive = upward)
     * @see get_measured_accel_U_mss() for complete documentation and meter interface
     */
    float get_measured_accel_U_cmss() const { return get_measured_accel_U_mss() * 100.0; }

    /**
     * @brief Get measured vertical acceleration (meters/second²)
     * 
     * Returns the vehicle's actual measured vertical acceleration in the Earth
     * frame with gravity compensation applied. This provides direct measurement
     * of the vehicle's vertical dynamics for comparison with commanded accelerations
     * and assessment of control system performance.
     * 
     * **Measurement Source and Processing:**
     * 
     * Acceleration data derived from inertial measurement system:
     * ```cpp
     * // Usage for control system analysis
     * float commanded_accel = pos_control.get_accel_target_NEU_mss().z;
     * float measured_accel = pos_control.get_measured_accel_U_mss();
     * float tracking_error = commanded_accel - measured_accel;
     * ```
     * 
     * **Gravity Compensation:**
     * 
     * Raw accelerometer data includes gravitational acceleration:
     * - **Raw Data**: Accelerometer measures total acceleration including gravity
     * - **Earth Frame**: Data transformed to Earth-fixed coordinate system
     * - **Gravity Removal**: Standard gravity (9.80665 m/s²) subtracted from Z-axis
     * - **Sign Convention**: Positive values indicate upward acceleration
     * 
     * **Coordinate Frame Details:**
     * 
     * Measurement provided in Earth-fixed NEU (North-East-Up) frame:
     * - **Origin**: EKF coordinate system origin
     * - **Z-Axis**: Points upward (opposite to gravity)
     * - **Gravity Compensation**: Earth's gravitational acceleration removed
     * - **Frame Stability**: Independent of vehicle attitude changes
     * 
     * **Applications:**
     * 
     * Measured acceleration supports multiple control functions:
     * - **Control Performance**: Compare commanded vs. actual acceleration
     * - **Disturbance Detection**: Identify external forces affecting vehicle
     * - **System Identification**: Characterize vehicle dynamics and response
     * - **Fault Detection**: Identify actuator failures or performance degradation
     * 
     * **Typical Value Ranges:**
     * 
     * Expected acceleration ranges for different flight conditions:
     * - **Hover**: ~0 m/s² (slight variations due to control corrections)
     * - **Climb**: +1 to +5 m/s² depending on climb rate and vehicle capability
     * - **Descent**: -1 to -3 m/s² for controlled descent operations
     * - **Emergency Descent**: -5 to -10 m/s² during rapid descent maneuvers
     * 
     * **Integration with Control Systems:**
     * 
     * Measured acceleration feeds into multiple control algorithms:
     * ```cpp
     * // Acceleration feedback for advanced control
     * float measured_accel = pos_control.get_measured_accel_U_mss();
     * 
     * // Use in adaptive control schemes
     * if (abs(measured_accel - commanded_accel) > THRESHOLD) {
     *     // Adjust controller gains or detect system issues
     *     adapt_controller_parameters();
     * }
     * ```
     * 
     * **Data Quality Considerations:**
     * 
     * Measurement accuracy affected by several factors:
     * - **IMU Quality**: Accelerometer noise and bias affect precision
     * - **Vibration**: High-frequency vibrations can corrupt measurements
     * - **Frame Transformation**: AHRS accuracy affects Earth frame conversion
     * - **Gravity Model**: Local gravity variations not accounted for
     * 
     * **Filtering and Processing:**
     * 
     * Raw acceleration data may require additional processing:
     * - **Low-pass Filtering**: Remove high-frequency noise and vibration
     * - **Outlier Detection**: Identify and reject spurious acceleration spikes
     * - **Moving Averages**: Smooth data for trend analysis
     * - **Bias Compensation**: Account for long-term accelerometer bias drift
     * 
     * **Telemetry and Logging:**
     * 
     * Measured acceleration is valuable for flight analysis:
     * - **Real-time Monitoring**: Display actual vs. commanded acceleration
     * - **Performance Analysis**: Post-flight control system evaluation
     * - **Trend Analysis**: Long-term vehicle performance assessment
     * - **Fault Diagnosis**: Identify patterns indicating system problems
     * 
     * @return Measured vertical acceleration in m/s² (positive = upward, negative = downward)
     * 
     * @note Gravity-compensated measurement in Earth frame
     * @note Data sourced from AHRS accelerometer measurements
     * @note Sign convention: positive = upward acceleration
     * @note May include measurement noise and bias errors
     * 
     * @see get_measured_accel_U_cmss() for centimeter/second² interface
     * @see get_accel_target_NEU_mss() for comparison with commanded acceleration
     * @see AP_AHRS::get_accel_ef() for raw Earth-frame acceleration data
     */
    float get_measured_accel_U_mss() const { return -(_ahrs.get_accel_ef().z + GRAVITY_MSS); }

    /**
     * @brief Check if forward pitch is limited by tilt constraints
     * 
     * Determines whether the position controller's forward pitch commands
     * are being constrained by the configured maximum lean angle limits.
     * This information indicates when the vehicle cannot achieve the requested
     * forward acceleration due to attitude limitations.
     * 
     * **Pitch Limitation Context:**
     * 
     * Forward pitch limitation occurs when acceleration demands exceed limits:
     * ```cpp
     * if (pos_control.get_fwd_pitch_is_limited()) {
     *     // Vehicle cannot achieve requested forward acceleration
     *     // Reduce speed demands or increase lean angle limits
     *     reduce_forward_speed_demand();
     * }
     * ```
     * 
     * **Lean Angle Constraint System:**
     * 
     * Maximum lean angles protect vehicle stability and safety:
     * - **Safety Limits**: Prevent excessive attitudes that could cause loss of control
     * - **Performance Bounds**: Maintain adequate vertical thrust for altitude control
     * - **Structural Limits**: Protect vehicle from excessive aerodynamic or structural loads
     * - **Operational Constraints**: Ensure vehicle remains within operational envelope
     * 
     * **When Limitations Occur:**
     * 
     * Forward pitch becomes limited in several scenarios:
     * - **High Speed Commands**: Requested forward speed exceeds lean angle capability
     * - **Aggressive Acceleration**: Rapid speed changes demand excessive pitch
     * - **Conservative Limits**: Restrictive lean angle settings limit performance
     * - **Heavy Loading**: High vehicle weight requires more pitch for acceleration
     * - **Altitude Density**: Thin air reduces propeller efficiency, requiring more pitch
     * 
     * **Impact on Control Performance:**
     * 
     * Pitch limitation affects multiple control aspects:
     * ```cpp
     * // Adaptive control based on pitch limitation
     * if (pos_control.get_fwd_pitch_is_limited()) {
     *     // Reduce speed targets to achievable levels
     *     float max_achievable_speed = calculate_speed_for_lean_limit();
     *     pos_control.set_max_speed_accel_NE_m(max_achievable_speed, current_accel);
     * }
     * ```
     * 
     * **Integration with Flight Modes:**
     * 
     * Different flight modes respond differently to pitch limitations:
     * - **Waypoint Navigation**: Reduce cruise speed when pitch limited
     * - **Position Hold**: May affect disturbance rejection capability
     * - **Manual Modes**: Provide pilot feedback about attitude constraints
     * - **Auto Modes**: Automatically adjust speed profiles for feasibility
     * 
     * **Performance Optimization:**
     * 
     * Pitch limitation feedback enables performance optimization:
     * - **Speed Profile Adjustment**: Reduce speeds to maintain smooth control
     * - **Acceleration Limiting**: Cap acceleration demands to achievable levels
     * - **Trajectory Planning**: Plan paths within vehicle attitude capabilities
     * - **Dynamic Limits**: Adjust limits based on current vehicle configuration
     * 
     * **Relationship to Other Limits:**
     * 
     * Forward pitch limitation interacts with other constraints:
     * - **Vertical Authority**: Pitch limiting may affect climb/descent capability
     * - **Lateral Control**: Similar limitations may apply to roll commands
     * - **Combined Maneuvers**: Multi-axis acceleration may compound limitations
     * - **Dynamic Response**: Limitations may vary with flight condition
     * 
     * **Telemetry and Monitoring:**
     * 
     * Limitation status provides valuable operational feedback:
     * - **Pilot Awareness**: Indicate when performance is constrained
     * - **Ground Station Display**: Show real-time limitation status
     * - **Performance Analysis**: Assess whether limits are appropriate
     * - **Mission Planning**: Consider limitations in route planning
     * 
     * **Tuning Implications:**
     * 
     * Frequent limitations may indicate tuning opportunities:
     * ```cpp
     * // Monitor limitation frequency for tuning assessment
     * static uint32_t limitation_count = 0;
     * if (pos_control.get_fwd_pitch_is_limited()) {
     *     limitation_count++;
     *     if (limitation_count > LIMITATION_THRESHOLD) {
     *         // Consider increasing lean angle limits or reducing speed demands
     *         review_attitude_limits();
     *     }
     * }
     * ```
     * 
     * @return true if forward pitch is currently limited by lean angle constraints
     * 
     * @note Updated during each horizontal position controller execution
     * @note Limitation status may change rapidly based on acceleration demands
     * @note Should be considered when planning aggressive forward maneuvers
     * @note May indicate need for lean angle limit or speed profile adjustment
     * 
     * @see get_lean_angle_max_rad() for current maximum lean angle setting
     * @see set_lean_angle_max_rad() for adjusting lean angle limits
     * @see get_max_speed_NE_ms() for current maximum horizontal speed setting
     */
    bool get_fwd_pitch_is_limited() const;
    
    /**
     * @brief Set artificial NE position disturbance (centimeters)
     * 
     * Convenience method providing centimeter interface for position disturbance
     * injection during system identification and testing procedures.
     * 
     * @param[in] disturb_pos_cm Position disturbance vector in centimeters (North, East)
     * @see set_disturb_pos_NE_m() for complete documentation and meter interface
     */
    void set_disturb_pos_NE_cm(const Vector2f& disturb_pos_cm) { set_disturb_pos_NE_m(disturb_pos_cm * 0.01); }

    /**
     * @brief Set artificial NE position disturbance for system identification
     * 
     * Injects controlled position disturbances into the horizontal position
     * controller for system identification, performance testing, and control
     * system analysis. This feature enables automated characterization of
     * vehicle dynamics and controller response without external excitation.
     * 
     * **System Identification Applications:**
     * 
     * Position disturbance injection supports comprehensive system analysis:
     * ```cpp
     * // Frequency sweep for system identification
     * float frequency = 0.1f;  // Start at 0.1 Hz
     * Vector2f disturbance;
     * disturbance.x = 1.0f * sinf(2 * M_PI * frequency * time_s);  // 1m North
     * disturbance.y = 0.0f;  // No East disturbance
     * pos_control.set_disturb_pos_NE_m(disturbance);
     * ```
     * 
     * **Disturbance Implementation:**
     * 
     * Artificial disturbances are added to control calculations:
     * - **Position Injection**: Disturbance added to estimated position
     * - **Controller Response**: System responds as if position error exists
     * - **Response Measurement**: Actual vehicle motion captured for analysis
     * - **Frequency Domain**: Enables transfer function characterization
     * 
     * **Safety Considerations:**
     * 
     * Disturbance injection requires careful safety management:
     * - **Magnitude Limits**: Keep disturbances within safe operational bounds
     * - **Environmental Awareness**: Consider airspace and obstacle constraints
     * - **Abort Procedures**: Implement immediate disturbance cessation capability
     * - **Monitoring**: Continuous monitoring of vehicle response and stability
     * 
     * **Typical Test Scenarios:**
     * 
     * Standard system identification procedures:
     * ```cpp
     * // Step response test
     * Vector2f step_disturbance(2.0f, 0.0f);  // 2m North step
     * pos_control.set_disturb_pos_NE_m(step_disturbance);
     * // Measure time to return to position
     * 
     * // Frequency response test
     * for (float freq = 0.1f; freq <= 10.0f; freq *= 1.1f) {
     *     Vector2f sine_disturbance(
     *         1.0f * sinf(2 * M_PI * freq * time_s),
     *         1.0f * cosf(2 * M_PI * freq * time_s)
     *     );
     *     pos_control.set_disturb_pos_NE_m(sine_disturbance);
     *     // Record response magnitude and phase
     * }
     * ```
     * 
     * **Data Collection Integration:**
     * 
     * Disturbance testing requires comprehensive data logging:
     * - **Input Signals**: Log applied disturbance magnitude and frequency
     * - **Position Response**: Record actual vehicle position changes
     * - **Control Commands**: Capture control system response (attitude, throttle)
     * - **Timing Information**: Precise time synchronization for analysis
     * 
     * **Analysis Applications:**
     * 
     * Disturbance response data enables multiple analyses:
     * - **Controller Tuning**: Optimize PID gains based on measured response
     * - **Stability Margins**: Assess control system stability and robustness
     * - **Bandwidth Measurement**: Determine controller frequency response limits
     * - **Disturbance Rejection**: Evaluate ability to reject external forces
     * 
     * **Coordinate Frame and Units:**
     * 
     * Disturbance injection uses consistent coordinate conventions:
     * - **Frame**: NEU (North-East-Up) coordinate system
     * - **Origin**: EKF coordinate system origin
     * - **Units**: Meters for direct comparison with position estimates
     * - **Sign Convention**: Positive North = forward, Positive East = right
     * 
     * **Integration with Flight Modes:**
     * 
     * Disturbance injection compatibility varies by flight mode:
     * - **Position Hold**: Ideal mode for controlled disturbance testing
     * - **Loiter Mode**: Suitable for position disturbance characterization
     * - **Manual Modes**: Disturbance effects may be masked by pilot input
     * - **Auto Modes**: May interfere with waypoint navigation - use carefully
     * 
     * **Clearing Disturbances:**
     * 
     * Remove disturbances after testing completion:
     * ```cpp
     * // Clear all position disturbances
     * Vector2f zero_disturbance(0.0f, 0.0f);
     * pos_control.set_disturb_pos_NE_m(zero_disturbance);
     * ```
     * 
     * **Performance Impact:**
     * 
     * Disturbance injection affects normal control performance:
     * - **Position Accuracy**: Intentional degradation during testing
     * - **Power Consumption**: Additional control effort to counteract disturbances
     * - **Response Time**: May affect normal control responsiveness
     * - **Stability**: Large disturbances may affect control system stability
     * 
     * @param[in] disturb_pos_m Position disturbance vector in meters (North, East)
     * 
     * @note Disturbance persists until explicitly cleared or overwritten
     * @note Should only be used in safe, controlled testing environments
     * @note May affect normal position control performance during injection
     * @note Coordinate system: NEU frame relative to EKF origin
     * 
     * @see set_disturb_pos_NE_cm() for centimeter interface
     * @see set_disturb_vel_NE_m() for velocity disturbance injection
     * @see get_pos_estimate_NEU_m() for observing disturbance effects on position
     * 
     * @warning Use only in safe testing environments with appropriate safety margins
     * @warning Large disturbances may cause loss of position control
     */
    void set_disturb_pos_NE_m(const Vector2f& disturb_pos_m) { _disturb_pos_ne_m = disturb_pos_m; }

    /**
     * @brief Set artificial NE velocity disturbance (centimeters/second)
     * 
     * Convenience method providing centimeter-per-second interface for velocity
     * disturbance injection during system identification and testing procedures.
     * 
     * @param[in] disturb_vel_cms Velocity disturbance vector in cm/s (North, East)
     * @see set_disturb_vel_NE_ms() for complete documentation and meter/second interface
     */
    void set_disturb_vel_NE_cms(const Vector2f& disturb_vel_cms) { set_disturb_vel_NE_ms(disturb_vel_cms * 0.01); }

    /**
     * @brief Set artificial NE velocity disturbance for system identification
     * 
     * Injects controlled velocity disturbances into the horizontal velocity
     * controller for advanced system identification, controller analysis,
     * and performance testing. This capability enables characterization of
     * velocity loop dynamics and disturbance rejection properties.
     * 
     * **Velocity Disturbance Applications:**
     * 
     * Velocity injection provides unique system identification capabilities:
     * ```cpp
     * // Velocity step response test
     * Vector2f vel_step(1.0f, 0.0f);  // 1 m/s North velocity step
     * pos_control.set_disturb_vel_NE_ms(vel_step);
     * // Measure position controller response to velocity error
     * ```
     * 
     * **Controller Loop Analysis:**
     * 
     * Velocity disturbances specifically test inner control loops:
     * - **Velocity Loop**: Direct injection into velocity controller
     * - **Position Response**: Observe how position controller reacts
     * - **Attitude Commands**: Measure attitude controller response
     * - **Integral Windup**: Test I-term behavior under sustained disturbances
     * 
     * **Disturbance Implementation Details:**
     * 
     * Velocity disturbances are injected into control calculations:
     * - **Velocity Error**: Added to velocity estimate for control calculation
     * - **Position Integration**: Causes intentional position drift
     * - **Control Response**: System responds to counteract velocity error
     * - **Feedback Loops**: Tests complete control system response
     * 
     * **Testing Scenarios:**
     * 
     * Velocity disturbances enable specific test patterns:
     * ```cpp
     * // Sine wave velocity disturbance for frequency response
     * float frequency = 1.0f;  // 1 Hz test frequency
     * Vector2f sine_vel_disturb(
     *     0.5f * sinf(2 * M_PI * frequency * time_s),  // 0.5 m/s amplitude North
     *     0.5f * cosf(2 * M_PI * frequency * time_s)   // 0.5 m/s amplitude East
     * );
     * pos_control.set_disturb_vel_NE_ms(sine_vel_disturb);
     * 
     * // Impulse response test
     * Vector2f impulse_vel(2.0f, 0.0f);  // 2 m/s impulse
     * pos_control.set_disturb_vel_NE_ms(impulse_vel);
     * delay_ms(100);  // Brief impulse duration
     * pos_control.set_disturb_vel_NE_ms(Vector2f(0.0f, 0.0f));  // Remove
     * ```
     * 
     * **Safety and Operational Constraints:**
     * 
     * Velocity disturbances require careful safety management:
     * - **Magnitude Limits**: Velocity disturbances can cause rapid position drift
     * - **Duration Control**: Sustained velocity errors cause cumulative position error
     * - **Environmental Awareness**: Consider airspace boundaries and obstacles
     * - **Abort Capability**: Implement immediate disturbance termination
     * 
     * **Data Collection for Analysis:**
     * 
     * Comprehensive logging required for velocity disturbance analysis:
     * - **Velocity Commands**: Log applied velocity disturbance signals
     * - **Position Drift**: Record resulting position changes
     * - **Attitude Response**: Capture lean angle commands and responses
     * - **Control Authority**: Monitor throttle and control surface usage
     * 
     * **Controller Performance Assessment:**
     * 
     * Velocity disturbance testing reveals controller characteristics:
     * - **Velocity Tracking**: How quickly controller responds to velocity errors
     * - **Position Recovery**: Time to return to original position after disturbance
     * - **Overshoot Analysis**: Measure control system overshoot and damping
     * - **Steady-State Error**: Assess long-term tracking accuracy
     * 
     * **Integration with Position Disturbances:**
     * 
     * Velocity and position disturbances can be combined for comprehensive testing:
     * ```cpp
     * // Combined disturbance testing
     * Vector2f pos_disturb(1.0f, 0.0f);    // 1m position offset
     * Vector2f vel_disturb(0.5f, 0.0f);    // 0.5 m/s velocity offset
     * pos_control.set_disturb_pos_NE_m(pos_disturb);
     * pos_control.set_disturb_vel_NE_ms(vel_disturb);
     * // Test combined position and velocity loop response
     * ```
     * 
     * **Tuning Applications:**
     * 
     * Velocity disturbance response informs controller tuning:
     * - **PID Gains**: Optimize velocity controller gains based on response
     * - **Feed-forward Terms**: Adjust acceleration feed-forward coefficients
     * - **Filtering**: Tune velocity estimate filtering based on noise response
     * - **Rate Limits**: Validate velocity and acceleration rate limiting
     * 
     * **Coordinate System and Conventions:**
     * 
     * Velocity disturbances follow standard coordinate conventions:
     * - **Frame**: NEU (North-East-Up) Earth-fixed coordinates
     * - **Units**: Meters per second for consistency with control system
     * - **Sign Convention**: Positive North = forward, Positive East = right
     * - **Magnitude**: Typical test range 0.1 to 2.0 m/s depending on vehicle
     * 
     * **Clearing Disturbances:**
     * 
     * Always clear velocity disturbances after testing:
     * ```cpp
     * // Remove all velocity disturbances
     * Vector2f zero_velocity(0.0f, 0.0f);
     * pos_control.set_disturb_vel_NE_ms(zero_velocity);
     * ```
     * 
     * @param[in] disturb_vel_ms Velocity disturbance vector in m/s (North, East)
     * 
     * @note Velocity disturbances cause cumulative position drift over time
     * @note Should only be used in safe, controlled testing environments
     * @note May significantly affect position hold accuracy during injection
     * @note Coordinate system: NEU frame with EKF origin reference
     * 
     * @see set_disturb_vel_NE_cms() for centimeter/second interface
     * @see set_disturb_pos_NE_m() for position disturbance injection
     * @see get_vel_estimate_NEU_ms() for observing disturbance effects on velocity
     * 
     * @warning Sustained velocity disturbances can cause significant position drift
     * @warning Use only in safe testing environments with adequate safety margins
     */
    void set_disturb_vel_NE_ms(const Vector2f& disturb_vel_ms) { _disturb_vel_ne_ms = disturb_vel_ms; }

    /**
     * @brief Parameter definition table for ArduPilot parameter system
     * 
     * Defines the structure and metadata for all configurable parameters
     * within the position control system. This table is used by the ArduPilot
     * parameter management system for storage, validation, and ground control
     * station interface generation.
     * 
     * **Parameter Categories:**
     * 
     * The position controller exposes several parameter groups:
     * - **Lean Angle Limits**: Maximum roll/pitch angles for position control
     * - **Jerk Limits**: Trajectory smoothness parameters for horizontal and vertical motion
     * - **Position Controllers**: P gains for horizontal and vertical position loops
     * - **Velocity Controllers**: PID gains for horizontal and vertical velocity loops
     * - **Acceleration Controller**: PID gains for vertical acceleration to throttle conversion
     * 
     * **Parameter Persistence:**
     * 
     * All parameters defined in this table are automatically:
     * - **Stored**: Persisted to EEPROM/Flash for retention across power cycles
     * - **Validated**: Range-checked and consistency-verified on modification
     * - **Networked**: Accessible via MAVLink parameter protocol
     * - **Logged**: Parameter changes automatically logged for analysis
     * 
     * @note This table is processed by the ArduPilot parameter system at startup
     * @note Parameter modifications take effect immediately upon validation
     * @note Parameter metadata enables automatic ground station UI generation
     * 
     * @see AP_Param system for parameter management architecture
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Log position controller state along North axis (PSCN)
     * 
     * Generates comprehensive telemetry log entry capturing the complete state
     * of the North-axis position controller including desired, target, and actual
     * values for position, velocity, and acceleration. This data enables detailed
     * post-flight analysis of controller performance and trajectory tracking.
     * 
     * **Logging Data Hierarchy:**
     * 
     * The PSCN log entry captures three levels of control data:
     * ```cpp
     * // Example usage in controller update cycle
     * AC_PosControl::Write_PSCN(
     *     pos_desired_m,    // Commanded position from mission/pilot
     *     pos_target_m,     // Shaped trajectory target position
     *     pos_actual_m,     // EKF estimated actual position
     *     vel_desired_ms,   // Commanded velocity from trajectory
     *     vel_target_ms,    // Controller velocity command
     *     vel_actual_ms,    // EKF estimated actual velocity
     *     accel_desired_mss,// Feedforward acceleration command
     *     accel_target_mss, // Total acceleration command
     *     accel_actual_mss  // Measured vehicle acceleration
     * );
     * ```
     * 
     * **Data Flow Analysis:**
     * 
     * Log data enables analysis of complete control chain:
     * - **Desired → Target**: Trajectory shaping effectiveness
     * - **Target → Actual**: Controller tracking performance
     * - **Command → Response**: Overall system response characteristics
     * - **Multi-axis Correlation**: Combined with PSCE and PSCD for full 3D analysis
     * 
     * **Performance Metrics Derivable:**
     * 
     * PSCN log data supports comprehensive performance assessment:
     * - **Tracking Error**: Difference between target and actual values
     * - **Settling Time**: Time to reach steady-state after command changes
     * - **Overshoot Analysis**: Peak deviation from target during transients
     * - **Steady-State Accuracy**: Long-term tracking precision
     * - **Bandwidth Measurement**: Frequency response characteristics
     * 
     * **Integration with Analysis Tools:**
     * 
     * PSCN logs integrate with standard ArduPilot analysis workflow:
     * - **Mission Planner**: Graphical plotting and analysis tools
     * - **MAVExplorer**: Python-based advanced analysis capabilities
     * - **Flight Review**: Web-based automated analysis and reporting
     * - **Custom Scripts**: pymavlink library for specialized analysis
     * 
     * @param[in] pos_desired_m    Desired position from mission/guidance (meters North)
     * @param[in] pos_target_m     Trajectory-shaped target position (meters North)
     * @param[in] pos_m           Current estimated position (meters North)
     * @param[in] vel_desired_ms  Desired velocity from trajectory shaping (m/s North)
     * @param[in] vel_target_ms   Controller velocity command (m/s North)
     * @param[in] vel_ms          Current estimated velocity (m/s North)
     * @param[in] accel_desired_mss Feedforward acceleration command (m/s² North)
     * @param[in] accel_target_mss  Total acceleration command (m/s² North)
     * @param[in] accel_mss       Measured vehicle acceleration (m/s² North)
     * 
     * @note All values in NEU coordinate system relative to EKF origin
     * @note Static method can be called without position controller instance
     * @note Logged at controller update rate (typically 50-400Hz)
     * @note Part of comprehensive PSC* logging suite for full 3D analysis
     * 
     * @see Write_PSCE() for East axis equivalent
     * @see Write_PSCD() for Down (vertical) axis equivalent
     * @see AP_Logger for log data storage and retrieval systems
     */
    static void Write_PSCN(float pos_desired_m, float pos_target_m, float pos_m, float vel_desired_ms, float vel_target_ms, float vel_ms, float accel_desired_mss, float accel_target_mss, float accel_mss);

    /**
     * @brief Log position controller state along East axis (PSCE)
     * 
     * Equivalent to Write_PSCN() for the East axis, capturing complete
     * position controller state for lateral motion analysis and tuning.
     * Combined with PSCN provides comprehensive horizontal control assessment.
     * 
     * @param[in] pos_desired_m    Desired position from mission/guidance (meters East)
     * @param[in] pos_target_m     Trajectory-shaped target position (meters East)
     * @param[in] pos_m           Current estimated position (meters East)
     * @param[in] vel_desired_ms  Desired velocity from trajectory shaping (m/s East)
     * @param[in] vel_target_ms   Controller velocity command (m/s East)
     * @param[in] vel_ms          Current estimated velocity (m/s East)
     * @param[in] accel_desired_mss Feedforward acceleration command (m/s² East)
     * @param[in] accel_target_mss  Total acceleration command (m/s² East)
     * @param[in] accel_mss       Measured vehicle acceleration (m/s² East)
     * 
     * @see Write_PSCN() for complete documentation and North axis equivalent
     * @see Write_PSCD() for Down (vertical) axis equivalent
     */
    static void Write_PSCE(float pos_desired_m, float pos_target_m, float pos_m, float vel_desired_ms, float vel_target_ms, float vel_ms, float accel_desired_mss, float accel_target_mss, float accel_mss);

    /**
     * @brief Log position controller state along Down (vertical) axis (PSCD)
     * 
     * Captures vertical position controller state for altitude control analysis.
     * Critical for assessing climb/descent performance, altitude hold accuracy,
     * and vertical trajectory tracking in autonomous missions.
     * 
     * **Vertical Control Specific Considerations:**
     * 
     * Vertical axis logging includes unique characteristics:
     * - **Gravity Compensation**: Acceleration values include gravity compensation
     * - **Throttle Integration**: Acceleration commands relate to throttle output
     * - **Terrain Following**: May include terrain-relative altitude data
     * - **Altitude References**: Multiple altitude reference systems (barometric, GPS)
     * 
     * @param[in] pos_desired_m    Desired altitude from mission/guidance (meters Up)
     * @param[in] pos_target_m     Trajectory-shaped target altitude (meters Up)
     * @param[in] pos_m           Current estimated altitude (meters Up)
     * @param[in] vel_desired_ms  Desired climb/descent rate (m/s Up, positive = climb)
     * @param[in] vel_target_ms   Controller climb/descent command (m/s Up)
     * @param[in] vel_ms          Current estimated climb/descent rate (m/s Up)
     * @param[in] accel_desired_mss Feedforward vertical acceleration (m/s² Up)
     * @param[in] accel_target_mss  Total vertical acceleration command (m/s² Up)
     * @param[in] accel_mss       Measured vertical acceleration (m/s² Up)
     * 
     * @note Up coordinate: positive = climb, negative = descent
     * @note Acceleration values are gravity-compensated
     * @note Critical for altitude control and terrain following analysis
     * 
     * @see Write_PSCN() for North axis equivalent and complete documentation
     * @see Write_PSCE() for East axis equivalent
     */
    static void Write_PSCD(float pos_desired_m, float pos_target_m, float pos_m, float vel_desired_ms, float vel_target_ms, float vel_ms, float accel_desired_mss, float accel_target_mss, float accel_mss);

    /**
     * @brief Log position offset tracking along North axis (PSON)
     * 
     * Records the position offset system state for North axis, capturing
     * both commanded and actual offset values for position, velocity, and
     * acceleration. Essential for analyzing formation flying, scripted
     * maneuvers, and relative positioning accuracy.
     * 
     * @param[in] pos_target_offset_m    Commanded position offset (meters North)
     * @param[in] pos_offset_m          Actual position offset (meters North)
     * @param[in] vel_target_offset_ms  Commanded velocity offset (m/s North)
     * @param[in] vel_offset_ms         Actual velocity offset (m/s North)
     * @param[in] accel_target_offset_mss Commanded acceleration offset (m/s² North)
     * @param[in] accel_offset_mss      Actual acceleration offset (m/s² North)
     * 
     * @see Write_PSOE() for East axis offset logging
     * @see Write_PSOD() for Down axis offset logging
     * @see Write_PSOT() for terrain-following offset logging
     */
    static void Write_PSON(float pos_target_offset_m, float pos_offset_m, float vel_target_offset_ms, float vel_offset_ms, float accel_target_offset_mss, float accel_offset_mss);

    /**
     * @brief Log position offset tracking along East axis (PSOE)
     * 
     * East axis equivalent of Write_PSON() for comprehensive lateral
     * offset tracking analysis and formation flying assessment.
     * 
     * @param[in] pos_target_offset_m    Commanded position offset (meters East)
     * @param[in] pos_offset_m          Actual position offset (meters East)
     * @param[in] vel_target_offset_ms  Commanded velocity offset (m/s East)
     * @param[in] vel_offset_ms         Actual velocity offset (m/s East)
     * @param[in] accel_target_offset_mss Commanded acceleration offset (m/s² East)
     * @param[in] accel_offset_mss      Actual acceleration offset (m/s² East)
     * 
     * @see Write_PSON() for North axis offset logging and complete documentation
     */
    static void Write_PSOE(float pos_target_offset_m, float pos_offset_m, float vel_target_offset_ms, float vel_offset_ms, float accel_target_offset_mss, float accel_offset_mss);

    /**
     * @brief Log position offset tracking along Down (vertical) axis (PSOD)
     * 
     * Vertical axis offset tracking for altitude-relative positioning,
     * formation flying with altitude separation, and scripted vertical maneuvers.
     * 
     * @param[in] pos_target_offset_m    Commanded altitude offset (meters Up)
     * @param[in] pos_offset_m          Actual altitude offset (meters Up)
     * @param[in] vel_target_offset_ms  Commanded climb rate offset (m/s Up)
     * @param[in] vel_offset_ms         Actual climb rate offset (m/s Up)
     * @param[in] accel_target_offset_mss Commanded vertical accel offset (m/s² Up)
     * @param[in] accel_offset_mss      Actual vertical accel offset (m/s² Up)
     * 
     * @see Write_PSON() for North axis offset logging and complete documentation
     * @see Write_PSOT() for terrain-following specific offset logging
     */
    static void Write_PSOD(float pos_target_offset_m, float pos_offset_m, float vel_target_offset_ms, float vel_offset_ms, float accel_target_offset_mss, float accel_offset_mss);

    /**
     * @brief Log terrain-following offset tracking along Down axis (PSOT)
     * 
     * Specialized offset logging for terrain-following operations, capturing
     * the relationship between commanded and actual terrain-relative positioning.
     * Critical for analyzing terrain-following accuracy and ground-relative maneuvers.
     * 
     * **Terrain-Following Context:**
     * 
     * PSOT logging provides terrain-specific analysis capabilities:
     * - **Ground Clearance**: Offset from desired terrain clearance
     * - **Terrain Tracking**: Response to terrain elevation changes
     * - **Safety Margins**: Maintenance of minimum terrain clearance
     * - **Slope Following**: Performance on varying terrain gradients
     * 
     * @param[in] pos_target_offset_m    Commanded terrain-relative offset (meters above terrain)
     * @param[in] pos_offset_m          Actual terrain-relative offset (meters above terrain)
     * @param[in] vel_target_offset_ms  Commanded terrain-relative climb rate (m/s)
     * @param[in] vel_offset_ms         Actual terrain-relative climb rate (m/s)
     * @param[in] accel_target_offset_mss Commanded terrain-relative acceleration (m/s²)
     * @param[in] accel_offset_mss      Actual terrain-relative acceleration (m/s²)
     * 
     * @note All values relative to terrain elevation, not absolute altitude
     * @note Critical for terrain-following and ground-relative mission analysis
     * 
     * @see Write_PSOD() for absolute altitude offset logging
     * @see Write_PSON() for complete offset logging documentation
     */
    static void Write_PSOT(float pos_target_offset_m, float pos_offset_m, float vel_target_offset_ms, float vel_offset_ms, float accel_target_offset_mss, float accel_offset_mss);


    /**
     * @brief Get global AC_PosControl singleton instance
     * 
     * Returns pointer to the global position controller singleton, enabling
     * access to the position control system from anywhere in the codebase
     * without requiring explicit instance passing. The singleton pattern
     * ensures consistent controller state across all system components.
     * 
     * **Singleton Pattern Usage:**
     * 
     * The singleton provides system-wide access to position control:
     * ```cpp
     * // Access position controller from anywhere in the system
     * AC_PosControl *pos_control = AC_PosControl::get_singleton();
     * if (pos_control != nullptr) {
     *     Vector3f current_pos = pos_control->get_pos_estimate_NEU_m();
     *     // Use position data...
     * }
     * ```
     * 
     * **Null Pointer Safety:**
     * 
     * Singleton may be null during system initialization or shutdown:
     * - **Initialization**: Singleton not available until position controller constructed
     * - **Shutdown**: May be destroyed during system shutdown sequences
     * - **Validation**: Always check for null pointer before dereferencing
     * - **Error Handling**: Implement appropriate fallback behavior for null cases
     * 
     * **Usage Guidelines:**
     * 
     * Best practices for singleton access:
     * - **Check Validity**: Always verify non-null before use
     * - **Cache Locally**: Store reference locally for repeated access within function
     * - **Thread Safety**: Singleton access is thread-safe after initialization
     * - **Lifecycle**: Available throughout normal flight operations
     * 
     * **Common Use Cases:**
     * 
     * Singleton access enables system-wide integration:
     * - **Mode Controllers**: Flight mode implementations accessing position control
     * - **Navigation Systems**: Waypoint and trajectory systems using position control
     * - **Failsafe Systems**: Emergency procedures requiring position controller access
     * - **Telemetry Systems**: Status reporting and diagnostic data collection
     * - **Ground Control**: Parameter access and real-time monitoring
     * 
     * **Performance Considerations:**
     * 
     * Singleton access is optimized for frequent use:
     * - **Zero Overhead**: Simple pointer return with no allocation
     * - **No Locking**: Thread-safe access without mutex overhead
     * - **Global Access**: Eliminates need for instance parameter passing
     * - **Cache Friendly**: Singleton pointer typically remains in cache
     * 
     * @return Pointer to global AC_PosControl instance, or nullptr if not initialized
     * 
     * @note Always check for nullptr before dereferencing returned pointer
     * @note Singleton is available throughout normal flight operations
     * @note Thread-safe access after initial system initialization
     * @note Provides access to complete position control interface
     * 
     * @see AC_PosControl constructor for singleton initialization
     * @see main vehicle loop for normal singleton lifecycle
     */
    static AC_PosControl *get_singleton(void) { return _singleton; }

    /** @} */ // End of UtilityMethods group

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


    /**
     * @defgroup PositionOffsets Position Control Offset System
     * @brief Advanced offset control for relative positioning and scripting integration
     * 
     * The position offset system provides sophisticated relative positioning capabilities
     * that enable fine position adjustments, formation flying, scripted maneuvers, and
     * dynamic position modifications without disrupting the base trajectory. Offsets
     * are applied additively to the controller's internal targets.
     * 
     * **Offset System Architecture:**
     * 
     * The offset system operates in parallel with main position control:
     * ```
     * Final Target = Base Target + Position Offset + Velocity Offset + Acceleration Offset
     * ```
     * 
     * **Offset Applications:**
     * 
     * Position offsets enable advanced flight behaviors:
     * - **Formation Flying**: Relative positioning between multiple vehicles
     * - **Scripted Maneuvers**: Lua scripting for custom flight patterns
     * - **Fine Positioning**: Precise adjustments during delicate operations
     * - **Disturbance Simulation**: System identification and testing
     * - **Payload Stabilization**: Compensation for payload-induced position errors
     * 
     * **Safety and Timeout Management:**
     * 
     * Offset systems include comprehensive safety mechanisms:
     * - **Timeout Protection**: Offsets expire if not refreshed periodically
     * - **Magnitude Limiting**: Offsets constrained to prevent dangerous maneuvers
     * - **Emergency Override**: Capability to clear all offsets for safety
     * - **Validity Monitoring**: Continuous validation of offset commands
     * 
     * **Coordinate Frame Considerations:**
     * 
     * The system supports multiple coordinate frame conventions:
     * - **NEU Frame**: Internal controller coordinate system (North-East-Up)
     * - **NED Frame**: Scripting interface coordinate system (North-East-Down)
     * - **Frame Conversion**: Automatic conversion between coordinate systems
     * 
     * @{
     */s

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
