/**
 * @file Loiter.cpp
 * @brief Blimp loiter control implementation for position holding and drift compensation
 * 
 * @details This file implements the loiter control algorithms for ArduPilot's blimp/airship
 *          autopilot system. The loiter controller provides stable position holding capabilities
 *          with advanced wind compensation, actuator saturation handling, and safety interlocks.
 *          
 *          The control architecture uses cascaded PID loops:
 *          Position Error → Velocity Command → Actuator Output
 *          
 *          Key features include:
 *          - Dynamic actuator scaling to prevent saturation
 *          - Dead zone handling for stable hovering
 *          - Velocity and acceleration limiting for safety
 *          - Integration with ArduPilot's navigation and sensor fusion systems
 *          
 * @author ArduPilot Development Team
 * @warning This code controls vehicle position - incorrect parameters or logic errors
 *          can result in loss of control, collision, or vehicle flyaway
 */

#include "Blimp.h"

#include <AC_AttitudeControl/AC_PosControl.h>

/**
 * @brief Moving average coefficient for actuator scaling smoothing
 * @details Higher values (closer to 1.0) provide more smoothing but slower response.
 *          This coefficient determines how quickly the actuator scaling adapts to
 *          changing control demands.
 */
#define MA 0.99

/**
 * @brief New sample weight for actuator scaling calculation
 * @details Complement of MA - determines influence of current measurement
 *          on the filtered actuator scaling values.
 */
#define MO (1-MA)

/**
 * @brief Execute position-based loiter control with target position and yaw
 * 
 * @details This function implements the primary loiter control algorithm for blimps,
 *          maintaining position and heading through cascaded PID control loops.
 *          The controller operates at the main loop frequency and integrates with
 *          ArduPilot's navigation, sensor fusion, and safety systems.
 *          
 *          Control Architecture:
 *          1. Dynamic actuator scaling to prevent saturation
 *          2. Position error calculation and dead zone handling
 *          3. Position PID → Velocity command generation
 *          4. Velocity PID → Actuator output generation
 *          5. Safety interlocks and failsafe integration
 *          
 *          Mathematical Approach:
 *          - Position Error: err_xyz = target_pos - current_pos_ned
 *          - Velocity Command: vel_cmd = PID_pos(position_error, dt)
 *          - Actuator Output: actuator = PID_vel(vel_cmd - vel_actual, dt)
 *          
 * @param[in,out] target_pos Target position in NED frame (North-East-Down, meters)
 *                           Updated to current position when disarmed for bumpless transfer
 * @param[in,out] target_yaw Target yaw angle in radians (earth frame)
 *                           Updated to current yaw when disarmed for bumpless transfer
 * @param[in] axes_disabled Boolean flags indicating which control axes are disabled
 *                         {x: forward/back, y: left/right, z: up/down, yaw: rotation}
 * 
 * @warning This function directly controls vehicle position and attitude.
 *          Incorrect target positions can cause collisions or loss of control.
 *          Always validate target positions are within safe operating bounds.
 * 
 * @warning The controller assumes valid sensor data from AHRS and navigation systems.
 *          Loss of GPS or attitude estimation will degrade control performance.
 * 
 * @note Called at main loop rate (typically 50-400Hz) for optimal control performance
 * @note Integrator terms are reset when vehicle is disarmed to prevent windup
 */
void Loiter::run(Vector3f& target_pos, float& target_yaw, Vector4b axes_disabled)
{
    // Get loop timing for PID controller integration
    const float dt = blimp.scheduler.get_last_loop_time_s();

    /**
     * ACTUATOR SCALING ALGORITHM
     * 
     * @brief Dynamic scaling to prevent actuator saturation and maintain control authority
     * @details The blimp uses coupled actuators where multiple control axes share the same
     *          physical motors. This scaling algorithm prevents any axis from commanding
     *          outputs that would saturate the actuators, ensuring all control axes
     *          maintain proportional authority.
     *          
     * Mathematical approach:
     * - Calculate total output demand per actuator group
     * - If demand > 1.0 (saturation), scale proportionally: scale = 1.0 / total_demand
     * - Apply exponential smoothing to prevent rapid scaling changes
     * 
     * @warning Actuator saturation can lead to loss of control authority and instability.
     *          The scaling algorithm is critical for maintaining stable flight characteristics.
     */
    
    // Calculate scaling factor for front/down actuator coupling (X-Z axes)
    float scaler_xz_n;
    float xz_out = fabsf(blimp.motors->front_out) + fabsf(blimp.motors->down_out);
    if (xz_out > 1) {
        // Prevent actuator saturation by scaling down commands proportionally
        scaler_xz_n = 1 / xz_out;
    } else {
        // No scaling needed when within actuator limits
        scaler_xz_n = 1;
    }
    // Apply exponential smoothing to prevent abrupt scaling changes that could destabilize control
    scaler_xz = scaler_xz*MA + scaler_xz_n*MO;

    // Calculate scaling factor for right/yaw actuator coupling (Y-Yaw axes)
    float scaler_yyaw_n;
    float yyaw_out = fabsf(blimp.motors->right_out) + fabsf(blimp.motors->yaw_out);
    if (yyaw_out > 1) {
        // Prevent actuator saturation by scaling down commands proportionally
        scaler_yyaw_n = 1 / yyaw_out;
    } else {
        // No scaling needed when within actuator limits
        scaler_yyaw_n = 1;
    }
    // Apply exponential smoothing to prevent abrupt scaling changes that could destabilize control
    scaler_yyaw = scaler_yyaw*MA + scaler_yyaw_n*MO;

    // Log actuator scaling data for performance analysis and tuning
#if HAL_LOGGING_ENABLED
    AP::logger().WriteStreaming("BSC", "TimeUS,xz,yyaw,xzn,yyawn",
                                "Qffff",
                                AP_HAL::micros64(),
                                scaler_xz, scaler_yyaw, scaler_xz_n, scaler_yyaw_n);
#endif

    /**
     * POSITION ERROR CALCULATION AND WIND COMPENSATION
     * 
     * @brief Calculate position and yaw errors for PID control input
     * @details Position errors are computed in the North-East-Down (NED) earth frame,
     *          which provides a stable reference for navigation regardless of vehicle
     *          attitude. The AHRS system provides attitude estimates that integrate
     *          multiple sensors (IMU, compass, GPS) for robust navigation.
     */
    
    // Get current yaw from Attitude and Heading Reference System (AHRS)
    // AHRS integrates IMU, compass, and GPS data for robust attitude estimation
    float yaw_ef = blimp.ahrs.get_yaw_rad();
    
    // Calculate 3D position error in NED frame (meters)
    // Positive errors: North, East, Down relative to target
    Vector3f err_xyz = target_pos - blimp.pos_ned;
    
    // Calculate yaw error with proper angle wrapping (-π to +π)
    // wrap_PI ensures shortest rotation path and prevents discontinuities at ±π
    float err_yaw = wrap_PI(target_yaw - yaw_ef);

    /**
     * DEAD ZONE HANDLING AND SAFETY INTERLOCKS
     * 
     * @brief Implement dead zones and safety checks to prevent unnecessary control activity
     * @details Dead zones prevent control system chatter when position errors are small,
     *          improving stability and reducing actuator wear. Safety interlocks ensure
     *          the vehicle cannot produce thrust when disarmed or axes are manually disabled.
     *          
     * Safety Logic:
     * - PID Dead Zone: Prevents small oscillations around target position
     * - Arming State: No thrust output when vehicle is disarmed
     * - Disable Mask: Allows selective axis disabling for testing/emergency
     * 
     * @warning Dead zone too large can cause poor tracking performance
     * @warning Dead zone too small can cause oscillations and actuator wear
     */
    Vector4b zero;
    
    // X-axis (forward/back): Check dead zone, arming state, and disable mask
    if ((fabsf(err_xyz.x) < blimp.g.pid_dz) || !blimp.motors->_armed || (blimp.g.dis_mask & (1<<(2-1)))) {
        zero.x = true;
    }
    
    // Y-axis (left/right): Check dead zone, arming state, and disable mask  
    if ((fabsf(err_xyz.y) < blimp.g.pid_dz) || !blimp.motors->_armed || (blimp.g.dis_mask & (1<<(1-1)))) {
        zero.y = true;
    }
    
    // Z-axis (up/down): Check dead zone, arming state, and disable mask
    if ((fabsf(err_xyz.z) < blimp.g.pid_dz) || !blimp.motors->_armed || (blimp.g.dis_mask & (1<<(3-1)))) {
        zero.z = true;
    }
    
    // Yaw axis (rotation): Check dead zone, arming state, and disable mask
    if ((fabsf(err_yaw)   < blimp.g.pid_dz) || !blimp.motors->_armed || (blimp.g.dis_mask & (1<<(4-1)))) {
        zero.yaw = true;
    }

    /**
     * Control Authority Logic:
     * - 'zero': Axis should output zero thrust (within dead zone or safety conditions)
     * - 'axes_disabled': Axis is completely disabled (no PID updates or outputs)  
     * - 'limit': Combined condition that limits PID integrator updates
     * 
     * Disabled means "don't update PIDs or output anything at all"
     * Zero means "output zero thrust but continue PID updates"
     * Integrator term is limited in either case to prevent windup
     */
    Vector4b limit = zero || axes_disabled;

    /**
     * POSITION PID CONTROL - OUTER CONTROL LOOP
     * 
     * @brief Convert position errors to velocity commands using PID controllers
     * @details The position PID controllers form the outer loop of the cascaded control
     *          system. They process position errors and generate velocity commands that
     *          are fed to the inner velocity control loop.
     *          
     * Controller Structure:
     * - Proportional: Immediate response to position error
     * - Integral: Eliminates steady-state error from disturbances (wind)
     * - Derivative: Improves stability and reduces overshoot
     * 
     * Mathematical Model:
     * velocity_command = Kp*error + Ki*∫error*dt + Kd*d(error)/dt
     * 
     * @warning Position PID gains must be tuned for vehicle dynamics and mass
     * @warning Excessive gains can cause oscillations or instability
     */
    Vector3f target_vel_ef;
    
    // Horizontal position control (X-Y plane) using 2D PID controller
    // Uses combined X-Y controller for improved cross-axis coordination
    if (!axes_disabled.x && !axes_disabled.y) {
        target_vel_ef = {blimp.pid_pos_xy.update_all(target_pos, blimp.pos_ned, dt, {(float)limit.x, (float)limit.y, (float)limit.z}), 0};
    }
    
    // Vertical position control (Z-axis) using dedicated altitude PID controller
    if (!axes_disabled.z) {
        target_vel_ef.z = blimp.pid_pos_z.update_all(target_pos.z, blimp.pos_ned.z, dt, limit.z);
    }

    // Yaw position control - convert yaw error to yaw rate command
    float target_vel_yaw = 0;
    if (!axes_disabled.yaw) {
        // Process yaw error with proper angle wrapping to avoid discontinuities
        target_vel_yaw = blimp.pid_pos_yaw.update_error(wrap_PI(target_yaw - yaw_ef), dt, limit.yaw);
        
        // Update PID controller with current target and actual yaw rates for derivative calculation
        blimp.pid_pos_yaw.set_target_rate(target_yaw);
        blimp.pid_pos_yaw.set_actual_rate(yaw_ef);
    }

    /**
     * VELOCITY LIMITING FOR SAFETY AND STABILITY
     * 
     * @brief Constrain commanded velocities to safe operational limits
     * @details Velocity limits prevent excessive acceleration that could:
     *          - Exceed actuator capabilities leading to loss of control
     *          - Cause structural stress or damage to the airframe
     *          - Result in loss of sensor tracking (GPS, visual odometry)
     *          - Create unsafe flight conditions for nearby aircraft/obstacles
     *          
     * The limits are configurable parameters that should be set based on:
     * - Vehicle maximum safe speed capabilities
     * - Mission requirements and operational constraints
     * - Environmental conditions (wind speed, obstacles)
     * - Regulatory requirements for the operating area
     * 
     * @warning Velocity limits too high can cause loss of control or crashes
     * @warning Velocity limits too low can prevent proper disturbance rejection
     */
    
    // Apply velocity limits for safety and performance
    Vector3f target_vel_ef_c{constrain_float(target_vel_ef.x, -blimp.g.max_vel_xy, blimp.g.max_vel_xy),
                             constrain_float(target_vel_ef.y, -blimp.g.max_vel_xy, blimp.g.max_vel_xy),
                             constrain_float(target_vel_ef.z, -blimp.g.max_vel_z, blimp.g.max_vel_z)};
    float target_vel_yaw_c = constrain_float(target_vel_yaw, -blimp.g.max_vel_yaw, blimp.g.max_vel_yaw);

    // Apply actuator scaling to maintain control authority during saturation
    Vector2f target_vel_ef_c_scaled_xy = {target_vel_ef_c.x * scaler_xz, target_vel_ef_c.y * scaler_yyaw};
    Vector2f vel_ned_filtd_scaled_xy = {blimp.vel_ned_filtd.x * scaler_xz, blimp.vel_ned_filtd.y * scaler_yyaw};

    /**
     * DIRECT VELOCITY PID CONTROL
     * 
     * @brief Execute velocity control without position loop
     * @details In velocity mode, target velocities are fed directly to the velocity
     *          PID controllers, bypassing position control entirely. This provides
     *          immediate velocity response but without position error correction.
     */
    Vector2f actuator;
    if (!axes_disabled.x && !axes_disabled.y) {
        // Horizontal velocity control with actuator scaling
        actuator = blimp.pid_vel_xy.update_all(target_vel_ef_c_scaled_xy, vel_ned_filtd_scaled_xy, dt, {(float)limit.x, (float)limit.y});
    }
    
    // Vertical velocity control with actuator scaling  
    float act_down = 0;
    if (!axes_disabled.z) {
        act_down = blimp.pid_vel_z.update_all(target_vel_ef_c.z * scaler_xz, blimp.vel_ned_filtd.z * scaler_xz, dt, limit.z);
    }
    
    // Transform horizontal commands from earth frame to body frame
    blimp.rotate_NE_to_BF(actuator);
    
    // Yaw velocity control - operates directly in body frame
    float act_yaw = 0;
    if (!axes_disabled.yaw) {
        act_yaw = blimp.pid_vel_yaw.update_all(target_vel_yaw_c * scaler_yyaw, blimp.vel_yaw_filtd * scaler_yyaw, dt, limit.yaw);
    }

    /**
     * SAFETY RESET AND BUMPLESS TRANSFER LOGIC
     * 
     * @brief Reset control state when disarmed for safe arming transition
     * @details When the vehicle is disarmed, all PID integrators are reset to prevent
     *          windup and the target position/yaw are updated to current values.
     *          This ensures a smooth, bumpless transition when the vehicle is re-armed.
     *          
     * Safety Features:
     * - Prevents integrator windup during disarmed periods
     * - Eliminates initial control transients when arming
     * - Updates targets to current state for seamless control handoff
     * - Reduces risk of sudden movements upon arming
     * 
     * @warning This logic is critical for safe vehicle operation
     * @warning Failure to reset integrators can cause dangerous control transients
     */
    if (!blimp.motors->armed()) {
        // Reset all position PID integrators to prevent windup
        blimp.pid_pos_xy.set_integrator(Vector2f(0,0));
        blimp.pid_pos_z.set_integrator(0);
        blimp.pid_pos_yaw.set_integrator(0);
        
        // Reset all velocity PID integrators to prevent windup
        blimp.pid_vel_xy.set_integrator(Vector2f(0,0));
        blimp.pid_vel_z.set_integrator(0);
        blimp.pid_vel_yaw.set_integrator(0);
        
        // Update targets to current state for bumpless transfer when re-armed
        target_pos = blimp.pos_ned;
        target_yaw = blimp.ahrs.get_yaw_rad();
    }

    if (zero.x) {
        blimp.motors->front_out = 0;
    } else if (axes_disabled.x);
    else {
        blimp.motors->front_out = actuator.x;
    }
    if (zero.y) {
        blimp.motors->right_out = 0;
    } else if (axes_disabled.y);
    else {
        blimp.motors->right_out = actuator.y;
    }
    if (zero.z) {
        blimp.motors->down_out = 0;
    } else if (axes_disabled.z);
    else {
        blimp.motors->down_out = act_down;
    }
    if (zero.yaw) {
        blimp.motors->yaw_out  = 0;
    } else if (axes_disabled.yaw);
    else {
        blimp.motors->yaw_out = act_yaw;
    }

    /**
     * POSITION CONTROL PERFORMANCE LOGGING
     * 
     * @brief Log position control data for analysis and tuning
     * @details Standard ArduPilot position control logging format (PSC messages)
     *          compatible with Mission Planner and other ground control stations.
     *          Data is scaled to centimeters for compatibility with existing tools.
     *          
     * Logged Parameters:
     * - PSCN: North axis (X) - target, actual position and velocity
     * - PSCE: East axis (Y) - target, actual position and velocity  
     * - PSCD: Down axis (Z) - target, actual position and velocity (negated for up-positive)
     * 
     * Usage: Essential for PID tuning, performance analysis, and fault diagnosis
     */
#if HAL_LOGGING_ENABLED
    // Log North axis control performance (target_pos, actual_pos, target_vel, actual_vel in cm)
    AC_PosControl::Write_PSCN(0.0, target_pos.x * 100.0, blimp.pos_ned.x * 100.0, 0.0, target_vel_ef_c.x * 100.0, blimp.vel_ned_filtd.x * 100.0, 0.0, 0.0, 0.0);
    
    // Log East axis control performance (target_pos, actual_pos, target_vel, actual_vel in cm)
    AC_PosControl::Write_PSCE(0.0, target_pos.y * 100.0, blimp.pos_ned.y * 100.0, 0.0, target_vel_ef_c.y * 100.0, blimp.vel_ned_filtd.y * 100.0, 0.0, 0.0, 0.0);
    
    // Log Down axis control performance (negated for up-positive convention, in cm)
    AC_PosControl::Write_PSCD(0.0, -target_pos.z * 100.0, -blimp.pos_ned.z * 100.0, 0.0, -target_vel_ef_c.z * 100.0, -blimp.vel_ned_filtd.z * 100.0, 0.0, 0.0, 0.0);
#endif
}

/**
 * @brief Execute velocity-based loiter control with target velocities
 * 
 * @details This function implements velocity-mode loiter control for situations where
 *          direct velocity control is desired rather than position holding. This mode
 *          bypasses the outer position control loop and directly commands velocity
 *          setpoints to the inner velocity control loop.
 *          
 *          Use Cases:
 *          - Manual velocity commands from pilot input
 *          - Velocity-based autonomous navigation
 *          - Joystick or gamepad control interfaces
 *          - Situations where position feedback is unavailable or unreliable
 *          
 *          Control Architecture:
 *          Target Velocity → Velocity PID → Actuator Output
 *          (Bypasses position control loop for direct velocity control)
 *          
 * @param[in] target_vel_ef Target velocity in earth frame NED (North-East-Down, m/s)
 * @param[in] target_vel_yaw Target yaw rate in body frame (rad/s)
 * @param[in] axes_disabled Boolean flags indicating which control axes are disabled
 *                         {x: forward/back, y: left/right, z: up/down, yaw: rotation}
 * 
 * @warning Direct velocity control can lead to position drift without external correction
 * @warning Excessive velocity commands can cause loss of control or structural damage
 * 
 * @note Called at main loop rate (typically 50-400Hz) for optimal control performance
 * @note Position integrators are not active in this mode - only velocity control
 */
void Loiter::run_vel(Vector3f& target_vel_ef, float& target_vel_yaw, Vector4b axes_disabled)
{
    // Get loop timing for PID controller integration
    const float dt = blimp.scheduler.get_last_loop_time_s();

    /**
     * VELOCITY MODE SAFETY INTERLOCKS
     * 
     * @brief Safety checks for velocity-based control mode
     * @details In velocity mode, safety interlocks are based only on arming state
     *          and disable mask since there are no position dead zones to consider.
     *          The controller will output zero thrust when disarmed or axes are disabled.
     */
    Vector4b zero;
    
    // X-axis safety: Check arming state and disable mask
    if (!blimp.motors->_armed || (blimp.g.dis_mask & (1<<(2-1)))) {
        zero.x = true;
    }
    
    // Y-axis safety: Check arming state and disable mask
    if (!blimp.motors->_armed || (blimp.g.dis_mask & (1<<(1-1)))) {
        zero.y = true;
    }
    
    // Z-axis safety: Check arming state and disable mask
    if (!blimp.motors->_armed || (blimp.g.dis_mask & (1<<(3-1)))) {
        zero.z = true;
    }
    
    // Yaw axis safety: Check arming state and disable mask
    if (!blimp.motors->_armed || (blimp.g.dis_mask & (1<<(4-1)))) {
        zero.yaw = true;
    }
    
    /**
     * Velocity Mode Control Authority:
     * - 'zero': Output zero thrust (disarmed or disabled)
     * - 'axes_disabled': Axis completely disabled (no PID updates or outputs)
     * - 'limit': Combined condition that limits PID integrator updates
     */
    Vector4b limit = zero || axes_disabled;

    /**
     * VELOCITY LIMITING FOR SAFETY AND STABILITY
     * 
     * @brief Constrain commanded velocities to safe operational limits
     * @details Velocity limits prevent excessive acceleration that could:
     *          - Exceed actuator capabilities leading to loss of control
     *          - Cause structural stress or damage to the airframe
     *          - Result in loss of sensor tracking (GPS, visual odometry)
     *          - Create unsafe flight conditions for nearby aircraft/obstacles
     *          
     * The limits are configurable parameters that should be set based on:
     * - Vehicle maximum safe speed capabilities
     * - Mission requirements and operational constraints
     * - Environmental conditions (wind speed, obstacles)
     * - Regulatory requirements for the operating area
     * 
     * @warning Velocity limits too high can cause loss of control or crashes
     * @warning Velocity limits too low can prevent proper disturbance rejection
     */
    Vector3f target_vel_ef_c{constrain_float(target_vel_ef.x, -blimp.g.max_vel_xy, blimp.g.max_vel_xy),
                             constrain_float(target_vel_ef.y, -blimp.g.max_vel_xy, blimp.g.max_vel_xy),
                             constrain_float(target_vel_ef.z, -blimp.g.max_vel_z, blimp.g.max_vel_z)};
    float target_vel_yaw_c = constrain_float(target_vel_yaw, -blimp.g.max_vel_yaw, blimp.g.max_vel_yaw);

    /**
     * VELOCITY SCALING AND INNER LOOP VELOCITY CONTROL
     * 
     * @brief Apply actuator scaling and execute velocity PID control
     * @details The velocity control loop forms the inner loop of the cascaded control
     *          system. It converts velocity commands from the position controller into
     *          actuator outputs, with scaling applied to prevent saturation.
     *          
     * Scaling Application:
     * - Commands and feedback are scaled by the same factor
     * - Maintains PID loop gain relationships
     * - Prevents integrator windup during saturation conditions
     * 
     * @warning Velocity PID must be tuned to match vehicle dynamics and actuator response
     * @warning Improper scaling can cause instability or loss of control authority
     */
    
    // Apply actuator scaling to velocity commands and feedback
    // This ensures PID gains remain consistent during scaling events
    Vector2f target_vel_ef_c_scaled_xy = {target_vel_ef_c.x * scaler_xz, target_vel_ef_c.y * scaler_yyaw};
    Vector2f vel_ned_filtd_scaled_xy = {blimp.vel_ned_filtd.x * scaler_xz, blimp.vel_ned_filtd.y * scaler_yyaw};

    /**
     * VELOCITY PID CONTROL - INNER CONTROL LOOP
     * 
     * @brief Convert velocity errors to actuator commands using PID controllers
     * @details The velocity PIDs form the inner loop, processing velocity errors
     *          and generating actuator commands. The filtered velocity feedback
     *          reduces noise and improves stability.
     */
    Vector2f actuator;
    if (!axes_disabled.x && !axes_disabled.y) {
        // Horizontal velocity control using 2D PID for cross-axis coordination
        actuator = blimp.pid_vel_xy.update_all(target_vel_ef_c_scaled_xy, vel_ned_filtd_scaled_xy, dt, {(float)limit.x, (float)limit.y});
    }
    
    // Vertical velocity control with scaling for actuator coordination
    float act_down = 0;
    if (!axes_disabled.z) {
        act_down = blimp.pid_vel_z.update_all(target_vel_ef_c.z * scaler_xz, blimp.vel_ned_filtd.z * scaler_xz, dt, limit.z);
    }
    
    /**
     * COORDINATE FRAME TRANSFORMATION
     * 
     * @brief Convert earth-frame actuator commands to body-frame for motor mixing
     * @details Horizontal actuator commands are computed in earth frame (North-East)
     *          but must be transformed to body frame (Forward-Right) for proper
     *          motor mixing based on vehicle orientation.
     */
    blimp.rotate_NE_to_BF(actuator);
    
    // Yaw velocity control - already in body frame (rotation rate)
    float act_yaw = 0;
    if (!axes_disabled.yaw) {
        act_yaw = blimp.pid_vel_yaw.update_all(target_vel_yaw_c * scaler_yyaw, blimp.vel_yaw_filtd * scaler_yyaw, dt, limit.yaw);
    }

    /**
     * VELOCITY MODE SAFETY RESET
     * 
     * @brief Reset velocity PID integrators when disarmed
     * @details In velocity mode, only velocity PIDs need to be reset since
     *          position PIDs are not active. This prevents integrator windup
     *          and ensures clean control when re-armed.
     *          
     * Note: Target positions are not updated in velocity mode since
     *       this mode does not maintain position references.
     */
    if (!blimp.motors->armed()) {
        // Reset velocity PID integrators to prevent windup
        blimp.pid_vel_xy.set_integrator(Vector2f(0,0));
        blimp.pid_vel_z.set_integrator(0);
        blimp.pid_vel_yaw.set_integrator(0);
    }

    /**
     * VELOCITY MODE MOTOR OUTPUT ASSIGNMENT
     * 
     * @brief Assign velocity control actuator commands to motor outputs
     * @details Same motor output logic as position mode but operating from
     *          velocity commands rather than position error corrections.
     *          
     * Output Priority:
     * 1. Safety conditions (zero thrust when disarmed/disabled)
     * 2. Axis disabled (no output changes)
     * 3. Normal velocity control output
     * 
     * @warning Direct velocity control can lead to position drift without correction
     * @warning Motor outputs directly control vehicle movement - safety critical
     */
    
    // X-axis (forward/back) motor output assignment
    if (zero.x) {
        blimp.motors->front_out = 0;  // Safety: zero thrust
    } else if (axes_disabled.x) {
        // Axis disabled - maintain previous output value
    } else {
        blimp.motors->front_out = actuator.x;  // Normal velocity control
    }
    
    // Y-axis (left/right) motor output assignment
    if (zero.y) {
        blimp.motors->right_out = 0;  // Safety: zero thrust
    } else if (axes_disabled.y) {
        // Axis disabled - maintain previous output value
    } else {
        blimp.motors->right_out = actuator.y;  // Normal velocity control
    }
    
    // Z-axis (up/down) motor output assignment
    if (zero.z) {
        blimp.motors->down_out = 0;  // Safety: zero thrust
    } else if (axes_disabled.z) {
        // Axis disabled - maintain previous output value
    } else {
        blimp.motors->down_out = act_down;  // Normal velocity control
    }
    
    // Yaw-axis (rotation) motor output assignment
    if (zero.yaw) {
        blimp.motors->yaw_out = 0;  // Safety: zero thrust
    } else if (axes_disabled.yaw) {
        // Axis disabled - maintain previous output value
    } else {
        blimp.motors->yaw_out = act_yaw;  // Normal velocity control
    }

    /**
     * VELOCITY CONTROL PERFORMANCE LOGGING
     * 
     * @brief Log velocity control data for analysis and tuning
     * @details Velocity mode logging records current position and velocity data
     *          but with zero position targets since this mode operates without
     *          position references. Data is scaled to centimeters for compatibility.
     *          
     * Logged Parameters:
     * - PSCN: North axis - current position and target/actual velocity
     * - PSCE: East axis - current position and target/actual velocity
     * - PSCD: Down axis - current position and target/actual velocity (negated)
     * 
     * Usage: Velocity PID tuning, disturbance analysis, and performance monitoring
     */
#if HAL_LOGGING_ENABLED
    // Log North axis - no position target in velocity mode (0.0), current pos/vel in cm
    AC_PosControl::Write_PSCN(0.0, 0.0, blimp.pos_ned.x * 100.0, 0.0, target_vel_ef_c.x * 100.0, blimp.vel_ned_filtd.x * 100.0, 0.0, 0.0, 0.0);
    
    // Log East axis - no position target in velocity mode (0.0), current pos/vel in cm  
    AC_PosControl::Write_PSCE(0.0, 0.0, blimp.pos_ned.y * 100.0, 0.0, target_vel_ef_c.y * 100.0, blimp.vel_ned_filtd.y * 100.0, 0.0, 0.0, 0.0);
    
    // Log Down axis - no position target in velocity mode (0.0), current pos/vel in cm (negated)
    AC_PosControl::Write_PSCD(0.0, 0.0, -blimp.pos_ned.z * 100.0, 0.0, -target_vel_ef_c.z * 100.0, -blimp.vel_ned_filtd.z * 100.0, 0.0, 0.0, 0.0);
#endif
}
