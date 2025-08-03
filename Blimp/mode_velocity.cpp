#include "Blimp.h"

/**
 * @file mode_velocity.cpp
 * @brief Velocity flight mode implementation for ArduPilot Blimp
 * 
 * @details This file implements velocity-controlled flight mode for lighter-than-air vehicles.
 *          Velocity mode provides direct pilot control over the vehicle's velocity in all axes,
 *          making it ideal for smooth, precise maneuvering operations where position hold is
 *          not required but controlled motion is desired.
 *          
 *          The velocity control system integrates with the navigation and control framework
 *          to provide safe, predictable vehicle behavior while respecting operational limits
 *          and safety constraints defined in the parameter system.
 * 
 * Source: Blimp/mode_velocity.cpp
 */

#include <AP_Vehicle/AP_MultiCopter.h>

/**
 * @brief Main velocity controller execution function
 * 
 * @details This function implements the core velocity flight mode logic, executing at the
 *          main control loop rate (typically 50-100Hz). It processes pilot control inputs
 *          and converts them to velocity commands that are passed to the underlying loiter
 *          controller for execution.
 *          
 *          The velocity control algorithm performs the following operations:
 *          1. Pilot input acquisition and scaling from RC channels
 *          2. Velocity limit application for safety constraint enforcement
 *          3. Coordinate frame transformation (body-frame to North-East frame)
 *          4. Integration with the loiter controller for velocity execution
 * 
 * @note This function is called at main loop rate and must complete within timing constraints
 * @warning Modifications to velocity scaling must consider vehicle stability and safety limits
 * 
 * Integration Points:
 * - RC input system: Processes pilot stick commands via get_pilot_input()
 * - Parameter system: Applies velocity limits from g.max_vel_* parameters
 * - Navigation system: Delegates velocity control to blimp.loiter->run_vel()
 * - Safety system: Enforces operational limits and coordinate frame handling
 */
void ModeVelocity::run()
{
    /**
     * Velocity Command Processing Pipeline
     * ===================================
     * 
     * Step 1: Pilot Input Acquisition
     * Retrieve normalized pilot control inputs from RC channels.
     * Input range: [-1.0, +1.0] for all axes representing stick deflection
     */
    Vector3f target_vel;      // Target velocity vector in m/s (NED frame after transformation)
    float target_vel_yaw;     // Target yaw rate in rad/s
    
    /**
     * Extract pilot commands from RC input system
     * 
     * This function reads the four primary control channels:
     * - channel_front: Forward/backward velocity (X-axis in body frame)
     * - channel_right: Left/right velocity (Y-axis in body frame)  
     * - channel_up: Up/down velocity (Z-axis, negative for up due to NED convention)
     * - channel_yaw: Yaw rate command (rotation about Z-axis)
     * 
     * Failsafe handling: Returns zero velocities if radio failsafe is active
     * or if no RC input has ever been received, ensuring safe vehicle behavior
     */
    get_pilot_input(target_vel, target_vel_yaw);
    
    /**
     * Step 2: Velocity Scaling and Limit Application
     * Apply maximum velocity parameters to convert normalized inputs to physical velocities.
     * This implements the primary safety constraint mechanism for velocity control.
     */
    
    /**
     * Horizontal velocity scaling (X and Y axes)
     * 
     * Applies g.max_vel_xy parameter to limit horizontal velocity commands.
     * This constraint ensures:
     * - Vehicle remains controllable in horizontal plane
     * - Power consumption stays within acceptable limits
     * - Aerodynamic stability is maintained during maneuvering
     * 
     * Typical values: 2-10 m/s depending on vehicle size and mission requirements
     */
    target_vel.x *= g.max_vel_xy;  // Forward/backward velocity limit
    target_vel.y *= g.max_vel_xy;  // Left/right velocity limit
    
    /**
     * Step 3: Coordinate Frame Transformation
     * Handle transformation between body-frame and earth-frame coordinates
     * based on simple mode configuration.
     */
    if (g.simple_mode == 0) {
        /**
         * Body-Frame to North-East Frame Rotation
         * 
         * When simple mode is disabled, pilot inputs are interpreted in body-frame
         * coordinates (relative to vehicle orientation). This provides intuitive
         * control where "forward" stick always moves the vehicle forward regardless
         * of heading orientation.
         * 
         * The rotation transformation:
         * - Converts body-frame velocity commands to earth-frame (NED) coordinates
         * - Uses current vehicle yaw angle from AHRS system
         * - Preserves velocity magnitude while adjusting direction
         * 
         * Mathematical operation: V_NE = R_yaw * V_body
         * Where R_yaw is the rotation matrix based on current heading
         */
        blimp.rotate_BF_to_NE(target_vel.xy());
    }
    /**
     * Simple Mode Operation (g.simple_mode != 0):
     * When simple mode is enabled, pilot inputs are interpreted directly in
     * earth-frame coordinates where "forward" stick always moves north,
     * "right" stick always moves east, regardless of vehicle orientation.
     * No coordinate transformation is required in this case.
     */
    
    /**
     * Vertical velocity scaling (Z-axis)
     * 
     * Applies g.max_vel_z parameter to limit vertical velocity commands.
     * Z-axis uses NED convention where positive Z is downward.
     * 
     * Safety considerations:
     * - Prevents excessive climb rates that could cause instability
     * - Limits descent rates to avoid ground collision
     * - Maintains buoyancy control authority for lighter-than-air vehicles
     * 
     * Typical values: 1-3 m/s for most blimp applications
     */
    target_vel.z *= g.max_vel_z;
    
    /**
     * Yaw rate scaling
     * 
     * Applies g.max_vel_yaw parameter to limit rotational velocity commands.
     * This prevents excessive yaw rates that could cause:
     * - Control system saturation
     * - Passenger discomfort in crewed vehicles
     * - Mission equipment instability (cameras, sensors)
     * 
     * Typical values: 30-90 degrees/second (0.5-1.6 rad/s)
     */
    target_vel_yaw *= g.max_vel_yaw;

    /**
     * Step 4: Velocity Control Execution
     * 
     * Delegate velocity command execution to the loiter controller's velocity mode.
     * The run_vel function implements the low-level PID velocity control loops
     * with actuator output generation.
     * 
     * Integration with Loiter Controller:
     * =================================
     * 
     * The loiter controller (Loiter::run_vel) performs:
     * 
     * 1. Velocity Control Loop Implementation:
     *    - Compares target velocities with actual velocities from navigation system
     *    - Executes PID controllers for each axis (pid_vel_xy, pid_vel_z, pid_vel_yaw)
     *    - Generates actuator commands (front_out, right_out, down_out, yaw_out)
     * 
     * 2. Safety Constraint Enforcement:
     *    - Applies velocity limits with constrain_float functions
     *    - Implements actuator scaling based on current system performance
     *    - Handles disarmed state by zeroing integrators and outputs
     * 
     * 3. Actuator Output Generation:
     *    - Converts PID outputs to motor/fin commands
     *    - Applies coordinate transformations for actuator orientation
     *    - Implements zero-thrust conditions based on arming state and disable masks
     * 
     * 4. Performance Monitoring:
     *    - Logs velocity control performance data for analysis
     *    - Tracks PID controller state and actuator outputs
     *    - Monitors system scaling factors for performance optimization
     * 
     * Axes Disable Vector: Vector4b{false,false,false,false}
     * - All control axes enabled (X, Y, Z, Yaw)
     * - Each boolean controls whether that axis is actively controlled
     * - False = axis enabled, True = axis disabled/ignored
     */
    blimp.loiter->run_vel(target_vel, target_vel_yaw, Vector4b{false,false,false,false});
    
    /**
     * Velocity Control Mode Operational Notes:
     * =======================================
     * 
     * 1. Navigation System Integration:
     *    - Requires GPS lock for earth-frame velocity estimation (requires_GPS() = true)
     *    - Uses EKF velocity estimates for feedback control
     *    - Integrates with AHRS for coordinate frame transformations
     * 
     * 2. Safety and Operational Limits:
     *    - Respects maximum velocity parameters in all axes
     *    - Implements failsafe behavior for radio loss conditions
     *    - Automatically zeros outputs when disarmed for safety
     * 
     * 3. Performance Characteristics:
     *    - Provides direct velocity control without position feedback
     *    - Suitable for manual piloting with velocity constraints
     *    - Enables smooth trajectory execution for cinematic operations
     * 
     * 4. Relationship to Other Flight Modes:
     *    - More constrained than MANUAL mode (velocity limits applied)
     *    - Less autonomous than LOITER mode (no position hold)
     *    - Foundation for autonomous flight modes requiring velocity control
     * 
     * 5. Parameter Dependencies:
     *    - g.max_vel_xy: Maximum horizontal velocity (safety critical)
     *    - g.max_vel_z: Maximum vertical velocity (safety critical)
     *    - g.max_vel_yaw: Maximum yaw rate (performance/comfort)
     *    - g.simple_mode: Coordinate frame interpretation mode
     * 
     * Source References:
     * - mode.h: ModeVelocity class definition and interface contracts
     * - Loiter.cpp: run_vel() implementation and PID velocity control
     * - mode.cpp: get_pilot_input() RC channel processing
     * - Blimp.h: rotate_BF_to_NE() coordinate transformation implementation
     */
}
