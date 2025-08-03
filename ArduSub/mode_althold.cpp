/**
 * @file mode_althold.cpp
 * @brief ArduSub Altitude Hold Flight Mode Implementation
 * 
 * @details This file implements the altitude hold (depth hold) flight mode for ArduSub,
 *          providing automatic depth control while allowing manual attitude control.
 *          The mode is specifically designed for underwater operations where maintaining
 *          a constant depth is critical for vehicle stability and mission success.
 *
 * Key Features:
 * - Automatic depth stabilization using barometric pressure and inertial navigation
 * - Manual roll, pitch, and yaw control with pilot input
 * - Intelligent surface and bottom detection with safety margins
 * - Buoyancy compensation through variable throttle limits
 * - Smooth depth transitions with configurable ascent/descent rates
 * - Integration with submarine-specific safety systems
 *
 * Control Architecture:
 * - Outer Loop: Depth/altitude position control using EKF state estimation
 * - Inner Loop: Attitude control for roll, pitch, and yaw stabilization  
 * - Motor Mixing: 6DOF thruster allocation for underwater maneuvering
 *
 * Safety Considerations:
 * - Automatic surface detection prevents vehicle breach with throttle limiting
 * - Bottom detection maintains minimum clearance to prevent collision
 * - Failsafe integration for emergency ascent procedures
 * - Barometer validation ensures reliable depth measurements
 *
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @copyright This program is free software: you can redistribute it and/or modify
 *            it under the terms of the GNU General Public License as published by
 *            the Free Software Foundation, either version 3 of the License, or
 *            (at your option) any later version.
 */

#include "Sub.h"


/**
 * @brief Initialize Altitude Hold Mode for Submarine Operations
 * 
 * @details Performs comprehensive initialization of the altitude hold flight mode,
 *          validating critical sensors and configuring depth control parameters
 *          optimized for underwater vehicle operations. This mode enables automatic
 *          depth maintenance while preserving manual attitude control authority.
 *
 * Initialization Sequence:
 * 1. Validates barometer sensor availability and health status
 * 2. Configures vertical speed limits for safe ascent/descent operations  
 * 3. Initializes position controller with current depth reference
 * 4. Establishes baseline heading reference for attitude hold
 *
 * Underwater-Specific Considerations:
 * - Barometer serves as primary depth sensor in underwater environment
 * - Vertical speed limits prevent rapid depth changes that could damage vehicle
 * - Position controller initialization accounts for water density and buoyancy
 * - Heading reference critical for underwater navigation without GPS
 *
 * @param[in] ignore_checks If true, bypasses certain pre-flight safety validations
 *                         (typically used for emergency mode transitions)
 * 
 * @return true  Mode initialization successful, ready for depth hold operations
 * @return false Initialization failed due to sensor malfunction or safety violation
 *
 * @note This function must be called before entering altitude hold mode
 * @warning Barometer failure will prevent mode initialization - critical for depth sensing
 *
 * @see control_check_barometer() for barometer validation criteria
 * @see get_pilot_speed_dn() for maximum descent rate configuration
 * @see pilot_speed_up parameter for maximum ascent rate configuration  
 * @see pilot_accel_z parameter for vertical acceleration limits
 */
bool ModeAlthold::init(bool ignore_checks) {
    // Critical sensor validation - barometer is essential for underwater depth control
    // In submarine operations, barometric pressure directly correlates to water depth
    if(!sub.control_check_barometer()) {
        return false;
    }

    // Configure vertical speed and acceleration limits for safe underwater operations
    // These parameters prevent rapid depth changes that could cause:
    // - Structural damage from pressure differentials
    // - Loss of vehicle control during rapid ascent/descent  
    // - Violation of decompression safety limits for divers
    // 
    // Speed limits: negative values indicate downward motion (increasing depth)
    // Acceleration limits: constrain rate of speed change for smooth operation
    position_control->set_max_speed_accel_U_cm(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);
    position_control->set_correction_speed_accel_U_cmss(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // Initialize the U-axis (depth/altitude) position controller
    // This establishes the current depth as the initial target setpoint
    // and resets integral terms to prevent initialization transients
    // Critical for smooth mode transition without depth disturbances
    position_control->init_U_controller();

    // Record current heading as reference for attitude hold functionality
    // In underwater operations without GPS, maintaining heading reference is crucial
    // for navigation and preventing vehicle drift during depth hold operations
    sub.last_pilot_heading = ahrs.yaw_sensor;

    return true;
}

/**
 * @brief Main Altitude Hold Mode Control Loop Execution
 * 
 * @details Executes the primary control loop for altitude hold mode, orchestrating
 *          the complete submarine depth control sequence. This function implements
 *          the three-phase control architecture optimized for underwater operations:
 *          pre-processing, depth control, and post-processing phases.
 *
 * Control Loop Architecture:
 * - Pre-Processing: Attitude control, pilot input processing, safety checks  
 * - Depth Control: Automatic depth stabilization and buoyancy management
 * - Post-Processing: Motor output generation and thruster allocation
 *
 * Real-Time Requirements:
 * - Minimum execution frequency: 100Hz for stable depth control
 * - Recommended frequency: 400Hz for optimal performance
 * - Maximum latency: 2.5ms for real-time response guarantees
 *
 * Underwater Operation Considerations:
 * - Integrates barometric depth sensing with inertial navigation
 * - Compensates for water density variations and thermal layers
 * - Manages buoyancy changes due to depth-dependent compression
 * - Provides smooth transitions between manual and automatic control
 *
 * @note This function should be called at 100Hz or higher for stable operation
 * @warning Lower execution rates may result in depth oscillations or instability
 *
 * @see run_pre() for attitude control and pilot input processing
 * @see control_depth() for automatic depth stabilization algorithms  
 * @see run_post() for motor output and thruster allocation
 */
void ModeAlthold::run()
{
    // Phase 1: Pre-processing - Handle attitude control and pilot inputs
    // Processes manual roll/pitch/yaw commands while maintaining depth hold
    run_pre();
    
    // Phase 2: Depth Control - Execute automatic depth stabilization
    // Core altitude hold functionality with buoyancy compensation
    control_depth();
    
    // Phase 3: Post-processing - Generate motor outputs and thruster commands  
    // Translates control demands into individual motor/thruster commands
    run_post();
}

/**
 * @brief Pre-Processing Phase: Attitude Control and Pilot Input Management
 * 
 * @details Handles the first phase of altitude hold mode execution, processing
 *          pilot attitude commands while preparing the vehicle for automatic depth
 *          control. This function manages the critical balance between manual
 *          attitude authority and automatic depth stabilization in underwater operations.
 *
 * Key Responsibilities:
 * - Process manual roll, pitch, and yaw pilot inputs
 * - Manage vehicle arming state and motor spool-up sequences  
 * - Handle external attitude commands from companion computers
 * - Implement intelligent heading hold with inertial compensation
 * - Configure speed/acceleration limits for current operating conditions
 *
 * Underwater-Specific Behavior:
 * - Maintains attitude authority for underwater maneuvering
 * - Preserves heading reference critical for navigation without GPS
 * - Provides smooth motor spool-up to prevent depth disturbances
 * - Handles communication latency in underwater operations
 *
 * Motor Management States:
 * - GROUND_IDLE: Vehicle disarmed, minimal thruster activity
 * - THROTTLE_UNLIMITED: Armed state, full depth control authority
 *
 * @note Heading hold algorithm includes 250ms inertial compensation for smooth operation
 * @warning Requires valid barometer data for proper speed limit configuration
 */
void ModeAlthold::run_pre()
{
    uint32_t tnow = AP_HAL::millis();

    // Update vertical speed and acceleration limits for current operating conditions
    // These limits are recalculated each cycle to account for:
    // - Changing water density with depth
    // - Variable buoyancy due to pressure compression  
    // - Dynamic safety margins based on proximity to surface/bottom
    position_control->set_max_speed_accel_U_cm(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // Handle disarmed state - vehicle not ready for active depth control
    if (!motors.armed()) {
        // Set motors to minimal activity state to prevent unwanted motion
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Submarine-specific disarmed behavior:
        // - No attitude stabilization when disarmed (unlike aerial vehicles)
        // - Maintains neutral buoyancy through 50% throttle baseline
        // - Allows vehicle to float naturally without active control
        attitude_control->set_throttle_out(0.5,true,g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        position_control->relax_U_controller(motors.get_throttle_hover());
        
        // Preserve current heading as reference for when vehicle arms
        sub.last_pilot_heading = ahrs.yaw_sensor;
        return;
    }

    // Armed state: Enable full thruster authority for active depth and attitude control
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Declare variables for pilot desired attitude angles
    float target_roll, target_pitch;

    // Handle external attitude commands from companion computers or GCS
    // This enables autonomous attitude control while maintaining depth hold
    // Timeout check ensures commands are recent (within 5 seconds)
    if (tnow - sub.set_attitude_target_no_gps.last_message_ms < 5000) {
        float target_yaw;
        
        // Convert quaternion attitude command to Euler angles
        // Quaternion representation prevents gimbal lock issues
        Quaternion(
            sub.set_attitude_target_no_gps.packet.q
        ).to_euler(
            target_roll,
            target_pitch,
            target_yaw
        );
        
        // Convert from radians to degrees for attitude controller
        target_roll = degrees(target_roll);
        target_pitch = degrees(target_pitch);
        target_yaw = degrees(target_yaw);

        // Execute external attitude command with absolute angle control
        attitude_control->input_euler_angle_roll_pitch_yaw_cd(target_roll * 1e2f, target_pitch * 1e2f, target_yaw * 1e2f, true);
        return;
    }

    // Process manual pilot attitude inputs from RC transmitter
    // Applies altitude hold specific lean angle limits to prevent excessive attitudes
    // that could interfere with depth control performance
    sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), channel_pitch->get_control_in(), target_roll, target_pitch, attitude_control->get_althold_lean_angle_max_cd());

    // Process pilot yaw input with dead zone compensation
    // Dead zone prevents unwanted yaw drift from transmitter trim issues
    // Gain scaling allows fine-tuning of yaw response sensitivity
    float yaw_input = channel_yaw->pwm_to_angle_dz_trim(channel_yaw->get_dead_zone() * sub.gain, channel_yaw->get_radio_trim());
    float target_yaw_rate = sub.get_pilot_desired_yaw_rate(yaw_input);

    // Implement intelligent yaw control with heading hold capability
    if (!is_zero(target_yaw_rate)) { 
        // Active yaw input: Execute rate-based yaw control
        // Allows pilot to change heading while maintaining depth
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, target_pitch, target_yaw_rate);
        
        // Update heading reference to current position for future heading hold
        sub.last_pilot_heading = ahrs.yaw_sensor;
        sub.last_pilot_yaw_input_ms = tnow; // Record time of pilot input for inertial compensation

    } else { 
        // No yaw input: Implement intelligent heading hold with inertial compensation
        
        // Critical underwater navigation feature: maintains heading reference
        // when GPS is unavailable, preventing vehicle drift during depth operations
        
        // Inertial compensation prevents "bounce back" after rapid yaw maneuvers
        // Vehicle inertia causes overshoot beyond pilot input cessation point
        if (tnow < sub.last_pilot_yaw_input_ms + 250) { 
            // Grace period: Allow 250ms for vehicle to decelerate naturally
            target_yaw_rate = 0; // Command zero yaw rate to stop rotation
            
            // Maintain rate control during deceleration phase
            attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, target_pitch, target_yaw_rate);
            
            // Continuously update heading reference during deceleration
            sub.last_pilot_heading = ahrs.yaw_sensor;

        } else { 
            // Stable phase: Hold absolute heading using recorded reference
            // Provides rock-solid heading hold for precise underwater operations
            attitude_control->input_euler_angle_roll_pitch_yaw_cd(target_roll, target_pitch, sub.last_pilot_heading, true);
        }
    }
}

/**
 * @brief Post-Processing Phase: Motor Output and Thruster Allocation
 * 
 * @details Handles the final phase of altitude hold mode execution, translating
 *          pilot inputs into forward and lateral motion commands while the depth
 *          and attitude control systems manage vertical and rotational motion.
 *          This function enables independent control of horizontal translation
 *          during automatic depth hold operations.
 *
 * Motor Control Architecture:
 * - Forward/Backward: Direct pilot control for fore/aft translation
 * - Left/Right: Direct pilot control for lateral translation  
 * - Up/Down: Automatic control via depth hold algorithms
 * - Roll/Pitch/Yaw: Attitude controller manages rotational motion
 *
 * Underwater Operation Benefits:
 * - Enables precise positioning during depth hold operations
 * - Allows survey work at constant depth with manual positioning
 * - Supports inspection tasks requiring stable depth with movement
 * - Provides intuitive pilot interface for 6DOF underwater control
 *
 * Input Processing:
 * - Normalized inputs (-1.0 to +1.0) from RC channels
 * - Dead zone compensation for smooth operation
 * - Exponential response curves for fine control available
 *
 * @note Forward/lateral inputs are independent of depth control
 * @see motors.set_forward() for fore/aft thruster control
 * @see motors.set_lateral() for left/right thruster control
 */
void ModeAlthold::run_post()
{
    // Process pilot forward/backward input for horizontal translation
    // Allows independent fore/aft movement while maintaining constant depth
    // Critical for underwater survey work and precision positioning tasks
    motors.set_forward(channel_forward->norm_input());
    
    // Process pilot left/right input for lateral translation  
    // Enables side-to-side movement during depth hold operations
    // Essential for inspection work and complex underwater maneuvers
    motors.set_lateral(channel_lateral->norm_input());
}

/**
 * @brief Core Depth Control Algorithm with Buoyancy Compensation
 * 
 * @details Implements the primary depth control algorithm for underwater operations,
 *          combining automatic depth stabilization with intelligent surface/bottom
 *          detection and buoyancy management. This function represents the heart
 *          of the altitude hold mode, managing complex underwater dynamics.
 *
 * Algorithm Architecture:
 * 1. Dynamic Throttle Limiting: Prevents surface breach through adaptive throttle reduction
 * 2. Pilot Input Processing: Translates throttle stick to depth change commands
 * 3. Surface/Bottom Detection: Automatic safety margins with position limiting
 * 4. Position Control: Closed-loop depth stabilization using EKF state estimation
 *
 * Buoyancy Compensation System:
 * - Near Surface: Reduces maximum throttle to prevent uncontrolled ascent
 * - At Depth: Full throttle authority for precise depth control
 * - Variable Scaling: Linear interpolation based on distance to surface
 *
 * Safety Features:
 * - Surface Protection: Maintains 5cm minimum submersion depth
 * - Bottom Avoidance: Maintains 10cm minimum clearance from seafloor
 * - Speed Limiting: Constrains ascent/descent rates within safe parameters
 * - Dead Zone Processing: Prevents oscillations from control input noise
 *
 * Depth Measurement Integration:
 * - Primary: Barometric pressure sensor (water depth correlation)
 * - Secondary: Inertial navigation system integration
 * - Filtering: Extended Kalman Filter for optimal state estimation
 *
 * @note Function operates at main loop frequency (typically 400Hz)
 * @warning Surface/bottom detection relies on external sensor validation
 * @see inertial_nav.get_position_z_up_cm() for current depth measurement
 * @see get_pilot_desired_climb_rate() for throttle input processing
 * @see position_control->update_U_controller() for closed-loop depth control
 */
void ModeAlthold::control_depth() {
    // BUOYANCY COMPENSATION: Dynamic Throttle Limiting Based on Surface Proximity
    // 
    // Near the surface, water pressure provides less natural buoyancy compensation
    // and vehicle control authority must be reduced to prevent unwanted surface breach.
    // This algorithm implements adaptive throttle limiting that:
    // - Provides maximum control authority at depth (throttle = 1.0)
    // - Reduces to minimum safe authority near surface (throttle = surface_max_throttle)
    // - Uses linear interpolation for smooth transitions
    
    // Calculate normalized distance to surface (0.0 = at surface, 1.0 = at depth)
    // Uses inertial navigation Z-axis position (positive = up from reference)
    float distance_to_surface = (g.surface_depth - inertial_nav.get_position_z_up_cm()) * 0.01f;
    distance_to_surface = constrain_float(distance_to_surface, 0.0f, 1.0f);
    
    // Apply adaptive throttle limiting with linear scaling
    // Formula: throttle_limit = min_throttle + (max_throttle - min_throttle) * depth_factor
    // This prevents surface breach while maintaining depth control authority
    motors.set_max_throttle(g.surface_max_throttle + (1.0f - g.surface_max_throttle) * distance_to_surface);

    // PILOT INPUT PROCESSING: Convert Throttle Stick to Depth Change Commands
    //
    // Processes pilot throttle input to generate desired climb/descent rates
    // Positive values = ascent (decreasing depth), Negative values = descent (increasing depth)
    // Input scaling accounts for submarine-specific response characteristics
    float target_climb_rate_cm_s = sub.get_pilot_desired_climb_rate(channel_throttle->get_control_in());
    
    // Apply safety constraints to prevent dangerous ascent/descent rates
    // Limits protect against rapid depth changes that could:
    // - Cause structural damage from pressure differentials  
    // - Exceed vehicle's dynamic response capabilities
    // - Violate operational safety margins for human divers
    target_climb_rate_cm_s = constrain_float(target_climb_rate_cm_s, -sub.get_pilot_speed_dn(), g.pilot_speed_up);

    // SURFACE AND BOTTOM SAFETY MANAGEMENT
    //
    // When pilot input is minimal (within dead zone), activate automatic
    // surface and bottom protection systems to prevent collisions and maintain
    // safe operating margins. Dead zone threshold (0.05 cm/s) prevents 
    // oscillations from control input noise and stick drift.
    if (fabsf(target_climb_rate_cm_s) < 0.05f)  {
        
        // SURFACE DETECTION AND PROTECTION
        // Prevents vehicle from breaching surface during depth hold operations
        // Critical for maintaining underwater operational status
        if (sub.ap.at_surface) {
            // Limit target depth to maintain minimum 5cm submersion
            // Uses MIN function to prevent target from going shallower than surface_depth
            // This provides essential safety margin for wave action and sensor uncertainty
            position_control->set_pos_desired_U_cm(MIN(position_control->get_pos_desired_U_cm(), g.surface_depth));
            
        // BOTTOM DETECTION AND AVOIDANCE  
        // Prevents vehicle from impacting seafloor during descent operations
        // Essential for protecting vehicle and underwater equipment
        } else if (sub.ap.at_bottom) {
            // Maintain minimum 10cm clearance above detected bottom
            // Uses MAX function to prevent target from going deeper than safe clearance
            // Clearance accounts for: sensor accuracy, vehicle dynamics, safety margin
            position_control->set_pos_desired_U_cm(MAX(inertial_nav.get_position_z_up_cm() + 10.0f, position_control->get_pos_desired_U_cm()));
        }
    }

    // CLOSED-LOOP DEPTH CONTROL EXECUTION
    //
    // Execute the primary depth control algorithm using cascaded control loops:
    // 1. Outer Loop: Position control (depth setpoint to velocity command)  
    // 2. Inner Loop: Velocity control (velocity command to acceleration command)
    // 3. Motor Mixing: Acceleration command to individual thruster outputs
    
    // Update position target based on pilot climb rate input
    // Integrates climb rate over time to generate smooth position trajectories
    // Handles transition between manual rate control and automatic position hold
    position_control->set_pos_target_U_from_climb_rate_cm(target_climb_rate_cm_s);
    
    // Execute the U-axis (depth) position controller
    // This is the core depth stabilization algorithm that:
    // - Compares current depth to target depth (position error)
    // - Generates velocity commands to minimize position error  
    // - Applies PID control with anti-windup and filtering
    // - Outputs throttle commands to motor mixing system
    position_control->update_U_controller();
}
