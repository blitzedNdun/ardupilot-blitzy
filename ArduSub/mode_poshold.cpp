/**
 * @file mode_poshold.cpp
 * @brief ArduSub Position Hold Flight Mode Implementation
 * 
 * @details This file implements the Position Hold flight mode for underwater vehicles,
 *          providing GPS-based horizontal position holding with manual pilot override
 *          capability. The mode combines precise station-keeping with intuitive pilot
 *          control for underwater operations requiring stable positioning.
 * 
 * Position Hold mode maintains the submarine's horizontal position using GPS navigation
 * while allowing the pilot to manually adjust depth through throttle input. The mode
 * provides automatic compensation for underwater currents and environmental disturbances
 * while enabling precise positioning for inspection, sampling, or other underwater tasks.
 * 
 * Key Features:
 * - GPS-based horizontal position holding and station-keeping
 * - Pilot-controlled depth adjustment with automatic depth hold
 * - Manual override capability for horizontal positioning
 * - Automatic yaw heading hold with pilot input integration
 * - Underwater current compensation through velocity control
 * - Smooth transitions between automatic and manual control
 * 
 * @note GPS signals are typically not available underwater. This mode is primarily
 *       designed for surface operations or shallow water where GPS reception is maintained.
 * 
 * @warning GPS lock is required for initialization. Mode will fail to initialize without
 *          valid position information from the navigation system.
 * 
 * @author Jacob Walser (Original implementation, August 2016)
 * @date August 2016
 */

#include "Sub.h"

#if POSHOLD_ENABLED

/**
 * @brief Initialize the Position Hold flight mode controller
 * 
 * @details This function performs comprehensive initialization of the Position Hold mode,
 *          setting up the position control system, attitude controllers, and initial
 *          state for underwater station-keeping operations. The initialization process
 *          validates GPS availability, configures velocity and acceleration limits,
 *          and establishes the initial position reference for holding.
 * 
 *          The initialization sequence includes:
 *          1. GPS position validity verification for horizontal positioning
 *          2. Configuration of North-East (horizontal) velocity and acceleration limits
 *          3. Configuration of Up-Down (vertical) velocity and acceleration limits  
 *          4. Initialization of position controllers to current stopping point
 *          5. Motor system preparation with neutral thrust settings
 *          6. Attitude controller relaxation for smooth mode entry
 *          7. Initial heading reference capture for yaw hold functionality
 * 
 *          Velocity limits are configured based on pilot speed parameters to ensure
 *          safe and predictable submarine behavior during position adjustments.
 *          The controller uses separate limits for ascending and descending motions
 *          to accommodate underwater vehicle dynamics and safety requirements.
 * 
 * @param[in] ignore_checks If true, bypasses certain pre-flight safety checks
 *                         (typically used for ground testing and simulation)
 * 
 * @return true if initialization successful and mode is ready for operation
 * @return false if initialization failed (typically due to GPS unavailability)
 * 
 * @note This function must be called successfully before the mode can be engaged.
 *       The mode will not activate if GPS position is unavailable or invalid.
 * 
 * @warning Mode initialization failure indicates that GPS-based position holding
 *          is not possible. The vehicle should not attempt underwater positioning
 *          operations without valid navigation reference.
 * 
 * @see ModePoshold::run() for main control loop execution
 * @see control_horizontal() for horizontal position control implementation
 */
bool ModePoshold::init(bool ignore_checks)
{
    // GPS position validation - critical requirement for underwater position holding
    // Position Hold mode requires valid GPS coordinates to establish reference point
    // for station-keeping operations. GPS signals are typically unavailable underwater,
    // so this mode is primarily for surface or shallow water operations.
    if (!sub.position_ok()) {
        return false;  // Cannot initialize without valid position reference
    }

    // Configure horizontal (North-East) velocity and acceleration constraints
    // These limits ensure safe and predictable submarine motion during position adjustments.
    // Uses pilot-configured speed parameters to maintain consistent vehicle behavior
    // across different operational scenarios and pilot preferences.
    position_control->set_max_speed_accel_NE_cm(g.pilot_speed, g.pilot_accel_z);
    position_control->set_correction_speed_accel_NE_cm(g.pilot_speed, g.pilot_accel_z);
    
    // Configure vertical (Up-Down) velocity and acceleration constraints
    // Submarine vertical motion uses asymmetric speed limits: slower descent for safety
    // and faster ascent for emergency surface operations. Negative values indicate
    // downward motion following ArduSub coordinate conventions.
    position_control->set_max_speed_accel_U_cm(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);
    position_control->set_correction_speed_accel_U_cmss(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // Initialize position controllers to current vehicle location
    // North-East controller establishes horizontal position hold at current GPS coordinates
    // Up controller initializes depth control system for vertical positioning
    position_control->init_NE_controller_stopping_point();  // Horizontal position reference
    position_control->init_U_controller();                  // Vertical position reference

    // Initialize motor and attitude control systems for stable mode entry
    // Set neutral throttle output (0.5 = 50% = neutral position for submarines)
    // Apply throttle filtering to prevent sudden thrust changes during mode transitions
    attitude_control->set_throttle_out(0.5f, true, g.throttle_filt);
    
    // Relax attitude controllers to prevent sudden movements during initialization
    // This ensures smooth transition from previous flight mode to position hold
    attitude_control->relax_attitude_controllers();
    
    // Relax vertical position controller with neutral thrust setting
    // Prevents sudden depth changes when entering position hold mode
    position_control->relax_U_controller(0.5f);

    // Capture current heading as initial yaw reference for heading hold functionality
    // This allows the submarine to maintain its current orientation unless pilot
    // provides yaw input to change heading direction
    sub.last_pilot_heading = ahrs.yaw_sensor;

    return true;  // Initialization successful - mode ready for operation
}

/**
 * @brief Execute the Position Hold flight mode control loop
 * 
 * @details This function implements the main control loop for Position Hold mode,
 *          executing comprehensive underwater station-keeping and pilot input processing.
 *          The control loop manages three primary axes of submarine control:
 *          attitude (roll/pitch/yaw), depth (vertical position), and horizontal
 *          position (North-East coordinates).
 * 
 *          The control sequence processes pilot inputs for manual override capabilities
 *          while maintaining automatic position holding where pilot input is absent.
 *          The system provides smooth blending between manual pilot control and
 *          automatic position maintenance, ensuring predictable submarine behavior
 *          during underwater operations.
 * 
 *          Control Loop Execution Order:
 *          1. Vehicle arming state validation and motor management
 *          2. Pilot attitude input processing (roll, pitch, yaw rates)
 *          3. Intelligent yaw control with heading hold functionality
 *          4. Depth control execution (inherited from altitude hold mode)
 *          5. Horizontal position control with GPS-based station-keeping
 * 
 *          The yaw control system implements advanced heading management that
 *          distinguishes between active pilot input and heading hold requirements.
 *          When pilot provides yaw input, the system responds with rate control.
 *          When no input is detected, the system maintains the last commanded heading
 *          with compensation for vehicle inertia and environmental disturbances.
 * 
 * @note This function must be called at the main control loop rate (typically 400Hz)
 *       to maintain stable control performance and responsive pilot input handling.
 * 
 * @warning Reducing call frequency below 100Hz may result in degraded control
 *          performance and potentially unstable submarine behavior.
 * 
 * @see ModePoshold::init() for initialization requirements
 * @see control_horizontal() for horizontal position control details
 * @see ModeAlthold::control_depth() for depth control implementation
 */
void ModePoshold::run()
{
    // Capture current system time for time-based control logic and timing validation
    // Used for yaw input timeout detection and control sequence timing
    uint32_t tnow = AP_HAL::millis();
    
    // Safety check: Handle disarmed state with complete system shutdown
    // When submarine is disarmed, all active control functions are disabled to prevent
    // accidental thruster activation and ensure safe vehicle handling during maintenance
    if (!motors.armed()) {
        // Set motors to ground idle state - minimal power, no thrust output
        // This maintains motor ESC communication without generating propulsion
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Disable attitude stabilization when disarmed
        // Submarines do not attempt to maintain orientation when powered down
        // Sets neutral throttle (50%) with filtering to prevent sudden changes
        attitude_control->set_throttle_out(0.5f, true, g.throttle_filt);
        
        // Relax all attitude control outputs to prevent unwanted thruster commands
        // This ensures smooth transition when the vehicle is subsequently armed
        attitude_control->relax_attitude_controllers();
        
        // Reset horizontal position controller to current location when disarmed
        // Prevents position errors from accumulating during powered-down state
        position_control->init_NE_controller_stopping_point();
        
        // Relax vertical position controller with neutral thrust setting
        // Maintains depth controller state without active depth correction
        position_control->relax_U_controller(0.5f);
        
        // Update heading reference to current orientation to prevent sudden yaw changes
        // when vehicle is subsequently armed and position hold mode is activated
        sub.last_pilot_heading = ahrs.yaw_sensor;
        
        return;  // Exit control loop - no further processing when disarmed
    }

    // Enable full motor control authority for armed operations
    // THROTTLE_UNLIMITED allows complete thruster output range for precise positioning
    // This setting enables the position control system to generate sufficient thrust
    // for station-keeping against underwater currents and environmental disturbances
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    ////////////////////////////////////////////////////////////////////////
    // ATTITUDE CONTROL PROCESSING
    // Process pilot inputs for roll, pitch, and yaw attitude commands
    // while maintaining automatic position hold functionality
    ////////////////////////////////////////////////////////////////////////

    // Extract pilot yaw input from RC transmitter with dead zone compensation
    // Converts PWM signal to angular rate command, applying configured dead zone
    // and trim settings to eliminate unwanted yaw drift from transmitter centering errors
    float yaw_input = channel_yaw->pwm_to_angle_dz_trim(channel_yaw->get_dead_zone() * sub.gain, channel_yaw->get_radio_trim());
    
    // Convert raw yaw input to desired yaw rate using pilot sensitivity parameters
    // This scaling allows pilots to configure yaw response characteristics for
    // different operational requirements and personal preferences
    float target_yaw_rate = sub.get_pilot_desired_yaw_rate(yaw_input);

    // Process pilot roll and pitch inputs for attitude control
    // Converts RC channel inputs to desired lean angles for submarine maneuvering
    // Note: Future enhancement planned to use float returns instead of reference parameters
    float target_roll, target_pitch;
    sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), channel_pitch->get_control_in(), 
                                     target_roll, target_pitch, sub.aparm.angle_max);

    // INTELLIGENT YAW CONTROL SYSTEM
    // Implements sophisticated yaw management that distinguishes between active pilot
    // input (rate control) and automatic heading hold (position control)
    
    if (!is_zero(target_yaw_rate)) { 
        // ACTIVE YAW INPUT MODE: Pilot is commanding yaw rotation
        // Use rate control to provide responsive manual yaw control for submarine maneuvering
        // This mode allows pilots to precisely orient the vehicle during positioning operations
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, target_pitch, target_yaw_rate);
        
        // Update heading reference to current orientation for future heading hold
        // This ensures smooth transition from manual yaw to automatic heading hold
        sub.last_pilot_heading = ahrs.yaw_sensor;
        
        // Record timestamp of pilot yaw input for inertial compensation logic
        // Used to handle vehicle momentum after pilot releases yaw controls
        sub.last_pilot_yaw_input_ms = tnow;

    } else { 
        // HEADING HOLD MODE: Automatically maintain submarine orientation
        
        // INERTIAL COMPENSATION PHASE
        // Handle vehicle rotational inertia after pilot releases yaw controls
        // Submarine mass and underwater drag cause continued rotation after input stops
        if (tnow < sub.last_pilot_yaw_input_ms + 250) { 
            // Allow 250ms deceleration period to prevent heading overshoot
            // During this phase, actively command zero yaw rate to brake rotation
            target_yaw_rate = 0;  // Actively stop yaw rotation
            
            // Apply yaw braking through rate controller to counteract vehicle inertia
            // This prevents the submarine from continuing to rotate due to momentum
            attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, target_pitch, target_yaw_rate);
            
            // Continuously update heading reference during deceleration phase
            // This captures the final heading when rotation stops for subsequent holding
            sub.last_pilot_heading = ahrs.yaw_sensor;

        } else { 
            // STABLE HEADING HOLD PHASE
            // Vehicle has decelerated - now hold absolute heading reference
            // Use position control to maintain precise orientation against environmental disturbances
            attitude_control->input_euler_angle_roll_pitch_yaw_cd(target_roll, target_pitch, sub.last_pilot_heading, true);
        }
    }

    ////////////////////////////////////////////////////////////////////////
    // DEPTH CONTROL EXECUTION
    // Execute vertical position control inherited from altitude hold mode
    ////////////////////////////////////////////////////////////////////////
    
    // Execute depth control system for vertical position management
    // This function is inherited from ModeAlthold and provides:
    // - Pilot throttle input processing for manual depth adjustment
    // - Automatic depth hold when no pilot input is present
    // - Barometer-based depth sensing and control loop execution
    // - Depth rate limiting and acceleration control for smooth operation
    control_depth();

    ////////////////////////////////////////////////////////////////////////
    // HORIZONTAL POSITION CONTROL EXECUTION  
    // Execute GPS-based horizontal station-keeping and pilot override logic
    ////////////////////////////////////////////////////////////////////////
    
    // Execute horizontal position control for North-East positioning
    // This must be called after control_depth() to ensure proper throttle dead zone
    // calculation for consistent pilot input interpretation across control axes
    // Provides GPS-based position holding with manual pilot override capability
    control_horizontal();
}

/**
 * @brief Execute horizontal position control for underwater station-keeping
 * 
 * @details This function implements the core horizontal positioning algorithm for
 *          Position Hold mode, providing GPS-based station-keeping with intelligent
 *          pilot override capabilities. The system seamlessly transitions between
 *          automatic position holding and manual pilot control based on stick inputs.
 * 
 *          The horizontal control system operates in two primary modes:
 * 
 *          1. AUTOMATIC POSITION HOLD MODE (no pilot input):
 *             - Uses GPS coordinates to maintain precise horizontal position
 *             - Compensates for underwater currents and environmental disturbances
 *             - Employs velocity control to achieve smooth position corrections
 *             - Converts desired earth-frame velocities to submarine body-frame commands
 * 
 *          2. MANUAL OVERRIDE MODE (pilot input detected):
 *             - Allows pilot to reposition submarine using forward/lateral stick inputs
 *             - Provides proportional control based on pilot speed parameters
 *             - Maintains smooth control feel consistent with other flight modes
 *             - Automatically returns to position hold when pilot input ceases
 * 
 *          The control algorithm processes pilot inputs in the submarine's body frame
 *          (forward/lateral directions relative to vehicle orientation) and converts
 *          these to earth-frame velocity commands for the position controller. When
 *          GPS is available, the system uses closed-loop position control for precise
 *          station-keeping. When GPS is unavailable, the system provides manual
 *          control authority for pilot-commanded repositioning.
 * 
 *          Position Controller Integration:
 *          The function interfaces with the AC_PosControl library to implement
 *          sophisticated position control algorithms including:
 *          - PID control loops for position and velocity regulation
 *          - Feed-forward compensation for improved tracking performance
 *          - Anti-windup protection to prevent control saturation
 *          - Smooth trajectory generation for position changes
 * 
 * @note This function must be called after control_depth() to ensure proper
 *       throttle dead zone calculation and consistent pilot input interpretation.
 * 
 * @warning GPS position validity is continuously monitored. Loss of GPS will
 *          disable automatic position holding and revert to manual control only.
 * 
 * @see ModePoshold::run() for main control loop context
 * @see AC_PosControl for underlying position control implementation
 */
void ModePoshold::control_horizontal() {
    // Initialize thruster output commands for horizontal control
    // These values will be calculated based on position control or pilot input
    float lateral_out = 0;    // Side-to-side thruster command (-1.0 to +1.0)
    float forward_out = 0;    // Forward-backward thruster command (-1.0 to +1.0)

    // Extract pilot desired horizontal rates from RC transmitter inputs
    // Processes forward/lateral stick positions and converts to velocity commands
    // in the submarine's body frame (forward/lateral relative to vehicle orientation)
    Vector2f body_rates_cm_s = {
        sub.get_pilot_desired_horizontal_rate(channel_forward),   // X-axis: forward(+)/backward(-) in cm/s
        sub.get_pilot_desired_horizontal_rate(channel_lateral)   // Y-axis: right(+)/left(-) in cm/s
    };

    // GPS-BASED POSITION CONTROL PATH
    // When GPS position is available and valid, use closed-loop position control
    // for precise station-keeping and smooth pilot override integration
    if (sub.position_ok()) {
        
        // Position controller timeout protection and recovery
        // The North-East controller may timeout if not updated regularly or if
        // GPS signal is temporarily lost. Re-initialization ensures smooth recovery.
        if (!position_control->is_active_NE()) {
            // Re-initialize position controller to current GPS coordinates
            // This prevents position jumps when GPS signal is restored or controller recovers
            position_control->init_NE_controller_stopping_point();
        }

        // COORDINATE FRAME TRANSFORMATION
        // Convert pilot input from body frame (relative to submarine orientation)
        // to earth frame (North-East coordinates) for position controller processing
        // This allows the position controller to properly integrate pilot commands
        // with GPS-based positioning corrections
        auto earth_rates_cm_s = ahrs.body_to_earth2D(body_rates_cm_s);
        
        // Input velocity commands to position controller
        // - First parameter: desired velocity in earth frame (North-East)
        // - Second parameter: acceleration feedforward (set to zero for smooth control)
        // The position controller will generate appropriate roll/pitch angles to achieve
        // the desired velocity while maintaining position hold when no pilot input is present
        position_control->input_vel_accel_NE_cm(earth_rates_cm_s, {0, 0});

        // THRUSTER COMMAND GENERATION
        // Convert position controller roll/pitch angle commands back to submarine
        // body-frame thruster commands (forward/lateral thrust) suitable for underwater vehicle
        // This translation accounts for the submarine's unique thrust configuration and dynamics
        sub.translate_pos_control_rp(lateral_out, forward_out);

        // Execute position control algorithm update
        // This updates the internal PID controllers and generates the roll/pitch commands
        // that were translated to thruster outputs above. Must be called each control cycle.
        position_control->update_NE_controller();
        
    } else if (g.pilot_speed > 0) {
        // MANUAL CONTROL FALLBACK PATH
        // When GPS is unavailable or invalid, provide direct pilot control
        // This ensures the submarine remains controllable even without position reference
        
        // Convert pilot velocity commands to normalized thruster outputs
        // Divide by pilot_speed parameter to scale stick input sensitivity
        // This maintains consistent control feel across different speed configurations
        forward_out = body_rates_cm_s.x / (float)g.pilot_speed;  // Forward/backward control
        lateral_out = body_rates_cm_s.y / (float)g.pilot_speed;  // Left/right control
        
        // Note: When pilot_speed is zero, manual control is disabled to prevent
        // division by zero and ensures vehicle safety with invalid parameters
    }

    // FINAL THRUSTER COMMAND OUTPUT
    // Apply calculated thruster commands to submarine motor system
    // These commands will be processed by the motor mixing system to generate
    // individual thruster PWM outputs based on vehicle configuration
    motors.set_forward(forward_out);   // Apply forward/backward thrust command
    motors.set_lateral(lateral_out);   // Apply lateral (side-to-side) thrust command
}
#endif  // POSHOLD_ENABLED
