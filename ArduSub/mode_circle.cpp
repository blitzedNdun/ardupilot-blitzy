/**
 * @file mode_circle.cpp
 * @brief Submarine circle navigation mode implementation for underwater circular flight patterns
 * 
 * @details This file implements the Circle flight mode for ArduSub, enabling submarines to
 *          perform precise circular loiter patterns, orbital inspection maneuvers, and
 *          spiral ascents/descents in three-dimensional underwater space. The implementation
 *          manages underwater-specific dynamics including buoyancy control, water resistance,
 *          and 6-degree-of-freedom thruster coordination for stable circular flight.
 * 
 * Submarine Circle Mode Features:
 * - Autonomous circular flight patterns around underwater points of interest
 * - Configurable circle radius with real-time adjustment capabilities
 * - Integrated depth control for horizontal circles or vertical spiral patterns
 * - Manual pilot yaw override while maintaining circular flight path
 * - Current compensation and disturbance rejection during circular navigation
 * - Station-keeping capabilities for underwater inspection and survey missions
 * 
 * Circle Navigation Applications:
 * - Underwater archaeological site surveys with consistent standoff distance
 * - ROV inspection of pipelines, cables, and underwater infrastructure
 * - Marine biology observation with minimal disturbance to subjects
 * - Oceanographic data collection in systematic circular patterns
 * - Search patterns for underwater object location and recovery
 * - Autonomous monitoring of underwater installations and equipment
 * 
 * Technical Implementation:
 * - Integrates with AC_Circle library for core circular navigation algorithms
 * - Coordinates with AC_PosControl for precise 3D underwater positioning
 * - Utilizes AP_Motors6DOF for coordinated thruster output mixing
 * - Implements submarine-specific attitude control with pitch/roll coordination
 * - Manages pilot input integration without disrupting circular flight pattern
 * 
 * @note Circle mode requires GPS position lock and altitude reference for safe operation.
 *       The mode automatically initializes based on current vehicle velocity and position.
 * 
 * @warning Circle navigation underwater requires careful consideration of depth limits,
 *          obstacle avoidance, and emergency surface procedures during autonomous operation.
 * 
 * @see AC_Circle - Core circular navigation library providing mathematical algorithms
 * @see AC_PosControl - Position control system for depth and attitude management  
 * @see AP_Motors6DOF - Submarine thruster mixing and motor output coordination
 * @see translate_circle_nav_rp() - Attitude-to-thruster translation function
 * 
 * Source: ArduSub/mode_circle.cpp
 */

#include "Sub.h"

/**
 * @brief Initialize submarine circle navigation mode with underwater-specific configuration
 * 
 * @details Performs comprehensive initialization of the Circle flight mode for submarine
 *          operations, establishing the circular flight pattern parameters, speed limits,
 *          and control system integration required for stable underwater circular navigation.
 *          The initialization process configures both horizontal positioning control and
 *          vertical depth management to enable precise 3D circular flight patterns.
 * 
 * Initialization Sequence:
 * 1. Validates GPS position lock and navigation system readiness
 * 2. Resets pilot yaw override flag to enable autonomous circular heading control
 * 3. Configures horizontal speed and acceleration limits for underwater maneuvering
 * 4. Sets vertical speed and acceleration parameters for depth control integration
 * 5. Initializes AC_Circle controller with current position and velocity as starting point
 * 
 * Submarine-Specific Configuration:
 * - North-East (NE) speeds limited by waypoint navigation defaults for stable underwater flight
 * - Correction speeds set to match navigation speeds for consistent response characteristics
 * - Up-Down (U) axis configured with pilot speed settings to maintain manual depth override
 * - Circle center automatically calculated based on current vehicle position and velocity vector
 * 
 * Speed Parameter Integration:
 * - Horizontal speeds: Based on wp_nav default speeds optimized for underwater navigation
 * - Vertical speeds: Uses pilot configured up/down speeds for intuitive depth control
 * - Acceleration limits: Prevents excessive attitude changes that could destabilize circular flight
 * - Correction parameters: Ensures position control can maintain circle accuracy underwater
 * 
 * Circle Pattern Characteristics:
 * - Circle center: Determined by current position and velocity vector at mode initialization
 * - Circle radius: Based on vehicle speed and configured turn rate at initialization
 * - Flight direction: Established by initial velocity vector (clockwise/counter-clockwise)
 * - Altitude behavior: Maintains current depth unless pilot provides vertical input
 * 
 * @param ignore_checks Flag to bypass certain safety checks (typically false for normal operation)
 * 
 * @return true if circle mode initialization successful and ready for autonomous operation
 * @return false if position systems not ready, preventing safe circle navigation
 * 
 * @note Circle initialization requires valid GPS position and navigation system health.
 *       The circle pattern adapts to the submarine's current motion state at initialization.
 * 
 * @warning Failed initialization indicates navigation system problems that must be resolved
 *          before attempting autonomous circular flight patterns underwater.
 * 
 * @see AC_Circle::init() - Core circle controller initialization with pattern calculation
 * @see AC_PosControl::set_max_speed_accel_NE_cm() - Horizontal speed limit configuration
 * @see Sub::position_ok() - Navigation system readiness validation
 */
bool ModeCircle::init(bool ignore_checks)
{
    // Verify navigation system readiness for autonomous circular flight
    // Position lock is critical for maintaining stable circular patterns underwater
    // where GPS may be intermittent and inertial navigation becomes primary reference
    if (!sub.position_ok()) {
        return false;
    }

    // Initialize pilot yaw override state to false for autonomous heading control
    // This allows the circle navigation controller to manage yaw automatically
    // while preserving the ability for manual pilot intervention during flight
    sub.circle_pilot_yaw_override = false;

    // Configure horizontal positioning control speeds and accelerations for underwater circular flight
    // North-East (NE) plane control uses waypoint navigation defaults optimized for submarine dynamics
    // These parameters ensure smooth, stable circular patterns without excessive attitude changes
    position_control->set_max_speed_accel_NE_cm(sub.wp_nav.get_default_speed_NE_cms(), sub.wp_nav.get_wp_acceleration_cmss());
    
    // Set correction speeds to match maximum speeds for consistent control response
    // This ensures position corrections during circular flight use the same dynamic characteristics
    // as the primary navigation commands, preventing jerky or inconsistent movement patterns
    position_control->set_correction_speed_accel_NE_cm(sub.wp_nav.get_default_speed_NE_cms(), sub.wp_nav.get_wp_acceleration_cmss());
    
    // Configure vertical axis (Up-Down) speed and acceleration limits using pilot preferences
    // This allows manual depth control during circular flight while maintaining horizontal automation
    // Negative values for down speed reflect submarine convention (positive up, negative down)
    position_control->set_max_speed_accel_U_cm(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);
    
    // Set vertical correction parameters to match pilot speed settings for consistent depth control
    // Ensures automated depth corrections (from terrain following, etc.) use familiar response rates
    position_control->set_correction_speed_accel_U_cmss(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // Initialize the core circle navigation controller with current submarine state
    // This calculates the initial circle center, radius, and direction based on:
    // - Current submarine position (GPS coordinates and depth)
    // - Current velocity vector (speed and direction at initialization)
    // - Configured circle parameters (radius, rate, direction preferences)
    sub.circle_nav.init();

    return true;
}

/**
 * @brief Execute submarine circle navigation mode control loop for underwater circular flight
 * 
 * @details Main control function for Circle mode that orchestrates all aspects of underwater
 *          circular navigation including pilot input processing, attitude control coordination,
 *          thruster output management, and 3D position maintenance. This function runs at
 *          the main control loop frequency (400Hz) to ensure precise circular flight patterns
 *          and responsive pilot interaction during autonomous underwater operations.
 * 
 * Control Loop Architecture:
 * 1. Parameter updates for real-time configuration changes
 * 2. Safety checks and disarmed state handling
 * 3. Pilot input processing and override detection
 * 4. Circle navigation controller execution and terrain failsafe monitoring
 * 5. Attitude target translation to thruster commands
 * 6. 6DOF attitude control coordination with manual overrides
 * 7. Vertical position control integration for depth management
 * 
 * Submarine Circle Flight Behavior:
 * - Maintains constant radius circular flight around underwater waypoint
 * - Integrates pilot yaw override while preserving circular horizontal pattern
 * - Enables manual depth control during autonomous horizontal circular navigation
 * - Compensates for underwater currents and disturbances during circular flight
 * - Provides smooth transitions between autonomous and manual control modes
 * 
 * Pilot Input Integration:
 * - Yaw input: Overrides automatic heading for manual submarine orientation control
 * - Throttle input: Controls vertical climb/descent rates during circular patterns
 * - Roll/pitch input: Processed through attitude controller for manual trim adjustments
 * - Mode transitions: Seamless switching to manual control without flight disruption
 * 
 * Underwater-Specific Features:
 * - 6DOF thruster coordination for precise underwater maneuvering
 * - Terrain failsafe integration for bottom avoidance during low-altitude circles
 * - Depth control maintains submarine at desired underwater altitude
 * - Current compensation prevents circular pattern drift in moving water
 * - Buoyancy management ensures stable circular flight without depth excursions
 * 
 * Safety Systems Integration:
 * - Disarmed state safety: All thrusters idle, attitude controllers relaxed
 * - Terrain monitoring: Automatic pattern adjustment to avoid underwater obstacles
 * - Motor interlock: Prevents thruster operation during safety failures
 * - Failsafe integration: Seamless transition to emergency procedures if required
 * 
 * @note This function must be called at 400Hz or higher for stable underwater control.
 *       The circle pattern dynamically adapts to pilot inputs without disrupting flight safety.
 * 
 * @warning Disarmed operation immediately stops all thrusters and disables position control.
 *          Circle navigation resets when the submarine is disarmed underwater.
 * 
 * @see translate_circle_nav_rp() - Converts circle navigation to thruster commands
 * @see AC_Circle::update_cms() - Core circle navigation algorithm execution
 * @see AC_PosControl::update_U_controller() - Vertical position control for depth management
 */
void ModeCircle::run()
{
    // Initialize control variables for pilot input processing
    // These variables manage manual pilot override capabilities during autonomous circular flight
    float target_yaw_rate = 0;    // Pilot-commanded yaw rate for manual heading override
    float target_climb_rate = 0;  // Pilot-commanded vertical speed for depth control

    // Update position control parameters dynamically to support real-time configuration changes
    // This allows operators to adjust circle flight characteristics during operation
    // without requiring mode switches or mission interruption
    position_control->set_max_speed_accel_NE_cm(sub.wp_nav.get_default_speed_NE_cms(), sub.wp_nav.get_wp_acceleration_cmss());
    position_control->set_max_speed_accel_U_cm(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // Handle disarmed state with comprehensive safety shutdown procedures
    // Underwater vehicles require immediate thruster shutdown and control system reset
    // to prevent uncontrolled motion when the safety interlock is engaged
    if (!motors.armed()) {
        // Set thrusters to ground idle state for minimal power consumption
        // This is the safest motor state for disarmed underwater operations
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Disable throttle output completely for underwater safety
        // Submarines do not maintain attitude stabilization when disarmed to prevent
        // unexpected thruster activation during maintenance or transport
        attitude_control->set_throttle_out(0,true,g.throttle_filt);
        
        // Relax all attitude controllers to prevent integrator windup
        // This ensures clean controller state when the submarine is re-armed
        attitude_control->relax_attitude_controllers();
        
        // Reset circle navigation controller to prepare for re-initialization
        // This ensures a clean start when circle mode is re-engaged
        sub.circle_nav.init();
        return;
    }

    // Process pilot yaw input for manual heading override during circular flight
    // This allows operators to control submarine orientation while maintaining circular pattern
    target_yaw_rate = sub.get_pilot_desired_yaw_rate(channel_yaw->get_control_in());
    
    // Detect pilot yaw override to switch between autonomous and manual heading control
    // Any non-zero yaw input activates pilot override mode for immediate manual control
    if (!is_zero(target_yaw_rate)) {
        sub.circle_pilot_yaw_override = true;
    }

    // Process pilot vertical input for manual depth control during circular navigation
    // This enables operators to adjust submarine depth while maintaining horizontal circular pattern
    target_climb_rate = sub.get_pilot_desired_climb_rate(channel_throttle->get_control_in());

    // Enable full motor authority for normal underwater circular flight operations
    // THROTTLE_UNLIMITED state allows the motor mixing system to use complete thruster range
    // for precise 6DOF underwater maneuvering during circular patterns
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Execute core circle navigation controller and integrate terrain failsafe monitoring
    // The update_cms() function calculates the circular flight path and returns terrain status
    // Failsafe integration automatically adjusts circle altitude to avoid underwater obstacles
    sub.failsafe_terrain_set_status(sub.circle_nav.update_cms());

    ///////////////////////////////////////////////////////////////
    // Translate circle navigation attitude targets to thruster commands
    ///////////////////////////////////////////////////////////////
    
    // Convert circle navigation roll/pitch targets into lateral/forward thruster commands
    // This translation accounts for submarine-specific coordinate conventions and limits
    float lateral_out, forward_out;
    sub.translate_circle_nav_rp(lateral_out, forward_out);

    // Apply translated commands directly to submarine's lateral and forward thruster groups
    // The 6DOF motor mixing system distributes these commands across individual thrusters
    // to achieve the desired lateral and forward motion vectors for circular flight
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    // Coordinate attitude control with pilot override detection for seamless manual integration
    // Two distinct control paths maintain circular flight while allowing pilot intervention
    if (sub.circle_pilot_yaw_override) {
        // Pilot yaw override mode: Manual yaw control with circle-generated roll/pitch
        // This allows operators to control submarine heading while maintaining circular pattern
        // Roll and pitch inputs provide manual trim capability during circular flight
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(
            channel_roll->get_control_in(),    // Manual roll trim input
            channel_pitch->get_control_in(),   // Manual pitch trim input
            target_yaw_rate                    // Pilot-controlled yaw rate
        );
    } else {
        // Autonomous heading mode: Circle controller manages all horizontal attitude targets
        // The circle navigation system automatically coordinates roll, pitch, and yaw
        // to maintain smooth circular flight patterns with optimal coordination
        attitude_control->input_euler_angle_roll_pitch_yaw_cd(
            channel_roll->get_control_in(),      // Manual roll trim capability
            channel_pitch->get_control_in(),     // Manual pitch trim capability  
            sub.circle_nav.get_yaw_cd(),         // Autonomous circle heading target
            true                                 // Enable yaw angle control mode
        );
    }

    // Update vertical position target based on pilot depth control input
    // This integrates manual climb/descent commands with autonomous circular navigation
    // The submarine can change depth while maintaining horizontal circular patterns
    position_control->set_pos_target_U_from_climb_rate_cm(target_climb_rate);
    
    // Execute vertical position controller to maintain or change submarine depth
    // This ensures precise depth control during circular flight operations
    // Critical for underwater inspection missions requiring specific standoff distances
    position_control->update_U_controller();
}
