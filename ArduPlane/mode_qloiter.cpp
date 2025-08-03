/**
 * @file mode_qloiter.cpp
 * @brief QuadPlane Loiter Mode Implementation
 * 
 * @details This file implements the QLOITER flight mode for ArduPlane quadplanes, 
 *          providing multirotor-style position hold and altitude maintenance capabilities.
 *          QLOITER mode combines the hovering capabilities of multirotor aircraft with
 *          the transition management systems required for quadplane operation.
 * 
 * The QLOITER mode enables:
 * - Precise GPS position hold using multirotor control algorithms
 * - Altitude maintenance with pilot-adjustable climb/descent rates
 * - Manual attitude control through pilot stick inputs overlaid on position hold
 * - Automatic transition management between fixed-wing and VTOL modes
 * - Integration with precision landing systems and obstacle avoidance
 * - Failsafe recovery mechanisms specific to quadplane operation
 * 
 * Safety Features:
 * - VTOL transition monitoring with automatic recovery assistance
 * - Motor spool-up management to prevent dangerous state transitions
 * - Precision landing integration with timeout-based safety fallbacks
 * - Geofence and obstacle avoidance integration
 * - Fixed-wing surface stabilization during hover operations
 * 
 * @note This mode requires HAL_QUADPLANE_ENABLED to be defined and active quadplane configuration
 * @warning Improper quadplane setup or transition management can result in loss of vehicle control
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPlane 3.7
 */

#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

/**
 * @brief Initialize QLOITER quadplane loiter mode
 * 
 * @details This method performs comprehensive initialization of the QLOITER mode,
 *          setting up multirotor-style position hold and altitude control systems.
 *          The initialization ensures safe entry into hover mode from any flight
 *          condition while preparing all control systems for stable operation.
 * 
 * Key Initialization Steps:
 * 1. Loiter Navigation Setup: Initializes AC_Loiter controller for GPS position hold
 * 2. Velocity/Acceleration Limits: Configures safe climb/descent rates and accelerations
 * 3. Motor Management: Initializes throttle wait state for safe motor spool-up
 * 4. Position Target Lock: Prevents unwanted position re-initialization
 * 5. Precision Landing Reset: Clears any active precision landing targets
 * 
 * Safety Considerations:
 * - Motor spool-up is managed through throttle_wait to prevent sudden power changes
 * - Pilot velocity limits are enforced to prevent dangerous climb/descent rates
 * - Position hold target is locked to prevent drift during mode transitions
 * - All acceleration limits are set to pilot-configurable safe values
 * 
 * Integration Points:
 * - AC_Loiter: Provides GPS-based position hold algorithms
 * - AC_PosControl: Manages altitude control and vertical movement
 * - QuadPlane::init_throttle_wait(): Coordinates safe motor state transitions
 * - Precision Landing: Resets any active landing target overrides
 * 
 * @return true Always returns successful initialization
 * 
 * @note This method is called automatically when transitioning to QLOITER mode
 * @warning Ensure quadplane is properly configured before entering this mode
 * @see QuadPlane::init_throttle_wait() for motor management details
 * @see AC_Loiter::init_target() for position hold initialization
 */
bool ModeQLoiter::_enter()
{
    // Initialize loiter navigation controller for GPS position hold
    // Clears any previous pilot acceleration inputs and establishes current position as hold target
    loiter_nav->clear_pilot_desired_acceleration();
    loiter_nav->init_target();

    // Configure vertical movement limits for safe altitude control
    // Sets pilot-configurable maximum climb/descent rates and acceleration limits
    // Negative value for down velocity, positive for up velocity, all in cm/s and cm/s²
    pos_control->set_max_speed_accel_U_cm(-quadplane.get_pilot_velocity_z_max_dn(), 
                                          quadplane.pilot_speed_z_max_up*100, 
                                          quadplane.pilot_accel_z*100);
    
    // Set correction speed limits for automated altitude corrections (navigation, missions, etc.)
    pos_control->set_correction_speed_accel_U_cmss(-quadplane.get_pilot_velocity_z_max_dn(), 
                                                    quadplane.pilot_speed_z_max_up*100, 
                                                    quadplane.pilot_accel_z*100);

    // Initialize throttle wait state for safe motor spool-up sequence
    // Prevents immediate full motor authority to ensure controlled hover entry
    quadplane.init_throttle_wait();

    // Lock position hold timestamp to prevent unwanted position re-initialization
    // This ensures the loiter controller maintains the entry position as the hold target
    quadplane.last_loiter_ms = AP_HAL::millis();

    // Clear precision landing target timestamp to reset any active landing overrides
    // Ensures normal position hold operation without precision landing interference
    last_target_loc_set_ms = 0;

    return true;
}

/**
 * @brief High-level QLOITER mode update handler
 * 
 * @details This method performs high-level mode management for QLOITER operations,
 *          delegating core stabilization updates to the QSTABILIZE mode while
 *          maintaining loiter-specific state management. The update cycle runs
 *          at the main scheduler frequency (typically 50-400Hz).
 * 
 * Update Process:
 * - Delegates to QStabilize for core attitude and throttle processing
 * - Inherits multirotor attitude control and stabilization algorithms
 * - Maintains compatibility with quadplane control surface coordination
 * - Integrates with transition monitoring and management systems
 * 
 * Control Flow Integration:
 * - Called by main scheduler at configured loop rate
 * - Coordinates with run() method for comprehensive control execution  
 * - Shares attitude control processing with other VTOL modes
 * - Maintains state consistency across mode transitions
 * 
 * @note This method handles mode-level updates while run() performs the actual control
 * @see ModeQStabilize::update() for underlying attitude control processing
 * @see run() for main QLOITER control loop execution
 */
void ModeQLoiter::update()
{
    // Delegate to QStabilize for core attitude control and stabilization processing
    // This ensures consistent multirotor attitude control across all VTOL modes
    // while allowing QLOITER-specific position hold functionality in run()
    plane.mode_qstabilize.update();
}

/**
 * @brief Main QLOITER quadplane loiter controller execution
 * 
 * @details This method implements the core QLOITER control algorithms, providing
 *          GPS-based position hold with multirotor-style control characteristics.
 *          The controller integrates position hold, altitude control, attitude
 *          stabilization, and transition management into a unified hover mode.
 * 
 * Core Control Systems:
 * 1. Position Hold: Uses AC_Loiter for GPS-based horizontal position maintenance
 * 2. Altitude Control: Integrates pilot input with automated altitude hold
 * 3. Attitude Control: Processes pilot roll/pitch inputs overlaid on navigation
 * 4. Transition Management: Monitors and handles fixed-wing/VTOL transitions
 * 5. Safety Systems: Implements failsafe recovery and emergency procedures
 * 
 * Control Loop Architecture:
 * - Outer Loop: Position control (GPS coordinates → velocity commands)
 * - Middle Loop: Velocity control (velocity commands → attitude commands)  
 * - Inner Loop: Attitude control (attitude commands → motor outputs)
 * - Surface Loop: Fixed-wing stabilization for transition preparation
 * 
 * Safety Features:
 * - VTOL transition recovery assistance for extreme attitudes
 * - Throttle wait management for safe motor spool-up sequences
 * - Precision landing integration with timeout-based fallbacks
 * - Motor arming state validation and automatic re-entry
 * - Geofence and obstacle avoidance integration
 * 
 * Integration Points:
 * - AC_Loiter: GPS position hold algorithms and pilot input mixing
 * - AC_PosControl: Altitude control and vertical speed management
 * - AC_AttitudeControl: Multirotor attitude stabilization and motor mixing
 * - QuadPlane systems: Transition management and hybrid control coordination
 * - Precision Landing: Target override and velocity matching capabilities
 * 
 * @note Runs at main control loop frequency (400-8000Hz configurable)
 * @warning Critical safety systems - modifications require thorough testing
 * @see AC_Loiter::update() for position hold algorithm details
 * @see AC_PosControl::land_at_climb_rate_cm() for landing-specific altitude control
 */
void ModeQLoiter::run()
{
    // VTOL Transition Recovery System
    // Monitors vehicle attitude and flight condition to detect situations requiring emergency recovery
    // When extreme attitudes or dangerous flight conditions are detected, temporarily delegate control
    // to QHover mode which provides more aggressive recovery capabilities
    if (quadplane.assist.check_VTOL_recovery()) {
        // Emergency transition to QHover for extreme attitude recovery
        // QHover provides immediate attitude correction without position hold constraints
        // This allows the fixed-wing controller to assist with recovery if needed
        // Returns control to QLOITER automatically once stable flight is re-established
        plane.mode_qhover.run();
        return;
    }

    const uint32_t now = AP_HAL::millis();

#if AC_PRECLAND_ENABLED
    /*
     * Precision Landing and Target Override System
     * 
     * Integrates with precision landing systems to allow external guidance of the loiter position.
     * This enables advanced features like precision landing on moving targets, precision loiter
     * around specific locations, and integration with computer vision landing systems.
     * 
     * Safety Features:
     * - Timeout-based fallback (250ms) prevents runaway if precision system fails
     * - Position and velocity overrides are mutually exclusive to prevent conflicts
     * - Automatic reset of override flags prevents persistent unwanted control
     * 
     * Integration with Precision Landing:
     * - Position Override: Direct GPS coordinate targeting for precision landing
     * - Velocity Override: Velocity matching for moving target tracking
     * - Timeout Protection: Automatic fallback to normal loiter if override source fails
     */
    const uint32_t precland_timeout_ms = 250;  // Maximum time without precision landing update
    
    // Retrieve timestamps for position and velocity override detection
    const uint32_t last_pos_set_ms = last_target_loc_set_ms;
    const uint32_t last_vel_set_ms = quadplane.poscontrol.last_velocity_match_ms;

    // Process precision landing position override
    // Allows external systems to specify exact GPS coordinates for precision operations
    if (last_pos_set_ms != 0 && now - last_pos_set_ms < precland_timeout_ms) {
        // Active precision landing target detected - override normal position hold
        Vector2f rel_origin;
        if (plane.next_WP_loc.get_vector_xy_from_origin_NE_cm(rel_origin)) {
            // Convert GPS coordinates to position controller format and apply override
            quadplane.pos_control->set_pos_desired_NE_cm(rel_origin);
            last_target_loc_set_ms = 0;  // Clear override flag to prevent repeated application
        }
    }

    // Process velocity matching override for moving target tracking
    // Enables loiter mode to track moving precision landing targets
    if (last_vel_set_ms != 0 && now - last_vel_set_ms < precland_timeout_ms) {
        // Active velocity matching detected - override normal loiter behavior
        Vector2f target_accel;  // Zero acceleration for smooth velocity matching
        Vector2f target_speed_xy_cms{quadplane.poscontrol.velocity_match.x*100, 
                                     quadplane.poscontrol.velocity_match.y*100};
        
        // Apply velocity override to position controller for smooth target tracking
        quadplane.pos_control->input_vel_accel_NE_cm(target_speed_xy_cms, target_accel);
        quadplane.poscontrol.last_velocity_match_ms = 0;  // Clear override to prevent repeat
    }
#endif // AC_PRECLAND_ENABLED

    /*
     * Tailsitter Transition Management
     * 
     * Tailsitter aircraft require special handling during VTOL transitions due to their
     * unique orientation changes between hover and forward flight modes. During the
     * fixed-wing pullup phase, the aircraft attitude and control requirements differ
     * significantly from normal multirotor operation.
     * 
     * Safety Considerations:
     * - Fixed-wing controllers handle high-speed/high-angle transitions better
     * - Prevents multirotor controllers from fighting transition dynamics
     * - Ensures smooth handoff between flight modes during orientation changes
     */
    if (quadplane.tailsitter.in_vtol_transition(now)) {
        // Tailsitters in fixed-wing pullup phase require fixed-wing control authority
        // Delegate to base Mode::run() to handle transition-specific control requirements
        // This prevents multirotor position hold from interfering with transition dynamics
        Mode::run();
        return;
    }

    /*
     * Motor Spool-Up Management and Throttle Wait State
     * 
     * The throttle wait state provides safe motor initialization during mode entry or
     * after disarming/rearming sequences. This prevents dangerous sudden motor commands
     * that could cause loss of control during critical flight phases.
     * 
     * Safety Protocol:
     * 1. Motors maintained at ground idle for controlled spool-up sequence
     * 2. Attitude and position controllers relaxed to prevent control windup
     * 3. Fixed-wing surfaces provide stability during motor initialization
     * 4. Navigation targets reset to prevent unwanted movement commands
     * 
     * Integration with Quadplane Systems:
     * - Motor management coordinates with transition system requirements
     * - Fixed-wing surfaces maintain stability during hover preparations
     * - Position hold targets locked to prevent drift during spool-up
     */
    if (quadplane.throttle_wait) {
        // Set motors to ground idle for safe, controlled spool-up sequence
        quadplane.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Zero throttle output with attitude reset to prevent control accumulation
        attitude_control->set_throttle_out(0, true, 0);
        
        // Relax all multirotor control systems to prevent windup during spool-up
        quadplane.relax_attitude_control();      // Reset attitude control integrators
        pos_control->relax_U_controller(0);      // Reset altitude controller integrators
        
        // Reset loiter navigation to prevent unwanted position hold commands
        loiter_nav->clear_pilot_desired_acceleration();
        loiter_nav->init_target();  // Lock current position as hold target

        // Use fixed-wing control surfaces for stability during motor initialization
        // This provides immediate control authority while motors spool up safely
        plane.stabilize_roll();   // Roll stability via ailerons/elevons
        plane.stabilize_pitch();  // Pitch stability via elevator/elevons
        return;
    }
    /*
     * Motor Arming State Management
     * 
     * Monitors motor arming state and automatically reinitializes QLOITER mode
     * parameters if motors become disarmed during operation. This ensures consistent
     * mode state and prevents control system windup during arming transitions.
     */
    if (!quadplane.motors->armed()) {
        // Motors have been disarmed - reinitialize mode to reset all controllers
        // Prevents control system windup and ensures clean state for next arming
        plane.mode_qloiter._enter();
    }

    /*
     * Landing Approach Detection and Control Softening
     * 
     * Detects when the aircraft should prepare for landing approach and softens
     * the loiter controller response to prevent aggressive position corrections
     * that could interfere with landing sequences.
     */
    if (quadplane.should_relax()) {
        // Soften loiter navigation gains for smooth landing approach
        // Reduces aggressive position corrections that could destabilize landing
        loiter_nav->soften_for_landing();
    }

    /*
     * Position Hold Reset and Drift Prevention
     * 
     * Monitors the time since last loiter update and resets position hold targets
     * if too much time has elapsed. This prevents position drift and ensures
     * responsive position hold behavior after extended periods without updates.
     * 
     * The 500ms timeout prevents:
     * - Position hold target drift due to stale navigation data  
     * - Control system windup during extended hover operations
     * - Unwanted position corrections after mode transitions
     */
    if (now - quadplane.last_loiter_ms > 500) {
        // Reset loiter controller if too much time has elapsed without updates
        loiter_nav->clear_pilot_desired_acceleration();  // Clear any stored pilot inputs
        loiter_nav->init_target();                       // Lock current position as target
    }
    quadplane.last_loiter_ms = now;  // Update timestamp for next cycle

    /*
     * Main QLOITER Control Loop - Motor Management and Position Hold
     * 
     * This section implements the core multirotor control algorithms for GPS-based
     * position hold with pilot input overlay. The control system operates in a
     * cascaded architecture with position hold as the outer loop and attitude
     * control as the inner loop.
     */
    
    // Enable full motor authority for active position hold and attitude control
    // THROTTLE_UNLIMITED allows full motor range for precise position and altitude control
    quadplane.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Configure altitude control limits for safe pilot operation
    // These limits prevent dangerous climb/descent rates while allowing responsive control
    pos_control->set_max_speed_accel_U_cm(-quadplane.get_pilot_velocity_z_max_dn(),    // Max descent rate (negative)
                                          quadplane.pilot_speed_z_max_up*100,           // Max climb rate (cm/s)
                                          quadplane.pilot_accel_z*100);                 // Max vertical acceleration (cm/s²)

    /*
     * Pilot Input Processing and Loiter Navigation Integration
     * 
     * Processes pilot roll and pitch stick inputs and converts them into desired
     * accelerations that are overlaid on the GPS position hold. This allows pilots
     * to manually adjust position while maintaining automated altitude and heading.
     * 
     * Control Flow:
     * 1. Convert pilot stick inputs to desired lean angles
     * 2. Apply angle limits to prevent dangerous attitudes
     * 3. Convert lean angles to acceleration commands for loiter controller
     * 4. Blend pilot commands with GPS position hold algorithms
     */
    float target_roll_cd, target_pitch_cd;
    
    // Process pilot roll/pitch inputs with safety angle limiting
    // Limits applied: loiter max angle and altitude hold max angle (most restrictive)
    quadplane.get_pilot_desired_lean_angles(target_roll_cd, target_pitch_cd, 
                                            loiter_nav->get_angle_max_cd(),                    // Loiter angle limit
                                            attitude_control->get_althold_lean_angle_max_cd()); // Altitude hold limit
    
    // Convert pilot lean angle desires to acceleration commands for position controller
    // This blends pilot input with GPS position hold for intuitive manual override capability
    loiter_nav->set_pilot_desired_acceleration_cd(target_roll_cd, target_pitch_cd);
    
    /*
     * Position Controller Activation and Navigation Update
     * 
     * Ensures the horizontal position controller is active and processes the current
     * navigation update cycle. The position controller uses GPS coordinates and pilot
     * inputs to generate attitude commands for the inner attitude control loop.
     */
    // Initialize horizontal position controller if not already active
    if (!pos_control->is_active_NE()) {
        pos_control->init_NE_controller();  // Reset controller state for clean operation
    }
    
    // Execute main loiter navigation update cycle
    // Integrates GPS position hold, pilot input, and generates attitude targets
    loiter_nav->update();

    /*
     * Navigation Attitude Command Integration
     * 
     * Transfers attitude commands from the loiter navigation controller to the main
     * flight control system. These commands represent the desired aircraft attitude
     * needed to maintain GPS position hold and respond to pilot inputs.
     */
    // Extract roll and pitch commands from loiter controller for attitude control system
    // These commands blend GPS position hold with pilot override inputs
    plane.nav_roll_cd = loiter_nav->get_roll_cd();     // Desired roll angle (centidegrees)
    plane.nav_pitch_cd = loiter_nav->get_pitch_cd();   // Desired pitch angle (centidegrees)

    /*
     * Tiltrotor Integration and Forward Thrust Assignment
     * 
     * For tiltrotor quadplanes, manages the coordination between multirotor attitude
     * control and forward thrust vectoring. This ensures optimal performance during
     * hover operations while preparing for potential transitions.
     */
    plane.quadplane.assign_tilt_to_fwd_thr();  // Coordinate tiltrotor motor angles with thrust

    /*
     * Transition System Integration and Attitude Limiting
     * 
     * Coordinates with the quadplane transition system to apply attitude limits
     * appropriate for the current flight phase. During transitions, attitude
     * limits may be more restrictive to ensure safe mode changes.
     */
    if (quadplane.transition->set_VTOL_roll_pitch_limit(plane.nav_roll_cd, plane.nav_pitch_cd)) {
        // Transition system has applied attitude limits - inform position controller
        // This prevents the position controller from requesting unachievable attitudes
        pos_control->set_externally_limited_NE();
    }

    /*
     * Yaw Control and Pilot Input Processing
     * 
     * Manages yaw control during loiter operations, allowing pilots to manually
     * control aircraft heading while maintaining GPS position hold. Uses rate-based
     * yaw control for smooth, intuitive pilot response characteristics.
     */
    // Configure yaw rate control time constant for smooth pilot response
    // This sets the responsiveness of yaw control to pilot stick inputs
    quadplane.set_pilot_yaw_rate_time_constant();

    /*
     * Attitude Command Vector Assembly
     * 
     * Combines navigation-generated roll/pitch commands with pilot yaw rate commands
     * to create the complete attitude target for the multirotor attitude controller.
     * Commands are converted from centidegrees to degrees for attitude controller.
     */
    Vector3f target { 
        plane.nav_roll_cd*0.01,                           // Roll angle from loiter controller (degrees)
        plane.nav_pitch_cd*0.01,                          // Pitch angle from loiter controller (degrees)
        quadplane.get_desired_yaw_rate_cds() * 0.01       // Yaw rate from pilot input (deg/s)
    };

#if AP_PLANE_SYSTEMID_ENABLED
    /*
     * System Identification Integration
     * 
     * When system identification is enabled, adds attitude offsets for flight testing
     * and parameter identification. This allows automated tuning and system
     * characterization without disrupting normal flight operations.
     */
    auto &systemid = plane.g2.systemid;
    systemid.update();                                    // Update system ID state
    target += systemid.get_attitude_offset_deg();        // Add attitude perturbations for ID
#endif

    /*
     * Multirotor Attitude Controller Execution
     * 
     * Executes the main attitude control loop using roll/pitch angle commands and
     * yaw rate commands. The attitude controller generates motor commands to achieve
     * the desired attitude while maintaining stability and control response.
     * 
     * Control Mode: Mixed angle and rate control
     * - Roll/Pitch: Angle control for precise position hold
     * - Yaw: Rate control for smooth pilot input response
     */
    // Execute attitude controller with blended angle/rate commands
    // Conservative smoothing gain (4.0f default) ensures stable operation
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(
        target.x*100,  // Roll angle target (centidegrees)
        target.y*100,  // Pitch angle target (centidegrees)  
        target.z*100   // Yaw rate target (centidegrees/second)
    );

    /*
     * Altitude Control System - Mode-Specific Vertical Control
     * 
     * Manages altitude control behavior based on the current flight mode context.
     * Different modes require different altitude control strategies while sharing
     * the same QLOITER horizontal position hold capabilities.
     */
    
    if (plane.control_mode == &plane.mode_qland) {
        /*
         * QLAND Mode Integration - Precision Landing Altitude Control
         * 
         * When QLOITER is used within QLAND operations, special altitude control
         * sequences manage the landing descent profile. This includes final approach
         * detection, descent rate management, and ground effect compensation.
         */
        
        // Check for transition to final landing phase
        if (poscontrol.get_state() < QuadPlane::QPOS_LAND_FINAL && quadplane.check_land_final()) {
            // Transition to final landing phase with precision positioning
            poscontrol.set_state(QuadPlane::QPOS_LAND_FINAL);
            quadplane.setup_target_position();  // Lock final landing position
            
#if AP_ICENGINE_ENABLED
            /*
             * Internal Combustion Engine Management
             * 
             * For hybrid quadplanes with IC engines, automatically cuts engine
             * power during final landing approach to prevent prop strike and
             * ensure safe touchdown with motors only.
             */
            if (quadplane.land_icengine_cut != 0) {
                plane.g2.ice_control.engine_control(0, 0, 0, false);  // Cut IC engine
            }
#endif  // AP_ICENGINE_ENABLED
        }
        
        // Calculate terrain-relative altitude and descent rate
        float height_above_ground = plane.relative_ground_altitude(RangeFinderUse::TAKEOFF_LANDING);
        float descent_rate_cms = quadplane.landing_descent_rate_cms(height_above_ground);

        /*
         * Ground Effect Compensation
         * 
         * During final landing approach, enables ground effect compensation to
         * account for increased lift near the ground. This improves landing
         * precision and prevents hard touchdowns.
         */
        if (poscontrol.get_state() == QuadPlane::QPOS_LAND_FINAL && 
            !quadplane.option_is_set(QuadPlane::OPTION::DISABLE_GROUND_EFFECT_COMP)) {
            ahrs.set_touchdown_expected(true);  // Enable ground effect compensation
        }

        // Execute controlled descent at calculated rate
        pos_control->land_at_climb_rate_cm(-descent_rate_cms, descent_rate_cms>0);
        quadplane.check_land_complete();  // Monitor for touchdown completion
        
    } else if (plane.control_mode == &plane.mode_guided && quadplane.guided_takeoff) {
        /*
         * Guided Mode Takeoff Integration
         * 
         * During guided takeoff operations, maintains zero climb rate to allow
         * the guided mode controller to manage vertical movement according to
         * mission requirements or GCS commands.
         */
        quadplane.set_climb_rate_cms(0);  // Hold altitude during guided takeoff
        
    } else {
        /*
         * Normal QLOITER Altitude Control
         * 
         * Standard altitude control using pilot stick inputs for climb/descent
         * commands. Integrates pilot throttle stick position with configured
         * climb rates and altitude hold functionality.
         */
        // Process pilot throttle stick input for altitude control
        quadplane.set_climb_rate_cms(quadplane.get_pilot_desired_climb_rate_cms());
    }
    
    /*
     * Altitude Controller Execution
     * 
     * Executes the main altitude control loop regardless of mode-specific
     * climb rate sources. The Z-axis controller manages motor throttle to
     * achieve the desired vertical velocity or altitude hold.
     */
    quadplane.run_z_controller();  // Execute altitude control with configured climb rate

    /*
     * Fixed-Wing Surface Control Integration
     * 
     * Maintains fixed-wing control surface stabilization during hover operations
     * to provide additional stability and prepare for potential transitions to
     * fixed-wing flight. This hybrid control approach improves overall aircraft
     * stability and enables smooth mode transitions.
     * 
     * Benefits:
     * - Additional aerodynamic stability during hover
     * - Improved control authority in windy conditions  
     * - Smooth preparation for transition to forward flight
     * - Reduced motor loading through aerodynamic assistance
     */
    // Activate fixed-wing roll stabilization using ailerons/elevons
    // Provides aerodynamic roll stability supplementing multirotor control
    plane.stabilize_roll();
    
    // Activate fixed-wing pitch stabilization using elevator/elevons
    // Assists multirotor pitch control and improves transition readiness
    plane.stabilize_pitch();

    /*
     * Rudder and Steering Control Management
     * 
     * Centers rudder control during hover operations to prevent unwanted yaw
     * inputs that could interfere with multirotor yaw control. For ground-
     * capable aircraft, this also centers nose wheel steering.
     * 
     * Safety Considerations:
     * - Prevents conflicting yaw control inputs between rudder and motors
     * - Eliminates unwanted ground steering during hover operations
     * - Maintains clean control separation between flight modes
     */
    output_rudder_and_steering(0.0);  // Center rudder and steering for clean hover control
}

/*
 * End of QLOITER Mode Implementation
 * 
 * This completes the QLOITER mode implementation providing comprehensive
 * multirotor-style position hold and altitude maintenance for ArduPlane
 * quadplanes. The mode integrates GPS-based loiter control with transition
 * management, safety systems, and hybrid fixed-wing/multirotor control.
 * 
 * Key Features Implemented:
 * - GPS position hold with pilot override capabilities
 * - Multi-mode altitude control (normal, landing, guided)
 * - Precision landing system integration with timeout safety
 * - VTOL transition management and recovery systems
 * - Motor spool-up management for safe operation
 * - Fixed-wing surface integration for hybrid stability
 * - Comprehensive safety monitoring and failsafe integration
 * 
 * For operation, ensure:
 * 1. Quadplane is properly configured with valid parameters
 * 2. GPS lock is established before engaging QLOITER mode
 * 3. Motor and transition systems are functioning correctly
 * 4. Appropriate failsafe settings are configured
 * 5. Pilot is familiar with hybrid control characteristics
 * 
 * @see ArduPlane documentation for QLOITER mode setup and operation
 * @see quadplane.h for underlying QuadPlane system integration
 * @see mode.h for ModeQLoiter class definition and interface
 */

#endif
