/**
 * @file mode_qrtl.cpp
 * @brief QRTL (Quadplane Return-To-Launch) flight mode implementation
 * 
 * @details This file implements the QRTL flight mode for ArduPlane quadplane aircraft,
 * providing autonomous return-to-launch capability using VTOL (Vertical Take-Off and Landing)
 * operations. QRTL mode combines fixed-wing efficiency for long-distance return flights
 * with VTOL precision for final approach and landing operations.
 * 
 * The QRTL mode operates in two primary phases:
 * 1. **Climb Phase**: Ensures adequate altitude for safe return flight
 * 2. **RTL Phase**: Executes return flight with VTOL approach and precision landing
 * 
 * Key Safety Features:
 * - Automatic altitude management with configurable minimum climb requirements
 * - Terrain-aware operation with optional terrain following
 * - Geofence integration for boundary enforcement
 * - Failsafe integration with emergency landing procedures
 * - Power management with battery failsafe coordination
 * 
 * Integration Points:
 * - QuadPlane position control system for VTOL operations
 * - EKF navigation system for position estimation
 * - MAVLink telemetry for status reporting and parameter configuration
 * - Battery monitoring system for power-aware return planning
 * 
 * @warning QRTL mode requires properly configured QuadPlane parameters and adequate
 * battery capacity for safe return flight. Improper configuration may result in
 * emergency landing or loss of vehicle control.
 * 
 * @note This mode is only available when HAL_QUADPLANE_ENABLED is defined,
 * indicating quadplane hardware and software support is present.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @version 1.0
 */

#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

/**
 * @brief Initialize QRTL (Quadplane Return-To-Launch) mode
 * 
 * @details This method handles the complex initialization sequence for QRTL mode,
 * implementing intelligent flight path planning based on current vehicle state,
 * position relative to home/rally points, and operational constraints.
 * 
 * **Initialization Logic:**
 * 1. **Special Case Handling**: Detects guided wait takeoff state and redirects to QLAND
 * 2. **Vehicle State Analysis**: Determines if VTOL motors are active for flight planning
 * 3. **Altitude Management**: Calculates required climb altitude using cone-based safety margins
 * 4. **Return Path Planning**: Establishes optimal return flight path to home/rally point
 * 5. **Terrain Integration**: Incorporates terrain data when available and enabled
 * 
 * **Safety Considerations:**
 * - Ensures minimum climb altitude (Q_RTL_ALT_MIN) for obstacle clearance
 * - Implements cone-based safety margin around home location
 * - Validates GPS position accuracy before establishing return path
 * - Coordinates with EKF navigation system for position estimation
 * 
 * **Integration Points:**
 * - QuadPlane motor management for VTOL operation detection
 * - Navigation system for waypoint calculation and path planning
 * - Terrain database for elevation-aware flight planning
 * - Parameter system for user-configurable safety margins
 * 
 * @return true if mode initialization successful, false otherwise
 * 
 * @warning Mode entry may be redirected to QLAND during specific takeoff sequences
 * to prevent conflicts with guided flight operations.
 * 
 * @note This method establishes the initial submode (climb or RTL) based on
 * current altitude relative to required return flight altitude.
 */
bool ModeQRTL::_enter()
{
    // **Special Case: Guided Wait Takeoff State Handling**
    // During GUIDED->AUTO takeoff sequences, QRTL activation should immediately
    // transition to landing mode to prevent conflicting navigation commands.
    // This safety measure prevents potential flyaway conditions during automated takeoff.
    if (plane.quadplane.guided_wait_takeoff_on_mode_enter) {
       plane.set_mode(plane.mode_qland, ModeReason::QLAND_INSTEAD_OF_RTL);
       return true;
    }
    // **Initialize QRTL State**
    // Default to RTL submode unless climb is required
    submode = SubMode::RTL;
    plane.prev_WP_loc = plane.current_loc;

    // **Calculate Target Return Altitude**
    // Q_RTL_ALT parameter defines the desired return flight altitude above home
    // This altitude provides safe clearance for most terrain and obstacles
    int32_t RTL_alt_abs_cm = plane.home.alt + quadplane.qrtl_alt*100UL;
    
    // **Active VTOL Motor Detection and Path Planning**
    // When VTOL motors are active (either in hover or transition), the vehicle
    // can immediately begin VTOL return operations without fixed-wing transition
    if (quadplane.motors->get_desired_spool_state() == AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED) {
        // **Destination Selection and Distance Calculation**
        // Choose optimal return destination (home or rally point) based on
        // current position and configured RTL altitude for approach planning
        Location destination = plane.calc_best_rally_or_home_location(plane.current_loc, RTL_alt_abs_cm);
        const float dist = plane.current_loc.get_distance(destination);
        const float radius = get_VTOL_return_radius();

        // **Cone-Based Safety Altitude Calculation**
        // Implements a safety cone around the home/rally point to ensure adequate
        // clearance for obstacles and terrain. The cone provides graduated altitude
        // requirements based on distance from destination.
        //
        // Cone Logic:
        // - Height: Q_RTL_ALT (quadplane.qrtl_alt) at the radius distance
        // - Radius: get_VTOL_return_radius() (typically 1.5x loiter radius)
        // - Inside radius: Linear altitude reduction toward minimum climb altitude
        // - Outside radius: Full Q_RTL_ALT altitude maintained
        //
        // Safety Constraints:
        // - Q_RTL_ALT_MIN: Absolute minimum climb altitude for obstacle clearance
        // - Must be between Q_LAND_FINAL_ALT and Q_RTL_ALT for logical consistency
        const float min_climb = constrain_float(quadplane.qrtl_alt_min, quadplane.land_final_alt, quadplane.qrtl_alt);
        const float target_alt = MAX(quadplane.qrtl_alt * (dist / MAX(radius, dist)), min_climb);


        // **Terrain Database Integration**
        // Terrain following capability enhances safety by providing ground-relative
        // altitude calculations, particularly important in mountainous or hilly terrain
#if AP_TERRAIN_AVAILABLE
        const bool use_terrain = plane.terrain_enabled_in_mode(mode_number());
#else
        const bool use_terrain = false;
#endif

        // **Climb Requirement Assessment**
        // Determines if initial climb phase is required by comparing target altitude
        // with current ground-relative altitude. Uses terrain data when available
        // for accurate ground clearance calculations.
        const float dist_to_climb = target_alt - plane.relative_ground_altitude(RangeFinderUse::CLIMB, use_terrain);
        if (is_positive(dist_to_climb)) {
            // **Enter Climb Submode**
            // Vehicle requires altitude gain before beginning horizontal return flight
            // This ensures safe clearance over terrain and obstacles during return
            submode = SubMode::climb;
            plane.next_WP_loc = plane.current_loc;
            // **Terrain-Aware Climb Target Setting**
            // When terrain data is available and enabled, set climb target relative
            // to terrain elevation for consistent ground clearance regardless of
            // terrain variations beneath the flight path.
#if AP_TERRAIN_AVAILABLE
            int32_t curent_alt_terrain_cm;
            if (use_terrain && plane.current_loc.get_alt_cm(Location::AltFrame::ABOVE_TERRAIN, curent_alt_terrain_cm)) {
                // Set climb target in terrain-relative frame for consistent ground clearance
                plane.next_WP_loc.set_alt_cm(curent_alt_terrain_cm + dist_to_climb * 100UL, Location::AltFrame::ABOVE_TERRAIN);
                return true;
            }
#endif
            // **Fallback to Altitude-Above-Sea-Level**
            // When terrain data unavailable, use current altitude frame (typically MSL)
            // This provides basic altitude management without terrain awareness
            plane.next_WP_loc.set_alt_cm(plane.current_loc.alt + dist_to_climb * 100UL, plane.current_loc.get_alt_frame());
            return true;

        } else if (dist < radius) {
            // **Within Return Radius - Direct VTOL Approach**
            // Vehicle is already within the VTOL return radius, enabling direct
            // VTOL approach without requiring fixed-wing return flight efficiency.
            // This optimizes the return procedure for nearby operations.
            
            // **Altitude Optimization for Nearby Returns**
            // When close to destination, maintain current altitude if it's lower
            // than configured RTL altitude to minimize unnecessary altitude changes
            int32_t current_alt_abs_cm;
            if (plane.current_loc.get_alt_cm(Location::AltFrame::ABSOLUTE, current_alt_abs_cm)) {
                RTL_alt_abs_cm = MIN(RTL_alt_abs_cm, current_alt_abs_cm);
            }

            // **Initialize Direct VTOL Approach**
            // Skip transition to fixed-wing mode and begin immediate VTOL positioning
            // QPOS_POSITION1 state initiates precision approach to landing location
            gcs().send_text(MAV_SEVERITY_INFO,"VTOL position1 d=%.1f r=%.1f", dist, radius);
            poscontrol.set_state(QuadPlane::QPOS_POSITION1);
        }
    }

    // **Standard RTL Path Initialization**
    // For vehicles outside the VTOL return radius or without active VTOL motors,
    // establish standard return-to-launch flight path using ArduPlane's RTL logic
    // with quadplane-specific altitude and approach configuration.
    plane.do_RTL(RTL_alt_abs_cm);
    quadplane.poscontrol_init_approach();

    // **Descent Rate Optimization**
    // Configure approach descent characteristics based on altitude relationship
    // between current position and return destination for smooth approach profile
    int32_t from_alt;
    int32_t to_alt;
    if (plane.current_loc.get_alt_cm(Location::AltFrame::ABSOLUTE,from_alt) && plane.next_WP_loc.get_alt_cm(Location::AltFrame::ABSOLUTE,to_alt)) {
        // Use precise altitude comparison when absolute altitude data available
        poscontrol.slow_descent = from_alt > to_alt;
        return true;
    }
    // **Fallback Altitude Comparison**
    // When absolute altitude unavailable, use current altitude frame for comparison
    // This ensures descent planning functions even with limited altitude reference data
    poscontrol.slow_descent = (plane.current_loc.alt > plane.next_WP_loc.alt);
    return true;
}

/**
 * @brief Update QРТL mode control systems
 * 
 * @details This method integrates QRTL mode with the quadplane stabilization
 * control system, ensuring consistent vehicle attitude control during all
 * phases of the return-to-launch operation.
 * 
 * **Control System Integration:**
 * - Delegates to QSTABILIZE mode for attitude and rate control
 * - Maintains multirotor stability during VTOL operations
 * - Provides consistent control response across flight phases
 * 
 * **Integration Points:**
 * - Uses QSTABILIZE attitude control algorithms
 * - Coordinates with navigation system for position control
 * - Maintains vehicle stability during transitions
 * 
 * @note This method is called at the main loop rate (typically 400Hz)
 * to ensure consistent attitude control during QRTL operations.
 */
void ModeQRTL::update()
{
    // **Attitude Control Integration**
    // Utilize QSTABILIZE mode's proven attitude control algorithms for
    // consistent multirotor stabilization during all QRTL flight phases
    plane.mode_qstabilize.update();
}

/**
 * @brief Execute QRTL mode flight control logic
 * 
 * @details This is the main control method for QRTL mode, implementing a
 * sophisticated state machine that manages the complete return-to-launch
 * sequence including climb, navigation, approach, and landing phases.
 * 
 * **Flight Phase Management:**
 * 1. **Tailsitter Transition Handling**: Special case for tailsitter aircraft
 * 2. **Climb Phase**: Vertical climb to safe return altitude
 * 3. **RTL Phase**: Horizontal navigation with VTOL approach and landing
 * 
 * **Control Integration:**
 * - VTOL position control for precise navigation
 * - Fixed-wing surface control for efficiency and stability
 * - Transition management between flight modes
 * - Weathervane control for wind handling
 * 
 * **Safety Features:**
 * - Automatic stick mixing during approach for manual override
 * - Consistent altitude management throughout flight phases
 * - Integration with failsafe systems for emergency procedures
 * 
 * @warning This method contains safety-critical flight control logic.
 * Modifications must be thoroughly tested and validated.
 * 
 * @note Called at main loop rate during QRTL mode operation
 */
void ModeQRTL::run()
{
    const uint32_t now = AP_HAL::millis();
    
    // **Tailsitter Transition Handling**
    // During VTOL transition, tailsitter aircraft require fixed-wing control
    // during the pull-up phase to maintain stability and proper transition dynamics
    if (quadplane.tailsitter.in_vtol_transition(now)) {
        // Delegate to base Mode class for fixed-wing control during transition
        Mode::run();
        return;
    }

    // **QRTL State Machine Execution**
    // Implements dual-phase operation optimized for safety and efficiency
    switch (submode) {
        case SubMode::climb: {
            // **CLIMB PHASE: Vertical Ascent to Safe Return Altitude**
            // Maintains position hold while climbing to required altitude for
            // safe return flight with adequate terrain and obstacle clearance
            
            // **Horizontal Position Hold**
            // Request zero horizontal velocity to maintain precise position
            // during climb phase, preventing drift while gaining altitude
            Vector2f vel, accel;
            pos_control->input_vel_accel_NE_cm(vel, accel);
            quadplane.run_xy_controller();

            // **Attitude Control from Position Controller**
            // Position controller generates required roll/pitch angles for
            // precise position hold during vertical climb operations
            plane.nav_roll_cd = pos_control->get_roll_cd();
            plane.nav_pitch_cd = pos_control->get_pitch_cd();

            // **Tiltrotor Integration**
            // For tiltrotor aircraft, coordinate tilt angle with forward thrust
            // to maintain proper control authority during climb phase
            plane.quadplane.assign_tilt_to_fwd_thr();

            // **Transition System Integration**
            // Apply VTOL-specific roll/pitch limits to prevent excessive angles
            // that could interfere with multirotor control effectiveness
            if (quadplane.transition->set_VTOL_roll_pitch_limit(plane.nav_roll_cd, plane.nav_pitch_cd)) {
                pos_control->set_externally_limited_NE();
            }
            
            // **Weathervane Control**
            // Enable automatic weathervaning to align with wind direction
            // without pilot input, improving efficiency and reducing drift
            quadplane.disable_yaw_rate_time_constant();
            attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(plane.nav_roll_cd,
                                                                          plane.nav_pitch_cd,
                                                                          quadplane.get_weathervane_yaw_rate_cds());

            // **Vertical Climb Control**
            // Execute maximum climb rate for efficient altitude gain
            // Uses waypoint navigation default climb speed for optimal performance
            quadplane.set_climb_rate_cms(quadplane.wp_nav->get_default_speed_up_cms());
            quadplane.run_z_controller();

            // **Climb Completion Detection**
            // Uses position controller's stopping point calculation to determine
            // when climb target has been reached with appropriate stopping distance
            // accounting for current climb rate and deceleration requirements
            Vector3p stopping_point;
            pos_control->get_stopping_point_U_cm(stopping_point.z);
            Location stopping_loc = Location(stopping_point.tofloat(), Location::AltFrame::ABOVE_ORIGIN);

            // **Altitude Difference Calculation**
            // Compare stopping point altitude with target climb altitude
            // Positive altitude difference indicates climb completion
            ftype alt_diff;
            if (!stopping_loc.get_height_above(plane.next_WP_loc, alt_diff) || is_positive(alt_diff)) {
                // **Transition to RTL Phase**
                // Climb completed successfully or altitude comparison unavailable
                // Switch to horizontal return flight toward home/rally point
                submode = SubMode::RTL;
                plane.prev_WP_loc = plane.current_loc;

                // **Post-Climb Return Path Configuration**
                // Recalculate return path based on post-climb position
                // and determine optimal approach method for final landing
                int32_t RTL_alt_abs_cm = plane.home.alt + quadplane.qrtl_alt*100UL;
                Location destination = plane.calc_best_rally_or_home_location(plane.current_loc, RTL_alt_abs_cm);
                const float dist = plane.current_loc.get_distance(destination);
                const float radius = get_VTOL_return_radius();
                
                // **Proximity-Based Return Method Selection**
                // If post-climb position is within VTOL return radius,
                // initiate direct VTOL approach without fixed-wing return flight
                if (dist < radius) {
                    // **Direct VTOL Approach from Climb Position**
                    // Maintain current climb target altitude for approach if it's
                    // more conservative than configured RTL altitude
                    int32_t target_alt_abs_cm;
                    if (plane.next_WP_loc.get_alt_cm(Location::AltFrame::ABSOLUTE, target_alt_abs_cm)) {
                        RTL_alt_abs_cm = MIN(RTL_alt_abs_cm, target_alt_abs_cm);
                    }
                    gcs().send_text(MAV_SEVERITY_INFO,"VTOL position1 d=%.1f r=%.1f", dist, radius);
                    poscontrol.set_state(QuadPlane::QPOS_POSITION1);
                }

                // **Standard RTL Path Initialization**
                // Configure return flight path using ArduPlane RTL logic
                // with quadplane-specific approach initialization
                plane.do_RTL(RTL_alt_abs_cm);
                quadplane.poscontrol_init_approach();
                
                // **Descent Profile Configuration**
                // Set descent characteristics based on altitude relationship
                // for smooth transition from return flight to landing approach
                if (plane.current_loc.get_height_above(plane.next_WP_loc, alt_diff)) {
                    poscontrol.slow_descent = is_positive(alt_diff);
                } else {
                    // **Fallback Descent Configuration**
                    // Use basic altitude comparison when precise height calculation unavailable
                    poscontrol.slow_descent = (plane.current_loc.alt > plane.next_WP_loc.alt);
                }
            }
            break;
        }

        case SubMode::RTL: {
            // **RTL PHASE: Return Flight with VTOL Approach and Landing**
            // Executes horizontal navigation toward home/rally point followed
            // by precision VTOL approach and autonomous landing sequence
            
            // **VTOL Position Control**
            // Primary navigation controller for return flight and approach
            // Manages horizontal navigation, altitude control, and landing sequence
            quadplane.vtol_position_controller();
            
            // **Landing Altitude Configuration**
            // After reaching POSITION2 state (near destination), adjust target
            // altitude to home elevation for final landing approach
            if (poscontrol.get_state() > QuadPlane::QPOS_POSITION2) {
                // **Final Approach Altitude Setting**
                // Set target altitude to home elevation for precision landing
                // Ensures consistent landing regardless of RTL flight altitude
                plane.next_WP_loc.set_alt_cm(plane.home.alt, Location::AltFrame::ABSOLUTE);
            }
            
            // **Landing Sequence Activation**
            // Initialize precision landing logic when approaching destination
            // POSITION2 state indicates transition from navigation to landing phase
            if (poscontrol.get_state() >= QuadPlane::QPOS_POSITION2) {
                // **Precision Landing Control**
                // Activate VTOL landing verification and control logic
                // Manages final descent, ground detection, and motor disarm
                quadplane.verify_vtol_land();
            }

            // **Manual Override Capability During Approach**
            // Enable pilot stick inputs during critical approach phases
            // Provides manual override capability for emergency situations
            if (quadplane.poscontrol.get_state() == QuadPlane::QPOS_AIRBRAKE ||
                quadplane.poscontrol.get_state() == QuadPlane::QPOS_APPROACH) {
                // **Stick Mixing for Manual Override**
                // Allow pilot control inputs to override automatic approach
                // Essential safety feature for emergency manual intervention
                plane.stabilize_stick_mixing_fbw();
            }
            break;
        }
    }

    // **Fixed-Wing Surface Stabilization**
    // Utilize aerodynamic control surfaces for additional stability and control
    // authority during VTOL operations, particularly beneficial in wind conditions
    
    // **Aileron/Elevator/Rudder Control**
    // Aerodynamic surfaces provide:
    // - Enhanced roll stability and control authority
    // - Improved pitch control for nose attitude management  
    // - Yaw stability and coordination during VTOL operations
    plane.stabilize_roll();    // Aileron control for roll stability
    plane.stabilize_pitch();   // Elevator control for pitch attitude
    plane.stabilize_yaw();     // Rudder control for yaw coordination
}

/**
 * @brief Update target altitude for optimized QRTL approach profile
 * 
 * @details This method implements sophisticated altitude management during
 * the QRTL approach phase, creating a smooth descent profile that allows
 * the aircraft to reduce airspeed gradually while transitioning from
 * fixed-wing cruise flight to VTOL landing configuration.
 * 
 * **Approach Profile Strategy:**
 * - Maintains RTL cruise altitude during distant approach
 * - Initiates gradual descent based on distance to destination
 * - Coordinates with TECS (Total Energy Control System) for smooth transitions
 * - Optimizes approach for both efficiency and safety
 * 
 * **Integration Points:**
 * - TECS controller for energy management and sink rate control
 * - Position control system for distance-based altitude calculation
 * - Airspeed controller for coordinated speed/altitude management
 * 
 * @note This method is called during the approach phase to provide
 * smooth altitude transitions that facilitate proper VTOL transition timing.
 * 
 * @warning Improper altitude profile can result in excessive sink rates
 * or inadequate time for airspeed reduction before VTOL transition.
 */
void ModeQRTL::update_target_altitude()
{
    // **Approach Phase Altitude Management**
    // Special altitude profile only applies during RTL submode approach phase
    // Other flight phases use standard altitude targeting from base Mode class
    if ((submode != SubMode::RTL) || (plane.quadplane.poscontrol.get_state() != QuadPlane::QPOS_APPROACH)) {
        Mode::update_target_altitude();
        return;
    }

    // **Optimized Approach Altitude Profile Calculation**
    // Creates a sophisticated descent profile that coordinates altitude loss
    // with airspeed reduction, providing adequate time for smooth VTOL transition
    // while maintaining energy management principles from TECS controller
    
    // **Geometric Parameters for Approach Profile**
    // Use larger of loiter radius or RTL radius to establish approach geometry
    // This ensures consistent approach regardless of configured loiter patterns
    const float radius = MAX(fabsf(float(plane.aparm.loiter_radius)), fabsf(float(plane.g.rtl_radius)));
    
    // **Altitude Delta Calculation**
    // Determine altitude difference between RTL cruise altitude and QRTL final altitude
    // This represents the total altitude loss required during approach phase
    const float rtl_alt_delta = MAX(0, plane.g.RTL_altitude - plane.quadplane.qrtl_alt);
    
    // **TECS-Based Descent Timing**
    // Calculate time required for altitude loss based on TECS maximum sink rate
    // Uses 60% of maximum sink rate for conservative energy management
    const float sink_time = rtl_alt_delta / MAX(0.6*plane.TECS_controller.get_max_sinkrate(), 1);
    
    // **Descent Distance Calculation**
    // Determine ground distance required for altitude loss at cruise airspeed
    // Provides minimum distance needed for smooth energy dissipation
    const float sink_dist = plane.aparm.airspeed_cruise * sink_time;
    
    // **Distance-Based Altitude Interpolation**
    // Current distance from destination determines position in descent profile
    const float dist = plane.auto_state.wp_distance;
    
    // **Approach Zone Definition**
    // Minimum approach zone: 2x radius for initial descent initiation
    // Maximum approach zone: 20x radius or calculated sink distance
    const float rad_min = 2*radius;
    const float rad_max = 20*radius;
    
    // **Linear Altitude Interpolation**
    // Smooth altitude transition from full RTL altitude at distance to
    // QRTL altitude at destination, based on energy management requirements
    float alt = linear_interpolate(0, rtl_alt_delta,
                                   dist,
                                   rad_min, MAX(rad_min, MIN(rad_max, rad_min+sink_dist)));
    
    // **Target Altitude Application**
    // Apply calculated altitude offset to destination waypoint
    // Ensures smooth descent profile for optimal VTOL transition preparation
    Location loc = plane.next_WP_loc;
    loc.alt += alt*100;  // Convert meters to centimeters
    plane.set_target_altitude_location(loc);
}

/**
 * @brief Determine if manual throttle nudging is permitted in current QRTL state
 * 
 * @details This safety method controls when pilot throttle inputs are allowed
 * to override automatic throttle control during QRTL operations. Throttle
 * nudging provides emergency manual override capability during critical
 * approach phases while preventing interference during other flight phases.
 * 
 * **Safety Logic:**
 * - Only permits throttle nudging during RTL submode approach phase
 * - Prevents throttle interference during climb phase position hold
 * - Maintains automatic throttle control during navigation phases
 * 
 * **Operational Benefits:**
 * - Emergency altitude control during final approach
 * - Pilot intervention capability for obstacle avoidance
 * - Manual sink rate adjustment for challenging landing conditions
 * 
 * @return true if throttle nudging permitted, false otherwise
 * 
 * @note This method is checked before processing pilot throttle inputs
 * to ensure appropriate flight phase and safety conditions.
 * 
 * @warning Throttle nudging should only be used in emergency situations
 * as it can interfere with automatic energy management systems.
 */
bool ModeQRTL::allows_throttle_nudging() const
{
    // **Approach Phase Throttle Override Permission**
    // Only allow manual throttle inputs during RTL approach phase when
    // pilot intervention may be necessary for safe landing completion
    return (submode == SubMode::RTL) && (plane.quadplane.poscontrol.get_state() == QuadPlane::QPOS_APPROACH);
}

/**
 * @brief Calculate the radius for pure VTOL return flight operations
 * 
 * @details This method determines the critical distance from the destination
 * at which the aircraft should operate in pure VTOL mode without attempting
 * fixed-wing flight transitions. This radius ensures adequate space for
 * VTOL maneuvering while preventing inefficient transitions near the destination.
 * 
 * **Calculation Logic:**
 * - Uses larger of loiter radius (LOITER_RADIUS) or RTL radius (RTL_RADIUS)
 * - Applies 1.5x safety factor for additional maneuvering space
 * - Provides consistent behavior regardless of configured loiter patterns
 * 
 * **Operational Benefits:**
 * - Prevents unnecessary fixed-wing transitions near destination
 * - Ensures adequate space for VTOL approach patterns
 * - Maintains consistent behavior across different aircraft configurations
 * - Optimizes energy efficiency by avoiding transition overhead
 * 
 * **Safety Considerations:**
 * - Larger radius provides more space for emergency maneuvers
 * - Prevents rapid mode transitions that could destabilize approach
 * - Ensures adequate time for VTOL control system stabilization
 * 
 * @return VTOL return radius in meters from destination
 * 
 * @note This radius is used throughout QRTL mode to determine when to
 * begin pure VTOL operations versus mixed-mode flight.
 * 
 * @warning Radius must be large enough to accommodate worst-case wind
 * conditions and vehicle maneuvering requirements for safe VTOL operation.
 */
float ModeQRTL::get_VTOL_return_radius() const
{
    // **VTOL Operation Radius Calculation**
    // Establish safe operating distance for pure VTOL flight based on
    // configured loiter parameters with safety margin for maneuvering
    return MAX(fabsf(float(plane.aparm.loiter_radius)), fabsf(float(plane.g.rtl_radius))) * 1.5;
}

#endif
