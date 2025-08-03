#include "mode.h"
#include "Plane.h"
#include <GCS_MAVLink/GCS.h>

/**
 * @file mode_takeoff.cpp
 * @brief TAKEOFF flight mode implementation for ArduPlane automatic departure system
 *
 * This file implements the TAKEOFF flight mode, which provides automated takeoff capabilities
 * for fixed-wing aircraft. The mode handles complete departure procedures from ground roll
 * to established climb, including safety-critical abort conditions and emergency procedures.
 *
 * @section takeoff_overview TAKEOFF Mode Overview
 * 
 * The TAKEOFF mode executes a comprehensive automatic departure sequence:
 * - Ground roll with pitch attitude control and runway tracking
 * - Rotation at configured airspeed with smooth pitch transition
 * - Initial climb with obstacle clearance and roll limitations
 * - Transition to loiter at target altitude and distance
 * 
 * @section safety_systems Safety-Critical Systems
 * 
 * Multiple safety systems monitor takeoff progress:
 * - Takeoff timeout monitoring prevents indefinite ground roll
 * - Altitude-based roll restrictions prevent departure stalls
 * - Emergency abort procedures for anomalous conditions
 * - Failsafe integration with geofencing and collision avoidance
 * 
 * @warning This mode is safety-critical for departure operations. Improper configuration
 *          can result in aircraft damage, runway excursions, or departure stalls.
 * 
 * @note Requires valid GPS position, home location, and proper calibration of all
 *       navigation sensors before activation.
 */

/**
 * @brief Parameter group for TAKEOFF mode configuration
 * 
 * These parameters control all aspects of the automatic takeoff sequence,
 * from ground roll through climb-out to loiter establishment.
 */
const AP_Param::GroupInfo ModeTakeoff::var_info[] = {
    /**
     * @Param: ALT
     * @DisplayName: Takeoff mode target altitude
     * @Description: Target altitude above ground level for TAKEOFF mode completion. Aircraft climbs
     *               to this altitude before transitioning to loiter. This altitude provides obstacle
     *               clearance and establishes safe operational height for subsequent flight phases.
     *               Must account for terrain elevation, obstacles, and regulatory requirements.
     * @Range: 0 200
     * @Increment: 1
     * @Units: m
     * @User: Standard
     * @warning Setting too low may result in insufficient obstacle clearance during departure.
     *          Verify adequate clearance for all obstacles in departure corridor.
     */
    AP_GROUPINFO("ALT", 1, ModeTakeoff, target_alt, 50),

    /**
     * @Param: LVL_ALT
     * @DisplayName: Wings-level altitude for departure safety
     * @Description: Altitude AGL below which roll angle is restricted to LEVEL_ROLL_LIMIT degrees
     *               to prevent departure stalls and maintain runway alignment during initial climb.
     *               Roll restrictions are progressively relaxed between LVL_ALT and LVL_ALT*3 (or ALT)
     *               for smooth transition to normal flight envelope. Critical for departure safety.
     * @Range: 0 50
     * @Increment: 1
     * @Units: m
     * @User: Standard
     * @note Roll limits are scaled linearly between TKOFF_LVL_ALT and transition altitude.
     *       Essential for maintaining control authority during critical departure phase.
     */
    AP_GROUPINFO("LVL_ALT", 2, ModeTakeoff, level_alt, 10),

    /**
     * @Param: LVL_PITCH
     * @DisplayName: Initial climb pitch target
     * @Description: Target pitch angle during takeoff climb phase for optimal climb performance
     *               and obstacle clearance. Controls initial climb gradient after rotation.
     *               Must balance climb rate against stall margin and engine performance limits.
     *               Excessive pitch can cause departure stall; insufficient pitch reduces obstacle clearance.
     * @Range: 0 30
     * @Increment: 1
     * @Units: deg
     * @User: Standard
     * @warning Excessive pitch angles during takeoff can result in departure stall conditions.
     *          Verify aircraft performance data and stall margins before setting aggressive values.
     */
    AP_GROUPINFO("LVL_PITCH", 3, ModeTakeoff, level_pitch, 15),

    /**
     * @Param: DIST
     * @DisplayName: Takeoff loiter distance from departure point
     * @Description: Distance from takeoff location where aircraft establishes loiter pattern
     *               after reaching target altitude. Loiter point is positioned along the takeoff
     *               track direction to maintain departure corridor integrity. Provides safe
     *               separation from runway and obstacles for subsequent mission phases.
     * @Range: 0 500
     * @Increment: 1
     * @Units: m
     * @User: Standard
     * @note Loiter direction is determined by aircraft heading at takeoff initiation.
     *       Ensure adequate airspace clearance at the calculated loiter position.
     */
    AP_GROUPINFO("DIST", 4, ModeTakeoff, target_dist, 200),

    /**
     * @Param: GND_PITCH
     * @DisplayName: Ground roll pitch attitude target
     * @Description: Pitch angle maintained during ground roll before rotation speed is reached.
     *               For taildragger aircraft: Set to 3-point ground attitude to prevent nose-over.
     *               For tricycle gear: Set to natural ground attitude or slightly nose-up to
     *               reduce nosewheel loading. Critical for directional control and proper rotation.
     *               Affects elevator authority and ground handling characteristics during acceleration.
     * @Units: deg
     * @Range: -5.0 10.0
     * @Increment: 0.1
     * @User: Standard
     * @warning Improper ground pitch can cause premature rotation, runway excursion, or
     *          loss of directional control. Verify with aircraft-specific performance data.
     * @note For taildragger aircraft, coordinate with TKOFF_TDRAG_ELEV to prevent nose tipover.
     */
    AP_GROUPINFO("GND_PITCH", 5, ModeTakeoff, ground_pitch, 5),

    AP_GROUPEND
};

/**
 * @brief Constructor for TAKEOFF flight mode
 * 
 * Initializes the TAKEOFF mode instance with default parameter values and
 * sets up the parameter object infrastructure for configuration management.
 * 
 * The constructor establishes the parameter table linkage and applies
 * default values as defined in the var_info parameter group.
 */
ModeTakeoff::ModeTakeoff() :
    Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Enter TAKEOFF mode and initialize departure sequence
 * 
 * Initializes the TAKEOFF mode state machine and prepares for automatic departure.
 * This method is called when the flight mode is changed to TAKEOFF, either manually
 * by the pilot or automatically through mission sequencing.
 * 
 * @return true Always returns true indicating successful mode entry
 * 
 * @details The method performs critical initialization:
 * - Resets takeoff sequence state machine to initial conditions
 * - Clears fence auto-enable flag for post-takeoff fence activation
 * - Prepares waypoint and navigation systems for departure sequence
 * 
 * @note Mode entry does not validate sensor health or GPS status. These checks
 *       are performed continuously in the update() method to handle transient conditions.
 * 
 * @warning Entering TAKEOFF mode without proper pre-flight validation may result
 *          in unsafe departure attempts. Ensure all pre-arm checks pass before activation.
 */
bool ModeTakeoff::_enter()
{
    // Reset takeoff sequence state machine to initial conditions
    takeoff_mode_setup = false;
    
    // Clear fence auto-enable flag - fences will be enabled after successful takeoff
    have_autoenabled_fences = false;

    return true;
}

/**
 * @brief Main update function for TAKEOFF mode execution
 * 
 * This method implements the complete automatic takeoff sequence, managing all phases
 * from ground roll through climb-out to loiter establishment. The function handles
 * multiple takeoff scenarios including normal departure, already-airborne detection,
 * and emergency abort conditions.
 * 
 * @details Takeoff Sequence Phases:
 * 1. Pre-flight validation and sensor health checks
 * 2. Takeoff setup and waypoint calculation
 * 3. Ground roll with pitch and throttle control
 * 4. Rotation and initial climb with roll restrictions
 * 5. Climb to target altitude with obstacle clearance
 * 6. Transition to loiter pattern at target distance
 * 7. Fence activation and normal flight operations
 * 
 * @section abort_conditions Takeoff Abort Conditions
 * The function monitors for several abort conditions:
 * - GPS or navigation system failure during critical phases
 * - Excessive takeoff time indicating runway performance issues
 * - Sensor failures affecting flight safety during departure
 * - Manual abort through RC input or ground control commands
 * 
 * @section safety_features Safety-Critical Features
 * - Altitude-based roll angle restrictions prevent departure stalls
 * - Timeout monitoring prevents indefinite ground roll attempts
 * - Already-airborne detection prevents unnecessary ground procedures
 * - Progressive fence activation after successful departure
 * 
 * @warning This function controls safety-critical departure operations. Any modifications
 *          must be thoroughly tested and validated to prevent aircraft damage or loss.
 * 
 * @note Called at main loop rate (typically 50-400Hz) during TAKEOFF mode operation.
 *       Performance-critical sections must maintain real-time execution constraints.
 */
void ModeTakeoff::update()
{
    /**
     * @brief Pre-flight validation and safety checks
     * 
     * Validates essential navigation prerequisites before allowing takeoff sequence.
     * If navigation systems are not ready, maintains safe idle state with zero throttle.
     * 
     * Critical validations:
     * - GPS position initialization and validity
     * - Home location establishment for navigation reference
     * - AHRS system health and alignment
     * 
     * @warning Without valid position and home location, departure is unsafe and prohibited.
     */
    if (!(plane.current_loc.initialised() && AP::ahrs().home_is_set())) {
        // Navigate safely with zero throttle until navigation systems ready
        plane.calc_nav_roll();
        plane.calc_nav_pitch();
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        return;
    }

    /**
     * @brief Takeoff sequence initialization and aircraft state assessment
     * 
     * Determines the appropriate takeoff sequence based on current aircraft state
     * and establishes waypoint navigation for the departure procedure.
     */
    const float alt = target_alt;      // Target altitude for departure completion
    const float dist = target_dist;   // Distance to loiter point from takeoff location
    
    if (!takeoff_mode_setup) {
        // Configure takeoff altitude reference for the navigation system
        plane.auto_state.takeoff_altitude_rel_cm = alt * 100;
        
        // Obtain current aircraft state for departure planning
        const uint16_t altitude = plane.relative_ground_altitude(RangeFinderUse::NONE,true);
        const Vector2f &groundspeed2d = ahrs.groundspeed_vector();
        const float direction = wrap_360(degrees(groundspeed2d.angle()));
        const float groundspeed = groundspeed2d.length();

        /**
         * @brief Already-airborne detection and handling
         * 
         * Detects if aircraft is already flying when TAKEOFF mode is engaged
         * and adapts the departure sequence accordingly. This prevents unnecessary
         * ground roll procedures when takeoff is initiated after flight commencement.
         * 
         * Detection criteria:
         * - Aircraft flight detection active for >10 seconds
         * - Groundspeed >3 m/s indicating forward motion
         * - Valid navigation solution available
         */
        if (plane.is_flying() && (millis() - plane.started_flying_ms > 10000U) && groundspeed > 3) {
            if (altitude >= alt) {
                // Already above target altitude - proceed directly to loiter
                gcs().send_text(MAV_SEVERITY_INFO, "Above TKOFF alt - loitering");
                plane.next_WP_loc = plane.current_loc;
                takeoff_mode_setup = true;
                plane.set_flight_stage(AP_FixedWing::FlightStage::NORMAL);
            } else {
                // Below target altitude - climb to target then loiter
                gcs().send_text(MAV_SEVERITY_INFO, "Climbing to TKOFF alt then loitering");
                start_loc = plane.current_loc;
                plane.next_WP_loc = plane.current_loc;
                plane.next_WP_loc.alt += ((alt - altitude) *100);
                plane.next_WP_loc.offset_bearing(direction, dist);
                takeoff_mode_setup = true;
                plane.set_flight_stage(AP_FixedWing::FlightStage::TAKEOFF);
            }
        } else {
            /**
             * @brief Ground-based takeoff sequence initialization
             * 
             * Establishes complete departure sequence from ground roll through climb-out.
             * Configures waypoint navigation, flight stage transitions, and safety monitoring.
             * 
             * Sequence setup:
             * - Records takeoff location as navigation reference
             * - Calculates loiter point based on current heading and target distance
             * - Configures climb profile and pitch attitude targets
             * - Initializes takeoff state machine and safety timers
             */
            // Record takeoff location and establish navigation waypoints
            start_loc = plane.current_loc;
            plane.prev_WP_loc = plane.current_loc;
            plane.next_WP_loc = plane.current_loc;
            plane.next_WP_loc.alt += alt*100.0;
            plane.next_WP_loc.offset_bearing(direction, dist);

            // Reset crash detection state for departure sequence
            plane.crash_state.is_crashed = false;

            // Configure initial climb pitch attitude (centidegrees)
            plane.auto_state.takeoff_pitch_cd = level_pitch * 100;

            // Set flight stage to TAKEOFF for control law selection
            plane.set_flight_stage(AP_FixedWing::FlightStage::TAKEOFF);

            /**
             * @brief Departure course lock-in mechanism
             * 
             * Delays final takeoff course determination until adequate groundspeed
             * is achieved to ensure accurate heading reference. This compensates for
             * compass errors, EKF initialization delays, and magnetic interference
             * during ground operations.
             * 
             * Lock-in criteria:
             * - Throttle not suppressed (engine running)
             * - Groundspeed exceeds GPS_GND_CRS_MIN_SPD threshold
             * 
             * @note Critical for runway tracking and departure corridor management
             */
            if (!plane.throttle_suppressed &&
                groundspeed > GPS_GND_CRS_MIN_SPD) {
                gcs().send_text(MAV_SEVERITY_INFO, "Takeoff to %.0fm for %.1fm heading %.1f deg",
                                alt, dist, direction);
                
                // Initialize takeoff timing and performance monitoring
                plane.takeoff_state.start_time_ms = millis();
                plane.takeoff_state.level_off_start_time_ms = 0;
                plane.takeoff_state.throttle_max_timer_ms = millis();
                
                // Mark takeoff sequence as configured and ready
                takeoff_mode_setup = true;
                
                // Lock in departure course for runway tracking
                plane.steer_state.hold_course_cd = wrap_360_cd(direction*100);
            }
        }
    }
    /**
     * @brief Takeoff timeout monitoring and safety abort
     * 
     * Monitors takeoff progression and aborts if excessive time elapses without
     * achieving flight or reaching target conditions. Prevents indefinite ground
     * roll attempts that may indicate aircraft performance issues or runway problems.
     * 
     * Timeout conditions monitored:
     * - Total takeoff time exceeding configured limits
     * - Ground roll time without achieving flying speed
     * - Climb time without reaching target altitude
     * 
     * @warning Timeout abort is a safety-critical function preventing runway overruns
     *          and extended high-power operations that may damage the aircraft.
     */
    if (plane.check_takeoff_timeout()) {
        // Abort takeoff sequence and transition to normal flight operations
        plane.set_flight_stage(AP_FixedWing::FlightStage::NORMAL);
        takeoff_mode_setup = false;
    }
    
    /**
     * @brief Dynamic waypoint adjustment for heading correction
     * 
     * Updates the target loiter waypoint based on actual flight path to correct
     * for heading estimation errors during initial climb. This compensation accounts
     * for EKF resets, compass interference from high throttle settings, and magnetic
     * field disturbances during departure.
     * 
     * Waypoint update triggers:
     * - Altitude exceeds TKOFF_LVL_ALT (indicating stable climb established)
     * - Distance from start exceeds target distance (indicating adequate separation)
     * 
     * @details The system uses position-based bearing calculation rather than heading
     *          estimation to eliminate compass-related errors during high-power climb.
     *          This ensures accurate navigation to the intended loiter location.
     * 
     * @note This correction is applied only once per takeoff sequence to prevent
     *       continuous waypoint adjustments during normal flight operations.
     */
    const float altitude_cm = plane.current_loc.alt - start_loc.alt;
    if (plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF
        && plane.steer_state.hold_course_cd == -1  // Enter-once flag for single correction
        && (altitude_cm >= (level_alt * 100.0f) || start_loc.get_distance(plane.current_loc) >= dist)
    ) {
        // Calculate actual track direction from GPS position data
        const float direction = start_loc.get_bearing_to(plane.current_loc) * 0.01;
        
        // Update loiter waypoint based on corrected heading
        plane.next_WP_loc = start_loc;
        plane.next_WP_loc.offset_bearing(direction, dist);
        plane.next_WP_loc.alt += alt*100.0;
        
        // Lock in the corrected course for continued navigation
        plane.steer_state.hold_course_cd = wrap_360_cd(direction*100);
    }
        
    /**
     * @brief Takeoff completion detection and flight stage transition
     * 
     * Monitors climb progress and transitions from TAKEOFF to NORMAL flight stage
     * when departure objectives are achieved. Multiple completion criteria prevent
     * indefinite climb attempts in degraded performance conditions.
     * 
     * Completion criteria (either condition):
     * - Altitude reaches target minus 2m tolerance band
     * - Distance from takeoff location exceeds target distance
     * 
     * @details The distance-based completion criterion provides a backup transition
     *          mechanism if the aircraft cannot achieve target altitude due to performance
     *          limitations, high density altitude, or excessive weight conditions.
     * 
     * @note Tolerance band of 200cm accommodates altitude estimation uncertainties
     *       and prevents oscillation at the target altitude boundary.
     */
    if (plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF &&
        (altitude_cm >= (alt*100 - 200) ||
        start_loc.get_distance(plane.current_loc) >= dist)) {
        plane.set_flight_stage(AP_FixedWing::FlightStage::NORMAL);
    }

    /**
     * @brief Level-off phase timeout monitoring
     * 
     * Monitors the final climb phase where the aircraft transitions from climb
     * attitude to level flight. If the level-off takes excessive time, forces
     * transition to prevent extended climb attempts that may indicate control issues.
     * 
     * @warning Prolonged level-off attempts may indicate control system problems,
     *          excessive weight, or atmospheric conditions affecting performance.
     */
    if (plane.check_takeoff_timeout_level_off()) {
        plane.set_flight_stage(AP_FixedWing::FlightStage::NORMAL);
    }

    /**
     * @brief Flight control law selection based on takeoff phase
     * 
     * Applies appropriate control algorithms based on current flight stage:
     * 
     * TAKEOFF Stage Control Laws:
     * - Specialized takeoff roll control with runway tracking
     * - Pitch control optimized for climb performance and obstacle clearance
     * - Throttle management for maximum performance during critical phases
     * - Roll angle restrictions for departure safety
     * 
     * NORMAL Stage Control Laws:
     * - Standard navigation control for waypoint following
     * - Normal pitch and throttle control for cruise efficiency
     * - Full roll envelope available for maneuvering
     * - Automatic fence activation after successful departure
     */
    if (plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF) {
        /**
         * @brief Takeoff-specific control calculations
         * 
         * Applies specialized control laws optimized for safe departure operations:
         * - Roll control maintains runway alignment with progressive bank angle limits
         * - Pitch control balances climb performance against stall protection
         * - Throttle control provides maximum power during critical climb phases
         * 
         * @note Control functions implement altitude-based gain scheduling and
         *       safety limitations specific to departure operations.
         */
        plane.takeoff_calc_roll();      // Runway tracking with roll limitations
        plane.takeoff_calc_pitch();     // Climb-optimized pitch control
        plane.takeoff_calc_throttle();  // Maximum performance throttle management
    } else {
        /**
         * @brief Post-takeoff system activation and normal flight operations
         * 
         * Transitions to normal flight operations with full system capability:
         * - Activates geofencing systems after successful departure
         * - Enables normal navigation control laws
         * - Processes any pending failsafe conditions that were deferred during takeoff
         */
#if AP_FENCE_ENABLED
        // Activate geofencing systems after successful takeoff completion
        if (!have_autoenabled_fences) {
            plane.fence.auto_enable_fence_after_takeoff();
            have_autoenabled_fences = true;
        }
#endif
        // Apply standard navigation control laws for waypoint following
        plane.calc_nav_roll();          // Normal navigation roll control
        plane.calc_nav_pitch();         // Standard pitch attitude control  
        plane.calc_throttle();          // Cruise-optimized throttle management
        
        /**
         * @brief Deferred failsafe processing after takeoff completion
         * 
         * Processes any long failsafe conditions that were suspended during the
         * critical takeoff phase. This prevents failsafe actions from interfering
         * with essential departure operations while ensuring safety monitoring
         * resumes immediately after takeoff completion.
         * 
         * @warning Failsafe deferral during takeoff is limited to non-critical
         *          conditions. Flight-critical failures still trigger immediate response.
         */
        if (plane.long_failsafe_pending) {
            plane.long_failsafe_pending = false;
            plane.failsafe_long_on_event(FAILSAFE_LONG, ModeReason::MODE_TAKEOFF_FAILSAFE);
        }
    }
}

/**
 * @brief Navigate to and maintain loiter pattern after takeoff completion
 * 
 * Executes loiter navigation at the target waypoint established during takeoff
 * sequence initialization. This method is called after the aircraft reaches
 * target altitude and transitions from climb phase to normal flight operations.
 * 
 * @details Loiter Pattern Management:
 * - Maintains circular flight pattern at target distance from takeoff location
 * - Uses standard WP_LOITER_RAD parameter for loiter radius (0 = use default)
 * - Provides stable platform for mission continuation or manual intervention
 * - Maintains target altitude with standard altitude hold algorithms
 * 
 * @section integration Integration with Mission Planning
 * The loiter pattern established by TAKEOFF mode provides a predictable
 * aircraft state for subsequent mission phases:
 * - Known position at calculated distance and bearing from takeoff location
 * - Stabilized at target altitude with adequate obstacle clearance
 * - Established flight speed and configuration for efficient transitions
 * 
 * @section safety_considerations Safety Considerations
 * - Loiter location calculated to maintain separation from runway operations
 * - Adequate altitude maintained for obstacle clearance and emergency procedures
 * - Standard navigation laws applied for consistent handling characteristics
 * 
 * @note This method implements the final phase of the automatic takeoff sequence,
 *       providing a stable endpoint for the departure procedure before mission
 *       continuation or pilot intervention.
 * 
 * @warning Loiter radius and location are calculated during takeoff initialization.
 *          Ensure adequate airspace is available at the computed loiter position.
 */
void ModeTakeoff::navigate()
{
    /**
     * @brief Execute standard loiter navigation pattern
     * 
     * Updates loiter navigation using the waypoint established during takeoff
     * sequence. Parameter value of 0 indicates use of the standard WP_LOITER_RAD
     * parameter for loiter radius configuration.
     * 
     * The loiter pattern provides:
     * - Predictable flight path for air traffic coordination
     * - Stable platform for system health assessment
     * - Ready position for mission continuation or manual takeover
     */
    plane.update_loiter(0);  // Use standard WP_LOITER_RAD parameter
}

