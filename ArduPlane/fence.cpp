/**
 * @file fence.cpp
 * @brief ArduPlane Geofence System Integration
 * 
 * @details This module provides comprehensive geofence boundary enforcement for ArduPlane,
 *          integrating the AC_Fence library with the main flight control system. The geofence
 *          system implements multiple layers of safety including circular, polygonal, and
 *          altitude boundaries with configurable breach response actions.
 * 
 * @section fence_overview System Overview
 * 
 * The ArduPlane geofence system provides multi-layer boundary protection:
 * - **Circular Fence**: Simple radius-based boundary around home or rally points
 * - **Polygon Fence**: Complex multi-point inclusion/exclusion boundaries
 * - **Altitude Fence**: Minimum and maximum altitude constraints
 * - **Manual Recovery**: Pilot override capabilities during fence breaches
 * 
 * @section fence_safety Safety Architecture
 * 
 * Critical safety features implemented:
 * - **Dual-rate monitoring**: Async checks at 3Hz with main loop integration
 * - **Landing sequence protection**: Fence disabled during final approach
 * - **Emergency override**: Manual pilot control always available
 * - **Failsafe integration**: Coordinated response with other safety systems
 * 
 * @section fence_actions Breach Response Actions
 * 
 * Configurable response actions upon fence violation:
 * - **REPORT_ONLY**: Log breach without control intervention
 * - **RTL_AND_LAND**: Return to launch with automatic landing
 * - **AUTOLAND_OR_RTL**: Attempt autoland, fallback to RTL
 * - **GUIDED**: Navigate to predetermined safe return point
 * - **GUIDED_THROTTLE_PASS**: Return with manual throttle control
 * 
 * @section fence_integration System Integration
 * 
 * Integration points with flight systems:
 * - **Mission Planning**: Coordinate with waypoint navigation
 * - **Flight Modes**: Seamless integration with all autonomous modes
 * - **Failsafe System**: Hierarchical priority with other safety mechanisms
 * - **Manual Control**: Stick mixing limitations during recovery
 * 
 * @warning Fence parameters must be carefully configured for vehicle performance.
 *          Inadequate fence boundaries may result in aggressive recovery maneuvers.
 * 
 * @note This implementation requires AC_Fence library and is only active when
 *       AP_FENCE_ENABLED is defined at compile time.
 * 
 * Source: ArduPlane/fence.cpp
 * Dependencies: AC_Fence library, ArduPlane core systems
 * Author: ArduPilot Development Team
 * 
 * @see AC_Fence library documentation for parameter configuration
 * @see ArduPlane failsafe documentation for integration details
 */

#include "Plane.h"

// Code to integrate AC_Fence library with main ArduPlane code

#if AP_FENCE_ENABLED

/**
 * @section fence_data_structures Core Data Structures
 * 
 * @subsection fence_breaches_struct Fence Breach Tracking Structure
 * 
 * The fence system utilizes a specialized data structure to coordinate between
 * asynchronous monitoring and main loop processing:
 * 
 * ```cpp
 * struct {
 *     uint32_t last_check_ms;    // Timestamp of last fence evaluation
 *     uint16_t new_breaches;     // Bitmask of newly detected violations  
 *     bool have_updates;         // Flag indicating pending breach updates
 * } fence_breaches;
 * ```
 * 
 * @subsection fence_breach_bitmask Breach Type Encoding
 * 
 * Fence violations are encoded as bitmask values:
 * - **Bit 0**: Maximum altitude fence breach
 * - **Bit 1**: Minimum altitude fence breach  
 * - **Bit 2**: Circular fence boundary breach
 * - **Bit 3**: Polygon fence inclusion violation
 * - **Bit 4**: Polygon fence exclusion violation
 * 
 * @subsection fence_configuration Configuration Parameters
 * 
 * Key fence parameters affecting system behavior:
 * - **FENCE_ENABLE**: Master fence enable/disable control
 * - **FENCE_ACTION**: Breach response action selection
 * - **FENCE_ALT_MAX**: Maximum altitude boundary (meters)
 * - **FENCE_ALT_MIN**: Minimum altitude boundary (meters)
 * - **FENCE_RADIUS**: Circular fence radius (meters)
 * - **FENCE_MARGIN**: Safety margin for breach detection (meters)
 * - **FENCE_RET_ALT**: Return altitude for guided recovery (meters)
 * - **FENCE_RET_RALLY**: Use rally points for return navigation
 * 
 * @subsection fence_mission_integration Mission Planning Integration
 * 
 * The fence system coordinates with ArduPlane mission planning:
 * - **Waypoint Validation**: Ensures mission waypoints remain within boundaries
 * - **Landing Sequence**: Disables fence during final approach phases
 * - **Rally Point Integration**: Uses rally points for optimal return routing
 * - **Terrain Following**: Considers terrain data for altitude fence calculations
 * 
 * @warning Fence boundary configuration must account for vehicle performance
 *          characteristics including turn radius, climb/descent rates, and
 *          response time to prevent boundary violations during normal operation.
 */

/**
 * @brief Asynchronous geofence boundary monitoring and breach detection
 * 
 * @details This function performs high-frequency fence monitoring at 3Hz rate to detect
 *          boundary violations across all configured fence types. It operates asynchronously
 *          from the main control loop to ensure consistent monitoring without impacting
 *          real-time flight control performance.
 * 
 * The monitoring system implements intelligent rate limiting and state management:
 * - Updates limited to 3Hz (333ms intervals) to balance safety and performance
 * - Prevents multiple simultaneous checks when main loop is processing breaches  
 * - Considers flight phase and arming state for appropriate fence enforcement
 * - Coordinates with landing sequence detection for safe approach procedures
 * 
 * @section fence_detection Breach Detection Logic
 * 
 * Multi-layer fence violation detection:
 * - **Circular Fence**: Distance from home/rally points compared to radius
 * - **Polygon Fence**: Point-in-polygon algorithms for complex boundaries
 * - **Altitude Fence**: Absolute and relative altitude limit checking
 * - **Manual Override**: Pilot control authority during active breaches
 * 
 * @section fence_states Flight State Considerations
 * 
 * The system adapts fence enforcement based on current flight conditions:
 * - **Landing Sequence**: Fence checking disabled during final approach
 * - **VTOL Operations**: QuadPlane-specific landing mode detection
 * - **Mission Context**: Coordination with active land mission commands
 * - **Arming State**: Different enforcement for armed vs disarmed states
 * 
 * @note This function is called from the 1kHz IO callback but internally
 *       rate-limits to 3Hz updates to maintain system performance
 * 
 * @warning Modifications to this function must preserve the rate limiting
 *          mechanism to prevent excessive computational load
 * 
 * @post Sets fence_breaches.new_breaches with bitmask of detected violations
 * @post Updates fence_breaches.have_updates flag for main loop processing
 * 
 * Source: ArduPlane/fence.cpp:fence_checks_async()
 * Called from: 1kHz IO callback scheduler
 * Integration: Main loop via fence_check() function
 */
void Plane::fence_checks_async()
{
    const uint32_t now = AP_HAL::millis();

    if (!AP_HAL::timeout_expired(fence_breaches.last_check_ms, now, 333U)) { // 3Hz update rate
        return;
    }

    if (fence_breaches.have_updates) {
        return; // wait for the main loop to pick up the new breaches before checking again
    }

    // Update monitoring timestamp for rate limiting control
    fence_breaches.last_check_ms = now;
    
    // Capture current breach state before new check for comparison
    // Used to detect breach resolution (transition from breached to clear)
    orig_breaches = fence.get_breaches();
    
    // Cache arming state for efficient repeated access in landing detection
    const bool armed = arming.is_armed();

    // Determine current mission command ID for landing sequence detection
    uint16_t mission_id = plane.mission.get_current_nav_cmd().id;
    
    // Comprehensive landing/landed state detection for fence enforcement
    // Fence checking is disabled during landing to prevent interference with approach
    bool landing_or_landed = plane.flight_stage == AP_FixedWing::FlightStage::LAND  // Fixed-wing landing phase
                         || !armed                                                   // Disarmed on ground
#if HAL_QUADPLANE_ENABLED
                         || control_mode->mode_number() == Mode::Number::QLAND      // QuadPlane land mode
                         || quadplane.in_vtol_land_descent()                        // VTOL descent phase
#endif
                         || (plane.is_land_command(mission_id) && plane.mission.state() == AP_Mission::MISSION_RUNNING); // Active land mission

    // Execute fence boundary checking with landing override
    // Returns bitmask of fence types that are currently breached
    fence_breaches.new_breaches = fence.check(landing_or_landed);
    
    // Signal main loop that new breach data is available for processing
    // This flag prevents multiple async checks while main loop processes results
    fence_breaches.have_updates = true;
}

/**
 * @brief Main geofence breach processing and response coordination
 * 
 * @details This function serves as the primary fence violation handler, processing
 *          breach detection results from fence_checks_async() and coordinating
 *          appropriate recovery responses. It implements a comprehensive state machine
 *          for fence breach management with safety-critical decision making.
 * 
 * The function manages multiple operational phases:
 * - **State Reset Logic**: Clears fence breach history upon safe conditions
 * - **Breach Response**: Executes configured actions for new violations  
 * - **Recovery Coordination**: Manages transition back to normal operation
 * - **Safety Interlocks**: Prevents unsafe operations during critical phases
 * 
 * @section fence_recovery Breach Recovery State Machine
 * 
 * Recovery state transitions based on vehicle and fence status:
 * ```
 * Normal Operation → Breach Detected → Action Executed → Recovery → Normal
 *                 ↓                  ↓                ↓
 *              Log Event         Execute Action   Monitor Progress
 * ```
 * 
 * @section fence_actions Supported Recovery Actions
 * 
 * Configurable responses to fence violations:
 * - **REPORT_ONLY**: Breach logging without flight control intervention
 * - **RTL_AND_LAND**: Autonomous return to launch with landing sequence
 * - **AUTOLAND_OR_RTL**: Attempt autoland, fallback to RTL if not available
 * - **GUIDED**: Navigate to safe return point with altitude management  
 * - **GUIDED_THROTTLE_PASS**: Return navigation with manual throttle control
 * 
 * @section fence_safety Safety Critical Features
 * 
 * Multiple safety layers prevent unsafe recovery actions:
 * - **Landing Protection**: No fence action during expected impact phase
 * - **Recovery Lockout**: Prevents repeated triggering during active recovery
 * - **Mode Reasoning**: Tracks fence-related mode changes for state management
 * - **Altitude Management**: Intelligent altitude selection for return routes
 * 
 * @section fence_integration Mission Integration
 * 
 * Coordination with autonomous mission execution:
 * - **Landing Sequence**: Disables fence during active landing approaches
 * - **Rally Points**: Uses rally points for guided return when configured
 * - **Home Fallback**: Safe home return when fence return point unavailable
 * - **Terrain Awareness**: Altitude management considers terrain data
 * 
 * @warning Landing sequence detection is critical - fence actions during
 *          final approach can cause dangerous go-around maneuvers
 * 
 * @warning Fence actions in AUTOLAND mode are disabled to prevent conflicts
 *          with precision landing sequences
 * 
 * @note This function operates at main loop rate and must complete
 *       deterministically to maintain real-time flight control
 * 
 * @pre Requires fence_breaches.have_updates = true from async monitoring
 * @post Executes appropriate recovery action or clears breach flags
 * @post Updates mode_reason tracking for state machine management
 * 
 * Source: ArduPlane/fence.cpp:fence_check()
 * Called from: Main flight control loop
 * Dependencies: AC_Fence library, mode switching, guided navigation
 */
void Plane::fence_check()
{
    if (!fence_breaches.have_updates) {
        return;
    }
    /*
      if we are either disarmed or we are currently not in breach and
      we are not flying then clear the state associated with the
      previous mode breach handling. This allows the fence state
      machine to reset at the end of a fence breach action such as an
      RTL and autoland
     */
    const bool armed = arming.is_armed();

    if (plane.previous_mode_reason == ModeReason::FENCE_BREACHED) {
        if (!armed || ((fence_breaches.new_breaches == 0 && orig_breaches == 0) && !plane.is_flying())) {
            plane.previous_mode_reason = ModeReason::FENCE_REENABLE;
        }
    }

    if (!fence.enabled()) {
        // Switch back to the chosen control mode if still in
        // GUIDED to the return point
        switch(fence.get_action()) {
            case AC_Fence::Action::GUIDED:
            case AC_Fence::Action::GUIDED_THROTTLE_PASS:
            case AC_Fence::Action::RTL_AND_LAND:
            case AC_Fence::Action::AUTOLAND_OR_RTL:
                if (plane.control_mode_reason == ModeReason::FENCE_BREACHED &&
                    control_mode->is_guided_mode()) {
                    set_mode(*previous_mode, ModeReason::FENCE_RETURN_PREVIOUS_MODE);
                }
                break;
            default:
                // No returning to a previous mode, unless our action allows it
                break;
        }
        /*
          clear mode reasons if they are FENCE_BREACHED to allow AUX
          switch fence disable/enable to re-enable the fence after a breach
         */
        if (plane.previous_mode_reason == ModeReason::FENCE_BREACHED) {
            plane.previous_mode_reason = ModeReason::FENCE_REENABLE;
        }
        if (plane.control_mode_reason == ModeReason::FENCE_BREACHED) {
            plane.control_mode_reason = ModeReason::FENCE_REENABLE;
        }
        goto fence_check_complete;
    }

    // we still don't do anything when disarmed, but we do check for fence breaches.
    // fence pre-arm check actually checks if any fence has been breached
    // that's not ever going to be true if we don't call check on AP_Fence while disarmed
    if (!armed) {
        goto fence_check_complete;
    }

    // Never trigger a fence breach in the final stage of landing
    if (landing.is_expecting_impact()) {
        goto fence_check_complete;
    }

    if (in_fence_recovery()) {
        // we have already triggered, don't trigger again until the
        // user disables/re-enables using the fence channel switch
        goto fence_check_complete;
    }

    if (fence_breaches.new_breaches) {
        fence.print_fence_message("breached", fence_breaches.new_breaches);

        // if the user wants some kind of response and motors are armed
        const auto fence_act = fence.get_action();
        switch (fence_act) {
        case AC_Fence::Action::REPORT_ONLY:
            break;

        case AC_Fence::Action::ALWAYS_LAND:
        case AC_Fence::Action::SMART_RTL:
        case AC_Fence::Action::SMART_RTL_OR_LAND:
        case AC_Fence::Action::BRAKE:
            // invalid enumeration value for Plane
            break;

        case AC_Fence::Action::AUTOLAND_OR_RTL:
        case AC_Fence::Action::RTL_AND_LAND:
            if (control_mode == &mode_auto &&
                mission.get_in_landing_sequence_flag() &&
                (g.rtl_autoland == RtlAutoland::RTL_THEN_DO_LAND_START ||
                    g.rtl_autoland == RtlAutoland::RTL_IMMEDIATE_DO_LAND_START)) {
                // already landing
                goto fence_check_complete;
            }
#if MODE_AUTOLAND_ENABLED
            if (control_mode == &mode_autoland) {
                // Already landing
                return;
            }
            if ((fence_act == AC_Fence::Action::AUTOLAND_OR_RTL) && set_mode(mode_autoland, ModeReason::FENCE_BREACHED)) {
                break;
            }
#endif
            set_mode(mode_rtl, ModeReason::FENCE_BREACHED);
            break;

        case AC_Fence::Action::GUIDED:
        case AC_Fence::Action::GUIDED_THROTTLE_PASS:
            // Switch to GUIDED mode for autonomous navigation to safe return point
            set_mode(mode_guided, ModeReason::FENCE_BREACHED);

            Location loc;
            
            // Determine optimal return destination: rally point vs fence return point
            if (fence.get_return_rally() != 0) {
                // Use rally point system for intelligent return routing
                // Selects closest rally point or home based on distance and RTL altitude
                loc = calc_best_rally_or_home_location(current_loc, get_RTL_altitude_cm());
            } else {
                // Configure return to specific fence return point with altitude management
                
                // Altitude selection priority: configured return altitude > midpoint > RTL default
                if (fence.get_return_altitude() > 0) {
                    // Use explicitly configured fence return altitude
                    loc.set_alt_cm(home.alt + 100.0 * fence.get_return_altitude(),
                                   Location::AltFrame::ABSOLUTE);
                } else if (fence.get_safe_alt_min() >= fence.get_safe_alt_max()) {
                    // Invalid fence altitude configuration - fallback to RTL altitude
                    // This prevents altitude calculation errors when fence limits are misconfigured
                    loc.set_alt_cm(home.alt + g.RTL_altitude*100,
                                   Location::AltFrame::ABSOLUTE);
                } else {
                    // Calculate safe return altitude as midpoint between fence limits
                    // Provides reasonable altitude that respects both upper and lower boundaries
                    loc.set_alt_cm(home.alt + 100.0f * (fence.get_safe_alt_min() + fence.get_safe_alt_max()) / 2,
                                   Location::AltFrame::ABSOLUTE);
                }

                // Horizontal return point determination with fallback logic
                Vector2l return_point;
                if(fence.polyfence().get_return_point(return_point)) {
                    // Use polygon fence return point when available
                    // This is typically the centroid of inclusion fence or safe zone
                    loc.lat = return_point[0];
                    loc.lng = return_point[1];
                } else {
                    // Fallback to home location for safety
                    // Occurs when only exclusion fences are configured without inclusion zones
                    // Home is always considered a safe return destination
                    loc.lat = home.lat;
                    loc.lng = home.lng;
                }
            }

            // Configure terrain-aware altitude if terrain data is available
            // This ensures return altitude respects ground elevation changes
            setup_terrain_target_alt(loc);
            
            // Set the calculated return point as the guided mode destination  
            // This initiates autonomous navigation to the safe return location
            set_guided_WP(loc);

            // Enable manual throttle control for GUIDED_THROTTLE_PASS action
            // Allows pilot throttle authority while maintaining autonomous navigation
            if (fence.get_action() == AC_Fence::Action::GUIDED_THROTTLE_PASS) {
                guided_throttle_passthru = true;
            }
            break;
        }

        // Log fence breach event with specific violation bitmask for analysis
        // Critical for post-flight analysis and safety system validation
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode(fence_breaches.new_breaches));
        
    } else if (orig_breaches && fence.get_breaches() == 0) {
        // Fence breach resolution detected - vehicle has returned to safe boundaries
        // Notify ground control station of successful fence recovery
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Fence breach cleared");
        
        // Log breach resolution for safety system analysis and validation
        // Enables tracking of fence recovery effectiveness and timing
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode::ERROR_RESOLVED);
    }

fence_check_complete:
    fence_breaches.have_updates = false;
}

/**
 * @brief Determine pilot stick mixing authority during fence breach recovery
 * 
 * @details This function implements critical safety logic that controls whether
 *          manual pilot inputs should be mixed with autonomous fence recovery
 *          commands. It prevents pilot interference during active fence recovery
 *          while maintaining ultimate pilot authority for emergency situations.
 * 
 * The stick mixing decision considers multiple safety factors:
 * - **Fence Status**: Active fence system with current boundary violations
 * - **Recovery State**: Whether vehicle is actively executing fence recovery
 * - **Pilot Authority**: Balance between automation and manual control
 * - **Safety Override**: Emergency manual control always available
 * 
 * @section fence_mixing_logic Stick Mixing Logic
 * 
 * Decision matrix for pilot input authority:
 * ```
 * Fence Enabled AND Active Breach AND In Recovery → No Stick Mixing
 * All Other Conditions                           → Normal Stick Mixing
 * ```
 * 
 * @section fence_safety_rationale Safety Rationale
 * 
 * Limiting stick mixing during fence recovery prevents:
 * - **Recovery Interference**: Pilot inputs conflicting with return navigation
 * - **Boundary Re-entry**: Manual control leading back into fence violation
 * - **Oscillatory Behavior**: Competing commands causing unstable flight
 * - **Mission Disruption**: Unintended deviation from recovery procedures
 * 
 * @section fence_emergency_override Emergency Override Capability
 * 
 * Pilot retains ultimate authority through:
 * - **Mode Switch**: Direct mode change to manual control modes
 * - **Fence Disable**: RC channel fence enable/disable functionality  
 * - **Throttle Override**: Emergency throttle control in GUIDED_THROTTLE_PASS
 * - **Failsafe Priority**: Higher-level failsafes can override fence recovery
 * 
 * @return true if manual stick inputs should be mixed with autonomous commands
 * @return false if stick mixing should be disabled during fence recovery
 * 
 * @note This function is called during control surface mixing to determine
 *       the appropriate blend of manual and autonomous commands
 * 
 * @warning Disabling stick mixing removes immediate pilot control authority.
 *          Ensure emergency override methods remain available to the pilot.
 * 
 * @see in_fence_recovery() for recovery state determination logic
 * @see fence.enabled() and fence.get_breaches() for fence status
 * 
 * Source: ArduPlane/fence.cpp:fence_stickmixing()
 * Called from: Control surface mixing during stick input processing
 * Integration: Flight control mixing algorithms, pilot input processing
 */
bool Plane::fence_stickmixing(void) const
{
    if (fence.enabled() &&
        fence.get_breaches() &&
        in_fence_recovery())
    {
        // don't mix in user input
        return false;
    }
    // normal mixing rules
    return true;
}

/**
 * @brief Determine if vehicle is currently executing fence breach recovery
 * 
 * @details This function implements sophisticated state detection logic to determine
 *          whether the aircraft is actively performing fence breach recovery operations.
 *          It considers multiple factors including flight mode history, mode switching
 *          reasons, and current operational context to provide accurate recovery status.
 * 
 * The recovery detection considers complex state transitions:
 * - **Mode Change History**: Tracks whether modes were entered due to fence breach
 * - **Landing Sequence Logic**: Handles special cases during autonomous landing
 * - **Mission Context**: Differentiates between user-commanded and fence-triggered actions
 * - **Completion States**: Detects when fence recovery transitions to other operations
 * 
 * @section fence_recovery_states Recovery State Detection
 * 
 * Multiple criteria determine active fence recovery:
 * - **Current Mode Breach**: Present flight mode entered due to fence violation
 * - **Previous Mode Breach**: Prior mode was fence-triggered with continuation  
 * - **Completion Transitions**: Mode changes indicating successful fence recovery
 * - **Landing Sequence**: Special handling for RTL-to-landing transitions
 * 
 * @section fence_auto_mode_logic AUTO Mode Special Cases
 * 
 * In AUTO mode, recovery detection includes additional checks:
 * - **Landing Sequence Flag**: User may change waypoints outside landing sequence
 * - **Mission Modification**: Distinguishes user mission changes from fence recovery
 * - **Waypoint Context**: Ensures recovery detection only during fence-related navigation
 * 
 * @section fence_completion_detection Recovery Completion States
 * 
 * Recovery completion detected through specific mode transition reasons:
 * - **RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL**: RTL completed, transitioning to VTOL land
 * - **RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND**: RTL completed, starting autoland
 * - **QRTL_INSTEAD_OF_RTL**: QuadPlane RTL selected over fixed-wing RTL
 * - **QLAND_INSTEAD_OF_RTL**: Direct QuadPlane landing instead of RTL
 * 
 * @section fence_state_machine Recovery State Machine
 * 
 * ```
 * Normal → Fence Breach → Recovery Active → Recovery Complete → Normal
 *       ↓              ↓                 ↓                  ↓
 *   No Recovery    Current Mode      Previous Mode      No Recovery  
 *                    Breach           Breach & Complete
 * ```
 * 
 * @return true if vehicle is actively executing fence breach recovery procedures
 * @return false if vehicle is in normal operation or recovery has completed
 * 
 * @note This function is critical for determining stick mixing authority and
 *       preventing premature recovery cancellation
 * 
 * @warning Incorrect recovery detection can lead to premature pilot control
 *          restoration or inappropriate fence re-triggering
 * 
 * @see fence_stickmixing() for stick mixing authority determination
 * @see ModeReason enumeration for mode change tracking
 * @see mission.get_in_landing_sequence_flag() for landing sequence detection
 * 
 * Source: ArduPlane/fence.cpp:in_fence_recovery()
 * Called from: Fence system state checking, stick mixing authority
 * Integration: Flight mode management, fence breach response system
 */
bool Plane::in_fence_recovery() const
{
    if (control_mode == &mode_auto && !mission.get_in_landing_sequence_flag()) {
        // the user may have changed target WP to be outside the
        // landing sequence
        return false;
    }
    const bool current_mode_breach = plane.control_mode_reason == ModeReason::FENCE_BREACHED;
    const bool previous_mode_breach = plane.previous_mode_reason ==  ModeReason::FENCE_BREACHED;
    const bool previous_mode_complete = (plane.control_mode_reason == ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL) ||
                                        (plane.control_mode_reason == ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND) ||
                                        (plane.control_mode_reason == ModeReason::QRTL_INSTEAD_OF_RTL) ||
                                        (plane.control_mode_reason == ModeReason::QLAND_INSTEAD_OF_RTL);

    return current_mode_breach || (previous_mode_breach && previous_mode_complete);
}

/**
 * @section fence_safety_guidelines Safety Guidelines and Best Practices
 * 
 * @subsection fence_configuration_safety Configuration Safety Requirements
 * 
 * Critical safety considerations for fence configuration:
 * 
 * **Boundary Sizing**:
 * - Ensure fence boundaries account for vehicle turn radius at operating speed
 * - Allow sufficient margin for wind conditions and navigation accuracy
 * - Consider climb/descent performance when setting altitude limits
 * - Test fence boundaries in simulation before field deployment
 * 
 * **Return Point Selection**:
 * - Verify return points are clear of obstacles and within operational limits
 * - Ensure return altitude provides terrain clearance along entire route
 * - Configure rally points for optimal return routing in complex terrain
 * - Validate return routes do not cross exclusion zones
 * 
 * **Action Selection Guidelines**:
 * - Use REPORT_ONLY for initial testing and boundary validation
 * - Consider GUIDED_THROTTLE_PASS for situations requiring pilot throttle control
 * - Ensure RTL_AND_LAND has adequate fuel for return and landing sequence
 * - Test all configured actions in simulation before operational use
 * 
 * @subsection fence_operational_safety Operational Safety Procedures
 * 
 * **Pre-flight Verification**:
 * - Verify fence boundaries are appropriate for planned mission
 * - Check fence enable status and action configuration
 * - Validate return point accessibility and safety
 * - Confirm adequate fuel for worst-case fence recovery scenario
 * 
 * **In-flight Monitoring**:
 * - Monitor fence status through ground control station displays
 * - Maintain awareness of aircraft position relative to boundaries
 * - Be prepared for immediate manual override if necessary
 * - Monitor fuel consumption during fence recovery operations
 * 
 * **Emergency Procedures**:
 * - Mode switch to manual control overrides fence recovery
 * - RC fence channel provides immediate fence enable/disable
 * - Throttle authority maintained in GUIDED_THROTTLE_PASS mode
 * - Emergency landing procedures take precedence over fence actions
 * 
 * @subsection fence_integration_safety System Integration Safety
 * 
 * **Failsafe Coordination**:
 * - Fence actions coordinate with battery, radio, and GCS failsafes
 * - Higher priority failsafes can override fence recovery actions
 * - Fence system respects critical phases like final landing approach
 * - Multiple simultaneous failsafes are handled with appropriate priority
 * 
 * **Mission Integration**:
 * - Fence system automatically coordinates with waypoint navigation
 * - Landing sequences disable fence to prevent approach interference
 * - Mission changes during fence recovery require careful evaluation
 * - Terrain following systems respect fence altitude boundaries
 * 
 * @warning Always maintain pilot proficiency in manual flight modes for
 *          emergency situations where fence recovery may not be appropriate.
 * 
 * @warning Fence boundaries must be thoroughly tested in simulation and
 *          safe environments before operational deployment.
 * 
 * @note This implementation is designed for fixed-wing aircraft and includes
 *       special provisions for QuadPlane VTOL operations when enabled.
 * 
 * @see ArduPlane Parameter Reference for complete fence configuration options
 * @see ArduPlane Failsafe Documentation for integration with other safety systems  
 * @see AC_Fence Library Documentation for underlying fence algorithm details
 */

#endif
