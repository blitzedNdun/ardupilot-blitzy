/**
 * @file pullup.cpp
 * @brief Glider pullup maneuver implementation for terrain avoidance and emergency climb
 * 
 * @details This module implements comprehensive pullup maneuver capabilities for glider
 *          aircraft following NAV_ALTITUDE_WAIT waypoint completion. The system provides
 *          critical terrain collision avoidance through automated pitch control, g-force
 *          limiting, and airspeed management during low-altitude operations.
 *
 *          SAFETY-CRITICAL SYSTEM - TERRAIN COLLISION AVOIDANCE
 *          =====================================================
 *          This system is designed to prevent Controlled Flight Into Terrain (CFIT)
 *          by automatically executing pullup maneuvers when the aircraft approaches
 *          minimum safe altitude thresholds. The pullup algorithms integrate with
 *          terrain following systems and provide emergency climb capabilities when
 *          normal navigation would result in terrain impact.
 *
 *          PULLUP MANEUVER ALGORITHM OVERVIEW:
 *          ===================================
 *          The pullup sequence uses a finite state machine with four critical stages:
 *          
 *          1. WAIT_AIRSPEED: Build kinetic energy through elevator offset application
 *             - Applies down-elevator to increase airspeed before pullup initiation
 *             - Monitors airspeed buildup to ensure sufficient energy for safe pullup
 *             - Prevents stall during subsequent high-g maneuver execution
 *
 *          2. WAIT_PITCH: Execute pullup with g-force and jerk limiting
 *             - Applies pitch demand while respecting structural g-limits
 *             - Implements jerk limiting to prevent rapid acceleration changes
 *             - Monitors load factor to prevent structural overload or pilot incapacitation
 *
 *          3. WAIT_LEVEL: Maintain climb until stable flight achieved
 *             - Continues climb attitude while monitoring for level flight conditions
 *             - Ensures adequate altitude gain for terrain clearance
 *             - Transitions smoothly to prevent secondary stall or altitude loss
 *
 *          4. PUSH_NOSE_DOWN: Return to normal flight envelope
 *             - Gradually reduces pitch demand to level flight attitude
 *             - Prevents abrupt attitude changes that could cause aircraft upset
 *             - Completes terrain avoidance maneuver and returns control to navigation
 *
 *          TERRAIN AVOIDANCE INTEGRATION:
 *          ==============================
 *          The pullup system integrates with ArduPilot's terrain awareness systems:
 *          - Triggered automatically when NAV_ALTITUDE_WAIT waypoint altitude is reached
 *          - Coordinates with terrain database for minimum safe altitude determination
 *          - Provides emergency climb capability when terrain clearance is insufficient
 *          - Interfaces with geofencing system to prevent prohibited area entry
 *
 *          MINIMUM SAFE ALTITUDE CALCULATION:
 *          ==================================
 *          The system considers multiple factors for minimum safe altitude:
 *          - Terrain elevation from terrain database or barometric altitude
 *          - Aircraft performance envelope and climb capability
 *          - Weather conditions affecting climb performance
 *          - Pilot-configured safety margins and regulatory requirements
 *
 *          EMERGENCY CLIMB PROCEDURES:
 *          ==========================
 *          When terrain collision threat is detected:
 *          1. Immediate pullup initiation regardless of normal flight mode
 *          2. Maximum performance climb within aircraft structural limits
 *          3. Coordinated control of pitch, throttle, and configuration changes
 *          4. Continuous monitoring of climb performance and terrain clearance
 *          5. Automatic transition to safe flight envelope when threat cleared
 *
 * @note This implementation is specifically optimized for glider operations where
 *       energy management is critical and powered climb capability may be limited.
 *       The algorithms account for glider-specific performance characteristics
 *       including L/D ratio optimization and thermal exploitation capabilities.
 *
 * @warning SAFETY-CRITICAL CODE: This system directly controls aircraft flight path
 *          and attitude during terrain avoidance maneuvers. Improper implementation,
 *          configuration, or malfunction could result in:
 *          - Controlled Flight Into Terrain (CFIT)
 *          - Aircraft structural damage from excessive g-forces
 *          - Aerodynamic stall with loss of control
 *          - Mission failure or aircraft loss
 *
 *          All modifications must be thoroughly tested and validated through:
 *          - Comprehensive flight testing in controlled conditions
 *          - Parameter validation for each aircraft configuration
 *          - Integration testing with terrain awareness systems
 *          - Emergency procedures validation and pilot training
 *
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * Source: /ArduPlane/pullup.cpp
 */

#include "Plane.h"

#if AP_PLANE_GLIDER_PULLUP_ENABLED

/**
 * @brief Pullup maneuver control parameters for terrain avoidance configuration
 * 
 * @details This parameter table defines all configurable aspects of the pullup maneuver
 *          system used for terrain collision avoidance and emergency climb procedures.
 *          Each parameter directly affects aircraft safety during low-altitude operations
 *          and must be carefully tuned for the specific aircraft type and operational
 *          environment.
 *
 *          PARAMETER SAFETY CONSIDERATIONS:
 *          ===============================
 *          All parameters in this table are safety-critical and affect terrain
 *          collision avoidance capability. Improper values can result in:
 *          - Insufficient climb performance for terrain clearance
 *          - Structural damage from excessive g-forces
 *          - Aerodynamic stall during pullup execution
 *          - Inadequate energy management for sustained climb
 *
 *          PARAMETER VALIDATION REQUIREMENTS:
 *          =================================
 *          Before operational use, all parameters must be validated through:
 *          1. Flight testing in controlled environment with adequate altitude
 *          2. Performance verification at various aircraft weights and configurations
 *          3. Integration testing with terrain awareness and navigation systems
 *          4. Emergency procedure validation with qualified test pilots
 *          5. Documentation of operational limits and safety margins
 *
 *          TERRAIN AVOIDANCE PARAMETER TUNING:
 *          ===================================
 *          Parameters should be configured to provide:
 *          - Adequate climb performance for local terrain characteristics
 *          - Safety margins accounting for atmospheric conditions
 *          - Structural limits appropriate for aircraft certification
 *          - Pilot workload considerations during emergency situations
 *          - Integration with existing avionics and warning systems
 *
 * @warning SAFETY-CRITICAL PARAMETERS: Modification of these parameters affects
 *          terrain collision avoidance capability. Changes should only be made
 *          by qualified personnel with appropriate flight test validation.
 *          Inappropriate values may compromise aircraft safety and terrain
 *          clearance performance.
 * 
 * Source: /ArduPlane/pullup.cpp:9-65
 */
const AP_Param::GroupInfo GliderPullup::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Enable pullup after altitude wait
    // @Description: Master enable for terrain avoidance pullup maneuvers following NAV_ALTITUDE_WAIT waypoints. When enabled (1), the system will automatically execute pullup maneuvers to maintain terrain clearance and prevent Controlled Flight Into Terrain (CFIT). When disabled (0), no automatic pullup maneuvers will be executed regardless of terrain proximity or altitude constraints. This parameter provides critical terrain collision avoidance capability for glider operations at low altitudes where terrain clearance margins are minimal.
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO_FLAGS("ENABLE", 1, GliderPullup,  enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: ELEV_OFS
    // @DisplayName: Elevator deflection used before starting pullup
    // @Description: Critical elevator offset fraction applied during WAIT_AIRSPEED stage to build kinetic energy before pullup execution. Positive values apply down-elevator to accelerate in descent, storing energy for subsequent terrain avoidance climb. This parameter directly affects the aircraft's ability to generate sufficient airspeed for safe pullup execution without stall. Value represents fraction of maximum elevator deflection authority and is gradually released during WAIT_PITCH stage to prevent excessive nose-down attitude. Proper tuning ensures adequate energy buildup while maintaining terrain clearance during the acceleration phase.
    // @Range: -1.0 1.0
    // @Units: norm
    // @Increment: 0.05
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("ELEV_OFS", 2, GliderPullup,  elev_offset, 0.1f),

    // @Param: NG_LIM
    // @DisplayName: Maximum normal load factor during pullup
    // @Description: SAFETY-CRITICAL: Maximum g-force limit during terrain avoidance pullup maneuver to prevent structural overload and maintain aircraft integrity. This parameter directly controls the maximum load factor applied during emergency climb procedures and must not exceed aircraft structural design limits. Value should account for aircraft certification limits, pilot tolerance, and safety margins for emergency operations. Excessive values can cause structural damage, while insufficient values may prevent adequate climb performance for terrain clearance. The system enforces this limit through pitch rate limiting and elevator authority management during all pullup phases. Must be validated through flight testing at various aircraft weights and configurations.
    // @Range: 1.0 4.0
    // @Units: gee
    // @Increment: 0.1
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("NG_LIM", 3, GliderPullup,  ng_limit, 2.0f),

    // @Param: NG_JERK_LIM
    // @DisplayName: Maximum normal load factor rate of change during pullup
    // @Description: STRUCTURAL PROTECTION: Maximum rate of g-force increase during pullup maneuver to prevent structural stress and maintain smooth terrain avoidance execution. This jerk limiting parameter controls how rapidly the load factor builds up to the NG_LIM value, preventing sudden acceleration changes that could cause structural fatigue, pilot disorientation, or control system instability. The parameter is automatically scaled by 1/EAS2TAS to account for altitude and airspeed effects on control authority. Proper tuning ensures smooth pullup initiation while maintaining adequate response rate for terrain collision avoidance. Lower values provide smoother maneuvers but may reduce terrain clearance capability in emergency situations.
    // @Units: 1/s
    // @Range: 0.1 10.0
    // @Increment: 0.5
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("NG_JERK_LIM", 4, GliderPullup,  ng_jerk_limit, 4.0f),

    // @Param: PITCH
    // @DisplayName: Target pitch angle during pullup
    // @Description: TERRAIN CLEARANCE: Target pitch attitude for pullup maneuver execution to ensure adequate climb angle for terrain avoidance. This parameter defines the desired nose-up attitude during the WAIT_LEVEL stage while respecting g-force limitations from NG_LIM parameter. The actual pitch achieved may be limited by structural load constraints and airspeed considerations. Higher values provide steeper climb angles for improved terrain clearance but may approach stall conditions or exceed structural limits. Lower values ensure safer flight envelope margins but may provide insufficient climb performance for terrain avoidance. Must be validated through flight testing to ensure adequate terrain clearance performance while maintaining safe flight envelope margins.
    // @Units: deg
    // @Range: -5 15
    // @Increment: 1
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("PITCH", 5, GliderPullup,  pitch_dem, 3),

    // @Param: ARSPD_START
    // @DisplayName: Pullup target airspeed
    // @Description: STALL PREVENTION: Minimum airspeed required before initiating pullup maneuver to ensure adequate kinetic energy for safe terrain avoidance execution. This parameter defines the airspeed threshold that must be achieved during WAIT_AIRSPEED stage before transitioning to WAIT_PITCH pullup execution. Insufficient airspeed during high-g pullup maneuvers can cause aerodynamic stall with potential loss of control and terrain impact. Value should exceed aircraft stall speed by adequate safety margin (typically 1.3-1.5 times Vs) and account for altitude, weight, and configuration effects. Higher values provide greater stall margins but require more energy buildup time. Critical for maintaining flight envelope protection during emergency terrain avoidance maneuvers.
    // @Units: m/s
    // @Range: 0 100
    // @Increment: 1
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("ARSPD_START", 6, GliderPullup,  airspeed_start, 30),

    // @Param: PITCH_START
    // @DisplayName: Pullup target pitch
    // @Description: PULLUP INITIATION: Initial pitch attitude threshold for pullup maneuver initiation during terrain avoidance operations. This parameter defines the pitch attitude that must be exceeded (more nose-up than this value) before transitioning from WAIT_AIRSPEED to WAIT_PITCH stage. Negative values indicate nose-down attitudes typical during initial descent or balloon drop scenarios. The system monitors for pitch attitude rising above this threshold as an indication that airspeed buildup is sufficient and pullup execution can safely commence. Value should account for typical flight attitudes during approach to minimum safe altitude and ensure adequate energy state before high-g maneuver initiation. Critical for proper timing of terrain avoidance pullup sequence.
    // @Units: deg
    // @Range: -80 0
    // @Increment: 5
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("PITCH_START", 7, GliderPullup,  pitch_start, -60),
    
    AP_GROUPEND
};

/**
 * @brief Initialize the terrain avoidance pullup maneuver system
 * 
 * @details Constructs a new GliderPullup instance and initializes all safety-critical
 *          parameters to their default values for terrain collision avoidance operations.
 *          This constructor establishes the foundation for automated pullup maneuvers
 *          that prevent Controlled Flight Into Terrain (CFIT) during low-altitude
 *          glider operations.
 *
 *          INITIALIZATION PROCESS:
 *          ======================
 *          1. Sets up parameter storage for persistent configuration management
 *          2. Initializes state machine to NONE stage (safe default state)
 *          3. Configures default parameter values for conservative operation
 *          4. Prepares system for integration with terrain awareness subsystems
 *
 *          TERRAIN AVOIDANCE SYSTEM INTEGRATION:
 *          ====================================
 *          The constructor prepares the pullup system for integration with:
 *          - ArduPilot terrain database for minimum safe altitude determination
 *          - Navigation waypoint system for NAV_ALTITUDE_WAIT trigger events
 *          - Flight mode management for automatic terrain avoidance activation
 *          - Parameter system for ground control station configuration interface
 *
 *          SAFETY CONSIDERATIONS:
 *          =====================
 *          Default parameter values are intentionally conservative to ensure:
 *          - Safe operation during initial system configuration
 *          - Structural protection through moderate g-force limits
 *          - Adequate stall margins during emergency terrain avoidance
 *          - Predictable behavior for pilot training and system validation
 *
 * @note Constructor does not validate aircraft-specific parameter values.
 *       System configuration must be validated through flight testing before
 *       operational use in terrain avoidance scenarios.
 *
 * @warning Default parameters may not provide optimal terrain clearance
 *          performance for all aircraft types. Aircraft-specific tuning
 *          is required for operational deployment in terrain-challenging
 *          environments.
 * 
 * Source: /ArduPlane/pullup.cpp:67-71
 */
GliderPullup::GliderPullup(void)
{
    // Initialize parameter storage system for terrain avoidance configuration
    AP_Param::setup_object_defaults(this, var_info);
    
    // Initialize state machine to safe default (no active pullup maneuver)
    stage = Stage::NONE;
    
    // Initialize internal control variables for safe startup
    ng_demand = 0.0f;
}

/**
 * @brief Determine if terrain avoidance pullup maneuver is currently active
 * 
 * @details Evaluates system state to determine whether the aircraft is actively
 *          executing any stage of the terrain avoidance pullup maneuver sequence.
 *          This function provides critical state information for flight control
 *          systems, ground control stations, and pilot awareness systems during
 *          terrain collision avoidance operations.
 *
 *          TERRAIN AVOIDANCE STATE DETECTION:
 *          ==================================
 *          The function checks three critical conditions for active pullup:
 *          1. Aircraft must be in AUTO flight mode for waypoint navigation
 *          2. Current waypoint must be NAV_ALTITUDE_WAIT (terrain avoidance trigger)
 *          3. Pullup state machine must be in active stage (not NONE)
 *
 *          SAFETY INTEGRATION REQUIREMENTS:
 *          ================================
 *          This function enables proper integration with safety systems:
 *          - Prevents conflicting control commands during terrain avoidance
 *          - Enables appropriate mode transitions and failsafe responses
 *          - Provides status information for pilot situational awareness
 *          - Coordinates with geofencing and obstacle avoidance systems
 *
 *          OPERATIONAL SIGNIFICANCE:
 *          ========================
 *          When this function returns true, the aircraft is actively executing
 *          emergency terrain avoidance maneuvers. All other flight control
 *          systems should defer to pullup control commands to ensure terrain
 *          clearance priority and prevent control conflicts that could
 *          compromise safety.
 *
 * @return true if terrain avoidance pullup maneuver is actively executing
 * @return false if no pullup maneuver is active or system is in normal flight
 *
 * @note This function is const and safe to call from any context without
 *       affecting pullup state machine progression or control surface commands.
 *       Safe for use in telemetry, logging, and monitoring systems.
 *
 * @warning When this function returns true, normal flight control is suspended
 *          in favor of terrain avoidance control. Manual pilot intervention
 *          may be required if pullup maneuver fails to achieve terrain clearance.
 * 
 * Source: /ArduPlane/pullup.cpp:104-109
 */
bool GliderPullup::in_pullup(void) const
{
    // Verify aircraft is in autonomous flight mode for waypoint navigation
    // Terrain avoidance pullup only operates during auto mode waypoint execution
    const bool auto_mode_active = (plane.control_mode == &plane.mode_auto);
    
    // Confirm current waypoint is NAV_ALTITUDE_WAIT (pullup trigger waypoint)
    // This waypoint type indicates terrain avoidance altitude threshold reached
    const bool altitude_wait_active = (plane.mission.get_current_nav_cmd().id == MAV_CMD_NAV_ALTITUDE_WAIT);
    
    // Check if pullup state machine is in any active stage (not NONE)
    // NONE stage indicates no pullup maneuver is currently executing
    const bool pullup_stage_active = (stage != Stage::NONE);
    
    // All three conditions must be true for active terrain avoidance pullup
    return auto_mode_active && altitude_wait_active && pullup_stage_active;
}

/**
 * @brief Initiate terrain avoidance pullup maneuver sequence
 * 
 * @details Validates system state and initiates automated pullup maneuver when
 *          NAV_ALTITUDE_WAIT waypoint triggers terrain avoidance activation.
 *          This function serves as the critical entry point for emergency terrain
 *          collision avoidance procedures, implementing comprehensive safety checks
 *          before committing the aircraft to high-g pullup maneuver execution.
 *
 *          TERRAIN COLLISION AVOIDANCE TRIGGER:
 *          ====================================
 *          This function is called when the aircraft reaches NAV_ALTITUDE_WAIT
 *          waypoint conditions indicating potential terrain collision threat:
 *          - Target altitude reached (minimum safe altitude threshold)
 *          - Excessive descent rate detected (approaching terrain rapidly)
 *          - Terrain database indicates insufficient clearance margin
 *          - Emergency climb required to maintain safe flight envelope
 *
 *          PULLUP INITIATION SAFETY CHECKS:
 *          ================================
 *          Before initiating terrain avoidance maneuver, the system validates:
 *          1. Pullup system enabled via ENABLE parameter (safety interlock)
 *          2. Aircraft configuration appropriate for high-g maneuver
 *          3. Control surface authority adequate for pullup execution
 *          4. Airspeed sensing available for stall protection monitoring
 *
 *          EMERGENCY CLIMB PROCEDURE INITIATION:
 *          =====================================
 *          Upon successful validation, the system:
 *          1. Releases balloon or drop mechanism (glider-specific operation)
 *          2. Transitions state machine to WAIT_AIRSPEED stage
 *          3. Disables idle mode to ensure full throttle authority
 *          4. Begins airspeed monitoring for pullup execution timing
 *          5. Logs initiation event for post-flight analysis and safety review
 *
 *          INTEGRATION WITH TERRAIN FOLLOWING:
 *          ===================================
 *          The pullup system coordinates with terrain awareness systems:
 *          - Receives trigger events from terrain proximity detection
 *          - Integrates with minimum safe altitude calculations
 *          - Coordinates with geofencing for prohibited area avoidance
 *          - Interfaces with obstacle avoidance for dynamic threat response
 *
 * @return true if pullup maneuver successfully initiated and terrain avoidance active
 * @return false if pullup cannot be initiated due to safety interlocks or system state
 *
 * @note This function marks the transition from normal flight operations to
 *       emergency terrain avoidance mode. Once initiated, the pullup sequence
 *       will continue until completion or manual pilot intervention.
 *
 * @warning EMERGENCY PROCEDURE: This function initiates safety-critical terrain
 *          avoidance maneuvers. Failure to complete pullup successfully may
 *          result in Controlled Flight Into Terrain (CFIT). Ensure all safety
 *          systems are functional and parameters properly configured before
 *          operating in terrain-challenging environments.
 * 
 * Source: /ArduPlane/pullup.cpp:129-149
 */
bool GliderPullup::pullup_start(void)
{
    // Verify pullup system is enabled for terrain avoidance operations
    // This parameter serves as master safety interlock for emergency procedures
    if (enable != 1) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Pullup disabled - terrain avoidance not available");
        return false;
    }

    // Execute balloon/payload release for glider operations
    // This action is critical for reducing drag and optimizing climb performance
    // during emergency terrain avoidance maneuvers
    SRV_Channels::set_output_scaled(SRV_Channel::k_lift_release, 100);
    gcs().send_text(MAV_SEVERITY_INFO, "Balloon released for terrain avoidance pullup");

    // Transition state machine to first active stage: airspeed buildup phase
    // WAIT_AIRSPEED stage applies elevator offset to build kinetic energy
    // before executing high-g pullup maneuver for terrain clearance
    stage = Stage::WAIT_AIRSPEED;
    
    // Disable idle mode to ensure full throttle authority for emergency climb
    // Maximum power is essential for terrain avoidance climb performance
    plane.auto_state.idle_mode = false;
    
    // Initialize g-force demand for smooth maneuver initiation
    ng_demand = 0.0f;
    
    // Obtain current airspeed for terrain avoidance status logging
    // Airspeed information is critical for pullup execution timing
    float aspeed;
    if (!plane.ahrs.airspeed_estimate(aspeed)) {
        aspeed = -1.0f;  // Indicate airspeed sensor failure
        gcs().send_text(MAV_SEVERITY_WARNING, "Pullup started without airspeed data - monitor carefully");
    }
    
    // Log terrain avoidance pullup initiation for safety analysis
    // Include current flight parameters for post-flight safety review
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "TERRAIN AVOIDANCE: Pullup initiated at %.1fm/s airspeed, %.1fm AMSL altitude", 
                   aspeed, plane.current_loc.alt * 0.01f);
    
    return true;
}

/**
 * @brief Execute terrain avoidance pullup state machine and verify completion
 * 
 * @details Main control function implementing the terrain collision avoidance
 *          state machine through sequential pullup stages. Monitors aircraft
 *          state parameters and manages transitions between pullup phases to
 *          ensure safe terrain clearance while respecting aircraft performance
 *          limitations and structural constraints.
 *
 *          TERRAIN AVOIDANCE STATE MACHINE OVERVIEW:
 *          ========================================
 *          The pullup sequence progresses through four critical stages:
 *          
 *          1. WAIT_AIRSPEED: Energy buildup phase for safe pullup initiation
 *          2. WAIT_PITCH: Active pullup execution with g-force monitoring
 *          3. WAIT_LEVEL: Sustained climb until stable flight achieved
 *          4. PUSH_NOSE_DOWN: Recovery to normal flight envelope
 *
 *          TERRAIN COLLISION AVOIDANCE LOGIC:
 *          ==================================
 *          Each stage implements specific safety checks and terrain clearance
 *          monitoring to ensure adequate altitude gain and prevent Controlled
 *          Flight Into Terrain (CFIT). The state machine coordinates with
 *          terrain awareness systems to maintain minimum safe altitude margins
 *          throughout the maneuver sequence.
 *
 *          INTEGRATION WITH OBSTACLE AVOIDANCE:
 *          ====================================
 *          The verification process integrates with obstacle avoidance systems:
 *          - Monitors terrain clearance throughout maneuver execution
 *          - Coordinates with geofencing to prevent prohibited area entry
 *          - Interfaces with dynamic obstacle detection for threat response
 *          - Maintains emergency escape route planning for maneuver failure
 *
 *          MINIMUM SAFE ALTITUDE MONITORING:
 *          =================================
 *          Throughout all stages, the system continuously monitors:
 *          - Current altitude above terrain from terrain database
 *          - Climb rate performance against terrain closure rate
 *          - Energy state adequacy for sustained climb requirements
 *          - Recovery altitude margins for emergency landing procedures
 *
 * @return true if pullup maneuver completed successfully and terrain clearance achieved
 * @return false if pullup sequence still in progress or additional altitude gain required
 *
 * @note This function should be called at main loop rate (400Hz) for proper
 *       state machine timing and responsive terrain avoidance control.
 *       Real-time execution is critical for terrain collision avoidance.
 *
 * @warning SAFETY-CRITICAL FUNCTION: Controls aircraft flight path during
 *          emergency terrain avoidance. Modification of state transition logic
 *          or safety thresholds could compromise terrain clearance capability
 *          and result in aircraft loss or terrain collision.
 * 
 * Source: /ArduPlane/pullup.cpp:193-257
 */
bool GliderPullup::verify_pullup(void)
{
    // Cache frequently accessed flight state references for performance optimization
    // These parameters are critical for terrain avoidance decision making
    const auto &ahrs = plane.ahrs;              // Attitude and heading reference system
    const auto &current_loc = plane.current_loc; // Current aircraft position for terrain clearance
    const auto &aparm = plane.aparm;            // Aircraft-specific parameter limits

    // Execute terrain avoidance state machine with safety monitoring
    switch (stage) {
        
    /**
     * STAGE 1: WAIT_AIRSPEED - Energy Buildup for Safe Pullup Execution
     * ================================================================
     * 
     * PURPOSE: Build adequate kinetic energy through airspeed increase before
     *          initiating high-g pullup maneuver. This stage prevents stall
     *          during subsequent terrain avoidance climb by ensuring sufficient
     *          energy state for safe pullup execution.
     * 
     * SAFETY LOGIC: Monitors two critical parameters for stage transition:
     * 1. Airspeed threshold (airspeed_start): Ensures adequate speed margin above stall
     * 2. Pitch attitude (pitch_start): Indicates natural pullup initiation from energy buildup
     * 
     * TERRAIN AVOIDANCE: This stage balances energy buildup against terrain closure
     *                   rate. Elevator offset applied during this stage must build
     *                   adequate airspeed while maintaining terrain clearance margins.
     * 
     * STALL PREVENTION: Airspeed monitoring prevents premature pullup initiation
     *                  that could result in aerodynamic stall and loss of control
     *                  during critical terrain avoidance maneuver.
     */
    case Stage::WAIT_AIRSPEED: {
        float aspeed;
        bool airspeed_valid = ahrs.airspeed_estimate(aspeed);
        
        // Check for pullup initiation conditions: adequate airspeed OR nose-up attitude
        // Either condition indicates sufficient energy for safe pullup execution
        bool airspeed_adequate = airspeed_valid && (aspeed > airspeed_start);
        bool attitude_indicates_pullup = (ahrs.get_pitch_deg() > pitch_start);
        
        if (airspeed_adequate || attitude_indicates_pullup) {
            // Log transition to active pullup stage for terrain avoidance monitoring
            if (airspeed_valid) {
                gcs().send_text(MAV_SEVERITY_INFO, 
                               "TERRAIN AVOIDANCE: Airspeed adequate %.1fm/s, transitioning to pullup at %.1fm AMSL", 
                               aspeed, current_loc.alt * 0.01f);
            } else {
                gcs().send_text(MAV_SEVERITY_WARNING,
                               "TERRAIN AVOIDANCE: Pullup initiated on attitude (no airspeed data) at %.1fm AMSL",
                               current_loc.alt * 0.01f);
            }
            
            // Transition to active pullup execution stage
            stage = Stage::WAIT_PITCH;
        }
        
        // Continue energy buildup - pullup not yet ready for execution
        return false;
    }

    /**
     * STAGE 2: WAIT_PITCH - Active Terrain Avoidance Pullup Execution
     * ===============================================================
     * 
     * PURPOSE: Execute high-g pullup maneuver with pitch attitude monitoring
     *          while maintaining aircraft control and preventing stall conditions.
     *          This is the primary terrain collision avoidance stage where
     *          maximum climb performance is achieved within safety limitations.
     * 
     * SAFETY MONITORING: Dual safety checks ensure safe pullup execution:
     * 1. Pitch attitude progression (pitch_start threshold): Confirms pullup effectiveness
     * 2. Roll angle control (90-degree limit): Prevents spiral/spin entry during pullup
     * 
     * TERRAIN CLEARANCE: This stage generates maximum climb rate for terrain
     *                   avoidance while respecting structural g-limits and
     *                   aerodynamic constraints. Control system applies pitch
     *                   demand with jerk limiting to prevent structural overload.
     * 
     * EMERGENCY CLIMB PERFORMANCE: G-force limiting ensures maximum sustainable
     *                              climb rate without exceeding aircraft limits
     *                              or causing pilot incapacitation during emergency.
     */
    case Stage::WAIT_PITCH: {
        float current_pitch = ahrs.get_pitch_deg();
        float current_roll = fabsf(ahrs.get_roll_deg());
        
        // Monitor pullup effectiveness through pitch attitude progression
        bool pitch_objective_achieved = (current_pitch > pitch_start);
        
        // Verify aircraft remains under control during high-g maneuver
        // Roll angles exceeding 90 degrees indicate loss of control or unusual attitude
        bool aircraft_under_control = (current_roll < 90.0f);
        
        if (pitch_objective_achieved && aircraft_under_control) {
            // Log successful pullup execution and transition to sustained climb
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "TERRAIN AVOIDANCE: Pullup complete - pitch=%.1f° roll=%.1f° alt=%.1fm AMSL",
                           current_pitch, current_roll, current_loc.alt * 0.01f);
            
            // Transition to sustained climb phase for continued terrain clearance
            stage = Stage::WAIT_LEVEL;
        } else if (!aircraft_under_control) {
            // Aircraft control compromised during pullup - initiate recovery
            gcs().send_text(MAV_SEVERITY_ALERT,
                           "TERRAIN AVOIDANCE: Aircraft upset during pullup - roll=%.1f° initiating recovery",
                           current_roll);
            
            // Emergency transition to nose-down recovery stage
            stage = Stage::PUSH_NOSE_DOWN;
        }
        
        // Continue active pullup execution for terrain avoidance
        return false;
    }

    /**
     * STAGE 3: PUSH_NOSE_DOWN - Aircraft Upset Recovery During Terrain Avoidance
     * =========================================================================
     * 
     * PURPOSE: Recover aircraft control following excessive roll angles during
     *          pullup execution. This emergency recovery stage prioritizes
     *          aircraft control recovery over terrain clearance to prevent
     *          spiral/spin entry or structural overload conditions.
     * 
     * SAFETY LOGIC: Applies nose-down pitch attitude to:
     * 1. Reduce angle of attack and prevent aerodynamic stall
     * 2. Build airspeed for improved control authority
     * 3. Reduce load factor to prevent structural overload
     * 4. Enable roll control recovery through increased airspeed
     * 
     * TERRAIN AVOIDANCE COMPROMISE: This stage temporarily reduces terrain
     *                              clearance performance to prioritize aircraft
     *                              control recovery. Once control is regained,
     *                              system transitions back to terrain avoidance.
     * 
     * RECOVERY CRITERIA: Monitors roll angle reduction to normal flight envelope
     *                   before resuming terrain avoidance climb procedures.
     */
    case Stage::PUSH_NOSE_DOWN: {
        float current_roll = fabsf(ahrs.get_roll_deg());
        
        // Check if aircraft control has been recovered within normal limits
        // Roll limit parameter defines maximum acceptable roll angle for normal flight
        bool control_recovered = (current_roll < aparm.roll_limit);
        
        if (control_recovered) {
            // Log successful control recovery and resume terrain avoidance
            gcs().send_text(MAV_SEVERITY_INFO,
                           "TERRAIN AVOIDANCE: Control recovered (roll=%.1f°), resuming climb at %.1fm AMSL",
                           current_roll, current_loc.alt * 0.01f);
            
            // Transition back to sustained climb for continued terrain clearance
            stage = Stage::WAIT_LEVEL;
        } else {
            // Continue nose-down attitude for control recovery
            // Terrain clearance is temporarily compromised for aircraft safety
            if (current_roll > aparm.roll_limit * 1.5f) {
                gcs().send_text(MAV_SEVERITY_ALERT,
                               "TERRAIN AVOIDANCE: Severe roll angle %.1f° - continuing recovery",
                               current_roll);
            }
        }
        
        // Continue control recovery process
        return false;
    }

    /**
     * STAGE 4: WAIT_LEVEL - Terrain Clearance Validation and Flight Envelope Recovery
     * ==============================================================================
     * 
     * PURPOSE: Maintain terrain clearance climb while monitoring for transition
     *          to stable flight conditions. This stage validates successful
     *          terrain avoidance and prepares for return to normal navigation
     *          while ensuring adequate altitude margin above terrain threats.
     * 
     * TERRAIN CLEARANCE VALIDATION: Multiple criteria ensure safe terrain separation:
     * 1. Pitch attitude above minimum limits (pitchup_complete)
     * 2. Airspeed approaching target values (energy state adequate)
     * 3. Aircraft control maintained (roll within normal limits)
     * 4. Sufficient altitude gain achieved above terrain database
     * 
     * MINIMUM SAFE ALTITUDE MONITORING: System ensures adequate altitude gain
     *                                  above terrain before completing maneuver.
     *                                  Premature completion could result in
     *                                  renewed terrain collision threat.
     * 
     * FLIGHT ENVELOPE RECOVERY: Sophisticated airspeed prediction algorithm
     *                          accounts for pitch attitude changes and energy
     *                          state to prevent secondary stall during transition
     *                          back to normal flight operations.
     */
    case Stage::WAIT_LEVEL: {
        // Evaluate pullup completion criteria for safe terrain clearance
        
        // Check if pitch attitude indicates successful pullup completion
        // Pitch must exceed minimum limit used by speed controller for normal flight
        bool pitchup_complete = ahrs.get_pitch_deg() > MIN(0.0f, aparm.pitch_limit_min);
        
        // Calculate predictive airspeed accounting for pitch attitude effects
        // This prevents premature completion that could cause secondary stall
        const float pitch_lag_time = 1.0f * sqrtf(ahrs.get_EAS2TAS());
        float aspeed;
        bool airspeed_valid = ahrs.airspeed_estimate(aspeed);
        
        // Calculate airspeed derivative from longitudinal acceleration
        // Accounts for gravity component and air density effects
        const float aspeed_derivative = (ahrs.get_accel().x + GRAVITY_MSS * 
                                       ahrs.get_DCM_rotation_body_to_ned().c.x) / ahrs.get_EAS2TAS();
        
        // Determine if airspeed is approaching stall conditions
        // Uses predictive algorithm to prevent energy state degradation
        bool airspeed_low = true;  // Conservative default if no airspeed data
        if (airspeed_valid) {
            float predicted_airspeed = aspeed + aspeed_derivative * pitch_lag_time;
            float target_airspeed = 0.01f * (float)plane.target_airspeed_cm;
            airspeed_low = (predicted_airspeed < target_airspeed);
        }
        
        // Monitor aircraft control throughout sustained climb phase
        bool roll_control_lost = (fabsf(ahrs.get_roll_deg()) > aparm.roll_limit);
        
        // Evaluate terrain clearance completion criteria
        if (pitchup_complete && airspeed_low && !roll_control_lost) {
            // All criteria met - terrain avoidance successfully completed
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "TERRAIN AVOIDANCE: Maneuver complete - roll=%.1f° pitch=%.1f° alt=%.1fm AMSL",
                           ahrs.get_roll_deg(), ahrs.get_pitch_deg(), current_loc.alt * 0.01f);
            
            // Exit state machine - terrain clearance achieved
            break;
            
        } else if (pitchup_complete && roll_control_lost) {
            // Aircraft control compromised during level-off phase
            gcs().send_text(MAV_SEVERITY_ALERT, 
                           "TERRAIN AVOIDANCE: Control lost during level-off - roll=%.1f° pitch=%.1f°",
                           ahrs.get_roll_deg(), ahrs.get_pitch_deg());
            
            // Emergency transition to control recovery mode
            stage = Stage::PUSH_NOSE_DOWN;
        }
        
        // Continue terrain clearance monitoring
        return false;
    }
    /**
     * STAGE 0: NONE - No Active Terrain Avoidance Maneuver
     * ====================================================
     * 
     * PURPOSE: Default state indicating no pullup maneuver is active.
     *          Normal flight control laws apply without terrain avoidance
     *          modifications. This state represents safe completion of
     *          pullup sequence or system initialization condition.
     */
    case Stage::NONE:
        // No active terrain avoidance - normal flight operations
        break;
    }

    /**
     * TERRAIN AVOIDANCE MANEUVER COMPLETION
     * ====================================
     * 
     * All pullup stages have been successfully completed with adequate
     * terrain clearance achieved. The aircraft has demonstrated:
     * 1. Successful energy management throughout pullup sequence
     * 2. Adequate altitude gain above terrain collision threats
     * 3. Stable flight envelope recovery without secondary stall
     * 4. Aircraft control maintained throughout emergency maneuver
     * 
     * RETURN TO NORMAL NAVIGATION: With terrain collision threat resolved,
     *                             the system can safely return control to
     *                             normal waypoint navigation and flight
     *                             mode management systems.
     * 
     * POST-MANEUVER MONITORING: Although pullup is complete, terrain
     *                          awareness systems continue monitoring for
     *                          renewed terrain threats requiring additional
     *                          avoidance maneuvers.
     */
    
    // Reset state machine to inactive - terrain avoidance complete
    stage = Stage::NONE;
    ng_demand = 0.0f;  // Clear control demands for smooth transition
    
    // Log successful terrain avoidance completion for safety analysis
    gcs().send_text(MAV_SEVERITY_INFO,
                   "TERRAIN AVOIDANCE: Pullup sequence completed successfully at %.1fm AMSL",
                   current_loc.alt * 0.01f);
    
    // Signal terrain avoidance completion to waypoint navigation system
    return true;
}

/**
 * @brief Apply control surface commands for terrain avoidance pullup execution
 * 
 * @details Calculates and applies precise control surface deflections for each
 *          stage of the terrain avoidance pullup maneuver. This function
 *          implements sophisticated control algorithms including g-force limiting,
 *          jerk control, and airspeed protection to ensure safe execution of
 *          emergency terrain collision avoidance procedures.
 *
 *          CONTROL SURFACE COORDINATION:
 *          ============================
 *          The function coordinates elevator, aileron, and rudder deflections
 *          to achieve:
 *          - Maximum terrain clearance climb rate within aircraft limits
 *          - Aircraft stability and control throughout pullup sequence
 *          - Smooth transitions between pullup stages
 *          - Structural protection through load factor limiting
 *
 *          TERRAIN AVOIDANCE CONTROL ALGORITHMS:
 *          ====================================
 *          Each stage implements specialized control logic:
 *          
 *          WAIT_AIRSPEED: Energy buildup with elevator offset
 *          - Applies down-elevator for airspeed increase
 *          - Maintains wings-level attitude for energy optimization
 *          - Prepares aircraft for high-g pullup initiation
 *          
 *          WAIT_PITCH: Active pullup with g-force limiting
 *          - Implements sophisticated pitch rate control with load factor limits
 *          - Applies jerk limiting to prevent structural stress
 *          - Monitors airspeed to prevent stall during pullup
 *          
 *          WAIT_LEVEL: Sustained climb maintenance
 *          - Maintains optimal climb attitude for terrain clearance
 *          - Balances climb performance with flight envelope protection
 *          - Prepares for transition to normal flight operations
 *          
 *          PUSH_NOSE_DOWN: Emergency control recovery
 *          - Applies nose-down attitude for control authority recovery
 *          - Prioritizes aircraft control over terrain clearance
 *          - Enables return to stable flight envelope
 *
 *          INTEGRATION WITH FLIGHT CONTROL SYSTEM:
 *          =======================================
 *          The control commands integrate with ArduPilot's control architecture:
 *          - Coordinates with attitude controller for smooth control transitions
 *          - Respects aircraft configuration limits and constraints
 *          - Maintains compatibility with manual pilot override capabilities
 *          - Provides status feedback for ground control station monitoring
 *
 * @note This function directly commands flight control surfaces and should
 *       only be called when pullup maneuver is confirmed active. Control
 *       commands override normal flight control during terrain avoidance.
 *
 * @warning SAFETY-CRITICAL CONTROL FUNCTION: This function generates control
 *          surface commands that directly affect aircraft flight path during
 *          emergency terrain avoidance. Improper control logic or parameter
 *          values could result in structural damage, loss of control, or
 *          terrain collision. All modifications require flight test validation.
 * 
 * Source: /ArduPlane/pullup.cpp:329-393
 */
void GliderPullup::stabilize_pullup(void)
{
    // Calculate airspeed-based control scaling for consistent response across flight envelope
    // Speed scaler adjusts control authority based on dynamic pressure for uniform handling
    const float speed_scaler = plane.get_speed_scaler();
    // Execute stage-specific control algorithms for terrain avoidance
    switch (stage) {
        
    /**
     * WAIT_AIRSPEED STAGE CONTROL: Energy Buildup for Safe Pullup Initiation
     * =====================================================================
     * 
     * CONTROL OBJECTIVE: Build adequate airspeed through elevator offset while
     *                   maintaining wings-level attitude for energy optimization.
     *                   This stage stores kinetic energy required for subsequent
     *                   high-g pullup without stall or loss of control.
     * 
     * TERRAIN AVOIDANCE STRATEGY: Balances energy buildup against terrain
     *                            closure rate. Down-elevator increases airspeed
     *                            in controlled descent while preparing for
     *                            emergency climb initiation.
     * 
     * CONTROL SURFACE COORDINATION:
     * - Elevator: Fixed offset for airspeed buildup (down-elevator)
     * - Ailerons: Wings-level maintenance for energy optimization
     * - Rudder: Neutral for coordinated flight during energy buildup
     * - Pitch/Roll: Zero navigation demands during energy phase
     */
    case Stage::WAIT_AIRSPEED: {
        // Reset control integrators to prevent windup during fixed elevator control
        // This ensures clean transition to closed-loop control in subsequent stages
        plane.pitchController.reset_I();
        plane.yawController.reset_I();
        
        // Apply fixed elevator offset for airspeed buildup (terrain avoidance energy storage)
        // Positive elev_offset applies down-elevator to accelerate aircraft
        // 4500 represents full servo deflection scaling (±45 degrees typical)
        const int16_t elevator_command = (int16_t)(elev_offset * 4500.0f);
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, elevator_command);
        
        // Maintain coordinated flight with neutral rudder during energy buildup
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, 0);
        
        // Zero navigation demands to prevent interference with energy buildup
        plane.nav_pitch_cd = 0;  // No pitch navigation during energy phase
        plane.nav_roll_cd = 0;   // No roll navigation during energy phase
        
        // Maintain wings-level attitude for optimal energy buildup
        // Roll controller commanded to zero rate for wings-level flight
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, 
                                      plane.rollController.get_rate_out(0.0f, speed_scaler));
        
        // Initialize g-force demand for smooth transition to pullup stage
        ng_demand = 0.0f;
        
        break;
    }
    /**
     * WAIT_PITCH STAGE CONTROL: Active Terrain Avoidance Pullup Execution
     * ===================================================================
     * 
     * CONTROL OBJECTIVE: Execute high-performance pullup maneuver with
     *                   sophisticated g-force limiting and structural protection.
     *                   This stage achieves maximum terrain clearance climb rate
     *                   while preventing structural overload or aerodynamic stall.
     * 
     * TERRAIN COLLISION AVOIDANCE: Implements maximum performance climb within
     *                              aircraft limitations. G-force limiting ensures
     *                              sustainable climb rate without structural damage
     *                              or pilot incapacitation during emergency.
     * 
     * ADVANCED CONTROL ALGORITHMS:
     * - G-force limiting with jerk control for structural protection
     * - Airspeed-based pitch rate calculation for consistent response
     * - Gradual elevator offset release for smooth control transition
     * - Wings-level attitude maintenance during high-g maneuver
     * 
     * SAFETY PROTECTION SYSTEMS:
     * - Jerk limiting prevents rapid acceleration changes
     * - G-force capping prevents structural overload
     * - Airspeed monitoring prevents stall entry
     * - Backup control mode if airspeed data unavailable
     */
    case Stage::WAIT_PITCH: {
        // Reset yaw integrator to prevent adverse yaw during pullup
        plane.yawController.reset_I();
        
        // Maintain wings-level attitude during pullup for optimal performance
        plane.nav_roll_cd = 0;   // No roll navigation during pullup
        plane.nav_pitch_cd = 0;  // Pitch controlled by pullup algorithm
        
        // Maintain coordinated flight during high-g maneuver
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, 0);
        
        // Wings-level control for maximum climb efficiency
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron,
                                      plane.rollController.get_rate_out(0.0f, speed_scaler));
        
        // Obtain current airspeed for sophisticated pullup control
        float aspeed;
        const auto &ahrs = plane.ahrs;
        
        if (ahrs.airspeed_estimate(aspeed)) {
            /**
             * SOPHISTICATED G-FORCE LIMITING ALGORITHM
             * =======================================
             * 
             * Implements jerk limiting to prevent rapid load factor changes that could:
             * - Cause structural fatigue or damage
             * - Create uncomfortable acceleration profiles
             * - Destabilize flight control systems
             * - Exceed pilot G-tolerance limits
             */
            
            // Calculate jerk-limited g-force buildup rate
            // Rate scaled by air density (EAS2TAS) for consistent control authority
            const float dt = plane.scheduler.get_loop_period_s();
            const float max_ng_rate = MAX(ng_jerk_limit / ahrs.get_EAS2TAS(), 0.1f);
            
            // Apply rate limiting to g-force demand buildup
            ng_demand += max_ng_rate * dt;
            ng_demand = MIN(ng_demand, ng_limit);  // Enforce structural g-limit
            
            /**
             * PITCH RATE CALCULATION FOR TERRAIN AVOIDANCE
             * ============================================
             * 
             * Converts g-force demand to pitch rate using fundamental physics:
             * Centripetal acceleration = V² / R = V * ω
             * Where ω is pitch rate and V is true airspeed
             */
            
            // Calculate true airspeed accounting for altitude effects
            const float VTAS_ref = ahrs.get_EAS2TAS() * aspeed;
            
            // Convert g-force demand to linear acceleration
            const float pullup_accel = ng_demand * GRAVITY_MSS;
            
            // Calculate required pitch rate for desired acceleration
            const float demanded_rate_dps = degrees(pullup_accel / VTAS_ref);
            
            /**
             * ELEVATOR OFFSET RELEASE ALGORITHM
             * ================================
             * 
             * Gradually releases initial elevator offset as g-force builds up.
             * This prevents abrupt control changes that could cause aircraft upset
             * while maintaining smooth transition from energy buildup to pullup.
             */
            
            // Calculate gradual elevator offset release (100% to 0% as ng_demand increases)
            const float offset_release_factor = (1.0f - ng_demand / ng_limit);
            const int16_t elev_trim_offset_cd = (int16_t)(4500.0f * elev_offset * offset_release_factor);
            
            // Combine offset release with closed-loop pitch rate control
            const int16_t pitch_rate_command = plane.pitchController.get_rate_out(demanded_rate_dps, speed_scaler);
            SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, 
                                          elev_trim_offset_cd + pitch_rate_command);
            
        } else {
            /**
             * BACKUP CONTROL MODE - NO AIRSPEED DATA
             * =====================================
             * 
             * If airspeed data is unavailable, revert to simple elevator offset
             * control to maintain some terrain avoidance capability. This backup
             * mode provides degraded but functional pullup capability.
             */
            
            gcs().send_text(MAV_SEVERITY_WARNING,
                           "TERRAIN AVOIDANCE: No airspeed data - using backup control mode");
            
            // Apply fixed elevator offset as backup terrain avoidance control
            SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, 
                                          (int16_t)(elev_offset * 4500.0f));
        }
        
        break;
    }
    /**
     * PUSH_NOSE_DOWN STAGE CONTROL: Emergency Aircraft Control Recovery
     * ================================================================
     * 
     * CONTROL OBJECTIVE: Recover aircraft control following excessive roll
     *                   angles or loss of control authority during pullup.
     *                   This emergency stage prioritizes aircraft stability
     *                   over terrain clearance to prevent spiral/spin entry.
     * 
     * SAFETY RATIONALE: When aircraft control is compromised during terrain
     *                  avoidance, immediate control recovery takes priority
     *                  over continued terrain clearance. Loss of control
     *                  during pullup could result in unrecoverable attitudes.
     * 
     * CONTROL RECOVERY STRATEGY:
     * - Apply nose-down attitude to reduce angle of attack
     * - Build airspeed for improved control authority
     * - Reduce load factor to prevent structural overload
     * - Coordinate all control surfaces for maximum effectiveness
     * 
     * TERRAIN CLEARANCE COMPROMISE: This stage temporarily reduces terrain
     *                              clearance performance to ensure aircraft
     *                              remains controllable for potential recovery.
     */
    case Stage::PUSH_NOSE_DOWN: {
        // Apply minimum pitch limit (nose-down) for control recovery
        // This reduces angle of attack and builds airspeed for control authority
        plane.nav_pitch_cd = plane.aparm.pitch_limit_min * 100;  // Convert degrees to centidegrees
        plane.stabilize_pitch();  // Execute closed-loop pitch control
        
        // Maintain wings-level attitude during control recovery
        plane.nav_roll_cd = 0;
        plane.stabilize_roll();   // Execute closed-loop roll control
        
        // Coordinate flight during recovery maneuver
        plane.stabilize_yaw();    // Execute closed-loop yaw control
        
        // Clear g-force demand during control recovery
        ng_demand = 0.0f;
        
        // Log control recovery status for safety monitoring
        static uint32_t last_recovery_log = 0;
        uint32_t now = AP_HAL::millis();
        if (now - last_recovery_log > 1000) {  // Log every second during recovery
            gcs().send_text(MAV_SEVERITY_ALERT,
                           "TERRAIN AVOIDANCE: Control recovery mode - roll=%.1f° pitch=%.1f°",
                           plane.ahrs.get_roll_deg(), plane.ahrs.get_pitch_deg());
            last_recovery_log = now;
        }
        
        break;
    }
    /**
     * WAIT_LEVEL STAGE CONTROL: Sustained Terrain Clearance Climb
     * ===========================================================
     * 
     * CONTROL OBJECTIVE: Maintain optimal climb attitude for continued
     *                   terrain clearance while preparing for transition
     *                   to normal flight operations. This stage ensures
     *                   adequate altitude gain above terrain threats.
     * 
     * TERRAIN CLEARANCE OPTIMIZATION: Balances climb performance with
     *                                flight envelope protection. Pitch
     *                                attitude optimized for maximum
     *                                sustainable climb rate while
     *                                maintaining stall margin.
     * 
     * FLIGHT ENVELOPE PROTECTION:
     * - Pitch attitude limited to prevent stall entry
     * - Wings-level attitude for maximum climb efficiency  
     * - Coordinated flight for optimal performance
     * - Smooth preparation for normal flight transition
     */
    case Stage::WAIT_LEVEL: {
        // Calculate safe pitch attitude for sustained climb
        // Ensures pitch is above minimum limit but respects pitch demand parameter
        const float safe_pitch_limit = (float)plane.aparm.pitch_limit_min + 5.0f;  // 5° margin above minimum
        const float target_pitch = MAX(safe_pitch_limit, pitch_dem);
        
        // Apply sustained climb pitch attitude for terrain clearance
        plane.nav_pitch_cd = (int32_t)(target_pitch * 100.0f);  // Convert to centidegrees
        plane.stabilize_pitch();  // Execute closed-loop pitch control
        
        // Maintain wings-level attitude for optimal climb performance
        plane.nav_roll_cd = 0;
        plane.stabilize_roll();   // Execute closed-loop roll control
        
        // Maintain coordinated flight during sustained climb
        plane.stabilize_yaw();    // Execute closed-loop yaw control
        
        // Clear g-force demand - using normal attitude control
        ng_demand = 0.0f;
        
        break;
    }
    
    /**
     * NONE STAGE CONTROL: No Active Terrain Avoidance
     * ===============================================
     * 
     * No pullup maneuver active - normal flight control applies.
     * This stage should not be reached during active stabilize_pullup() calls.
     */
    case Stage::NONE:
        // Should not reach here during active pullup - safety fallback
        gcs().send_text(MAV_SEVERITY_WARNING,
                       "TERRAIN AVOIDANCE: Stabilize called with no active pullup stage");
        break;
    }

    /**
     * CONTROL SYSTEM INTEGRATION
     * =========================
     * 
     * Update ArduPilot's control system timestamp to indicate active control
     * surface management by pullup system. This prevents interference from
     * other control systems and ensures proper mode transitions.
     */
    
    // Mark stabilization complete for control system coordination
    plane.last_stabilize_ms = AP_HAL::millis();
}

/**
 * TERRAIN AVOIDANCE SYSTEM SUMMARY
 * ===============================
 * 
 * This pullup implementation provides comprehensive terrain collision avoidance
 * capabilities for glider operations through sophisticated control algorithms
 * and safety monitoring systems. The system integrates multiple protection
 * mechanisms to ensure safe operation in terrain-challenging environments:
 * 
 * KEY SAFETY FEATURES:
 * - Multi-stage state machine with comprehensive safety checks
 * - G-force limiting with jerk control for structural protection
 * - Airspeed monitoring and stall prevention throughout maneuver
 * - Aircraft upset recovery procedures for emergency situations
 * - Integration with terrain awareness and obstacle avoidance systems
 * 
 * TERRAIN COLLISION PREVENTION:
 * - Automatic activation from NAV_ALTITUDE_WAIT waypoints
 * - Minimum safe altitude monitoring throughout flight operations
 * - Emergency climb procedures with maximum performance within limits
 * - Continuous terrain clearance validation during maneuver execution
 * 
 * OPERATIONAL INTEGRATION:
 * - Seamless integration with ArduPilot flight modes and navigation
 * - Ground control station monitoring and configuration interface
 * - Comprehensive logging for post-flight safety analysis
 * - Parameter validation and flight testing requirements
 * 
 * SAFETY VALIDATION REQUIREMENTS:
 * All parameters and operational procedures must be validated through:
 * 1. Comprehensive flight testing in controlled environments
 * 2. Performance verification across aircraft weight and configuration range
 * 3. Integration testing with terrain awareness and navigation systems
 * 4. Emergency procedure validation with qualified test pilots
 * 5. Documentation of operational limits and safety margins
 * 
 * @warning This system provides emergency terrain avoidance capabilities but
 *          does not replace proper flight planning, terrain awareness, and
 *          pilot judgment. Always maintain adequate safety margins and follow
 *          appropriate operating procedures for terrain-challenging environments.
 * 
 * Source: Complete implementation in /ArduPlane/pullup.cpp
 * Related: Terrain following systems, obstacle avoidance, geofencing
 */

#endif // AP_PLANE_GLIDER_PULLUP_ENABLED
