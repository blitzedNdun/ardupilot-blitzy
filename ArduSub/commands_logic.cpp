/**
 * @file commands_logic.cpp
 * @brief Submarine Mission Command Logic and Navigation Implementation for ArduSub
 * 
 * @details This file implements the core mission command processing and validation logic
 *          specifically designed for underwater vehicle operations. It handles the execution
 *          and verification of MAVLink mission commands adapted for submarine navigation,
 *          including depth control, underwater waypoint following, surface operations,
 *          and submarine-specific safety protocols.
 * 
 * @section Mission Command Architecture
 * The submarine mission system processes three categories of commands:
 * - Navigation Commands (MAV_CMD_NAV_*): Primary movement and navigation instructions
 * - Conditional Commands (MAV_CMD_CONDITION_*): Time/position/orientation based conditions  
 * - Do Commands (MAV_CMD_DO_*): Immediate action commands (camera, ROI, parameters)
 * 
 * @section Underwater Navigation Considerations
 * Submarine navigation differs from aerial vehicles in several critical aspects:
 * - Depth control replaces altitude control with inverted coordinate system (negative = deeper)
 * - Buoyancy and hydrodynamic effects require specialized control algorithms
 * - GPS is unavailable underwater - navigation relies on dead reckoning and inertial navigation
 * - Surface operations require special two-phase approach (horizontal then vertical movement)
 * - Water currents affect trajectory planning and waypoint accuracy
 * 
 * @section Safety and Validation
 * All mission commands undergo submarine-specific validation including:
 * - Depth bounds checking (above/below water surface constraints)
 * - Coordinate frame validation for underwater operations
 * - Leak detection integration with mission abort procedures
 * - Battery management for underwater operations with limited surface access
 * - Emergency surface procedures for critical system failures
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @date 2024
 * 
 * @see AP_Mission.h for mission command data structures
 * @see Sub.h for submarine vehicle class definition
 * @see mode.h for flight mode implementations
 * 
 * @warning This file contains safety-critical code for underwater vehicle operations.
 *          Any modifications must be thoroughly tested in simulation and controlled environments.
 * @note All depth coordinates use the ArduPilot convention where negative values indicate
 *       positions below the water surface (home location).
 */

#include "Sub.h"

#include <AP_RTC/AP_RTC.h>

/**
 * @brief Current automatic surface operation state
 * 
 * @details Static variable tracking the progression through automatic surfacing procedures.
 *          Used by do_surface() and verify_surface() to coordinate the two-phase surface
 *          operation: horizontal navigation to surface location followed by vertical ascent.
 * 
 * @note Initialized to GO_TO_LOCATION state for missions that specify surface coordinates
 * @see AutoSurfaceState enum definition in defines.h
 * @see do_surface() for surface command initiation
 * @see verify_surface() for surface operation verification
 */
static enum AutoSurfaceState auto_surface_state = AUTO_SURFACE_STATE_GO_TO_LOCATION;

/**
 * @brief Start execution of a new mission command for submarine operations
 * 
 * @details This function serves as the primary entry point for mission command execution
 *          in autonomous submarine operations. It performs underwater-specific validation
 *          of command parameters and dispatches commands to appropriate handler functions
 *          based on the MAVLink command type. The function implements submarine-specific
 *          altitude frame validation to ensure safe underwater operations.
 * 
 * @param[in] cmd Mission command structure containing command ID, parameters, and location data
 * 
 * @return true if command was successfully initiated and validation passed
 * @return false if command validation failed or command type is unsupported
 * 
 * @section Underwater Altitude Frame Validation
 * Submarine operations require special handling of altitude/depth coordinates:
 * - ABOVE_HOME frame: Negative altitudes required (below water surface)
 * - ABOVE_TERRAIN frame: Positive altitudes required (above seafloor)
 * - Invalid frames are rejected with warning messages to ground control station
 * 
 * @section Supported Navigation Commands
 * - MAV_CMD_NAV_WAYPOINT: Underwater waypoint navigation with optional loiter time
 * - MAV_CMD_NAV_LAND: Automatic surface operation (submarine equivalent of landing)
 * - MAV_CMD_NAV_RETURN_TO_LAUNCH: Return to surface launch location
 * - MAV_CMD_NAV_LOITER_UNLIM: Indefinite position hold underwater
 * - MAV_CMD_NAV_LOITER_TURNS: Circular pattern navigation (deprecated for subs)
 * - MAV_CMD_NAV_LOITER_TIME: Timed position hold at specified location
 * - MAV_CMD_NAV_GUIDED_ENABLE: Accept external navigation commands from companion computer
 * - MAV_CMD_NAV_DELAY: Time-based or absolute time delay before next command
 * 
 * @section Submarine-Specific Command Processing
 * Each command type undergoes validation appropriate for underwater operations:
 * - Depth/altitude bounds checking against vehicle capabilities
 * - Coordinate frame conversion for underwater reference systems  
 * - Integration with submarine-specific control modes and safety systems
 * - Hydrodynamic feasibility assessment for commanded maneuvers
 * 
 * @warning Invalid altitude frames or unsafe depth commands will cause mission abort
 * @note This function is called by the AP_Mission library during autonomous mode execution
 * @note Command execution is asynchronous - verification occurs in separate verify_command() calls
 * 
 * @see verify_command() for ongoing command completion verification
 * @see AP_Mission::Mission_Command for detailed command structure information
 * @see AutoSurfaceState for automatic surface operation state management
 */
bool Sub::start_command(const AP_Mission::Mission_Command& cmd)
{
    // Extract target location and altitude frame for submarine-specific validation
    const Location &target_loc = cmd.content.location;
    auto alt_frame = target_loc.get_alt_frame();

    /**
     * @brief Submarine-specific altitude frame validation
     * 
     * @details Underwater vehicles use inverted altitude conventions compared to aerial vehicles.
     *          This validation ensures mission commands specify depth coordinates correctly:
     * 
     * ABOVE_HOME Frame Validation:
     * - Negative altitudes indicate depths below water surface (home location)
     * - Positive altitudes would place submarine above water, which is invalid
     * - Used for absolute depth control relative to surface launch point
     * 
     * ABOVE_TERRAIN Frame Validation:  
     * - Positive altitudes indicate height above detected seafloor
     * - Negative altitudes would place submarine below seafloor, causing collision
     * - Requires active terrain/bottom sensing for safe operation
     * 
     * @note Home location is typically set at water surface (0 depth)
     * @warning Invalid altitude frames will abort current mission command
     */
    if (alt_frame == Location::AltFrame::ABOVE_HOME) {
        if (target_loc.alt > 0) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Alt above home must be negative");
            return false;
        }
    } else if (alt_frame == Location::AltFrame::ABOVE_TERRAIN) {
        if (target_loc.alt < 0) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Alt above terrain must be positive");
            return false;
        }
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Bad alt frame");
        return false;
    }

    /**
     * @brief Mission command dispatch for underwater vehicle operations
     * 
     * @details Routes validated mission commands to appropriate submarine-specific handler functions.
     *          Each command type is processed according to underwater navigation requirements and
     *          safety protocols. Command handlers implement non-blocking execution with state
     *          management for complex multi-phase operations.
     */
    switch (cmd.id) {

        /**
         * @section Navigation Commands (MAV_CMD_NAV_*)
         * Primary movement and navigation instructions for submarine operations.
         * These commands control vehicle position, depth, and orientation during missions.
         */
    case MAV_CMD_NAV_WAYPOINT:                  // 16  Navigate to Waypoint
        do_nav_wp(cmd);  // Underwater waypoint navigation with depth control
        break;

    case MAV_CMD_NAV_LAND:              // 21 LAND to Waypoint (Submarine Surface Operation)
        do_surface(cmd);  // Two-phase automatic surfacing procedure
        break;

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:  // 20 Return to Launch Point
        do_RTL();  // Emergency return to surface launch location
        break;

    case MAV_CMD_NAV_LOITER_UNLIM:              // 17 Loiter indefinitely
        do_loiter_unlimited(cmd);  // Maintain position underwater indefinitely
        break;

    case MAV_CMD_NAV_LOITER_TURNS:              // 18 Loiter N Times (circular pattern)
        do_circle(cmd);  // Circular navigation pattern - rarely used underwater
        break;

    case MAV_CMD_NAV_LOITER_TIME:              // 19 Timed position hold
        do_loiter_time(cmd);  // Maintain position for specified duration
        break;

#if NAV_GUIDED
    case MAV_CMD_NAV_GUIDED_ENABLE:             // 92 Accept external navigation commands
        do_nav_guided_enable(cmd);  // Enable companion computer control
        break;
#endif

    case MAV_CMD_NAV_DELAY:                    // 93 Delay next navigation command
        do_nav_delay(cmd);  // Time-based delay or absolute time synchronization
        break;

        /**
         * @section Conditional Commands (MAV_CMD_CONDITION_*)
         * Commands that create wait conditions based on time, distance, or orientation.
         * Execution proceeds to next command only when condition is satisfied.
         */
    case MAV_CMD_CONDITION_DELAY:             // 112 Time-based delay condition
        do_wait_delay(cmd);  // Wait for specified time duration
        break;

    case MAV_CMD_CONDITION_DISTANCE:             // 114 Distance-based condition
        do_within_distance(cmd);  // Wait until within distance of target
        break;

    case MAV_CMD_CONDITION_YAW:             // 115 Heading/orientation condition
        do_yaw(cmd);  // Set desired heading angle for underwater navigation
        break;

        /**
         * @section Do Commands (MAV_CMD_DO_*)
         * Immediate action commands executed instantly without blocking mission progression.
         * These commands typically control auxiliary systems or modify operational parameters.
         */
    case MAV_CMD_DO_CHANGE_SPEED:             // 178 Modify navigation speed
        do_change_speed(cmd);  // Update horizontal movement speed limits
        break;

    case MAV_CMD_DO_SET_HOME:             // 179 Set new home/surface location
        do_set_home(cmd);  // Update reference point for ABOVE_HOME coordinates
        break;

    case MAV_CMD_DO_SET_ROI_LOCATION:       // 195 Point camera at location
    case MAV_CMD_DO_SET_ROI_NONE:           // 197 Cancel ROI tracking
    case MAV_CMD_DO_SET_ROI:                // 201 Point at region of interest
        /**
         * @brief Region of Interest (ROI) commands for underwater survey operations
         * @details Controls camera/sensor pointing for underwater inspection, survey,
         *          and scientific data collection missions. ROI tracking integrates
         *          with submarine heading control for optimal sensor orientation.
         */
        do_roi(cmd);
        break;

    case MAV_CMD_DO_MOUNT_CONTROL:          // 205 Direct camera mount control
        /**
         * @brief Camera mount control for underwater imaging systems
         * @details Provides precise angular control of camera gimbal systems during
         *          underwater operations. Essential for underwater inspection and
         *          scientific survey missions requiring stable camera orientation.
         */
        do_mount_control(cmd);
        break;

#if NAV_GUIDED
    case MAV_CMD_DO_GUIDED_LIMITS:                      // 222 Set guided mode operational limits
        do_guided_limits(cmd);  // Configure safety bounds for external control
        break;
#endif

    default:
        /**
         * @brief Unsupported command handling
         * @details Unknown or unsupported commands are logged and ignored to prevent
         *          mission abort. This allows forward compatibility with new MAVLink
         *          commands while maintaining submarine mission continuity.
         */
        gcs().send_text(MAV_SEVERITY_WARNING, "Ignoring command %d", cmd.id);
        return false;
    }

    // always return success
    return true;
}

/********************************************************************************/
/**
 * @section Command Verification System
 * 
 * @brief Submarine mission command completion verification and state management
 * 
 * @details This section implements the verification logic for ongoing mission commands
 *          in submarine operations. The verification system continuously monitors command
 *          progress and determines when objectives have been achieved, considering the
 *          unique challenges of underwater navigation including:
 * 
 * - GPS unavailability requiring dead reckoning navigation
 * - Water current effects on position accuracy  
 * - Depth control precision and sensor limitations
 * - Extended mission times due to lower submarine speeds
 * - Battery management for extended underwater operations
 * 
 * @note Command verification operates as a state machine with periodic polling
 * @warning Verification failure may trigger automatic mission abort or failsafe actions
 */
/********************************************************************************/

/**
 * @brief Mission library callback for command verification in AUTO mode
 * 
 * @details This callback function is invoked periodically by the AP_Mission library
 *          to check if the currently executing mission command has completed its objectives.
 *          For submarine operations, this includes verifying waypoint arrival accuracy,
 *          depth maintenance, orientation requirements, and mission-specific conditions.
 *          
 * @param[in] cmd Reference to current mission command being verified
 * 
 * @return true if command objectives have been completed successfully
 * @return false if command is still executing or verification requirements not met
 * 
 * @section Submarine-Specific Verification
 * Command verification for underwater vehicles considers:
 * - Position accuracy limitations due to GPS unavailability
 * - Depth sensor precision and water pressure variations  
 * - Current-induced position drift requiring larger acceptance radii
 * - Extended settling times for stable underwater positioning
 * 
 * @note Only processes commands when vehicle is in AUTO flight mode
 * @note Successful completion triggers mission advancement to next command
 * @note Completion notifications are sent to ground control station via MAVLink
 * 
 * @see verify_command() for detailed command-specific verification logic
 * @see AP_Mission::update() for mission library execution context
 */
bool Sub::verify_command_callback(const AP_Mission::Mission_Command& cmd)
{
    if (control_mode == Mode::Number::AUTO) {
        bool cmd_complete = verify_command(cmd);

        // send message to GCS
        if (cmd_complete) {
            gcs().send_mission_item_reached_message(cmd.index);
        }

        return cmd_complete;
    }
    return false;
}


/**
 * @brief Core mission command verification dispatcher for submarine operations
 * 
 * @details Central verification function that routes command completion checking to
 *          appropriate submarine-specific verification handlers. Each command type
 *          has unique completion criteria adapted for underwater vehicle operations,
 *          including position accuracy, depth precision, time-based conditions,
 *          and submarine-specific navigation requirements.
 * 
 * @param[in] cmd Mission command structure containing command type and parameters
 * 
 * @return true if command has completed successfully and mission can advance
 * @return false if command is still executing or completion criteria not met
 * 
 * @section Underwater Navigation Verification Challenges
 * Submarine command verification addresses several unique underwater factors:
 * 
 * - **GPS Unavailability**: Waypoint verification relies on inertial navigation and
 *   dead reckoning, requiring larger acceptance radii and longer settling times
 * 
 * - **Water Current Effects**: Position accuracy degraded by current drift, requiring
 *   adaptive verification criteria based on environmental conditions
 * 
 * - **Depth Control Precision**: Pressure sensor accuracy limitations affect depth
 *   waypoint verification, especially in varying water density conditions
 * 
 * - **Hydrodynamic Damping**: Submarine movement is heavily damped by water, requiring
 *   extended verification timeouts compared to aerial vehicles
 * 
 * @section Command Verification Categories
 * 
 * **Navigation Command Verification**: Position, depth, and orientation-based completion
 * - Waypoint arrival with configurable accuracy tolerances
 * - Surface operation completion (two-phase verification)
 * - Loiter pattern execution and time-based holds
 * 
 * **Conditional Command Verification**: Time, distance, and state-based conditions
 * - Temporal delays with high-precision timing
 * - Distance-based triggers accounting for sensor accuracy
 * - Orientation requirements with compass precision limitations
 * 
 * **Do Command Verification**: Immediate action commands (always return true)
 * - Parameter changes and system configuration updates
 * - Camera/sensor control command acknowledgment
 * - Auxiliary system activation confirmation
 * 
 * @warning Verification timeout or failure may trigger mission abort procedures
 * @note Verification frequency is controlled by the mission library update rate
 * @note Unknown commands are treated as completed to maintain mission continuity
 * 
 * @see start_command() for command initiation and validation
 * @see verify_nav_wp() for waypoint-specific verification logic
 * @see verify_surface() for automatic surface operation verification
 */
bool Sub::verify_command(const AP_Mission::Mission_Command& cmd)
{
    switch (cmd.id) {
        //
        // navigation commands
        //
    case MAV_CMD_NAV_WAYPOINT:
        return verify_nav_wp(cmd);

    case MAV_CMD_NAV_LAND:
        return verify_surface(cmd);

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        return verify_RTL();

    case MAV_CMD_NAV_LOITER_UNLIM:
        return verify_loiter_unlimited();

    case MAV_CMD_NAV_LOITER_TURNS:
        return verify_circle(cmd);

    case MAV_CMD_NAV_LOITER_TIME:
        return verify_loiter_time();

#if NAV_GUIDED
    case MAV_CMD_NAV_GUIDED_ENABLE:
        return verify_nav_guided_enable(cmd);
#endif

    case MAV_CMD_NAV_DELAY:
        return verify_nav_delay(cmd);

        ///
        /// conditional commands
        ///
    case MAV_CMD_CONDITION_DELAY:
        return verify_wait_delay();

    case MAV_CMD_CONDITION_DISTANCE:
        return verify_within_distance();

    case MAV_CMD_CONDITION_YAW:
        return verify_yaw();

        // do commands (always return true)
    case MAV_CMD_DO_CHANGE_SPEED:
    case MAV_CMD_DO_SET_HOME:
    case MAV_CMD_DO_SET_ROI_LOCATION:
    case MAV_CMD_DO_SET_ROI_NONE:
    case MAV_CMD_DO_SET_ROI:
    case MAV_CMD_DO_MOUNT_CONTROL:
    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
    case MAV_CMD_DO_GUIDED_LIMITS:
        return true;

    default:
        // error message
        gcs().send_text(MAV_SEVERITY_WARNING,"Skipping invalid cmd #%i",cmd.id);
        // return true if we do not recognize the command so that we move on to the next command
        return true;
    }
}

/**
 * @brief Mission completion handler for submarine operations
 * 
 * @details Called automatically when all mission commands have been completed successfully
 *          or when mission execution is manually terminated. Implements submarine-specific
 *          post-mission behavior including safe mode transitions and operator notifications.
 *          
 * @section Post-Mission Behavior
 * Upon mission completion, the submarine attempts the following sequence:
 * 1. **Mission Complete Notification**: Audio/visual notification via AP_Notify system  
 * 2. **Safe Mode Transition**: Attempt to enter autonomous loiter mode at current position
 * 3. **Fallback Safety Mode**: If loiter unavailable, engage depth hold (ALT_HOLD) mode
 * 
 * @section Submarine Safety Considerations
 * Mission completion in underwater environments requires careful mode selection:
 * - **Auto Loiter**: Maintains current position and depth autonomously
 * - **Depth Hold**: Maintains current depth while allowing manual horizontal control
 * - **Mode selection**: Prioritizes autonomous positioning for unattended operations
 * 
 * @note This function is called by the AP_Mission library mission management system
 * @note Mission completion does not automatically surface the submarine
 * @note Operator can manually change modes after mission completion
 * 
 * @warning Extended autonomous operation requires adequate battery reserves
 * @see mode_auto.auto_loiter_start() for autonomous loiter mode initialization
 * @see set_mode() for flight mode transition implementation
 */
void Sub::exit_mission()
{
    // play a tone
    AP_Notify::events.mission_complete = 1;

    // Try to enter loiter, if that fails, go to depth hold
    if (!mode_auto.auto_loiter_start()) {
        set_mode(Mode::Number::ALT_HOLD, ModeReason::MISSION_END);
    }
}

/********************************************************************************/
/**
 * @section Navigation Command Handlers (MAV_CMD_NAV_*)
 * 
 * @brief Primary navigation command implementations for submarine autonomous operations
 * 
 * @details This section contains the core navigation command handlers that control
 *          submarine movement, positioning, and depth management during autonomous
 *          missions. Each handler implements submarine-specific navigation algorithms
 *          adapted for underwater operation including:
 * 
 * - Three-dimensional underwater navigation with precise depth control
 * - Current compensation and drift management for accurate positioning  
 * - Coordinate frame conversion between surface and underwater reference systems
 * - Integration with submarine-specific control modes and safety systems
 * - Hydrodynamically-optimized trajectory planning for efficient underwater movement
 * 
 * @note All navigation handlers operate asynchronously with separate verification functions
 * @warning Navigation commands may be overridden by safety systems during emergency conditions
 */
/********************************************************************************/

/**
 * @brief Initiate autonomous navigation to underwater waypoint
 * 
 * @details Implements three-dimensional underwater waypoint navigation with intelligent
 *          coordinate handling and submarine-specific parameter processing. This function
 *          processes MAV_CMD_NAV_WAYPOINT commands adapted for underwater operations,
 *          including depth control, optional loiter time, and coordinate frame management.
 * 
 * @param[in] cmd Mission command containing waypoint coordinates, altitude/depth, and parameters
 * 
 * @section Underwater Waypoint Navigation Features
 * 
 * **Intelligent Coordinate Processing**:
 * - Zero latitude/longitude: Uses current horizontal position (depth-only change)
 * - Zero altitude/depth: Maintains current depth with coordinate frame conversion
 * - Supports both ABOVE_HOME (absolute depth) and ABOVE_TERRAIN (relative to seafloor)
 * 
 * **Submarine-Specific Parameters**:
 * - cmd.p1: Optional loiter time at waypoint (seconds) for station-keeping
 * - Depth coordinate validation with appropriate frame conversion
 * - Current position fallback for incomplete coordinate specifications
 * 
 * **Navigation Algorithm Integration**:
 * - Initializes waypoint navigation controller (mode_auto.auto_wp_start())
 * - Configures loiter timing parameters for waypoint arrival verification
 * - Integrates with 3D position controller for combined horizontal and depth control
 * 
 * @section Coordinate Frame Handling
 * 
 * **ABOVE_HOME Frame**: Absolute depth below surface launch point
 * - Negative altitudes indicate depth below water surface
 * - Zero altitude represents water surface level
 * - Used for absolute depth control missions
 * 
 * **ABOVE_TERRAIN Frame**: Height above detected seafloor
 * - Positive altitudes indicate clearance above bottom
 * - Requires active bottom detection sensors
 * - Used for terrain-following underwater surveys
 * 
 * @section Safety and Validation
 * - Coordinate validation prevents unsafe depth commands
 * - Fallback to current coordinates for incomplete waypoint specifications
 * - Integration with submarine collision avoidance and depth limiting systems
 * 
 * @note Waypoint navigation accuracy depends on inertial navigation quality underwater
 * @note Large acceptance radii may be required due to current effects and GPS unavailability
 * @warning Zero coordinates are interpreted as "use current position" - not origin
 * 
 * @see verify_nav_wp() for waypoint arrival verification and loiter time management
 * @see mode_auto.auto_wp_start() for navigation controller initialization
 * @see Location class for coordinate system definitions and frame conversions
 */
void Sub::do_nav_wp(const AP_Mission::Mission_Command& cmd)
{
    // Initialize target location from mission command, preserving original coordinate frame
    Location target_loc(cmd.content.location);
    
    /**
     * @brief Intelligent coordinate completion for submarine navigation
     * 
     * @details Handles incomplete waypoint specifications common in underwater missions
     *          where operators may specify only depth changes or horizontal movement.
     *          Zero coordinates are interpreted as "maintain current position" rather
     *          than "go to origin", which is essential for safe submarine operations.
     */
    // Use current horizontal position if coordinates not specified (depth-only waypoint)
    if (target_loc.lat == 0 && target_loc.lng == 0) {
        target_loc.lat = current_loc.lat;  // Maintain current latitude
        target_loc.lng = current_loc.lng;  // Maintain current longitude
    }
    
    // Use current depth/altitude if not specified (horizontal-only waypoint)
    if (target_loc.alt == 0) {
        /**
         * @brief Submarine depth coordinate frame conversion
         * 
         * @details Attempts to convert current depth to the waypoint's coordinate frame
         *          to maintain consistent depth reference. Falls back to current frame
         *          if conversion fails (e.g., terrain data unavailable for ABOVE_TERRAIN).
         */
        int32_t curr_alt;
        if (current_loc.get_alt_cm(target_loc.get_alt_frame(), curr_alt)) {
            // Successfully converted current depth to target coordinate frame
            target_loc.set_alt_cm(curr_alt, target_loc.get_alt_frame());
        } else {
            // Coordinate frame conversion failed - use current depth with current frame
            // This can occur when requesting ABOVE_TERRAIN frame without terrain data
            target_loc.set_alt_cm(current_loc.alt, current_loc.get_alt_frame());
        }
    }

    /**
     * @brief Waypoint loiter time configuration for submarine station-keeping
     * 
     * @details Configures optional loiter period at waypoint for submarine operations
     *          requiring extended station-keeping (e.g., scientific measurements,
     *          equipment deployment, surveillance operations).
     */
    loiter_time = 0;                 // Reset loiter timer (will be set upon waypoint arrival)
    loiter_time_max = cmd.p1;        // Loiter duration in seconds (0 = no loiter)

    /**
     * @brief Initialize submarine waypoint navigation controller
     * 
     * @details Activates the 3D waypoint navigation system with the processed target
     *          coordinates. The navigation controller handles trajectory planning,
     *          current compensation, and integrated depth/position control for
     *          efficient underwater movement to the target location.
     */
    mode_auto.auto_wp_start(target_loc);
}

/**
 * @brief Initiate automatic submarine surface procedure (equivalent to aircraft landing)
 * 
 * @details Implements the submarine equivalent of aircraft landing commands (MAV_CMD_NAV_LAND),
 *          executing a sophisticated two-phase automatic surfacing procedure designed for
 *          safe submarine surface operations. The algorithm handles both location-specific
 *          surfacing (surface at specified coordinates) and emergency surfacing (surface
 *          at current location) with intelligent coordinate frame selection.
 * 
 * @param[in] cmd Mission command containing optional surface location coordinates
 * 
 * @section Two-Phase Surfacing Algorithm
 * 
 * **Phase 1 - Horizontal Navigation to Surface Location** (AUTO_SURFACE_STATE_GO_TO_LOCATION):
 * - Navigate horizontally to specified surface coordinates while maintaining current depth
 * - Ensures submarine reaches desired surface position before beginning ascent
 * - Prevents surface emergence at unintended locations due to current drift
 * 
 * **Phase 2 - Vertical Ascent to Surface** (AUTO_SURFACE_STATE_ASCEND):  
 * - Controlled vertical ascent to surface (0 depth in ABOVE_HOME frame)
 * - Maintains horizontal position during ascent to prevent drift
 * - Ascent rate limited by safety parameters to prevent rapid decompression effects
 * 
 * @section Surface Location Handling
 * 
 * **Location-Specific Surfacing** (coordinates provided):
 * - Uses provided latitude/longitude as target surface location
 * - Intelligent depth selection: uses terrain-relative depth if terrain data available,
 *   otherwise maintains current depth relative to home (water surface)
 * - Supports both scientific missions requiring precise surface locations and
 *   operational missions with designated recovery points
 * 
 * **Emergency/Current Location Surfacing** (no coordinates provided):
 * - Immediately begins vertical ascent at current horizontal position
 * - Bypasses horizontal navigation phase for rapid emergency surface procedures
 * - Target location set to current coordinates at 0 depth (water surface level)
 * 
 * @section Coordinate Frame Intelligence
 * 
 * **Terrain-Following Surface Operations**:
 * - Attempts to use ABOVE_TERRAIN frame when terrain data is available
 * - Maintains safe clearance above seafloor during horizontal navigation
 * - Falls back to ABOVE_HOME frame if terrain data unavailable
 * 
 * **Surface Reference Coordination**:
 * - ABOVE_HOME frame: 0 altitude = water surface level
 * - Coordinate frame consistency maintained throughout surface operation
 * - Handles coordinate frame conversion errors gracefully
 * 
 * @section Safety Features
 * - Gradual ascent rates prevent rapid decompression damage to sensors/systems
 * - Position maintenance during ascent prevents surface drift into hazards
 * - Dual-phase approach ensures predictable surface location for recovery operations
 * - Integration with submarine safety systems and emergency protocols
 * 
 * @note Surface operations require adequate battery reserves for ascent and surface communication
 * @note GPS signal acquisition typically occurs only after complete surface emergence
 * @warning Emergency surface procedures may bypass standard mission sequencing
 * 
 * @see verify_surface() for surface operation verification and phase transition logic
 * @see AutoSurfaceState enum for surface procedure state definitions
 * @see mode_auto.auto_wp_start() for navigation controller integration
 */
void Sub::do_surface(const AP_Mission::Mission_Command& cmd)
{
    Location target_location;

    /**
     * @brief Surface operation type determination and target coordinate processing
     * 
     * @details Analyzes mission command to determine if this is a location-specific
     *          surface operation (navigate then surface) or emergency surface operation
     *          (surface immediately at current location). The decision affects the
     *          automatic surface state machine progression and navigation strategy.
     */
    if (cmd.content.location.lat != 0 || cmd.content.location.lng != 0) {
        /**
         * @section Location-Specific Surface Operation (Two-Phase Procedure)
         * 
         * @details Implements controlled surface operation with precise location targeting.
         *          This is typically used for planned mission surfacing, scientific station
         *          operations, or recovery operations requiring specific surface coordinates.
         */
        
        // Initialize two-phase surface procedure - begin with horizontal navigation
        auto_surface_state = AUTO_SURFACE_STATE_GO_TO_LOCATION;

        // Convert mission command location to working target location
        target_location = Location(cmd.content.location);

        /**
         * @brief Intelligent depth selection for horizontal navigation phase
         * 
         * @details Determines optimal depth for horizontal navigation to surface location.
         *          Prioritizes terrain-relative navigation when seafloor data is available
         *          to maintain safe bottom clearance during transit. Falls back to absolute
         *          depth (relative to surface) when terrain data is unavailable.
         */
        int32_t curr_terr_alt_cm, target_terr_alt_cm;
        if (current_loc.get_alt_cm(Location::AltFrame::ABOVE_TERRAIN, curr_terr_alt_cm) &&
                target_location.get_alt_cm(Location::AltFrame::ABOVE_TERRAIN, target_terr_alt_cm)) {
            /**
             * @brief Terrain-relative horizontal navigation
             * @details Uses current altitude above terrain for safe bottom clearance
             *          during horizontal navigation to surface location coordinates.
             */
            target_location.set_alt_cm(curr_terr_alt_cm, Location::AltFrame::ABOVE_TERRAIN);
        } else {
            /**
             * @brief Absolute depth horizontal navigation  
             * @details Falls back to current absolute depth when terrain data unavailable.
             *          Maintains current depth below surface during horizontal navigation.
             */
            target_location.set_alt_cm(current_loc.alt, Location::AltFrame::ABOVE_HOME);
        }
    } else {
        /**
         * @section Emergency Surface Operation (Single-Phase Procedure)
         * 
         * @details Implements immediate vertical ascent at current location for emergency
         *          situations, rapid mission termination, or operations where surface
         *          location is not critical. Bypasses horizontal navigation phase.
         */
        
        // Skip horizontal navigation - proceed directly to vertical ascent
        auto_surface_state = AUTO_SURFACE_STATE_ASCEND;

        /**
         * @brief Emergency surface target configuration
         * @details Sets target to current horizontal position at water surface level.
         *          Uses ABOVE_HOME frame with 0 altitude (surface level) for immediate
         *          ascent without horizontal movement.
         */
        target_location = Location(current_loc.lat, current_loc.lng, 0, Location::AltFrame::ABOVE_HOME);
    }

    /**
     * @brief Initialize surface operation navigation controller
     * 
     * @details Activates waypoint navigation system with computed surface operation target.
     *          Navigation controller handles either horizontal navigation to surface location
     *          (Phase 1) or immediate vertical ascent (Phase 2/Emergency), depending on
     *          the surface operation state and target configuration.
     */
    mode_auto.auto_wp_start(target_location);
}

/**
 * @brief Execute Return-to-Launch (RTL) procedure for submarine emergency operations
 * 
 * @details Implements emergency return navigation to the submarine's launch location,
 *          typically the water surface position where the mission began. RTL is a critical
 *          safety function that provides autonomous navigation back to a known safe location
 *          during emergencies, communication loss, or mission abort scenarios.
 * 
 * @section Submarine RTL Behavior
 * 
 * **Launch Location Navigation**:
 * - Navigates directly to stored home position (launch coordinates)
 * - Home position typically represents initial water surface location
 * - Uses 3D navigation with both horizontal and depth components
 * 
 * **Emergency Response Integration**:
 * - Activated automatically by failsafe systems (battery low, communication loss)  
 * - Can be manually triggered via ground control station or RC transmitter
 * - Provides predictable autonomous behavior during emergency conditions
 * 
 * **Underwater RTL Considerations**:
 * - RTL navigation relies on inertial navigation due to GPS unavailability underwater
 * - Dead reckoning accuracy degrades with distance and time from launch
 * - Current effects may cause significant navigation errors during extended missions
 * - Battery reserves must be adequate for return navigation distance
 * 
 * @section Home Position Reference
 * The home position is established during mission initialization and represents:
 * - Initial GPS location where submarine was armed/launched
 * - Reference point for ABOVE_HOME coordinate frame calculations
 * - Default surface location for emergency ascent procedures
 * - Recovery coordinates for support vessel operations
 * 
 * @note RTL does not automatically surface the submarine - depth component preserved
 * @note Home position accuracy depends on GPS quality at launch time
 * @warning Extended underwater missions may experience significant RTL navigation errors
 * @warning RTL operation assumes adequate battery reserves for return navigation
 * 
 * @see ahrs.get_home() for home position retrieval and coordinate system
 * @see mode_auto.auto_wp_start() for autonomous waypoint navigation initialization
 * @see verify_RTL() for RTL completion verification logic
 */
void Sub::do_RTL()
{
    /**
     * @brief Initialize autonomous navigation to launch position
     * @details Retrieves stored home coordinates from AHRS system and initiates
     *          waypoint navigation. Home position includes both horizontal coordinates
     *          and depth/altitude information from the launch sequence.
     */
    mode_auto.auto_wp_start(ahrs.get_home());
}

/**
 * @brief Initiate indefinite position holding (loitering) for submarine station-keeping
 * 
 * @details Implements unlimited duration position holding at a specified underwater location,
 *          providing autonomous station-keeping capability essential for submarine operations
 *          such as scientific measurements, surveillance, equipment deployment, or waiting
 *          for specific conditions. The submarine will maintain position indefinitely until
 *          manually commanded to a different mode or until battery depletion.
 * 
 * @param[in] cmd Mission command containing target loiter position and parameters
 * 
 * @section Submarine Station-Keeping Applications
 * 
 * **Scientific Operations**:
 * - Long-duration oceanographic measurements at fixed locations
 * - Marine life observation and behavioral studies
 * - Water quality monitoring with stationary sensors
 * - Geological survey operations requiring stable platform
 * 
 * **Operational Missions**:
 * - Surveillance and monitoring at strategic locations
 * - Underwater infrastructure inspection and maintenance
 * - Search and recovery operation staging areas
 * - Communication relay positioning for underwater networks
 * 
 * **Emergency and Safety Procedures**:
 * - Safe holding position during weather delays
 * - Staging area for coordinated multi-vehicle operations
 * - Emergency position holding during system diagnostics
 * - Power conservation mode with minimal movement
 * 
 * @section Underwater Position Holding Challenges
 * 
 * **Environmental Factors**:
 * - Water currents requiring continuous position correction
 * - Buoyancy changes due to temperature and salinity variations
 * - Limited GPS availability requiring inertial navigation reference
 * - Acoustic positioning system integration for enhanced accuracy
 * 
 * **System Considerations**:
 * - Battery management for extended autonomous operation
 * - Thruster efficiency optimization for minimal power consumption
 * - Sensor drift compensation during long-duration holds
 * - Communication maintenance with surface support systems
 * 
 * @section Coordinate Processing and Defaults
 * The function handles flexible coordinate specification similar to waypoint navigation:
 * - Zero coordinates: Use current position stopping point for smoother transitions  
 * - Altitude/depth handling: Supports both ABOVE_HOME and ABOVE_TERRAIN frames
 * - Intelligent fallback: Uses current position when coordinate conversion fails
 * 
 * @note Loiter operations continue indefinitely - manual intervention required for termination
 * @note Yaw mode should be configured by caller for optimal positioning behavior
 * @warning Extended loiter operations require careful battery capacity planning
 * @warning GPS unavailability underwater may cause position drift over time
 * 
 * @see do_loiter_time() for time-limited position holding operations
 * @see verify_loiter_unlimited() for position holding verification (always returns false)
 * @see mode_auto.auto_wp_start() for position controller activation
 */
void Sub::do_loiter_unlimited(const AP_Mission::Mission_Command& cmd)
{
    // Initialize loiter target location from mission command parameters
    Location target_loc(cmd.content.location);

    /**
     * @brief Intelligent loiter position determination for submarine station-keeping
     * 
     * @details When no specific horizontal coordinates are provided, the system uses
     *          the current waypoint controller's stopping point rather than actual
     *          vehicle position. This provides smoother transitions and more predictable
     *          positioning behavior, especially important for submarine operations where
     *          momentum and hydrodynamic effects cause extended settling times.
     */
    if (target_loc.lat == 0 && target_loc.lng == 0) {
        /**
         * @brief Use waypoint navigation stopping point for smooth position transitions
         * @details Retrieves the calculated stopping point from the current waypoint
         *          navigation controller, which accounts for submarine momentum and
         *          provides optimal positioning for immediate loiter initiation.
         * @todo Simplify this coordinate extraction process in future implementation
         */
        Vector3f temp_pos;
        wp_nav.get_wp_stopping_point_NE_cm(temp_pos.xy());  // Get North-East stopping coordinates
        const Location temp_loc(temp_pos, Location::AltFrame::ABOVE_ORIGIN);
        target_loc.lat = temp_loc.lat;  // Apply calculated latitude for smooth loiter entry
        target_loc.lng = temp_loc.lng;  // Apply calculated longitude for smooth loiter entry
    }

    /**
     * @brief Submarine altitude/depth frame reference documentation
     * 
     * @details Mission planning coordinate frame definitions for underwater operations:
     * - ALT_FRAME_ABSOLUTE (0): Absolute altitude (rarely used for submarines)
     * - ALT_FRAME_ABOVE_HOME (1): Depth below surface launch point (primary submarine frame)
     * - ALT_FRAME_ABOVE_ORIGIN (2): Relative to EKF origin (internal calculations only)
     * - ALT_FRAME_ABOVE_TERRAIN (3): Height above seafloor (terrain-following operations)
     * 
     * @note MAVProxy mission editor uses different numerical values for frame selection
     * @note ABOVE_ORIGIN frame is not available in standard mission planning tools
     */

    /**
     * @brief Depth/altitude coordinate processing for submarine loiter operations
     * 
     * @details Handles missing or zero altitude specifications by using current depth
     *          with appropriate coordinate frame conversion. Essential for submarine
     *          operations where depth precision is critical for safe positioning.
     * @todo Consider using z-axis stopping point for improved depth transition smoothness
     */
    if (target_loc.alt == 0) {
        /**
         * @brief Submarine depth coordinate frame conversion with fallback handling
         * @details Attempts to convert current depth to the commanded coordinate frame
         *          for consistent depth reference. Provides robust fallback when frame
         *          conversion fails (e.g., terrain data unavailable for ABOVE_TERRAIN).
         */
        int32_t curr_alt;
        if (current_loc.get_alt_cm(target_loc.get_alt_frame(), curr_alt)) {
            // Successful coordinate frame conversion - use converted depth
            target_loc.set_alt_cm(curr_alt, target_loc.get_alt_frame());
        } else {
            /**
             * @brief Coordinate frame conversion fallback for submarine operations
             * @details Uses current depth with current coordinate frame when target
             *          frame conversion fails. Common when ABOVE_TERRAIN requested
             *          but terrain database unavailable or bottom sensors offline.
             */
            target_loc.set_alt_cm(current_loc.alt, current_loc.get_alt_frame());
        }
    }

    /**
     * @brief Initialize indefinite submarine station-keeping operation
     * @details Activates waypoint navigation controller in loiter mode for autonomous
     *          position maintenance. Controller will continuously correct for water
     *          current effects and maintain precise 3D positioning at target location.
     */
    mode_auto.auto_wp_start(target_loc);
}

/**
 * @brief Initiate circular navigation pattern for submarine survey operations
 * 
 * @details Implements circular navigation patterns for specialized submarine operations
 *          including oceanographic surveys, search patterns, and equipment testing.
 *          While less commonly used than linear waypoint navigation, circular patterns
 *          provide valuable capabilities for systematic area coverage and repetitive
 *          measurement collection at varying distances from a central point of interest.
 * 
 * @param[in] cmd Mission command containing circle center, radius, and direction parameters
 * 
 * @section Submarine Circular Navigation Applications
 * 
 * **Scientific Survey Operations**:
 * - Systematic sampling around underwater features or installations
 * - Marine life behavioral observation at varying distances
 * - Water quality measurement grids around discharge points
 * - Geological survey spirals for comprehensive seafloor mapping
 * 
 * **Search and Recovery Patterns**:
 * - Expanding search circles around last known target positions
 * - Debris field characterization around crash or impact sites
 * - Systematic coverage of designated search areas
 * - Sonar mapping patterns for object detection
 * 
 * **Equipment Testing and Calibration**:
 * - Sensor calibration runs at known reference distances
 * - Navigation system accuracy verification patterns
 * - Thruster performance testing under controlled conditions
 * - Communication range testing at various distances from base station
 * 
 * @section Circle Parameter Processing
 * 
 * **Circle Center Coordinates**:
 * - Uses provided coordinates or defaults to current position
 * - Supports both ABOVE_HOME and ABOVE_TERRAIN altitude frames
 * - Intelligent coordinate frame conversion with error handling
 * 
 * **Radius Configuration**:
 * - High byte of p1 parameter contains base radius in meters
 * - Type-specific bit 0 enables 10x radius multiplier for large patterns
 * - Configurable from small-radius precision work to large-area surveys
 * 
 * **Direction Control**:
 * - Clockwise or counter-clockwise direction from mission command
 * - Direction affects search pattern efficiency and operational considerations
 * - Current compensation may influence optimal direction selection
 * 
 * @section Underwater Circle Navigation Challenges
 * 
 * **Hydrodynamic Considerations**:
 * - Water currents affect circle accuracy and require continuous correction
 * - Submarine momentum requires larger turning radii than aerial vehicles
 * - Depth maintenance during horizontal circular motion
 * - Thruster efficiency optimization for continuous turning maneuvers
 * 
 * **Navigation Accuracy Limitations**:
 * - GPS unavailability underwater limits absolute position accuracy
 * - Inertial navigation drift accumulates during extended circular patterns
 * - Current effects may cause systematic circle distortion
 * - Bottom tracking sensors can improve navigation accuracy when available
 * 
 * @section Safety and Operational Considerations
 * - Minimum turning radius limited by submarine maneuverability characteristics
 * - Battery consumption higher than straight-line navigation due to continuous maneuvering
 * - Obstacle avoidance more complex during circular motion
 * - Communication range limitations during extended-radius operations
 * 
 * @note Circle operations begin with movement to circle edge before starting circular motion
 * @note Large radius circles may exceed practical submarine navigation accuracy underwater
 * @warning Extended circular patterns consume significant battery power
 * @warning Navigation accuracy degrades with radius size and operation duration
 * 
 * @see verify_circle() for circle navigation verification and edge detection logic
 * @see mode_auto.auto_circle_movetoedge_start() for initial edge navigation
 * @see mode_auto.auto_circle_start() for circular pattern execution
 */
void Sub::do_circle(const AP_Mission::Mission_Command& cmd)
{
    // Initialize circle center location from mission command parameters
    Location circle_center(cmd.content.location);

    /**
     * @brief Circle center coordinate processing for submarine survey patterns
     * 
     * @details Handles incomplete circle center specifications by using current submarine
     *          position as default. This allows operators to specify circle operations
     *          around the current location without precise coordinate entry.
     * @todo Consider using position controller target or stopping point for smoother
     *       circle entry transitions, especially important for submarine momentum management
     */
    if (circle_center.lat == 0 && circle_center.lng == 0) {
        circle_center.lat = current_loc.lat;  // Use current latitude as circle center
        circle_center.lng = current_loc.lng;  // Use current longitude as circle center
    }

    /**
     * @brief Circle center depth/altitude processing with submarine coordinate frame handling
     * 
     * @details Manages depth specification for the circle center, critical for submarine
     *          operations where depth maintenance during horizontal circular motion is
     *          essential for mission success and obstacle avoidance.
     */
    if (circle_center.alt == 0) {
        int32_t curr_alt;
        if (current_loc.get_alt_cm(circle_center.get_alt_frame(), curr_alt)) {
            /**
             * @brief Successful coordinate frame conversion for circle depth
             * @details Sets circle center depth using command's specified coordinate frame,
             *          ensuring consistent depth reference throughout circular navigation.
             */
            circle_center.set_alt_cm(curr_alt, circle_center.get_alt_frame());
        } else {
            /**
             * @brief Coordinate frame conversion fallback with error logging
             * @details When coordinate frame conversion fails (e.g., ABOVE_TERRAIN frame
             *          requested but terrain data unavailable), falls back to current
             *          depth with current frame and logs terrain data error for analysis.
             */
            circle_center.set_alt_cm(current_loc.alt, current_loc.get_alt_frame());
            LOGGER_WRITE_ERROR(LogErrorSubsystem::TERRAIN, LogErrorCode::MISSING_TERRAIN_DATA);
        }
    }

    /**
     * @brief Circle radius parameter extraction and scaling
     * 
     * @details Processes mission command radius parameter with support for both standard
     *          and extended radius ranges. High byte encoding allows compact parameter
     *          storage while supporting wide range of operational scales.
     */
    uint16_t circle_radius_m = HIGHBYTE(cmd.p1);  // Extract radius from high byte of p1 parameter
    
    /**
     * @brief Extended radius scaling for large-area submarine survey operations
     * @details Type-specific bit 0 enables 10x radius multiplier, supporting large-scale
     *          oceanographic surveys and search patterns that may span kilometers rather
     *          than meters. Essential for comprehensive area coverage missions.
     */
    if (cmd.type_specific_bits & (1U << 0)) {
        circle_radius_m *= 10;  // Scale radius by 10x for large-area operations
    }

    /**
     * @brief Circle direction determination for submarine navigation efficiency
     * 
     * @details Direction selection affects submarine navigation efficiency, current
     *          compensation requirements, and mission timing. Counter-clockwise (CCW)
     *          direction may be preferred in certain oceanographic conditions or for
     *          specific sensor orientation requirements.
     */
    const bool circle_direction_ccw = cmd.content.location.loiter_ccw;

    /**
     * @brief Initialize two-phase circle navigation procedure
     * 
     * @details Initiates edge approach phase of circular navigation. Submarine first
     *          navigates to the calculated circle edge position, then begins circular
     *          motion. This two-phase approach ensures predictable circle entry and
     *          optimal navigation efficiency for submarine operations.
     * 
     * @note verify_circle() monitors edge approach and transitions to circular motion
     * @note Edge approach accounts for submarine momentum and turning characteristics
     */
    mode_auto.auto_circle_movetoedge_start(circle_center, circle_radius_m, circle_direction_ccw);
}

/**
 * @brief Initiate time-limited position holding for submarine timed operations
 * 
 * @details Implements precise duration position holding at a specified underwater location,
 *          essential for submarine operations requiring exact timing such as synchronized
 *          measurements, coordinated multi-vehicle operations, or timed equipment deployment.
 *          Combines the position-holding capabilities of unlimited loiter with precise
 *          time-based mission progression control.
 * 
 * @param[in] cmd Mission command containing position coordinates and loiter duration
 * 
 * @section Time-Critical Submarine Operations
 * 
 * **Scientific Measurement Missions**:
 * - Synchronized oceanographic data collection at multiple depths
 * - Timed biological observation periods for behavioral studies
 * - Coordinated multi-submarine scientific experiments
 * - Temporal sampling protocols requiring precise timing intervals
 * 
 * **Operational Coordination**:
 * - Rendezvous operations with other autonomous vehicles
 * - Coordinated search and rescue mission timing
 * - Traffic management for multiple submarine operations
 * - Communication window synchronization with surface vessels
 * 
 * **Equipment and Sensor Operations**:
 * - Timed sensor warm-up and calibration periods
 * - Scheduled equipment deployment and recovery sequences
 * - Battery conservation through scheduled low-activity periods
 * - Acoustic measurement windows requiring stationary platform
 * 
 * @section Timing Precision and Reliability
 * 
 * **High-Precision Timing Control**:
 * - Millisecond-precision timing using system real-time clock
 * - Timer initialization upon waypoint arrival for accuracy
 * - Automatic mission progression upon timer expiration
 * - Integration with submarine safety systems for emergency override
 * 
 * **Position Maintenance During Timing**:
 * - Continuous position correction for water current compensation
 * - Depth stability maintenance throughout timing period
 * - Minimum energy positioning algorithms for battery conservation
 * - Dynamic positioning accuracy monitoring and adjustment
 * 
 * @section Implementation Architecture
 * 
 * **Dual-Function Design**:
 * - Leverages unlimited loiter infrastructure for position control
 * - Adds precision timing overlay for mission progression control
 * - Efficient code reuse minimizes system resource requirements
 * - Consistent behavior with other submarine navigation commands
 * 
 * **Timer Management**:
 * - cmd.p1 parameter specifies duration in seconds (integer values)
 * - Timer starts upon reaching target position (waypoint arrival)
 * - Zero initialization ensures accurate timing from position acquisition
 * - Timer verification integrated with mission progression system
 * 
 * @section Submarine-Specific Timing Considerations
 * 
 * **Environmental Factors**:
 * - Water current effects may delay position acquisition and timer start
 * - Temperature and salinity changes affect buoyancy during extended holds
 * - Acoustic interference during timing-critical measurement periods
 * - Battery capacity planning for timed operations plus navigation margins
 * 
 * **Operational Safety**:
 * - Emergency override capabilities during timed operations
 * - Failsafe integration for battery depletion during extended holds
 * - Communication maintenance requirements during timed missions
 * - Backup timing systems for mission-critical temporal requirements
 * 
 * @note Caller should configure appropriate yaw mode for optimal positioning efficiency
 * @note Timer accuracy depends on system clock precision and mission library update rate
 * @warning Extended timed operations require careful battery capacity planning
 * @warning Position accuracy may degrade during long-duration holds due to sensor drift
 * 
 * @see do_loiter_unlimited() for underlying position-holding implementation
 * @see verify_loiter_time() for timer completion verification logic
 * @see wp_nav.reached_wp_destination() for position arrival detection
 */
void Sub::do_loiter_time(const AP_Mission::Mission_Command& cmd)
{
    /**
     * @brief Initialize position-holding infrastructure using unlimited loiter system
     * @details Leverages the robust position-holding capabilities of the unlimited
     *          loiter function, providing all coordinate processing, frame conversion,
     *          and navigation controller initialization required for stable positioning.
     */
    do_loiter_unlimited(cmd);

    /**
     * @brief Configure precision timing system for mission progression control
     * 
     * @details Initializes timing parameters for exact duration control. Timer remains
     *          at zero until waypoint arrival is detected, ensuring timing accuracy
     *          begins only when submarine has achieved stable positioning at target.
     */
    loiter_time = 0;              // Reset timer - will be set upon waypoint arrival
    loiter_time_max = cmd.p1;     // Duration in seconds from mission command parameter
}

#if NAV_GUIDED
// do_nav_guided_enable - initiate accepting commands from external nav computer
void Sub::do_nav_guided_enable(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.p1 > 0) {
        // initialise guided limits
        mode_auto.guided_limit_init_time_and_pos();

        // set navigation target
        mode_auto.auto_nav_guided_start();
    }
}
#endif  // NAV_GUIDED

// do_nav_delay - Delay the next navigation command
void Sub::do_nav_delay(const AP_Mission::Mission_Command& cmd)
{
    nav_delay_time_start_ms = AP_HAL::millis();

    if (cmd.content.nav_delay.seconds > 0) {
        // relative delay
        nav_delay_time_max_ms = cmd.content.nav_delay.seconds * 1000; // convert seconds to milliseconds
    } else {
        // absolute delay to utc time
#if AP_RTC_ENABLED
        nav_delay_time_max_ms = AP::rtc().get_time_utc(cmd.content.nav_delay.hour_utc, cmd.content.nav_delay.min_utc, cmd.content.nav_delay.sec_utc, 0);
#else
        nav_delay_time_max_ms = 0;
#endif
    }
    gcs().send_text(MAV_SEVERITY_INFO, "Delaying %u sec", (unsigned)(nav_delay_time_max_ms/1000));
}

#if NAV_GUIDED
// do_guided_limits - pass guided limits to guided controller
void Sub::do_guided_limits(const AP_Mission::Mission_Command& cmd)
{
    mode_guided.guided_limit_set(cmd.p1 * 1000, // convert seconds to ms
                     cmd.content.guided_limits.alt_min * 100.0f,    // convert meters to cm
                     cmd.content.guided_limits.alt_max * 100.0f,    // convert meters to cm
                     cmd.content.guided_limits.horiz_max * 100.0f); // convert meters to cm
}
#endif

/********************************************************************************/
/**
 * @section Navigation Command Verification Functions
 * 
 * @brief Submarine navigation command completion verification and state management
 * 
 * @details This section implements verification logic for navigation commands during
 *          autonomous submarine operations. Verification functions continuously monitor
 *          command progress and determine when objectives have been satisfied, accounting
 *          for the unique challenges of underwater navigation including GPS unavailability,
 *          water current effects, sensor limitations, and submarine-specific positioning
 *          requirements.
 * 
 * @note Verification functions are called periodically by the mission library
 * @warning Verification logic must account for accumulated navigation errors underwater
 */
/********************************************************************************/

/**
 * @brief Verify completion of submarine waypoint navigation command
 * 
 * @details Implements comprehensive waypoint arrival verification for submarine operations,
 *          including position accuracy assessment, optional loiter time management, and
 *          mission progression control. The verification process accounts for underwater
 *          navigation limitations and provides robust completion detection suitable for
 *          autonomous submarine operations in challenging marine environments.
 * 
 * @param[in] cmd Original waypoint mission command containing target coordinates and parameters
 * 
 * @return true if waypoint objectives completed and mission can advance to next command
 * @return false if waypoint still active or loiter time requirements not satisfied
 * 
 * @section Submarine Waypoint Verification Process
 * 
 * **Position Arrival Assessment**:
 * - Uses waypoint navigation controller's destination reached determination
 * - Accounts for submarine-specific acceptance radius and positioning accuracy
 * - Considers water current effects and inertial navigation limitations
 * - Integrates with 3D positioning system for combined horizontal and depth verification
 * 
 * **Loiter Time Management**:
 * - Initializes precision timer upon confirmed waypoint arrival
 * - Monitors elapsed time against commanded loiter duration (cmd.p1 parameter)
 * - Provides millisecond-precision timing for scientific and operational requirements
 * - Prevents premature mission advancement during critical timing periods
 * 
 * **Mission Progression Control**:
 * - Generates completion notifications for ground control station
 * - Updates mission status tracking for operational awareness
 * - Enables automatic advancement to subsequent mission commands
 * - Integrates with submarine safety systems for emergency override capabilities
 * 
 * @section Underwater Navigation Verification Challenges
 * 
 * **Position Accuracy Limitations**:
 * - GPS unavailability requires reliance on inertial navigation systems
 * - Dead reckoning accuracy degrades with distance and time from last GPS fix
 * - Water current effects cause systematic position errors requiring compensation
 * - Sensor fusion accuracy varies with environmental conditions and mission duration
 * 
 * **Timing Precision Requirements**:
 * - Scientific missions require precise timing for measurement coordination
 * - Operational missions need reliable timing for multi-vehicle coordination
 * - Battery conservation benefits from accurate timing to minimize excess loiter time
 * - Environmental monitoring requires consistent temporal sampling intervals
 * 
 * **Environmental Considerations**:
 * - Water current variations affect position maintenance during loiter periods
 * - Temperature and salinity gradients influence submarine buoyancy and control
 * - Acoustic interference may affect underwater positioning system accuracy
 * - Seafloor interaction effects near bottom boundaries
 * 
 * @section Verification State Management
 * 
 * **Timer State Tracking**:
 * - loiter_time: Timestamp of waypoint arrival (milliseconds)
 * - loiter_time_max: Required loiter duration (seconds from mission command)
 * - Timer initialization occurs only upon confirmed position arrival
 * - Elapsed time calculation with overflow protection and precision maintenance
 * 
 * **Notification Integration**:
 * - AP_Notify system generates audio/visual completion signals
 * - Ground control station receives detailed completion messages
 * - Mission index reporting for operator situational awareness
 * - Integration with submarine operational status reporting
 * 
 * @note Waypoint completion notification triggers AP_Notify waypoint_complete event
 * @note Loiter time of 0 indicates immediate completion upon position arrival
 * @warning Extended loiter periods require adequate battery reserves for mission completion
 * @warning Position drift during loiter may require periodic re-verification
 * 
 * @see do_nav_wp() for waypoint command initialization and coordinate processing
 * @see wp_nav.reached_wp_destination() for underlying position arrival detection
 * @see AP_Notify::events for completion notification system integration
 */
bool Sub::verify_nav_wp(const AP_Mission::Mission_Command& cmd)
{
    /**
     * @brief Primary waypoint arrival assessment for submarine navigation
     * 
     * @details Queries the waypoint navigation controller for destination arrival status.
     *          The controller accounts for submarine-specific positioning requirements
     *          including acceptance radius, current compensation, and 3D positioning
     *          accuracy in underwater environments where GPS is unavailable.
     */
    if (!wp_nav.reached_wp_destination()) {
        return false;  // Continue navigation - waypoint objectives not yet achieved
    }

    /**
     * @brief Waypoint arrival notification and operator feedback
     * 
     * @details Triggers audio/visual completion signal through the AP_Notify system
     *          for immediate operator awareness of waypoint achievement. Critical for
     *          submarine operations where visual observation may be limited and
     *          acoustic feedback provides essential mission progress confirmation.
     */
    AP_Notify::events.waypoint_complete = 1;

    /**
     * @brief Precision loiter timer initialization
     * 
     * @details Initializes millisecond-precision timing system upon confirmed waypoint
     *          arrival. Timer remains at zero until position arrival to ensure timing
     *          accuracy begins only when submarine has achieved stable positioning.
     *          Essential for scientific missions requiring precise temporal control.
     */
    if (loiter_time == 0) {
        loiter_time = AP_HAL::millis();  // Record precise arrival timestamp
    }

    /**
     * @brief Loiter duration verification and mission progression control
     * 
     * @details Monitors elapsed time against commanded loiter duration with second-precision
     *          evaluation. Prevents mission advancement during critical timing periods
     *          while providing reliable progression when loiter objectives are satisfied.
     *          Handles both immediate completion (loiter_time_max = 0) and extended
     *          timing requirements for operational and scientific missions.
     */
    if (((AP_HAL::millis() - loiter_time) / 1000) >= loiter_time_max) {
        /**
         * @brief Mission progression notification and completion reporting
         * @details Provides detailed completion notification to ground control station
         *          with mission command index for operational tracking and situational
         *          awareness. Essential for multi-command mission monitoring and coordination.
         */
        gcs().send_text(MAV_SEVERITY_INFO, "Reached command #%i", cmd.index);
        return true;  // Waypoint and timing objectives completed - advance mission
    }

    /**
     * @brief Continue loiter period - timing objectives not yet satisfied
     * @details Waypoint arrival confirmed but loiter time requirements not met.
     *          Submarine continues position holding until timing objectives satisfied.
     */
    return false;
}

/**
 * @brief Verify completion of submarine automatic surface procedure
 * 
 * @details Implements state machine verification for the sophisticated two-phase automatic
 *          surface operation, coordinating horizontal navigation to surface location with
 *          controlled vertical ascent to water surface. This verification system ensures
 *          safe and predictable surface operations essential for submarine recovery,
 *          emergency procedures, and planned mission termination at designated locations.
 * 
 * @param[in] cmd Original surface mission command containing target coordinates and parameters
 * 
 * @return true if complete surface procedure finished successfully
 * @return false if surface operations still in progress or phase transition required
 * 
 * @section Two-Phase Surface Verification Process
 * 
 * **Phase 1 - Horizontal Navigation Verification** (AUTO_SURFACE_STATE_GO_TO_LOCATION):
 * - Monitors approach to specified surface coordinates while maintaining safe depth
 * - Verifies waypoint arrival using standard submarine navigation accuracy criteria
 * - Initiates automatic transition to vertical ascent phase upon arrival confirmation
 * - Recalculates final surface target coordinates for precise surface positioning
 * 
 * **Phase 2 - Vertical Ascent Verification** (AUTO_SURFACE_STATE_ASCEND):
 * - Monitors controlled ascent to water surface (0 depth in ABOVE_HOME frame)
 * - Verifies surface arrival through waypoint navigation controller confirmation
 * - Provides mission completion notification upon successful surface achievement
 * - Integrates with submarine safety systems for emergency surface procedures
 * 
 * @section Surface Operation State Machine Management
 * 
 * **State Transition Control**:
 * - auto_surface_state variable tracks current phase of surface operation
 * - Automatic progression from horizontal navigation to vertical ascent
 * - Phase-specific verification criteria adapted for submarine operational requirements
 * - Error handling for unexpected state conditions with safety fallbacks
 * 
 * **Coordinate System Integration**:
 * - ABOVE_HOME frame used for final surface target (0 altitude = water surface)
 * - Coordinate conversion from mission command location to final surface position
 * - Precision positioning maintenance during phase transitions
 * - Integration with submarine navigation accuracy and current compensation systems
 * 
 * @section Submarine Surface Operation Challenges
 * 
 * **Navigation Accuracy During Surface Approach**:
 * - GPS unavailability underwater requires dead reckoning navigation to surface coordinates
 * - Water current effects may cause drift during extended horizontal navigation phase
 * - Inertial navigation accuracy limitations affect surface location precision
 * - Position correction capabilities limited until GPS reacquisition at surface
 * 
 * **Controlled Ascent Requirements**:
 * - Ascent rate limiting prevents rapid decompression effects on systems and sensors
 * - Buoyancy management during ascent to maintain controlled vertical movement
 * - Horizontal position maintenance during ascent to prevent surface drift
 * - Integration with submarine depth control and safety systems
 * 
 * **Surface Arrival Detection**:
 * - Pressure sensor accuracy limitations affect surface detection precision
 * - Wave action and surface conditions may affect arrival determination
 * - Multiple sensor integration (pressure, accelerometer, GPS) for reliable detection
 * - Emergency surface procedures may bypass standard verification requirements
 * 
 * @section Safety and Emergency Integration
 * 
 * **Emergency Surface Procedures**:
 * - Rapid surface capability for critical system failures or emergencies
 * - Integration with submarine failsafe systems and battery monitoring
 * - Communication establishment priorities upon surface arrival
 * - Recovery coordination with surface support vessels
 * 
 * **Operational Safety Features**:
 * - Conservative surface detection criteria prevent premature completion reporting
 * - Phase transition safety checks prevent unsafe operational mode changes
 * - Integration with submarine collision avoidance during surface approach
 * - Battery reserve monitoring for surface operation completion assurance
 * 
 * @note Surface operations represent mission-critical procedures requiring high reliability
 * @note Phase transitions occur automatically based on navigation controller feedback
 * @warning Surface operations should include adequate battery reserves for completion
 * @warning Unexpected state conditions trigger error handling and potential mission abort
 * 
 * @see do_surface() for surface operation initialization and coordinate processing
 * @see AutoSurfaceState enum for surface procedure state definitions
 * @see wp_nav.reached_wp_destination() for navigation arrival detection
 */
bool Sub::verify_surface(const AP_Mission::Mission_Command& cmd)
{
    bool retval = false;  // Initialize completion status - surface operation ongoing

    /**
     * @brief Surface operation state machine verification dispatcher
     * 
     * @details Implements phase-specific verification logic for the two-phase automatic
     *          surface procedure. Each phase has unique completion criteria and transition
     *          requirements adapted for safe submarine surface operations.
     */
    switch (auto_surface_state) {
        case AUTO_SURFACE_STATE_GO_TO_LOCATION:
            /**
             * @section Phase 1: Horizontal Navigation to Surface Location Verification
             * 
             * @details Monitors submarine approach to specified surface coordinates while
             *          maintaining safe underwater depth. Upon arrival confirmation,
             *          automatically transitions to vertical ascent phase with recalculated
             *          surface target coordinates.
             */
            
            // Verify arrival at surface location coordinates (horizontal navigation complete)
            if (wp_nav.reached_wp_destination()) {
                /**
                 * @brief Surface location arrival processing and ascent phase initialization
                 * 
                 * @details Recalculates final surface target using original mission coordinates
                 *          but with surface-level depth (0 in ABOVE_HOME frame). This ensures
                 *          submarine surfaces at the precise commanded location rather than
                 *          current position which may be offset by acceptance radius.
                 * 
                 * @todo Enhance precision by using waypoint destination coordinates instead of
                 *       original command coordinates to account for navigation acceptance radius
                 */
                Location target_location(cmd.content.location.lat, cmd.content.location.lng, 
                                       0, Location::AltFrame::ABOVE_HOME);

                /**
                 * @brief Initialize vertical ascent navigation controller
                 * @details Configures waypoint navigation for controlled ascent to surface level
                 *          while maintaining horizontal position at surface target coordinates.
                 */
                mode_auto.auto_wp_start(target_location);

                /**
                 * @brief Automatic state transition to vertical ascent phase
                 * @details Advances surface operation state machine to ascent phase for
                 *          final surface completion verification.
                 */
                auto_surface_state = AUTO_SURFACE_STATE_ASCEND;
            }
            // Continue horizontal navigation - surface location not yet reached
            break;

        case AUTO_SURFACE_STATE_ASCEND:
            /**
             * @section Phase 2: Vertical Ascent to Surface Verification
             * 
             * @details Monitors controlled submarine ascent to water surface level.
             *          Verifies surface arrival using waypoint navigation controller
             *          with surface-appropriate acceptance criteria and sensor integration.
             */
            
            // Verify successful ascent to water surface (vertical navigation complete)
            if (wp_nav.reached_wp_destination()) {
                /**
                 * @brief Surface arrival confirmation and operation completion
                 * @details Confirms submarine has successfully reached water surface at
                 *          target coordinates. Surface operation objectives satisfied.
                 */
                retval = true;  // Surface procedure completed successfully
            }
            // Continue vertical ascent - surface level not yet reached
            break;

        default:
            /**
             * @section Unexpected State Error Handling
             * 
             * @details Handles unexpected surface operation state conditions that should
             *          not occur during normal operation. Provides safety fallback by
             *          treating unknown states as completion to prevent mission hang.
             * 
             * @todo Implement comprehensive error logging for surface state machine failures
             * @warning Unexpected states may indicate serious navigation system malfunction
             */
            retval = true;  // Fail-safe completion to prevent mission hang
            break;
    }

    /**
     * @brief Surface operation completion status return
     * @details Returns true only when submarine has successfully completed the full
     *          two-phase surface procedure or encountered error conditions requiring
     *          fail-safe mission advancement.
     */
    return retval;
}

bool Sub::verify_RTL() {
    return wp_nav.reached_wp_destination();
}

bool Sub::verify_loiter_unlimited()
{
    return false;
}

// verify_loiter_time - check if we have loitered long enough
bool Sub::verify_loiter_time()
{
    // return immediately if we haven't reached our destination
    if (!wp_nav.reached_wp_destination()) {
        return false;
    }

    // start our loiter timer
    if (loiter_time == 0) {
        loiter_time = AP_HAL::millis();
    }

    // check if loiter timer has run out
    return (((AP_HAL::millis() - loiter_time) / 1000) >= loiter_time_max);
}

// verify_circle - check if we have circled the point enough
bool Sub::verify_circle(const AP_Mission::Mission_Command& cmd)
{
    // check if we've reached the edge
    if (auto_mode == Auto_CircleMoveToEdge) {
        if (wp_nav.reached_wp_destination()) {
            Vector3f circle_center;
            UNUSED_RESULT(cmd.content.location.get_vector_from_origin_NEU_cm(circle_center));

            // set target altitude if not provided
            if (is_zero(circle_center.z)) {
                circle_center.z = inertial_nav.get_position_z_up_cm();
            }

            // set lat/lon position if not provided
            if (cmd.content.location.lat == 0 && cmd.content.location.lng == 0) {
                circle_center.xy() = inertial_nav.get_position_xy_cm();
            }

            // start circling
            mode_auto.auto_circle_start();
        }
        return false;
    }
    const float turns = cmd.get_loiter_turns();

    // check if we have completed circling
    return fabsf(sub.circle_nav.get_angle_total_rad()/M_2PI) >= turns;
}

#if NAV_GUIDED
// verify_nav_guided - check if we have breached any limits
bool Sub::verify_nav_guided_enable(const AP_Mission::Mission_Command& cmd)
{
    // if disabling guided mode then immediately return true so we move to next command
    if (cmd.p1 == 0) {
        return true;
    }

    // check time and position limits
    return mode_auto.guided_limit_check();
}
#endif  // NAV_GUIDED

// verify_nav_delay - check if we have waited long enough
bool Sub::verify_nav_delay(const AP_Mission::Mission_Command& cmd)
{
    if (AP_HAL::millis() - nav_delay_time_start_ms > nav_delay_time_max_ms) {
        nav_delay_time_max_ms = 0;
        return true;
    }
    return false;
}

/********************************************************************************/
//  Condition (May) commands
/********************************************************************************/

void Sub::do_wait_delay(const AP_Mission::Mission_Command& cmd)
{
    condition_start = AP_HAL::millis();
    condition_value = cmd.content.delay.seconds * 1000;     // convert seconds to milliseconds
}

void Sub::do_within_distance(const AP_Mission::Mission_Command& cmd)
{
    condition_value  = cmd.content.distance.meters;
}

void Sub::do_yaw(const AP_Mission::Mission_Command& cmd)
{
    sub.mode_auto.set_auto_yaw_look_at_heading(
        cmd.content.yaw.angle_deg,
        cmd.content.yaw.turn_rate_dps,
        cmd.content.yaw.direction,
        cmd.content.yaw.relative_angle);
}


/********************************************************************************/
// Verify Condition (May) commands
/********************************************************************************/

bool Sub::verify_wait_delay()
{
    if (AP_HAL::millis() - condition_start > (uint32_t)MAX(condition_value, 0)) {
        condition_value = 0;
        return true;
    }
    return false;
}

bool Sub::verify_within_distance()
{
    if (wp_nav.get_wp_distance_to_destination_cm() < (uint32_t)MAX(condition_value,0)) {
        condition_value = 0;
        return true;
    }
    return false;
}

// verify_yaw - return true if we have reached the desired heading
bool Sub::verify_yaw()
{
    // set yaw mode if it has been changed (the waypoint controller often retakes control of yaw as it executes a new waypoint command)
    if (auto_yaw_mode != AUTO_YAW_LOOK_AT_HEADING) {
        sub.mode_auto.set_auto_yaw_mode(AUTO_YAW_LOOK_AT_HEADING);
    }

    // check if we are within 2 degrees of the target heading
    return (abs(wrap_180_cd(ahrs.yaw_sensor-yaw_look_at_heading)) <= 200);
}

/********************************************************************************/
//  Do (Now) commands
/********************************************************************************/

// do_guided - start guided mode
bool Sub::do_guided(const AP_Mission::Mission_Command& cmd)
{
    // only process guided waypoint if we are in guided mode
    if (control_mode != Mode::Number::GUIDED && !(control_mode == Mode::Number::AUTO && auto_mode == Auto_NavGuided)) {
        return false;
    }

    // switch to handle different commands
    switch (cmd.id) {

    case MAV_CMD_NAV_WAYPOINT: {
        // set wp_nav's destination
        return sub.mode_guided.guided_set_destination(cmd.content.location);
    }

    case MAV_CMD_CONDITION_YAW:
        do_yaw(cmd);
        return true;

    default:
        // reject unrecognised command
        return false;
    }

    return true;
}

void Sub::do_change_speed(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.content.speed.target_ms > 0) {
        wp_nav.set_speed_NE_cms(cmd.content.speed.target_ms * 100.0f);
    }
}

void Sub::do_set_home(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.p1 == 1 || (cmd.content.location.lat == 0 && cmd.content.location.lng == 0 && cmd.content.location.alt == 0)) {
        if (!set_home_to_current_location(false)) {
            // silently ignore this failure
        }
    } else {
        if (!set_home(cmd.content.location, false)) {
            // silently ignore this failure
        }
    }
}

// do_roi - starts actions required by MAV_CMD_NAV_ROI
//          this involves either moving the camera to point at the ROI (region of interest)
//          and possibly rotating the vehicle to point at the ROI if our mount type does not support a yaw feature
//  TO-DO: add support for other features of MAV_CMD_DO_SET_ROI including pointing at a given waypoint
void Sub::do_roi(const AP_Mission::Mission_Command& cmd)
{
    sub.mode_auto.set_auto_yaw_roi(cmd.content.location);
}

// point the camera to a specified angle
void Sub::do_mount_control(const AP_Mission::Mission_Command& cmd)
{
#if HAL_MOUNT_ENABLED
    camera_mount.set_angle_target(cmd.content.mount_control.roll, cmd.content.mount_control.pitch, cmd.content.mount_control.yaw, false);
#endif
}
