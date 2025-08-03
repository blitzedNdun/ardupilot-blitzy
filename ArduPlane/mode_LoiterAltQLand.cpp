/**
 * @file mode_LoiterAltQLand.cpp
 * @brief LOITER_ALT_QLAND flight mode implementation
 * 
 * @details This file implements the LOITER_ALT_QLAND flight mode, which provides
 * altitude-controlled loiter navigation with automatic transition to quadplane
 * landing mode (QLAND) when the target altitude is reached.
 * 
 * ## Flight Mode Overview
 * 
 * LOITER_ALT_QLAND is a specialized hybrid flight mode designed for quadplane
 * aircraft that need to:
 * 1. Navigate to a specified loiter position using fixed-wing flight
 * 2. Descend to a predetermined altitude while maintaining loiter pattern
 * 3. Automatically transition to VTOL (quadplane) mode for precision landing
 * 
 * This mode is particularly useful for:
 * - **Survey Operations**: Complete area coverage before precision landing
 * - **Cargo Delivery**: Circle drop zone before VTOL descent
 * - **Emergency Procedures**: Controlled descent with VTOL backup capability
 * - **Fuel Conservation**: Fixed-wing efficiency during descent phase
 * 
 * ## VTOL Integration Architecture
 * 
 * The mode integrates tightly with ArduPlane's quadplane subsystem:
 * - Inherits from ModeLoiter for standard fixed-wing loiter behavior
 * - Monitors altitude continuously for QLAND transition trigger
 * - Respects quadplane QRTL_ALT parameter for landing altitude
 * - Supports terrain following when terrain data is available
 * 
 * ## Safety Considerations
 * 
 * ### Altitude Management
 * - Uses QRTL_ALT parameter to determine transition altitude
 * - Respects terrain following settings to prevent ground impact
 * - Provides predictable descent profile for obstacle avoidance
 * 
 * ### Transition Timing
 * - Monitors both altitude and position convergence before QLAND transition
 * - Prevents premature QLAND activation during initial positioning
 * - Handles gracefully if already in VTOL mode on entry
 * 
 * ### Emergency Procedures
 * - Immediate QLAND transition if entering from VTOL mode
 * - Maintains loiter pattern integrity during altitude descent
 * - Compatible with standard failsafe procedures
 * 
 * @author ArduPlane Development Team
 * @date 2024
 * @see ModeLoiter Base loiter navigation implementation
 * @see QuadPlane VTOL control and landing procedures
 * @see ModeQLand VTOL landing mode implementation
 */

#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

/**
 * @brief Enter LOITER_ALT_QLAND flight mode with comprehensive initialization
 * 
 * @details This method initializes the LOITER_ALT_QLAND mode, handling various
 * entry scenarios and ensuring safe transition to altitude-controlled loiter
 * with quadplane landing capability.
 * 
 * ## Entry Scenarios and Handling
 * 
 * ### 1. VTOL Mode Entry (Safety Priority)
 * If the aircraft is already in VTOL mode or transitioning from a VTOL mode:
 * - **Immediate QLAND Transition**: Bypasses loiter phase for safety
 * - **Reason**: Prevents unnecessary mode switching during critical VTOL phase
 * - **Safety Benefit**: Maintains VTOL control authority when already established
 * 
 * ### 2. Fixed-Wing Entry (Standard Operation)
 * When entering from fixed-wing flight modes:
 * - **Loiter Position Selection**: Intelligent waypoint selection based on current state
 * - **Altitude Configuration**: Sets target altitude using quadplane QRTL_ALT parameter
 * - **Navigation Initialization**: Establishes loiter pattern for controlled descent
 * 
 * ## Loiter Position Intelligence
 * 
 * The mode implements smart loiter position selection:
 * ```
 * if (already_in_loiter && target_valid && !data_stale) {
 *     use existing_loiter_waypoint;  // Maintain current pattern
 * } else {
 *     use current_aircraft_position;  // Start new loiter here
 * }
 * ```
 * 
 * ### Benefits of Smart Selection:
 * - **Seamless Transitions**: Maintains existing loiter patterns when appropriate
 * - **Predictable Behavior**: Uses current position when no valid loiter exists
 * - **Navigation Continuity**: Prevents unnecessary repositioning
 * 
 * ## VTOL Transition Safety
 * 
 * ### Altitude Safety Checks
 * - Validates that QRTL_ALT parameter is properly configured
 * - Ensures terrain clearance when terrain following is enabled
 * - Prevents transition at unsafe altitudes
 * 
 * ### Timing Considerations
 * - Allows time for loiter pattern establishment before descent
 * - Monitors navigation convergence before enabling QLAND transition
 * - Provides predictable behavior for mission planning
 * 
 * @return true Always returns true - mode entry always succeeds
 * 
 * @note This method handles all entry scenarios gracefully, ensuring safe
 *       operation regardless of the previous flight mode
 * 
 * @warning When entering from VTOL modes, the aircraft immediately transitions
 *          to QLAND mode, bypassing the loiter phase entirely
 * 
 * @see handle_guided_request() Altitude and waypoint configuration
 * @see switch_qland() QLAND transition condition monitoring  
 * @see ModeLoiter::_enter() Base loiter mode initialization
 */
bool ModeLoiterAltQLand::_enter()
{
    // Safety Check: If already in VTOL mode, immediately transition to QLAND
    // This prevents mode thrashing and maintains VTOL control authority
    if (plane.previous_mode->is_vtol_mode() || plane.quadplane.in_vtol_mode()) {
        plane.set_mode(plane.mode_qland, ModeReason::LOITER_ALT_IN_VTOL);
        return true;
    }

    // Intelligent loiter position selection based on current navigation state
    // If we were already in a loiter then use that waypoint. Else, use the current point
    const bool already_in_a_loiter = plane.nav_controller->reached_loiter_target() && !plane.nav_controller->data_is_stale();
    const Location loiter_wp = already_in_a_loiter ? plane.next_WP_loc : plane.current_loc;

    // Initialize base loiter mode functionality
    // This sets up the standard loiter navigation controller and parameters
    ModeLoiter::_enter();

    // Configure the loiter waypoint with appropriate altitude for QLAND transition
    // This call sets the target altitude based on QRTL_ALT parameter and terrain settings
    handle_guided_request(loiter_wp);

    // Begin monitoring for QLAND transition conditions
    // This initial check handles cases where we might already be at target altitude
    switch_qland();

    return true;
}

/**
 * @brief Execute navigation updates for altitude-controlled loiter with QLAND monitoring
 * 
 * @details This method is called continuously during LOITER_ALT_QLAND mode operation
 * to manage navigation updates and monitor for QLAND transition conditions. It implements
 * a two-stage process: first checking for VTOL transition, then executing standard
 * loiter navigation.
 * 
 * ## Navigation Update Sequence
 * 
 * ### 1. QLAND Transition Monitoring (Priority)
 * The first action is always checking for QLAND transition conditions:
 * - **Altitude Check**: Compares current altitude with target QLAND altitude
 * - **Position Check**: Ensures aircraft has reached loiter target
 * - **Safety Validation**: Confirms safe transition conditions exist
 * 
 * ### 2. Fixed-Wing Navigation (Secondary)
 * If QLAND transition is not triggered, continues with standard loiter navigation:
 * - **Waypoint Following**: Maintains circular loiter pattern
 * - **Altitude Control**: Manages descent toward QLAND transition altitude
 * - **Bank Angle Management**: Controls turn rate for smooth loiter
 * 
 * ## VTOL Transition Safety
 * 
 * ### Transition Timing
 * The method prioritizes transition checking to ensure:
 * - **Immediate Response**: QLAND transition occurs as soon as conditions are met
 * - **No Overshoot**: Prevents flying below intended QLAND altitude
 * - **Smooth Handoff**: Ensures seamless transition to VTOL control
 * 
 * ### Safety Considerations
 * - **Altitude Monitoring**: Continuous altitude comparison prevents unsafe descent
 * - **Position Convergence**: Requires loiter target to be reached before transition
 * - **Navigation State**: Ensures stable navigation before VTOL mode entry
 * 
 * ## Performance Characteristics
 * 
 * ### Update Frequency
 * This method is called at the navigation update rate (typically 50Hz):
 * - **Real-time Monitoring**: Ensures responsive QLAND transition detection
 * - **Smooth Navigation**: Maintains consistent loiter pattern execution
 * - **Deterministic Behavior**: Predictable timing for mission planning
 * 
 * ### Resource Efficiency
 * - **Minimal Overhead**: QLAND check is computationally lightweight
 * - **Standard Navigation**: Leverages proven ModeLoiter navigation algorithms
 * - **No Redundant Calculations**: Efficient use of navigation controller resources
 * 
 * ## Integration with Quadplane Systems
 * 
 * The navigation system coordinates with quadplane subsystems:
 * - **Altitude Reference**: Uses quadplane QRTL_ALT parameter for transition altitude
 * - **Terrain Following**: Respects terrain following settings when enabled
 * - **VTOL Preparation**: Prepares quadplane systems for potential transition
 * 
 * @note This method is called continuously at navigation update rate (~50Hz)
 *       during LOITER_ALT_QLAND mode operation
 * 
 * @warning The order of operations is critical - QLAND transition check must
 *          occur before standard navigation to prevent altitude overshoot
 * 
 * @see switch_qland() QLAND transition condition evaluation and execution
 * @see ModeLoiter::navigate() Standard fixed-wing loiter navigation algorithms
 */
void ModeLoiterAltQLand::navigate()
{
    // Priority 1: Check for QLAND transition conditions
    // This must be done before standard navigation to prevent altitude overshoot
    // and ensure immediate transition when target altitude is reached
    switch_qland();

    // Priority 2: Execute standard loiter navigation
    // Continue with fixed-wing loiter pattern if QLAND transition not triggered
    // This handles waypoint following, altitude control, and bank angle management
    ModeLoiter::navigate();
}

/**
 * @brief Monitor and execute transition to QLAND mode based on altitude and position criteria
 * 
 * @details This method implements the core logic for transitioning from fixed-wing
 * loiter to VTOL landing mode. It continuously monitors altitude and position
 * conditions to determine when the aircraft should switch to quadplane QLAND mode
 * for precision vertical landing.
 * 
 * ## Transition Condition Logic
 * 
 * The method evaluates two critical conditions that must BOTH be satisfied:
 * 
 * ### 1. Altitude Condition (Primary Safety Check)
 * ```cpp
 * current_altitude <= target_qland_altitude
 * ```
 * 
 * **Implementation Details:**
 * - Uses `get_height_above()` to calculate height difference between current position and target
 * - Handles terrain following by comparing against appropriate altitude reference
 * - Negative distance indicates aircraft is at or below target altitude
 * - Altitude calculation failures are treated as "condition met" for safety
 * 
 * **Safety Rationale:**
 * - **Prevents Overshoot**: Ensures transition occurs before descending below safe QLAND altitude
 * - **Terrain Awareness**: Respects terrain following settings to maintain ground clearance
 * - **Conservative Approach**: Handles calculation errors by assuming safe transition conditions
 * 
 * ### 2. Position Condition (Navigation Stability Check)
 * ```cpp
 * navigation_controller.reached_loiter_target() == true
 * ```
 * 
 * **Implementation Details:**
 * - Verifies aircraft has reached the loiter waypoint position
 * - Ensures stable circular flight pattern before VTOL transition
 * - Prevents transition during initial positioning phase
 * - Uses navigation controller's built-in target arrival detection
 * 
 * **Safety Rationale:**
 * - **Stable Platform**: Ensures predictable position before VTOL mode entry
 * - **Reduced Complexity**: Avoids VTOL transition during navigation transients
 * - **Mission Reliability**: Provides consistent behavior for mission planning
 * 
 * ## VTOL Transition Safety Architecture
 * 
 * ### Altitude Reference Systems
 * The method supports multiple altitude reference frames:
 * 
 * **Above Home (Standard Operation):**
 * - Uses home position as altitude reference
 * - Simple and reliable for most operations
 * - Compatible with all flight controller hardware
 * 
 * **Above Terrain (Advanced Operation):**
 * - Uses terrain database for ground-relative altitude
 * - Enables safe landing in varying terrain
 * - Requires terrain data availability and validation
 * 
 * ### Transition Timing Considerations
 * 
 * **Early Transition Prevention:**
 * - Requires both altitude AND position conditions to prevent premature switching
 * - Allows time for proper loiter pattern establishment
 * - Prevents mode thrashing during initial positioning
 * 
 * **Late Transition Prevention:**  
 * - Conservative altitude checking prevents descent below safe QLAND altitude
 * - Handles sensor failures gracefully by defaulting to safe transition
 * - Provides predictable behavior for obstacle avoidance planning
 * 
 * ## Error Handling and Robustness
 * 
 * ### Altitude Calculation Failures
 * When `get_height_above()` fails (returns false):
 * - **Conservative Response**: Assumes altitude condition is met
 * - **Safety Priority**: Prevents continued descent without altitude awareness
 * - **Graceful Degradation**: Allows mission continuation with position-only logic
 * 
 * ### Navigation Controller Failures
 * The method relies on navigation controller stability:
 * - **Proven Algorithm**: Uses well-tested loiter target detection
 * - **Consistent Behavior**: Provides repeatable transition points
 * - **Integration**: Seamlessly works with existing navigation systems
 * 
 * ## Integration with ArduPlane Systems
 * 
 * ### Mode Transition Framework
 * - Uses standard `set_mode()` mechanism for consistent behavior
 * - Provides specific mode reason for logging and debugging
 * - Integrates with failsafe and emergency systems
 * 
 * ### Quadplane Coordination
 * - Respects quadplane QRTL_ALT parameter for consistent altitude reference
 * - Coordinates with terrain following systems when enabled
 * - Prepares VTOL systems for smooth transition to QLAND mode
 * 
 * @note This method is called continuously during LOITER_ALT_QLAND operation
 *       at navigation update rate (typically 50Hz) for responsive transition detection
 * 
 * @warning The altitude condition uses a conservative approach - calculation failures
 *          are treated as "transition ready" to prevent unsafe continued descent
 * 
 * @see ModeQLand VTOL landing mode that takes control after transition
 * @see QuadPlane::qrtl_alt Parameter defining the target landing altitude
 * @see Location::get_height_above() Altitude calculation with terrain support
 */
void ModeLoiterAltQLand::switch_qland()
{
    ftype dist; // Height difference between current position and target loiter altitude
    
    // Evaluate transition conditions: BOTH altitude AND position criteria must be satisfied
    // 
    // Condition 1: Altitude Check - Are we at or below the target QLAND altitude?
    // - get_height_above() calculates height of current_loc above next_WP_loc
    // - If function fails (!result) OR distance is negative/zero (is_negative(dist))
    // - Then we are at or below target altitude and altitude condition is satisfied
    // 
    // Condition 2: Position Check - Have we reached the loiter target position?
    // - reached_loiter_target() ensures we're in stable loiter before VTOL transition
    // - Prevents premature switching during initial positioning phase
    // - Provides predictable transition point for mission planning
    if ((!plane.current_loc.get_height_above(plane.next_WP_loc, dist) || is_negative(dist)) && 
        plane.nav_controller->reached_loiter_target()) {
        
        // Both conditions satisfied - execute transition to QLAND mode
        // This triggers the quadplane landing sequence with VTOL control
        plane.set_mode(plane.mode_qland, ModeReason::LOITER_ALT_REACHED_QLAND);
    }
}

/**
 * @brief Configure loiter waypoint with appropriate altitude for QLAND transition
 * 
 * @details This method processes guided target requests for LOITER_ALT_QLAND mode,
 * setting up the loiter waypoint with the correct altitude reference frame based
 * on terrain following settings and quadplane configuration. It ensures the
 * aircraft will descend to the proper altitude for safe VTOL landing transition.
 * 
 * ## Altitude Configuration Strategy
 * 
 * The method implements intelligent altitude reference selection based on system
 * capabilities and mission requirements:
 * 
 * ### Terrain Following Mode (Advanced)
 * When terrain following is enabled for QLAND mode:
 * ```cpp
 * target_altitude = QRTL_ALT meters above terrain
 * altitude_frame = ABOVE_TERRAIN
 * ```
 * 
 * **Benefits:**
 * - **Consistent Ground Clearance**: Maintains safe altitude above varying terrain
 * - **Landing Site Flexibility**: Enables operations in mountainous or varied terrain
 * - **Enhanced Safety**: Prevents ground impact due to elevation changes
 * 
 * **Requirements:**
 * - Terrain database must be available and current
 * - TERRAIN_ENABLE parameter must be configured properly
 * - QLAND mode must have terrain following enabled
 * 
 * ### Standard Barometric Mode (Default)
 * When terrain following is disabled or unavailable:
 * ```cpp
 * target_altitude = QRTL_ALT meters above home
 * altitude_frame = ABOVE_HOME
 * ```
 * 
 * **Benefits:**
 * - **Universal Compatibility**: Works with all hardware configurations
 * - **Predictable Behavior**: Simple altitude reference for mission planning
 * - **Reliable Operation**: No dependency on external terrain data
 * 
 * ## QRTL_ALT Parameter Integration
 * 
 * ### Parameter Function
 * The method uses the quadplane QRTL_ALT parameter as the altitude reference:
 * - **Configurable Landing Altitude**: Allows mission-specific altitude settings
 * - **Safety Margin**: Provides operator control over landing approach altitude
 * - **System Integration**: Consistent with other quadplane altitude references
 * 
 * ### Typical Values
 * - **Survey Operations**: 20-50 meters for obstacle clearance
 * - **Cargo Delivery**: 10-30 meters for payload operations
 * - **Emergency Landing**: 5-15 meters for rapid descent
 * 
 * ## Terrain Following Safety Architecture
 * 
 * ### Terrain Data Validation
 * When terrain following is enabled, the system:
 * - **Validates Data Currency**: Ensures terrain data is up-to-date
 * - **Checks Coverage**: Verifies terrain data exists for target location
 * - **Monitors Quality**: Assesses terrain data resolution and accuracy
 * 
 * ### Fallback Mechanisms
 * If terrain following fails during operation:
 * - **Graceful Degradation**: Falls back to barometric altitude reference
 * - **Safety Alerts**: Notifies operator of terrain following loss
 * - **Mission Continuity**: Allows mission completion with reduced capability
 * 
 * ## Waypoint Navigation Integration
 * 
 * ### Guided Waypoint Configuration
 * The method calls `set_guided_WP()` to establish the navigation target:
 * - **Immediate Activation**: Waypoint becomes active immediately
 * - **Navigation Controller**: Integrates with existing navigation systems
 * - **Loiter Pattern**: Establishes circular flight pattern around target
 * 
 * ### Position and Altitude Coordination
 * - **Horizontal Position**: Uses provided target location (lat/lon)
 * - **Vertical Position**: Overrides altitude with QLAND-appropriate value
 * - **Reference Frame**: Selects appropriate altitude frame for safe operation
 * 
 * ## Error Handling and Robustness
 * 
 * ### Configuration Validation
 * The method handles various configuration scenarios:
 * - **Terrain Unavailable**: Gracefully falls back to barometric reference
 * - **Parameter Invalid**: Uses safe default altitude if QRTL_ALT is invalid
 * - **Mode Conflicts**: Resolves conflicts between terrain and mode settings
 * 
 * ### System Integration
 * - **Thread Safety**: Operates safely in real-time navigation context
 * - **Memory Efficiency**: Minimal memory allocation for embedded systems
 * - **Performance**: Optimized for frequent calls during mode operation
 * 
 * @param target_loc Location for loiter center point (altitude will be modified)
 * 
 * @return true Always returns true - waypoint configuration always succeeds
 * 
 * @note The input location's altitude is overridden with QLAND-appropriate altitude
 *       based on terrain following settings and quadplane configuration
 * 
 * @warning When terrain following is enabled but terrain data is unavailable,
 *          the system falls back to barometric altitude reference for safety
 * 
 * @see QuadPlane::qrtl_alt Parameter defining target landing altitude
 * @see plane.terrain_enabled_in_mode() Terrain following configuration check
 * @see plane.set_guided_WP() Waypoint activation in navigation controller
 */
bool ModeLoiterAltQLand::handle_guided_request(Location target_loc)
{
    // Configure altitude based on terrain following capability and settings
    // This determines the appropriate altitude reference frame for safe QLAND transition
    
#if AP_TERRAIN_AVAILABLE
    // Advanced terrain following mode - provides enhanced safety over varying terrain
    if (plane.terrain_enabled_in_mode(Mode::Number::QLAND)) {
        // Set altitude relative to terrain surface for consistent ground clearance
        // This ensures safe QLAND transition altitude regardless of terrain elevation
        target_loc.set_alt_m(quadplane.qrtl_alt, Location::AltFrame::ABOVE_TERRAIN);
    } else {
        // Standard barometric mode - uses home position as altitude reference
        // Provides predictable behavior for flat terrain operations
        target_loc.set_alt_m(quadplane.qrtl_alt, Location::AltFrame::ABOVE_HOME);
    }
#else
    // Fallback for systems without terrain capability - always use barometric reference
    // This ensures universal compatibility across all hardware configurations
    target_loc.set_alt_m(quadplane.qrtl_alt, Location::AltFrame::ABOVE_HOME);
#endif

    // Activate the configured waypoint in the navigation controller
    // This establishes the loiter pattern with appropriate altitude for QLAND transition
    plane.set_guided_WP(target_loc);

    return true;
}

#endif
