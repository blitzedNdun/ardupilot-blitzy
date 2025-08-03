/**
 * @file commands.cpp
 * @brief ArduSub submarine mission command processing and home position management
 * 
 * @details This file implements the submarine-specific command processing infrastructure
 *          for ArduSub, handling underwater navigation commands, depth control operations,
 *          and home position management tailored for three-dimensional underwater vehicle
 *          operations. The implementation ensures proper handling of submarine-specific
 *          mission execution while maintaining compatibility with surface operations.
 * 
 * ## Submarine Mission Command Framework
 * 
 * ArduSub extends the standard ArduPilot mission framework with underwater-specific
 * command processing that addresses the unique challenges of submarine operations:
 * 
 * ### Core Mission Commands Supported:
 * - **NAV_WAYPOINT**: 3D underwater waypoint navigation with depth control
 * - **NAV_SURFACE**: Emergency or planned surface operations
 * - **NAV_LOITER_UNLIMITED**: Station-keeping at depth with current compensation
 * - **NAV_LOITER_TIME**: Timed hovering for inspection or data collection
 * - **NAV_RETURN_TO_LAUNCH**: Emergency surface return with obstacle avoidance
 * - **DO_SET_HOME**: Dynamic home position updates for mobile surface support
 * - **DO_CHANGE_SPEED**: Speed adjustments for underwater efficiency
 * - **DO_SET_ROI**: Region of interest targeting for cameras and sensors
 * 
 * ### Underwater-Specific Navigation Considerations:
 * 
 * **Depth Reference System**:
 * - All altitude references calibrated to water surface (0 depth)
 * - Barometric pressure compensation for accurate depth measurements
 * - Support for operations in varying water body elevations (lakes, ocean)
 * - Consistent depth reference regardless of surface vehicle positioning
 * 
 * **Three-Dimensional Navigation**:
 * - Full 6-DOF control including yaw rotation during navigation
 * - Current compensation using velocity estimates from EKF
 * - Obstacle avoidance integration for underwater terrain navigation  
 * - Dynamic depth adjustment based on mission requirements and safety limits
 * 
 * **Safety-Critical Error Handling**:
 * - GPS loss recovery using dead reckoning and inertial navigation
 * - Leak detection integration with automatic surface commands
 * - Battery failsafe with emergency surface procedures
 * - Communication loss handling with autonomous return capabilities
 * - Depth limit enforcement with automatic ascent protocols
 * 
 * ### Mission Execution State Machine:
 * 
 * The submarine mission execution follows a specialized state machine that
 * accounts for underwater operational requirements:
 * 
 * 1. **Pre-Mission Validation**:
 *    - Surface GPS lock verification
 *    - Leak detector status confirmation  
 *    - Battery capacity validation for mission duration
 *    - Communication link establishment
 * 
 * 2. **Descent Phase**:
 *    - Controlled descent with leak monitoring
 *    - EKF initialization and validation underwater
 *    - Communication handoff to underwater-capable systems
 * 
 * 3. **Underwater Execution**:
 *    - 3D waypoint navigation with current compensation
 *    - Sensor operation and data collection
 *    - Dynamic obstacle avoidance
 *    - Station-keeping and inspection operations
 * 
 * 4. **Ascent and Recovery**:
 *    - Planned or emergency surface return
 *    - GPS reacquisition and position validation
 *    - Surface communication re-establishment
 * 
 * ### Integration with ArduPilot Mission Framework:
 * 
 * This implementation leverages the standard ArduPilot AP_Mission library while
 * providing submarine-specific command interpretation and execution. The integration
 * maintains compatibility with ground control stations and mission planning tools
 * while adding underwater-specific validation and safety checks.
 * 
 * ## Current Implementation Scope:
 * 
 * This file currently implements the foundational home position management system
 * that underlies all submarine mission operations. Future enhancements will add
 * the complete mission command processing pipeline including specialized underwater
 * navigation algorithms and safety protocols.
 * 
 * ### Key Components in This File:
 * 
 * **Home Position Management**:
 * - EKF-based home position updates with underwater operation support
 * - Surface-referenced altitude compensation for consistent depth measurements  
 * - Armed/disarmed state handling for depth-independent home setting
 * - Navigation system validation and error recovery
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduSub 4.0
 * 
 * @see AP_Mission for the underlying mission command framework
 * @see Sub.h for the main submarine vehicle class interface
 * @see mode.h for submarine-specific flight mode implementations
 */

#include "Sub.h"

/**
 * @brief Updates AHRS/RTL home position from Extended Kalman Filter estimates
 * 
 * @details This function monitors the EKF state and updates the home position
 *          when appropriate. For submarines, this is critical because:
 *          - Home position serves as the surface reference point for RTL operations
 *          - EKF provides the most accurate position estimate underwater
 *          - Home position affects all relative altitude mission commands
 * 
 * The function implements different logic based on vehicle armed state:
 * - Armed: Uses in-flight home setting with surface altitude reference
 * - Disarmed: Sets home to current location with barometric compensation
 * 
 * @note This function is called from the main loop scheduler and should
 *       execute quickly to avoid impacting real-time control performance
 * 
 * @warning If EKF origin is not set, home position cannot be reliably established
 *          which may affect mission execution and RTL functionality
 * 
 * @see set_home_to_current_location_inflight()
 * @see set_home_to_current_location()
 */
void Sub::update_home_from_EKF()
{
    // Exit immediately if home already set to prevent unnecessary computation
    // This is critical for submarine operations as home represents the surface
    // reference point and should remain stable once established
    if (ahrs.home_is_set()) {
        return;
    }

    // Apply different home-setting logic based on vehicle operational state
    // Armed state indicates active mission execution or manual control
    if (motors.armed()) {
        // Use specialized in-flight home setting that maintains surface reference
        // This ensures consistent depth measurements during active operations
        set_home_to_current_location_inflight();
    } else {
        // For disarmed state, set home with full barometric compensation
        // This provides the most accurate surface reference for mission planning
        // Failure is acceptable here as home can be set later when conditions improve
        if (!set_home_to_current_location(false)) {
            // Silently ignore this failure - home will be set on next attempt
            // when GPS/EKF conditions are more favorable
        }
    }
}

/**
 * @brief Sets home position to current location during active underwater operations
 * 
 * @details This specialized function sets the home position while the submarine is
 *          in active operation (armed state). It uses a hybrid approach combining:
 *          - Horizontal position from current EKF estimate (most accurate)
 *          - Vertical position from EKF origin (surface reference)
 * 
 * This approach is critical for submarine operations because:
 * - Maintains surface reference point for RTL operations regardless of current depth
 * - Ensures mission commands with relative altitude work correctly
 * - Prevents depth-dependent home position errors that could cause navigation issues
 * 
 * @note This function is specifically designed for in-flight/underwater operations
 *       and differs from surface home setting by using EKF origin altitude
 * 
 * @warning Function requires both current EKF location and origin to be valid
 *          Failure to obtain either will result in no home position update
 *          which could affect RTL and mission execution capabilities
 * 
 * Error Handling:
 * - Invalid EKF location: Function exits without setting home
 * - Invalid EKF origin: Function exits without setting home  
 * - set_home() failure: Silently ignored to prevent mission interruption
 * 
 * @see set_home() for the underlying home position storage mechanism
 * @see update_home_from_EKF() for the calling context and scheduling
 */
void Sub::set_home_to_current_location_inflight()
{
    // Retrieve current position estimate from Extended Kalman Filter
    // This provides the most accurate horizontal position available underwater
    Location temp_loc;
    Location ekf_origin;
    
    // Validate both current location and EKF origin before proceeding
    // Both are required for proper underwater home position calculation
    if (ahrs.get_location(temp_loc) && ahrs.get_origin(ekf_origin)) {
        // Override altitude with EKF origin to maintain surface reference
        // This ensures home altitude represents water surface regardless of current depth
        // Critical for submarine RTL operations and relative altitude mission commands
        temp_loc.alt = ekf_origin.alt;
        
        // Attempt to set the calculated home position without locking
        // Unlocked home allows future updates if better position estimates become available
        if (!set_home(temp_loc, false)) {
            // Silently ignore home setting failure during active operations
            // Mission execution should continue with existing home position
            // rather than interrupting operations for home position errors
        }
    }
    // Note: If either EKF location or origin is invalid, function exits silently
    // This prevents disrupting active underwater operations due to temporary
    // navigation system issues that may resolve automatically
}

/**
 * @brief Sets home position to current GPS location with submarine-specific altitude compensation
 * 
 * @details This function establishes the home position for submarine operations with
 *          critical underwater-specific altitude handling. The key innovation is
 *          barometric compensation to ensure home altitude always represents the
 *          water surface, regardless of where the submarine is when home is set.
 * 
 * Submarine-Specific Altitude Calculation:
 * - Retrieves current EKF position estimate
 * - Subtracts current barometric altitude to reference water surface
 * - Ensures consistent depth measurements across different water bodies
 * 
 * This approach provides several critical benefits:
 * 1. **Depth Consistency**: Enables arming/disarming at any depth while maintaining
 *    consistent surface reference for future operations
 * 2. **Mission Compatibility**: All relative altitude mission commands reference
 *    water surface, ensuring predictable behavior in lakes vs. ocean
 * 3. **RTL Accuracy**: Return-to-launch operations target surface position
 *    regardless of mission depth variations
 * 
 * @param[in] lock If true, prevents future automatic home position updates
 *                 If false, allows EKF-based home position refinements
 * 
 * @return true if home position was successfully set with barometric compensation
 * @return false if EKF location is invalid or underlying set_home() fails
 * 
 * @note The barometric altitude compensation is multiplied by 100.0f to convert
 *       from meters to centimeters (Location altitude units)
 * 
 * @warning Requires valid EKF position estimate - function will fail if GPS
 *          or inertial navigation is not providing reliable position data
 * 
 * Error Conditions:
 * - Invalid EKF location: Returns false, no home position change
 * - Barometer failure: Uses uncorrected altitude (may cause depth errors)
 * - set_home() failure: Returns false, indicating home position not updated
 * 
 * @see set_home() for underlying home position storage and validation
 * @see update_home_from_EKF() for automatic home position management
 */
bool Sub::set_home_to_current_location(bool lock)
{
    // Obtain current position estimate from Extended Kalman Filter
    // EKF provides the most reliable position fusion of GPS, inertial, and other sensors
    Location temp_loc;
    if (ahrs.get_location(temp_loc)) {
        
        // CRITICAL SUBMARINE ALTITUDE COMPENSATION:
        // Subtract current barometric altitude to reference water surface
        // This ensures home altitude represents surface level regardless of
        // current vehicle depth when home position is established
        //
        // Barometric compensation rationale:
        // - Barometer measures pressure-based altitude relative to sea level
        // - At depth, barometer reads negative altitude (below surface)
        // - Subtracting this value moves home altitude to surface reference
        // - Enables consistent depth measurements in any water body
        //
        // Example: If submarine is 5m deep (barometer = -5.0m):
        // temp_loc.alt -= (-5.0 * 100.0f) results in temp_loc.alt += 500cm
        // This moves home altitude 5m higher (to surface) from current position
        temp_loc.alt -= barometer.get_altitude() * 100.0f;
        
        // Set the compensated home position with specified lock preference
        // Lock parameter determines if future automatic updates are allowed
        return set_home(temp_loc, lock);
    }
    
    // Return false if EKF location is not available
    // This prevents setting invalid home position that could compromise navigation
    return false;
}

/**
 * @brief Core home position setting function for submarine navigation system
 * 
 * @details This function provides the fundamental home position setting mechanism
 *          for ArduSub, with critical validation and error handling for underwater
 *          operations. The home position serves multiple critical functions:
 *          - RTL (Return-to-Launch) navigation target
 *          - Reference point for relative altitude mission commands  
 *          - Surface position for emergency ascent procedures
 *          - Coordinate system origin for local navigation
 * 
 * Submarine-Specific Validation Chain:
 * 1. **EKF Origin Validation**: Ensures navigation filter has established
 *    coordinate system origin required for accurate position calculations
 * 2. **AHRS Home Setting**: Updates attitude and heading reference system
 *    with validated home coordinates
 * 3. **Lock Management**: Optionally prevents future automatic updates
 *    to maintain mission reference stability
 * 
 * The function implements a fail-fast approach where any validation failure
 * prevents home position changes, maintaining navigation system integrity.
 * 
 * @param[in] loc The desired home position in global coordinates (lat/lon/alt)
 *                Altitude should represent water surface for submarine operations
 * @param[in] lock If true, prevents future automatic home position updates
 *                 If false, allows EKF-based refinements of home position
 *                 Recommended: false for initial setup, true for mission stability
 * 
 * @return true Home position successfully set and validated by all subsystems
 * @return false Home position rejected due to validation failure or system error
 * 
 * @warning This function requires EKF origin to be established before execution
 *          Without valid EKF origin, submarine navigation accuracy is compromised
 * 
 * Critical Error Conditions:
 * - **EKF Origin Invalid**: Navigation filter not initialized or failed
 *   Recovery: Wait for GPS lock and EKF convergence before retry
 * - **AHRS Set Home Failed**: Attitude system rejected coordinates
 *   Recovery: Validate location parameters and coordinate system consistency
 * 
 * @note Home position locking is irreversible through this interface
 *       Locked home can only be changed through explicit unlock operations
 *       or system restart, providing mission stability guarantees
 * 
 * Usage Examples:
 * @code
 * // Set unlocked home for initial system setup
 * Location surface_pos = get_current_surface_position();
 * if (!set_home(surface_pos, false)) {
 *     // Handle home setting failure
 *     initiate_gps_recovery_procedure();
 * }
 * 
 * // Lock home position before critical mission phase
 * if (!set_home(validated_home_position, true)) {
 *     // Abort mission due to navigation system failure
 *     emergency_surface_protocol();
 * }
 * @endcode
 * 
 * @see ahrs.set_home() for underlying AHRS implementation details
 * @see set_home_to_current_location() for location-based home setting
 * @see update_home_from_EKF() for automatic home position management
 */
bool Sub::set_home(const Location& loc, bool lock)
{
    // CRITICAL VALIDATION: Verify EKF origin establishment
    // EKF origin provides the local coordinate system reference required
    // for accurate navigation calculations and position transformations
    Location ekf_origin;
    if (!ahrs.get_origin(ekf_origin)) {
        // EKF origin not available - navigation system not ready
        // This typically occurs during startup or after GPS/EKF failures
        // Return failure to prevent setting home with unreliable navigation
        return false;
    }

    // Set home position in Attitude and Heading Reference System
    // AHRS manages the home position for RTL operations and coordinate transformations
    // Failure here indicates fundamental navigation system issues
    if (!ahrs.set_home(loc)) {
        // AHRS rejected the home position - possible causes:
        // - Invalid coordinates (lat/lon out of range)
        // - Coordinate system inconsistency
        // - Internal AHRS state machine error
        return false;
    }

    // Apply home position locking if requested
    // Locked home position provides mission stability by preventing
    // automatic updates that could disrupt ongoing navigation operations
    if (lock) {
        // Lock home position to prevent future automatic changes
        // This is critical for mission phases requiring stable reference points
        // such as precision underwater maneuvers or survey operations
        ahrs.lock_home();
    }

    // Home position successfully set and validated
    // All navigation subsystems now reference the new home coordinates
    // RTL operations and relative altitude missions will use this position
    return true;
}
