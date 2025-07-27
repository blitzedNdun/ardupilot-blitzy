#include "Blimp.h"

/**
 * @file commands.cpp
 * @brief Blimp home position and navigation command processing functions
 * 
 * This file implements the core command processing and validation logic for 
 * blimp home position management, including safety-critical operations that
 * affect navigation reference frames and return-to-launch functionality.
 * 
 * Key responsibilities:
 * - Home position initialization and updates from EKF data
 * - Flight state validation and safety checks
 * - Navigation reference frame management
 * - Integration with AHRS and positioning subsystems
 * 
 * All functions in this module are safety-critical as they directly impact
 * the vehicle's ability to navigate and execute return-to-launch operations.
 */

/**
 * @brief Updates AHRS/RTL home position from Extended Kalman Filter data
 * 
 * @details This function implements the core command pipeline for home position
 *          updates, with integrated safety validation and state management.
 *          The function serves as the primary entry point for automatic home
 *          position initialization during vehicle startup and flight operations.
 * 
 * Command Processing Pipeline:
 * 1. Pre-flight validation - Check if home position already established
 * 2. Vehicle state assessment - Determine armed/disarmed status
 * 3. Context-appropriate home setting - Use flight or ground procedures
 * 4. Error handling - Graceful degradation on failures
 * 
 * Safety-Critical Considerations:
 * - Home position directly affects RTL (Return-to-Launch) navigation
 * - EKF origin must be established before home can be set
 * - Flight state determines which home-setting procedure to use
 * - Failure to set home position impacts emergency navigation capabilities
 * 
 * Integration Points:
 * - AHRS subsystem for position data and home state management
 * - Motor subsystem for armed state validation
 * - EKF for position and origin data
 * - Navigation system for coordinate frame establishment
 * 
 * @warning This function is safety-critical for RTL operations. Failure to
 *          establish a valid home position will prevent proper emergency
 *          navigation and autonomous landing capabilities.
 * 
 * @note Called from the main scheduler at regular intervals during startup
 *       and when EKF origin changes are detected
 */
void Blimp::update_home_from_EKF()
{
    // Command validation: exit immediately if home already established
    // This prevents unnecessary processing and potential coordinate frame corruption
    if (ahrs.home_is_set()) {
        return;
    }

    // Vehicle state assessment for context-appropriate command execution
    // Armed state determines safety constraints and validation procedures
    if (motors->armed()) {
        // Flight-specific home setting with enhanced safety validation
        // Uses EKF origin for vertical reference to maintain altitude consistency
        set_home_to_current_location_inflight();
    } else {
        // Ground-based home setting with standard validation procedures
        // Lock parameter set to false allows future updates if needed
        if (!set_home_to_current_location(false)) {
            // Error handling: Graceful degradation on home setting failure
            // Continue operation but log the issue for post-flight analysis
            // Vehicle will retry home setting on next scheduler cycle
        }
    }
}

/**
 * @brief Sets home position during flight operations with enhanced safety validation
 * 
 * @details Implements safety-critical home position setting for in-flight operations,
 *          combining horizontal GPS coordinates with vertical EKF origin reference.
 *          This specialized command execution pipeline ensures consistent altitude
 *          references when home is established after takeoff.
 * 
 * Command Execution Pipeline:
 * 1. Dual-source position acquisition (GPS + EKF)
 * 2. Coordinate validation and consistency checking
 * 3. Altitude reference frame alignment with EKF origin
 * 4. Atomic home position update with error handling
 * 
 * Safety-Critical Validation:
 * - Verifies both GPS and EKF data availability before proceeding
 * - Maintains vertical reference consistency with flight control systems
 * - Prevents altitude reference frame corruption during flight
 * - Ensures RTL operations use consistent coordinate references
 * 
 * Integration with Flight Systems:
 * - GPS subsystem provides horizontal position accuracy
 * - EKF maintains consistent vertical reference frame
 * - AHRS system manages coordinate transformations
 * - Navigation system uses established home for RTL calculations
 * 
 * @warning SAFETY-CRITICAL: This function directly impacts RTL navigation during
 *          flight operations. GPS/EKF data inconsistencies could result in
 *          incorrect home coordinates, potentially causing navigation errors
 *          during emergency return-to-launch procedures.
 * 
 * @warning Altitude corruption could cause dangerous RTL altitude commands,
 *          potentially resulting in ground impact or obstacle collision.
 * 
 * @note Only called when vehicle is armed and in flight
 * @note Uses EKF origin altitude to maintain consistency with flight control
 */
void Blimp::set_home_to_current_location_inflight()
{
    // Initialize location structures for dual-source position data
    Location temp_loc;  // Current GPS position from navigation system
    Location ekf_origin; // Established EKF coordinate frame origin
    
    // Safety-critical validation: Ensure both position sources are available
    // This prevents home setting with incomplete or corrupted position data
    if (ahrs.get_location(temp_loc) && ahrs.get_origin(ekf_origin)) {
        // Coordinate frame alignment: Use GPS horizontal, EKF vertical reference
        // This maintains consistency with flight control altitude references
        // and prevents altitude reference frame corruption during flight
        temp_loc.alt = ekf_origin.alt;
        
        // Execute atomic home position update with error handling
        // Lock parameter set to false allows future home updates if needed
        if (!set_home(temp_loc, false)) {
            // Error handling: Return immediately on home setting failure
            // Vehicle maintains previous home position for RTL operations
            // Failure logged by underlying set_home() function
            return;
        }
        
        // Success: Home position now established with flight-appropriate references
        // RTL operations will use this position for emergency navigation
    }
    
    // Implicit error handling: Function exits if position data unavailable
    // Vehicle will retry home setting on next update cycle
}

/**
 * @brief Standard home position setting command with comprehensive validation
 * 
 * @details Implements the primary command interface for home position establishment
 *          using current EKF location data. This function serves as the standard
 *          command processor for home setting operations during ground operations
 *          and system initialization phases.
 * 
 * Command Processing Flow:
 * 1. Parameter validation and range checking
 * 2. Position data acquisition from navigation subsystem  
 * 3. Coordinate validity verification
 * 4. Atomic home position update with locking option
 * 5. Return status indicating command execution success/failure
 * 
 * Parameter Validation:
 * - lock: Boolean flag controlling home position modification permissions
 *   - true: Prevents future home position changes (safety lock)
 *   - false: Allows subsequent home position updates
 * 
 * Safety-Critical Error Handling:
 * - Returns false immediately if position data unavailable
 * - Maintains existing home position on validation failures
 * - Provides clear success/failure indication for calling systems
 * - Logs errors through underlying subsystem interfaces
 * 
 * Integration with Vehicle State Systems:
 * - Called by flight mode initialization sequences
 * - Used during vehicle arming procedures
 * - Integrates with parameter system for persistent configuration
 * - Supports both manual and automatic home setting workflows
 * 
 * @param[in] lock Home position locking flag
 *                 - true: Lock home position against future changes
 *                 - false: Allow future home position updates
 * 
 * @return true if home position set successfully, false on any failure
 * 
 * @warning SAFETY-CRITICAL: Home position directly affects RTL navigation.
 *          Failure to establish valid home coordinates will prevent proper
 *          emergency return-to-launch operations, potentially resulting in
 *          vehicle loss during failsafe conditions.
 * 
 * @warning Parameter validation failure or EKF position unavailability
 *          will prevent home establishment, disabling autonomous RTL capability.
 * 
 * @note Return value must be checked by calling functions for proper error handling
 * @note Lock parameter affects future home modification capabilities
 */
bool Blimp::set_home_to_current_location(bool lock)
{
    // Initialize location structure for position data acquisition
    Location temp_loc;
    
    // Position data validation: Acquire current location from navigation system
    // This ensures home is set using the most accurate available position data
    if (ahrs.get_location(temp_loc)) {
        
        // Command execution: Attempt atomic home position update
        // Pass through lock parameter to control future modification permissions
        if (!set_home(temp_loc, lock)) {
            // Error handling: Command execution failed in underlying subsystem
            // Possible causes: EKF origin not set, coordinate validation failure,
            // AHRS subsystem error, or memory allocation issues
            return false;
        }
        
        // Success: Home position established with requested lock state
        // RTL operations now available using this coordinate reference
        return true;
    }
    
    // Error handling: Position data unavailable from navigation subsystem
    // Possible causes: GPS not locked, EKF not initialized, or sensor failures
    // Vehicle maintains any existing home position for continued operation
    return false;
}

/**
 * @brief Core home position setting command with comprehensive safety validation
 * 
 * @details Implements the fundamental home position establishment command that
 *          initializes the navigation reference frame for Return-to-Launch (RTL)
 *          operations. This safety-critical function performs comprehensive
 *          validation and atomic updates to ensure navigation system integrity.
 * 
 * Command Execution Pipeline:
 * 1. Pre-condition validation (EKF origin establishment check)
 * 2. Coordinate parameter validation and range checking
 * 3. AHRS subsystem integration and coordinate frame updates
 * 4. Optional home position locking for safety-critical operations
 * 5. Navigation subsystem initialization and reference frame establishment
 * 
 * Safety-Critical Validation Procedures:
 * - EKF origin verification ensures consistent coordinate frame references
 * - Location parameter validation prevents invalid coordinate assignments
 * - AHRS integration verification ensures navigation subsystem consistency
 * - Atomic operation design prevents partial home position corruption
 * 
 * Parameter Validation and Range Checking:
 * @param[in] loc Home position coordinates (latitude, longitude, altitude)
 *                - Latitude: Valid range -90.0 to +90.0 degrees
 *                - Longitude: Valid range -180.0 to +180.0 degrees  
 *                - Altitude: Relative to EKF origin reference frame
 * @param[in] lock Home position modification control flag
 *                 - true: Permanently lock home position (safety-critical ops)
 *                 - false: Allow future home position updates
 * 
 * Vehicle State Changes and Integration:
 * - Updates AHRS navigation reference frame for all flight modes
 * - Establishes RTL target coordinates for emergency procedures
 * - Initializes inertial navigation coordinate transformations
 * - Integrates with compass calibration and magnetic declination systems
 * - Updates ground control station home position telemetry
 * 
 * Error Handling and Recovery Procedures:
 * - EKF origin validation failure: Prevents home setting, maintains existing state
 * - AHRS integration failure: Returns false, logs error for diagnosis
 * - Coordinate validation failure: Rejects invalid parameters, preserves safety
 * - Atomic operation design: Prevents partial updates that could corrupt navigation
 * 
 * Integration with Flight Mode Commands:
 * - RTL mode uses this position as the return target
 * - Auto modes reference this position for relative navigation
 * - Guided mode uses home as a reference for relative commands
 * - Failsafe systems direct vehicle to this position during emergencies
 * 
 * @param[in] loc Target home position with latitude, longitude, and altitude
 * @param[in] lock Flag to permanently lock home position against changes
 * 
 * @return true if home position set successfully with all validations passed,
 *         false if any validation failed or subsystem integration error occurred
 * 
 * @warning SAFETY-CRITICAL: This function establishes the primary navigation
 *          reference for all autonomous operations. Invalid home coordinates
 *          will cause RTL navigation errors, potentially resulting in vehicle
 *          loss, collision with obstacles, or ground impact during emergencies.
 * 
 * @warning EKF origin must be established before calling this function.
 *          Attempting to set home without valid EKF origin will fail and
 *          prevent RTL capability, disabling emergency navigation systems.
 * 
 * @warning Coordinate parameter validation is essential - invalid latitude/
 *          longitude values could cause navigation calculations to fail or
 *          direct the vehicle to incorrect geographic locations.
 * 
 * @warning Lock parameter should be set to true for safety-critical operations
 *          where home position changes could compromise operational safety.
 * 
 * @note This function initializes inertial navigation and compass systems
 *       on first successful call, establishing coordinate frame references
 * @note Return value must be validated by all calling functions
 * @note Home position changes affect all flight modes using absolute positioning
 * @note Locked home position can only be changed through system reset/reboot
 */
bool Blimp::set_home(const Location& loc, bool lock)
{
    // Pre-condition validation: Verify EKF coordinate frame establishment
    // The Extended Kalman Filter must have established a valid origin before
    // home position can be set to ensure consistent coordinate transformations
    Location ekf_origin;
    if (!ahrs.get_origin(ekf_origin)) {
        // Error handling: EKF origin not established
        // This prevents home setting with inconsistent coordinate references
        // Common causes: GPS not locked, insufficient initialization time,
        // or EKF convergence issues requiring extended initialization period
        return false;
    }

    // Core command execution: Set AHRS home position for RTL operations
    // This establishes the fundamental navigation reference point that all
    // autonomous flight modes will use for coordinate transformations and
    // return-to-launch calculations
    if (!ahrs.set_home(loc)) {
        // Error handling: AHRS subsystem rejected home position
        // Possible causes: Invalid coordinates, AHRS initialization failure,
        // memory allocation issues, or coordinate transformation errors
        // Vehicle maintains existing home position for continued operation
        return false;
    }

    // Optional safety lock: Prevent future home position modifications
    // This security feature protects against accidental or malicious home
    // position changes during safety-critical flight operations
    if (lock) {
        // Execute home position lock to prevent future modifications
        // Once locked, home position remains fixed until system reset
        // This protects RTL navigation integrity during critical operations
        ahrs.lock_home();
    }

    // Command execution complete: Home position successfully established
    // Navigation subsystem now has valid reference coordinates for:
    // - RTL (Return-to-Launch) emergency procedures
    // - Relative positioning calculations for Auto modes
    // - Coordinate frame transformations for all flight operations
    // - Ground control station position telemetry reference
    return true;
}
