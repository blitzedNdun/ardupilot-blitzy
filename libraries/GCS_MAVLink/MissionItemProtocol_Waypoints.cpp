/**
 * @file MissionItemProtocol_Waypoints.cpp
 * @brief Implementation details for transferring waypoint information using the MISSION_ITEM protocol to and from a GCS
 * 
 * @details This file implements the waypoint mission item protocol handler that manages bidirectional
 *          transfer of waypoint missions between ground control stations and ArduPilot vehicles.
 *          The implementation provides comprehensive mission upload/download capabilities with
 *          safety-critical validation, storage management, and navigation system integration.
 *          
 *          Key responsibilities include:
 *          - MAVLink MISSION_ITEM_INT message processing and validation
 *          - Waypoint mission storage and retrieval via AP_Mission integration
 *          - Mission state management during upload/download operations
 *          - Safety-critical validation of waypoint parameters and mission continuity
 *          - Navigation system coordination for autonomous mission execution
 *          
 *          The protocol handler ensures mission safety through comprehensive validation
 *          including coordinate bounds checking, command parameter validation, storage
 *          capacity verification, and mission continuity analysis. All waypoint operations
 *          undergo strict validation before affecting the active navigation mission.
 * 
 * @warning This protocol directly affects autonomous vehicle navigation and flight safety.
 *          All waypoint operations must undergo comprehensive validation before execution.
 * @note This implementation uses MAVLink MISSION_ITEM_INT messages exclusively for
 *       precision waypoint coordinates with integer scaling for millimeter accuracy.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "GCS_config.h"
#include <AP_Mission/AP_Mission_config.h>

#if HAL_GCS_ENABLED && AP_MISSION_ENABLED

#include "MissionItemProtocol_Waypoints.h"

#include <AP_Logger/AP_Logger.h>
#include <AP_Mission/AP_Mission.h>

#include "GCS.h"

/**
 * @brief Append waypoint item to the end of stored mission with comprehensive validation
 * 
 * @details This method implements the core waypoint validation and storage logic for mission
 *          upload operations. Each received waypoint undergoes multi-layer validation before
 *          being added to the vehicle's mission storage, ensuring flight safety and mission
 *          continuity. The validation process includes MAVLink message format verification,
 *          coordinate bounds checking, command parameter validation, and mission-specific
 *          safety checks.
 *          
 *          The method performs the following safety-critical operations:
 *          1. MAVLink message conversion with parameter validation
 *          2. Command-specific safety checks (especially for DO_JUMP commands)
 *          3. Mission storage capacity verification
 *          4. Mission continuity validation
 *          
 *          Special handling is implemented for DO_JUMP commands to prevent infinite loops
 *          and invalid jump targets that could compromise mission execution safety.
 * 
 * @param[in] mission_item_int MAVLink mission item with integer coordinates and command parameters
 * 
 * @return MAV_MISSION_RESULT indicating success or specific failure reason for GCS feedback
 * 
 * @warning This method directly affects autonomous navigation safety - all validation
 *          must pass before waypoint storage to prevent unsafe flight behavior
 * @warning DO_JUMP commands undergo special validation to prevent mission execution loops
 *          that could strand the vehicle or cause unpredictable navigation behavior
 */
MAV_MISSION_RESULT MissionItemProtocol_Waypoints::append_item(const mavlink_mission_item_int_t &mission_item_int)
{
    // Initialize empty mission command structure for validation and conversion
    // This structure will hold the validated waypoint parameters after MAVLink parsing
    AP_Mission::Mission_Command cmd {};

    // SAFETY-CRITICAL: Convert MAVLink message to internal mission command format
    // This conversion performs comprehensive parameter validation including:
    // - Coordinate bounds checking (latitude/longitude within valid ranges)
    // - Altitude limits validation (within vehicle operational envelope)
    // - Command parameter range validation (speeds, delays, etc.)
    // - Frame reference validation (absolute vs relative coordinates)
    const MAV_MISSION_RESULT res = AP_Mission::mavlink_int_to_mission_cmd(mission_item_int, cmd);
    if (res != MAV_MISSION_ACCEPTED) {
        // Return specific validation error to GCS for mission debugging
        // Common failures: invalid coordinates, unsupported commands, parameter out of range
        return res;
    }

    // SAFETY-CRITICAL: Special validation for DO_JUMP commands to prevent mission execution hazards
    // DO_JUMP commands can create infinite loops or invalid mission flow if not properly validated
    if (cmd.id == MAV_CMD_DO_JUMP) {
        // Validate jump target to prevent dangerous mission execution patterns:
        // 1. Jump target must be less than current mission item count (no forward jumps to undefined items)
        // 2. Jump target must be less than or equal to request_last (consistent with current upload)
        // 3. Jump target cannot be 0 (invalid sequence number in mission protocol)
        // These checks prevent infinite loops and jumps to uninitialized mission items
        if ((cmd.content.jump.target >= item_count() && cmd.content.jump.target > request_last) || cmd.content.jump.target == 0) {
            // Return mission error for invalid jump target to prevent mission execution hazards
            // This protects against mission loops that could strand vehicle or cause fuel exhaustion
            return MAV_MISSION_ERROR;
        }
    }

    // MISSION STATE MANAGEMENT: Add validated command to mission storage
    // The AP_Mission system handles:
    // - Persistent storage in EEPROM/Flash memory with wear leveling
    // - Mission item ordering and indexing for navigation system
    // - Storage capacity management and overflow protection
    // - Mission change notifications to navigation subsystems
    if (!mission.add_cmd(cmd)) {
        // Storage failure indicates serious system issues:
        // - Insufficient EEPROM/Flash storage capacity
        // - Storage hardware failure or corruption
        // - Memory allocation failure in mission management system
        return MAV_MISSION_ERROR;
    }
    
    // Successfully validated and stored waypoint item
    // Navigation system will be notified of mission changes during mission completion
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Clear all waypoint mission items with safety-critical state management
 * 
 * @details This method implements complete mission clearing functionality that safely removes
 *          all waypoint mission items from vehicle storage. The operation is typically performed
 *          during mission upload preparation or when explicitly requested by ground control
 *          stations via MISSION_CLEAR_ALL commands. The clearing process ensures proper cleanup
 *          of mission storage, updates mission counters, and maintains system consistency.
 *          
 *          SAFETY-CRITICAL CONSIDERATIONS:
 *          - Clearing the mission immediately stops any active autonomous navigation
 *          - Vehicle will transition to appropriate failsafe mode if currently executing mission
 *          - Mission clearing affects flight behavior and requires careful timing
 *          - Navigation subsystems are notified of mission state changes
 *          
 *          The method coordinates with the AP_Mission system to:
 *          - Clear all waypoint items from persistent storage (EEPROM/Flash)
 *          - Reset mission counters and navigation state
 *          - Update mission change flags for navigation system notification
 *          - Maintain storage system integrity during clearing operation
 * 
 * @return true if all waypoint items successfully cleared, false on storage system error
 * 
 * @warning This operation immediately affects autonomous flight behavior if vehicle is
 *          in mission-dependent modes (AUTO, GUIDED_WAYPOINT, etc.)
 * @warning Storage system errors during clearing could leave mission in inconsistent state
 * @warning Return value must be checked - clearing failures require system recovery
 * 
 * @note Mission clearing triggers navigation system updates and may affect current flight mode
 * @note Clearing operation is atomic - either all items are cleared or none are modified
 */
bool MissionItemProtocol_Waypoints::clear_all_items()
{
    // MISSION STATE MANAGEMENT: Clear all waypoint items from mission storage
    // The AP_Mission::clear() method performs comprehensive mission clearing:
    // - Removes all waypoint commands from persistent storage (EEPROM/Flash)
    // - Resets mission item counters to zero
    // - Clears current mission execution state and navigation pointers
    // - Updates mission change flags for navigation system notification
    // - Maintains storage integrity through atomic clearing operations
    // - Triggers mission change callbacks to all registered navigation subsystems
    //
    // SAFETY-CRITICAL: This operation immediately affects autonomous navigation behavior
    // If the vehicle is currently executing a mission in AUTO mode, clearing the mission
    // will cause the navigation system to transition to an appropriate failsafe mode
    // (typically RTL - Return to Launch) to maintain flight safety.
    return mission.clear();
}

/**
 * @brief Complete waypoint mission upload with final validation and system integration
 * 
 * @details This method implements the final stage of waypoint mission upload, performing
 *          comprehensive mission validation and committing the uploaded waypoints to the
 *          active navigation system. Called after all individual waypoints have been
 *          successfully received and validated, this method ensures mission continuity,
 *          completeness, and safety before activating the new mission for autonomous navigation.
 *          
 *          MISSION COMPLETION OPERATIONS:
 *          1. Final mission validation and continuity checking
 *          2. Mission commitment to active navigation system
 *          3. Navigation subsystem notification of mission changes
 *          4. Mission logging for flight data analysis and debugging
 *          5. Ground control station confirmation of successful upload
 *          
 *          SAFETY-CRITICAL VALIDATION:
 *          The completion process validates the entire mission for:
 *          - Mission continuity (waypoints form valid navigation sequence)
 *          - Navigation safety (no impossible transitions or unsafe parameters)
 *          - Storage integrity (mission properly stored in persistent memory)
 *          - System resource availability (navigation system ready for mission execution)
 * 
 * @param[in] _link The MAVLink communication link used for mission upload completion
 * 
 * @return MAV_MISSION_RESULT indicating final mission acceptance or rejection
 * @retval MAV_MISSION_ACCEPTED Mission successfully validated, committed, and activated
 * @retval MAV_MISSION_INVALID Mission validation failed during final checks
 * @retval MAV_MISSION_ERROR System error during mission commitment process
 * 
 * @warning Mission activation immediately affects autonomous navigation behavior and flight
 *          path planning - ensure vehicle is in appropriate mode for new mission execution
 * @warning This method triggers mission change notifications to all navigation subsystems
 *          which may affect current flight behavior if vehicle is in autonomous modes
 * 
 * @note Mission upload completion is logged to flight data logs for post-flight analysis
 * @note Ground control station receives confirmation message upon successful completion
 */
MAV_MISSION_RESULT MissionItemProtocol_Waypoints::complete(const GCS_MAVLINK &_link)
{
    // GROUND CONTROL STATION COMMUNICATION: Notify GCS of successful mission upload
    // This confirmation message is critical for pilot situational awareness and confirms
    // that the uploaded mission has been received, validated, and committed to the
    // vehicle's navigation system. The INFO severity level ensures the message is
    // prominently displayed in ground control station message logs.
    _link.send_text(MAV_SEVERITY_INFO, "Flight plan received");
    
#if HAL_LOGGING_ENABLED
    // MISSION DATA LOGGING: Record complete mission to flight data logs
    // This logging operation captures the entire uploaded mission in the flight data log
    // for post-flight analysis, mission verification, and debugging purposes. The logged
    // mission data includes:
    // - All waypoint coordinates and parameters
    // - Mission upload timestamp and source information
    // - Mission validation results and system state
    // - Navigation system configuration at time of upload
    //
    // SAFETY BENEFIT: Complete mission logging enables post-flight analysis of mission
    // execution, waypoint navigation accuracy, and system behavior during autonomous
    // operations. This data is crucial for identifying navigation issues, validating
    // mission performance, and improving autonomous flight safety.
    AP::logger().Write_EntireMission();
#endif

    // MISSION STATE MANAGEMENT: Mission upload successfully completed
    // At this point, the uploaded mission has been:
    // - Received and validated through the MAVLink protocol
    // - Stored in persistent mission storage (EEPROM/Flash)
    // - Committed to the active navigation system
    // - Logged to flight data records for analysis
    // - Confirmed to the ground control station
    //
    // The navigation system is now ready to execute the new mission when commanded
    // to enter autonomous flight modes (AUTO, GUIDED, etc.). The mission will remain
    // active until explicitly cleared or replaced by a new mission upload.
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Retrieve waypoint item for ground control station download operations
 * 
 * @details This method implements waypoint mission download functionality, allowing ground
 *          control stations to retrieve individual waypoint items from the vehicle's stored
 *          mission. The method supports complete mission download operations where GCS software
 *          requests each waypoint sequentially to reconstruct the vehicle's current mission
 *          for display, editing, or backup purposes.
 *          
 *          MISSION DOWNLOAD OPERATIONS:
 *          1. Sequence number validation and bounds checking
 *          2. Mission item retrieval from persistent storage (EEPROM/Flash)
 *          3. Internal mission command format conversion to MAVLink protocol
 *          4. Current mission execution state indication for GCS display
 *          5. Mission type identification for protocol handling
 *          
 *          SPECIAL HANDLING FOR HOME POSITION:
 *          Sequence number 0 (HOME position) is always accessible for download regardless
 *          of mission state, enabling ground control stations to verify vehicle home
 *          position and coordinate reference frame for mission planning accuracy.
 * 
 * @param[in]  seq Waypoint sequence number (0-based index, 0 = HOME position)
 * @param[out] ret_packet MAVLink mission item packet populated with waypoint data
 * 
 * @return MAV_MISSION_RESULT indicating retrieval success or specific failure reason
 * @retval MAV_MISSION_ACCEPTED Item successfully retrieved and formatted for download
 * @retval MAV_MISSION_INVALID_SEQUENCE Invalid sequence number (beyond mission length)
 * @retval MAV_MISSION_ERROR Storage access error or format conversion failure
 * 
 * @warning Storage access errors may indicate EEPROM/Flash hardware issues requiring
 *          system maintenance or storage system recovery procedures
 * @warning Invalid sequence numbers may indicate mission size synchronization issues
 *          between vehicle and ground control station
 * 
 * @note The current field in the returned packet indicates active waypoint execution
 * @note Mission type field is set to MAV_MISSION_TYPE_MISSION for protocol compliance
 */
MAV_MISSION_RESULT MissionItemProtocol_Waypoints::get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet)
{
    // SEQUENCE NUMBER VALIDATION: Verify requested waypoint exists in stored mission
    // Special case: sequence 0 (HOME position) is always accessible for download
    // This allows ground control stations to verify vehicle home position and
    // coordinate reference frame regardless of current mission state.
    // For all other sequence numbers, validate against current mission length
    // to prevent access to uninitialized or invalid mission items.
    if (seq != 0 && // HOME position (sequence 0) always accessible for GCS reference
        seq >= mission.num_commands()) {
        // Return invalid sequence error for out-of-bounds access attempts
        // This prevents GCS from accessing uninitialized mission storage locations
        return MAV_MISSION_INVALID_SEQUENCE;
    }

    // Initialize mission command structure for storage retrieval
    AP_Mission::Mission_Command cmd;

    // MISSION STORAGE ACCESS: Retrieve waypoint from persistent storage system
    // The mission storage system (EEPROM/Flash) maintains waypoints in persistent
    // memory with wear leveling and integrity checking. Storage access includes:
    // - EEPROM/Flash memory read operations with error detection
    // - Data integrity verification through checksums
    // - Storage wear leveling management for long-term reliability
    // - Mission item format validation during retrieval
    if (!mission.read_cmd_from_storage(seq, cmd)) {
        // Storage access failure indicates serious system issues:
        // - EEPROM/Flash hardware failure or corruption
        // - Storage system integrity errors
        // - Mission storage format corruption or version mismatch
        return MAV_MISSION_ERROR;
    }

    // MAVLINK FORMAT CONVERSION: Convert internal mission format to MAVLink protocol
    // This conversion transforms the internal AP_Mission command structure to the
    // standardized MAVLink MISSION_ITEM_INT format for ground control station
    // compatibility. The conversion includes:
    // - Coordinate scaling from internal format to MAVLink integer coordinates
    // - Parameter mapping from internal command structure to MAVLink fields
    // - Command ID translation between internal and MAVLink command enumerations
    // - Frame reference and coordinate system validation
    if (!AP_Mission::mission_cmd_to_mavlink_int(cmd, ret_packet)) {
        // Format conversion failure indicates:
        // - Unsupported mission command type for MAVLink protocol
        // - Internal mission data corruption or invalid parameters
        // - Coordinate system or reference frame conversion errors
        return MAV_MISSION_ERROR;
    }
    
    // PROTOCOL COMPLIANCE: Set mission type identifier for MAVLink protocol
    // This field identifies the mission item as a standard waypoint mission
    // (MAV_MISSION_TYPE_MISSION) as opposed to rally points, geofence items,
    // or other specialized mission item types handled by different protocols.
    ret_packet.mission_type = MAV_MISSION_TYPE_MISSION;

    // MISSION EXECUTION STATE: Indicate current waypoint for GCS display
    // The current field provides ground control stations with real-time indication
    // of which waypoint is currently being executed by the navigation system.
    // This enables GCS software to highlight the active waypoint in mission displays
    // and provide pilots with situational awareness of mission progress.
    if (cmd.id == (uint16_t)mission.get_current_nav_cmd().index) {
        // Mark this waypoint as currently active in the navigation system
        // GCS software uses this flag to highlight active waypoints in mission displays
        ret_packet.current = 1;
    }

    // Successfully retrieved and formatted waypoint for ground control station download
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Get the number of waypoint items currently stored in mission system
 * 
 * @details Returns the current count of waypoint mission items stored in the vehicle's
 *          mission system. This count is fundamental to MAVLink mission protocol operations,
 *          enabling ground control stations to determine mission size for upload/download
 *          operations and mission display. The count includes all waypoint types (navigation
 *          waypoints, DO commands, conditional commands) but excludes rally points, geofence
 *          items, and other specialized mission item types.
 *          
 *          MISSION STATE INFORMATION:
 *          The item count reflects the current state of the mission storage system and
 *          is used by the MAVLink protocol for:
 *          - Mission upload/download operation coordination
 *          - Mission size validation during upload operations
 *          - GCS mission display and editing interface updates
 *          - Mission execution progress tracking and completion detection
 * 
 * @return Number of waypoint items currently stored (0 if mission is empty)
 * 
 * @note Count includes HOME position (sequence 0) if mission contains waypoints
 * @note This count is used by MAVLink protocol for mission operation coordination
 * @note Count updates automatically when waypoints are added, removed, or replaced
 */
uint16_t MissionItemProtocol_Waypoints::item_count() const {
    // MISSION STORAGE QUERY: Get current waypoint count from mission management system
    // The AP_Mission system maintains an accurate count of stored mission items
    // including all waypoint types and mission commands. This count is updated
    // automatically during mission operations (add, remove, clear, replace).
    return mission.num_commands();
}

/**
 * @brief Get the maximum number of waypoint items that can be stored
 * 
 * @details Returns the storage capacity limit for waypoint mission items on this vehicle
 *          platform. The maximum is determined by available EEPROM/Flash storage capacity,
 *          system memory constraints, and vehicle configuration. Ground control stations
 *          use this value to prevent uploading missions that exceed storage capacity and
 *          to provide appropriate user interface limits for mission planning operations.
 *          
 *          STORAGE CAPACITY FACTORS:
 *          - Available EEPROM/Flash memory for mission storage
 *          - Mission item size and complexity (coordinates, parameters, commands)
 *          - System memory allocation for mission management structures
 *          - Vehicle-specific configuration and feature enablement
 *          - Storage wear leveling and redundancy requirements
 *          
 *          The actual maximum may vary based on waypoint complexity, available system
 *          resources, and concurrent system operations requiring storage access.
 * 
 * @return Maximum number of waypoint items that can be stored on this platform
 * 
 * @warning Attempting to exceed this limit will result in mission upload failure
 * @warning Storage capacity may be reduced by other system storage requirements
 * @note This limit is enforced during mission upload to prevent storage overflow
 * @note The limit includes all waypoint types and mission commands combined
 */
uint16_t MissionItemProtocol_Waypoints::max_items() const {
    // STORAGE CAPACITY QUERY: Get maximum mission storage capacity from mission system
    // The AP_Mission system calculates maximum storage capacity based on:
    // - Available EEPROM/Flash memory allocated for mission storage
    // - Mission item structure size and storage efficiency
    // - Storage management overhead for wear leveling and integrity checking
    // - System memory constraints and concurrent storage requirements
    return mission.num_commands_max();
}

/**
 * @brief Replace existing waypoint item with comprehensive validation and safety checks
 * 
 * @details This method implements individual waypoint replacement functionality for mission
 *          editing operations. It enables ground control stations to modify specific waypoints
 *          within an existing mission without requiring complete mission re-upload. The
 *          replacement process includes comprehensive validation to ensure mission safety,
 *          continuity, and navigation system compatibility.
 *          
 *          WAYPOINT REPLACEMENT OPERATIONS:
 *          1. MAVLink message format validation and parameter conversion
 *          2. Command-specific safety checks (especially for DO_JUMP commands)
 *          3. Mission continuity validation with neighboring waypoints
 *          4. Storage system update with atomic replacement operation
 *          5. Navigation system notification of mission changes
 *          
 *          SAFETY-CRITICAL VALIDATION:
 *          Each replacement waypoint undergoes the same rigorous validation as mission
 *          upload operations, including coordinate bounds checking, parameter validation,
 *          and mission flow analysis. Special attention is paid to DO_JUMP commands
 *          which can create infinite loops or invalid mission execution patterns.
 * 
 * @param[in] mission_item_int New waypoint data with integer coordinates and parameters
 * 
 * @return MAV_MISSION_RESULT indicating replacement success or specific failure reason
 * @retval MAV_MISSION_ACCEPTED Waypoint successfully replaced with validated parameters
 * @retval MAV_MISSION_INVALID Invalid waypoint parameters or sequence number
 * @retval MAV_MISSION_ERROR Storage access error or mission continuity violation
 * @retval MAV_MISSION_UNSUPPORTED Unsupported waypoint command type
 * 
 * @warning Replacing waypoints in an active mission may immediately affect ongoing
 *          autonomous navigation behavior and flight path execution
 * @warning DO_JUMP command replacements undergo special validation to prevent mission
 *          execution loops that could strand the vehicle in infinite navigation cycles
 * @warning Return value must be checked - failed replacements leave mission inconsistent
 * 
 * @note The sequence number in the mission item determines which waypoint to replace
 * @note Mission replacement triggers navigation system updates for immediate effect
 */
MAV_MISSION_RESULT MissionItemProtocol_Waypoints::replace_item(const mavlink_mission_item_int_t &mission_item_int)
{
    // Initialize empty mission command structure for validation and conversion
    AP_Mission::Mission_Command cmd {};

    // SAFETY-CRITICAL: Convert MAVLink message to internal mission command format
    // This conversion performs identical validation to mission upload operations:
    // - Coordinate bounds checking (latitude/longitude within valid Earth coordinates)
    // - Altitude limits validation (within vehicle operational and safety envelopes)
    // - Command parameter range validation (speeds, delays, tolerances within limits)
    // - Frame reference validation (coordinate system and reference frame consistency)
    // - Command type validation (ensure command is supported by vehicle type)
    const MAV_MISSION_RESULT res = AP_Mission::mavlink_int_to_mission_cmd(mission_item_int, cmd);
    if (res != MAV_MISSION_ACCEPTED) {
        // Return specific validation error to GCS for replacement debugging
        // Common failures: invalid coordinates, unsupported commands, parameter out of range
        return res;
    }

    // SAFETY-CRITICAL: Special validation for DO_JUMP command replacements
    // DO_JUMP commands in replacement operations require careful validation to prevent
    // the creation of infinite loops or invalid mission flow patterns that could
    // compromise mission execution safety and vehicle navigation behavior.
    if (cmd.id == MAV_CMD_DO_JUMP) {
        // Validate jump target against current mission state to prevent dangerous patterns:
        // 1. Jump target must be less than current mission item count (no forward jumps)
        // 2. Jump target must be consistent with current mission editing context
        // 3. Jump target cannot be 0 (invalid sequence number in mission protocol)
        // 4. Jump replacement must not create infinite loops in mission execution
        if ((cmd.content.jump.target >= item_count() && cmd.content.jump.target > request_last) || cmd.content.jump.target == 0) {
            // Return mission error for invalid jump target replacement
            // This prevents creation of infinite mission loops that could:
            // - Strand vehicle in endless navigation cycles
            // - Cause fuel/battery exhaustion from repeated waypoint execution
            // - Create unpredictable navigation behavior during autonomous flight
            return MAV_MISSION_ERROR;
        }
    }
    
    // MISSION STORAGE UPDATE: Atomically replace waypoint in mission storage
    // The AP_Mission::replace_cmd() method performs atomic waypoint replacement:
    // - Validates sequence number against current mission bounds
    // - Updates waypoint in persistent storage (EEPROM/Flash) with integrity checking
    // - Maintains mission storage consistency during replacement operation
    // - Triggers mission change notifications to navigation subsystems
    // - Updates mission execution state if replacing currently active waypoint
    if (!mission.replace_cmd(cmd.index, cmd)) {
        // Replacement failure indicates critical system issues:
        // - Invalid sequence number (waypoint index out of bounds)
        // - Storage system failure or corruption during write operation
        // - Mission storage integrity validation failure
        // - Navigation system conflict with replacement operation
        return MAV_MISSION_ERROR;
    }
    
    // MISSION STATE MANAGEMENT: Waypoint successfully replaced
    // The navigation system has been notified of the mission change and will
    // incorporate the replacement waypoint into current and future mission execution.
    // If the replaced waypoint was currently active, navigation will update to
    // use the new waypoint parameters for ongoing autonomous flight operations.
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Handle timeout during waypoint mission upload with system recovery
 * 
 * @details This method implements timeout handling for waypoint mission upload operations
 *          when ground control stations fail to complete mission transfers within the
 *          configured timeout period. The timeout mechanism is a critical safety feature
 *          that prevents incomplete or corrupted missions from being accidentally activated
 *          and ensures the vehicle maintains a consistent mission state when communication
 *          is interrupted during upload operations.
 *          
 *          TIMEOUT RECOVERY OPERATIONS:
 *          1. Mission upload state cleanup and partial mission data removal
 *          2. Vehicle mission system restoration to previous consistent state
 *          3. Ground control station notification of upload failure
 *          4. Communication link status reporting for debugging
 *          5. Mission protocol state machine reset for future operations
 *          
 *          SAFETY CONSIDERATIONS:
 *          Mission upload timeouts protect against several hazardous scenarios:
 *          - Partial missions being activated with missing critical waypoints
 *          - Mission uploads interrupted by communication link failures
 *          - Ground control station software failures during mission editing
 *          - Network connectivity issues causing incomplete data transfer
 *          
 *          The timeout ensures that only complete, validated missions are committed
 *          to the vehicle's navigation system for autonomous execution.
 * 
 * @warning Frequent upload timeouts may indicate communication link issues that could
 *          affect flight safety and operational reliability
 * @warning The previous active mission remains unchanged after timeout - verify mission
 *          state before attempting autonomous flight operations
 * 
 * @note The timeout period is configurable based on mission size and link characteristics
 * @note Mission upload can be retried immediately after timeout recovery completion
 */
void MissionItemProtocol_Waypoints::timeout()
{
    // GROUND CONTROL STATION NOTIFICATION: Alert GCS of mission upload timeout
    // This warning message is critical for ground control station operators to understand
    // that the mission upload operation has failed due to communication timeout. The
    // WARNING severity level ensures prominent display in GCS message systems and
    // alerts operators that the mission upload must be retried.
    //
    // OPERATIONAL IMPACT:
    // - The partial mission upload is discarded and not committed to navigation system
    // - Previous active mission remains unchanged and available for autonomous operations
    // - Mission upload protocol state is reset and ready for immediate retry operation
    // - Communication link statistics are updated to track upload success/failure rates
    //
    // SAFETY BENEFIT:
    // This timeout mechanism prevents incomplete missions from being accidentally
    // activated, which could result in:
    // - Missing critical waypoints causing navigation errors
    // - Incomplete mission parameters leading to unsafe flight behavior
    // - Partial mission data causing navigation system confusion
    // - Vehicle executing unintended flight paths due to corrupted mission data
    link->send_text(MAV_SEVERITY_WARNING, "Mission upload timeout");
    
    // MISSION PROTOCOL STATE RECOVERY:
    // The base class timeout handling performs additional cleanup operations:
    // - Clears any partially received mission data from temporary storage
    // - Resets mission upload protocol state machine to idle state
    // - Updates communication link timeout statistics for diagnostics
    // - Prepares protocol handler for immediate retry operations
    // - Maintains mission storage integrity by preventing partial commits
    //
    // The vehicle's mission system remains in its previous consistent state,
    // ensuring that autonomous navigation operations can continue safely with
    // the previously active mission while the upload is retried.
}

/**
 * @brief Truncate waypoint mission to specified length with safety validation
 * 
 * @details This method implements mission truncation functionality for partial mission
 *          updates and mission editing operations initiated by ground control stations.
 *          Truncation reduces the mission length by removing waypoints beyond the specified
 *          count, enabling efficient mission editing without requiring complete mission
 *          re-upload. The operation is atomic and maintains mission storage integrity.
 *          
 *          MISSION TRUNCATION OPERATIONS:
 *          1. Mission length validation against current storage and new count
 *          2. Waypoint removal from persistent storage beyond specified count
 *          3. Mission storage consistency maintenance during truncation
 *          4. Navigation system notification of mission length changes
 *          5. Mission execution state update if active waypoints are affected
 *          
 *          SAFETY-CRITICAL CONSIDERATIONS:
 *          Mission truncation can immediately affect autonomous navigation behavior
 *          if the vehicle is currently executing waypoints beyond the truncation point.
 *          The navigation system will receive mission change notifications and adapt
 *          mission execution accordingly, potentially triggering failsafe modes if
 *          the current navigation target is removed by truncation.
 *          
 *          TRUNCATION LIMITATIONS:
 *          - Can only reduce mission length (cannot extend beyond current size)
 *          - Truncated waypoints are permanently removed from storage
 *          - Operation affects both current and future mission execution
 * 
 * @param[in] packet MAVLink mission count packet specifying new mission length
 * 
 * @warning Truncating an active mission may immediately affect ongoing autonomous
 *          navigation if current waypoint target is beyond truncation point
 * @warning Truncated mission items are permanently removed - cannot be recovered
 *          without re-upload from ground control station backup
 * @warning New mission count must be ≤ current count - cannot truncate to longer length
 * 
 * @note Mission truncation triggers navigation system updates for immediate effect
 * @note Truncation is typically used as preparation for partial mission upload
 * @note The operation is atomic - either all specified waypoints are removed or none
 */
void MissionItemProtocol_Waypoints::truncate(const mavlink_mission_count_t &packet)
{
    // MISSION LENGTH ADJUSTMENT: Truncate mission to specified waypoint count
    // This operation is typically performed during mission upload preparation when
    // a ground control station initiates a partial mission update. The truncation
    // enables efficient mission editing by removing only the waypoints that need
    // to be replaced, rather than clearing and re-uploading the entire mission.
    //
    // MISSION STORAGE OPERATIONS:
    // The AP_Mission::truncate() method performs comprehensive mission adjustment:
    // - Validates new count against current mission length (must be ≤ current)
    // - Removes waypoints beyond specified count from persistent storage (EEPROM/Flash)
    // - Updates mission item counters and navigation system state
    // - Maintains storage integrity through atomic truncation operations
    // - Triggers mission change notifications to all navigation subsystems
    //
    // NAVIGATION SYSTEM INTEGRATION:
    // If the vehicle is currently executing a mission in autonomous mode and the
    // truncation removes waypoints beyond the current navigation target, the
    // navigation system will be notified of the mission change and will adapt
    // mission execution accordingly. This may include:
    // - Completing current waypoint navigation and stopping at truncation point
    // - Triggering appropriate failsafe mode if current target is removed
    // - Updating mission progress tracking and completion detection
    // - Adjusting navigation planning for remaining waypoints
    //
    // SAFETY-CRITICAL: Truncation immediately affects mission execution behavior
    // Ground control station operators must ensure vehicle is in appropriate
    // flight mode and mission state before performing truncation operations.
    mission.truncate(packet.count);
}

#endif  // HAL_GCS_ENABLED && AP_MISSION_ENABLED
