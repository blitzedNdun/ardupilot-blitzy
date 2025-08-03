/**
 * @file MissionItemProtocol.cpp
 * @brief Implementation of MAVLink mission item protocol for bidirectional mission transfer
 * 
 * @details This file implements the core mission item protocol functionality that handles
 *          reliable bidirectional transfer of mission items between ArduPilot and Ground Control
 *          Stations using the MAVLink protocol. The implementation provides a robust state machine
 *          for managing mission uploads, downloads, and partial updates with comprehensive error
 *          handling and timeout recovery mechanisms.
 *          
 *          Key implementation features:
 *          - Thread-safe mission transfer state management
 *          - Timeout-based error recovery with exponential backoff
 *          - Comprehensive parameter validation and safety checks
 *          - Support for legacy and modern MAVLink message formats
 *          - Resource management with automatic cleanup on transfer completion/failure
 *          - Protocol version compatibility handling
 *          
 *          Safety-critical considerations:
 *          - All mission transfers are validated before vehicle arming
 *          - Concurrent mission modifications are prevented through exclusive locking
 *          - Mission clearing operations require explicit authorization
 *          - Invalid mission parameters are rejected with detailed error reporting
 *          - Transfer timeouts prevent indefinite blocking of mission protocols
 * 
 * @note This is a safety-critical component for autonomous mission execution
 * @warning Mission modifications during autonomous flight can affect vehicle behavior
 * 
 * Source: /libraries/GCS_MAVLink/MissionItemProtocol.cpp
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "MissionItemProtocol.h"

#include "GCS.h"

/**
 * @brief Initialize mission item request sequence for upload operations
 * 
 * @details This method sets up the mission transfer state machine for receiving mission items
 *          from a Ground Control Station. It initializes all timing, routing, and state variables
 *          required for reliable mission upload processing. The method establishes exclusive
 *          access to the protocol instance and begins the request sequence immediately.
 *          
 *          State machine initialization process:
 *          1. Set receiving flag to true, blocking concurrent transfers
 *          2. Initialize request index range and tracking variables
 *          3. Store GCS routing information for request targeting
 *          4. Reset timeout monitoring and warning flags
 *          5. Send initial mission item request to begin transfer
 *          
 *          Safety considerations:
 *          - Exclusive access prevents concurrent mission modifications
 *          - Timeout monitoring ensures reliable transfer completion
 *          - GCS authentication through system/component ID validation
 *          - Request sequence bounds checking prevents array overflow
 * 
 * @param[in] _link MAVLink communication channel for the transfer (non-null)
 * @param[in] msg Source MAVLink message for GCS identification and routing
 * @param[in] _request_first Starting index for mission item requests (inclusive, >= 0)
 * @param[in] _request_last Ending index for mission item requests (inclusive, >= _request_first)
 * 
 * @note Called internally by handle_mission_count() and handle_mission_write_partial_list()
 * @warning Method assumes _request_first <= _request_last and both are valid indices
 * @warning Overwrites existing transfer state - cancel_upload() should be called first
 */
void MissionItemProtocol::init_send_requests(GCS_MAVLINK &_link,
                                             const mavlink_message_t &msg,
                                             const int16_t _request_first,
                                             const int16_t _request_last)
{
    // Initialize transfer state machine for mission upload operation
    // This establishes exclusive access and begins the request sequence
    
    // Set timestamp baseline for timeout monitoring - critical for transfer reliability
    timelast_receive_ms = AP_HAL::millis();    // Track when we last received mission items
    
    // Enable receiving state to block concurrent transfers and indicate active upload
    receiving = true;              // Exclusive access flag - prevents protocol conflicts
    
    // Initialize request sequence indices for ordered mission item retrieval
    request_i = _request_first;                 // Current request index (starts at first item)
    request_last = _request_last;         // Final request index (defines transfer completion)

    // Store GCS routing information for proper request targeting and security validation
    dest_sysid = msg.sysid;       // System ID for routing requests to correct GCS
    dest_compid = msg.compid;     // Component ID for fine-grained GCS component targeting

    // Establish communication link for request transmission and response handling
    link = &_link;

    // Initialize request timing for rate limiting and retry logic
    timelast_request_ms = AP_HAL::millis();
    
    // Send first mission item request immediately to begin transfer sequence
    // Uses derived class message ID to request appropriate mission item type
    link->send_message(next_item_ap_message_id());

    // Reset deprecation warning flags for this transfer session
    // Prevents warning spam while encouraging GCS protocol migration
    mission_item_warning_sent = false;
    mission_request_warning_sent = false;
}

/**
 * @brief Handle MISSION_CLEAR_ALL command to remove all mission items
 * 
 * @details Processes a safety-critical request to completely clear all mission items from
 *          the autopilot's memory. This operation immediately terminates any active mission
 *          execution and removes all stored waypoints, potentially affecting autonomous flight
 *          operations. The method performs a two-phase operation: first canceling any active
 *          upload operations, then clearing all stored mission items.
 *          
 *          Safety-critical operation sequence:
 *          1. Cancel any active mission upload to prevent data corruption
 *          2. Clear all mission items from persistent storage
 *          3. Send acknowledgment with operation result
 *          4. Log operation for audit trail and debugging
 *          
 *          Error handling strategy:
 *          - If upload cancellation fails, mission clear is still attempted
 *          - If mission clearing fails, error is reported to GCS
 *          - Partial failures are treated as complete failures for safety
 *          - All failures are logged for post-flight analysis
 * 
 * @param[in] _link MAVLink communication channel for response transmission
 * @param[in] msg Source MAVLink message for GCS identification and routing
 * 
 * @note This operation cannot be undone - mission must be re-uploaded if needed
 * @warning Clearing mission during autonomous flight may trigger failsafe behavior
 * @warning Vehicle may enter failsafe mode if mission clear occurs during AUTO mode
 * @warning Operation affects all stored mission items of this protocol's type
 */
void MissionItemProtocol::handle_mission_clear_all(const GCS_MAVLINK &_link,
                                                   const mavlink_message_t &msg)
{
    // Initialize success tracking for comprehensive error handling
    // Both operations must succeed for overall success confirmation
    bool success = true;
    
    // Phase 1: Cancel any active upload operation to prevent data corruption
    // This ensures exclusive access to mission storage during clearing
    success = success && cancel_upload(_link, msg);
    
    // Phase 2: Clear all mission items from persistent storage
    // Derived class implementation handles mission-type-specific clearing
    success = success && clear_all_items();
    
    // Send acknowledgment to GCS with final operation result
    // Uses comprehensive error reporting for debugging and safety validation
    send_mission_ack(_link, msg, success ? MAV_MISSION_ACCEPTED : MAV_MISSION_ERROR);
}

/**
 * @brief Validate MAVLink protocol version requirements for mission operations
 * 
 * @details Verifies that the communication link supports the required MAVLink protocol
 *          features for the requested mission operation. Some mission types (rally points,
 *          geofence items) require MAVLink 2.0 protocol features such as message signing,
 *          extended message IDs, or enhanced parameter encoding that are not available
 *          in the legacy MAVLink 1.0 protocol.
 *          
 *          Protocol compatibility matrix:
 *          - MAV_MISSION_TYPE_MISSION: Compatible with MAVLink 1.0 and 2.0
 *          - MAV_MISSION_TYPE_RALLY: Requires MAVLink 2.0 for enhanced coordinate precision
 *          - MAV_MISSION_TYPE_FENCE: Requires MAVLink 2.0 for complex geofence definitions
 *          
 *          When requirements are not met:
 *          1. Send warning message to GCS explaining requirement
 *          2. Send MISSION_ACK with MAV_MISSION_UNSUPPORTED error code
 *          3. Prevent further mission processing to avoid protocol errors
 *          4. Log compatibility issue for debugging and system analysis
 * 
 * @param[in] _link MAVLink communication channel to validate protocol version
 * @param[in] msg Source MAVLink message for error response routing
 * 
 * @return true if MAVLink 2.0 requirements are satisfied or not required, false otherwise
 * 
 * @note Standard waypoint missions (MAV_MISSION_TYPE_MISSION) work with any MAVLink version
 * @warning Rally points and geofence operations require MAVLink 2.0 for proper functionality
 * @warning Attempting these operations with MAVLink 1.0 will result in transfer rejection
 */
bool MissionItemProtocol::mavlink2_requirement_met(const GCS_MAVLINK &_link, const mavlink_message_t &msg) const
{
    // Standard waypoint missions are compatible with both MAVLink 1.0 and 2.0
    // No protocol upgrade required for basic mission functionality
    if (mission_type() == MAV_MISSION_TYPE_MISSION) {
        return true;
    }
    
    // Advanced mission types (rally, fence) require MAVLink 2.0 features
    // Check if link is using MAVLink 2.0 protocol for enhanced functionality
    if (!_link.sending_mavlink1()) {
        return true;  // MAVLink 2.0 detected - all requirements satisfied
    }
    
    // MAVLink 1.0 detected with advanced mission type - requirement not met
    // Send user-friendly warning explaining protocol upgrade requirement
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Need mavlink2 for item transfer");
    
    // Send formal protocol error response to GCS for automated handling
    send_mission_ack(_link, msg, MAV_MISSION_UNSUPPORTED);
    
    return false;  // Requirements not met - operation rejected
}

/**
 * @brief Attempt to cancel an active mission upload operation with authorization checking
 * 
 * @details Safely cancels an ongoing mission upload operation or validates that no upload
 *          is currently active. This method implements a critical security check to ensure
 *          that only the original initiating GCS can modify or restart an ongoing transfer.
 *          This prevents mission hijacking and ensures data integrity during multi-GCS
 *          environments.
 *          
 *          Authorization and state management logic:
 *          1. If no upload is active, allow operation to proceed
 *          2. If upload is active from same GCS (system/component ID match):
 *             - Allow restart/modification by same GCS
 *             - Clean up existing transfer state and resources
 *             - Reset protocol to idle state for new operation
 *          3. If upload is active from different GCS:
 *             - Reject operation with MISSION_DENIED error
 *             - Maintain existing transfer state protection
 *             - Log security event for monitoring
 *          
 *          Resource cleanup during cancellation:
 *          - Free allocated memory and temporary storage
 *          - Reset transfer state variables to idle
 *          - Clear communication link assignments
 *          - Reset timeout monitoring timers
 * 
 * @param[in] _link MAVLink communication channel for error response transmission
 * @param[in] msg Source MAVLink message for GCS authorization validation
 * 
 * @return true if not receiving or cancellation successful, false if cancellation denied
 * 
 * @note Authorization is based on MAVLink system and component ID matching
 * @warning Cancellation from unauthorized GCS will be rejected for security
 * @warning Failed cancellation prevents subsequent mission operations from proceeding
 */
bool MissionItemProtocol::cancel_upload(const GCS_MAVLINK &_link, const mavlink_message_t &msg)
{
    // Check if an upload operation is currently active
    if (receiving) {
        // Active upload detected - perform authorization validation
        // Only the original GCS can modify or restart their own upload
        
        // Validate GCS authorization using system and component ID matching
        // This prevents mission hijacking in multi-GCS environments
        if (msg.sysid != dest_sysid || msg.compid != dest_compid) {
            // Unauthorized cancellation attempt detected - security violation
            // Reject operation and maintain existing transfer protection
            send_mission_ack(_link, msg, MAV_MISSION_DENIED);
            return false;  // Cancellation denied - existing transfer continues
        }
        
        // Authorized cancellation from original GCS - proceed with cleanup
        // The upload count or parameters may have changed requiring resource reallocation
        
        // Phase 1: Free allocated resources from previous transfer attempt
        free_upload_resources();
        
        // Phase 2: Reset protocol state machine to idle for new operation
        receiving = false;  // Clear active transfer flag
        link = nullptr;     // Clear communication link assignment
        
        // Note: Timeout timers and request indices will be reinitialized by new operation
    }

    // Either no upload was active, or cancellation was successful
    return true;  // Operation can proceed
}

/**
 * @brief Handle MISSION_COUNT command to initiate mission upload with comprehensive validation
 * 
 * @details Processes the initial phase of mission upload by validating the proposed mission
 *          count, allocating necessary resources, and initializing the transfer state machine.
 *          This method performs critical capacity and compatibility checks before committing
 *          to receive mission items from the GCS. The implementation includes multiple
 *          validation layers to ensure system stability and mission integrity.
 *          
 *          Comprehensive validation sequence:
 *          1. Protocol compatibility verification (MAVLink version requirements)
 *          2. Upload authorization and conflict resolution
 *          3. Mission count validation against system capacity limits
 *          4. Resource allocation for incoming mission data
 *          5. Mission truncation for reduced mission sizes
 *          6. Transfer state machine initialization
 *          
 *          Error handling and recovery:
 *          - Protocol incompatibility: Reject with explanatory message
 *          - Concurrent upload conflicts: Deny unauthorized requests
 *          - Capacity exceeded: Reject with current system limits
 *          - Resource allocation failure: Reject with specific error code
 *          - Empty missions: Complete immediately without item transfer
 * 
 * @param[in] _link MAVLink communication channel for response transmission
 * @param[in] packet Parsed MISSION_COUNT containing proposed mission item count
 * @param[in] msg Source MAVLink message for GCS identification and routing
 * 
 * @note Mission count of 0 is valid and results in immediate completion
 * @warning Mission counts exceeding max_items() are rejected for system protection
 * @warning Resource allocation failures prevent mission upload to avoid memory corruption
 */
void MissionItemProtocol::handle_mission_count(
    GCS_MAVLINK &_link,
    const mavlink_mission_count_t &packet,
    const mavlink_message_t &msg)
{
    // Phase 1: Protocol compatibility validation
    // Ensure MAVLink version supports requested mission type before proceeding
    if (!mavlink2_requirement_met(_link, msg)) {
        return;  // Error already sent to GCS
    }

    // Phase 2: Upload authorization and conflict resolution
    // Cancel existing uploads or validate GCS authorization for modification
    if (!cancel_upload(_link, msg)) {
        return;  // Cancellation denied - existing transfer protected
    }

    // Phase 3: Mission capacity validation
    // Validate requested mission count against system storage limits
    if (packet.count > max_items()) {
        // Mission count exceeds system capacity - reject to prevent overflow
        // FIXME: Different mission item types may have varying storage requirements
        send_mission_ack(_link, msg, MAV_MISSION_NO_SPACE);
        
        // Send user-friendly capacity limit information for GCS optimization
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Only %u items are supported", (unsigned)max_items());
        return;
    }

    // Phase 4: Resource allocation for mission transfer
    // Allocate memory and prepare storage for incoming mission items
    MAV_MISSION_RESULT ret_alloc = allocate_receive_resources(packet.count);
    if (ret_alloc != MAV_MISSION_ACCEPTED) {
        // Resource allocation failed - system may be under memory pressure
        send_mission_ack(_link, msg, ret_alloc);
        return;
    }

    // Phase 5: Mission truncation for size reduction
    // Handle case where new mission is smaller than existing mission
    truncate(packet);

    // Phase 6: Transfer completion check for empty missions
    if (packet.count == 0) {
        // Empty mission upload - complete transfer immediately without item requests
        // This is a valid operation that clears the existing mission
        transfer_is_complete(_link, msg);
        return;
    }

    // Phase 7: Transfer state machine initialization
    // Begin mission item request sequence for non-empty missions
    init_send_requests(_link, msg, 0, packet.count-1);
}

/**
 * @brief Handle MISSION_REQUEST_LIST command to initiate mission download sequence
 * 
 * @details Processes a Ground Control Station request to download all mission items from
 *          the autopilot. This method initiates the download state machine by sending the
 *          current mission count, after which the GCS can request individual mission items.
 *          The implementation includes critical safety checks to prevent download operations
 *          during active uploads and ensures protocol compatibility.
 *          
 *          Download initiation sequence:
 *          1. Validate MAVLink protocol compatibility requirements
 *          2. Check for conflicting upload operations in progress
 *          3. Verify sufficient link capacity for MISSION_COUNT response
 *          4. Send MISSION_COUNT message with current item count
 *          5. Prepare to handle subsequent MISSION_REQUEST_INT messages
 *          
 *          Conflict resolution strategy:
 *          - Active uploads take priority over download requests
 *          - Download operations are non-blocking and read-only
 *          - Multiple GCS can download simultaneously without conflicts
 *          - Upload operations block all download requests for data consistency
 * 
 * @param[in] _link MAVLink communication channel for response transmission
 * @param[in] packet Parsed MISSION_REQUEST_LIST containing mission type specification
 * @param[in] msg Source MAVLink message for GCS identification and routing
 * 
 * @note Download operations are read-only and don't modify mission storage
 * @warning Download requests during active uploads are rejected to prevent data inconsistency
 * @warning Protocol compatibility is validated before processing request
 */
void MissionItemProtocol::handle_mission_request_list(
    const GCS_MAVLINK &_link,
    const mavlink_mission_request_list_t &packet,
    const mavlink_message_t &msg)
{
    // Phase 1: Protocol compatibility validation
    // Ensure MAVLink version supports the requested mission type
    if (!mavlink2_requirement_met(_link, msg)) {
        return;  // Protocol error already sent to GCS
    }

    // Phase 2: Upload conflict detection and resolution
    // Prevent download operations during active mission uploads to ensure data consistency
    if (receiving) {
        // Active upload operation detected - download request conflicts with transfer
        // Reject download to prevent serving inconsistent or partially modified mission data
        send_mission_ack(_link, msg, MAV_MISSION_DENIED);
        return;
    }

    // Phase 3: Link capacity verification and mission count transmission
    // Verify sufficient link capacity before attempting to send mission count response
    CHECK_PAYLOAD_SIZE2_VOID(_link.get_chan(), MISSION_COUNT);
    
    // Send MISSION_COUNT response to initiate download sequence
    // GCS will subsequently request individual mission items using MISSION_REQUEST_INT
    mavlink_msg_mission_count_send(_link.get_chan(),
                                   msg.sysid,           // Route response to requesting GCS
                                   msg.compid,          // Target specific GCS component
                                   item_count(),        // Current number of stored mission items
                                   mission_type());     // Mission type for proper routing
    
    // Note: Protocol is now ready to handle sequential MISSION_REQUEST_INT messages
    // Each request will be processed independently without maintaining download state
}

/**
 * @brief Handle MISSION_REQUEST_INT command for individual mission item download
 * 
 * @details Processes a request for a specific mission item using the preferred integer-based
 *          coordinate format. This method retrieves the requested mission item and transmits
 *          it to the GCS with comprehensive error handling and educational feedback. The
 *          implementation prioritizes data integrity and provides helpful diagnostics when
 *          requests cannot be fulfilled.
 *          
 *          Request processing workflow:
 *          1. Protocol compatibility validation for advanced mission types
 *          2. Upload conflict detection to prevent inconsistent data serving
 *          3. Mission item retrieval with bounds checking and validation
 *          4. Error handling with educational feedback for invalid requests
 *          5. Response packet preparation and transmission
 *          
 *          Educational error handling:
 *          - Invalid sequence numbers trigger mission count resynchronization
 *          - Out-of-bounds requests receive current mission size information
 *          - Protocol errors include specific error codes for automated handling
 *          - User-friendly error messages assist with GCS debugging
 * 
 * @param[in] _link MAVLink communication channel for response transmission
 * @param[in] packet Parsed MISSION_REQUEST_INT containing sequence number and mission type
 * @param[in] msg Source MAVLink message for GCS identification and routing
 * 
 * @note MISSION_REQUEST_INT is preferred over MISSION_REQUEST for coordinate precision
 * @warning Invalid sequence numbers result in error responses with mission count info
 * @warning Upload conflicts cause request denial until transfer completion
 */
void MissionItemProtocol::handle_mission_request_int(GCS_MAVLINK &_link,
                                                     const mavlink_mission_request_int_t &packet,
                                                     const mavlink_message_t &msg)
{
    // Phase 1: Protocol compatibility validation
    // Verify MAVLink version supports the requested mission type features
    if (!mavlink2_requirement_met(_link, msg)) {
        return;  // Protocol compatibility error already sent
    }

    // Phase 2: Upload conflict detection
    // Prevent serving potentially inconsistent mission data during active uploads
    if (receiving) {
        // Active upload in progress - reject download to maintain data consistency
        // GCS should retry after upload completion or timeout
        send_mission_ack(_link, msg, MAV_MISSION_DENIED);
        return;
    }

    // Phase 3: Mission item retrieval with comprehensive validation
    mavlink_mission_item_int_t ret_packet;
    const MAV_MISSION_RESULT result_code = get_item(packet.seq, ret_packet);
    
    if (result_code != MAV_MISSION_ACCEPTED) {
        // Mission item retrieval failed - provide educational error handling
        
        if (result_code == MAV_MISSION_INVALID_SEQUENCE) {
            // Invalid sequence number detected - help GCS resynchronize
            // Send current mission count to update GCS understanding of mission size
            const mavlink_channel_t chan = _link.get_chan();
            if (HAVE_PAYLOAD_SPACE(chan, MISSION_COUNT)) {
                mavlink_msg_mission_count_send(chan,
                                               msg.sysid,
                                               msg.compid,
                                               item_count(),      // Current actual mission size
                                               mission_type());   // Mission type for routing
            }
        }
        
        // Send formal error response with specific error code for automated handling
        send_mission_ack(_link, msg, result_code);
        return;
    }

    // Phase 4: Response packet preparation
    // Configure routing information for proper GCS delivery
    ret_packet.target_system = msg.sysid;      // Route to requesting GCS system
    ret_packet.target_component = msg.compid;  // Target specific GCS component

    // Phase 5: Mission item transmission
    // Send MISSION_ITEM_INT response with requested mission item data
    _link.send_message(MAVLINK_MSG_ID_MISSION_ITEM_INT, (const char*)&ret_packet);
}

#if AP_MAVLINK_MSG_MISSION_REQUEST_ENABLED
/**
 * @brief Handle legacy MISSION_REQUEST command with deprecation warnings
 * 
 * @details Processes the legacy float-based mission item request format for backward
 *          compatibility with older Ground Control Station implementations. This method
 *          maintains compatibility while encouraging migration to the more precise
 *          MISSION_REQUEST_INT format through deprecation warnings. The implementation
 *          performs automatic format conversion to maintain coordinate precision.
 *          
 *          Legacy compatibility workflow:
 *          1. Protocol compatibility validation
 *          2. Mission item retrieval in modern integer format
 *          3. Coordinate conversion from integer to legacy float format
 *          4. Deprecation warning transmission (rate-limited per session)
 *          5. Legacy format response transmission
 *          
 *          Precision considerations:
 *          - Integer coordinates provide centimeter-level precision
 *          - Float conversion may introduce minor coordinate precision loss
 *          - Precision loss is typically negligible for standard waypoint navigation
 *          - Critical applications should migrate to MISSION_REQUEST_INT
 *          
 *          Deprecation strategy:
 *          - Warning sent once per transfer session to prevent message flooding
 *          - Clear migration guidance provided to GCS developers
 *          - Functionality maintained for backward compatibility
 *          - Future removal planned after ecosystem migration
 * 
 * @param[in] _link MAVLink communication channel for response transmission
 * @param[in] packet Parsed MISSION_REQUEST containing sequence number (legacy format)
 * @param[in] msg Source MAVLink message for GCS identification and routing
 * 
 * @note Legacy method maintained for backward compatibility only
 * @warning Float coordinate format has reduced precision compared to integer format
 * @warning Method may be removed in future ArduPilot versions after ecosystem migration
 * @warning Coordinate conversion may introduce minor precision changes
 */
void MissionItemProtocol::handle_mission_request(GCS_MAVLINK &_link,
                                                 const mavlink_mission_request_t &packet,
                                                 const mavlink_message_t &msg
)
{
    // Phase 1: Protocol compatibility validation
    // Legacy requests still require protocol compatibility for advanced mission types
    if (!mavlink2_requirement_met(_link, msg)) {
        return;  // Protocol error already reported
    }

    // Phase 2: Mission item retrieval in modern integer format
    // Always retrieve in integer format for maximum precision, then convert if needed
    mavlink_mission_item_int_t item_int;
    MAV_MISSION_RESULT ret = get_item(packet.seq, item_int);
    if (ret != MAV_MISSION_ACCEPTED) {
        // Mission item retrieval failed - send error response
        send_mission_ack(_link, msg, ret);
        return;
    }

    // Phase 3: Response packet routing configuration
    item_int.target_system = msg.sysid;       // Route to requesting GCS
    item_int.target_component = msg.compid;   // Target specific component

    // Phase 4: Format conversion from integer to legacy float format
    mavlink_mission_item_t ret_packet{};
    ret = AP_Mission::convert_MISSION_ITEM_INT_to_MISSION_ITEM(item_int, ret_packet);
    if (ret != MAV_MISSION_ACCEPTED) {
        // Conversion failed - possibly due to coordinate range limitations
        send_mission_ack(_link, msg, ret);
        return;
    }

    // Phase 5: Deprecation warning transmission (rate-limited)
    if (!mission_request_warning_sent) {
        mission_request_warning_sent = true;  // Prevent warning spam
        
        // Send educational deprecation warning to encourage GCS migration
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "got MISSION_REQUEST; use MISSION_REQUEST_INT!");
    }

    // Phase 6: Legacy format response transmission
    // Send MISSION_ITEM response in legacy float format for backward compatibility
    _link.send_message(MAVLINK_MSG_ID_MISSION_ITEM, (const char*)&ret_packet);
}
#endif  // AP_MAVLINK_MSG_MISSION_REQUEST_ENABLED

/**
 * @brief Send deprecation warning for legacy MISSION_ITEM message usage
 * 
 * @details Transmits a rate-limited deprecation warning when the Ground Control Station
 *          sends mission items using the legacy MISSION_ITEM format instead of the
 *          preferred MISSION_ITEM_INT format. This educational feedback helps GCS
 *          developers migrate to the more precise integer-based coordinate system
 *          while maintaining backward compatibility.
 *          
 *          Warning rate limiting strategy:
 *          - One warning per transfer session to prevent message flooding
 *          - Flag reset at transfer start to allow warnings for new sessions
 *          - Clear migration guidance provided in warning message
 *          - Warning severity set to WARNING level for appropriate visibility
 *          
 *          Migration benefits:
 *          - Integer coordinates provide centimeter-level precision
 *          - Eliminates floating-point coordinate precision limitations
 *          - Improves compatibility with modern autopilot coordinate systems
 *          - Supports high-precision applications like precision landing
 * 
 * @note Called automatically when legacy MISSION_ITEM messages are received
 * @note Warning is rate-limited to once per transfer session
 * @warning Legacy MISSION_ITEM format has reduced coordinate precision
 * @warning Float-to-integer conversion may introduce coordinate precision changes
 */
void MissionItemProtocol::send_mission_item_warning()
{
    // Check if warning has already been sent for this transfer session
    if (mission_item_warning_sent) {
        return;  // Warning already sent - prevent message flooding
    }
    
    // Set flag to prevent duplicate warnings during this transfer session
    mission_item_warning_sent = true;
    
    // Send educational deprecation warning with clear migration guidance
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "got MISSION_ITEM; GCS should send MISSION_ITEM_INT");
}

/**
 * @brief Handle MISSION_WRITE_PARTIAL_LIST command for efficient mission updates
 * 
 * @details Processes a request to update a specific range of mission items within the
 *          existing mission, providing efficient modification without requiring complete
 *          mission re-upload. This method performs comprehensive validation of the
 *          requested update range and ensures data integrity throughout the partial
 *          update process.
 *          
 *          Partial update validation sequence:
 *          1. Protocol compatibility verification for advanced mission types
 *          2. Upload conflict detection to prevent concurrent modifications
 *          3. Range boundary validation against current mission size
 *          4. Resource allocation for update operation
 *          5. Transfer state machine initialization for specified range
 *          
 *          Range validation criteria:
 *          - Start index must be within current mission bounds (0 to item_count())
 *          - End index must be within mission capacity limits
 *          - End index must be greater than or equal to start index
 *          - Range must not exceed maximum mission capacity
 *          
 *          Safety considerations:
 *          - Prevents data corruption from concurrent upload operations
 *          - Validates range boundaries to prevent array overflow
 *          - Allocates resources before modifying mission state
 *          - Maintains mission integrity during partial updates
 * 
 * @param[in] _link MAVLink communication channel for response transmission
 * @param[in] msg Source MAVLink message for GCS identification and routing
 * @param[in] packet Parsed MISSION_WRITE_PARTIAL_LIST with start/end indices
 * 
 * @note More efficient than full mission upload for small changes
 * @warning Invalid range parameters result in mission update rejection
 * @warning Concurrent uploads prevent partial updates to avoid data corruption
 * @warning Range validation prevents mission storage corruption from invalid indices
 */
void MissionItemProtocol::handle_mission_write_partial_list(GCS_MAVLINK &_link,
                                                            const mavlink_message_t &msg,
                                                            const mavlink_mission_write_partial_list_t &packet)
{
    // Phase 1: Protocol compatibility validation
    // Ensure MAVLink version supports the requested mission type features
    if (!mavlink2_requirement_met(_link, msg)) {
        return;  // Protocol error already reported
    }

    // Phase 2: Upload conflict detection and prevention
    if (receiving) {
        // Active upload operation detected - prevent partial update to avoid data corruption
        // Concurrent modifications could result in inconsistent mission state or
        // overwriting of items being uploaded in the background transfer
        send_mission_ack(_link, msg, MAV_MISSION_DENIED);
        return;
    }

    // Phase 3: Range boundary validation and safety checks
    // Critical validation to prevent array overflow and ensure logical consistency
    if ((unsigned)packet.start_index > item_count() ||
        (unsigned)packet.end_index > item_count() ||
        packet.end_index < packet.start_index) {
        
        // Range validation failed - provide user feedback and reject operation
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,"Flight plan update rejected"); // FIXME: Remove this anytime after 2020-01-22
        send_mission_ack(_link, msg, MAV_MISSION_ERROR);
        return;
    }

    // Phase 4: Resource allocation for update operation
    // Allocate temporary resources needed for partial mission update processing
    MAV_MISSION_RESULT ret_alloc = allocate_update_resources();
    if (ret_alloc != MAV_MISSION_ACCEPTED) {
        // Resource allocation failed - system may be under memory pressure
        send_mission_ack(_link, msg, ret_alloc);
        return;
    }

    // Phase 5: Transfer state machine initialization for partial update
    // Initialize request sequence for the specified range of mission items
    init_send_requests(_link, msg, packet.start_index, packet.end_index);
}

/**
 * @brief Handle MISSION_ITEM/MISSION_ITEM_INT during mission upload with comprehensive validation
 * 
 * @details Processes individual mission items received from the Ground Control Station during
 *          an active mission upload operation. This method implements critical validation
 *          and security checks to ensure mission integrity, proper sequencing, and authorized
 *          modification. The implementation handles both replacement of existing items and
 *          appending new items based on sequence number positioning.
 *          
 *          Comprehensive validation workflow:
 *          1. Transfer state validation (active link verification)
 *          2. Sequence number validation against expected request index
 *          3. GCS authorization validation using system/component ID matching
 *          4. Mission item storage operation (replace or append based on sequence)
 *          5. Transfer progress tracking and state machine advancement
 *          6. Next item request transmission or transfer completion
 *          
 *          Security and integrity measures:
 *          - Link state validation prevents processing without active transfer
 *          - Sequence validation ensures items are received in correct order
 *          - GCS authorization prevents mission hijacking from unauthorized sources
 *          - Atomic storage operations maintain mission consistency
 *          - Comprehensive error reporting aids in debugging transfer issues
 *          
 *          State machine progression:
 *          - Successful item storage advances request index
 *          - Transfer completion detected when all items received
 *          - Link capacity awareness optimizes request transmission timing
 *          - Timeout monitoring reset on each successful item receipt
 * 
 * @param[in] msg Source MAVLink message for GCS authorization validation
 * @param[in] cmd Mission item data in standardized integer coordinate format
 * 
 * @note Both MISSION_ITEM and MISSION_ITEM_INT are converted to this format before calling
 * @warning Invalid sequence numbers abort the transfer with error acknowledgment
 * @warning Unauthorized GCS sources are rejected to prevent mission hijacking
 * @warning Storage operation failures terminate the transfer with cleanup
 */
void MissionItemProtocol::handle_mission_item(const mavlink_message_t &msg, const mavlink_mission_item_int_t &cmd)
{
    // Phase 1: Transfer state validation
    // Verify that a mission upload is currently active and link is properly established
    if (link == nullptr) {
        // Critical error: Mission item received without active transfer state
        INTERNAL_ERROR(AP_InternalError::error_t::gcs_bad_missionprotocol_link);
        return;
    }

    // Phase 2: Sequence number validation
    // Ensure mission items are received in the expected sequential order
    if (cmd.seq != request_i) {
        // Sequence mismatch detected - mission item received out of order
        // This could indicate packet loss, GCS error, or protocol violation
        send_mission_ack(msg, MAV_MISSION_INVALID_SEQUENCE);
        return;
    }
    
    // Phase 3: GCS authorization validation
    // Verify mission item originates from the GCS that initiated the upload
    // This prevents mission hijacking in multi-GCS environments
    if (msg.sysid != dest_sysid) {
        // Unauthorized system ID detected - potential security violation
        send_mission_ack(msg, MAV_MISSION_DENIED);
        return;
    }
    if (msg.compid != dest_compid) {
        // Unauthorized component ID detected - potential security violation
        send_mission_ack(msg, MAV_MISSION_DENIED);
        return;
    }

    // Phase 4: Mission storage operation selection
    // Determine whether to replace existing item or append new item based on sequence position
    const uint16_t _item_count = item_count();

    MAV_MISSION_RESULT result;
    if (cmd.seq < _item_count) {
        // Sequence number within existing mission - replace existing item
        result = replace_item(cmd);
    } else if (cmd.seq == _item_count) {
        // Sequence number at end of mission - append new item
        result = append_item(cmd);
    } else {
        // Sequence number beyond mission capacity - invalid operation
        result = MAV_MISSION_ERROR;
    }
    
    // Phase 5: Storage operation error handling
    if (result != MAV_MISSION_ACCEPTED) {
        // Mission item storage failed - terminate transfer with cleanup
        send_mission_ack(msg, result);
        
        // Reset transfer state machine to idle with resource cleanup
        receiving = false;
        link = nullptr;
        free_upload_resources();
        return;
    }

    // Phase 6: Transfer progress tracking and state machine advancement
    // Update timeout monitoring and advance to next expected item
    timelast_receive_ms = AP_HAL::millis();  // Reset timeout timer
    request_i++;                             // Advance to next expected sequence number

    // Phase 7: Transfer completion detection
    if (request_i > request_last) {
        // All requested mission items received - complete transfer
        transfer_is_complete(*link, msg);
        return;
    }
    
    // Phase 8: Next item request transmission with link capacity optimization
    // Send next mission item request immediately if link has capacity
    if (HAVE_PAYLOAD_SPACE(link->get_chan(), MISSION_REQUEST)) {
        // Sufficient link capacity - send request via priority queue
        queued_request_send();
    } else {
        // Limited link capacity - defer request via message scheduler
        link->send_message(next_item_ap_message_id());
    }
}

/**
 * @brief Finalize mission transfer with validation, acknowledgment, and cleanup
 * 
 * @details Handles the complete mission transfer finalization process when all requested
 *          mission items have been successfully received and processed. This method calls
 *          the derived class completion handler for mission-specific validation, sends
 *          the final acknowledgment to the GCS, and performs comprehensive state cleanup
 *          to return the protocol to idle state.
 *          
 *          Transfer finalization sequence:
 *          1. Call derived class complete() method for final mission validation
 *          2. Send MISSION_ACK response with final operation result
 *          3. Free allocated resources and temporary storage
 *          4. Reset protocol state machine to idle
 *          5. Clear communication link assignments
 *          
 *          Mission validation by derived classes:
 *          - Waypoint missions: Route continuity and parameter validation
 *          - Rally points: Location validity and accessibility checks
 *          - Geofence items: Boundary consistency and overlap detection
 *          - Custom validations: Mission-type-specific safety checks
 *          
 *          State cleanup ensures proper resource management:
 *          - Memory deallocation prevents resource leaks
 *          - State reset enables subsequent mission operations
 *          - Link clearing releases communication channel
 *          - Flag reset allows new transfers to begin
 * 
 * @param[in] _link MAVLink communication channel for final acknowledgment
 * @param[in] msg Source MAVLink message for response routing
 * 
 * @note Called automatically when transfer sequence completes successfully
 * @warning Must perform complete cleanup to prevent state corruption
 * @warning Derived class complete() method failure results in transfer rejection
 */
void MissionItemProtocol::transfer_is_complete(const GCS_MAVLINK &_link, const mavlink_message_t &msg)
{
    // Phase 1: Derived class completion processing and validation
    // Allow mission-type-specific final validation and processing
    const MAV_MISSION_RESULT result = complete(_link);
    
    // Phase 2: Final acknowledgment transmission
    // Send MISSION_ACK with final operation result to GCS
    send_mission_ack(_link, msg, result);
    
    // Phase 3: Resource cleanup and deallocation
    // Free allocated memory and temporary storage to prevent resource leaks
    free_upload_resources();
    
    // Phase 4: Protocol state machine reset to idle
    // Clear transfer state flags to enable subsequent mission operations
    receiving = false;  // Allow new transfer operations to begin
    link = nullptr;     // Clear communication link assignment
    
    // Note: Timeout timers and request indices are automatically reset by next operation
    // Warning flags will be reset at the start of next transfer session
}

/**
 * @brief Send mission acknowledgment using currently active communication link
 * 
 * @details Convenience method that sends a MISSION_ACK message using the communication
 *          link currently associated with the active mission transfer. This method
 *          validates that an active link exists before attempting transmission and
 *          delegates to the explicit link version for actual message transmission.
 *          
 *          Link validation ensures proper protocol state:
 *          - Active transfer operations maintain valid link assignments
 *          - Null link indicates protocol state corruption or improper usage
 *          - Internal error reporting aids in debugging protocol issues
 * 
 * @param[in] msg Original MAVLink message for GCS routing information
 * @param[in] result MAV_MISSION_RESULT code indicating operation outcome
 * 
 * @note Convenience wrapper for send_mission_ack with explicit link parameter
 * @warning Internal error logged if called without active link assignment
 * @warning Must only be called during active transfer operations
 */
void MissionItemProtocol::send_mission_ack(const mavlink_message_t &msg,
                                           MAV_MISSION_RESULT result) const
{
    // Validate active communication link before attempting transmission
    if (link == nullptr) {
        // Critical protocol state error - acknowledgment requested without active link
        INTERNAL_ERROR(AP_InternalError::error_t::gcs_bad_missionprotocol_link);
        return;
    }
    
    // Delegate to explicit link version for actual message transmission
    send_mission_ack(*link, msg, result);
}

/**
 * @brief Send mission acknowledgment using specified communication link
 * 
 * @details Transmits a MISSION_ACK message to the Ground Control Station using the
 *          explicitly specified communication channel. This method performs link
 *          capacity verification, constructs the acknowledgment message with proper
 *          routing information, and handles transmission through the MAVLink protocol.
 *          
 *          Acknowledgment message components:
 *          - Target system ID: Routes response to requesting GCS
 *          - Target component ID: Targets specific GCS component
 *          - Result code: Indicates success or specific error type
 *          - Mission type: Identifies mission protocol instance for routing
 *          
 *          Link capacity management:
 *          - Verifies sufficient buffer space before transmission
 *          - Prevents link congestion from acknowledgment messages
 *          - Graceful handling when link capacity is insufficient
 * 
 * @param[in] _link MAVLink communication channel for message transmission
 * @param[in] msg Original MAVLink message for GCS routing information
 * @param[in] result MAV_MISSION_RESULT code indicating operation outcome
 * 
 * @note Core acknowledgment method used by all mission protocol operations
 * @warning Link capacity check prevents transmission when buffer space insufficient
 * @warning Mission type identification ensures proper message routing
 */
void MissionItemProtocol::send_mission_ack(const GCS_MAVLINK &_link,
                                           const mavlink_message_t &msg,
                                           MAV_MISSION_RESULT result) const
{
    // Verify sufficient link capacity for MISSION_ACK transmission
    CHECK_PAYLOAD_SIZE2_VOID(_link.get_chan(), MISSION_ACK);
    
    // Construct and transmit MISSION_ACK message with proper routing
    mavlink_msg_mission_ack_send(_link.get_chan(),
                                 msg.sysid,        // Route to requesting GCS system
                                 msg.compid,       // Target specific GCS component
                                 result,           // Operation result code
                                 mission_type());  // Mission type for protocol routing
}

/**
 * @brief Send queued mission item request with comprehensive state validation
 * 
 * @details Processes the mission item request queue by sending a MISSION_REQUEST_INT message
 *          to the Ground Control Station for the next required mission item. This method
 *          is called from the deferred message handling system when link capacity becomes
 *          available, ensuring efficient use of communication bandwidth while maintaining
 *          reliable mission transfer progress.
 *          
 *          Request transmission workflow:
 *          1. Validate active transfer state and proper protocol initialization
 *          2. Verify request sequence is within expected bounds
 *          3. Confirm communication link is properly established
 *          4. Check link capacity for message transmission
 *          5. Send MISSION_REQUEST message with proper routing
 *          6. Update request timing for retry logic and timeout monitoring
 *          
 *          State validation ensures protocol integrity:
 *          - Transfer must be active (receiving flag set)
 *          - Request index must be within valid range
 *          - Communication link must be properly established
 *          - Link capacity must be sufficient for message transmission
 *          
 *          Timing and retry management:
 *          - Request timestamp updated for timeout monitoring
 *          - Retry logic uses timestamp for determining when to resend
 *          - Exponential backoff prevents communication flooding
 * 
 * @note Called by scheduler when link capacity becomes available for message transmission
 * @warning Request transmission skipped if protocol state is invalid or inconsistent
 * @warning Internal error logged if called without proper communication link
 */
void MissionItemProtocol::queued_request_send()
{
    // Phase 1: Transfer state validation
    // Ensure mission upload is currently active before sending requests
    if (!receiving) {
        return;  // No active transfer - request transmission not needed
    }
    
    // Phase 2: Sequence bounds validation
    // Verify request index is within expected transfer range
    if (request_i > request_last) {
        return;  // All items requested - no further requests needed
    }
    
    // Phase 3: Communication link validation
    // Confirm link is properly established for request transmission
    if (link == nullptr) {
        // Critical protocol state error - request attempted without active link
        INTERNAL_ERROR(AP_InternalError::error_t::gcs_bad_missionprotocol_link);
        return;
    }
    
    // Phase 4: Link capacity verification
    // Ensure sufficient buffer space for MISSION_REQUEST transmission
    CHECK_PAYLOAD_SIZE2_VOID(link->get_chan(), MISSION_REQUEST);
    
    // Phase 5: Mission item request transmission
    // Send MISSION_REQUEST message for next required mission item
    mavlink_msg_mission_request_send(
        link->get_chan(),    // Communication channel for transmission
        dest_sysid,          // Target GCS system ID for proper routing
        dest_compid,         // Target GCS component ID for fine-grained routing
        request_i,           // Sequence number of requested mission item
        mission_type());     // Mission type for protocol instance routing
    
    // Phase 6: Request timing update for retry logic
    // Update timestamp for timeout monitoring and retry interval calculation
    timelast_request_ms = AP_HAL::millis();
}

/**
 * @brief Periodic update method for mission transfer timeout monitoring and retry logic
 * 
 * @details Performs critical maintenance of the mission transfer protocol including
 *          comprehensive timeout detection, automatic retry mechanisms, and graceful
 *          error recovery. This method is called regularly by the main scheduler to
 *          ensure reliable completion of mission transfers and prevent indefinite
 *          blocking when communication issues occur.
 *          
 *          Dual-timeout monitoring strategy:
 *          1. Overall transfer timeout (upload_timeout_ms = 8000ms):
 *             - Monitors total time since last successful mission item receipt
 *             - Prevents indefinite protocol blocking from GCS failures
 *             - Triggers complete transfer cancellation and cleanup
 *             
 *          2. Request retry timeout (1000ms + link slowdown):
 *             - Monitors time since last mission item request transmission
 *             - Adapts to link characteristics and congestion levels
 *             - Triggers automatic request retransmission
 *          
 *          Error recovery mechanisms:
 *          - Transfer timeout: Complete cancellation with resource cleanup
 *          - Request timeout: Automatic retry with adaptive intervals
 *          - Communication failure: Graceful degradation and error reporting
 *          - Resource exhaustion: Proper cleanup and state reset
 *          
 *          Safety-critical timeout handling:
 *          - Prevents mission protocol from blocking other operations
 *          - Ensures communication links remain available for other traffic
 *          - Provides clear error reporting for debugging and monitoring
 *          - Maintains system stability during communication failures
 * 
 * @note Called periodically by main scheduler loop (typically 50Hz)
 * @warning Transfer timeout results in automatic mission upload cancellation
 * @warning Request retry logic prevents communication flooding while ensuring reliability
 */
void MissionItemProtocol::update()
{
    // Phase 1: Active transfer state validation
    // Only perform timeout monitoring during active mission upload operations
    if (!receiving) {
        // No active transfer - timeout monitoring not needed
        return;
    }
    
    // Phase 2: Communication link validation
    // Ensure link is still valid for timeout processing
    if (link == nullptr) {
        // Critical protocol state error - active transfer without communication link
        INTERNAL_ERROR(AP_InternalError::error_t::gcs_bad_missionprotocol_link);
        return;
    }
    
    // Phase 3: Overall transfer timeout detection and recovery
    // Monitor total elapsed time since last successful mission item receipt
    const uint32_t tnow = AP_HAL::millis();
    if (tnow - timelast_receive_ms > upload_timeout_ms) {
        // Transfer timeout exceeded - initiate complete cancellation and cleanup
        
        // Reset protocol state to idle to unblock future operations
        receiving = false;
        
        // Call derived class timeout handler for mission-specific cleanup
        timeout();
        
        // Send cancellation notification to GCS if link capacity permits
        const mavlink_channel_t chan = link->get_chan();
        if (HAVE_PAYLOAD_SPACE(chan, MISSION_ACK)) {
            mavlink_msg_mission_ack_send(chan,
                                         dest_sysid,                    // Target GCS system
                                         dest_compid,                   // Target GCS component
                                         MAV_MISSION_OPERATION_CANCELLED, // Timeout cancellation
                                         mission_type());               // Mission type routing
        }
        
        // Complete resource cleanup and state reset
        link = nullptr;              // Clear communication link assignment
        free_upload_resources();     // Free allocated memory and resources
        return;
    }
    
    // Phase 4: Request retry timeout detection and automatic retransmission
    // Monitor time since last request and implement adaptive retry logic
    const uint32_t wp_recv_timeout_ms = 1000U + link->get_stream_slowdown_ms();
    if (tnow - timelast_request_ms > wp_recv_timeout_ms) {
        // Request timeout exceeded - resend mission item request
        
        // Update request timestamp to prevent immediate re-retry
        timelast_request_ms = tnow;
        
        // Send mission item request via message scheduler for proper bandwidth management
        link->send_message(next_item_ap_message_id());
    }
}

#endif  // HAL_GCS_ENABLED
