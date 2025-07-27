#pragma once

#include "GCS_MAVLink.h"

#include "ap_message.h"

#include <stdint.h>

/**
 * @brief Abstract base class for bidirectional mission item transfer between ArduPilot and Ground Control Stations
 * 
 * @details The MissionItemProtocol class provides a robust framework for handling mission item transfers
 *          using the MAVLink protocol. This abstract base class defines the interface for transferring
 *          different types of mission items including waypoints, rally points, and geofence items.
 *          
 *          Key architectural principles:
 *          - One static instance per mission item type (e.g., MissionItemProtocol_Rally for rally points)
 *          - Shared across all GCS backends for consistent behavior
 *          - Mutex-based access control prevents concurrent transfers
 *          - State machine implementation ensures reliable transfer completion
 *          
 *          The protocol supports both upload (GCS to ArduPilot) and download (ArduPilot to GCS) operations
 *          with comprehensive error handling, timeout management, and data validation. During active
 *          transfers, the protocol maintains exclusive access to prevent data corruption.
 *          
 *          Transfer Process:
 *          1. Mission count negotiation and resource allocation
 *          2. Sequential item request/response with validation
 *          3. Completion confirmation and resource cleanup
 *          4. Error recovery and timeout handling
 * 
 * @note This is a safety-critical component for autonomous mission execution
 * @warning Derived classes must implement all pure virtual methods for proper operation
 * @warning Mission transfers should be validated before vehicle arming
 * 
 * Source: /libraries/GCS_MAVLink/MissionItemProtocol.h
 */
class MissionItemProtocol
{
public:

    /**
     * @brief Handle MISSION_REQUEST_LIST MAVLink command to initiate mission download
     * 
     * @details Processes a request from the Ground Control Station to download all mission items
     *          from the autopilot. This initiates a download sequence by sending the mission count
     *          and preparing to serve individual mission items upon request. The method validates
     *          the request parameters and sets up the transfer state machine.
     *          
     *          Protocol sequence:
     *          1. Validate GCS system/component ID
     *          2. Send MISSION_COUNT message with total item count
     *          3. Prepare to handle sequential MISSION_REQUEST messages
     *          4. Set up timeout monitoring for transfer completion
     * 
     * @param[in] link Reference to the MAVLink communication channel
     * @param[in] packet Parsed MISSION_REQUEST_LIST packet containing mission type
     * @param[in] msg Raw MAVLink message for response routing
     * 
     * @note Method name follows MAVLink packet naming convention
     * @warning Only one download operation can be active per mission type
     * @warning Download will be rejected if an upload is currently in progress
     */
    void handle_mission_request_list(const class GCS_MAVLINK &link,
                                     const mavlink_mission_request_list_t &packet,
                                     const mavlink_message_t &msg);
    /**
     * @brief Handle MISSION_REQUEST_INT MAVLink command for individual mission item download
     * 
     * @details Processes a request for a specific mission item using integer-based coordinates.
     *          This is the preferred method for mission item requests as it maintains full
     *          precision for waypoint coordinates. The method retrieves the requested item
     *          and sends it via MISSION_ITEM_INT message.
     *          
     *          Request validation includes:
     *          - Sequence number bounds checking
     *          - Mission type verification
     *          - Active transfer state validation
     *          - Timeout monitoring reset
     * 
     * @param[in] link Reference to the MAVLink communication channel for response
     * @param[in] packet Parsed MISSION_REQUEST_INT packet with sequence number
     * @param[in] msg Raw MAVLink message for system/component ID routing
     * 
     * @note Preferred over MISSION_REQUEST due to integer coordinate precision
     * @warning Invalid sequence numbers will terminate the transfer with error
     */
    void handle_mission_request_int(GCS_MAVLINK &link,
                                    const mavlink_mission_request_int_t &packet,
                                    const mavlink_message_t &msg);
    /**
     * @brief Handle legacy MISSION_REQUEST MAVLink command for mission item download
     * 
     * @details Processes a request for a specific mission item using float-based coordinates.
     *          This is the legacy method for mission item requests that has precision limitations
     *          compared to MISSION_REQUEST_INT. The method will issue a deprecation warning
     *          and convert the request to integer format internally.
     *          
     *          Deprecation handling:
     *          - Issues warning message on first use per transfer
     *          - Converts float coordinates to integer format
     *          - Maintains backward compatibility with older GCS
     *          - Encourages migration to MISSION_REQUEST_INT
     * 
     * @param[in] link Reference to the MAVLink communication channel for response
     * @param[in] packet Parsed MISSION_REQUEST packet with sequence number
     * @param[in] msg Raw MAVLink message for system/component ID routing
     * 
     * @note Legacy method - MISSION_REQUEST_INT is preferred for new implementations
     * @warning Float coordinate precision may cause waypoint accuracy issues
     * @warning Deprecated - may be removed in future ArduPilot versions
     */
    void handle_mission_request(GCS_MAVLINK &link,
                                const mavlink_mission_request_t &packet,
                                const mavlink_message_t &msg);

    /**
     * @brief Handle MISSION_COUNT MAVLink command to initiate mission upload from GCS
     * 
     * @details Processes the initial message in a mission upload sequence, indicating how many
     *          mission items the Ground Control Station intends to send. This method allocates
     *          necessary resources, validates the item count against system limits, and prepares
     *          the protocol state machine for receiving mission items.
     *          
     *          Upload preparation includes:
     *          - Mission item count validation against max_items() limit
     *          - Resource allocation for incoming mission data
     *          - Transfer state initialization and mutex acquisition
     *          - Timeout timer setup for reliable transfer completion
     *          
     *          After successful processing, the protocol will begin requesting mission items
     *          sequentially from the GCS using MISSION_REQUEST_INT messages.
     * 
     * @param[in] link Reference to the MAVLink communication channel
     * @param[in] packet Parsed MISSION_COUNT packet containing total item count
     * @param[in] msg Raw MAVLink message for response routing and validation
     * 
     * @note This initiates the upload state machine - no other uploads can start until completion
     * @warning Mission count exceeding max_items() will be rejected with MISSION_INVALID
     * @warning Concurrent uploads for the same mission type are blocked during transfer
     */
    void handle_mission_count(class GCS_MAVLINK &link,
                              const mavlink_mission_count_t &packet,
                              const mavlink_message_t &msg);
    /**
     * @brief Handle MISSION_WRITE_PARTIAL_LIST MAVLink command for partial mission updates
     * 
     * @details Processes a request to update a subset of mission items within an existing mission.
     *          This allows efficient mission modifications without requiring a complete mission
     *          re-upload. The method validates the requested range and prepares to receive only
     *          the specified mission items from the GCS.
     *          
     *          Partial update validation:
     *          - Start index must be within current mission bounds
     *          - End index must not exceed maximum mission capacity
     *          - Range must be logically valid (start <= end)
     *          - Existing mission structure preserved outside update range
     *          
     *          This operation is particularly useful for mission refinement during flight
     *          operations or when only specific waypoints need modification.
     * 
     * @param[in] link Reference to the MAVLink communication channel for response
     * @param[in] msg Raw MAVLink message for system/component ID routing
     * @param[in] packet Parsed MISSION_WRITE_PARTIAL_LIST with start/end indices
     * 
     * @note More efficient than full mission upload for small changes
     * @warning Invalid range parameters will result in mission upload rejection
     * @warning Partial updates should be validated before critical flight phases
     */
    void handle_mission_write_partial_list(GCS_MAVLINK &link,
                                           const mavlink_message_t &msg,
                                           const mavlink_mission_write_partial_list_t &packet);

    /**
     * @brief Handle MISSION_ITEM or MISSION_ITEM_INT MAVLink packets during mission upload
     * 
     * @details Processes individual mission items received from the Ground Control Station
     *          during an active mission upload sequence. Both MISSION_ITEM (legacy float format)
     *          and MISSION_ITEM_INT (preferred integer format) are accepted, with the former
     *          automatically converted to integer format for internal processing.
     *          
     *          Mission item processing includes:
     *          - Sequence number validation against expected index
     *          - Mission item parameter validation and range checking
     *          - Coordinate conversion and precision handling
     *          - Integration with existing mission structure
     *          
     *          Upon successful validation, the item is stored and the protocol automatically
     *          requests the next item in sequence until all items are received.
     * 
     * @param[in] msg Raw MAVLink message for response routing and validation
     * @param[in] cmd Mission item data in standardized integer format (converted if necessary)
     * 
     * @note MISSION_ITEM packets are automatically converted to MISSION_ITEM_INT format
     * @warning Invalid sequence numbers will abort the transfer with error acknowledgment
     * @warning Mission item parameter validation failures result in transfer termination
     * @warning Float-to-integer conversion may introduce minor coordinate precision changes
     */
    void handle_mission_item(const mavlink_message_t &msg,
                             const mavlink_mission_item_int_t &cmd);

    /**
     * @brief Handle MISSION_CLEAR_ALL MAVLink command to remove all mission items
     * 
     * @details Processes a request to clear all mission items of this protocol's type from
     *          the autopilot's memory. This is a safety-critical operation that immediately
     *          removes the current mission, potentially affecting autonomous flight operations.
     *          The method validates the request and performs complete mission cleanup.
     *          
     *          Clear operation includes:
     *          - Validation of GCS authorization for mission modification
     *          - Immediate termination of any active mission execution
     *          - Complete removal of all stored mission items
     *          - Memory cleanup and resource deallocation
     *          - Acknowledgment response to confirm completion
     * 
     * @param[in] link Reference to the MAVLink communication channel for response
     * @param[in] msg Raw MAVLink message for system/component ID validation
     * 
     * @note This operation cannot be undone - mission must be re-uploaded if needed
     * @warning Clearing mission during autonomous flight will affect vehicle behavior
     * @warning Vehicle may enter failsafe mode if mission clear occurs during AUTO mode
     * @warning Always ensure vehicle is in safe flight mode before clearing mission
     */
    void handle_mission_clear_all(const GCS_MAVLINK &link,
                                  const mavlink_message_t &msg);

    /**
     * @brief Send queued mission item requests to Ground Control Station
     * 
     * @details Processes the outgoing request queue to send MISSION_REQUEST_INT messages
     *          to the GCS during mission upload operations. This method handles the reliable
     *          delivery of mission item requests with proper timing and retry logic to
     *          ensure robust mission transfer completion.
     *          
     *          Request management includes:
     *          - Queue processing with priority handling
     *          - Bandwidth-aware request scheduling
     *          - Link capacity monitoring and adaptation
     *          - Request retry logic for dropped packets
     * 
     * @note Called by the scheduler to maintain mission transfer progress
     * @warning Request flooding can overwhelm slower communication links
     */
    void queued_request_send();

    /**
     * @brief Periodic update method for mission transfer state machine maintenance
     * 
     * @details Performs regular maintenance of the mission transfer protocol including
     *          timeout monitoring, state machine progression, and error recovery. This
     *          method ensures reliable completion of mission transfers by detecting
     *          stalled transfers and implementing appropriate recovery or cleanup actions.
     *          
     *          Update operations include:
     *          - Transfer timeout detection and recovery
     *          - State machine health monitoring
     *          - Resource cleanup for failed transfers
     *          - Protocol statistics maintenance
     *          - Link health assessment
     * 
     * @note Called periodically by the main scheduler loop
     * @warning Timeout recovery may result in incomplete mission transfers
     */
    void update();

    /**
     * @brief Check if the specified link is currently active for mission transfers
     * 
     * @details Determines whether the provided MAVLink communication channel is the one
     *          currently being used for mission transfer operations. This is essential
     *          for maintaining exclusive access during transfers and routing responses
     *          to the correct GCS connection.
     * 
     * @param[in] _link Pointer to the MAVLink channel to check
     * 
     * @return true if the specified link is the active transfer channel, false otherwise
     * 
     * @note Used for transfer mutex management and message routing validation
     */
    bool active_link_is(const GCS_MAVLINK *_link) const { return _link == link; };

    /**
     * @brief Get the MAVLink mission type identifier for this protocol instance
     * 
     * @details Pure virtual method that must be implemented by derived classes to return
     *          the specific MAV_MISSION_TYPE enum value (e.g., MAV_MISSION_TYPE_MISSION,
     *          MAV_MISSION_TYPE_RALLY, MAV_MISSION_TYPE_FENCE) that identifies the type
     *          of mission items handled by this protocol instance.
     *          
     *          This type identifier is used for:
     *          - Message routing and validation
     *          - Protocol instance selection
     *          - Mission type-specific processing
     *          - Error reporting and debugging
     * 
     * @return MAV_MISSION_TYPE enum value identifying the mission item type
     * 
     * @note Must be implemented by all derived protocol classes
     * @warning Incorrect mission type values will cause protocol routing failures
     */
    virtual MAV_MISSION_TYPE mission_type() const = 0;

    /**
     * @brief Transfer state flag indicating active mission upload from GCS
     * 
     * @details Boolean flag that indicates whether this protocol instance is currently
     *          in the receiving state, actively processing a mission upload from a
     *          Ground Control Station. When true, the protocol is sending item requests
     *          and expecting mission items in response.
     *          
     *          State implications:
     *          - Blocks concurrent upload operations for this mission type
     *          - Prevents download operations during upload
     *          - Enables timeout monitoring and recovery mechanisms
     *          - Controls resource allocation and cleanup
     * 
     * @note Set to true during upload operations, false when idle or downloading
     * @warning Direct manipulation of this flag can corrupt transfer state
     */
    bool receiving;

    /**
     * @brief Send deprecation warning for legacy MISSION_ITEM message usage
     * 
     * @details Sends a warning message to the Ground Control Station when legacy
     *          MISSION_ITEM messages are received instead of the preferred MISSION_ITEM_INT
     *          format. This helps GCS developers migrate to the more precise integer-based
     *          coordinate system and maintain compatibility with modern autopilot systems.
     *          
     *          Warning behavior:
     *          - Sent only once per transfer session to avoid spam
     *          - Includes deprecation information and migration guidance
     *          - Does not block mission processing - maintains backward compatibility
     *          - Helps identify GCS implementations needing updates
     * 
     * @note Warning is rate-limited to once per transfer to prevent message flooding
     * @warning Legacy MISSION_ITEM format has reduced coordinate precision
     */
    void send_mission_item_warning();

protected:

    /**
     * @brief Active MAVLink communication channel for current transfer operation
     * 
     * @details Pointer to the GCS_MAVLINK instance currently handling mission transfer
     *          operations. This link is used for sending responses, requests, and
     *          acknowledgments during mission upload and download operations. The link
     *          is set when a transfer begins and cleared when the transfer completes.
     * 
     * @note Null when no transfer is active, valid pointer during active transfers
     * @warning Direct manipulation can corrupt transfer state and cause communication failures
     */
    GCS_MAVLINK *link;

    /**
     * @brief Get the AP message ID for mission item requests
     * 
     * @details Pure virtual method that must be implemented by derived classes to return
     *          the appropriate ap_message identifier used for requesting mission items
     *          from the Ground Control Station. This allows different mission types to
     *          use type-specific request message formats.
     *          
     *          Used by the protocol state machine to queue outgoing requests during
     *          mission upload operations. The returned message ID corresponds to the
     *          MAVLink message type used for requesting items of this protocol's type.
     * 
     * @return ap_message identifier for mission item request messages
     * 
     * @note Implementation must return the correct message ID for the mission type
     * @warning Incorrect message IDs will cause protocol communication failures
     */
    virtual ap_message next_item_ap_message_id() const = 0;

    /**
     * @brief Clear all mission items of this protocol's type
     * 
     * @details Pure virtual method that must be implemented by derived classes to
     *          remove all stored mission items of the specific type handled by this
     *          protocol instance. This method is called during MISSION_CLEAR_ALL
     *          operations and mission replacement scenarios.
     *          
     *          Implementation requirements:
     *          - Complete removal of all stored items
     *          - Memory cleanup and resource deallocation
     *          - Reset of internal state and counters
     *          - Atomic operation to prevent partial clearing
     * 
     * @return true if clearing was successful, false if operation failed
     * 
     * @note Must be implemented by all derived protocol classes
     * @warning Failure to clear items properly can cause mission state corruption
     * @warning This operation cannot be undone - items are permanently removed
     */
    virtual bool clear_all_items() = 0;

    /**
     * @brief Index of the last mission item to be requested in current transfer
     * 
     * @details Defines the upper bound for mission item requests during upload operations.
     *          This value is set based on the mission count or partial update range and
     *          is used to determine when the transfer sequence is complete. The protocol
     *          will request items from request_i up to and including request_last.
     * 
     * @note Set during transfer initialization, remains constant during transfer
     * @warning Values beyond actual mission count will cause transfer errors
     */
    uint16_t        request_last;

private:

    /**
     * @brief Attempt to cancel an active mission upload operation
     * 
     * @details Internal method to safely cancel an ongoing mission upload, either because
     *          no upload is currently active or because the cancellation was explicitly
     *          requested. This method handles proper state cleanup and resource deallocation
     *          to ensure the protocol returns to a clean idle state.
     * 
     * @param[in] _link Reference to the MAVLink channel requesting cancellation
     * @param[in] msg MAVLink message context for response routing
     * 
     * @return true if not receiving or cancellation successful, false if cancellation failed
     * 
     * @note Used internally to handle transfer interruptions and state transitions
     */
    bool cancel_upload(const GCS_MAVLINK &_link, const mavlink_message_t &msg);

    /**
     * @brief Truncate mission items to the count specified in the mission count packet
     * 
     * @details Pure virtual method that must be implemented by derived classes to handle
     *          mission truncation when a new mission count is smaller than the existing
     *          mission. This ensures mission consistency when partial updates or smaller
     *          missions are uploaded.
     * 
     * @param[in] packet MISSION_COUNT packet containing the new mission size
     * 
     * @note Must be implemented by all derived protocol classes
     * @warning Truncation permanently removes mission items beyond the new count
     */
    virtual void truncate(const mavlink_mission_count_t &packet) = 0;

    /**
     * @brief Current request index during mission upload operations
     * 
     * @details Tracks the sequence number of the mission item currently being requested
     *          from the Ground Control Station. This index is incremented as each item
     *          is successfully received and validated, progressing through the mission
     *          until request_last is reached.
     * 
     * @note Initialized to 0 at transfer start, increments to request_last
     * @warning Manual modification can cause protocol state corruption
     */
    uint16_t        request_i;

    /**
     * @brief Destination system ID for mission transfer requests
     * 
     * @details MAVLink system identifier of the Ground Control Station from which
     *          mission items are being requested. This ensures requests are properly
     *          routed to the correct GCS when multiple systems are present on the network.
     * 
     * @note Set from incoming mission count message, used for all subsequent requests
     */
    uint8_t         dest_sysid;
    
    /**
     * @brief Destination component ID for mission transfer requests
     * 
     * @details MAVLink component identifier of the specific GCS component handling
     *          the mission transfer. This provides fine-grained routing control when
     *          a GCS system has multiple components (e.g., mission planner, flight display).
     * 
     * @note Set from incoming mission count message, used for all subsequent requests
     */
    uint8_t         dest_compid;
    
    /**
     * @brief Timestamp of last mission item received (milliseconds)
     * 
     * @details Records the system time when the most recent mission item was successfully
     *          received from the GCS. This timestamp is used for timeout detection and
     *          transfer health monitoring to ensure reliable mission upload completion.
     * 
     * @note Updated on each successful mission item receipt
     * @warning Stale timestamps trigger timeout recovery procedures
     */
    uint32_t        timelast_receive_ms;
    
    /**
     * @brief Timestamp of last mission item request sent (milliseconds)
     * 
     * @details Records the system time when the most recent mission item request was
     *          sent to the GCS. This is used for request rate limiting and retry logic
     *          to prevent communication flooding while ensuring reliable delivery.
     * 
     * @note Updated on each mission item request transmission
     */
    uint32_t        timelast_request_ms;
    
    /**
     * @brief Mission upload timeout period in milliseconds
     * 
     * @details Maximum time allowed for completing a mission upload operation before
     *          triggering timeout recovery procedures. This prevents indefinite blocking
     *          of the mission protocol when GCS communication fails or becomes unreliable.
     * 
     * @note Fixed at 8000ms (8 seconds) for reliable operation across various link types
     * @warning Timeout triggers automatic transfer cancellation and resource cleanup
     */
    const uint16_t  upload_timeout_ms = 8000;

    /**
     * @brief Flag to prevent duplicate MISSION_REQUEST deprecation warnings
     * 
     * @details Boolean flag that tracks whether a deprecation warning has already been
     *          sent to the GCS for using the legacy MISSION_REQUEST message instead of
     *          the preferred MISSION_REQUEST_INT format. This prevents warning spam
     *          while encouraging migration to the more precise integer-based protocol.
     * 
     * @note Reset to false at the start of each transfer, set to true after first warning
     * @warning Legacy MISSION_REQUEST messages have reduced coordinate precision
     */
    bool mission_request_warning_sent = false;
    
    /**
     * @brief Flag to prevent duplicate MISSION_ITEM deprecation warnings
     * 
     * @details Boolean flag that tracks whether a deprecation warning has already been
     *          sent to the GCS for using the legacy MISSION_ITEM message instead of
     *          the preferred MISSION_ITEM_INT format. This prevents warning message
     *          flooding while encouraging GCS developers to update their implementations.
     * 
     * @note Reset to false at the start of each transfer, set to true after first warning
     * @warning Legacy MISSION_ITEM messages have reduced coordinate precision
     */
    bool mission_item_warning_sent = false;

    /**
     * @brief Retrieve a specific mission item for download to GCS
     * 
     * @details Pure virtual method that must be implemented by derived classes to retrieve
     *          a mission item by sequence number for transmission to the Ground Control Station
     *          during download operations. The method populates a MAVLink packet structure
     *          with the requested mission item data.
     *          
     *          Implementation requirements:
     *          - Validate sequence number bounds (0 to item_count()-1)
     *          - Populate all required mission item fields
     *          - Handle coordinate system conversions if necessary
     *          - Return appropriate error codes for invalid requests
     * 
     * @param[in] seq Sequence number of the requested mission item (0-based index)
     * @param[out] ret_packet MAVLink packet structure to populate with mission item data
     * 
     * @return MAV_MISSION_RESULT indicating success or specific error type
     * 
     * @note Used during mission download operations to serve items to GCS
     * @warning Invalid sequence numbers must return appropriate error codes
     * @warning Packet must be fully populated with valid mission item data
     */
    virtual MAV_MISSION_RESULT get_item(uint16_t seq,
                                        mavlink_mission_item_int_t &ret_packet) = 0;

    /**
     * @brief Initialize mission item request sequence for upload operations
     * 
     * @details Internal method to set up the request state machine for mission upload
     *          operations. This method configures the transfer parameters, initializes
     *          request indices, and prepares the protocol to begin requesting mission
     *          items from the specified range.
     *          
     *          Initialization includes:
     *          - Setting up request index range (first to last)
     *          - Configuring destination system/component IDs
     *          - Initializing timeout monitoring
     *          - Preparing request queue for sequential processing
     * 
     * @param[in] _link Reference to the MAVLink channel for the transfer
     * @param[in] msg MAVLink message containing system/component routing information
     * @param[in] _request_first Index of the first mission item to request (inclusive)
     * @param[in] _request_last Index of the last mission item to request (inclusive)
     * 
     * @note Called internally during upload initialization and partial updates
     * @warning Invalid index ranges will cause protocol state corruption
     */
    void init_send_requests(GCS_MAVLINK &_link,
                            const mavlink_message_t &msg,
                            const int16_t _request_first,
                            const int16_t _request_last);
    /**
     * @brief Allocate resources for receiving mission items from GCS
     * 
     * @details Virtual method that can be overridden by derived classes to allocate
     *          necessary memory and resources for receiving the specified number of
     *          mission items. The default implementation accepts all requests, but
     *          derived classes may implement resource limits and validation.
     *          
     *          Resource allocation may include:
     *          - Memory allocation for mission item storage
     *          - Validation buffer setup
     *          - Temporary storage for upload processing
     *          - Resource limit checking against system constraints
     * 
     * @param[in] count Number of mission items that will be received
     * 
     * @return MAV_MISSION_RESULT indicating success or resource allocation failure
     * 
     * @note Default implementation accepts all requests without resource checking
     * @warning Failed allocation must return appropriate error code to prevent corruption
     * @warning WARN_IF_UNUSED attribute ensures return value is checked by caller
     */
    virtual MAV_MISSION_RESULT allocate_receive_resources(const uint16_t count) WARN_IF_UNUSED {
        return MAV_MISSION_ACCEPTED;
    }
    
    /**
     * @brief Allocate resources for mission update operations
     * 
     * @details Virtual method that can be overridden by derived classes to allocate
     *          resources necessary for mission update processing. This is called during
     *          partial mission updates and mission modifications to ensure sufficient
     *          resources are available for the operation.
     * 
     * @return MAV_MISSION_RESULT indicating success or resource allocation failure
     * 
     * @note Default implementation accepts all requests without resource checking
     * @warning WARN_IF_UNUSED attribute ensures return value is checked by caller
     */
    virtual MAV_MISSION_RESULT allocate_update_resources() WARN_IF_UNUSED {
        return MAV_MISSION_ACCEPTED;
    }
    
    /**
     * @brief Free resources allocated for mission upload operations
     * 
     * @details Virtual method that can be overridden by derived classes to clean up
     *          resources allocated during mission upload operations. This method is
     *          called upon transfer completion, cancellation, or timeout to ensure
     *          proper resource management and prevent memory leaks.
     *          
     *          Resource cleanup may include:
     *          - Freeing temporary mission item storage
     *          - Clearing validation buffers
     *          - Releasing allocated memory pools
     *          - Resetting resource usage counters
     * 
     * @note Default implementation performs no action - override if resources are allocated
     * @warning Must be called to prevent resource leaks in derived classes
     */
    virtual void free_upload_resources() { }

    /**
     * @brief Send mission acknowledgment using current active link
     * 
     * @details Internal method to send a MISSION_ACK message to the Ground Control Station
     *          using the currently active communication link. This method is used to
     *          acknowledge mission operations and report success or failure status.
     *          
     *          The acknowledgment includes:
     *          - Mission type identifier for proper routing
     *          - Result code indicating success or specific error type
     *          - Proper system/component ID routing information
     * 
     * @param[in] msg Original MAVLink message for routing information
     * @param[in] result MAV_MISSION_RESULT code indicating operation outcome
     * 
     * @note Uses the currently active link stored in the link member variable
     * @warning Must only be called when an active link is established
     */
    void send_mission_ack(const mavlink_message_t &msg, MAV_MISSION_RESULT result) const;
    
    /**
     * @brief Send mission acknowledgment using specified link
     * 
     * @details Internal method to send a MISSION_ACK message to the Ground Control Station
     *          using the explicitly specified communication link. This overload allows
     *          sending acknowledgments through a specific link rather than the current
     *          active link, useful for error responses and link-specific operations.
     * 
     * @param[in] link Reference to the specific MAVLink channel for transmission
     * @param[in] msg Original MAVLink message for routing information
     * @param[in] result MAV_MISSION_RESULT code indicating operation outcome
     * 
     * @note Allows acknowledgment transmission through any available link
     * @warning Link must be valid and capable of message transmission
     */
    void send_mission_ack(const GCS_MAVLINK &link, const mavlink_message_t &msg, MAV_MISSION_RESULT result) const;

    /**
     * @brief Get the current number of stored mission items
     * 
     * @details Pure virtual method that must be implemented by derived classes to return
     *          the current count of mission items stored in the system. This count is
     *          used for mission download operations, bounds checking, and status reporting.
     * 
     * @return Number of currently stored mission items (0-based count)
     * 
     * @note Must be implemented by all derived protocol classes
     * @warning Return value must accurately reflect actual stored item count
     */
    virtual uint16_t item_count() const = 0;
    
    /**
     * @brief Get the maximum number of mission items supported by this protocol
     * 
     * @details Pure virtual method that must be implemented by derived classes to return
     *          the maximum number of mission items that can be stored for this mission type.
     *          This limit is enforced during mission uploads to prevent memory overflow
     *          and system resource exhaustion.
     * 
     * @return Maximum number of mission items supported by this protocol type
     * 
     * @note Must be implemented by all derived protocol classes
     * @warning Upload requests exceeding this limit will be rejected
     */
    virtual uint16_t max_items() const = 0;

    /**
     * @brief Replace an existing mission item at the specified sequence number
     * 
     * @details Pure virtual method that must be implemented by derived classes to replace
     *          an existing mission item with new data. This is used during mission updates
     *          when a specific mission item needs to be modified without affecting the
     *          rest of the mission sequence.
     *          
     *          Implementation requirements:
     *          - Validate sequence number is within bounds
     *          - Perform mission item parameter validation
     *          - Update internal mission storage atomically
     *          - Maintain mission sequence integrity
     * 
     * @param[in] mission_item_int New mission item data in integer coordinate format
     * 
     * @return MAV_MISSION_RESULT indicating success or specific error type
     * 
     * @note Sequence number is embedded in the mission_item_int structure
     * @warning Invalid parameters must return appropriate error codes
     * @warning Replacement must be atomic to prevent mission corruption
     */
    virtual MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t &mission_item_int) = 0;
    
    /**
     * @brief Append a new mission item to the end of the current mission
     * 
     * @details Pure virtual method that must be implemented by derived classes to add
     *          a new mission item to the end of the existing mission sequence. This is
     *          used during mission uploads when building the mission item by item.
     *          
     *          Implementation requirements:
     *          - Validate mission capacity before appending
     *          - Perform comprehensive mission item parameter validation
     *          - Assign appropriate sequence number
     *          - Update internal mission storage and counters
     * 
     * @param[in] mission_item_int New mission item data in integer coordinate format
     * 
     * @return MAV_MISSION_RESULT indicating success or specific error type
     * 
     * @note Sequence number may be assigned automatically based on current count
     * @warning Capacity limits must be enforced to prevent overflow
     * @warning Invalid parameters must return appropriate error codes
     */
    virtual MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t &mission_item_int) = 0;

    /**
     * @brief Handle mission transfer completion and perform final validation
     * 
     * @details Virtual method that can be overridden by derived classes to perform
     *          final processing when a mission transfer is successfully completed.
     *          This method is called after all mission items have been received
     *          and validated, allowing derived classes to perform mission-specific
     *          finalization tasks.
     *          
     *          Completion processing may include:
     *          - Final mission validation and consistency checks
     *          - Mission optimization and preprocessing
     *          - Cache updates and indexing
     *          - Notification of other system components
     *          
     *          The default implementation accepts all transfers without additional
     *          processing, but derived classes should override this method if
     *          mission-specific completion tasks are required.
     * 
     * @param[in] _link Reference to the MAVLink channel used for the transfer
     * 
     * @return MAV_MISSION_RESULT indicating final validation success or failure
     * 
     * @note Default implementation returns MAV_MISSION_ACCEPTED
     * @warning Derived classes should perform comprehensive final validation
     * @warning Returning error codes will cause transfer failure after successful upload
     */
    virtual MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) {
        return MAV_MISSION_ACCEPTED;
    };
    
    /**
     * @brief Finalize mission transfer with cleanup and acknowledgment
     * 
     * @details Internal method that handles the complete transfer finalization process
     *          including calling the derived class complete() method, sending final
     *          acknowledgment to the GCS, and performing protocol state cleanup.
     *          This method ensures proper transfer completion regardless of the
     *          derived class implementation.
     *          
     *          Finalization includes:
     *          - Calling derived class complete() method for custom processing
     *          - Sending MISSION_ACK response to GCS
     *          - Clearing transfer state and releasing resources
     *          - Resetting protocol to idle state for next operation
     * 
     * @param[in] _link Reference to the MAVLink channel used for the transfer
     * @param[in] msg Original MAVLink message for response routing
     * 
     * @note Automatically called when transfer sequence completes successfully
     * @warning Must be called to properly finalize transfers and prevent state corruption
     */
    void transfer_is_complete(const GCS_MAVLINK &_link, const mavlink_message_t &msg);

    /**
     * @brief Handle mission transfer timeout and perform cleanup
     * 
     * @details Virtual method that can be overridden by derived classes to handle
     *          cleanup when a mission transfer times out due to GCS communication
     *          failure or unresponsiveness. This method is called when the transfer
     *          timeout period expires without successful completion.
     *          
     *          Timeout handling may include:
     *          - Cleanup of partially received mission data
     *          - Resource deallocation and state reset
     *          - Error logging and diagnostics
     *          - Notification of timeout condition to other system components
     *          
     *          The default implementation performs no action, but derived classes
     *          should override this method if timeout-specific cleanup is required.
     * 
     * @note Called automatically when upload_timeout_ms period expires
     * @note Default implementation performs no action
     * @warning Derived classes should implement proper timeout cleanup to prevent resource leaks
     */
    virtual void timeout() {};

    /**
     * @brief Check if MAVLink 2.0 protocol requirements are satisfied
     * 
     * @details Internal method to verify that the communication link and message
     *          meet the requirements for MAVLink 2.0 protocol features. Some mission
     *          operations may require MAVLink 2.0 capabilities for proper operation
     *          such as message signing or extended message formats.
     *          
     *          Requirements checking includes:
     *          - MAVLink protocol version validation
     *          - Link capability assessment
     *          - Message format compatibility verification
     *          - Feature availability confirmation
     * 
     * @param[in] _link Reference to the MAVLink channel to check
     * @param[in] msg MAVLink message for version and capability analysis
     * 
     * @return true if MAVLink 2.0 requirements are met, false otherwise
     * 
     * @note Used internally for protocol compatibility validation
     * @warning Some mission features may require MAVLink 2.0 for proper operation
     */
    bool mavlink2_requirement_met(const GCS_MAVLINK &_link, const mavlink_message_t &msg) const;
};
