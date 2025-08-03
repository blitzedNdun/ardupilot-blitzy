/**
 * @file MAVLink_routing.h
 * @brief MAVLink message routing system for multi-component communication
 * 
 * @details This file implements a comprehensive MAVLink routing system that enables
 *          intelligent message forwarding between multiple components in a MAVLink
 *          network. The system automatically learns routes by observing message
 *          traffic and maintains a routing table for efficient message delivery.
 * 
 *          Key features:
 *          - Automatic route learning from incoming messages
 *          - Selective message forwarding based on target system/component IDs
 *          - Component discovery and routing table management  
 *          - Special handling for broadcast and heartbeat messages
 *          - Channel-based routing control and filtering
 * 
 * @author ArduPilot development team
 * @note This system is critical for proper multi-component communication
 * @warning Routing failures can cause communication loss between components
 */
#pragma once

#include <AP_Common/AP_Common.h>
#include "GCS_MAVLink.h"

/**
 * @brief Maximum number of routing table entries supported
 * 
 * @details This constant defines the upper limit for concurrent routing table
 *          entries. Each entry represents a known route to a specific system/
 *          component combination. The linear search algorithm has O(n) complexity,
 *          so this value balances memory usage with lookup performance.
 * 
 * @note Current limit supports typical multi-component configurations
 * @warning Exceeding this limit will cause new routes to be ignored
 */
#define MAVLINK_MAX_ROUTES 20

/**
 * @brief MAVLink message routing and forwarding system
 * 
 * @details This class implements a comprehensive MAVLink routing system that
 *          manages message forwarding between multiple components in a MAVLink
 *          network. The system automatically learns routes by observing incoming
 *          messages and maintains an efficient routing table for message delivery.
 * 
 *          The routing system operates by:
 *          1. Learning routes from incoming messages automatically
 *          2. Maintaining a routing table with system/component mappings
 *          3. Forwarding messages to appropriate destination channels
 *          4. Providing component discovery and search capabilities
 *          5. Handling special cases like heartbeats and broadcasts
 * 
 *          Performance characteristics:
 *          - Route lookup: O(n) linear search through routing table
 *          - Memory usage: Fixed allocation for MAVLINK_MAX_ROUTES entries
 *          - Thread safety: Not thread-safe, requires external synchronization
 * 
 * @note This system is essential for proper multi-component communication
 * @warning Routing table modifications are not atomic operations
 */
class MAVLink_routing
{
    friend class GCS_MAVLINK;
    
public:
    /**
     * @brief Constructor for MAVLink routing system
     * 
     * @details Initializes the routing system with an empty routing table
     *          and default configuration. The routing table is cleared and
     *          all internal state is set to safe defaults.
     * 
     * @note Constructor performs minimal initialization for efficiency
     * @warning No dynamic memory allocation - uses fixed-size arrays
     */
    MAVLink_routing(void);

    /**
     * @brief Check message routing requirements and forward as appropriate
     * 
     * @details This is the core routing function that determines whether a MAVLink
     *          message should be forwarded to other channels and/or processed locally.
     *          The function performs several critical operations:
     *          
     *          1. Automatically learns new routes from incoming message sources
     *          2. Determines if message is targeted for local processing
     *          3. Forwards messages to appropriate destination channels
     *          4. Handles special routing rules for different message types
     *          5. Manages routing table updates and maintenance
     * 
     *          Route learning algorithm:
     *          - Extracts source system/component ID from incoming messages
     *          - Associates source with the receiving channel for future routing
     *          - Updates existing routes or adds new entries as needed
     * 
     *          Forwarding logic:
     *          - Messages with specific target IDs are routed to learned destinations
     *          - Broadcast messages (target ID 0) are forwarded to all known routes
     *          - Local messages are identified by matching system/component IDs
     * 
     * @param[in] link Reference to the GCS_MAVLINK channel that received the message
     * @param[in] msg  Const reference to the received MAVLink message structure
     * 
     * @return true if message should be processed locally by this component,
     *         false if message was only forwarded to other destinations
     * 
     * @note This method is called for every received MAVLink message
     * @note Route learning occurs automatically without explicit configuration
     * @warning Incorrect routing can cause communication failures between components
     * @warning This method modifies the routing table and is not thread-safe
     */
    bool check_and_forward(class GCS_MAVLINK &link, const mavlink_message_t &msg);

    /**
     * @brief Send MAVLink message to all known components on this vehicle
     * 
     * @details This method broadcasts a MAVLink message to all components that
     *          share the same system ID as this vehicle and have learned routes
     *          in the routing table. This is commonly used for distributing
     *          configuration updates, status information, or commands to
     *          multiple vehicle subsystems.
     * 
     *          Operation details:
     *          - Iterates through all entries in the routing table
     *          - Filters for components matching this vehicle's system ID
     *          - Sends message to each matching component's learned channel
     *          - Skips entries without valid routing information
     * 
     *          Performance characteristics:
     *          - Execution time: O(n) where n is number of routing table entries
     *          - Network impact: Creates one message transmission per target component
     *          - No-op behavior if no component routes have been learned
     * 
     * @param[in] msgid   MAVLink message ID identifying the message type (e.g., MAVLINK_MSG_ID_PARAM_VALUE)
     * @param[in] pkt     Pointer to packed MAVLink message structure (e.g., mavlink_param_value_t)
     * @param[in] pkt_len Length of the packed message structure in bytes
     * 
     * @note This method only sends to components, not external systems
     * @note No error handling for failed transmissions
     * @warning Message will not be sent if no component routes have been learned
     * @warning Caller must ensure message structure matches the provided msgid
     */
    void send_to_components(uint32_t msgid, const char *pkt, uint8_t pkt_len);

    /**
     * @brief Search routing table for first entry matching specified MAVLink type
     * 
     * @details This method performs a linear search through the routing table to
     *          locate the first entry with the specified MAV_TYPE value. This is
     *          useful for discovering specific types of components (e.g., gimbal,
     *          camera, companion computer) that have been automatically detected
     *          through the route learning process.
     * 
     *          Search algorithm:
     *          - Performs linear search from index 0 to num_routes-1
     *          - Returns information for the first matching entry found
     *          - Search order depends on route learning sequence
     * 
     *          Common MAV_TYPE values:
     *          - MAV_TYPE_GIMBAL (26): Camera gimbal systems
     *          - MAV_TYPE_ADSB (27): ADS-B transponder components  
     *          - MAV_TYPE_CAMERA (30): Camera/imaging systems
     *          - MAV_TYPE_ONBOARD_CONTROLLER (18): Companion computers
     * 
     * @param[in]  mavtype MAVLink vehicle/component type to search for (from MAV_TYPE enum)
     * @param[out] sysid   System ID of the matching routing table entry
     * @param[out] compid  Component ID of the matching routing table entry  
     * @param[out] channel MAVLink channel associated with the matching entry
     * 
     * @return true if a matching routing table entry was found and output parameters are valid,
     *         false if no entry with the specified mavtype exists in the routing table
     * 
     * @note Only returns the first match - multiple components of same type require multiple calls
     * @note Output parameters are undefined if method returns false
     * @warning Linear search has O(n) complexity - not suitable for high-frequency calls
     */
    bool find_by_mavtype(uint8_t mavtype, uint8_t &sysid, uint8_t &compid, mavlink_channel_t &channel);

    /**
     * @brief Search routing table for entry matching both MAVLink type and component ID
     * 
     * @details This method performs a more specific search through the routing table
     *          by matching both the MAV_TYPE and component ID fields. This allows
     *          precise identification of specific components when multiple components
     *          of the same type exist in the system (e.g., multiple cameras or
     *          gimbals with different component IDs).
     * 
     *          Search algorithm:
     *          - Performs linear search through all routing table entries
     *          - Matches both mavtype AND compid fields for positive identification
     *          - Returns information for the first entry matching both criteria
     * 
     *          Use cases:
     *          - Locating specific camera in multi-camera systems
     *          - Finding particular gimbal when multiple gimbals are present
     *          - Identifying specific companion computer instances
     *          - Targeting messages to exact component instances
     * 
     * @param[in]  mavtype MAVLink vehicle/component type to search for (from MAV_TYPE enum)
     * @param[in]  compid  Specific component ID to match (1-255, where 0 is broadcast)
     * @param[out] sysid   System ID of the matching routing table entry
     * @param[out] channel MAVLink channel associated with the matching entry
     * 
     * @return true if a routing table entry matching both mavtype and compid was found,
     *         false if no entry matches both criteria
     * 
     * @note This method is const and does not modify routing table state
     * @note More specific than find_by_mavtype() - requires exact component ID match
     * @note Output parameters are undefined if method returns false
     * @warning Linear search has O(n) complexity - not suitable for high-frequency calls
     */
    bool find_by_mavtype_and_compid(uint8_t mavtype, uint8_t compid, uint8_t &sysid, mavlink_channel_t &channel) const;

private:
    /**
     * @brief Current number of active entries in the routing table
     * 
     * @details Tracks the number of valid routing entries currently stored
     *          in the routes array. This value is used to limit search
     *          operations and manage table capacity.
     * 
     * @note Range: 0 to MAVLINK_MAX_ROUTES
     * @warning Exceeding MAVLINK_MAX_ROUTES will cause new routes to be ignored
     */
    uint8_t num_routes;

    /**
     * @brief Individual routing table entry structure
     * 
     * @details Each route entry represents a learned path to a specific
     *          MAVLink system/component combination. The structure contains
     *          all information needed to forward messages to the destination.
     * 
     * @note All fields must be valid for successful message routing
     * @warning Invalid channel values will cause routing failures
     */
    struct route {
        uint8_t sysid;              ///< Target system ID (1-255, 0 reserved for broadcast)
        uint8_t compid;             ///< Target component ID (1-255, 0 reserved for broadcast)
        mavlink_channel_t channel;  ///< MAVLink channel to use for reaching this destination
        uint8_t mavtype;            ///< MAVLink vehicle/component type (from MAV_TYPE enum)
    } routes[MAVLINK_MAX_ROUTES];   ///< Fixed-size routing table array
    
    /**
     * @brief Channel blocking mask for selective routing control
     * 
     * @details Bitmask used to prevent routing through specific channels.
     *          Each bit corresponds to a MAVLink channel, where setting
     *          a bit blocks routing through that channel.
     * 
     * @note Bit 0 = MAVLINK_COMM_0, Bit 1 = MAVLINK_COMM_1, etc.
     * @warning Blocking critical channels can cause communication failures
     */
    uint8_t no_route_mask;
    
    /**
     * @brief Learn and update routing information from incoming messages
     * 
     * @details This method implements the automatic route learning algorithm
     *          that builds the routing table by observing incoming MAVLink
     *          messages. The algorithm extracts source identification from
     *          messages and associates it with the receiving channel.
     * 
     *          Learning algorithm:
     *          1. Extract source system ID, component ID, and MAV_TYPE from message
     *          2. Search existing routing table for matching entry
     *          3. Update existing entry or create new entry if space available
     *          4. Associate source with the channel that received the message
     * 
     *          Route updates occur when:
     *          - New system/component combinations are discovered
     *          - Existing routes change to different channels
     *          - MAV_TYPE information becomes available for existing routes
     * 
     * @param[in] link Reference to GCS_MAVLINK channel that received the message
     * @param[in] msg  Const reference to the received MAVLink message
     * 
     * @note This method modifies the routing table and is not thread-safe
     * @note Route learning is automatic and requires no explicit configuration
     * @warning Routing table has limited capacity (MAVLINK_MAX_ROUTES entries)
     * @warning Incorrect route learning can cause message forwarding loops
     */
    void learn_route(GCS_MAVLINK &link, const mavlink_message_t &msg);

    /**
     * @brief Extract target system and component IDs from MAVLink message
     * 
     * @details This method parses MAVLink messages to extract the target system
     *          and component IDs, which are used to determine routing destinations.
     *          Different message types store target information in different fields,
     *          so this method handles the various MAVLink message formats.
     * 
     *          Supported message types:
     *          - Command messages (COMMAND_LONG, COMMAND_INT)
     *          - Parameter messages (PARAM_SET, PARAM_REQUEST_READ)
     *          - Mission messages (MISSION_REQUEST, MISSION_WRITE_PARTIAL_LIST)
     *          - And many other targeted message types
     * 
     *          Target extraction logic:
     *          - Examines message ID to determine field locations
     *          - Extracts target_system and target_component fields
     *          - Returns -1 for broadcast messages or unsupported types
     *          - Handles message-specific field naming variations
     * 
     * @param[in]  msg    Const reference to MAVLink message to parse
     * @param[out] sysid  Target system ID extracted from message (-1 if broadcast/unknown)
     * @param[out] compid Target component ID extracted from message (-1 if broadcast/unknown)
     * 
     * @note Uses int16_t to allow -1 values for broadcast/unknown targets
     * @note This method is const and does not modify any state
     * @warning Not all message types contain target information
     * @warning Invalid message formats may result in incorrect target extraction
     */
    void get_targets(const mavlink_message_t &msg, int16_t &sysid, int16_t &compid);

    /**
     * @brief Special processing for MAVLink heartbeat messages
     * 
     * @details Heartbeat messages require special handling because they contain
     *          critical system information and are used for component discovery.
     *          This method processes heartbeat-specific data and updates the
     *          routing table with component type information.
     * 
     *          Heartbeat processing includes:
     *          - Extracting MAV_TYPE information for route classification
     *          - Updating component status and capabilities
     *          - Managing component discovery and registration
     *          - Handling system health and status reporting
     * 
     *          Special cases handled:
     *          - First-time component discovery
     *          - Component type changes (rare but possible)
     *          - System status updates
     *          - Capability flag processing
     * 
     * @param[in] link Reference to GCS_MAVLINK channel that received the heartbeat
     * @param[in] msg  Const reference to the heartbeat message structure
     * 
     * @note Heartbeat messages are typically sent at 1Hz by all components
     * @note This method may trigger routing table updates
     * @warning Heartbeat processing affects component discovery and status
     * @warning Incorrect heartbeat handling can cause component tracking failures
     */
    void handle_heartbeat(GCS_MAVLINK &link, const mavlink_message_t &msg);

    /**
     * @brief Internal method for sending messages to components with message metadata
     * 
     * @details This is an internal overload of the public send_to_components method
     *          that includes additional message metadata for more efficient processing.
     *          The method uses the MAVLink message entry structure to access
     *          message-specific information without repeated lookups.
     * 
     *          Enhanced functionality:
     *          - Uses pre-resolved message metadata for efficiency
     *          - Avoids repeated message ID lookups during transmission
     *          - Provides optimized path for internal routing operations
     *          - Maintains compatibility with existing message handling
     * 
     * @param[in] pkt       Pointer to packed MAVLink message data
     * @param[in] entry     Pointer to MAVLink message entry with metadata
     * @param[in] pkt_len   Length of the packed message in bytes
     * 
     * @note This method is for internal use by the routing system
     * @note Assumes message entry pointer is valid and matches packet data
     * @warning Caller must ensure entry pointer corresponds to the packet contents
     */
    void send_to_components(const char *pkt, const mavlink_msg_entry_t *entry, uint8_t pkt_len);

    /**
     * @brief GoPro camera status monitoring flag for Solo gimbal integration
     * 
     * @details This flag enables special handling for GoPro cameras connected
     *          through 3DR Solo gimbal systems. When enabled, the routing system
     *          performs additional status monitoring and message handling specific
     *          to GoPro camera integration requirements.
     * 
     *          Solo-specific functionality:
     *          - GoPro camera status message routing
     *          - Gimbal-camera communication coordination
     *          - Status message filtering and processing
     *          - Legacy 3DR Solo compatibility support
     * 
     * @note Default value is false (disabled)
     * @note Specific to 3DR Solo platform integration
     * @warning Only enable when using GoPro cameras with Solo gimbal systems
     */
    bool gopro_status_check; // default is none
};
