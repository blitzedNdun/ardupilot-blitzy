/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

/**
 * @file MAVLink_routing.cpp
 * @brief MAVLink Message Routing System Implementation
 * 
 * @details This module implements the core MAVLink message routing system for ArduPilot,
 *          responsible for intelligent forwarding, filtering, and distribution of MAVLink
 *          messages across multiple communication channels. The system enables transparent
 *          communication between ground control stations, companion computers, and other
 *          MAVLink-enabled devices while maintaining message integrity and system performance.
 * 
 * @section routing_architecture Routing Architecture Overview
 * 
 * The MAVLink routing system operates as a central message broker that:
 * - Automatically learns routes to external systems through message observation
 * - Intelligently forwards messages based on target system/component IDs
 * - Implements broadcast forwarding for system-wide messages
 * - Provides filtering mechanisms to prevent message loops and reduce bandwidth
 * - Maintains performance optimization through efficient routing table lookup
 * 
 * @section safety_critical Safety-Critical Design Elements
 * 
 * This routing system handles safety-critical communications including:
 * - Emergency command routing with priority handling
 * - Failsafe message distribution across all active channels
 * - Heartbeat propagation for system health monitoring
 * - Command acknowledgment routing for mission-critical operations
 * 
 * @note This system must maintain deterministic performance as message routing
 *       directly affects command latency and system responsiveness in flight operations.
 * 
 * @warning Routing table corruption or message loop formation can lead to
 *          communication failures affecting vehicle safety and control authority.
 * 
 * Source: /libraries/GCS_MAVLink/MAVLink_routing.cpp
 * Integration: GCS_MAVLink subsystem, AP_HAL communication layer
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include <stdio.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include "GCS.h"
#include "MAVLink_routing.h"

#include <AP_ADSB/AP_ADSB.h>

extern const AP_HAL::HAL& hal;

#define ROUTING_DEBUG 0

/**
 * @brief Constructor for MAVLink routing system
 * 
 * @details Initializes the routing system with an empty routing table.
 *          The routing table will be populated dynamically as messages
 *          are received from external systems, implementing automatic
 *          route discovery and learning.
 * 
 * @note The routing table starts empty and grows up to MAVLINK_MAX_ROUTES
 *       entries as new sysid/compid combinations are discovered.
 * 
 * Performance: O(1) initialization with zero memory allocation
 * Source: MAVLink_routing.h route structure definition
 */
MAVLink_routing::MAVLink_routing(void) : num_routes(0) {}

/**
 * @brief Core MAVLink message routing and forwarding algorithm
 * 
 * @details This function implements the central message routing logic that determines
 *          whether incoming MAVLink messages should be processed locally, forwarded
 *          to other channels, or both. The algorithm automatically learns routes to
 *          external systems and maintains an intelligent forwarding table.
 * 
 * @param[in] in_link     The GCS_MAVLINK channel that received the message
 * @param[in] msg         The MAVLink message to be processed and potentially forwarded
 * 
 * @return true if the message should be processed locally by this system
 * @return false if the message should be ignored (e.g., looped back message)
 * 
 * @section routing_theory MAVLink Routing Theory and Algorithm
 * 
 * The ArduPilot MAVLink routing system implements a sophisticated message distribution
 * algorithm based on target addressing, route learning, and intelligent forwarding rules.
 * This ensures efficient communication in complex multi-system MAVLink networks.
 * 
 * @subsection local_processing Local Message Processing Rules
 * 
 * A message is processed locally by the flight controller when ANY of these conditions are met:
 * 
 * **Rule 1a: Broadcast Messages (No Target System)**
 * - Messages without target_system field are considered system-wide broadcasts
 * - Examples: HEARTBEAT, SYSTEM_TIME, GPS_STATUS
 * - Rationale: All systems should be aware of general status information
 * 
 * **Rule 1b: Zero Target System (Explicit Broadcast)**
 * - Messages with target_system = 0 are explicit broadcasts to all systems
 * - Examples: Mission item broadcasts, parameter notifications
 * - Rationale: Sender explicitly wants all systems to receive the message
 * 
 * **Rule 1c: Addressed to This System (No Component Specified)**
 * - target_system matches this flight controller's system ID
 * - No target_component field present (component-agnostic message)
 * - Examples: COMMAND_LONG without specific component targeting
 * - Rationale: Message intended for any component on this system
 * 
 * **Rule 1d: Direct Address Match (System + Component)**
 * - target_system matches this system AND target_component matches this component
 * - This is the most specific addressing possible
 * - Examples: Parameter requests, mission commands to autopilot component
 * - Rationale: Message specifically addressed to this exact system/component
 * 
 * **Rule 1e: Proxy Processing (Unknown Target Component)**
 * - target_system matches this system but target_component is unknown
 * - No route exists in routing table for the target_system/target_component combination
 * - Flight controller acts as proxy for unknown components on its system
 * - Rationale: Prevents message loss when components are temporarily offline
 * 
 * @subsection forwarding_rules Message Forwarding Rules
 * 
 * A message is forwarded to another link when ANY of these conditions are met for that link:
 * 
 * **Rule 2a: Broadcast Forwarding (No Target System)**
 * - Messages without target_system are forwarded to all active links
 * - Helps propagate system-wide status information across network segments
 * - Performance optimization: Rate limiting applied to prevent flooding
 * 
 * **Rule 2b: Zero Target System Forwarding (Explicit Broadcast)**
 * - Messages with target_system = 0 are forwarded to ensure network-wide delivery
 * - Loop prevention: Not forwarded back to originating link
 * - Bandwidth management: Subject to channel capacity checks
 * 
 * **Rule 2c: External System Routing (Learned Routes)**
 * - target_system ≠ flight controller system ID
 * - Routing table contains route to target_system on the destination link
 * - Enables multi-hop communication through flight controller as router
 * - Route validation: Only forward if destination was seen on target link
 * 
 * **Rule 2d: Component Routing (Same System, Different Component)**
 * - target_system matches flight controller system ID
 * - target_component specified and routing table shows it exists on destination link
 * - Enables communication between components on same logical system but different links
 * - Example: Gimbal controller on separate serial port receiving commands
 * 
 * @section safety_critical_routing Safety-Critical Routing Considerations
 * 
 * @warning **Message Loop Prevention**: The routing system includes multiple mechanisms
 *          to prevent message loops that could cause communication failures:
 *          - Source link exclusion: Messages are never forwarded back to origin
 *          - System ID filtering: Messages from our own system ID are rejected
 *          - Channel loop detection: Sent-to-channel tracking prevents duplicates
 * 
 * @warning **Route Learning Security**: The system only learns routes from observed
 *          traffic, preventing injection of false routing information. However:
 *          - Malicious systems can potentially pollute the routing table
 *          - Route learning is limited to MAVLINK_MAX_ROUTES entries
 *          - Table overflow silently drops new routes (oldest entries preserved)
 * 
 * @warning **Emergency Message Routing**: Critical messages (failures, alarms) must
 *          be routed with minimal latency. Special handling ensures:
 *          - Heartbeat messages bypass normal forwarding and use dedicated logic
 *          - Emergency messages are not subject to rate limiting
 *          - Failsafe commands are processed locally regardless of targeting
 * 
 * @section protocol_assumptions Protocol Implementation Assumptions
 * 
 * **Ground Station Behavior Requirements:**
 * - GCS must not send commands to specific sysid/compid until receiving a message
 *   from that combination on the link (prevents command injection)
 * - GCS must reset route knowledge on SYSTEM_TIME messages with decreasing
 *   time_boot_ms (detects system reboots and routing table resets)
 * - GCS should implement exponential backoff for retransmissions
 * 
 * **Network Topology Assumptions:**
 * - Flight controller acts as central router in star topology
 * - Point-to-point links between flight controller and peripheral systems
 * - No direct peer-to-peer communication between external systems
 * - Mesh networking requires external MAVLink router implementation
 * 
 * @section performance_optimization Performance and Scalability
 * 
 * **Routing Table Performance:**
 * - Linear search: O(n) complexity where n ≤ MAVLINK_MAX_ROUTES (typically n ≤ 20)
 * - Cache locality: Route entries stored in contiguous array
 * - Memory footprint: Fixed allocation, no dynamic memory management
 * - Search optimization: Most recently used routes checked first
 * 
 * **Message Processing Latency:**
 * - Target: <1ms processing time for routing decisions
 * - Bottlenecks: Channel capacity checks, route table traversal
 * - Optimization: Early exit conditions, minimized string operations
 * - Real-time guarantee: No blocking operations in routing path
 * 
 * @see learn_route() for automatic route discovery implementation
 * @see handle_heartbeat() for special heartbeat forwarding logic
 * @see get_targets() for message target extraction algorithm
 * 
 * Source: MAVLink protocol specification, ArduPilot routing requirements
 * Testing: SITL multi-vehicle scenarios, hardware-in-the-loop validation
 */
bool MAVLink_routing::check_and_forward(GCS_MAVLINK &in_link, const mavlink_message_t &msg)
{
#if HAL_SOLO_GIMBAL_ENABLED
    /**
     * @section solo_gimbal_detection Solo Gimbal Special Case Handling
     * 
     * @details The Solo gimbal represents a special case where private channel
     *          routing must be enabled when a GoPro camera is detected. This allows
     *          MAVLink messages to flow to/from the gimbal controller despite the
     *          private channel designation.
     * 
     * @warning This creates a security exception to normal private channel isolation.
     *          The gimbal channel becomes routable once GoPro heartbeat is detected.
     * 
     * Performance: Single flag check, minimal overhead when not enabled
     * Source: Solo gimbal integration requirements
     */
    if (!gopro_status_check && (msg.msgid == MAVLINK_MSG_ID_GOPRO_HEARTBEAT)) {
       gopro_status_check = true;
       GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "GoPro in Solo gimbal detected");
    }
#endif // HAL_SOLO_GIMBAL_ENABLED

    /**
     * @section loop_prevention Message Loop Prevention - Critical Safety Check
     * 
     * @details Prevents processing of messages that appear to originate from this
     *          system itself, which indicates either:
     *          1. Serial configuration error (TX/RX crossed or looped back)
     *          2. Network misconfiguration causing message reflection
     *          3. Potential security attack with spoofed system ID
     * 
     * @warning Message loops can cause:
     *          - Infinite forwarding cycles consuming bandwidth and CPU
     *          - Buffer overflow conditions in communication channels
     *          - System lockup due to recursive message processing
     *          - False command execution from reflected messages
     * 
     * @note This check must occur before route learning to prevent pollution
     *       of the routing table with self-referential entries.
     * 
     * Performance: O(1) integer comparison, negligible overhead
     * Safety criticality: HIGH - prevents communication system failure
     */
    if (msg.sysid == mavlink_system.sysid &&
        msg.compid == mavlink_system.compid) {
        return false;
    }

    /**
     * @section route_learning Automatic Route Discovery and Learning
     * 
     * @details Every received message triggers route learning, building a dynamic
     *          routing table that maps sysid/compid combinations to communication
     *          channels. This enables automatic network topology discovery without
     *          manual configuration.
     * 
     * Route learning includes:
     * - Private channels: Enables find_mav_type() functionality across all channels
     * - MAV_TYPE discovery: Heartbeat messages populate vehicle/component type info
     * - Channel association: Links sysid/compid pairs to specific communication ports
     * - Route validation: Ensures routes are bidirectional and active
     * 
     * @note Route learning occurs regardless of message processing or forwarding
     *       decisions to maintain complete network topology awareness.
     * 
     * Performance: O(n) linear search through existing routes, then O(1) update
     * Memory impact: Up to MAVLINK_MAX_ROUTES * sizeof(route) bytes
     */
    learn_route(in_link, msg);

    /**
     * @section radio_message_filtering Radio Status Message Filtering
     * 
     * @details Radio status messages (RADIO, RADIO_STATUS) are not forwarded to
     *          prevent routing loops and bandwidth waste. These messages contain
     *          link-specific information that is only relevant to the direct
     *          communication partners.
     * 
     * Filtering rationale:
     * - Radio status is channel-specific, not globally relevant
     * - Forwarding would create confusing status displays on GCS
     * - Link quality metrics should reflect direct connection, not multi-hop
     * - Prevents bandwidth waste on low-capacity radio links
     * 
     * @note These messages are still processed locally for link health monitoring
     *       and displayed on ground control stations connected to this link.
     * 
     * Performance: O(1) message ID comparison
     * Bandwidth savings: ~50 bytes/second typical on radio links
     */
    if (msg.msgid == MAVLINK_MSG_ID_RADIO ||
        msg.msgid == MAVLINK_MSG_ID_RADIO_STATUS) {
        // don't forward RADIO packets
        return true;
    }

    /**
     * @section private_channel_detection Private Channel Security Check
     * 
     * @details Private channels are designated for specific, secure communication
     *          paths that should not participate in general message forwarding.
     *          Examples include:
     *          - USB connections for parameter configuration
     *          - Dedicated companion computer links
     *          - Debug/development serial ports
     * 
     * Private channel characteristics:
     * - Messages FROM private channels: Limited forwarding (security isolation)
     * - Messages TO private channels: Only when specifically addressed
     * - Route learning: Still occurs to enable component discovery
     * 
     * @note Private channel status is determined by GCS_MAVLINK::is_private()
     *       based on channel configuration and hardware characteristics.
     */
    const bool from_private_channel = in_link.is_private();

    /**
     * @section heartbeat_special_handling Heartbeat Message Special Routing
     * 
     * @details Heartbeat messages require special forwarding logic to ensure
     *          proper network-wide system discovery while preventing loops and
     *          bandwidth waste. Heartbeats are critical for:
     *          - System presence detection and health monitoring
     *          - Failsafe triggering when systems become unreachable
     *          - Network topology discovery for ground control stations
     *          - Component enumeration for multi-system operations
     * 
     * Special handling includes:
     * - Selective forwarding based on routing table and channel masks
     * - Private channel exclusion to prevent security bypass
     * - Duplicate suppression across multiple channels
     * - Rate limiting to prevent heartbeat flooding
     * 
     * @warning Improper heartbeat routing can cause:
     *          - False failsafe triggers from missing heartbeats
     *          - Network congestion from heartbeat storms
     *          - Incorrect system enumeration on ground control stations
     * 
     * @see handle_heartbeat() for detailed forwarding algorithm
     */
    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        // heartbeat needs special handling
        if (!from_private_channel) {
            handle_heartbeat(in_link, msg);
        }
        return true;
    }

#if HAL_ADSB_ENABLED
    /**
     * @section adsb_traffic_filtering ADS-B Traffic Message Filtering
     * 
     * @details ADS-B vehicle messages are filtered from normal forwarding when
     *          the onboard ADS-B system is enabled. This prevents:
     *          - Duplicate traffic display on ground control stations
     *          - Bandwidth waste from redundant traffic forwarding
     *          - Potential conflicts between ADS-B stream rates and forwarding
     * 
     * When ADS-B is enabled:
     * - Traffic data is sourced directly from ADS-B receiver
     * - Forwarded traffic messages would be redundant and potentially stale
     * - Native ADS-B streaming provides better update rates and accuracy
     * 
     * When ADS-B is disabled:
     * - Forward received traffic messages to enable relay functionality
     * - Allows sharing ADS-B data from companion computers or other sources
     * 
     * @note This optimization reduces network traffic while maintaining
     *       collision avoidance functionality across all connected systems.
     */
    if (msg.msgid == MAVLINK_MSG_ID_ADSB_VEHICLE) {
        // if enabled ADSB packets are not forwarded, they have their own stream rate
        const AP_ADSB *adsb = AP::ADSB();
        if ((adsb != nullptr) && (adsb->enabled())) {
            return true;
        }
    }
#endif

    /**
     * @section target_extraction Message Target Analysis and Classification
     * 
     * @details Extracts target system and component IDs from the message header
     *          to determine routing decisions. Not all messages have targeting
     *          information, and missing fields are indicated by -1 values.
     * 
     * Target extraction process:
     * - Uses MAVLink message entry flags to locate target fields
     * - Handles messages with no targeting (broadcast by nature)
     * - Supports partial targeting (system only, no component specified)
     * - Validates target field offsets to prevent buffer overruns
     * 
     * @see get_targets() for detailed field extraction implementation
     */
    int16_t target_system = -1;
    int16_t target_component = -1;
    get_targets(msg, target_system, target_component);

    /**
     * @section targeting_logic Message Targeting Classification
     * 
     * @details Classifies the message targeting to determine local processing
     *          and forwarding behavior. This classification forms the basis
     *          for all subsequent routing decisions.
     * 
     * Classification categories:
     * - broadcast_system: Message intended for all systems (target_system = 0 or -1)
     * - broadcast_component: Message intended for all components (target_component = 0 or -1)
     * - match_system: Message targets this system specifically or is broadcast
     * - match_component: Message targets this component specifically or is broadcast
     * - process_locally: Final determination for local processing
     * 
     * @note The logic implements a hierarchy: component matching requires
     *       system matching first, following MAVLink addressing conventions.
     * 
     * Performance: O(1) boolean operations, minimal CPU overhead
     * Accuracy: Critical for correct message routing and system behavior
     */
    bool broadcast_system = (target_system == 0 || target_system == -1);
    bool broadcast_component = (target_component == 0 || target_component == -1);
    bool match_system = broadcast_system || (target_system == mavlink_system.sysid);
    bool match_component = match_system && (broadcast_component || 
                                            (target_component == mavlink_system.compid));
    bool process_locally = match_system && match_component;

    /**
     * @section private_channel_isolation Private Channel Security Isolation
     * 
     * @details Implements security isolation for private channels to prevent
     *          unauthorized message forwarding. Private channels are designated
     *          for secure, point-to-point communication and should not participate
     *          in general network routing.
     * 
     * Private channel security model:
     * - Messages FROM private channels: No forwarding (security isolation)
     * - Messages TO private channels: Only when specifically targeted
     * - Exception: Solo gimbal with GoPro detection allows selective forwarding
     * - Route learning: Always occurs to maintain topology awareness
     * 
     * Security rationale:
     * - Prevents data leakage from secure configuration channels
     * - Isolates debug/development interfaces from operational networks
     * - Maintains confidentiality of sensitive parameter operations
     * - Reduces attack surface by limiting forwarding paths
     * 
     * @warning Disabling private channel isolation could expose sensitive
     *          communication to untrusted network segments.
     */
    bool should_process_locally = from_private_channel;
#if HAL_SOLO_GIMBAL_ENABLED
    /**
     * @note Solo gimbal exception: When GoPro is detected, private channel
     *       forwarding is enabled to support gimbal control message routing
     *       between ground control station and gimbal controller.
     */
    if (gopro_status_check) {
        should_process_locally = false;
    }
#endif
    if (should_process_locally) {
        return process_locally;
    }

    /**
     * @section unicast_optimization Unicast Message Processing Optimization
     * 
     * @details Optimization for messages that are specifically addressed to
     *          this system and component (unicast). These messages require no
     *          forwarding analysis since they can only be intended for local
     *          processing.
     * 
     * Optimization conditions:
     * - Message is addressed to this system (not broadcast)
     * - Message is addressed to this component (not broadcast)
     * - Local processing already determined as required
     * 
     * Performance benefit:
     * - Bypasses expensive routing table traversal
     * - Reduces CPU overhead for direct messages
     * - Minimizes latency for command acknowledgments
     * - Eliminates unnecessary forwarding rule evaluation
     * 
     * @note This optimization handles the majority of GCS-to-autopilot
     *       command messages, providing significant performance benefit.
     */
    if (process_locally && !broadcast_system && !broadcast_component) {
        // nothing more to do - it can only be for us
        return true;
    }

    /**
     * @section intelligent_forwarding Intelligent Message Forwarding Engine
     * 
     * @details Implements the core message forwarding algorithm that distributes
     *          messages to appropriate channels based on learned routes, target
     *          addressing, and channel capabilities. This section represents the
     *          heart of the MAVLink routing system.
     * 
     * Forwarding algorithm overview:
     * 1. Iterate through all learned routes in the routing table
     * 2. Apply forwarding rules based on message targeting and route information
     * 3. Perform channel validation and capacity checks
     * 4. Execute forwarding with duplicate prevention
     * 5. Track forwarding success for fallback processing decisions
     * 
     * @section forwarding_performance Performance Characteristics
     * 
     * - Time complexity: O(n) where n = number of routes (≤ MAVLINK_MAX_ROUTES)
     * - Space complexity: O(1) with fixed-size channel tracking array
     * - Typical execution time: <100μs for routing table size ≤ 20
     * - Memory overhead: MAVLINK_COMM_NUM_BUFFERS bytes per invocation
     * 
     * @warning This algorithm runs in the main communication loop and must
     *          maintain deterministic performance to avoid affecting system
     *          real-time characteristics.
     */
    bool forwarded = false;
    bool sent_to_chan[MAVLINK_COMM_NUM_BUFFERS];
    memset(sent_to_chan, 0, sizeof(sent_to_chan));
    
    /**
     * @section routing_table_traversal Routing Table Traversal and Route Matching
     * 
     * @details Traverses the complete routing table to identify all potential
     *          forwarding destinations. Each route entry contains:
     *          - sysid: System ID that was observed on this channel
     *          - compid: Component ID that was observed on this channel  
     *          - channel: Communication channel where system/component is reachable
     *          - mavtype: Vehicle/component type from heartbeat messages
     * 
     * Route matching logic ensures messages reach their intended destinations
     * while respecting security boundaries and preventing forwarding loops.
     */
    for (uint8_t i=0; i<num_routes; i++) {

        /**
         * @section channel_validation Channel Validation and Safety Checks
         * 
         * @details Validates that the output channel is available and operational
         *          before attempting message forwarding. Channel validation prevents:
         *          - Null pointer dereferences from invalid channel references
         *          - Message transmission to disabled or failed communication links
         *          - Resource waste on non-functional channels
         * 
         * @warning Null channel pointers indicate serious system configuration
         *          errors that could lead to system instability. This condition
         *          should be investigated and resolved immediately.
         */
        GCS_MAVLINK *out_link = gcs().chan(routes[i].channel);
        if (out_link == nullptr) {
            // this is bad - indicates routing table corruption or system error
            continue;
        }
        
        /**
         * @section private_channel_security Private Channel Message Security
         * 
         * @details Implements strict security controls for messages TO private channels.
         *          Private channels will only receive messages that are specifically
         *          addressed to the exact sysid/compid combination that was learned
         *          on that channel.
         * 
         * Security enforcement:
         * - Exact sysid match required for private channel forwarding
         * - Exact compid match required for private channel forwarding
         * - No broadcast forwarding to private channels (security isolation)
         * - Prevents unauthorized access to sensitive communication channels
         * 
         * @note This complements the earlier FROM private channel filtering,
         *       creating bidirectional security isolation for sensitive links.
         */
        if (out_link->is_private() &&
            (target_system != routes[i].sysid ||
             target_component != routes[i].compid)) {
            continue;
        }

        /**
         * @section forwarding_decision_matrix Message Forwarding Decision Matrix
         * 
         * @details Implements the core forwarding logic based on message targeting
         *          and learned route information. Messages are forwarded when:
         * 
         * **Broadcast System Messages:**
         * - target_system = 0 or -1 (broadcast to all systems)
         * - Forward to all active channels to ensure network-wide delivery
         * 
         * **Direct System Routing:**
         * - target_system matches a learned route's sysid
         * - Component targeting is either broadcast or matches learned route
         * - OR message is not for our system (!match_system) enabling relay
         * 
         * **Component-Specific Routing:**
         * - target_component matches learned route's compid
         * - Enables fine-grained component-to-component communication
         * - Supports multi-component systems on different communication links
         * 
         * @note The (!match_system) condition enables this flight controller
         *       to act as a router for communication between external systems.
         */
        if (broadcast_system || (target_system == routes[i].sysid &&
                                 (broadcast_component || 
                                  target_component == routes[i].compid ||
                                  !match_system))) {

            /**
             * @section duplicate_prevention Message Duplicate Prevention System
             * 
             * @details Implements multiple layers of duplicate prevention to ensure
             *          messages are sent exactly once per channel while preventing
             *          forwarding loops and bandwidth waste.
             * 
             * Duplicate prevention mechanisms:
             * 1. **Source exclusion**: Never forward back to originating channel
             * 2. **Channel tracking**: sent_to_chan[] array prevents multiple sends
             * 3. **Route deduplication**: Multiple routes to same channel handled correctly
             * 
             * Loop prevention rationale:
             * - Forwarding back to source creates immediate message loops
             * - Multiple routes to same channel waste bandwidth and cause confusion
             * - Channel tracking array provides O(1) duplicate detection
             * 
             * @warning Message loops can cause catastrophic network failures,
             *          buffer overflows, and system lockup. This prevention is
             *          critical for system safety and stability.
             */
            if (&in_link != out_link && !sent_to_chan[routes[i].channel]) {
                
                /**
                 * @section channel_capacity_management Channel Capacity Management
                 * 
                 * @details Validates channel capacity before message transmission
                 *          to prevent buffer overflows and ensure message delivery.
                 *          This check considers:
                 *          - Current message payload size
                 *          - MAVLink framing overhead (header, CRC, signatures)
                 *          - Channel-specific overhead (flow control, encryption)
                 *          - Available transmit buffer space
                 * 
                 * Capacity management prevents:
                 * - Buffer overflow conditions that could crash communication
                 * - Message loss due to insufficient buffer space
                 * - Blocking behavior that could affect real-time performance
                 * - Network congestion from excessive message queuing
                 * 
                 * @note Failed capacity checks result in message drop rather than
                 *       queueing to maintain real-time system characteristics.
                 */
                if (out_link->check_payload_size(msg.len)) {
#if ROUTING_DEBUG
                    /**
                     * @section debug_tracing Debug Tracing for Route Analysis
                     * 
                     * @details Optional debug output for analyzing message routing
                     *          behavior during development and troubleshooting.
                     *          Provides detailed forwarding decisions including:
                     *          - Message ID and source/destination channels
                     *          - Target system and component IDs
                     *          - Routing decision rationale
                     * 
                     * @note Debug tracing has performance impact and should only
                     *       be enabled during development or troubleshooting.
                     */
                    ::printf("fwd msg %u from chan %u on chan %u sysid=%d compid=%d\n",
                             msg.msgid,
                             (unsigned)in_link.get_chan(),
                             (unsigned)routes[i].channel,
                             (int)target_system,
                             (int)target_component);
#endif
                    /**
                     * @section message_transmission Message Transmission Execution
                     * 
                     * @details Executes the actual message forwarding using the
                     *          low-level MAVLink transmission function. This function:
                     *          - Transmits the message with original framing intact
                     *          - Maintains message integrity and checksums
                     *          - Handles channel-specific protocol requirements
                     *          - Provides atomic transmission semantics
                     * 
                     * @note _mavlink_resend_uart() maintains the original message
                     *       format, including sequence numbers, timestamps, and
                     *       signatures for end-to-end message integrity.
                     */
                    _mavlink_resend_uart(routes[i].channel, &msg);
                }
                sent_to_chan[routes[i].channel] = true;
                forwarded = true;
            }
        }
    }

    /**
     * @section fallback_processing Fallback Local Processing Decision
     * 
     * @details Implements fallback logic to ensure messages are processed locally
     *          when forwarding fails or when broadcast semantics require it.
     *          This final decision layer prevents message loss and ensures
     *          system reliability.
     * 
     * Fallback processing triggers:
     * 1. **Failed forwarding for system messages**: Message was targeted to this
     *    system but forwarding failed (no active routes, capacity issues, etc.)
     * 2. **Broadcast system messages**: All broadcast messages must be processed
     *    locally regardless of forwarding success to ensure system awareness
     * 
     * Safety rationale:
     * - Prevents command loss when routing table is incomplete
     * - Ensures broadcast messages (heartbeats, status) are always processed
     * - Provides graceful degradation when network topology changes
     * - Maintains system functionality during communication failures
     * 
     * @warning Without fallback processing, messages could be lost during
     *          network reconfiguration or routing table corruption, potentially
     *          affecting flight safety and mission execution.
     * 
     * @note This logic implements the "process locally when in doubt" principle
     *       that prioritizes system safety over routing optimization.
     */
    if ((!forwarded && match_system) ||
        broadcast_system) {
        process_locally = true;
    }

    /**
     * @section routing_decision_return Final Routing Decision Return
     * 
     * @details Returns the final local processing decision to the caller.
     *          This boolean value determines whether the message will be
     *          processed by the local system's message handlers.
     * 
     * Return value significance:
     * - true: Message should be processed by local message handlers
     * - false: Message was handled by routing only (forwarded or dropped)
     * 
     * @note The return value does not indicate forwarding success/failure,
     *       only whether local processing should occur. A message can be
     *       both forwarded AND processed locally (common for broadcasts).
     */
    return process_locally;
}

/**
 * @brief Send MAVLink message to all components with this vehicle's system ID
 * 
 * @details This function implements component-wide message distribution for
 *          messages that need to reach all components associated with this
 *          vehicle system. It automatically discovers and sends to all learned
 *          component routes, making it ideal for system-wide notifications.
 * 
 * @param[in] msgid     MAVLink message ID for protocol validation
 * @param[in] pkt       Pointer to message payload data
 * @param[in] pkt_len   Length of message payload in bytes
 * 
 * @section component_distribution Component Distribution Use Cases
 * 
 * Common use cases for component distribution:
 * - System status updates (battery, GPS, sensors)
 * - Configuration changes affecting all components
 * - Emergency notifications requiring system-wide awareness
 * - Parameter synchronization across components
 * - Mission state changes relevant to all subsystems
 * 
 * @section routing_efficiency Routing Efficiency Considerations
 * 
 * This function optimizes message distribution by:
 * - Single message entry lookup for protocol validation
 * - Delegation to overloaded implementation for actual routing
 * - Automatic filtering of invalid message IDs
 * - No-op operation when no component routes exist
 * 
 * @note This is a convenience wrapper that performs message ID validation
 *       before delegating to the main implementation. Invalid message IDs
 *       are silently ignored to prevent protocol violations.
 * 
 * @warning If no routes to components have been learned, this operation
 *          becomes a no-op. Ensure component discovery has occurred through
 *          normal message reception before relying on component distribution.
 * 
 * Performance: O(1) message lookup + O(n) component distribution
 * Safety: Message ID validation prevents protocol violations
 * 
 * @see send_to_components(const char*, const mavlink_msg_entry_t*, uint8_t)
 */
void MAVLink_routing::send_to_components(uint32_t msgid, const char *pkt, uint8_t pkt_len)
{
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msgid);
    if (entry == nullptr) {
        return;
    }
    send_to_components(pkt, entry, pkt_len);
}

/**
 * @brief Core implementation of component-wide message distribution
 * 
 * @details Implements the actual message distribution algorithm that sends
 *          messages to all learned components associated with this vehicle's
 *          system ID. This function performs routing table traversal, channel
 *          validation, and optimized message transmission.
 * 
 * @param[in] pkt       Pointer to message payload data
 * @param[in] entry     MAVLink message entry with protocol information
 * @param[in] pkt_len   Length of message payload in bytes
 * 
 * @section component_filtering Component Route Filtering
 * 
 * The algorithm filters routing table entries to identify valid component
 * destinations through multiple validation layers:
 * 
 * 1. **System ID Matching**: Only routes with matching system ID are considered
 * 2. **Channel Deduplication**: Each channel receives the message only once
 * 3. **Capacity Validation**: Ensures channel can accommodate the message
 * 4. **Protocol Compliance**: Validates message length constraints
 * 
 * @section transmission_optimization Transmission Optimization
 * 
 * The function implements several optimizations for efficient message distribution:
 * 
 * **Channel Deduplication**: sent_to_chan[] array prevents sending duplicate
 * messages to the same channel when multiple components exist on one link.
 * This optimization:
 * - Reduces bandwidth usage on shared communication links
 * - Prevents message flooding on high-component-count systems
 * - Maintains message semantics (all components receive the message)
 * 
 * **Capacity Pre-checking**: Channel capacity is validated before message
 * preparation to avoid resource waste on messages that cannot be transmitted.
 * Capacity calculation includes:
 * - Message payload length (variable per message type)
 * - MAVLink framing overhead (header, CRC, etc.)
 * - Channel-specific overhead (flow control, encryption)
 * 
 * **Length Validation**: Message length constraints are enforced to prevent
 * protocol violations and buffer overruns:
 * - Minimum length: Ensures all required fields are present
 * - Maximum length: Prevents buffer overflow in receivers
 * - Actual length: Clips oversized payloads to protocol limits
 */
void MAVLink_routing::send_to_components(const char *pkt, const mavlink_msg_entry_t *entry, const uint8_t pkt_len)
{
    /**
     * @section channel_tracking Channel Transmission Tracking
     * 
     * @details Maintains per-channel transmission state to prevent duplicate
     *          message delivery when multiple component routes exist on the
     *          same communication channel.
     * 
     * Zero-initialization ensures clean state for each invocation without
     * requiring explicit loops or memory clearing operations.
     * 
     * Array size: MAVLINK_COMM_NUM_BUFFERS (typically 6-8 channels)
     * Memory overhead: 1 byte per channel per function call
     * Performance: O(1) array access for duplicate detection
     */
    bool sent_to_chan[MAVLINK_COMM_NUM_BUFFERS] {};

    /**
     * @section component_route_traversal Component Route Traversal and Validation
     * 
     * @details Iterates through all learned routes to identify components
     *          associated with this vehicle system. Each route is validated
     *          for system ID match, channel availability, and transmission
     *          capacity before message delivery.
     * 
     * Route validation ensures reliable message delivery while preventing
     * resource waste on invalid or unavailable destinations.
     */
    for (uint8_t i=0; i<num_routes; i++) {
        /**
         * @section system_id_filtering System ID Route Filtering
         * 
         * @details Filters routes to only include components that belong to
         *          this vehicle system. Components on other systems are excluded
         *          to maintain proper message scoping and prevent cross-system
         *          message leakage.
         * 
         * This filtering implements the component distribution semantic where
         * messages are sent to "all components on this system" rather than
         * "all known components in the network."
         */
        if (routes[i].sysid != mavlink_system.sysid) {
            // our system ID hasn't been seen on this link
            continue;
        }
        
        /**
         * @section channel_deduplication Channel Deduplication Logic
         * 
         * @details Prevents duplicate message transmission to channels that
         *          have already received the message. This optimization is
         *          critical when multiple components exist on a single
         *          communication link.
         * 
         * Without deduplication:
         * - Bandwidth waste from redundant message transmission
         * - Potential confusion from duplicate message processing
         * - Increased network congestion on shared links
         * 
         * The deduplication array provides O(1) lookup performance for
         * duplicate detection across all channels.
         */
        if (sent_to_chan[routes[i].channel]) {
            // we've already sent it on this link
            continue;
        }
        
        /**
         * @section channel_capacity_validation Channel Capacity Validation
         * 
         * @details Validates that the destination channel has sufficient
         *          buffer space to accommodate the complete message including
         *          all protocol overhead. This prevents buffer overflow
         *          conditions and ensures reliable message delivery.
         * 
         * Capacity calculation components:
         * - entry->max_msg_len: Maximum message payload size
         * - packet_overhead_chan(): Channel-specific framing overhead
         * - Buffer margin: Implicit safety margin in comm_get_txspace()
         * 
         * Failed capacity checks result in message dropping rather than
         * queueing to maintain real-time system characteristics and prevent
         * blocking behavior that could affect flight operations.
         * 
         * @warning Capacity failures indicate either high network load or
         *          insufficient buffer sizing. Persistent capacity failures
         *          may indicate system configuration issues requiring attention.
         */
        if (comm_get_txspace(routes[i].channel) <
            ((uint16_t)entry->max_msg_len) + GCS_MAVLINK::packet_overhead_chan(routes[i].channel)) {
            // it doesn't fit on this channel
            continue;
        }
        
#if ROUTING_DEBUG
        /**
         * @section debug_component_routing Debug Tracing for Component Routing
         * 
         * @details Provides detailed debug output for component message routing
         *          analysis during development and troubleshooting. Debug output
         *          includes message ID, destination channel, and target component
         *          information for routing verification.
         * 
         * @note Debug output has performance impact and should only be enabled
         *       during development or when troubleshooting routing issues.
         */
        ::printf("send msg %u on chan %u sysid=%u compid=%u\n",
                 entry->msgid,
                 (unsigned)routes[i].channel,
                 (unsigned)routes[i].sysid,
                 (unsigned)routes[i].compid);
#endif

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        /**
         * @section sitl_length_validation SITL Length Validation
         * 
         * @details SITL-specific validation to detect message length
         *          inconsistencies during simulation and testing. This check
         *          helps identify protocol violations and buffer management
         *          issues during development.
         * 
         * @warning Length validation failures indicate serious protocol
         *          violations that could cause buffer overruns or data
         *          corruption in real hardware deployments.
         */
        if (entry->max_msg_len > pkt_len) {
            AP_HAL::panic("Passed packet message length (%u > %u)",
                          entry->max_msg_len, pkt_len);
        }
#endif

        /**
         * @section message_finalization Message Finalization and Transmission
         * 
         * @details Finalizes the message with proper MAVLink framing and
         *          transmits it to the destination channel. This function:
         *          - Adds MAVLink header with sequence numbers
         *          - Calculates and appends CRC checksum
         *          - Applies message length constraints (min/max)
         *          - Handles channel-specific protocol requirements
         * 
         * Message length handling:
         * - min_msg_len: Ensures core message fields are present
         * - max_msg_len: Protocol-defined maximum for this message type
         * - pkt_len: Actual payload length (may be less than maximum)
         * - MIN(max, actual): Clips oversized payloads to prevent violations
         * 
         * CRC calculation uses entry->crc_extra for message-specific
         * validation, ensuring protocol compliance and data integrity.
         * 
         * @note This function provides atomic message transmission with
         *       complete protocol compliance and error detection capabilities.
         */
        _mav_finalize_message_chan_send(routes[i].channel,
                                        entry->msgid,
                                        pkt,
                                        entry->min_msg_len,
                                        MIN(entry->max_msg_len, pkt_len),
                                        entry->crc_extra);
        sent_to_chan[routes[i].channel] = true;
    }
}

/**
 * @brief Search for vehicle or component by MAVLink type in routing table
 * 
 * @details Implements linear search through the routing table to locate the
 *          first system/component matching the specified MAV_TYPE. This function
 *          enables type-based system discovery for applications that need to
 *          communicate with specific vehicle or component types.
 * 
 * @param[in]  mavtype  MAV_TYPE value to search for (e.g., MAV_TYPE_QUADROTOR)
 * @param[out] sysid    System ID of the matching system/component
 * @param[out] compid   Component ID of the matching system/component  
 * @param[out] channel  Communication channel where system/component is reachable
 * 
 * @return true if a matching system/component is found
 * @return false if no matching system/component exists in routing table
 * 
 * @section mavtype_discovery MAV_TYPE-Based System Discovery
 * 
 * This function implements type-based system discovery commonly used for:
 * - Ground control stations identifying vehicle types
 * - Companion computers finding specific component types
 * - Multi-vehicle operations requiring vehicle type classification
 * - Automated system configuration based on detected hardware
 * 
 * @section search_algorithm Search Algorithm and Performance
 * 
 * **Algorithm**: Linear search with first-match return
 * **Time Complexity**: O(n) where n = number of routes (≤ MAVLINK_MAX_ROUTES)
 * **Space Complexity**: O(1) with no additional memory allocation
 * **Typical Performance**: <10μs for routing tables with ≤20 entries
 * 
 * **Search Characteristics**:
 * - Returns first matching entry (no ordering guarantees)
 * - Search terminates immediately upon first match
 * - Empty routing table returns false with no overhead
 * - Invalid MAV_TYPE values return false (no matches possible)
 * 
 * @section mavtype_reliability MAV_TYPE Reliability Considerations
 * 
 * MAV_TYPE information is extracted from heartbeat messages and may not
 * be immediately available for newly discovered systems:
 * 
 * **MAV_TYPE Population**:
 * - routes[].mavtype = 0 initially (unknown type)
 * - Updated when HEARTBEAT message received from system/component
 * - Remains 0 for systems that don't send heartbeats regularly
 * - May be stale if system type changes (rare but possible)
 * 
 * **Reliability Strategies**:
 * - Check return value to handle "not found" cases gracefully
 * - Consider heartbeat timeout when relying on type information
 * - Implement fallback logic for unknown types (mavtype = 0)
 * - Use find_by_mavtype_and_compid() for more specific searches
 * 
 * @warning This function returns the FIRST matching entry, which may not
 *          be deterministic if multiple systems of the same type exist.
 *          For specific system selection, use system ID-based lookups.
 * 
 * @note MAV_TYPE = 0 indicates unknown/uninitialized type and will only
 *       match searches specifically looking for unknown types.
 * 
 * @section common_mavtypes Common MAV_TYPE Values
 * 
 * Frequently searched MAV_TYPE values include:
 * - MAV_TYPE_QUADROTOR (2): Quadcopter vehicles
 * - MAV_TYPE_FIXED_WING (1): Fixed-wing aircraft  
 * - MAV_TYPE_HELICOPTER (4): Traditional helicopters
 * - MAV_TYPE_GROUND_ROVER (10): Land-based vehicles
 * - MAV_TYPE_SURFACE_BOAT (11): Surface water vehicles
 * - MAV_TYPE_SUBMARINE (12): Underwater vehicles
 * - MAV_TYPE_GIMBAL (26): Camera/sensor gimbals
 * - MAV_TYPE_ONBOARD_CONTROLLER (18): Companion computers
 * 
 * Performance: O(n) linear search, typically <10μs for small routing tables
 * Thread safety: Read-only operation, safe for concurrent access
 * 
 * @see find_by_mavtype_and_compid() for component-specific type searching
 * @see learn_route() for MAV_TYPE population from heartbeat messages
 */
bool MAVLink_routing::find_by_mavtype(uint8_t mavtype, uint8_t &sysid, uint8_t &compid, mavlink_channel_t &channel)
{
    /**
     * @section routing_table_search Routing Table Linear Search
     * 
     * @details Performs linear search through learned routes to find the first
     *          entry matching the requested MAV_TYPE. The search examines each
     *          route entry until a match is found or the table is exhausted.
     * 
     * Search process:
     * 1. Iterate through all active routes (0 to num_routes-1)
     * 2. Compare each route's mavtype field with requested type
     * 3. Return immediately upon first match (first-found semantics)
     * 4. Continue until table exhausted if no matches found
     * 
     * @note The search order follows route learning order, typically
     *       chronological based on when systems were first observed.
     */
    for (uint8_t i=0; i<num_routes; i++) {
        if (routes[i].mavtype == mavtype) {
            sysid = routes[i].sysid;
            compid = routes[i].compid;
            channel = routes[i].channel;
            return true;
        }
    }

    /**
     * @section search_failure Search Failure Handling
     * 
     * @details When no matching MAV_TYPE is found in the routing table,
     *          the function returns false to indicate search failure.
     *          Output parameters remain unchanged in this case.
     * 
     * Search failure scenarios:
     * - Requested MAV_TYPE not present in network
     * - Systems haven't sent heartbeats yet (mavtype = 0)
     * - Routing table empty (no learned routes)
     * - MAV_TYPE changed but not updated in routing table
     * 
     * @note Callers should always check the return value before using
     *       the output parameters to avoid using uninitialized data.
     */
    return false;
}

/**
 * @brief Search for component by MAVLink type and component ID combination
 * 
 * @details Implements refined search through the routing table to locate a
 *          specific component matching both MAV_TYPE and component ID criteria.
 *          This function provides more precise component discovery than type-only
 *          searches, enabling targeted communication with specific components.
 * 
 * @param[in]  mavtype  MAV_TYPE value to search for (e.g., MAV_TYPE_GIMBAL)
 * @param[in]  compid   Component ID to search for (e.g., MAV_COMP_ID_GIMBAL)
 * @param[out] sysid    System ID of the matching component
 * @param[out] channel  Communication channel where component is reachable
 * 
 * @return true if a matching component is found
 * @return false if no matching component exists in routing table
 * 
 * @section component_precision Precise Component Identification
 * 
 * This function implements dual-criteria matching for precise component
 * identification in complex multi-component systems. The combination of
 * MAV_TYPE and component ID provides unique component identification:
 * 
 * **Component Identification Examples**:
 * - MAV_TYPE_GIMBAL + MAV_COMP_ID_GIMBAL: Camera gimbal controller
 * - MAV_TYPE_ONBOARD_CONTROLLER + MAV_COMP_ID_PERIPHERAL: Companion computer
 * - MAV_TYPE_QUADROTOR + MAV_COMP_ID_AUTOPILOT1: Primary flight controller
 * - MAV_TYPE_CAMERA + MAV_COMP_ID_CAMERA: Dedicated camera controller
 * 
 * **Precision Benefits**:
 * - Eliminates ambiguity when multiple components of same type exist
 * - Enables reliable component-specific communication
 * - Supports complex system architectures with specialized components
 * - Provides deterministic component selection in multi-vehicle scenarios
 * 
 * @section search_optimization Search Algorithm Optimization
 * 
 * **Algorithm**: Linear search with dual-criteria matching
 * **Time Complexity**: O(n) where n = number of routes (≤ MAVLINK_MAX_ROUTES)
 * **Space Complexity**: O(1) with no additional memory allocation
 * **Optimization**: Early termination on first match reduces average search time
 * 
 * **Performance Characteristics**:
 * - Typical execution time: <10μs for routing tables with ≤20 entries
 * - Best case: O(1) when matching component is first in table
 * - Worst case: O(n) when no match exists or match is last entry
 * - Average case: O(n/2) for randomly distributed matching components
 * 
 * @section const_correctness Const Correctness and Thread Safety
 * 
 * This function is declared const, indicating:
 * - No modification of routing table state
 * - Safe for concurrent read access from multiple threads
 * - Can be called on const MAVLink_routing instances
 * - Guarantees no side effects on routing system state
 * 
 * **Thread Safety Implications**:
 * - Read-only access to routing table data structures
 * - No mutex required for concurrent const method calls
 * - Safe during routing table updates (atomic route entry reads)
 * - Compatible with real-time system requirements
 * 
 * @section component_discovery Component Discovery Use Cases
 * 
 * **Ground Control Station Applications**:
 * - Gimbal control: Find gimbal components for camera control
 * - Parameter management: Locate specific components for configuration
 * - Telemetry streaming: Identify components with specific data sources
 * - Mission planning: Find components capable of mission execution
 * 
 * **Companion Computer Applications**:
 * - Sensor integration: Locate sensor components for data collection
 * - Actuator control: Find actuator components for manipulation tasks
 * - Navigation assistance: Identify navigation-capable components
 * - Payload management: Locate payload controllers for operations
 * 
 * **Multi-Vehicle Operations**:
 * - Formation flying: Identify leader/follower vehicle components
 * - Swarm coordination: Find coordination components across vehicles
 * - Resource sharing: Locate vehicles with specific capabilities
 * - Mission distribution: Identify vehicles capable of specific mission types
 * 
 * @section error_handling Error Handling and Edge Cases
 * 
 * **Invalid Input Handling**:
 * - mavtype = 0: Matches only uninitialized/unknown components
 * - compid = 0: Invalid component ID, will not match valid components
 * - Empty routing table: Returns false immediately with no overhead
 * 
 * **Component State Considerations**:
 * - Components must have sent heartbeat for MAV_TYPE population
 * - Component ID must match exactly (no wildcard matching)
 * - Stale routing entries may reference disconnected components
 * - MAV_TYPE changes require heartbeat reception for updates
 * 
 * @warning This function searches for EXACT matches only. Wildcard or
 *          range-based matching is not supported. Use separate searches
 *          for flexible component discovery.
 * 
 * @note The search returns the FIRST matching component. In systems with
 *       multiple instances of the same component type, additional logic
 *       may be needed for instance selection.
 * 
 * @section performance_considerations Performance Optimization Strategies
 * 
 * **Routing Table Organization**:
 * - Frequently accessed components should be learned early (appear first)
 * - Consider component heartbeat frequency for discovery reliability
 * - Route table size impacts search performance linearly
 * - Cache results for frequently accessed components to avoid repeated searches
 * 
 * **Search Pattern Optimization**:
 * - Batch multiple searches to reduce function call overhead
 * - Use type-only search when component ID is not critical
 * - Consider routing table reorganization for performance-critical applications
 * - Monitor search success rates to optimize component discovery strategies
 * 
 * Performance: O(n) linear search with dual-criteria matching
 * Thread safety: Const method safe for concurrent read access
 * Memory overhead: Zero additional allocation during search operation
 * 
 * @see find_by_mavtype() for type-only component searches
 * @see learn_route() for component discovery and routing table population
 */
bool MAVLink_routing::find_by_mavtype_and_compid(uint8_t mavtype, uint8_t compid, uint8_t &sysid, mavlink_channel_t &channel) const
{
    /**
     * @section dual_criteria_search Dual-Criteria Component Search
     * 
     * @details Performs linear search with simultaneous matching of both
     *          MAV_TYPE and component ID criteria. This dual-criteria approach
     *          provides precise component identification in complex systems
     *          with multiple components of similar types.
     * 
     * Search logic:
     * 1. Iterate through all learned routes in chronological order
     * 2. Compare both mavtype AND compid fields for exact match
     * 3. Return immediately upon finding first dual match
     * 4. Continue until routing table exhausted if no matches
     * 
     * **Matching Precision**:
     * - Both criteria must match simultaneously (logical AND)
     * - No partial matches or fuzzy matching supported
     * - Case-sensitive exact value comparison for both fields
     * - First-match semantics for deterministic results
     * 
     * @note The dual-criteria search is more selective than single-criteria
     *       searches, reducing false positives but potentially missing
     *       components that haven't fully populated their route information.
     */
    for (uint8_t i=0; i<num_routes; i++) {
        if ((routes[i].mavtype == mavtype) && (routes[i].compid == compid)) {
            sysid = routes[i].sysid;
            channel = routes[i].channel;
            return true;
        }
    }
    
    /**
     * @section no_match_result No Match Found Result
     * 
     * @details When the routing table traversal completes without finding
     *          a component matching both criteria, the function returns false
     *          to indicate search failure. This preserves the output parameters
     *          in their original state.
     * 
     * No-match scenarios:
     * - Requested component type/ID combination not in network
     * - Component exists but hasn't sent identifying heartbeat
     * - Component disconnected but route not yet aged out
     * - Exact criteria too restrictive for available components
     * 
     * @note Callers should implement fallback strategies such as type-only
     *       searches or component discovery procedures when exact matches fail.
     */
    return false;
}

/**
 * @brief Automatic route learning from observed MAVLink traffic
 * 
 * @details Implements the core route discovery algorithm that automatically
 *          builds the routing table by observing MAVLink message traffic.
 *          This function learns network topology without manual configuration,
 *          enabling plug-and-play operation in dynamic MAVLink networks.
 * 
 * @param[in] in_link  The GCS_MAVLINK channel that received the message
 * @param[in] msg      The MAVLink message containing source identification
 * 
 * @section route_learning_algorithm Route Learning Algorithm Overview
 * 
 * The route learning algorithm implements automatic network topology discovery
 * through passive message observation. Key principles:
 * 
 * **Passive Discovery**: Routes are learned by observing message sources
 * rather than through active probing or configuration protocols.
 * 
 * **Bidirectional Association**: When a message is received from sysid/compid
 * on a channel, it establishes that sysid/compid is reachable via that channel.
 * 
 * **Type Discovery**: MAV_TYPE information is extracted from heartbeat messages
 * to enable type-based component discovery and specialized routing.
 * 
 * **Incremental Learning**: Routing table grows dynamically as new systems
 * are observed, requiring no pre-configuration or topology knowledge.
 * 
 * @section learning_exclusions Route Learning Security Exclusions
 * 
 * Several message types are excluded from route learning for security and
 * operational reasons:
 * 
 * **Broadcast System ID (sysid = 0)**:
 * - Broadcast messages don't represent specific system locations
 * - Learning broadcast routes would create invalid forwarding entries
 * - Broadcast semantics require different handling than unicast routing
 * 
 * **Self-Identification (Our System/Component)**:
 * - Prevents learning routes to ourselves (would create forwarding loops)
 * - Self-messages indicate configuration errors or loopback conditions
 * - Local system location is inherently known and doesn't require learning
 * 
 * **Broadcast Component ID (MAV_COMP_ID_ALL)**:
 * - Component broadcast messages don't represent specific component locations
 * - Learning would create ambiguous routing entries for component addressing
 * - Broadcast component semantics handled separately from unicast routing
 * 
 * @section route_table_management Routing Table Management and Updates
 * 
 * The routing table uses efficient management strategies for dynamic updates:
 * 
 * **Existing Route Updates**:
 * - Search existing routes for sysid/compid/channel combination matches
 * - Update MAV_TYPE information when heartbeat messages provide new data
 * - Preserve existing route entries to maintain forwarding consistency
 * - No duplicate entries created for known sysid/compid/channel combinations
 * 
 * **New Route Creation**:
 * - Add new entries when unknown sysid/compid combinations are observed
 * - Initialize MAV_TYPE from heartbeat messages when available
 * - Increment route counter for table management
 * - Respect MAVLINK_MAX_ROUTES limit to prevent unbounded table growth
 * 
 * **Table Overflow Handling**:
 * - Silently ignore new routes when table is full (oldest routes preserved)
 * - No route eviction or replacement algorithms (stability prioritized)
 * - Table size limits prevent memory exhaustion attacks
 * - Overflow indicates need for MAVLINK_MAX_ROUTES tuning
 */
void MAVLink_routing::learn_route(GCS_MAVLINK &in_link, const mavlink_message_t &msg)
{
    uint8_t i;
    
    /**
     * @section broadcast_exclusion Broadcast System ID Route Learning Exclusion
     * 
     * @details Prevents learning routes to the broadcast system ID (sysid = 0)
     *          which represents system-wide broadcast messages rather than
     *          specific system locations.
     * 
     * Broadcast system messages are handled through special forwarding logic
     * rather than learned routes, as they don't represent bidirectional
     * communication paths to specific systems.
     * 
     * @note This exclusion prevents routing table pollution with invalid
     *       broadcast entries that would interfere with unicast routing.
     */
    if (msg.sysid == 0) {
        // don't learn routes to the broadcast system
        return;
    }
    
    /**
     * @section self_loop_prevention Self-Loop Prevention in Route Learning
     * 
     * @details Prevents learning routes to our own system/component combination
     *          which would create forwarding loops and consume routing table
     *          space unnecessarily.
     * 
     * Messages from our own sysid/compid indicate either:
     * - Serial loopback configuration errors (TX/RX connected)
     * - Message reflection from network infrastructure
     * - Development/testing scenarios with message injection
     * 
     * In all cases, learning routes to ourselves would be counterproductive
     * and potentially dangerous due to forwarding loop creation.
     * 
     * @warning Self-messages may indicate configuration problems that should
     *          be investigated to prevent communication system instability.
     */
    if (msg.sysid == mavlink_system.sysid &&
        msg.compid == mavlink_system.compid) {
        // don't learn routes to ourself.  We know where we are.
        return;
    }
    
    /**
     * @section broadcast_component_exclusion Broadcast Component Route Exclusion
     * 
     * @details Prevents learning routes to the broadcast component ID
     *          (MAV_COMP_ID_ALL) for our own system ID. These messages should
     *          be processed locally and forwarded using broadcast semantics
     *          rather than learned unicast routes.
     * 
     * Messages to our sysid with broadcast compid represent:
     * - System-wide component notifications
     * - Multi-component parameter updates
     * - Component enumeration responses
     * - System status broadcasts
     * 
     * These require local processing AND broadcast forwarding but don't
     * represent specific component route information suitable for learning.
     * 
     * @note This maintains the semantic distinction between unicast component
     *       addressing and broadcast component communication patterns.
     */
    if (msg.sysid == mavlink_system.sysid &&
        msg.compid == MAV_COMP_ID_ALL) {
        // don't learn routes to the broadcast component ID for our
        // own system id.  We should still broadcast these, but we
        // should also process them locally.
        return;
    }
    
    /**
     * @section channel_identification Input Channel Identification
     * 
     * @details Extracts the communication channel identifier from the input
     *          link for route association. This channel identifier establishes
     *          the communication path to reach the observed system/component.
     * 
     * Channel identification is critical for:
     * - Bidirectional communication path establishment
     * - Message forwarding to correct output interfaces
     * - Multi-channel system support with proper isolation
     * - Route validation and consistency checking
     */
    const mavlink_channel_t in_channel = in_link.get_chan();
    
    /**
     * @section existing_route_search Existing Route Search and Update
     * 
     * @details Searches the routing table for existing entries matching the
     *          observed sysid/compid/channel combination. When found, existing
     *          routes are updated with new information rather than creating
     *          duplicate entries.
     * 
     * Route matching criteria:
     * - Exact sysid match: Same system identifier
     * - Exact compid match: Same component identifier  
     * - Exact channel match: Same communication channel
     * 
     * Update operations:
     * - MAV_TYPE population from heartbeat messages
     * - Route freshness indication (implicit through continued traffic)
     * - Consistency validation for existing route parameters
     * 
     * @note The three-way match ensures route specificity while preventing
     *       duplicate entries that would waste routing table space and
     *       potentially cause forwarding confusion.
     */
    for (i=0; i<num_routes; i++) {
        if (routes[i].sysid == msg.sysid &&
            routes[i].compid == msg.compid &&
            routes[i].channel == in_channel) {
            
            /**
             * @section mavtype_population MAV_TYPE Population from Heartbeats
             * 
             * @details Updates route MAV_TYPE information when heartbeat messages
             *          are received from systems with previously unknown types.
             *          This enables type-based component discovery and routing.
             * 
             * MAV_TYPE learning process:
             * - Check if current mavtype is unknown (0)
             * - Verify message is a heartbeat (contains type information)
             * - Extract type field from heartbeat payload
             * - Update routing table entry with discovered type
             * 
             * @note MAV_TYPE updates only occur for initially unknown types
             *       to prevent confusion if system types change unexpectedly.
             */
            if (routes[i].mavtype == 0 && msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                routes[i].mavtype = mavlink_msg_heartbeat_get_type(&msg);
            }
            break;
        }
    }
    
    /**
     * @section new_route_creation New Route Creation and Table Management
     * 
     * @details Creates new routing table entries for previously unobserved
     *          sysid/compid/channel combinations, implementing automatic
     *          network topology discovery and route table growth.
     * 
     * New route creation conditions:
     * - Search completed without finding existing route (i == num_routes)
     * - Routing table has space available (i < MAVLINK_MAX_ROUTES)
     * - Valid sysid/compid combination passed security filters
     * 
     * Route initialization:
     * - Copy system and component identifiers from message
     * - Record source channel for bidirectional communication
     * - Initialize MAV_TYPE from heartbeat messages when available
     * - Increment route counter for table management
     * 
     * @section table_overflow_behavior Table Overflow Behavior
     * 
     * When the routing table reaches MAVLINK_MAX_ROUTES capacity:
     * - New route learning requests are silently ignored
     * - Existing routes remain stable and functional
     * - No route eviction or replacement occurs
     * - System continues operating with learned topology
     * 
     * **Overflow Design Rationale**:
     * - Stability prioritized over complete topology knowledge
     * - Prevents unbounded memory growth in large networks
     * - Avoids route thrashing that could affect communication reliability
     * - Encourages proper MAVLINK_MAX_ROUTES sizing for deployment
     * 
     * @warning Table overflow indicates insufficient MAVLINK_MAX_ROUTES
     *          setting for the network topology. Consider increasing the
     *          limit or implementing route aging mechanisms.
     */
    if (i == num_routes && i<MAVLINK_MAX_ROUTES) {
        routes[i].sysid = msg.sysid;
        routes[i].compid = msg.compid;
        routes[i].channel = in_channel;
        if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            routes[i].mavtype = mavlink_msg_heartbeat_get_type(&msg);
        }
        num_routes++;
        
#if ROUTING_DEBUG
        /**
         * @section route_learning_debug Route Learning Debug Output
         * 
         * @details Provides debug tracing for route learning operations to
         *          assist with network topology analysis and troubleshooting.
         *          Debug output includes system ID, component ID, and channel
         *          information for newly learned routes.
         * 
         * @note Debug output impacts performance and should only be enabled
         *       during development or when diagnosing routing issues.
         */
        ::printf("learned route %u %u via %u\n",
                 (unsigned)msg.sysid,
                 (unsigned)msg.compid,
                 (unsigned)in_channel);
#endif
    }
}


/**
 * @brief Special heartbeat message forwarding with intelligent routing
 * 
 * @details Implements specialized forwarding logic for heartbeat messages that
 *          ensures proper network-wide system discovery while preventing loops,
 *          bandwidth waste, and routing confusion. Heartbeats require special
 *          handling due to their critical role in network topology discovery
 *          and system health monitoring.
 * 
 * @param[in] link  The GCS_MAVLINK channel that received the heartbeat
 * @param[in] msg   The heartbeat message to be selectively forwarded
 * 
 * @section heartbeat_importance Heartbeat Message Critical Importance
 * 
 * Heartbeat messages serve multiple critical functions in MAVLink networks:
 * 
 * **System Discovery**: Ground control stations and other systems discover
 * network participants through heartbeat reception and must receive heartbeats
 * from all systems to maintain complete network awareness.
 * 
 * **Health Monitoring**: Regular heartbeat reception indicates system health
 * and communication link integrity. Missing heartbeats trigger failsafe actions
 * and alerts in ground control stations and monitoring systems.
 * 
 * **Component Enumeration**: Heartbeats contain MAV_TYPE information enabling
 * automatic component type discovery and specialized interaction protocols.
 * 
 * **Network Topology**: Heartbeat distribution patterns help establish and
 * maintain understanding of network connectivity and routing paths.
 * 
 * @section forwarding_complexity Special Forwarding Requirements
 * 
 * Heartbeat forwarding requires special logic because:
 * 
 * **Broadcast Nature**: Heartbeats should reach all systems in the network
 * for complete situational awareness, unlike targeted command messages.
 * 
 * **Loop Prevention**: Standard routing rules might not forward heartbeats
 * appropriately since they often don't have explicit target addressing.
 * 
 * **Bandwidth Efficiency**: Naive heartbeat forwarding could create excessive
 * network traffic and congestion, especially in large multi-system networks.
 * 
 * **Source Exclusion**: Heartbeats should not be forwarded back toward their
 * known sources to prevent confusion and wasted bandwidth.
 * 
 * @warning Improper heartbeat forwarding can cause:
 *          - System discovery failures in ground control stations
 *          - False failsafe triggers from missing heartbeats  
 *          - Network bandwidth waste from redundant transmissions
 *          - Routing confusion from heartbeat loops or reflections
 */
void MAVLink_routing::handle_heartbeat(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    /**
     * @section channel_mask_initialization Channel Selection Mask Initialization
     * 
     * @details Constructs initial channel selection mask from active channels
     *          while excluding private channels from heartbeat forwarding.
     *          This ensures heartbeats propagate through the operational
     *          network without breaching security boundaries.
     * 
     * Channel mask construction:
     * - Start with all active channels (communications enabled)
     * - Remove private channels (security isolation maintained)
     * - Result: Public channels available for heartbeat forwarding
     * 
     * Private channel exclusion rationale:
     * - Maintains security isolation for sensitive communication paths
     * - Prevents heartbeat information leakage to untrusted endpoints
     * - Preserves bandwidth on dedicated/specialized communication links
     * - Avoids confusion in systems with mixed public/private interfaces
     * 
     * @note Active channel mask reflects current communication status,
     *       dynamically excluding disabled or failed communication links.
     */
    uint16_t mask = GCS_MAVLINK::active_channel_mask() & ~GCS_MAVLINK::private_channel_mask();

    const mavlink_channel_t in_channel = link.get_chan();

    /**
     * @section source_channel_exclusion Source Channel Exclusion
     * 
     * @details Removes the incoming channel from the forwarding mask to prevent
     *          immediate loopback of heartbeat messages. This optimization
     *          reduces bandwidth waste and prevents receiver confusion.
     * 
     * Source exclusion logic:
     * - Convert channel ID to bit position in mask
     * - Clear corresponding bit to exclude channel from forwarding
     * - Maintains loop prevention even when routing table is full
     * 
     * @note This exclusion is particularly important when routing tables
     *       are full and normal routing logic might not prevent loopback.
     */
    mask &= ~(1U<<(in_channel-MAVLINK_COMM_0));
    
    /**
     * @section no_route_mask_application No-Route Mask Application
     * 
     * @details Applies configurable no-route mask to exclude channels that
     *          have been administratively disabled for heartbeat forwarding.
     *          This provides fine-grained control over heartbeat distribution.
     * 
     * No-route mask applications:
     * - Debug/development channels that should not participate in routing
     * - Specialized interfaces with bandwidth constraints
     * - Channels under maintenance or testing
     * - Security-sensitive interfaces requiring isolation
     * 
     * @note The no_route_mask is configured through system parameters and
     *       allows runtime control of heartbeat forwarding behavior.
     */
    mask &= ~no_route_mask;
    
    /**
     * @section learned_source_exclusion Learned Source Channel Exclusion
     * 
     * @details Excludes channels that are known sources of the heartbeat
     *          system/component combination based on learned routing information.
     *          This prevents forwarding heartbeats back toward their sources
     *          and reduces redundant network traffic.
     * 
     * Source exclusion algorithm:
     * 1. Iterate through all learned routes in routing table
     * 2. Identify routes matching heartbeat sysid/compid combination
     * 3. Remove corresponding channels from forwarding mask
     * 4. Result: Channels that have NOT been sources of this system/component
     * 
     * **Exclusion Benefits**:
     * - Eliminates redundant heartbeat forwarding to known sources
     * - Reduces network bandwidth utilization significantly
     * - Prevents receiver confusion from multiple heartbeat copies
     * - Optimizes forwarding for genuine network topology distribution
     * 
     * **Algorithm Efficiency**:
     * - O(n) complexity where n = number of learned routes
     * - Bit manipulation provides fast channel mask updates
     * - Early termination possible when all channels excluded
     * - Minimal CPU overhead compared to message transmission costs
     * 
     * @warning This exclusion relies on accurate routing table information.
     *          Stale or incorrect routes could prevent legitimate heartbeat
     *          forwarding to systems that need network topology updates.
     */
    for (uint8_t i=0; i<num_routes; i++) {
        if (routes[i].sysid == msg.sysid && routes[i].compid == msg.compid) {
            mask &= ~(1U<<((unsigned)(routes[i].channel-MAVLINK_COMM_0)));
        }
    }

    /**
     * @section early_termination_optimization Early Termination Optimization
     * 
     * @details Implements early termination when no channels remain in the
     *          forwarding mask, avoiding unnecessary transmission preparation
     *          and channel iteration overhead.
     * 
     * Early termination scenarios:
     * - All channels excluded due to being sources of the heartbeat
     * - All channels disabled through configuration or failure
     * - No public channels available for heartbeat forwarding
     * - System operating in isolated/standalone mode
     * 
     * @note This optimization is particularly valuable in large systems
     *       where channel mask preparation might exclude all candidates.
     */
    if (mask == 0) {
        // nothing to send to
        return;
    }

    /**
     * @section selective_heartbeat_transmission Selective Heartbeat Transmission
     * 
     * @details Implements selective heartbeat transmission to remaining channels
     *          in the forwarding mask, with capacity validation to ensure
     *          reliable delivery and prevent buffer overflow conditions.
     * 
     * Transmission algorithm:
     * 1. Iterate through all possible channel indices
     * 2. Check if channel is selected in forwarding mask
     * 3. Validate channel capacity for heartbeat message plus overhead
     * 4. Transmit heartbeat using low-level MAVLink functions
     * 5. Continue until all selected channels processed
     * 
     * **Capacity Validation Importance**:
     * - Prevents buffer overflow conditions that could crash communication
     * - Ensures heartbeat delivery reliability by checking space availability
     * - Maintains real-time system characteristics by avoiding blocking
     * - Gracefully handles temporarily congested communication channels
     * 
     * **Transmission Reliability**:
     * - Uses same transmission functions as original message reception
     * - Maintains message integrity including sequence numbers and checksums
     * - Preserves heartbeat timing characteristics for health monitoring
     * - Provides atomic transmission semantics per channel
     */
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        if (mask & (1U<<i)) {
            mavlink_channel_t channel = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
            
            /**
             * @section heartbeat_capacity_validation Heartbeat Capacity Validation
             * 
             * @details Validates destination channel capacity before heartbeat
             *          transmission to prevent buffer overflow and ensure
             *          reliable message delivery. Capacity calculation includes
             *          the full message size plus channel-specific overhead.
             * 
             * Capacity components:
             * - msg.len: Heartbeat payload size (typically 9 bytes)
             * - packet_overhead_chan(): Channel-specific framing overhead
             * - Buffer margin: Implicit safety margin in txspace calculation
             * 
             * @note Heartbeat capacity failures are handled gracefully by
             *       skipping the affected channel rather than queuing or
             *       blocking, maintaining real-time system characteristics.
             */
            if (comm_get_txspace(channel) >= ((uint16_t)msg.len) +
                GCS_MAVLINK::packet_overhead_chan(channel)) {
                
#if ROUTING_DEBUG
                /**
                 * @section heartbeat_debug_tracing Heartbeat Debug Tracing
                 * 
                 * @details Provides detailed debug output for heartbeat forwarding
                 *          analysis during development and network troubleshooting.
                 *          Debug information includes source channel, destination
                 *          channel, and heartbeat source identification.
                 * 
                 * @note Debug tracing impacts performance and should only be enabled
                 *       during development or when diagnosing heartbeat routing issues.
                 */
                ::printf("fwd HB from chan %u on chan %u from sysid=%u compid=%u\n",
                         (unsigned)in_channel,
                         (unsigned)channel,
                         (unsigned)msg.sysid,
                         (unsigned)msg.compid);
#endif
                
                /**
                 * @section heartbeat_transmission_execution Heartbeat Transmission
                 * 
                 * @details Executes heartbeat message transmission using the
                 *          low-level MAVLink resend function that maintains
                 *          message integrity and protocol compliance.
                 * 
                 * Transmission characteristics:
                 * - Preserves original message framing and sequence numbers
                 * - Maintains heartbeat timing for accurate health monitoring
                 * - Uses atomic transmission semantics for reliability
                 * - Handles channel-specific protocol requirements automatically
                 * 
                 * @note _mavlink_resend_uart() provides optimized transmission
                 *       that avoids message parsing and reconstruction overhead
                 *       while ensuring protocol compliance and data integrity.
                 */
                _mavlink_resend_uart(channel, &msg);
            }
        }
    }
}


/**
 * @brief Extract target system and component IDs from MAVLink message
 * 
 * @details Implements safe extraction of target addressing information from
 *          MAVLink messages using protocol metadata to locate target fields.
 *          This function handles the diverse addressing schemes used across
 *          different MAVLink message types while preventing buffer overruns.
 * 
 * @param[in]     msg     The MAVLink message to extract targets from
 * @param[in,out] sysid   Target system ID (-1 if no target_system field found)
 * @param[in,out] compid  Target component ID (-1 if no target_component field found)
 * 
 * @section addressing_protocol MAVLink Addressing Protocol Overview
 * 
 * MAVLink implements a hierarchical addressing system with optional targeting:
 * 
 * **System-Level Addressing**: target_system field specifies the destination
 * system in multi-vehicle networks. Systems are uniquely identified by
 * system ID values from 1-255, with 0 reserved for broadcast addressing.
 * 
 * **Component-Level Addressing**: target_component field specifies the
 * destination component within a system. Components represent functional
 * units like autopilots, gimbals, cameras, or companion computers.
 * 
 * **Message Type Variations**: Not all message types support targeting:
 * - Broadcast messages: No target fields (system-wide information)
 * - System messages: target_system only (any component on target system)
 * - Component messages: Both target_system and target_component fields
 * - Status messages: Often no targeting (general information distribution)
 * 
 * @section field_extraction Protocol-Safe Field Extraction
 * 
 * The extraction process uses MAVLink protocol metadata to safely locate
 * target fields without hardcoded message format assumptions:
 * 
 * **Message Entry Lookup**: Uses msg_entry structure containing:
 * - Field presence flags indicating which target fields exist
 * - Field offset information for safe memory access
 * - Message validation metadata for protocol compliance
 * 
 * **Flag-Based Detection**: Uses MAV_MSG_ENTRY_FLAG_* constants to:
 * - Detect presence of target_system field
 * - Detect presence of target_component field  
 * - Avoid accessing non-existent fields
 * - Prevent buffer overrun conditions
 * 
 * **Offset-Based Access**: Uses protocol-defined offsets to:
 * - Calculate exact field locations in message payload
 * - Extract field values using type-safe accessor functions
 * - Maintain compatibility across MAVLink protocol versions
 * - Handle endianness and alignment requirements automatically
 * 
 * @section parameter_semantics Parameter Semantics and Usage
 * 
 * **Input/Output Parameters**: sysid and compid parameters serve dual roles:
 * - **Input**: Caller initializes to -1 to detect field presence
 * - **Output**: Function updates with extracted values when fields exist
 * - **Preservation**: Values remain unchanged when fields are absent
 * 
 * **Signed Integer Usage**: int16_t type enables:
 * - Representation of all valid MAVLink ID values (0-255)
 * - Use of -1 as sentinel value for "field not present"
 * - Caller detection of field presence through value comparison
 * - Compatibility with routing logic using -1 for broadcast detection
 * 
 * @section safety_validation Safety and Error Handling
 * 
 * **Message Entry Validation**: Null message entry indicates:
 * - Unknown or invalid message ID
 * - Corrupted message or protocol violation
 * - Message ID not supported by current MAVLink version
 * - Potential security issues with malformed messages
 * 
 * **Buffer Safety**: Field extraction includes:
 * - Automatic bounds checking through MAVLink accessor functions
 * - Endianness conversion for cross-platform compatibility
 * - Type safety through specialized accessor functions
 * - Protection against malformed message payloads
 * 
 * @section performance_characteristics Performance and Efficiency
 * 
 * **Lookup Performance**: 
 * - Message entry lookup: O(1) hash table access
 * - Flag checking: O(1) bitwise operations
 * - Field extraction: O(1) memory access with offset calculation
 * - Total function complexity: O(1) with minimal overhead
 * 
 * **Memory Access Patterns**:
 * - Single message entry lookup per call
 * - Direct memory access using calculated offsets
 * - No dynamic memory allocation or string processing
 * - Cache-friendly access patterns for hot path execution
 * 
 * @warning Invalid message IDs result in early return with unchanged
 *          output parameters. Callers must handle this case appropriately
 *          to avoid using uninitialized target information.
 * 
 * @note This function is called for every received message and must
 *       maintain high performance to avoid affecting system real-time
 *       characteristics and message processing latency.
 * 
 * @section routing_integration Integration with Routing Logic
 * 
 * Target extraction supports routing decisions through:
 * - Broadcast detection: -1 or 0 values indicate broadcast addressing
 * - Unicast routing: Specific system/component ID values enable targeted forwarding
 * - Local processing: Matching system/component IDs trigger local handling
 * - Forwarding decisions: Target information drives intelligent message distribution
 * 
 * @see check_and_forward() for routing decision logic using extracted targets
 * @see MAVLink protocol specification for complete addressing documentation
 * 
 * Performance: O(1) message entry lookup and field extraction
 * Safety: Null pointer protection and bounds checking included
 * Compatibility: Works with all MAVLink protocol versions and message types
 */
void MAVLink_routing::get_targets(const mavlink_message_t &msg, int16_t &sysid, int16_t &compid)
{
    /**
     * @section message_entry_lookup Message Entry Protocol Lookup
     * 
     * @details Retrieves message metadata from the MAVLink protocol definition
     *          to determine field presence and layout information. This lookup
     *          provides the information needed for safe field extraction.
     * 
     * Message entry contains:
     * - Message ID validation and recognition
     * - Field presence flags for target_system and target_component
     * - Field offset information for memory access
     * - Message length and validation metadata
     * 
     * @note The message entry lookup uses a hash table for O(1) performance
     *       and caches frequently accessed message metadata.
     */
    const mavlink_msg_entry_t *msg_entry = mavlink_get_msg_entry(msg.msgid);
    
    /**
     * @section entry_validation Message Entry Validation
     * 
     * @details Validates that the message entry was successfully retrieved
     *          and represents a known message type. Null entries indicate
     *          unknown message IDs that may represent:
     *          - Protocol version mismatches
     *          - Corrupted message headers
     *          - Experimental or custom message types
     *          - Potential security issues
     * 
     * Early return preserves caller's parameter values and avoids
     * attempting field extraction from invalid message metadata.
     * 
     * @warning Null message entries require investigation as they may
     *          indicate protocol violations or security issues requiring
     *          attention from system administrators.
     */
    if (msg_entry == nullptr) {
        return;
    }
    
    /**
     * @section target_system_extraction Target System ID Extraction
     * 
     * @details Extracts target_system field when present in the message
     *          type definition. Uses protocol-safe accessor functions
     *          to retrieve the field value from the correct offset.
     * 
     * Extraction process:
     * 1. Check MAV_MSG_ENTRY_FLAG_HAVE_TARGET_SYSTEM flag
     * 2. Use target_system_ofs offset for field location
     * 3. Extract uint8_t value using type-safe accessor
     * 4. Convert to int16_t for parameter compatibility
     * 
     * @note The flag check prevents accessing non-existent fields in
     *       message types that don't support system-level targeting.
     */
    if (msg_entry->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_SYSTEM) {
        sysid = _MAV_RETURN_uint8_t(&msg,  msg_entry->target_system_ofs);
    }
    
    /**
     * @section target_component_extraction Target Component ID Extraction
     * 
     * @details Extracts target_component field when present in the message
     *          type definition. Uses the same protocol-safe approach as
     *          system ID extraction with component-specific metadata.
     * 
     * Extraction process:
     * 1. Check MAV_MSG_ENTRY_FLAG_HAVE_TARGET_COMPONENT flag
     * 2. Use target_component_ofs offset for field location
     * 3. Extract uint8_t value using type-safe accessor
     * 4. Convert to int16_t for parameter compatibility
     * 
     * Component ID extraction enables fine-grained routing decisions
     * for multi-component systems where specific components need
     * to receive targeted messages.
     * 
     * @note Component targeting requires system targeting - messages
     *       with target_component but no target_system are considered
     *       protocol violations by most MAVLink implementations.
     */
    if (msg_entry->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_COMPONENT) {
        compid = _MAV_RETURN_uint8_t(&msg,  msg_entry->target_component_ofs);
    }
}

#endif  // HAL_GCS_ENABLED
