# MAVLink_routing Class API Reference

## Overview

The `MAVLink_routing` class implements a comprehensive MAVLink message routing system that enables intelligent forwarding, filtering, and distribution of MAVLink messages across multiple communication channels. This system automatically learns routes to external systems through message observation and maintains an efficient routing table for message delivery.

**Key Features:**
- Automatic route learning from incoming messages
- Selective message forwarding based on target system/component IDs
- Component discovery and routing table management
- Special handling for broadcast and heartbeat messages
- Channel-based routing control and filtering

**Performance Characteristics:**
- Route lookup: O(n) linear search through routing table
- Memory usage: Fixed allocation for MAVLINK_MAX_ROUTES entries
- Thread safety: Not thread-safe, requires external synchronization

**Safety-Critical Design:**
This routing system handles safety-critical communications including emergency command routing, failsafe message distribution, heartbeat propagation, and command acknowledgment routing for mission-critical operations.

## Class Declaration

```cpp
class MAVLink_routing
{
public:
    MAVLink_routing(void);
    
    bool check_and_forward(class GCS_MAVLINK &link, const mavlink_message_t &msg);
    void send_to_components(uint32_t msgid, const char *pkt, uint8_t pkt_len);
    bool find_by_mavtype(uint8_t mavtype, uint8_t &sysid, uint8_t &compid, mavlink_channel_t &channel);
    bool find_by_mavtype_and_compid(uint8_t mavtype, uint8_t compid, uint8_t &sysid, mavlink_channel_t &channel) const;
    
private:
    // Private implementation details...
};
```

## Constants

### MAVLINK_MAX_ROUTES

```cpp
#define MAVLINK_MAX_ROUTES 20
```

**Description:** Maximum number of routing table entries supported. Each entry represents a known route to a specific system/component combination.

**Details:** This constant defines the upper limit for concurrent routing table entries. The linear search algorithm has O(n) complexity, so this value balances memory usage with lookup performance.

**Safety Note:** Exceeding this limit will cause new routes to be ignored.

## Public Methods

### Constructor

#### MAVLink_routing()

```cpp
MAVLink_routing(void)
```

**Description:** Initializes the routing system with an empty routing table and default configuration.

**Details:** 
- Initializes the routing system with an empty routing table
- The routing table is cleared and all internal state is set to safe defaults
- No dynamic memory allocation - uses fixed-size arrays
- Routing table will be populated dynamically as messages are received from external systems

**Performance:** O(1) initialization with zero memory allocation

**Thread Safety:** Constructor is not thread-safe

---

### Message Routing

#### check_and_forward()

```cpp
bool check_and_forward(class GCS_MAVLINK &link, const mavlink_message_t &msg)
```

**Description:** Core routing function that determines whether a MAVLink message should be forwarded to other channels and/or processed locally.

**Parameters:**
- `link` - Reference to the GCS_MAVLINK channel that received the message
- `msg` - Const reference to the received MAVLink message structure

**Return Value:**
- `true` - Message should be processed locally by this component
- `false` - Message was only forwarded to other destinations

**Algorithm Overview:**
The function performs several critical operations:

1. **Route Learning:** Automatically learns new routes from incoming message sources
2. **Local Processing Decision:** Determines if message is targeted for local processing
3. **Message Forwarding:** Forwards messages to appropriate destination channels
4. **Special Message Handling:** Applies special routing rules for different message types
5. **Routing Table Management:** Updates and maintains routing table entries

**Route Learning Algorithm:**
- Extracts source system/component ID from incoming messages
- Associates source with the receiving channel for future routing
- Updates existing routes or adds new entries as needed

**Forwarding Logic:**
- Messages with specific target IDs are routed to learned destinations
- Broadcast messages (target ID 0) are forwarded to all known routes
- Local messages are identified by matching system/component IDs

**Local Processing Rules:**
A message is processed locally when ANY of these conditions are met:

1. **Broadcast Messages:** Messages without target_system field
2. **Zero Target System:** Messages with target_system = 0 (explicit broadcast)
3. **System Match:** target_system matches this flight controller's system ID
4. **Direct Address:** Both target_system and target_component match this system
5. **Proxy Processing:** target_system matches but target_component is unknown

**Message Forwarding Rules:**
A message is forwarded to another link when:

1. **Broadcast Forwarding:** Messages without target_system are forwarded to all active links
2. **Zero Target Forwarding:** Messages with target_system = 0 are forwarded for network-wide delivery
3. **External System Routing:** target_system ≠ flight controller system ID and route exists
4. **Component Routing:** Same system but different component on another link

**Safety Features:**
- **Loop Prevention:** Messages are never forwarded back to originating channel
- **Duplicate Prevention:** Each channel receives message exactly once
- **Capacity Validation:** Channel capacity checked before forwarding
- **Private Channel Security:** Restricted forwarding to/from private channels

**Performance:** O(n) where n = number of routing table entries

**Thread Safety:** Not thread-safe, modifies routing table

**Usage Example:**
```cpp
// Typically called by GCS_MAVLINK message reception handler
bool process_locally = routing.check_and_forward(gcs_link, received_message);
if (process_locally) {
    // Handle message locally
    handle_message(received_message);
}
```

---

### Component Broadcasting

#### send_to_components()

```cpp
void send_to_components(uint32_t msgid, const char *pkt, uint8_t pkt_len)
```

**Description:** Broadcasts a MAVLink message to all components that share the same system ID as this vehicle and have learned routes in the routing table.

**Parameters:**
- `msgid` - MAVLink message ID identifying the message type (e.g., MAVLINK_MSG_ID_PARAM_VALUE)
- `pkt` - Pointer to packed MAVLink message structure
- `pkt_len` - Length of the packed message structure in bytes

**Algorithm:**
1. Validates message ID and retrieves message entry information
2. Iterates through all entries in the routing table
3. Filters for components matching this vehicle's system ID
4. Prevents duplicate transmission to same channel
5. Validates channel capacity before transmission
6. Sends message to each matching component's learned channel

**Use Cases:**
- System status updates (battery, GPS, sensors)
- Configuration changes affecting all components
- Emergency notifications requiring system-wide awareness
- Parameter synchronization across components
- Mission state changes relevant to all subsystems

**Performance Characteristics:**
- Execution time: O(n) where n = number of routing table entries
- Network impact: Creates one message transmission per target component
- No-op behavior if no component routes have been learned

**Channel Deduplication:** Prevents duplicate messages when multiple components exist on a single communication link through sent_to_chan[] tracking array.

**Capacity Management:** Failed capacity checks result in message drop rather than queueing to maintain real-time system characteristics.

**Safety Notes:**
- Message will not be sent if no component routes have been learned
- Caller must ensure message structure matches the provided msgid
- No error handling for failed transmissions

**Thread Safety:** Not thread-safe

**Usage Example:**
```cpp
// Send parameter update to all components
mavlink_param_value_t param_msg;
// ... populate param_msg ...
uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
uint8_t len = mavlink_msg_param_value_pack_chan(
    mavlink_system.sysid,
    mavlink_system.compid,
    MAVLINK_COMM_0,
    &temp_msg,
    &param_msg
);
routing.send_to_components(MAVLINK_MSG_ID_PARAM_VALUE, (char*)buffer, len);
```

---

### Component Discovery

#### find_by_mavtype()

```cpp
bool find_by_mavtype(uint8_t mavtype, uint8_t &sysid, uint8_t &compid, mavlink_channel_t &channel)
```

**Description:** Searches routing table for the first entry matching the specified MAV_TYPE value. Used for discovering specific types of components that have been automatically detected through the route learning process.

**Parameters:**
- `mavtype` - MAVLink vehicle/component type to search for (from MAV_TYPE enum)
- `sysid` - [OUT] System ID of the matching routing table entry
- `compid` - [OUT] Component ID of the matching routing table entry
- `channel` - [OUT] MAVLink channel associated with the matching entry

**Return Value:**
- `true` - Matching routing table entry found, output parameters are valid
- `false` - No entry with specified mavtype exists in routing table

**Search Algorithm:**
- Performs linear search from index 0 to num_routes-1
- Returns information for the first matching entry found
- Search order depends on route learning sequence
- Early termination on first match for efficiency

**Common MAV_TYPE Values:**
- `MAV_TYPE_GIMBAL (26)` - Camera gimbal systems
- `MAV_TYPE_ADSB (27)` - ADS-B transponder components
- `MAV_TYPE_CAMERA (30)` - Camera/imaging systems
- `MAV_TYPE_ONBOARD_CONTROLLER (18)` - Companion computers
- `MAV_TYPE_QUADROTOR (2)` - Quadcopter vehicles
- `MAV_TYPE_FIXED_WING (1)` - Fixed-wing aircraft

**MAV_TYPE Reliability Considerations:**
- routes[].mavtype = 0 initially (unknown type)
- Updated when HEARTBEAT message received from system/component
- May be stale if system type changes (rare but possible)
- Remains 0 for systems that don't send heartbeats regularly

**Performance:** O(n) linear search, typically <10μs for small routing tables

**Thread Safety:** Read-only operation, safe for concurrent access

**Usage Example:**
```cpp
uint8_t sysid, compid;
mavlink_channel_t channel;

// Find first gimbal in the network
if (routing.find_by_mavtype(MAV_TYPE_GIMBAL, sysid, compid, channel)) {
    // Send gimbal control command
    send_gimbal_command(sysid, compid, channel);
} else {
    // No gimbal found
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No gimbal detected");
}
```

**Safety Notes:**
- Only returns the first match - multiple components of same type require multiple calls
- Output parameters are undefined if method returns false
- Linear search has O(n) complexity - not suitable for high-frequency calls

---

#### find_by_mavtype_and_compid()

```cpp
bool find_by_mavtype_and_compid(uint8_t mavtype, uint8_t compid, uint8_t &sysid, mavlink_channel_t &channel) const
```

**Description:** Searches routing table for entry matching both MAVLink type and component ID. Provides more precise component identification than type-only searches.

**Parameters:**
- `mavtype` - MAVLink vehicle/component type to search for (from MAV_TYPE enum)
- `compid` - Specific component ID to match (1-255, where 0 is broadcast)
- `sysid` - [OUT] System ID of the matching routing table entry
- `channel` - [OUT] MAVLink channel associated with the matching entry

**Return Value:**
- `true` - Routing table entry matching both mavtype and compid found
- `false` - No entry matches both criteria

**Precision Benefits:**
- Eliminates ambiguity when multiple components of same type exist
- Enables reliable component-specific communication
- Supports complex system architectures with specialized components
- Provides deterministic component selection in multi-vehicle scenarios

**Component Identification Examples:**
- `MAV_TYPE_GIMBAL + MAV_COMP_ID_GIMBAL` - Camera gimbal controller
- `MAV_TYPE_ONBOARD_CONTROLLER + MAV_COMP_ID_PERIPHERAL` - Companion computer
- `MAV_TYPE_CAMERA + MAV_COMP_ID_CAMERA` - Dedicated camera controller

**Search Algorithm:**
- Linear search with dual-criteria matching
- Both mavtype AND compid fields must match for positive identification
- Returns information for the first entry matching both criteria
- Early termination on first match reduces average search time

**Const Correctness:**
- Method is declared const (no modification of routing table state)
- Safe for concurrent read access from multiple threads
- Can be called on const MAVLink_routing instances
- Guarantees no side effects on routing system state

**Performance:**
- Time complexity: O(n) where n = number of routes
- Best case: O(1) when matching component is first in table
- Worst case: O(n) when no match exists or match is last entry
- Typical execution time: <10μs for routing tables with ≤20 entries

**Thread Safety:** Const method safe for concurrent read access

**Usage Example:**
```cpp
uint8_t sysid;
mavlink_channel_t channel;

// Find specific gimbal with component ID 154
if (routing.find_by_mavtype_and_compid(MAV_TYPE_GIMBAL, 154, sysid, channel)) {
    // Send command to specific gimbal instance
    send_gimbal_specific_command(sysid, 154, channel);
} else {
    // Specific gimbal not found, try generic search
    if (routing.find_by_mavtype(MAV_TYPE_GIMBAL, sysid, compid, channel)) {
        // Use any available gimbal
        send_gimbal_command(sysid, compid, channel);
    }
}
```

**Safety Notes:**
- Searches for EXACT matches only (no wildcard matching)
- Output parameters are undefined if method returns false
- More specific than find_by_mavtype() - requires exact component ID match

---

## Routing Table Structure

### Route Entry

The routing table consists of up to `MAVLINK_MAX_ROUTES` entries, each containing:

```cpp
struct route {
    uint8_t sysid;              // Target system ID (1-255, 0 reserved for broadcast)
    uint8_t compid;             // Target component ID (1-255, 0 reserved for broadcast)
    mavlink_channel_t channel;  // MAVLink channel to use for reaching this destination
    uint8_t mavtype;            // MAVLink vehicle/component type (from MAV_TYPE enum)
};
```

### Route Learning Process

Routes are learned automatically through message observation:

1. **Passive Discovery:** Routes learned by observing message sources rather than active probing
2. **Bidirectional Association:** Message received from sysid/compid establishes reachability via that channel
3. **Type Discovery:** MAV_TYPE information extracted from heartbeat messages
4. **Incremental Learning:** Routing table grows dynamically as new systems are observed

### Route Learning Exclusions

Certain message types are excluded from route learning for security:

- **Broadcast System ID (sysid = 0):** Broadcast messages don't represent specific system locations
- **Self-Identification:** Prevents learning routes to ourselves (would create forwarding loops)
- **Broadcast Component ID:** Component broadcast messages don't represent specific component locations

## Performance Characteristics

### Time Complexity
- **Route Lookup:** O(n) linear search where n ≤ MAVLINK_MAX_ROUTES
- **Message Processing:** <1ms processing time for routing decisions
- **Route Learning:** O(n) for existing route search + O(1) for update/insert

### Memory Usage
- **Fixed Allocation:** MAVLINK_MAX_ROUTES × sizeof(route) bytes
- **No Dynamic Memory:** No heap allocation during operation
- **Cache Locality:** Route entries stored in contiguous array

### Real-time Guarantees
- **No Blocking Operations:** All operations complete without blocking
- **Deterministic Performance:** Bounded execution time regardless of network size
- **Priority Preservation:** Does not interfere with real-time control loops

## Safety Considerations

### Message Loop Prevention
- **Source Exclusion:** Messages never forwarded back to originating channel
- **Self-Message Filtering:** Messages from own system ID are rejected
- **Channel Loop Detection:** Sent-to-channel tracking prevents duplicates

### Security Features
- **Private Channel Isolation:** Restricted forwarding to/from private channels
- **Route Learning Security:** Only learns routes from observed traffic
- **Capacity Validation:** Prevents buffer overflow conditions
- **Protocol Compliance:** All operations maintain MAVLink protocol compliance

### Critical Message Handling
- **Emergency Messages:** Critical messages processed with minimal latency
- **Heartbeat Routing:** Special handling for system discovery and health monitoring
- **Failsafe Commands:** Processed locally regardless of targeting

## Channel Management

### Channel Types
- **Public Channels:** Participate in general message forwarding
- **Private Channels:** Restricted forwarding for security (USB, debug ports)
- **Active Channels:** Currently operational communication links
- **Blocked Channels:** Administratively disabled via no_route_mask

### Channel Capacity Management
- **Pre-transmission Validation:** Channel capacity checked before sending
- **Graceful Degradation:** Failed capacity checks result in message drop
- **Real-time Preservation:** No queueing or blocking to maintain timing

## Error Handling

### Routing Failures
- **Table Overflow:** New routes silently ignored when table full
- **Channel Failures:** Automatic skip of failed or disabled channels
- **Invalid Messages:** Malformed messages filtered out safely
- **Protocol Violations:** Unknown message types handled gracefully

### Recovery Mechanisms
- **Fallback Processing:** Messages processed locally when forwarding fails
- **Route Validation:** Automatic validation of learned routes
- **Channel Recovery:** Automatic re-enable when channels become available

## Integration Points

### GCS_MAVLINK Integration
- Called by message reception handlers
- Integrated with channel management system
- Coordinated with telemetry streaming

### System Integration
- Compatible with all vehicle types
- Supports multi-component architectures
- Integrates with companion computer interfaces

## Usage Guidelines

### Best Practices
1. **Initialize Early:** Create routing instance during system startup
2. **Call Consistently:** Invoke check_and_forward() for every received message
3. **Monitor Capacity:** Watch for routing table overflow conditions
4. **Validate Returns:** Always check return values before using output parameters

### Common Patterns
```cpp
// Message reception handling
void handle_received_message(GCS_MAVLINK &link, mavlink_message_t &msg) {
    if (routing.check_and_forward(link, msg)) {
        // Process message locally
        process_message_locally(msg);
    }
    // Message forwarding handled automatically
}

// Component discovery
bool find_component(uint8_t type, uint8_t &sysid, uint8_t &compid, mavlink_channel_t &chan) {
    return routing.find_by_mavtype(type, sysid, compid, chan);
}

// System-wide broadcasting
void broadcast_to_components(uint32_t msgid, const char *data, uint8_t len) {
    routing.send_to_components(msgid, data, len);
}
```

### Performance Optimization
- Cache routing results for frequently accessed components
- Monitor routing table size and consider increasing MAVLINK_MAX_ROUTES if needed
- Use type-specific searches when component ID is not critical
- Batch multiple operations to reduce function call overhead

## Related Documentation

- **MAVLink Protocol Specification:** Official protocol documentation at mavlink.io
- **GCS_MAVLink Class:** Ground control station communication interface
- **AP_HAL Communication:** Hardware abstraction layer for communication interfaces
- **Component Discovery:** System-wide component enumeration and management

---

*This API reference is generated from ArduPilot MAVLink_routing implementation. For the most current information, refer to the source code in libraries/GCS_MAVLink/MAVLink_routing.h and MAVLink_routing.cpp.*