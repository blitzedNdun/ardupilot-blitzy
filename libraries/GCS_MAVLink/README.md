# GCS_MAVLink Library

## Overview

The GCS_MAVLink library provides ArduPilot's comprehensive Ground Control Station (GCS) support through the MAVLink protocol implementation. This library serves as the primary communication layer between the autopilot and external systems including ground control stations, companion computers, and other MAVLink-enabled devices.

**Key Features:**
- Complete MAVLink 2.0 protocol implementation with backward compatibility
- Multi-channel communication supporting up to 8 simultaneous connections
- Cryptographic message signing for secure communications
- Dynamic message routing and forwarding capabilities
- Parameter synchronization and mission management
- File transfer protocol (FTP) support
- Real-time telemetry streaming with adaptive rate control
- Comprehensive error handling and recovery mechanisms

**Source**: Primary implementation in `libraries/GCS_MAVLink/GCS_Common.cpp`, protocol bindings in `libraries/GCS_MAVLink/GCS_MAVLink.cpp`, and routing logic in `libraries/GCS_MAVLink/MAVLink_routing.cpp`

## Architecture

The GCS_MAVLink library implements a layered architecture that separates protocol handling, message routing, and application-level functionality while maintaining deterministic real-time performance.

### Core Architecture Diagram

```mermaid
graph TB
    subgraph "Ground Control Systems"
        GCS[Mission Planner/QGC]
        COMP[Companion Computer]
        MOB[Mobile Apps]
    end
    
    subgraph "Transport Layer"
        UART[UART/Serial]
        UDP[UDP/Network]
        USB[USB Connection]
    end
    
    subgraph "GCS_MAVLink Core"
        subgraph "Protocol Layer"
            ML[MAVLink Protocol Handler]
            SIGN[Message Signing]
            ROUTE[Message Routing]
        end
        
        subgraph "Message Processing"
            PARSE[Message Parser]
            VALID[Validation Engine]
            DISPATCH[Message Dispatcher]
        end
        
        subgraph "Application Layer"
            PARAM[Parameter Manager]
            MISSION[Mission Protocol]
            TELEM[Telemetry Streams]
            FTP[File Transfer]
        end
    end
    
    subgraph "ArduPilot Core"
        VEH[Vehicle Controller]
        SENS[Sensor Systems]
        NAV[Navigation]
        SAFETY[Safety Systems]
    end
    
    GCS -->|MAVLink 2.0| UART
    COMP -->|MAVLink/DDS| UDP
    MOB -->|MAVLink| USB
    
    UART --> ML
    UDP --> ML
    USB --> ML
    
    ML --> SIGN
    SIGN --> ROUTE
    ROUTE --> PARSE
    PARSE --> VALID
    VALID --> DISPATCH
    
    DISPATCH --> PARAM
    DISPATCH --> MISSION
    DISPATCH --> TELEM
    DISPATCH --> FTP
    
    PARAM --> VEH
    MISSION --> NAV
    TELEM --> SENS
    FTP --> SAFETY
```

### Class Hierarchy

```mermaid
classDiagram
    class GCS {
        <<singleton>>
        +StatusTextQueue _statustext_queue
        +update_send()
        +update_receive()
        +send_text()
        +send_message()
    }
    
    class GCS_MAVLINK {
        +mavlink_channel_t chan
        +AP_Int16 streamRates[]
        +update_receive()
        +update_send()
        +packetReceived()
        +handle_message()
        +try_send_message()
    }
    
    class MAVLink_routing {
        +route routes[MAVLINK_MAX_ROUTES]
        +check_and_forward()
        +learn_route()
        +send_to_components()
    }
    
    class MissionItemProtocol {
        <<abstract>>
        +handle_mission_count()
        +handle_mission_item()
        +handle_mission_request()
        +complete()*
    }
    
    class MissionItemProtocol_Waypoints {
        +mavlink_int_to_mission_cmd()
        +complete()
        +timeout()
    }
    
    class MissionItemProtocol_Fence {
        +convert_MISSION_ITEM_INT_to_AC_PolyFenceItem()
        +complete()
        +timeout()
    }
    
    class MissionItemProtocol_Rally {
        +convert_RallyLocation_to_mavlink()
        +complete()
        +timeout()
    }
    
    GCS "1" --> "*" GCS_MAVLINK : manages
    GCS_MAVLINK "1" --> "1" MAVLink_routing : uses
    MissionItemProtocol <|-- MissionItemProtocol_Waypoints
    MissionItemProtocol <|-- MissionItemProtocol_Fence
    MissionItemProtocol <|-- MissionItemProtocol_Rally
    GCS_MAVLINK --> MissionItemProtocol : delegates
```

**Source**: Class definitions in `libraries/GCS_MAVLink/GCS.h` and implementations across the library modules

## Key Components

### 1. Protocol Handler (GCS_MAVLINK)

The `GCS_MAVLINK` class serves as the core protocol handler, managing individual MAVLink channels and implementing the complete message processing pipeline.

**Primary Responsibilities:**
- **Message Reception**: Parses incoming byte streams into MAVLink messages with CRC validation
- **Message Transmission**: Queues and sends outbound messages with flow control and prioritization  
- **Channel Management**: Handles multiple simultaneous connections with independent state
- **Stream Rate Control**: Manages telemetry update rates based on bandwidth and configuration

**Key Methods:**
```cpp
/**
 * @brief Process incoming bytes and decode MAVLink messages
 * @param max_time_us Maximum time to spend processing in microseconds
 * @details Implements state machine for MAVLink packet decoding with error recovery
 * @warning Called from main loop - must maintain deterministic timing
 */
void update_receive(uint32_t max_time_us = 1000);

/**
 * @brief Send queued messages with bandwidth management
 * @details Prioritizes critical messages and enforces rate limits
 * @note Implements adaptive rate control based on link capacity
 */
void update_send();

/**
 * @brief Handle received and validated MAVLink message
 * @param status MAVLink parsing status information
 * @param msg Decoded MAVLink message structure
 * @details Routes messages to appropriate handlers based on message ID
 */
virtual void packetReceived(const mavlink_status_t &status, const mavlink_message_t &msg);
```

**Source**: Implementation in `libraries/GCS_MAVLink/GCS_Common.cpp`, interface defined in `libraries/GCS_MAVLink/GCS.h`

### 2. Message Routing System (MAVLink_routing)

The routing system enables dynamic multi-link bridging and component discovery, essential for complex system architectures with multiple ground control stations and companion computers.

**Features:**
- **Dynamic Route Learning**: Automatically discovers system topology from heartbeat messages
- **Message Forwarding**: Routes messages between channels based on system/component IDs
- **Private Channel Support**: Handles special-purpose links like Solo gimbal communications
- **Traffic Filtering**: Applies selective forwarding rules for ADSB and radio status messages

**Route Management:**
```cpp
/**
 * @brief Check if message should be forwarded and handle routing
 * @param link Source GCS_MAVLINK channel that received the message
 * @param msg MAVLink message to potentially forward
 * @return true if message should be processed locally, false if only forwarded
 * @details Implements intelligent routing with loop prevention and filtering
 * @warning Critical for preventing message loops in multi-link configurations
 */
bool check_and_forward(GCS_MAVLINK &link, const mavlink_message_t &msg);
```

**Source**: Core implementation in `libraries/GCS_MAVLink/MAVLink_routing.cpp`, interface in `libraries/GCS_MAVLink/MAVLink_routing.h`

### 3. Message Signing (GCS_Signing)

Implements MAVLink 2.0 cryptographic message signing using HMAC-SHA256 for secure communications, essential for preventing command injection and replay attacks.

**Security Features:**
- **HMAC-SHA256 Authentication**: Cryptographically secure message authentication
- **Anti-Replay Protection**: Timestamp-based sequence validation
- **Key Management**: Persistent storage of signing keys in FRAM
- **Selective Signing**: Configurable message types and channel-specific policies

**Key Security Functions:**
```cpp
/**
 * @brief Initialize message signing with secret key
 * @param msg MAVLink SETUP_SIGNING message containing key and configuration
 * @details Validates key format and initializes signing context
 * @warning Key material must be handled securely - stored in FRAM
 */
void handle_setup_signing(const mavlink_message_t &msg) const;

/**
 * @brief Update signing timestamp for anti-replay protection
 * @param timestamp_usec GPS timestamp in microseconds
 * @details Maintains monotonic timestamp for replay attack prevention
 * @note Called automatically when GPS lock acquired
 */
static void update_signing_timestamp(uint64_t timestamp_usec);
```

**Source**: Implementation in `libraries/GCS_MAVLink/GCS_Signing.cpp` with persistent storage integration

### 4. Parameter Management (GCS_Param)

Provides comprehensive parameter synchronization between autopilot and ground control stations with validation, persistence, and audit logging.

**Capabilities:**
- **Bulk Parameter Streaming**: Efficient transfer of entire parameter sets
- **Individual Parameter Access**: Read/write operations with validation
- **Change Logging**: Audit trail for parameter modifications
- **Flow Control**: Adaptive rate limiting based on link capacity

**Parameter Operations:**
```cpp
/**
 * @brief Handle parameter set request with validation
 * @param msg MAVLink PARAM_SET message
 * @details Validates parameter name, type, and range before applying changes
 * @warning Parameter changes are immediately persistent and logged
 */
void handle_param_set(const mavlink_message_t &msg);

/**
 * @brief Stream queued parameters with flow control
 * @details Implements bandwidth-aware parameter transmission
 * @note Maintains fair access across multiple requesting channels
 */
void queued_param_send();
```

**Source**: Parameter protocol implementation in `libraries/GCS_MAVLink/GCS_Param.cpp`

### 5. Mission Item Protocols

Supports upload and download of waypoints, geofence, and rally points through dedicated protocol handlers with comprehensive validation and error recovery.

**Protocol Implementations:**
- **Waypoints**: Navigation commands and mission sequences (`MissionItemProtocol_Waypoints`)
- **Geofence**: Polygon and circular boundary definitions (`MissionItemProtocol_Fence`)  
- **Rally Points**: Emergency landing locations (`MissionItemProtocol_Rally`)

**Mission Protocol State Machine:**
```cpp
/**
 * @brief Handle mission item upload with validation
 * @param packet Mission item data from ground control station
 * @param msg Source MAVLink message for error reporting
 * @return Mission result code indicating success or specific error
 * @details Validates command parameters and sequence integrity
 * @warning Mission changes affect autonomous navigation behavior
 */
virtual MAV_MISSION_RESULT replace_item(uint16_t seq, const mavlink_mission_item_int_t &packet);
```

**Source**: Base protocol in `libraries/GCS_MAVLink/MissionItemProtocol.cpp`, specialized implementations in respective protocol files

### 6. File Transfer Protocol (GCS_FTP)

Implements MAVLink FTP for reliable file transfer operations, enabling log download, parameter backup, and firmware updates.

**FTP Operations:**
- **File Access**: Read, write, and directory operations
- **Session Management**: Multi-session support with timeout handling
- **Error Recovery**: Comprehensive error codes and retry mechanisms
- **Security**: Path validation and access control

**Source**: Complete FTP implementation in `libraries/GCS_MAVLink/GCS_FTP.cpp`

## Integration Guide

### Ground Control Station Setup

**Basic Connection Configuration:**
```cpp
// Example channel configuration for primary telemetry
// Parameters: GCS1_RAW_SENS, GCS1_EXT_STAT, etc.
// Typical setup for Mission Planner or QGroundControl

// Stream rates (Hz) for different message types:
// RAW_SENSORS: 2Hz     - IMU, GPS, barometer data
// EXT_STATUS: 2Hz      - Battery, system status  
// RC_CHANNELS: 2Hz     - Radio control inputs
// POSITION: 3Hz        - Navigation data
// EXTRA1: 4Hz          - Attitude data
// EXTRA2: 4Hz          - VFR_HUD data
// EXTRA3: 2Hz          - AHRS, compass data
```

**MAVLink Signing Setup:**
```cpp
// Enable message signing for secure communications
// Set GCS1_OPTIONS bit 0 = 0 to enable signing
// Configure signing key via SETUP_SIGNING message
// Requires GPS lock for timestamp validation
```

### Companion Computer Integration

**ROS 2 Integration via DDS:**
```cpp
// Configure GCS port for DDS-XRCE protocol
// Enable high-bandwidth streaming for robotics data
// Example: Serial4 at 921600 baud for companion computer
```

**Custom Protocol Handler:**
```cpp
/**
 * @brief Install alternative protocol handler
 * @param chan MAVLink channel to override
 * @param handler Custom protocol processing function
 * @return true if handler installed successfully
 * @details Allows custom protocols when MAVLink not active
 */
bool install_alternative_protocol(mavlink_channel_t chan, 
                                 GCS_MAVLINK::protocol_handler_fn_t handler);
```

### Multi-Vehicle Systems

**System ID Configuration:**
```cpp
// Configure unique system IDs for each vehicle
// GCS_SYSID: 1-255 (unique per vehicle)
// GCS_GCS_SYSID: Ground station system ID (typically 255)
// Enable GCS_OPTIONS bit 0 for system ID enforcement
```

**Message Routing:**
```cpp
// Automatic route learning from heartbeat messages
// Supports up to MAVLINK_MAX_ROUTES (20) concurrent routes
// Handles message forwarding and loop prevention
```

## Configuration Parameters

### Core GCS Parameters

**System Identification:**
```cpp
// @Param: GCS_SYSID  
// @DisplayName: MAVLink system ID of this vehicle
// @Description: Allows setting an individual MAVLink system id for this vehicle to distinguish it from others on the same network
// @Range: 1 255
// @User: Advanced
AP_Int16 sysid = 1;

// @Param: GCS_GCS_SYSID
// @DisplayName: My ground station number  
// @Description: This controls whether packets from other than the expected GCS system ID will be accepted
// @Range: 1 255
// @User: Advanced
AP_Int16 mav_gcs_sysid = 255;
```

**Communication Options:**
```cpp
// @Param: GCS_OPTIONS
// @DisplayName: MAVLink Options
// @Description: Alters various behaviour of the MAVLink interface
// @Bitmask: 0:Accept MAVLink only from SYSID_GCS
// @User: Advanced
AP_Enum16<Option> mav_options = 0;

// @Param: GCS_TELEM_DELAY
// @DisplayName: Telemetry startup delay
// @Description: The amount of time (in seconds) to delay radio telemetry to prevent an Xbee bricking on power up
// @Units: s
// @Range: 0 30
// @User: Advanced
AP_Int8 mav_telem_delay = 0;
```

### Channel-Specific Stream Rates

Each GCS channel supports individual stream rate configuration:

```cpp
// @Param: GCS1_RAW_SENS
// @DisplayName: Raw sensor stream rate
// @Description: Stream rate for RAW_IMU, SCALED_IMU2, SCALED_PRESSURE, etc.
// @Units: Hz
// @Range: 0 50
// @User: Advanced

// @Param: GCS1_EXT_STAT  
// @DisplayName: Extended status stream rate
// @Description: Stream rate for SYS_STATUS, POWER_STATUS, MEMINFO, etc.
// @Units: Hz
// @Range: 0 50  
// @User: Advanced

// @Param: GCS1_RC_CHAN
// @DisplayName: RC Channel stream rate
// @Description: Stream rate for RC_CHANNELS_RAW, RC_CHANNELS messages
// @Units: Hz
// @Range: 0 50
// @User: Advanced

// @Param: GCS1_POSITION
// @DisplayName: Position stream rate  
// @Description: Stream rate for GLOBAL_POSITION_INT, LOCAL_POSITION_NED messages
// @Units: Hz
// @Range: 0 50
// @User: Advanced
```

**Source**: Parameter definitions in `libraries/GCS_MAVLink/GCS_MAVLink_Parameters.cpp` and core parameters in `libraries/GCS_MAVLink/GCS.cpp`

## Usage Examples

### Basic Telemetry Streaming

```cpp
// Configure primary telemetry channel
// Set stream rates for Mission Planner
GCS1_RAW_SENS = 2      // IMU data at 2Hz
GCS1_EXT_STAT = 2      // System status at 2Hz  
GCS1_RC_CHAN = 2       // RC inputs at 2Hz
GCS1_POSITION = 3      // Position data at 3Hz
GCS1_EXTRA1 = 4        // Attitude at 4Hz
GCS1_EXTRA2 = 4        // VFR HUD at 4Hz
GCS1_EXTRA3 = 2        // AHRS data at 2Hz
```

### Secure Communications Setup

```cpp
// Enable MAVLink 2.0 signing
// 1. Set GCS1_OPTIONS = 0 (enable signing)
// 2. Send SETUP_SIGNING message with 32-byte key
// 3. Ensure GPS lock for timestamp validation
// 4. Messages automatically signed with HMAC-SHA256

// Example signing configuration:
uint8_t signing_key[32] = { /* 32-byte secret key */ };
mavlink_setup_signing_t setup = {
    .target_system = 1,
    .target_component = 1,
    .secret_key = signing_key,
    .initial_timestamp = gps_timestamp_usec
};
```

### Mission Upload Example

```cpp
// Upload waypoint mission
// 1. Send MISSION_COUNT with item count
// 2. Receive MISSION_REQUEST_INT for each item
// 3. Send MISSION_ITEM_INT with waypoint data
// 4. Receive MISSION_ACK on completion

mavlink_mission_count_t count = {
    .target_system = 1,
    .target_component = 1, 
    .count = 5,
    .mission_type = MAV_MISSION_TYPE_MISSION
};

// Each waypoint as MISSION_ITEM_INT
mavlink_mission_item_int_t item = {
    .target_system = 1,
    .target_component = 1,
    .seq = 0,
    .frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
    .command = MAV_CMD_NAV_WAYPOINT,
    .current = 0,
    .autocontinue = 1,
    .param1 = 0,        // Hold time
    .param2 = 0,        // Accept radius  
    .param3 = 0,        // Pass radius
    .param4 = 0,        // Yaw
    .x = lat * 1e7,     // Latitude in 1e7 degrees
    .y = lon * 1e7,     // Longitude in 1e7 degrees
    .z = alt,           // Altitude in meters
    .mission_type = MAV_MISSION_TYPE_MISSION
};
```

**Source**: Example usage patterns from `libraries/GCS_MAVLink/examples/routing` and protocol implementations

## Safety-Critical Documentation

### **⚠️ Communication Security**

**Message Signing Requirements:**
- **CRITICAL**: Always use MAVLink 2.0 signing in production environments
- **WARNING**: Unsigned messages can be spoofed by attackers
- **SAFETY**: Signing keys must be stored securely and rotated regularly
- **REQUIREMENT**: GPS lock required for timestamp-based anti-replay protection

### **⚠️ Parameter Safety**

**Parameter Modification Risks:**
- **CRITICAL**: Parameter changes take effect immediately and are persistent
- **WARNING**: Invalid parameters can cause vehicle instability or crashes
- **SAFETY**: Always validate parameter ranges before modification
- **REQUIREMENT**: Log all parameter changes for audit trail

### **⚠️ Mission Safety**

**Waypoint Validation:**
- **CRITICAL**: All waypoints must be validated for safety before upload
- **WARNING**: Invalid missions can cause flyaways or crashes
- **SAFETY**: Implement geofence and failsafe protections
- **REQUIREMENT**: Mission validation must check altitude and geographic limits

### **⚠️ Emergency Communications**

**Failsafe Communication Paths:**
- **CRITICAL**: Maintain redundant communication links for safety
- **WARNING**: Communication loss can trigger failsafe actions
- **SAFETY**: Configure appropriate failsafe behaviors for communication loss
- **REQUIREMENT**: Test failsafe recovery procedures regularly

## Testing Procedures

### Unit Testing Framework

The library includes comprehensive test coverage through the routing example:

```bash
# Build and run routing example
cd libraries/GCS_MAVLink/examples/routing
make
./routing_test

# Validates:
# - Message routing and forwarding
# - Route learning and management  
# - Heartbeat propagation
# - Component discovery
```

### Integration Testing

**MAVLink Protocol Compliance:**
```cpp
// Test message encoding/decoding
// Verify CRC calculation
// Validate message signing
// Check protocol version negotiation
```

**Communication Stress Testing:**
```cpp
// High-rate message transmission
// Multi-channel simultaneous operation
// Buffer overflow handling
// Network congestion scenarios
```

### Hardware-in-the-Loop Testing

**Real Hardware Validation:**
- Serial communication at various baud rates
- USB connectivity and enumeration
- Network protocol operation
- Radio modem compatibility

## Performance Considerations

### Memory Usage

**Static Allocation:**
- Routing table: 20 routes × 4 bytes = 80 bytes
- Message buffers: Channel-dependent
- Parameter cache: Minimal static footprint
- Stream rate storage: 11 parameters × 2 bytes per channel

**Dynamic Allocation:**
- Mission upload buffers (temporary)
- FTP session management
- Message queuing (bounded)

### CPU Performance

**Real-time Constraints:**
- Message processing: <1ms per message
- Stream generation: <5ms per update cycle
- Parameter operations: <10ms per transaction
- Mission validation: <50ms per item

### Bandwidth Management

**Adaptive Rate Control:**
- Automatic adjustment based on link capacity
- Priority-based message queuing
- Flow control for bulk operations
- Congestion detection and mitigation

**Source**: Performance characteristics documented in `libraries/GCS_MAVLink/GCS_Common.cpp` scheduler integration

## Troubleshooting

### Common Issues

**Connection Problems:**
- Verify baud rate configuration
- Check cable and connector integrity
- Validate protocol version compatibility
- Review system ID conflicts

**Message Loss:**
- Monitor buffer overflow conditions
- Check RF link quality and RSSI
- Validate flow control operation
- Review message prioritization

**Signing Failures:**
- Verify key synchronization
- Check timestamp validity
- Validate GPS lock status
- Review signing configuration

### Debug Tools

**Message Monitoring:**
```cpp
// Enable debug output in routing
#define ROUTING_DEBUG 1

// Monitor message flow and routing decisions
// Validate forwarding rules and filters
// Check component discovery process
```

**Performance Analysis:**
```cpp
// Monitor timing statistics
// Check buffer utilization
// Validate scheduler integration
// Review CPU load metrics
```

## References

### Source Files
- `libraries/GCS_MAVLink/GCS.h` - Core GCS class definitions and interfaces
- `libraries/GCS_MAVLink/GCS.cpp` - GCS singleton implementation and parameter registration
- `libraries/GCS_MAVLink/GCS_Common.cpp` - Main protocol handler implementation
- `libraries/GCS_MAVLink/GCS_MAVLink.h` - MAVLink protocol bindings and types
- `libraries/GCS_MAVLink/GCS_MAVLink.cpp` - Low-level protocol implementation
- `libraries/GCS_MAVLink/MAVLink_routing.h` - Message routing interface
- `libraries/GCS_MAVLink/MAVLink_routing.cpp` - Dynamic routing implementation
- `libraries/GCS_MAVLink/GCS_Signing.cpp` - Cryptographic message signing
- `libraries/GCS_MAVLink/GCS_Param.cpp` - Parameter protocol implementation
- `libraries/GCS_MAVLink/GCS_FTP.cpp` - File transfer protocol
- `libraries/GCS_MAVLink/MissionItemProtocol.cpp` - Base mission protocol
- `libraries/GCS_MAVLink/MissionItemProtocol_Waypoints.cpp` - Waypoint missions
- `libraries/GCS_MAVLink/MissionItemProtocol_Fence.cpp` - Geofence missions  
- `libraries/GCS_MAVLink/MissionItemProtocol_Rally.cpp` - Rally point missions
- `libraries/GCS_MAVLink/ap_message.h` - Message type definitions

### External Documentation
- [MAVLink Protocol Specification](https://mavlink.io/) - Official protocol documentation
- [ArduPilot MAVLink Documentation](https://ardupilot.org/dev/docs/mavlink-commands.html) - ArduPilot-specific MAVLink information
- [Mission Planner Documentation](https://ardupilot.org/planner/) - Ground control station usage
- [QGroundControl User Guide](https://docs.qgroundcontrol.com/) - Alternative ground control station

### Development Resources
- `libraries/GCS_MAVLink/examples/routing/` - Message routing validation example
- `Tools/autotest/` - Comprehensive system testing framework
- `libraries/GCS_MAVLink/GCS_config.h` - Feature configuration options