# GCS_MAVLink Library

## Overview

The GCS_MAVLink library implements ArduPilot's complete Ground Control Station (GCS) communication subsystem, providing comprehensive MAVLink protocol support for telemetry, command and control, mission planning, and file transfer operations. This library serves as the primary interface between ArduPilot autopilots and ground control stations, companion computers, and other MAVLink-enabled systems.

**Source:** libraries/GCS_MAVLink/GCS_MAVLink.h, libraries/GCS_MAVLink/GCS_Common.cpp  
**Key Features:**
- MAVLink 2.0 protocol implementation with backward compatibility
- Multi-channel communication support (up to 8 simultaneous channels)
- Cryptographic message signing for secure communications
- Dynamic message routing and forwarding
- Mission protocol implementation (waypoints, rally points, geofence)
- Parameter synchronization and management
- File Transfer Protocol (FTP) over MAVLink
- Real-time telemetry streaming with adaptive rate control

The library supports over 1 million active ArduPilot installations worldwide, enabling seamless integration with diverse ground control applications including Mission Planner, QGroundControl, and custom MAVLink applications.

## Architecture

### System Architecture Overview

The GCS_MAVLink library implements a modular, multi-layered architecture designed for scalability, reliability, and deterministic real-time performance across diverse hardware platforms.

```mermaid
graph TB
    subgraph "ArduPilot Core"
        VEHICLE[AP_Vehicle<br/>Main Control Loop]
        SCHEDULER[AP_Scheduler<br/>Real-time Task Manager]
        HAL[AP_HAL<br/>Hardware Abstraction]
    end
    
    subgraph "GCS_MAVLink Architecture"
        GCS[GCS Singleton<br/>Global Coordinator]
        
        subgraph "Communication Channels"
            CHAN0[GCS_MAVLINK Channel 0<br/>Primary Telemetry]
            CHAN1[GCS_MAVLINK Channel 1<br/>Secondary/Backup]
            CHANX[GCS_MAVLINK Channel N<br/>Additional Links]
        end
        
        subgraph "Protocol Handlers"
            ROUTER[MAVLink_routing<br/>Message Routing Engine]
            SIGNING[GCS_Signing<br/>HMAC-SHA256 Authentication]
            PARAM[Parameter Management<br/>AP_Param Integration]
            MISSION[Mission Protocols<br/>Waypoints/Rally/Fence]
            FTP[File Transfer Protocol<br/>Remote File Access]
        end
        
        subgraph "Message Processing"
            QUEUE[Message Queue<br/>Priority-based FIFO]
            STREAM[Stream Manager<br/>Rate-controlled Output]
            DISPATCH[Message Dispatcher<br/>Command Routing]
        end
    end
    
    subgraph "External Systems"
        GCS_APP[Ground Control Stations<br/>Mission Planner, QGC]
        COMPANION[Companion Computers<br/>ROS2/DDS Integration]
        RADIO[Telemetry Radios<br/>SiK, RFD900, WiFi]
        RC_TX[RC Transmitters<br/>EdgeTX/OpenTX Telemetry]
    end
    
    VEHICLE --> GCS
    SCHEDULER --> GCS
    HAL --> GCS
    
    GCS --> CHAN0
    GCS --> CHAN1
    GCS --> CHANX
    
    CHAN0 --> ROUTER
    CHAN1 --> ROUTER
    CHANX --> ROUTER
    
    ROUTER --> SIGNING
    ROUTER --> PARAM
    ROUTER --> MISSION
    ROUTER --> FTP
    
    SIGNING --> QUEUE
    PARAM --> QUEUE
    MISSION --> QUEUE
    FTP --> QUEUE
    
    QUEUE --> STREAM
    STREAM --> DISPATCH
    
    CHAN0 <--> RADIO
    CHAN1 <--> RADIO
    CHANX <--> RADIO
    
    RADIO <--> GCS_APP
    RADIO <--> COMPANION
    RADIO <--> RC_TX

    style GCS fill:#e1f5fe
    style ROUTER fill:#f3e5f5
    style SIGNING fill:#ffebee
    style PARAM fill:#e8f5e8
```

### Message Flow Architecture

The library implements a sophisticated message processing pipeline optimized for real-time performance and reliable delivery.

```mermaid
sequenceDiagram
    participant Vehicle as ArduPilot Vehicle
    participant GCS as GCS Singleton
    participant Channel as GCS_MAVLINK Channel
    participant Router as MAVLink Router
    participant Signing as Message Signing
    participant External as Ground Station
    
    Note over Vehicle,External: Outbound Telemetry Flow
    
    Vehicle->>GCS: System State Update
    GCS->>Channel: Queue Telemetry Messages
    Channel->>Channel: Apply Rate Limiting
    Channel->>Signing: Sign Message (if enabled)
    Signing->>Channel: Return Signed Packet
    Channel->>External: Transmit MAVLink Message
    
    Note over Vehicle,External: Inbound Command Flow
    
    External->>Channel: MAVLink Command
    Channel->>Signing: Verify Signature
    Signing->>Router: Validated Message
    Router->>Router: Check Routing Table
    Router->>Channel: Route to Local Handler
    Channel->>GCS: Dispatch Command
    GCS->>Vehicle: Execute System Command
    Vehicle->>GCS: Command Result
    GCS->>Channel: Send Acknowledgment
    Channel->>External: Command ACK/NACK
    
    Note over Vehicle,External: Multi-Channel Forwarding
    
    External->>Channel: Message for Remote System
    Channel->>Router: Check Target System ID
    Router->>Router: Lookup Route Table
    Router->>Channel: Forward to Target Channel
    Channel->>External: Forward Message
```

## Key Components

### Core Classes and Interfaces

#### GCS Singleton Class
**Purpose:** Global coordinator managing all ground control station communications and shared resources.

**Source:** libraries/GCS_MAVLink/GCS.cpp  
**Key Responsibilities:**
- MAVLink channel lifecycle management and configuration
- System-wide telemetry message broadcasting
- Parameter registration and AP_Param integration
- Sensor status aggregation and health reporting
- Alternative protocol management for fallback communications

**Critical Methods:**
```cpp
/**
 * @brief Initialize GCS system and register parameters
 * @details Sets up MAVLink system ID, registers AP_Param entries, and 
 *          initializes mission item protocols for waypoints, rally, and fence
 */
void init();

/**
 * @brief Broadcast text message to all active channels
 * @param severity Message severity level (INFO, WARNING, CRITICAL, etc.)
 * @param fmt Printf-style format string
 * @warning Text messages are queued and may be delayed during high bandwidth usage
 */
void send_text(MAV_SEVERITY severity, const char *fmt, ...);

/**
 * @brief Update sensor status flags for telemetry reporting
 * @details Compiles sensor presence, health, and enabled status from all subsystems
 * @return Bitmask of active sensor systems
 */
uint32_t update_sensor_status_flags();
```

#### GCS_MAVLINK Channel Class
**Purpose:** Individual MAVLink communication channel implementing the complete protocol stack.

**Source:** libraries/GCS_MAVLink/GCS_Common.cpp  
**Key Responsibilities:**
- MAVLink packet encoding, decoding, and validation
- Message routing and forwarding between channels
- Stream rate management and bandwidth adaptation
- Command processing and acknowledgment handling
- Buffer management and flow control

**Critical Methods:**
```cpp
/**
 * @brief Process incoming MAVLink message
 * @param msg Decoded MAVLink message structure
 * @details Routes message to appropriate handler based on message ID,
 *          performs authentication checks, and manages routing table
 */
void handle_message(const mavlink_message_t &msg);

/**
 * @brief Send queued messages within timing budget
 * @details Processes deferred message queue, applies rate limiting,
 *          and transmits messages based on priority and available bandwidth
 * @warning Must be called from main scheduler loop for proper timing
 */
void update_send();

/**
 * @brief Check available transmit buffer space
 * @return Number of bytes available for transmission
 * @note Used for flow control and buffer overflow prevention
 */
uint16_t txspace() const;
```

#### MAVLink_routing Engine
**Purpose:** Dynamic message routing and forwarding system for multi-link MAVLink networks.

**Source:** libraries/GCS_MAVLink/MAVLink_routing.cpp  
**Key Responsibilities:**
- Route learning from incoming message source addresses
- Message forwarding based on target system and component IDs
- Heartbeat propagation for network topology discovery
- Private channel filtering and Solo gimbal support
- ADSB traffic filtering and management

**Routing Theory and Implementation:**
The routing system implements a learned routing table that automatically discovers MAVLink network topology through message observation. Routes are learned from any message with a valid source system ID and component ID, enabling automatic forwarding without manual configuration.

**Critical Methods:**
```cpp
/**
 * @brief Process message for routing and forwarding
 * @param link Source MAVLink channel for the message
 * @param msg MAVLink message to process
 * @return true if message should be processed locally, false if only forwarded
 * @details Implements complete routing logic including:
 *          - Route learning from source addresses
 *          - Target extraction and validation
 *          - Local vs. remote processing decisions
 *          - Message forwarding to appropriate channels
 */
bool check_and_forward(GCS_MAVLINK &link, const mavlink_message_t &msg);

/**
 * @brief Learn or update route from incoming message
 * @param link Source channel
 * @param msg Message containing source system/component ID
 * @note Routes are learned from any valid message with source addressing
 */
void learn_route(GCS_MAVLINK &link, const mavlink_message_t &msg);
```

### Protocol Implementation Modules

#### Message Signing and Security
**Purpose:** MAVLink 2.0 cryptographic message authentication using HMAC-SHA256.

**Source:** libraries/GCS_MAVLink/GCS_Signing.cpp  
**Security Implementation:**
- 32-byte secret keys stored in persistent FRAM storage
- Anti-replay protection through monotonic timestamp validation
- Per-channel signing configuration with accept lists
- USB channel exemption for trusted local connections

**Key Security Features:**
```cpp
/**
 * @brief Handle SETUP_SIGNING message to initialize or rotate keys
 * @param msg MAVLink SETUP_SIGNING message
 * @warning Only accepts signing setup when vehicle is disarmed for security
 * @details Validates new signing key, stores in persistent storage,
 *          and activates signing on all channels immediately
 */
void handle_setup_signing(const mavlink_message_t &msg);

/**
 * @brief Update signing timestamp for anti-replay protection
 * @param timestamp_usec Microsecond timestamp from GPS or system clock
 * @note Timestamps must be monotonic to prevent replay attacks
 */
void update_signing_timestamp(uint64_t timestamp_usec);
```

#### Parameter Management System
**Purpose:** Bidirectional parameter synchronization between autopilot and ground control stations.

**Source:** libraries/GCS_MAVLink/GCS_Param.cpp  
**Implementation Features:**
- Asynchronous parameter streaming with flow control
- Individual parameter read/write with validation
- Bulk parameter list transfer with bandwidth management
- AP_Param integration with persistent storage and logging

**Parameter Protocol Implementation:**
```cpp
/**
 * @brief Handle PARAM_SET message to update parameter value
 * @param msg MAVLink PARAM_SET message
 * @details Validates parameter name and value, updates AP_Param storage,
 *          logs change event, and responds with current value
 * @warning Parameter changes are immediately persistent and may affect flight safety
 */
void handle_param_set(const mavlink_message_t &msg);

/**
 * @brief Stream parameters asynchronously with bandwidth control
 * @details Manages parameter queue, enforces rate limits,
 *          and handles flow control for bulk parameter transfers
 */
void queued_param_send();
```

#### Mission Item Protocols
**Purpose:** Upload and download of mission items including waypoints, rally points, and geofence.

**Source:** libraries/GCS_MAVLink/MissionItemProtocol_Waypoints.cpp  
**Protocol Architecture:**
The mission system implements three specialized protocols inheriting from a common base class:

- **MissionItemProtocol_Waypoints:** Navigation waypoint management via AP_Mission
- **MissionItemProtocol_Rally:** Rally point management via AP_Rally  
- **MissionItemProtocol_Fence:** Geofence management via AC_Fence

**Mission Protocol State Machine:**
```mermaid
stateDiagram-v2
    [*] --> Idle: Protocol Ready
    Idle --> ReceivingCount: MISSION_COUNT
    ReceivingCount --> ReceivingItems: Valid Count
    ReceivingItems --> ReceivingItems: MISSION_ITEM_INT
    ReceivingItems --> Complete: All Items Received
    ReceivingItems --> Timeout: No Response
    ReceivingItems --> Error: Invalid Item
    
    Idle --> SendingCount: MISSION_REQUEST_LIST
    SendingCount --> SendingItems: MISSION_REQUEST_INT
    SendingItems --> SendingItems: MISSION_REQUEST_INT
    SendingItems --> Complete: All Items Sent
    SendingItems --> Timeout: No Request
    
    Complete --> Idle: Mission Transfer Done
    Timeout --> Idle: Reset State
    Error --> Idle: Reset State
```

#### File Transfer Protocol (FTP)
**Purpose:** Remote file system access over MAVLink for log download and configuration management.

**Source:** libraries/GCS_MAVLink/GCS_FTP.cpp  
**FTP Implementation Features:**
- Asynchronous worker thread for non-blocking file operations
- Session management with timeout protection
- Directory operations: list, create, delete
- File operations: open, read, write, seek, rename, delete
- CRC32 integrity checking for large transfers
- Burst transfer mode for high-throughput operations

## Integration Guide

### Ground Control Station Integration

#### Basic MAVLink Connection Setup

**Connection Parameters:**
```cpp
// Example connection configuration
mavlink_channel_t channel = MAVLINK_COMM_0;
uint8_t system_id = 1;        // Autopilot system ID
uint8_t component_id = 1;     // Main autopilot component
uint32_t baud_rate = 57600;   // Standard telemetry baud rate
```

**Required Message Flow:**
1. **Heartbeat Exchange:** Continuous bidirectional heartbeat messages (1Hz minimum)
2. **Parameter Synchronization:** Request and cache all parameters on connection
3. **Mission Download:** Retrieve current mission if needed
4. **Telemetry Streaming:** Subscribe to required telemetry streams

#### Message Stream Configuration

ArduPilot organizes telemetry into logical streams with configurable rates:

| Stream Name | Default Rate | Key Messages | Purpose |
|-------------|-------------|--------------|---------|
| **RAW_SENSORS** | 2 Hz | IMU_RAW, PRESSURE, GPS_RAW | Raw sensor data |
| **EXT_STAT** | 2 Hz | SYS_STATUS, POWER_STATUS, BATTERY | System health |
| **RC_CHAN** | 2 Hz | RC_CHANNELS_RAW, RC_CHANNELS | Manual control input |
| **POSITION** | 3 Hz | GLOBAL_POSITION_INT, LOCAL_POSITION | Navigation data |
| **EXTRA1** | 10 Hz | ATTITUDE, VFR_HUD | Flight instruments |
| **EXTRA2** | 10 Hz | NAV_CONTROLLER_OUTPUT | Navigation status |
| **EXTRA3** | 3 Hz | AHRS, TERRAIN_REPORT | Advanced navigation |

**Stream Rate Configuration Example:**
```python
# Python example using pymavlink
def configure_streams(mavlink_connection):
    """Configure telemetry streams for ground control station"""
    stream_rates = {
        mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS: 2,
        mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS: 2,
        mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS: 2,
        mavutil.mavlink.MAV_DATA_STREAM_POSITION: 3,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA1: 10,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA2: 10,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA3: 3,
    }
    
    for stream_id, rate in stream_rates.items():
        mavlink_connection.mav.request_data_stream_send(
            mavlink_connection.target_system,
            mavlink_connection.target_component,
            stream_id,
            rate,
            1  # start_stop (1=start, 0=stop)
        )
```

#### Command and Control Interface

**Command Processing Pattern:**
```cpp
/**
 * @brief Send MAVLink command with acknowledgment handling
 * @param command MAV_CMD command type
 * @param param1-param7 Command-specific parameters
 * @return Command result (ACCEPTED, DENIED, etc.)
 */
MAV_RESULT send_command_long(MAV_CMD command, 
                           float param1, float param2, float param3, float param4,
                           float param5, float param6, float param7) {
    mavlink_command_long_t cmd = {};
    cmd.target_system = target_system;
    cmd.target_component = target_component;
    cmd.command = command;
    cmd.param1 = param1;
    cmd.param2 = param2;
    cmd.param3 = param3;
    cmd.param4 = param4;
    cmd.param5 = param5;
    cmd.param6 = param6;
    cmd.param7 = param7;
    
    // Send command and wait for acknowledgment
    send_message(MAVLINK_MSG_ID_COMMAND_LONG, &cmd);
    return wait_for_command_ack(command);
}
```

### Companion Computer Integration

#### ROS2/DDS Integration via Micro-XRCE-DDS

ArduPilot supports ROS2 integration through the Micro-XRCE-DDS client, enabling seamless communication with ROS2 ecosystems.

**DDS Configuration:**
```cpp
// Enable DDS client in ArduPilot parameters
DDS_ENABLE = 1          // Enable DDS client
DDS_UDP_PORT = 2019     // UDP port for DDS communication
SERIAL1_PROTOCOL = 45   // DDS on SERIAL1
SERIAL1_BAUD = 115200   // DDS baud rate
```

**ROS2 Integration Example:**
```python
#!/usr/bin/env python3
"""ROS2 node for ArduPilot integration"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from ardupilot_msgs.msg import GlobalPosition

class ArduPilotBridge(Node):
    def __init__(self):
        super().__init__('ardupilot_bridge')
        
        # Subscribe to ArduPilot position
        self.position_sub = self.create_subscription(
            GlobalPosition,
            '/ap/global_position/global_position',
            self.position_callback,
            10
        )
        
        # Publish pose for navigation stack
        self.pose_pub = self.create_publisher(
            PoseStamped,
            '/current_pose',
            10
        )
    
    def position_callback(self, msg):
        """Convert ArduPilot position to ROS2 pose"""
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        
        # Convert GPS coordinates to local frame
        pose.pose.position.x = msg.longitude * 1e-7
        pose.pose.position.y = msg.latitude * 1e-7
        pose.pose.position.z = msg.altitude * 1e-3
        
        self.pose_pub.publish(pose)
```

#### Serial Control and Device Tunneling

The SERIAL_CONTROL message enables tunneling of arbitrary serial protocols through MAVLink:

```cpp
/**
 * @brief Tunnel GPS configuration commands to autopilot
 * @param port_id Serial port identifier (0-9)
 * @param data Configuration data to send
 * @param timeout_ms Maximum wait time for response
 */
void tunnel_gps_config(uint8_t port_id, const uint8_t* data, uint16_t len) {
    mavlink_serial_control_t serial_msg = {};
    serial_msg.device = SERIAL_CONTROL_DEV_GPS1;
    serial_msg.flags = SERIAL_CONTROL_FLAG_EXCLUSIVE | 
                      SERIAL_CONTROL_FLAG_RESPOND;
    serial_msg.timeout = 1000;  // 1 second timeout
    serial_msg.baudrate = 38400; // GPS baud rate
    serial_msg.count = len;
    memcpy(serial_msg.data, data, len);
    
    send_message(MAVLINK_MSG_ID_SERIAL_CONTROL, &serial_msg);
}
```

## Configuration Parameters

The GCS_MAVLink library provides extensive configuration through AP_Param parameters, enabling runtime customization of communication behavior.

### Core Communication Parameters

#### System Identification Parameters

| Parameter | Type | Default | Description | Safety Impact |
|-----------|------|---------|-------------|---------------|
| **SYSID_THISMAV** | INT8 | 1 | MAVLink system ID for this vehicle | **CRITICAL** - Must be unique in network |
| **SYSID_MYGCS** | INT8 | 255 | MAVLink system ID of primary ground station | **HIGH** - Affects command authority |

**Parameter Details:**
```cpp
/**
 * @brief MAVLink system ID configuration
 * @details Each vehicle in a MAVLink network must have a unique system ID
 *          to prevent command routing conflicts and ensure message delivery
 * @warning Duplicate system IDs will cause unpredictable behavior and 
 *          potential loss of vehicle control
 * @range 1-255
 * @default 1
 * @group SYSID_THISMAV
 */
AP_GROUPINFO("SYSID_THISMAV", 0, GCS, sysid_this_mav, 1);
```

#### Stream Rate Parameters

Each telemetry stream has individual rate control parameters:

| Parameter Pattern | Range | Units | Purpose |
|------------------|-------|-------|---------|
| **SR0_RAW_SENS** | 0-50 | Hz | Channel 0 raw sensor data rate |
| **SR0_EXT_STAT** | 0-50 | Hz | Channel 0 extended status rate |
| **SR0_RC_CHAN** | 0-50 | Hz | Channel 0 RC channel data rate |
| **SR0_POSITION** | 0-50 | Hz | Channel 0 position data rate |
| **SR0_EXTRA1** | 0-50 | Hz | Channel 0 attitude and instruments |
| **SR0_EXTRA2** | 0-50 | Hz | Channel 0 navigation data |
| **SR0_EXTRA3** | 0-50 | Hz | Channel 0 advanced navigation |
| **SR0_PARAMS** | 0-50 | Hz | Channel 0 parameter stream rate |

**Channel-Specific Configuration:**
Replace "SR0" with "SR1", "SR2", etc. for additional channels. Setting a rate to 0 disables that message stream entirely.

#### Advanced Configuration Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| **SR0_ADSB** | INT16 | 0-50 | 5 | ADS-B traffic report rate (Hz) |
| **OPTIONS** | BITMASK | 0-65535 | 0 | MAVLink communication options |
| **OPTION_BITS** | BITMASK | - | - | Advanced protocol options |

**Options Bitmask Values:**
```cpp
enum class Option {
    SIGNING_DISABLED = 0,           // Disable MAVLink2 signing
    FORWARD_UNKNOWN = 1,            // Forward unknown messages
    HIGH_LATENCY = 2,               // Enable high-latency mode
    PRIVATE_CHANNEL = 3,            // Mark channel as private
    MAVLINK1_ONLY = 4,              // Force MAVLink v1.0 protocol
    SERIAL_CONTROL_ENABLED = 5,     // Enable serial control tunneling
    MISSION_STATE_CHECKING = 6,     // Enhanced mission validation
};

/**
 * @brief Configure MAVLink options for channel 0
 * @param options Bitmask of option flags
 * @warning Some options affect security and should only be changed by experts
 */
void configure_mavlink_options(uint16_t options) {
    // Example: Enable signing and mission checking
    options |= (1 << static_cast<uint8_t>(Option::SIGNING_DISABLED)) ? 0 : 1;
    options |= (1 << static_cast<uint8_t>(Option::MISSION_STATE_CHECKING));
    // Set parameter through GCS interface
}
```

### Security Configuration

#### Message Signing Parameters

MAVLink 2.0 message signing provides cryptographic authentication to prevent unauthorized commands and detect message tampering.

**Signing Configuration Process:**
1. **Generate Secret Key:** Use cryptographically secure random number generator
2. **Set Initial Timestamp:** Sync with GPS time or system clock  
3. **Upload via SETUP_SIGNING:** Send key and timestamp to autopilot
4. **Enable Signing:** Configure accept lists for unsigned messages

**Security Implementation Example:**
```python
def setup_mavlink_signing(mavlink_conn, secret_key, initial_timestamp):
    """
    Configure MAVLink message signing for secure communications
    
    Args:
        mavlink_conn: MAVLink connection object
        secret_key: 32-byte cryptographic key
        initial_timestamp: Initial timestamp (GPS time in microseconds)
    
    Warning:
        Vehicle must be disarmed for security when setting up signing.
        Keep secret key secure and use unique keys per vehicle.
    """
    if len(secret_key) != 32:
        raise ValueError("Secret key must be exactly 32 bytes")
    
    # Send SETUP_SIGNING message
    mavlink_conn.mav.setup_signing_send(
        mavlink_conn.target_system,
        mavlink_conn.target_component,
        initial_timestamp,
        secret_key
    )
    
    print("MAVLink signing configured - all future messages will be authenticated")
```

### Channel-Specific Configuration

Each MAVLink channel can be independently configured for different use cases:

#### Channel Use Cases

| Channel | Typical Use | Baud Rate | Protocol Options |
|---------|-------------|-----------|------------------|
| **Channel 0 (SERIAL0)** | Primary GCS via USB | 115200 | Full protocol, no signing |
| **Channel 1 (SERIAL1)** | Telemetry radio | 57600 | Rate-limited, signing enabled |
| **Channel 2 (SERIAL2)** | Companion computer | 921600 | Full bandwidth, EXTRA3 enabled |
| **Channel 3 (SERIAL3)** | Secondary GCS | 57600 | Backup link, minimal streams |

#### Bandwidth Optimization

**Low Bandwidth Configuration (< 1200 bps):**
```cpp
// Minimal stream rates for low bandwidth links
SR1_RAW_SENS = 0    // Disable raw sensor data
SR1_EXT_STAT = 1    // Minimal system status (1 Hz)
SR1_RC_CHAN = 0     // Disable RC channel data
SR1_POSITION = 1    // Essential position data (1 Hz)
SR1_EXTRA1 = 2      // Basic attitude data (2 Hz)
SR1_EXTRA2 = 1      // Navigation status (1 Hz)
SR1_EXTRA3 = 0      // Disable advanced navigation
SR1_PARAMS = 0      // Disable parameter streaming
```

**High Bandwidth Configuration (> 100 kbps):**
```cpp
// Maximum data rates for high bandwidth links
SR2_RAW_SENS = 10   // Full sensor data (10 Hz)
SR2_EXT_STAT = 5    // Complete system status (5 Hz)
SR2_RC_CHAN = 5     // RC channel monitoring (5 Hz)
SR2_POSITION = 10   // High-rate position (10 Hz)
SR2_EXTRA1 = 20     // High-rate attitude (20 Hz)
SR2_EXTRA2 = 10     // Navigation data (10 Hz)
SR2_EXTRA3 = 5      // Advanced navigation (5 Hz)
SR2_PARAMS = 5      // Parameter streaming (5 Hz)
```

## Testing Procedures

### Unit Testing Framework

The GCS_MAVLink library includes comprehensive unit tests using the ArduPilot test framework:

#### Running MAVLink Unit Tests

**Test Execution:**
```bash
# Build and run all GCS_MAVLink unit tests
cd ArduPilot
./waf build --target test_gcs_mavlink
./build/sitl/tests/test_gcs_mavlink

# Run specific test suites
./waf test --match "*mavlink*"

# Run with verbose output for debugging
./waf test --match "*mavlink*" -v
```

**Key Test Categories:**
- **Message Encoding/Decoding:** Verify MAVLink packet format compliance
- **Routing Logic:** Test multi-channel message forwarding
- **Parameter Protocol:** Validate parameter synchronization
- **Mission Protocol:** Test waypoint upload/download
- **Signing Verification:** Cryptographic authentication tests

#### Example Test Implementation

```cpp
/**
 * @brief Test MAVLink message routing functionality
 * @details Verifies that messages are correctly routed between channels
 *          based on system ID and component ID addressing
 */
TEST(GCS_MAVLink, MessageRouting) {
    // Setup test environment
    GCS_Dummy gcs_dummy;
    MAVLink_routing router;
    
    // Create test message with specific target
    mavlink_message_t test_msg;
    mavlink_heartbeat_t heartbeat = {};
    heartbeat.type = MAV_TYPE_QUADROTOR;
    heartbeat.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
    
    mavlink_msg_heartbeat_encode(1, 1, &test_msg, &heartbeat);
    
    // Test route learning
    bool should_process = router.check_and_forward(gcs_dummy, test_msg);
    EXPECT_TRUE(should_process);
    
    // Verify route was learned
    uint8_t learned_sysid, learned_compid;
    mavlink_channel_t learned_channel;
    bool route_found = router.find_by_mavtype_and_compid(
        MAV_TYPE_QUADROTOR, 1, learned_sysid, learned_channel);
    
    EXPECT_TRUE(route_found);
    EXPECT_EQ(learned_sysid, 1);
}

/**
 * @brief Test parameter protocol implementation
 * @details Validates parameter read, write, and streaming functionality
 */
TEST(GCS_MAVLink, ParameterProtocol) {
    // Test parameter read request
    mavlink_message_t param_request;
    mavlink_param_request_read_t request = {};
    strncpy(request.param_id, "SYSID_THISMAV", 16);
    request.target_system = 1;
    request.target_component = 1;
    
    mavlink_msg_param_request_read_encode(255, 190, &param_request, &request);
    
    // Process parameter request
    GCS_MAVLINK test_link;
    test_link.handle_param_request_read(param_request);
    
    // Verify parameter response is queued
    EXPECT_GT(test_link.param_replies.size(), 0);
}
```

### Software-in-the-Loop (SITL) Testing

SITL provides comprehensive integration testing for MAVLink functionality:

#### SITL MAVLink Test Configuration

**Basic SITL Setup:**
```bash
# Start SITL with MAVLink logging enabled
cd ArduPilot
sim_vehicle.py -v ArduCopter --out=127.0.0.1:14550 --out=127.0.0.1:14551 \
    --console --map --aircraft=test_mavlink

# Enable MAVLink debugging
param set LOG_MAVLINK 1
param set LOG_REPLAY 1
```

**Multi-Channel Testing:**
```python
#!/usr/bin/env python3
"""
MAVLink multi-channel integration test
Tests message routing, signing, and protocol functionality
"""

import time
from pymavlink import mavutil

def test_multichannel_mavlink():
    """Test MAVLink functionality across multiple channels"""
    
    # Connect to primary and secondary channels
    primary = mavutil.mavlink_connection('127.0.0.1:14550')
    secondary = mavutil.mavlink_connection('127.0.0.1:14551')
    
    # Wait for heartbeat from both channels
    primary.wait_heartbeat()
    secondary.wait_heartbeat()
    
    print("Connected to both MAVLink channels")
    
    # Test parameter synchronization
    test_parameter_sync(primary, secondary)
    
    # Test message routing
    test_message_routing(primary, secondary)
    
    # Test signing if enabled
    if primary.signing:
        test_message_signing(primary)

def test_parameter_sync(conn1, conn2):
    """Test parameter synchronization between channels"""
    
    # Request parameter list from both channels
    conn1.mav.param_request_list_send(conn1.target_system, conn1.target_component)
    conn2.mav.param_request_list_send(conn2.target_system, conn2.target_component)
    
    # Collect parameters from both channels
    params1 = {}
    params2 = {}
    
    timeout = time.time() + 30  # 30 second timeout
    while time.time() < timeout:
        msg1 = conn1.recv_match(type='PARAM_VALUE', blocking=False)
        msg2 = conn2.recv_match(type='PARAM_VALUE', blocking=False)
        
        if msg1:
            params1[msg1.param_id] = msg1.param_value
        if msg2:
            params2[msg2.param_id] = msg2.param_value
        
        if len(params1) > 100 and len(params2) > 100:
            break
    
    # Verify parameter consistency
    common_params = set(params1.keys()) & set(params2.keys())
    assert len(common_params) > 50, "Insufficient common parameters"
    
    for param in common_params:
        assert params1[param] == params2[param], f"Parameter {param} mismatch"
    
    print(f"Parameter sync test passed: {len(common_params)} parameters verified")

def test_message_routing(conn1, conn2):
    """Test message routing between channels"""
    
    # Send command on primary channel
    conn1.mav.command_long_send(
        conn1.target_system, conn1.target_component,
        mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES,
        0, 1, 0, 0, 0, 0, 0, 0
    )
    
    # Verify response received
    response = conn1.recv_match(type='COMMAND_ACK', timeout=5)
    assert response is not None, "No command acknowledgment received"
    assert response.command == mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES
    
    print("Message routing test passed")

if __name__ == "__main__":
    test_multichannel_mavlink()
    print("All MAVLink integration tests passed!")
```

### Hardware-in-the-Loop (HIL) Testing

HIL testing validates MAVLink functionality on actual hardware with simulated sensors:

#### HIL Test Setup

**Hardware Configuration:**
```bash
# Configure autopilot for HIL mode
param set SIM_HIL_MODE 1
param set AHRS_EKF_TYPE 10
param set GPS_TYPE 100

# Enable MAVLink HIL messages
param set HIL_MODE 1
param set HIL_SERVOS 1
```

**HIL Test Script:**
```python
def setup_hil_testing(mavlink_conn):
    """Setup Hardware-in-the-Loop testing environment"""
    
    # Enable HIL mode
    mavlink_conn.mav.command_long_send(
        mavlink_conn.target_system,
        mavlink_conn.target_component,
        mavutil.mavlink.MAV_CMD_SET_HIL_MODE,
        0, 1, 0, 0, 0, 0, 0, 0  # Enable HIL
    )
    
    # Start sending HIL sensor data
    send_hil_sensor_data(mavlink_conn)
    
    # Verify HIL state is active
    verify_hil_status(mavlink_conn)

def send_hil_sensor_data(conn):
    """Send simulated sensor data for HIL testing"""
    
    timestamp = int(time.time() * 1000000)  # Microseconds
    
    # Send HIL GPS data
    conn.mav.hil_gps_send(
        timestamp,
        3,  # GPS fix type (3D fix)
        -35.363261 * 1e7,  # Latitude
        149.165230 * 1e7,  # Longitude
        584000,  # Altitude (mm)
        65535,   # Horizontal dilution
        65535,   # Vertical dilution
        0,       # Ground speed (cm/s)
        0,       # Course over ground
        10       # Satellites visible
    )
    
    # Send HIL IMU data
    conn.mav.hil_sensor_send(
        timestamp,
        0, 0, 0,        # Gyro (rad/s)
        0, 0, -9.81,    # Accel (m/s²)
        0, 0, 0,        # Magnetometer
        0,              # Absolute pressure
        0,              # Differential pressure
        584,            # Pressure altitude
        25.0,           # Temperature
        0               # Fields updated bitmask
    )
```

### Debugging and Diagnostics

#### MAVLink Message Analysis

**Message Logging and Analysis:**
```bash
# Enable comprehensive MAVLink logging
param set LOG_BITMASK 131071
param set LOG_MAVLINK 1

# Start logging
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600 --aircraft=test_logs

# Analyze logs with MAVExplorer
mavexplorer.py test_logs/flight.bin
```

**Common Debugging Techniques:**

1. **Message Flow Analysis:**
```python
# Monitor specific message types
mavproxy.py --master=udp:127.0.0.1:14550 --cmd="
module load message
message add HEARTBEAT SYS_STATUS GLOBAL_POSITION_INT
"
```

2. **Parameter Validation:**
```bash
# Compare parameter values
mavproxy.py --cmd="param show SR*"
mavproxy.py --cmd="param show SYSID*"
```

3. **Connection Diagnostics:**
```python
def diagnose_mavlink_connection(conn):
    """Diagnose MAVLink connection health"""
    
    # Check heartbeat reception
    heartbeat = conn.recv_match(type='HEARTBEAT', timeout=10)
    if not heartbeat:
        print("ERROR: No heartbeat received")
        return False
    
    # Check system status
    status = conn.recv_match(type='SYS_STATUS', timeout=5)
    if status:
        print(f"Battery: {status.battery_remaining}%")
        print(f"CPU Load: {status.load / 10.0}%")
        print(f"Sensors: 0x{status.onboard_control_sensors_health:08x}")
    
    # Check parameter count
    conn.mav.param_request_list_send(conn.target_system, conn.target_component)
    param_count = 0
    timeout = time.time() + 10
    
    while time.time() < timeout:
        msg = conn.recv_match(type='PARAM_VALUE', timeout=1)
        if msg:
            param_count += 1
            if param_count >= msg.param_count:
                break
    
    print(f"Parameters received: {param_count}")
    return param_count > 0
```

### Performance Testing

#### Bandwidth and Latency Testing

**Throughput Measurement:**
```python
def measure_mavlink_throughput(conn, duration_seconds=60):
    """Measure MAVLink message throughput and latency"""
    
    start_time = time.time()
    message_count = 0
    byte_count = 0
    latencies = []
    
    while time.time() - start_time < duration_seconds:
        # Send timestamped ping
        timestamp = int(time.time() * 1000000)
        conn.mav.ping_send(timestamp, 0, 0, 0)
        
        # Collect all messages
        msg = conn.recv_match(timeout=0.1)
        if msg:
            message_count += 1
            byte_count += msg.get_msgbuf().__len__()
            
            # Calculate latency for ping responses
            if msg.get_type() == 'PING':
                latency = (time.time() * 1000000 - msg.time_usec) / 1000.0  # ms
                latencies.append(latency)
    
    duration = time.time() - start_time
    throughput_msg_per_sec = message_count / duration
    throughput_bytes_per_sec = byte_count / duration
    avg_latency = sum(latencies) / len(latencies) if latencies else 0
    
    print(f"Throughput: {throughput_msg_per_sec:.1f} msg/s, {throughput_bytes_per_sec:.0f} bytes/s")
    print(f"Average latency: {avg_latency:.1f} ms")
    
    return {
        'messages_per_second': throughput_msg_per_sec,
        'bytes_per_second': throughput_bytes_per_sec,
        'average_latency_ms': avg_latency
    }
```

**Load Testing:**
```python
def stress_test_mavlink(conn, concurrent_commands=10, duration=300):
    """Stress test MAVLink system with multiple concurrent operations"""
    
    import threading
    import queue
    
    results = queue.Queue()
    
    def command_worker():
        """Worker thread sending continuous commands"""
        start_time = time.time()
        commands_sent = 0
        
        while time.time() - start_time < duration:
            # Send various command types
            conn.mav.command_long_send(
                conn.target_system, conn.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES,
                0, 1, 0, 0, 0, 0, 0, 0
            )
            commands_sent += 1
            time.sleep(0.1)  # 10 Hz command rate
        
        results.put(commands_sent)
    
    # Start worker threads
    threads = []
    for i in range(concurrent_commands):
        thread = threading.Thread(target=command_worker)
        thread.start()
        threads.append(thread)
    
    # Monitor system health during test
    monitor_system_health(conn, duration)
    
    # Wait for completion
    for thread in threads:
        thread.join()
    
    # Collect results
    total_commands = 0
    while not results.empty():
        total_commands += results.get()
    
    print(f"Stress test completed: {total_commands} commands sent")
    return total_commands

def monitor_system_health(conn, duration):
    """Monitor system health during stress testing"""
    
    start_time = time.time()
    health_data = []
    
    while time.time() - start_time < duration:
        status = conn.recv_match(type='SYS_STATUS', timeout=1)
        if status:
            health_data.append({
                'timestamp': time.time(),
                'cpu_load': status.load / 10.0,
                'battery': status.battery_remaining,
                'sensors_health': status.onboard_control_sensors_health
            })
        time.sleep(1)  # 1 Hz monitoring
    
    # Analyze health trends
    if health_data:
        avg_cpu = sum(d['cpu_load'] for d in health_data) / len(health_data)
        max_cpu = max(d['cpu_load'] for d in health_data)
        print(f"System health - Average CPU: {avg_cpu:.1f}%, Peak CPU: {max_cpu:.1f}%")
    
    return health_data
```

This comprehensive testing framework ensures the GCS_MAVLink library maintains reliable performance across diverse deployment scenarios and validates all critical communication pathways for safe autonomous vehicle operations.

---

**Note:** This documentation reflects the current implementation of the GCS_MAVLink library as of the latest ArduPilot firmware versions. For the most up-to-date information and specific configuration guidance, refer to the ArduPilot documentation at https://ardupilot.org/dev/.