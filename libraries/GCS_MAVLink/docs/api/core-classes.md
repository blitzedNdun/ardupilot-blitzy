# GCS MAVLink Core Classes API Reference

## Overview

The ArduPilot Ground Control Station (GCS) MAVLink communication system provides comprehensive bidirectional communication between autopilots and ground control stations, companion computers, and other MAVLink-enabled devices. This documentation covers the core classes responsible for MAVLink protocol implementation, message handling, and telemetry streaming.

## Architecture Overview

The GCS MAVLink system implements a multi-layered architecture:

- **GCS Singleton**: Global controller managing multiple communication channels and coordinating message distribution
- **GCS_MAVLINK Transport**: Individual channel handlers implementing MAVLink protocol communication
- **Message Processing**: Comprehensive command handling, telemetry streaming, and protocol management
- **Channel Management**: Multi-channel support with priority-based routing and flow control

### Key Features

- MAVLink 2.0 protocol support with backward compatibility
- Multi-channel communication (up to 8 simultaneous connections)
- Message signing for secure communications
- Adaptive telemetry streaming with bandwidth management
- Parameter synchronization and mission management
- Private channel support for point-to-point protocols

---

## Class: GCS

### Overview

The GCS class serves as the singleton controller for all MAVLink communication channels in ArduPilot. It coordinates message distribution, manages channel lifecycles, and provides unified access to telemetry and command processing across multiple concurrent connections.

**File Location**: `libraries/GCS_MAVLink/GCS.h` and `libraries/GCS_MAVLink/GCS.cpp`

### Class Declaration

```cpp
class GCS {
public:
    GCS();
    static class GCS *get_singleton();
    
    // Core virtual methods that must be implemented by vehicle-specific subclasses
    virtual uint32_t custom_mode() const = 0;
    virtual MAV_TYPE frame_type() const = 0;
    virtual const char* frame_string() const { return nullptr; }
    virtual GCS_MAVLINK *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) = 0;
    
    // Channel access methods
    virtual GCS_MAVLINK *chan(const uint8_t ofs) = 0;
    virtual const GCS_MAVLINK *chan(const uint8_t ofs) const = 0;
    uint8_t num_gcs() const { return _num_gcs; }
    
    // Parameter configuration
    static const struct AP_Param::GroupInfo var_info[];
};
```

### Public Methods

#### Singleton Management

**`static GCS *get_singleton()`**
- **Purpose**: Returns the global GCS singleton instance
- **Returns**: Pointer to the global GCS instance, or nullptr if not initialized
- **Thread Safety**: Thread-safe for read access
- **Usage**: Primary access point for all GCS functionality throughout ArduPilot

```cpp
// Example usage
GCS *gcs_instance = GCS::get_singleton();
if (gcs_instance != nullptr) {
    gcs_instance->send_text(MAV_SEVERITY_INFO, "System initialized");
}
```

#### System Information

**`virtual uint32_t custom_mode() const = 0`**
- **Purpose**: Returns vehicle-specific custom mode value for MAVLink heartbeat messages
- **Returns**: 32-bit custom mode value representing current flight mode
- **Implementation**: Must be overridden by vehicle-specific GCS subclasses
- **Usage**: Called automatically during heartbeat generation

**`virtual MAV_TYPE frame_type() const = 0`**
- **Purpose**: Returns MAVLink frame type identifier for this vehicle
- **Returns**: MAV_TYPE enumeration value (e.g., MAV_TYPE_QUADROTOR, MAV_TYPE_FIXED_WING)
- **Implementation**: Must be overridden by vehicle-specific GCS subclasses
- **Usage**: Identifies vehicle type to ground control stations

**`virtual const char* frame_string() const`**
- **Purpose**: Returns human-readable frame type description
- **Returns**: String describing vehicle frame configuration, or nullptr for default
- **Implementation**: Optional override in vehicle-specific subclasses
- **Usage**: Provides detailed frame information for ground control displays

#### Channel Management

**`virtual GCS_MAVLINK *chan(const uint8_t ofs) = 0`**
- **Purpose**: Returns mutable pointer to specific MAVLink channel
- **Parameters**:
  - `ofs`: Channel offset (0-based index, range 0 to MAVLINK_COMM_NUM_BUFFERS-1)
- **Returns**: Pointer to GCS_MAVLINK instance for the channel, or nullptr if invalid
- **Thread Safety**: Must be called from main thread context
- **Usage**: Access specific channel for direct message operations

**`virtual const GCS_MAVLINK *chan(const uint8_t ofs) const = 0`**
- **Purpose**: Returns immutable pointer to specific MAVLink channel
- **Parameters**:
  - `ofs`: Channel offset (0-based index)
- **Returns**: Const pointer to GCS_MAVLINK instance, or nullptr if invalid
- **Usage**: Read-only access to channel properties and status

**`uint8_t num_gcs() const`**
- **Purpose**: Returns the number of configured GCS channels
- **Returns**: Count of valid GCS_MAVLINK instances (typically 1-8)
- **Usage**: Iterate through all available channels

```cpp
// Example: Send message to all active channels
GCS *gcs = GCS::get_singleton();
for (uint8_t i = 0; i < gcs->num_gcs(); i++) {
    GCS_MAVLINK *channel = gcs->chan(i);
    if (channel != nullptr && channel->is_active()) {
        channel->send_text(MAV_SEVERITY_INFO, "Status update");
    }
}
```

#### Message Broadcasting

**`void send_message(enum ap_message id)`**
- **Purpose**: Broadcasts message to all active MAVLink channels
- **Parameters**:
  - `id`: ap_message enumeration identifying the message type to send
- **Behavior**: Automatically handles channel-specific rate limiting and prioritization
- **Performance**: Non-blocking operation using deferred message queues
- **Usage**: Primary method for system-wide message distribution

**`void send_text(MAV_SEVERITY severity, const char *fmt, ...) FMT_PRINTF(3, 4)`**
- **Purpose**: Sends formatted text message to all active channels
- **Parameters**:
  - `severity`: MAV_SEVERITY level (EMERGENCY to DEBUG)
  - `fmt`: Printf-style format string
  - `...`: Variable arguments for format string
- **Buffer Management**: Uses internal 256-byte buffer with overflow protection
- **Thread Safety**: Thread-safe with internal semaphore protection
- **Usage**: Primary method for status messages and debugging output

```cpp
// Example usage
gcs().send_text(MAV_SEVERITY_WARNING, "Battery voltage low: %.1fV", battery_voltage);
gcs().send_text(MAV_SEVERITY_INFO, "Waypoint %d reached", current_waypoint);
```

**`void send_textv(MAV_SEVERITY severity, const char *fmt, va_list arg_list)`**
- **Purpose**: Sends formatted text message using va_list arguments
- **Parameters**:
  - `severity`: Message severity level
  - `fmt`: Printf-style format string
  - `arg_list`: Pre-initialized va_list argument list
- **Usage**: Lower-level interface for custom text formatting implementations

**`virtual void send_textv(MAV_SEVERITY severity, const char *fmt, va_list arg_list, uint8_t mask)`**
- **Purpose**: Sends text message to specific channel subset
- **Parameters**:
  - `severity`: Message severity level
  - `fmt`: Format string
  - `arg_list`: Variable argument list
  - `mask`: Bitmask selecting target channels
- **Usage**: Selective message routing for private or high-priority communications

#### Parameter Management

**`void send_parameter_value(const char *param_name, ap_var_type param_type, float param_value)`**
- **Purpose**: Broadcasts parameter value to all channels
- **Parameters**:
  - `param_name`: Parameter name (must be null-terminated, max 16 characters)
  - `param_type`: AP_Param type enumeration
  - `param_value`: Current parameter value as float
- **Validation**: Automatically handles type conversion and range validation
- **Usage**: System-wide parameter synchronization

#### System Status

**`uint8_t statustext_send_channel_mask() const`**
- **Purpose**: Returns bitmask of channels configured to receive statustext messages
- **Returns**: 8-bit mask with bits set for active statustext channels
- **Usage**: Optimize message routing for status and debugging text

**`uint8_t sysid_gcs() const`**
- **Purpose**: Returns configured ground control station system ID
- **Returns**: MAVLink system ID expected for incoming GCS messages (1-255)
- **Configuration**: Set via GCS_GCS_SYSID parameter
- **Usage**: Message filtering and routing decisions

**`uint32_t sysid_mygcs_last_seen_time_ms() const`**
- **Purpose**: Returns timestamp of last valid traffic from designated GCS
- **Returns**: Millisecond timestamp from AP_HAL::millis()
- **Usage**: Communication health monitoring and failsafe triggers

**`void sysid_mygcs_seen(uint32_t seen_time_ms)`**
- **Purpose**: Updates last-seen timestamp for GCS traffic
- **Parameters**:
  - `seen_time_ms`: Current timestamp in milliseconds
- **Usage**: Called internally when valid GCS traffic detected

#### Mission Management

**`void send_mission_item_reached_message(uint16_t mission_index)`**
- **Purpose**: Notifies all channels that a mission waypoint has been reached
- **Parameters**:
  - `mission_index`: Zero-based mission item index that was reached
- **Protocol**: Generates MISSION_ITEM_REACHED MAVLink message
- **Usage**: Automatic mission progress reporting

**`void send_named_float(const char *name, float value) const`**
- **Purpose**: Broadcasts named value as MAVLink NAMED_VALUE_FLOAT message
- **Parameters**:
  - `name`: Descriptive name for the value (max 10 characters)
  - `value`: Floating-point value to transmit
- **Usage**: Custom telemetry and debugging data transmission

#### System Lifecycle

**`void init()`**
- **Purpose**: Initializes GCS subsystem and sets up MAVLink system ID
- **Timing**: Called once during system startup after parameter loading
- **Dependencies**: Requires AP_Param system to be initialized
- **Side Effects**: Sets global mavlink_system.sysid value

**`void setup_console()`**
- **Purpose**: Configures console port for MAVLink communication
- **Usage**: Called during system initialization for primary telemetry setup

**`void setup_uarts()`**
- **Purpose**: Discovers and configures all available UART ports for MAVLink
- **Protocol Detection**: Automatically identifies MAVLink-configured serial ports
- **Channel Creation**: Instantiates GCS_MAVLINK objects for each discovered port

**`void update_send()`**
- **Purpose**: Processes outbound message queues for all channels
- **Timing**: Called from main scheduler loop at configurable rate (typically 50Hz)
- **Performance**: Time-bounded execution to maintain real-time constraints
- **Load Balancing**: Rotates through channels to prevent starvation

**`void update_receive()`**
- **Purpose**: Processes incoming messages from all active channels
- **Timing**: Called from main scheduler loop
- **Message Parsing**: Handles MAVLink protocol parsing and validation
- **Command Dispatch**: Routes validated commands to appropriate handlers

#### Advanced Features

**`bool get_allow_param_set() const`**
- **Purpose**: Returns whether parameter modifications are currently allowed
- **Returns**: True if PARAM_SET messages and file uploads should be processed
- **Security**: Allows temporary blocking of parameter changes during critical operations

**`void set_allow_param_set(bool new_allowed)`**
- **Purpose**: Controls whether parameter modifications are accepted
- **Parameters**:
  - `new_allowed`: True to allow parameter changes, false to block them
- **Usage**: Temporary protection during firmware updates or critical operations

**`bool out_of_time() const`**
- **Purpose**: Indicates if message processing should yield to main flight control
- **Returns**: True if insufficient time remains in current scheduler slice
- **Real-time**: Ensures flight control loops maintain priority over communications

**`MAV_RESULT set_message_interval(uint8_t port_num, uint32_t msg_id, int32_t interval_us)`**
- **Purpose**: Configures message transmission interval for specific port and message
- **Parameters**:
  - `port_num`: Serial port number (0-based)
  - `msg_id`: MAVLink message ID to configure
  - `interval_us`: Transmission interval in microseconds (-1 to disable)
- **Returns**: MAV_RESULT indicating success or failure reason
- **Usage**: Runtime telemetry rate configuration

### Configuration Parameters

The GCS class provides comprehensive parameter configuration through the AP_Param system:

#### Core System Parameters

**`GCS_SYSID` (AP_Int16)**
- **Purpose**: MAVLink system ID for this vehicle
- **Range**: 1-255
- **Default**: 1 (2 for AntennaTracker)
- **Usage**: Identifies this vehicle on MAVLink network
- **Impact**: Must be unique among vehicles on same network

**`GCS_GCS_SYSID` (AP_Int16)**  
- **Purpose**: Expected system ID of primary ground control station
- **Range**: 1-255
- **Default**: 255 (accept from any GCS)
- **Usage**: Message filtering and security
- **Behavior**: When set to specific value, only accepts control commands from that GCS

**`GCS_OPTIONS` (AP_Enum16)**
- **Purpose**: Bitmask controlling various GCS behaviors
- **Bit 0**: GCS_SYSID_ENFORCE - Only accept MAVLink from configured GCS_SYSID
- **Default**: 0 (all options disabled)
- **Usage**: Security and protocol behavior customization

**`GCS_TELEM_DELAY` (AP_Int8)**
- **Purpose**: Startup delay for telemetry transmission
- **Range**: 0-30 seconds
- **Default**: 0 (no delay)
- **Usage**: Prevents radio module initialization issues
- **Application**: Particularly useful for XBee radios that can be damaged by early traffic

#### Channel-Specific Parameters

Each MAVLink channel (1-8) has its own parameter group with configurable stream rates:

**`GCS1_RAW_SENS`, `GCS2_RAW_SENS`, etc. (AP_Int16)**
- **Purpose**: Raw sensor data stream rate
- **Units**: Hz (messages per second)  
- **Range**: 0-50 Hz
- **Messages**: IMU, barometer, compass raw data

**`GCS1_EXT_STAT`, `GCS2_EXT_STAT`, etc. (AP_Int16)**
- **Purpose**: Extended status information stream rate
- **Messages**: System status, battery, GPS health data

**`GCS1_RC_CHAN`, `GCS2_RC_CHAN`, etc. (AP_Int16)**
- **Purpose**: RC channel data stream rate  
- **Messages**: Current RC input values and overrides

**`GCS1_POSITION`, `GCS2_POSITION`, etc. (AP_Int16)**
- **Purpose**: Position and navigation data stream rate
- **Messages**: Global position, local position, attitude

### Protected Members

**`uint8_t _num_gcs`**
- **Purpose**: Count of configured GCS_MAVLINK channel instances
- **Range**: 0 to MAVLINK_COMM_NUM_BUFFERS
- **Usage**: Boundary checking for channel access methods

**`GCS_MAVLINK *_chan[MAVLINK_COMM_NUM_BUFFERS]`**
- **Purpose**: Array of pointers to individual channel handlers
- **Size**: Configured at compile time (typically 5-8 channels)
- **Management**: Populated during UART discovery and initialization

**`static const struct AP_Param::GroupInfo *_chan_var_info[MAVLINK_COMM_NUM_BUFFERS]`**
- **Purpose**: Parameter metadata for each channel's configuration
- **Usage**: Enables dynamic parameter registration for variable channel counts

### Thread Safety

The GCS class implements several thread safety mechanisms:

- **StatusText Queue**: Protected by internal semaphore for multi-thread text sending
- **Parameter Access**: Thread-safe read operations, writes require main thread context
- **Channel Management**: Channel array access should be limited to main thread
- **Message Queuing**: Uses lock-free structures where possible for performance

---

## Class: GCS_MAVLINK

### Overview

The GCS_MAVLINK class implements individual MAVLink communication channels, handling protocol-level messaging, telemetry streaming, command processing, and connection management. Each instance represents a single bidirectional MAVLink communication link with a ground control station, companion computer, or other MAVLink device.

**File Location**: `libraries/GCS_MAVLink/GCS.h` and `libraries/GCS_MAVLink/GCS_Common.cpp`

### Class Declaration

```cpp
class GCS_MAVLINK {
public:
    friend class GCS;
    
    GCS_MAVLINK(AP_HAL::UARTDriver &uart);
    virtual ~GCS_MAVLINK() {}
    
    // Core communication methods
    void update_receive(uint32_t max_time_us = 1000);
    void update_send();
    bool init(uint8_t instance);
    
    // Message transmission
    void send_message(enum ap_message id);
    void send_text(MAV_SEVERITY severity, const char *fmt, ...) const FMT_PRINTF(3, 4);
    void send_message(uint32_t msgid, const char *pkt);
    void send_message(const char *pkt, const mavlink_msg_entry_t *entry);
    
    // Channel status and management
    bool is_active() const;
    bool is_streaming() const;
    bool is_high_bandwidth();
    bool have_flow_control();
    mavlink_channel_t get_chan() const { return chan; }
    
    // Parameter and configuration
    static const struct AP_Param::GroupInfo var_info[];
};
```

### Public Methods

#### Constructor and Initialization

**`GCS_MAVLINK(AP_HAL::UARTDriver &uart)`**
- **Purpose**: Constructs MAVLink channel instance for specified UART
- **Parameters**:
  - `uart`: Reference to HAL UART driver for this channel
- **Initialization**: Sets up parameter defaults and associates with UART
- **Lifecycle**: Called during GCS channel discovery and setup

**`bool init(uint8_t instance)`**
- **Purpose**: Initializes MAVLink channel for operation
- **Parameters**:
  - `instance`: Channel instance number (0-based, maps to mavlink_channel_t)
- **Returns**: True if initialization successful, false on failure
- **Dependencies**: Requires valid UART configuration and channel availability
- **Side Effects**: Registers channel with global MAVLink system, loads signing keys

#### Message Reception and Processing

**`void update_receive(uint32_t max_time_us = 1000)`**
- **Purpose**: Processes incoming MAVLink messages from UART buffer
- **Parameters**:
  - `max_time_us`: Maximum processing time in microseconds (default 1000µs)
- **Timing**: Called from main scheduler loop, typically at 400Hz
- **Processing**: Parses MAVLink frames, validates checksums, dispatches to message handlers
- **Performance**: Time-bounded to maintain real-time control loop performance
- **Error Handling**: Automatically handles malformed packets and protocol errors

```cpp
// Example: Typical scheduler integration
void GCS::update_receive() {
    for (uint8_t i = 0; i < num_gcs(); i++) {
        GCS_MAVLINK *channel = chan(i);
        if (channel != nullptr) {
            channel->update_receive(500); // 500µs max per channel
        }
    }
}
```

**`virtual void packetReceived(const mavlink_status_t &status, const mavlink_message_t &msg)`**
- **Purpose**: Handles successfully parsed MAVLink messages
- **Parameters**:
  - `status`: MAVLink parser status including sequence numbers and error counts
  - `msg`: Complete parsed MAVLink message structure
- **Implementation**: Routes messages to appropriate command handlers based on message ID
- **Override**: Can be overridden by vehicle-specific subclasses for custom handling
- **Security**: Applies message signing validation and source filtering

#### Message Transmission

**`void update_send()`**
- **Purpose**: Processes outbound message queues and transmits pending data
- **Timing**: Called from main scheduler loop, typically at 50Hz
- **Queuing**: Handles deferred message queues with priority-based scheduling
- **Rate Limiting**: Enforces configured stream rates and bandwidth constraints
- **Flow Control**: Respects UART buffer capacity and hardware flow control

**`void send_message(enum ap_message id)`**
- **Purpose**: Queues specific message type for transmission
- **Parameters**:
  - `id`: ap_message enumeration identifying message to send
- **Queuing**: Uses priority-based deferred message system
- **Rate Control**: Respects configured intervals for message type
- **Usage**: Primary method for structured telemetry transmission

```cpp
// Example: Send specific telemetry messages
channel->send_message(MSG_ATTITUDE);         // Vehicle attitude
channel->send_message(MSG_LOCATION);         // GPS position
channel->send_message(MSG_SYS_STATUS);       // System health
```

**`void send_text(MAV_SEVERITY severity, const char *fmt, ...) const FMT_PRINTF(3, 4)`**
- **Purpose**: Sends formatted text message on this specific channel
- **Parameters**:
  - `severity`: Message severity level (EMERGENCY through DEBUG)
  - `fmt`: Printf-style format string
  - `...`: Variable arguments for formatting
- **Buffer Management**: Uses temporary buffer with overflow protection
- **Priority**: Text messages bypass normal rate limiting for immediate transmission
- **Usage**: Channel-specific status messages and debugging

**`void send_message(uint32_t msgid, const char *pkt)`**
- **Purpose**: Sends pre-formatted MAVLink message packet
- **Parameters**:
  - `msgid`: MAVLink message ID
  - `pkt`: Pre-serialized message packet data
- **Validation**: Performs payload size checking before transmission
- **Performance**: Low-overhead method for pre-built messages
- **Usage**: High-performance telemetry streaming

**`void send_message(const char *pkt, const mavlink_msg_entry_t *entry)`**
- **Purpose**: Sends message with explicit message metadata
- **Parameters**:
  - `pkt`: Serialized message data
  - `entry`: MAVLink message entry defining structure and validation
- **Optimization**: Avoids message ID lookup overhead
- **Usage**: Internal message transmission with pre-resolved metadata

#### Channel Status and Management

**`bool is_active() const`**
- **Purpose**: Indicates if this channel is currently active and accepting traffic
- **Returns**: True if channel is operational and included in active channel mask
- **Criteria**: Based on successful heartbeat exchange and communication health
- **Usage**: Conditional message routing and health monitoring

**`bool is_streaming() const`**
- **Purpose**: Indicates if channel is actively transmitting telemetry streams
- **Returns**: True if any telemetry buckets are actively scheduled
- **Behavior**: Reflects actual streaming activity, not just configuration
- **Usage**: Bandwidth management and performance monitoring

**`bool is_high_bandwidth()`**
- **Purpose**: Indicates if this is the primary high-bandwidth channel
- **Returns**: True if this is MAVLINK_COMM_0 (primary telemetry channel)
- **Usage**: Bandwidth allocation and message prioritization decisions
- **Performance**: High-bandwidth channels get priority for large message transfers

**`bool have_flow_control()`**
- **Purpose**: Indicates if underlying UART supports hardware flow control
- **Returns**: True if RTS/CTS flow control is available and enabled
- **Impact**: Affects buffering strategy and transmission timing
- **Usage**: Optimize message batching and prevent buffer overruns

**`mavlink_channel_t get_chan() const`**
- **Purpose**: Returns MAVLink channel identifier for this instance
- **Returns**: Channel enumeration (MAVLINK_COMM_0 through MAVLINK_COMM_7)
- **Usage**: Protocol-level channel identification and message routing

**`uint32_t get_last_heartbeat_time() const`**
- **Purpose**: Returns timestamp of last received heartbeat message
- **Returns**: Millisecond timestamp from AP_HAL::millis()
- **Usage**: Connection health monitoring and timeout detection

#### Buffer and Flow Management

**`uint16_t txspace() const`**
- **Purpose**: Returns available transmit buffer space
- **Returns**: Bytes available for immediate transmission (max 8192)
- **Limiting**: Capped to prevent excessive single-loop transmission
- **Usage**: Flow control and message size validation

**`bool check_payload_size(uint16_t max_payload_len)`**
- **Purpose**: Verifies if message of specified size can be transmitted
- **Parameters**:
  - `max_payload_len`: Required payload size in bytes
- **Returns**: True if sufficient space available, false otherwise
- **Overhead**: Accounts for MAVLink protocol overhead and channel-specific requirements
- **Usage**: Pre-transmission validation to prevent buffer overruns

**`void out_of_space_to_send()`**
- **Purpose**: Records instance of insufficient buffer space for transmission
- **Metrics**: Increments internal counter for debugging and optimization
- **Usage**: Called automatically by payload size checking macros

#### Channel Configuration and Options

**`uint16_t cap_message_interval(uint16_t interval_ms) const`**
- **Purpose**: Enforces maximum message rate limits based on scheduler constraints
- **Parameters**:
  - `interval_ms`: Requested message interval in milliseconds
- **Returns**: Adjusted interval respecting maximum rate (80% of scheduler loop rate)
- **Safety**: Prevents message rates from overwhelming main control loops
- **Usage**: Runtime rate limiting for dynamic message interval configuration

**`MAV_RESULT set_message_interval(uint32_t msg_id, int32_t interval_us)`**
- **Purpose**: Configures transmission interval for specific message type
- **Parameters**:
  - `msg_id`: MAVLink message ID to configure
  - `interval_us`: Transmission interval in microseconds (-1 to disable)
- **Returns**: MAV_RESULT_ACCEPTED on success, error code on failure
- **Persistence**: Configuration persists until reset or reconfiguration
- **Usage**: Runtime telemetry rate customization

#### Mission and Parameter Operations

**`bool requesting_mission_items() const`**
- **Purpose**: Indicates if channel is currently requesting mission items from GCS
- **Returns**: True during active mission upload/download operations
- **Usage**: Coordinate mission operations across multiple channels

**`void queued_param_send()`**
- **Purpose**: Processes queued parameter transmission requests
- **Timing**: Called during update_send() cycle
- **Queuing**: Maintains ordered parameter transmission for large parameter sets
- **Flow Control**: Respects channel bandwidth and timing constraints

**`void queued_mission_request_send()`**
- **Purpose**: Processes queued mission item requests
- **Protocol**: Implements MAVLink mission protocol state machine
- **Recovery**: Handles timeout and retry scenarios
- **Usage**: Reliable mission transfer protocol implementation

#### Protocol and Security Features

**`bool sending_mavlink1() const`**
- **Purpose**: Indicates if channel is operating in MAVLink 1.0 compatibility mode
- **Returns**: True if sending MAVLink 1.0 format messages
- **Negotiation**: Based on remote system capabilities and configuration
- **Impact**: Affects message format and available features

**`void send_mission_ack(const mavlink_message_t &msg, MAV_MISSION_TYPE mission_type, MAV_MISSION_RESULT result) const`**
- **Purpose**: Sends mission protocol acknowledgment message
- **Parameters**:
  - `msg`: Original request message for addressing
  - `mission_type`: Type of mission being acknowledged
  - `result`: Result code indicating success or failure
- **Protocol**: Part of MAVLink mission protocol state machine
- **Usage**: Mission upload/download result reporting

#### Advanced Channel Management

**`void lock(bool _lock)`**
- **Purpose**: Temporarily disables MAVLink processing on this channel
- **Parameters**:
  - `_lock`: True to lock channel, false to unlock
- **Usage**: Allows alternative protocols to use the UART temporarily
- **Recovery**: Channel must be explicitly unlocked to resume operation

**`bool locked() const`**
- **Purpose**: Indicates if channel is currently locked from MAVLink use
- **Returns**: True if channel is locked and unavailable
- **Usage**: Conditional processing and status reporting

### Static Methods and Channel Coordination

**`static uint8_t active_channel_mask(void)`**
- **Purpose**: Returns bitmask of all currently active MAVLink channels
- **Returns**: 8-bit mask with bits set for active channels
- **Usage**: Broadcast operations and system-wide channel management

**`static uint8_t streaming_channel_mask(void)`**
- **Purpose**: Returns bitmask of channels actively streaming telemetry
- **Returns**: 8-bit mask indicating streaming status
- **Usage**: Bandwidth management and performance monitoring

**`static uint8_t private_channel_mask(void)`**
- **Purpose**: Returns bitmask of channels configured as private
- **Returns**: 8-bit mask for private channels
- **Usage**: Message routing decisions and broadcast exclusions

**`static void set_channel_private(mavlink_channel_t chan)`**
- **Purpose**: Configures specified channel as private (no broadcasts or forwards)
- **Parameters**:
  - `chan`: Channel to mark as private
- **Persistence**: Setting persists until system reset
- **Usage**: Point-to-point protocol configuration

**`static bool is_private(mavlink_channel_t _chan)`**
- **Purpose**: Checks if specified channel is configured as private
- **Parameters**:
  - `_chan`: Channel to check
- **Returns**: True if channel is private
- **Usage**: Message routing and broadcast decisions

### Telemetry Stream Configuration

The GCS_MAVLINK class implements comprehensive telemetry streaming with configurable rates for different message categories:

#### Stream Enumeration

```cpp
enum streams : uint8_t {
    STREAM_RAW_SENSORS,     // IMU, compass, barometer raw data
    STREAM_EXTENDED_STATUS, // System status, battery, GPS health
    STREAM_RC_CHANNELS,     // RC input and override values
    STREAM_RAW_CONTROLLER,  // Control surface outputs and mixer
    STREAM_POSITION,        // Position, velocity, attitude data
    STREAM_EXTRA1,          // Vehicle-specific additional data #1
    STREAM_EXTRA2,          // Vehicle-specific additional data #2
    STREAM_EXTRA3,          // Vehicle-specific additional data #3
    STREAM_PARAMS,          // Parameter values and metadata
    STREAM_ADSB,            // ADS-B traffic and collision avoidance
    NUM_STREAMS
};
```

Each stream corresponds to a configurable rate parameter allowing fine-grained control over telemetry bandwidth allocation.

#### Stream Rate Configuration

**`AP_Int16 streamRates[NUM_STREAMS]`**
- **Purpose**: Array of configured transmission rates for each stream category
- **Units**: Hz (messages per second), 0 to disable stream
- **Parameters**: Corresponds to GCS1_RAW_SENS, GCS1_EXT_STAT, etc.
- **Dynamic**: Can be modified at runtime via parameter updates

### Message Processing Pipeline

The GCS_MAVLINK class implements a sophisticated message processing pipeline for efficient handling of high-rate telemetry:

#### Deferred Message System

**Deferred Message Types:**
- **Special Messages**: Heartbeat, parameter responses - not subject to stream slowdown
- **Streaming Messages**: Regular telemetry organized into rate-controlled buckets
- **Priority Messages**: Emergency and time-critical data with immediate transmission

**Message Bucket Architecture:**
```cpp
struct deferred_message_bucket_t {
    Bitmask<MSG_LAST> ap_message_ids;  // Messages included in this bucket
    uint16_t interval_ms;               // Transmission interval
    uint16_t last_sent_ms;             // Last transmission timestamp
};
```

#### Adaptive Rate Control

The system implements adaptive rate control based on channel conditions:

- **Bandwidth Monitoring**: Tracks available UART buffer space
- **Priority Queuing**: Critical messages bypass rate limiting
- **Flow Control Integration**: Respects hardware and software flow control
- **Dynamic Throttling**: Reduces rates when buffer space is limited

### Command Processing Architecture

#### Command Reception Pipeline

1. **Message Parsing**: MAVLink protocol parsing and validation
2. **Security Validation**: Message signing verification if enabled
3. **Source Filtering**: GCS system ID validation
4. **Command Routing**: Dispatch to appropriate handler based on message type
5. **Response Generation**: Acknowledgment and result reporting

#### Command Handler Methods

**`virtual void handle_message(const mavlink_message_t &msg)`**
- **Purpose**: Primary message dispatcher for vehicle-specific commands
- **Parameters**:
  - `msg`: Parsed and validated MAVLink message
- **Override**: Must be implemented by vehicle-specific subclasses
- **Fallback**: Calls common handlers for standard message types

**Protected Command Handlers:**
- `handle_heartbeat()`: Heartbeat message processing and connection management
- `handle_param_set()`: Parameter modification requests
- `handle_param_request_list()`: Parameter list downloads
- `handle_mission_*()`: Mission upload/download protocol handlers
- `handle_command_int()`: Command processing with integer parameters
- `handle_command_long()`: Legacy command processing with float parameters

#### Command Result Reporting

Commands generate standardized acknowledgments using MAV_RESULT enumeration:
- `MAV_RESULT_ACCEPTED`: Command completed successfully
- `MAV_RESULT_TEMPORARILY_REJECTED`: Command rejected, retry possible
- `MAV_RESULT_DENIED`: Command permanently rejected
- `MAV_RESULT_UNSUPPORTED`: Command not implemented
- `MAV_RESULT_FAILED`: Command execution failed

### Parameter Management

#### Parameter Synchronization

**`void send_parameter_value(const char *param_name, ap_var_type param_type, float param_value)`**
- **Purpose**: Transmits current parameter value to ground control station
- **Parameters**:
  - `param_name`: Parameter name (max 16 characters, null-terminated)
  - `param_type`: AP_Param type for proper marshaling
  - `param_value`: Current value as floating-point number
- **Protocol**: Generates PARAM_VALUE MAVLink message
- **Usage**: Parameter synchronization and download operations

#### Parameter Queue Management

The system implements queued parameter transmission for efficient handling of large parameter sets:

- **Asynchronous Processing**: Parameter requests processed in background
- **Flow Control**: Respects channel bandwidth limitations
- **Ordering**: Maintains consistent parameter enumeration
- **Recovery**: Handles interrupted transfers and retransmission

### Hardware Abstraction and UART Interface

#### UART Driver Integration

**`AP_HAL::UARTDriver *get_uart()`**
- **Purpose**: Returns pointer to underlying UART driver
- **Returns**: HAL UART driver instance for this channel
- **Usage**: Direct hardware access for specialized operations
- **Safety**: Should be used carefully to avoid conflicting with MAVLink operations

#### Port Configuration

The channel automatically adapts to UART capabilities:
- **Baud Rate**: Configured via serial port parameters
- **Flow Control**: Hardware RTS/CTS when available
- **Buffer Management**: Optimized for UART buffer sizes
- **Error Recovery**: Handles UART errors and disconnections

---

## Class: DefaultIntervalsFromFiles

### Overview

The DefaultIntervalsFromFiles class provides functionality to load MAVLink message transmission intervals from configuration files, enabling flexible telemetry rate configuration without firmware recompilation. This system supports loading intervals from both filesystem and ROMFS sources.

**File Location**: `libraries/GCS_MAVLink/GCS.h`

**Availability**: Only available when `HAL_MAVLINK_INTERVALS_FROM_FILES_ENABLED` is defined

### Class Declaration

```cpp
#if HAL_MAVLINK_INTERVALS_FROM_FILES_ENABLED
class DefaultIntervalsFromFiles {
public:
    DefaultIntervalsFromFiles(uint16_t max_num);
    ~DefaultIntervalsFromFiles();
    
    void set(ap_message id, uint16_t interval);
    uint16_t num_intervals() const { return _num_intervals; }
    bool get_interval_for_ap_message_id(ap_message id, uint16_t &interval) const;
    ap_message id_at(uint8_t ofs) const;
    uint16_t interval_at(uint8_t ofs) const;
    
private:
    struct from_file_default_interval {
        ap_message id;
        uint16_t interval;
    };
    
    from_file_default_interval *_intervals;
    uint16_t _num_intervals;
    uint16_t _max_intervals;
};
#endif
```

### Public Methods

#### Constructor and Destructor

**`DefaultIntervalsFromFiles(uint16_t max_num)`**
- **Purpose**: Initializes interval storage with specified maximum capacity
- **Parameters**:
  - `max_num`: Maximum number of message intervals that can be stored
- **Memory**: Dynamically allocates interval storage array
- **Usage**: Called during GCS_MAVLINK channel initialization

**`~DefaultIntervalsFromFiles()`**
- **Purpose**: Destructor that releases allocated interval storage
- **Memory**: Safely deallocates interval array to prevent memory leaks
- **Timing**: Called during channel shutdown or system reset

#### Interval Management

**`void set(ap_message id, uint16_t interval)`**
- **Purpose**: Sets transmission interval for specified message type
- **Parameters**:
  - `id`: ap_message enumeration identifying the message type
  - `interval`: Transmission interval in milliseconds (0 to disable)
- **Behavior**: Updates existing entry or adds new entry if space available
- **Capacity**: Limited by maximum capacity specified in constructor

**`bool get_interval_for_ap_message_id(ap_message id, uint16_t &interval) const`**
- **Purpose**: Retrieves configured interval for specified message type
- **Parameters**:
  - `id`: ap_message ID to look up
  - `interval`: Reference to store retrieved interval value
- **Returns**: True if interval found and returned, false if message type not configured
- **Usage**: Query configured intervals during telemetry setup

#### Interval Enumeration

**`uint16_t num_intervals() const`**
- **Purpose**: Returns number of currently configured message intervals
- **Returns**: Count of valid interval entries (0 to max_intervals)
- **Usage**: Iteration and capacity monitoring

**`ap_message id_at(uint8_t ofs) const`**
- **Purpose**: Returns message ID at specified array index
- **Parameters**:
  - `ofs`: Zero-based index into interval array
- **Returns**: ap_message enumeration for entry at specified offset
- **Bounds**: Caller must ensure offset is less than num_intervals()
- **Usage**: Iteration through all configured intervals

**`uint16_t interval_at(uint8_t ofs) const`**
- **Purpose**: Returns interval value at specified array index
- **Parameters**:
  - `ofs`: Zero-based index into interval array
- **Returns**: Interval in milliseconds for entry at specified offset
- **Bounds**: Caller must ensure offset is less than num_intervals()
- **Usage**: Iteration through all configured intervals

### Configuration File Format

The system supports loading intervals from configuration files with the following format:

```
# Comment lines start with hash
MSG_HEARTBEAT 1000
MSG_SYS_STATUS 1000
MSG_ATTITUDE 100
MSG_LOCATION 500
MSG_GPS_RAW_INT 200
```

**File Format Rules:**
- One message per line
- Format: `MESSAGE_NAME interval_ms`
- Comments start with `#` character
- Empty lines ignored
- Message names must match ap_message enumeration
- Intervals in milliseconds, 0 disables transmission

### File Loading Integration

The DefaultIntervalsFromFiles system integrates with the GCS_MAVLINK initialization:

**File Search Locations:**
1. SD card filesystem: `/APM/intervals/`
2. ROMFS: `@ROMFS/intervals/`
3. Channel-specific files: `mavlink_N.txt` where N is channel number
4. Global default file: `mavlink_default.txt`

**Loading Priority:**
1. Channel-specific file takes precedence
2. Global default file used as fallback
3. Compiled defaults used if no files found

**Example Usage:**
```cpp
// Channel initialization code
if (default_intervals_from_files) {
    uint16_t interval;
    if (default_intervals_from_files->get_interval_for_ap_message_id(MSG_ATTITUDE, interval)) {
        set_ap_message_interval(MSG_ATTITUDE, interval);
    }
}
```

---

## Class: GCS_MAVLINK_InProgress

### Overview

The GCS_MAVLINK_InProgress class manages long-running commands that require progress reporting and acknowledgment handling in the MAVLink protocol. This system provides proper acknowledgment sequences for commands that may take significant time to complete, preventing timeout and retry loops.

**File Location**: `libraries/GCS_MAVLink/GCS.h`

### Class Declaration

```cpp
class GCS_MAVLINK_InProgress {
public:
    enum class Type {
        NONE,              // No task in progress
        AIRSPEED_CAL,      // Airspeed sensor calibration
        SD_FORMAT,         // SD card formatting operation
    };
    
    // Task management methods
    bool conclude(MAV_RESULT result);
    bool send_in_progress();
    void abort() { task = Type::NONE; }
    
    // Task allocation and monitoring
    static GCS_MAVLINK_InProgress *get_task(MAV_CMD cmd, Type t, uint8_t sysid, 
                                           uint8_t compid, mavlink_channel_t chan);
    static void check_tasks();
    
    // Task state
    Type task;
    MAV_CMD mav_cmd;
    
private:
    uint8_t requesting_sysid;
    uint8_t requesting_compid;
    mavlink_channel_t chan;
    
    bool send_ack(MAV_RESULT result);
    
    static GCS_MAVLINK_InProgress in_progress_tasks[1];
    static uint32_t last_check_ms;
};
```

### Public Methods

#### Task Progress Management

**`bool send_in_progress()`**
- **Purpose**: Sends COMMAND_ACK message indicating command is still in progress
- **Returns**: True if message sent successfully, false if channel unavailable
- **Protocol**: Sends MAV_RESULT_IN_PROGRESS acknowledgment
- **Timing**: Should be called periodically during long-running operations
- **Usage**: Prevents GCS timeout and command retry during lengthy operations

```cpp
// Example: Airspeed calibration progress reporting
GCS_MAVLINK_InProgress *task = GCS_MAVLINK_InProgress::get_task(
    MAV_CMD_PREFLIGHT_CALIBRATION, 
    GCS_MAVLINK_InProgress::Type::AIRSPEED_CAL,
    requesting_sysid, requesting_compid, chan);

if (task != nullptr) {
    // During calibration loop
    if (calibration_still_running()) {
        task->send_in_progress();  // Keep GCS informed
    }
}
```

**`bool conclude(MAV_RESULT result)`**
- **Purpose**: Completes long-running task and sends final acknowledgment
- **Parameters**:
  - `result`: Final result code (MAV_RESULT_ACCEPTED, MAV_RESULT_FAILED, etc.)
- **Returns**: True if final acknowledgment sent successfully
- **Cleanup**: Automatically resets task state to NONE
- **Protocol**: Sends definitive COMMAND_ACK with final result

**`void abort()`**
- **Purpose**: Immediately terminates task without sending acknowledgment
- **Usage**: Emergency task termination or internal error conditions
- **Side Effects**: Resets task type to NONE, no network communication
- **Recovery**: GCS may timeout waiting for acknowledgment

#### Static Task Management

**`static GCS_MAVLINK_InProgress *get_task(MAV_CMD cmd, Type t, uint8_t sysid, uint8_t compid, mavlink_channel_t chan)`**
- **Purpose**: Allocates or retrieves task tracker for long-running command
- **Parameters**:
  - `cmd`: MAVLink command code being executed
  - `t`: Task type enumeration
  - `sysid`: Requesting system ID
  - `compid`: Requesting component ID
  - `chan`: MAVLink channel for communication
- **Returns**: Pointer to task tracker instance, or nullptr if allocation failed
- **Allocation**: Currently supports single concurrent task (array size 1)
- **Usage**: Must be called before starting any long-running command

**`static void check_tasks()`**
- **Purpose**: Periodic maintenance of all active task trackers
- **Timing**: Called from main scheduler loop
- **Monitoring**: Checks for stale tasks and handles cleanup
- **Frequency**: Typically called at 1-10Hz rate for task health monitoring

### Task Types

#### Supported Long-Running Operations

**`Type::AIRSPEED_CAL`**
- **Purpose**: Airspeed sensor calibration procedure
- **Duration**: Typically 30-60 seconds depending on sensor and conditions
- **Progress**: Reports progress every few seconds during calibration
- **Command**: Associated with MAV_CMD_PREFLIGHT_CALIBRATION

**`Type::SD_FORMAT`**
- **Purpose**: SD card formatting operation
- **Duration**: Variable based on card size and speed (10 seconds to several minutes)
- **Progress**: Reports progress periodically during format operation
- **Command**: Associated with storage management commands

### Implementation Details

#### Task State Management

**Task Lifecycle:**
1. **Allocation**: Task allocated via get_task() when long-running command starts
2. **Progress Reporting**: Periodic send_in_progress() calls during execution
3. **Completion**: Final conclude() call with result code
4. **Cleanup**: Task state reset for reuse

**Resource Management:**
- **Single Task Limit**: Currently supports one concurrent long-running task
- **Memory**: Statically allocated task array to avoid dynamic allocation
- **Cleanup**: Automatic cleanup prevents resource leaks

#### Communication Protocol

**Progress Acknowledgments:**
```cpp
// MAVLink COMMAND_ACK message for in-progress reporting
mavlink_msg_command_ack_send(
    chan,                           // Channel
    mav_cmd,                       // Original command
    MAV_RESULT_IN_PROGRESS,        // Progress indicator
    255,                           // Progress percentage (255 = unknown)
    0,                             // Result parameter 2
    requesting_sysid,              // Target system
    requesting_compid              // Target component
);
```

**Final Acknowledgments:**
```cpp
// MAVLink COMMAND_ACK message for completion
mavlink_msg_command_ack_send(
    chan,                           // Channel
    mav_cmd,                       // Original command
    result,                        // Final result code
    0,                             // Progress (0 = complete)
    0,                             // Result parameter 2
    requesting_sysid,              // Target system
    requesting_compid              // Target component
);
```

### Usage Examples

#### Airspeed Calibration Example

```cpp
MAV_RESULT handle_airspeed_calibration(const mavlink_command_int_t &packet) {
    // Allocate progress tracker
    GCS_MAVLINK_InProgress *task = GCS_MAVLINK_InProgress::get_task(
        MAV_CMD_PREFLIGHT_CALIBRATION,
        GCS_MAVLINK_InProgress::Type::AIRSPEED_CAL,
        packet.target_system, packet.target_component, chan);
    
    if (task == nullptr) {
        return MAV_RESULT_TEMPORARILY_REJECTED;  // No task slots available
    }
    
    // Start calibration process
    start_airspeed_calibration();
    
    // Return accepted - progress will be reported via task
    return MAV_RESULT_ACCEPTED;
}

// Called periodically during calibration
void update_airspeed_calibration() {
    if (calibration_in_progress) {
        // Find our task and report progress
        if (airspeed_cal_task != nullptr) {
            airspeed_cal_task->send_in_progress();
        }
        
        // Check if calibration complete
        if (calibration_finished()) {
            MAV_RESULT result = calibration_successful() ? 
                MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED;
            airspeed_cal_task->conclude(result);
            airspeed_cal_task = nullptr;
        }
    }
}
```

#### SD Card Format Example

```cpp
MAV_RESULT handle_storage_format(const mavlink_command_int_t &packet) {
    // Allocate progress tracker
    GCS_MAVLINK_InProgress *task = GCS_MAVLINK_InProgress::get_task(
        MAV_CMD_STORAGE_FORMAT,
        GCS_MAVLINK_InProgress::Type::SD_FORMAT,
        packet.target_system, packet.target_component, chan);
    
    if (task == nullptr) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    
    // Start format operation in background
    if (!start_sd_format()) {
        task->abort();
        return MAV_RESULT_FAILED;
    }
    
    return MAV_RESULT_ACCEPTED;
}

// Background format monitoring
void monitor_sd_format() {
    if (format_task != nullptr && format_in_progress()) {
        static uint32_t last_progress_ms = 0;
        uint32_t now = AP_HAL::millis();
        
        // Report progress every 5 seconds
        if (now - last_progress_ms > 5000) {
            format_task->send_in_progress();
            last_progress_ms = now;
        }
        
        // Check completion
        if (format_complete()) {
            MAV_RESULT result = format_successful() ? 
                MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED;
            format_task->conclude(result);
            format_task = nullptr;
        }
    }
}
```

---

## Payload Size Checking Macros

### Overview

ArduPilot provides a comprehensive set of macros for checking MAVLink message payload sizes before transmission. These macros ensure that messages fit within available channel buffer space and provide consistent error handling when insufficient space is available.

**File Location**: `libraries/GCS_MAVLink/GCS.h` (lines 54-82)

### Core Concepts

#### Message Overhead Calculation

**`PAYLOAD_SIZE(chan, id)`**
- **Purpose**: Calculates total space required for MAVLink message including protocol overhead
- **Parameters**:
  - `chan`: MAVLink channel identifier
  - `id`: Message ID (used as `MAVLINK_MSG_ID_##id##_LEN`)
- **Returns**: Total bytes required including MAVLink frame overhead
- **Overhead**: Accounts for MAVLink 1.0/2.0 protocol differences and channel-specific requirements

```cpp
// Example: Calculate space needed for HEARTBEAT message
uint16_t required_space = PAYLOAD_SIZE(MAVLINK_COMM_0, HEARTBEAT);
// Returns: message length + protocol overhead for specified channel
```

#### Space Availability Checking

**`HAVE_PAYLOAD_SPACE(_chan, id)`**
- **Purpose**: Determines if specified message can fit in current channel buffer
- **Parameters**:
  - `_chan`: Channel to check (evaluated multiple times - use simple expressions)
  - `id`: Message ID to check
- **Returns**: True if message fits, false otherwise
- **Side Effects**: Increments out-of-space counter when returning false
- **Usage**: Conditional message transmission

```cpp
// Example: Conditional message sending
if (HAVE_PAYLOAD_SPACE(chan, ATTITUDE)) {
    // Safe to send attitude message
    mavlink_msg_attitude_send(chan, timestamp, roll, pitch, yaw, 
                             rollspeed, pitchspeed, yawspeed);
} else {
    // Channel buffer full, message will be deferred
    gcs_out_of_space_to_send(chan);
}
```

### Method-Level Payload Checking

#### Early Return Macros

**`CHECK_PAYLOAD_SIZE(id)`**
- **Purpose**: Method-level macro that returns false if insufficient space
- **Context**: Must be used within GCS_MAVLINK class methods
- **Parameters**:
  - `id`: Message ID to check (without MAVLINK_MSG_ID_ prefix)
- **Behavior**: Immediately returns false from current function if space insufficient
- **Usage**: Guard clause for message transmission methods

```cpp
// Example: Method implementation with payload checking
bool GCS_MAVLINK::send_attitude_data() {
    CHECK_PAYLOAD_SIZE(ATTITUDE);  // Returns false if no space
    
    // Safe to proceed with message transmission
    mavlink_msg_attitude_send(chan, AP_HAL::millis(), 
                             ahrs.roll, ahrs.pitch, ahrs.yaw,
                             ahrs.get_gyro().x, ahrs.get_gyro().y, ahrs.get_gyro().z);
    return true;
}
```

**`CHECK_PAYLOAD_SIZE2(id)`**
- **Purpose**: Channel-aware payload checking with early return
- **Context**: Requires `chan` variable in scope
- **Parameters**:
  - `id`: Message ID to check
- **Behavior**: Returns false if specified channel lacks space
- **Usage**: Multi-channel methods or when channel is not `this->chan`

```cpp
// Example: Multi-channel message transmission
bool send_message_to_channel(mavlink_channel_t chan, uint16_t sequence) {
    CHECK_PAYLOAD_SIZE2(MISSION_CURRENT);  // Uses 'chan' variable
    
    mavlink_msg_mission_current_send(chan, sequence);
    return true;
}
```

**`CHECK_PAYLOAD_SIZE2_VOID(chan, id)`**
- **Purpose**: Payload checking for void methods with early return
- **Parameters**:
  - `chan`: Explicit channel parameter
  - `id`: Message ID to check
- **Behavior**: Returns from void function if insufficient space
- **Usage**: Void methods that should not proceed without buffer space

```cpp
// Example: Void method with payload protection
void GCS_MAVLINK::send_heartbeat_to_channel(mavlink_channel_t target_chan) {
    CHECK_PAYLOAD_SIZE2_VOID(target_chan, HEARTBEAT);
    
    // Safe to send heartbeat
    mavlink_msg_heartbeat_send(target_chan, system_type, autopilot_type, 
                              base_mode, custom_mode, system_status);
}
```

### Low-Level Support Functions

#### Buffer Space Validation

**`bool check_payload_size(mavlink_channel_t chan, uint16_t max_payload_len)`**
- **Purpose**: Low-level function to check if payload of specified size fits
- **Parameters**:
  - `chan`: MAVLink channel to check
  - `max_payload_len`: Required payload size in bytes
- **Returns**: True if payload fits including protocol overhead
- **Usage**: Direct payload size validation without message ID lookup

**`void gcs_out_of_space_to_send(mavlink_channel_t chan)`**
- **Purpose**: Records instance of insufficient buffer space for metrics
- **Parameters**:
  - `chan`: Channel that experienced space shortage
- **Metrics**: Increments debugging counters for performance analysis
- **Usage**: Called automatically by payload checking macros

#### Channel Buffer Management

**`uint16_t comm_get_txspace(mavlink_channel_t chan)`**
- **Purpose**: Returns available transmit buffer space for specified channel
- **Parameters**:
  - `chan`: Channel to query
- **Returns**: Bytes available for immediate transmission
- **Limiting**: May be capped to prevent excessive single-loop transmission
- **Usage**: Direct buffer space queries and flow control decisions

### Advanced Usage Patterns

#### Conditional Message Transmission

```cpp
// Pattern: Graceful degradation based on buffer availability
void GCS_MAVLINK::send_telemetry_update() {
    // High priority messages first
    if (HAVE_PAYLOAD_SPACE(chan, SYS_STATUS)) {
        send_sys_status();
    }
    
    if (HAVE_PAYLOAD_SPACE(chan, ATTITUDE)) {
        send_attitude();
    }
    
    // Lower priority messages only if space available
    if (HAVE_PAYLOAD_SPACE(chan, GPS_RAW_INT)) {
        send_gps_raw();
    }
    
    if (HAVE_PAYLOAD_SPACE(chan, VFR_HUD)) {
        send_vfr_hud();
    }
}
```

#### Message Batching with Size Validation

```cpp
// Pattern: Batch multiple related messages
bool GCS_MAVLINK::send_navigation_data() {
    // Calculate total space needed for navigation message set
    uint16_t total_needed = PAYLOAD_SIZE(chan, GLOBAL_POSITION_INT) +
                           PAYLOAD_SIZE(chan, ATTITUDE) +
                           PAYLOAD_SIZE(chan, VFR_HUD);
    
    if (comm_get_txspace(chan) < total_needed) {
        return false;  // Insufficient space for complete set
    }
    
    // Send complete navigation data set
    CHECK_PAYLOAD_SIZE(GLOBAL_POSITION_INT);
    send_global_position_int();
    
    CHECK_PAYLOAD_SIZE(ATTITUDE);  
    send_attitude();
    
    CHECK_PAYLOAD_SIZE(VFR_HUD);
    send_vfr_hud();
    
    return true;
}
```

#### Error Recovery and Retry Logic

```cpp
// Pattern: Retry with backoff on buffer exhaustion
class MessageRetryHandler {
    struct pending_message {
        ap_message msg_id;
        uint32_t retry_time_ms;
        uint8_t retry_count;
    };
    
    void queue_for_retry(ap_message msg_id) {
        if (retry_count < MAX_RETRIES) {
            pending_message retry = {
                .msg_id = msg_id,
                .retry_time_ms = AP_HAL::millis() + (100 << retry_count), // Exponential backoff
                .retry_count = retry_count + 1
            };
            retry_queue.push(retry);
        }
    }
    
    void process_retries() {
        uint32_t now = AP_HAL::millis();
        while (!retry_queue.empty() && retry_queue.front().retry_time_ms <= now) {
            pending_message msg = retry_queue.front();
            retry_queue.pop();
            
            if (!try_send_message(msg.msg_id)) {
                queue_for_retry(msg.msg_id);  // Retry again later
            }
        }
    }
};
```

### Performance Considerations

#### Macro Efficiency

- **Compile-time Optimization**: Most calculations resolved at compile time
- **Minimal Runtime Overhead**: Direct buffer space checks without function call overhead
- **Cache Efficiency**: Frequently accessed channel data optimized for cache locality

#### Buffer Management Strategy

- **Adaptive Limiting**: Maximum transmission per loop prevents buffer exhaustion
- **Priority Handling**: Critical messages can bypass normal flow control
- **Backpressure Handling**: Graceful degradation when buffers approach capacity

#### Debugging and Metrics

```cpp
// Example: Monitor payload check failures for optimization
void GCS_MAVLINK::log_buffer_performance() {
    if (out_of_space_to_send_count > last_logged_out_of_space) {
        GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, "Channel %d: %d payload size failures",
                     (int)chan, out_of_space_to_send_count);
        last_logged_out_of_space = out_of_space_to_send_count;
    }
}
```

---

## Message Processing and Protocol Implementation

### MAVLink Protocol Support

The GCS MAVLink system provides comprehensive support for MAVLink protocol versions and features:

#### Protocol Version Support

- **MAVLink 2.0**: Primary protocol with message signing, extended message IDs, and improved efficiency
- **MAVLink 1.0**: Backward compatibility for legacy ground control stations and devices
- **Automatic Negotiation**: Protocol version determined by remote system capabilities
- **Message Signing**: Optional cryptographic authentication for secure communications

#### Channel Overhead Management

Different MAVLink protocol versions and channel configurations impose varying overhead requirements:

```cpp
// Protocol overhead calculation
static uint8_t packet_overhead_chan(mavlink_channel_t chan) {
    // MAVLink 2.0: 12 bytes + optional signing (13 bytes)
    // MAVLink 1.0: 8 bytes 
    // Actual overhead depends on channel configuration and protocol version
}
```

### Command Processing Architecture

#### Command Types and Handling

**COMMAND_INT Messages:**
- **Purpose**: Commands with integer parameters for precise position specification
- **Advantages**: Avoids floating-point precision issues in coordinate transmission
- **Usage**: Preferred for navigation commands and position-based operations

**COMMAND_LONG Messages:**
- **Purpose**: Legacy commands with floating-point parameters
- **Compatibility**: Maintained for backward compatibility with older systems
- **Conversion**: Automatically converted to COMMAND_INT format internally when possible

#### Command Acknowledgment System

```cpp
// Command acknowledgment pattern
MAV_RESULT handle_command_example(const mavlink_command_int_t &packet) {
    // Validate command parameters
    if (!validate_command_parameters(packet)) {
        return MAV_RESULT_DENIED;
    }
    
    // Check system state prerequisites
    if (!system_ready_for_command()) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    
    // Execute command
    if (execute_command(packet)) {
        return MAV_RESULT_ACCEPTED;
    } else {
        return MAV_RESULT_FAILED;
    }
}
```

### Telemetry Streaming System

#### Adaptive Rate Control

The telemetry system implements sophisticated rate control mechanisms:

**Bandwidth Monitoring:**
- Real-time tracking of available UART buffer space
- Dynamic adjustment of message rates based on channel capacity
- Priority-based message queuing with overflow protection

**Stream Configuration:**
- Vehicle-specific stream definitions in `all_stream_entries[]`
- Configurable rates for each stream category via parameters
- Runtime rate modification via MAVLink commands

#### Message Prioritization

**Priority Levels:**
1. **Critical**: Heartbeat, emergency messages, safety alerts
2. **High**: System status, attitude, position data
3. **Normal**: Sensor readings, RC inputs, telemetry data
4. **Low**: Debug information, statistics, non-critical status

**Queue Management:**
```cpp
// Priority queue implementation for efficient message handling
struct deferred_message_bucket_t {
    Bitmask<MSG_LAST> ap_message_ids;  // Messages in this bucket
    uint16_t interval_ms;               // Target transmission interval
    uint16_t last_sent_ms;             // Last transmission time
};
```

### Security and Authentication

#### MAVLink Message Signing

**Security Features:**
- HMAC-SHA256 cryptographic authentication
- Anti-replay protection with timestamp validation
- Per-channel signing configuration
- Accept lists for unsigned message types

**Key Management:**
- 32-byte secret keys stored in persistent storage
- Manual key distribution and provisioning
- Key rotation support for enhanced security
- USB channel exemption for trusted connections

#### Access Control

**Channel-Based Security:**
- Private channels for point-to-point protocols
- GCS system ID filtering for command authorization
- Message source validation and routing controls
- Command authorization based on arming state and channel trust

### Integration Patterns

#### Vehicle-Specific Customization

Vehicle implementations extend the core GCS classes:

```cpp
// Vehicle-specific GCS implementation pattern
class GCS_Copter : public GCS {
public:
    uint32_t custom_mode() const override { return copter.control_mode; }
    MAV_TYPE frame_type() const override { return MAV_TYPE_QUADROTOR; }
    
protected:
    GCS_MAVLINK *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override {
        return new GCS_MAVLINK_Copter(uart);
    }
};

class GCS_MAVLINK_Copter : public GCS_MAVLINK {
public:
    void handle_message(const mavlink_message_t &msg) override;
    void send_nav_controller_output() const override;
    void send_pid_tuning() override;
    
protected:
    MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, 
                                       const mavlink_message_t &msg) override;
};
```

#### Companion Computer Integration

**High-Level Autonomy Interface:**
- MAVLink command interface for mission planning and execution
- DDS-XRCE bridge for ROS 2 ecosystem integration
- Serial tunneling for direct sensor access
- Custom message support for application-specific data

**Protocol Bridging:**
```cpp
// Example: Companion computer command processing
MAV_RESULT handle_external_position_estimate(const mavlink_command_int_t &packet) {
    // Extract position data from command parameters
    Location external_pos;
    external_pos.lat = packet.x;  // Latitude in 1e7 format
    external_pos.lng = packet.y;  // Longitude in 1e7 format
    external_pos.alt = packet.z;  // Altitude in cm
    
    // Integrate with position estimation system
    return ahrs.set_origin(external_pos) ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED;
}
```

---

## Best Practices and Usage Guidelines

### Performance Optimization

#### Message Rate Configuration

**Bandwidth Allocation Guidelines:**
- Reserve 50-60% bandwidth for critical telemetry (heartbeat, status, attitude)
- Allocate 30-40% for mission-specific data (position, navigation, sensors)
- Limit debug and diagnostic streams to 10% of total bandwidth

**Rate Configuration Examples:**
```cpp
// Conservative telemetry rates for 57600 baud
streamRates[STREAM_RAW_SENSORS] = 2;     // 2 Hz - IMU raw data
streamRates[STREAM_EXTENDED_STATUS] = 2;  // 2 Hz - System status
streamRates[STREAM_RC_CHANNELS] = 5;      // 5 Hz - RC inputs
streamRates[STREAM_POSITION] = 10;        // 10 Hz - Position/attitude
streamRates[STREAM_EXTRA1] = 10;          // 10 Hz - Vehicle-specific
streamRates[STREAM_EXTRA2] = 10;          // 10 Hz - Additional data
streamRates[STREAM_EXTRA3] = 2;           // 2 Hz - Low priority data

// High-bandwidth configuration for 921600 baud
streamRates[STREAM_RAW_SENSORS] = 10;     // 10 Hz - Higher resolution
streamRates[STREAM_EXTENDED_STATUS] = 5;   // 5 Hz - More frequent status
streamRates[STREAM_POSITION] = 50;         // 50 Hz - High-rate navigation
```

#### Memory Management

**Buffer Size Optimization:**
- Monitor UART buffer utilization during peak traffic
- Adjust message batching to prevent buffer overflow
- Use flow control when available to prevent data loss

**Parameter Optimization:**
- Cache frequently accessed parameters in local variables
- Minimize parameter lookups in high-frequency code paths
- Use parameter change callbacks for event-driven updates

### Error Handling and Recovery

#### Communication Failures

**Connection Health Monitoring:**
```cpp
// Connection health assessment
bool is_connection_healthy() {
    uint32_t now = AP_HAL::millis();
    uint32_t last_heartbeat = get_last_heartbeat_time();
    
    // Consider connection unhealthy if no heartbeat for 5 seconds
    if (now - last_heartbeat > 5000) {
        return false;
    }
    
    // Check for excessive transmission failures
    if (out_of_space_to_send_count > excessive_failure_threshold) {
        return false;
    }
    
    return is_active();
}
```

**Graceful Degradation:**
- Reduce telemetry rates during communication stress
- Prioritize safety-critical messages over routine telemetry
- Implement automatic reconnection for lost connections

#### Message Validation and Safety

**Input Validation:**
```cpp
// Command parameter validation example
MAV_RESULT validate_goto_command(const mavlink_command_int_t &packet) {
    // Check coordinate validity
    if (abs(packet.x) > 900000000 || abs(packet.y) > 1800000000) {
        return MAV_RESULT_DENIED;  // Invalid coordinates
    }
    
    // Check altitude reasonableness
    if (packet.z > MAX_SAFE_ALTITUDE || packet.z < MIN_SAFE_ALTITUDE) {
        return MAV_RESULT_DENIED;  // Unsafe altitude
    }
    
    // Check system readiness
    if (!AP::arming().is_armed()) {
        return MAV_RESULT_TEMPORARILY_REJECTED;  // Not armed
    }
    
    return MAV_RESULT_ACCEPTED;
}
```

### Security Considerations

#### Message Signing Configuration

**Production Deployment:**
```cpp
// Enable message signing for production systems
void configure_secure_communications() {
    // Generate or load signing key
    struct SigningKey key;
    if (load_signing_key(key)) {
        enable_signing(true);
        set_signing_key(key);
    }
    
    // Configure accept lists for critical messages
    add_unsigned_message_id(MAVLINK_MSG_ID_RADIO_STATUS);  // Allow unsigned
    add_unsigned_message_id(MAVLINK_MSG_ID_HEARTBEAT);     // Allow unsigned
    
    // Require signing for all command messages
    require_signing_for_commands(true);
}
```

#### Access Control Implementation

**Command Authorization:**
```cpp
// Implement command authorization based on source and system state
bool authorize_command(const mavlink_message_t &msg, MAV_CMD command) {
    // Check if command source is authorized
    if (gcs().option_is_enabled(GCS::Option::GCS_SYSID_ENFORCE)) {
        if (msg.sysid != gcs().sysid_gcs()) {
            return false;  // Unauthorized source
        }
    }
    
    // Check if system is in appropriate state for command
    switch (command) {
        case MAV_CMD_COMPONENT_ARM_DISARM:
            return can_arm_or_disarm();
            
        case MAV_CMD_NAV_TAKEOFF:
            return is_armed() && pre_takeoff_checks_complete();
            
        case MAV_CMD_DO_SET_MODE:
            return mode_change_allowed();
            
        default:
            return true;  // Allow other commands
    }
}
```

### Debugging and Diagnostics

#### Communication Diagnostics

**Performance Monitoring:**
```cpp
// Monitor communication performance and health
void log_communication_stats() {
    static uint32_t last_stats_log = 0;
    uint32_t now = AP_HAL::millis();
    
    if (now - last_stats_log > 30000) {  // Log every 30 seconds
        for (uint8_t i = 0; i < num_gcs(); i++) {
            GCS_MAVLINK *link = chan(i);
            if (link != nullptr && link->is_active()) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                    "Ch%d: tx=%d/s buf=%d fail=%d", 
                    i, 
                    link->get_packet_rate(),
                    link->txspace(),
                    link->get_out_of_space_count());
            }
        }
        last_stats_log = now;
    }
}
```

#### Message Tracing

**Debug Message Flow:**
```cpp
#if GCS_DEBUG_SEND_MESSAGE_TIMINGS
// Enable detailed message timing analysis
void trace_message_performance(ap_message msg_id, uint32_t execution_time_us) {
    if (execution_time_us > try_send_message_stats.longest_time_us) {
        try_send_message_stats.longest_time_us = execution_time_us;
        try_send_message_stats.longest_id = msg_id;
        
        GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, 
            "Slow message: %d took %d us", 
            (int)msg_id, execution_time_us);
    }
}
#endif
```

### Integration Examples

#### Custom Telemetry Implementation

```cpp
// Example: Add custom telemetry message to vehicle
class GCS_MAVLINK_Custom : public GCS_MAVLINK {
public:
    bool try_send_message(enum ap_message id) override {
        switch (id) {
            case MSG_CUSTOM_SENSOR_DATA:
                return send_custom_sensor_data();
            default:
                return GCS_MAVLINK::try_send_message(id);
        }
    }

private:
    bool send_custom_sensor_data() {
        CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
        
        // Send custom sensor reading
        float sensor_value = get_custom_sensor_reading();
        mavlink_msg_named_value_float_send(
            chan,
            AP_HAL::millis(),
            "CUSTOM_SENS",
            sensor_value
        );
        
        return true;
    }
};
```

#### Mission Protocol Extension

```cpp
// Example: Custom mission item handling
MAV_RESULT handle_custom_mission_item(const mavlink_mission_item_t &item) {
    switch (item.command) {
        case MAV_CMD_NAV_CUSTOM_ACTION:
            // Validate custom action parameters
            if (!validate_custom_action(item.param1, item.param2)) {
                return MAV_RESULT_DENIED;
            }
            
            // Queue custom action for execution
            queue_custom_action(item);
            return MAV_RESULT_ACCEPTED;
            
        default:
            // Pass to standard mission handler
            return handle_standard_mission_item(item);
    }
}
```

This comprehensive API documentation provides complete coverage of the core GCS and GCS_MAVLINK classes, supporting utilities, configuration options, and best practices for implementing robust MAVLink communication in ArduPilot-based systems.