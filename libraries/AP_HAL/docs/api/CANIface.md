# CAN Interface API Documentation

## Overview

The ArduPilot Hardware Abstraction Layer (AP_HAL) provides a comprehensive CAN bus interface implementation that supports both traditional CAN 2.0 and modern CAN-FD protocols. The CAN interface system enables distributed vehicle communications for sensors, actuators, and other avionics equipment through the Controller Area Network protocol.

## Architecture

The CAN interface system consists of two primary components:

- `AP_HAL::CANFrame`: Raw CAN frame structure providing protocol-compliant message handling
- `AP_HAL::CANIface`: Abstract interface class for CAN controller implementations

```mermaid
classDiagram
    class CANFrame {
        +uint32_t id
        +uint8_t data[64]
        +uint8_t dlc
        +bool canfd
        +CANFrame()
        +CANFrame(uint32_t, uint8_t*, uint8_t, bool)
        +bool isExtended()
        +bool isRemoteTransmissionRequest()
        +bool isErrorFrame()
        +bool priorityHigherThan(CANFrame)
    }
    
    class CANIface {
        <<abstract>>
        +OperatingMode mode_
        +uint32_t bitrate_
        +init(uint32_t, OperatingMode)
        +send(CANFrame, uint64_t, CanIOFlags)
        +receive(CANFrame&, uint64_t&, CanIOFlags&)
        +register_frame_callback(FrameCb, uint8_t&)
        +get_statistics()
    }
    
    class CanRxItem {
        +uint64_t timestamp_us
        +CanIOFlags flags
        +CANFrame frame
    }
    
    class CanTxItem {
        +uint64_t deadline
        +CANFrame frame
        +uint32_t index
        +bool loopback
        +bool abort_on_error
    }
    
    CANIface --> CANFrame : uses
    CANIface --> CanRxItem : manages
    CANIface --> CanTxItem : manages
```

## Key Components

### AP_HAL::CANFrame

The `CANFrame` structure represents a raw CAN message frame as defined by the CAN 2.0 and CAN-FD specifications, with support for extended identifiers, remote transmission requests, and error frames.

### AP_HAL::CANIface

The abstract `CANIface` class provides a hardware-independent interface for CAN controller implementations, supporting multiple operating modes and frame callback mechanisms.

---

## CANFrame Structure

### Overview

The `CANFrame` structure implements a complete CAN protocol frame with support for both CAN 2.0 and CAN-FD formats. It handles frame arbitration, priority management, and data payload encoding according to ISO 11898 specifications.

### Structure Definition

```cpp
struct AP_HAL::CANFrame {
    uint32_t id;                ///< CAN ID with protocol flags
    union {
        uint8_t data[MaxDataLen];   ///< Frame payload data
        uint32_t data_32[MaxDataLen/4]; ///< 32-bit aligned access
    };
    uint8_t dlc;                ///< Data Length Code
    bool canfd;                 ///< CAN-FD frame indicator
};
```

### Constants and Flags

| Constant | Value | Description |
|----------|-------|-------------|
| `MaskStdID` | 0x000007FFU | Standard 11-bit identifier mask |
| `MaskExtID` | 0x1FFFFFFFU | Extended 29-bit identifier mask |
| `FlagEFF` | 1U << 31 | Extended Frame Format flag |
| `FlagRTR` | 1U << 30 | Remote Transmission Request flag |
| `FlagERR` | 1U << 29 | Error frame indication flag |
| `MaxDataLen` | 8 or 64 | Maximum data payload length |
| `NonFDCANMaxDataLen` | 8 | Traditional CAN maximum payload |

### Constructors

#### Default Constructor

```cpp
CANFrame()
```

**Description**: Initializes an empty CAN frame with zero ID, data, and length.

**Initialization**:
- `id = 0`
- `dlc = 0` 
- `canfd = false`
- `data` array zeroed

#### Parameterized Constructor

```cpp
CANFrame(uint32_t can_id, const uint8_t* can_data, uint8_t data_len, bool canfd_frame = false)
```

**Parameters**:
- `can_id`: CAN identifier (11-bit standard or 29-bit extended)
- `can_data`: Pointer to frame payload data
- `data_len`: Number of data bytes (0-64 for CAN-FD, 0-8 for traditional CAN)
- `canfd_frame`: Enable CAN-FD format (default: false)

**Description**: Creates a CAN frame with specified identifier and payload data. Automatically calculates the Data Length Code (DLC) based on payload size and frame type.

**Data Length Code Mapping** (CAN-FD frames):
- 0-8 bytes: DLC = data_len
- 9-12 bytes: DLC = 9
- 13-16 bytes: DLC = 10
- 17-20 bytes: DLC = 11
- 21-24 bytes: DLC = 12
- 25-32 bytes: DLC = 13
- 33-48 bytes: DLC = 14
- 49-64 bytes: DLC = 15

### Frame Type Methods

#### isExtended()

```cpp
bool isExtended() const
```

**Returns**: `true` if frame uses extended 29-bit identifier format

**Description**: Checks the Extended Frame Format (EFF) flag to determine identifier type.

#### isRemoteTransmissionRequest()

```cpp
bool isRemoteTransmissionRequest() const  
```

**Returns**: `true` if frame is a Remote Transmission Request

**Description**: RTR frames request data from other nodes without carrying payload data.

#### isErrorFrame()

```cpp
bool isErrorFrame() const
```

**Returns**: `true` if frame indicates an error condition

**Description**: Error frames are generated by CAN controllers to signal protocol violations or fault conditions.

#### isCanFDFrame()

```cpp
bool isCanFDFrame() const
```

**Returns**: `true` if frame uses CAN-FD format

**Description**: CAN-FD frames support higher data rates and payload sizes up to 64 bytes.

### CAN-FD Support Methods

#### setCanFD()

```cpp
void setCanFD(bool canfd_frame)
```

**Parameters**:
- `canfd_frame`: Enable or disable CAN-FD format

**Description**: Configures the frame for CAN-FD protocol operation.

### Data Length Code Utilities

#### dlcToDataLength()

```cpp
static uint8_t dlcToDataLength(uint8_t dlc)
```

**Parameters**:
- `dlc`: Data Length Code (0-15)

**Returns**: Actual data payload length in bytes

**Description**: Converts DLC values to actual byte counts according to CAN-FD specification.

#### dataLengthToDlc()

```cpp
static uint8_t dataLengthToDlc(uint8_t data_length)
```

**Parameters**:
- `data_length`: Data payload length in bytes

**Returns**: Corresponding Data Length Code

**Description**: Converts byte count to appropriate DLC value for frame transmission.

### Frame Arbitration and Priority

#### priorityHigherThan()

```cpp
bool priorityHigherThan(const CANFrame& rhs) const
```

**Parameters**:
- `rhs`: Reference frame for priority comparison

**Returns**: `true` if this frame has higher priority than the reference frame

**Description**: Implements CAN bus arbitration rules according to ISO 11898:

1. **Standard vs Extended**: If the first 11 bits are identical, standard frames have higher priority
2. **RTR vs Data**: For identical identifiers, data frames have higher priority than RTR frames  
3. **Identifier Value**: Lower numerical identifier values have higher priority

**Arbitration Algorithm**:
```
Priority Order (Highest to Lowest):
1. Standard ID frames with lower identifier values
2. Extended ID frames with lower identifier values  
3. Data frames vs RTR frames (same identifier)
4. Numerical identifier comparison
```

#### priorityLowerThan()

```cpp
bool priorityLowerThan(const CANFrame& rhs) const
```

**Parameters**:
- `rhs`: Reference frame for priority comparison

**Returns**: `true` if this frame has lower priority than the reference frame

**Description**: Inverse of `priorityHigherThan()` for convenient priority comparison.

### Scripting Support

#### id_signed()

```cpp
int32_t id_signed() const
```

**Returns**: Signed integer representation of frame identifier

**Description**: Provides signed ID access for scripting environments where 32-bit unsigned integers are expensive. Returns the masked identifier value as a signed integer.

### Comparison Operators

#### Equality Operator

```cpp
bool operator==(const CANFrame& rhs) const
```

**Parameters**:
- `rhs`: Frame to compare against

**Returns**: `true` if frames are identical

**Description**: Compares identifier, data length, and payload content for exact equality.

#### Inequality Operator

```cpp
bool operator!=(const CANFrame& rhs) const
```

**Parameters**:
- `rhs`: Frame to compare against

**Returns**: `true` if frames differ in any aspect

**Description**: Logical inverse of equality operator.

---

## CANIface Abstract Interface

### Overview

The `CANIface` class provides a hardware-abstraction layer for CAN controller implementations. It defines standard interfaces for frame transmission, reception, filtering, and statistics collection while supporting multiple operating modes and callback mechanisms.

### Operating Modes

```cpp
enum OperatingMode {
    PassThroughMode,    ///< Bypass filtering, forward all frames
    NormalMode,         ///< Standard CAN operation with filtering
    SilentMode,         ///< Listen-only mode, no transmission
    FilteredMode        ///< Hardware-accelerated frame filtering
};
```

### Interface Components

#### CanRxItem Structure

```cpp
struct CanRxItem {
    uint64_t timestamp_us = 0;  ///< Reception timestamp in microseconds
    CanIOFlags flags = 0;       ///< Reception flags and metadata
    CANFrame frame;             ///< Received CAN frame
};
```

**Description**: Container for received frames with timing and metadata information.

#### CanTxItem Structure

```cpp
struct CanTxItem {
    uint64_t deadline = 0;      ///< Transmission deadline
    CANFrame frame;             ///< Frame to transmit
    uint32_t index = 0;         ///< Transmission queue index
    bool loopback:1;            ///< Enable loopback testing
    bool abort_on_error:1;      ///< Abort transmission on error
    bool aborted:1;             ///< Transmission was aborted
    bool pushed:1;              ///< Frame queued for transmission
    bool setup:1;               ///< Frame configuration complete
    bool canfd_frame:1;         ///< CAN-FD frame format
};
```

**Description**: Transmission queue item with priority ordering and status tracking.

**Priority Ordering**: Items are sorted by frame priority (higher priority first) and transmission index (older frames first) for deterministic queue behavior.

#### CanFilterConfig Structure

```cpp
struct CanFilterConfig {
    uint32_t id = 0;            ///< Filter identifier pattern
    uint32_t mask = 0;          ///< Filter mask (1=match, 0=ignore)
};
```

**Description**: Hardware filter configuration for selective frame reception.

### I/O Flags

```cpp
typedef uint16_t CanIOFlags;
static const CanIOFlags Loopback = 1;         ///< Enable loopback mode
static const CanIOFlags AbortOnError = 2;     ///< Abort on transmission error
static const CanIOFlags IsForwardedFrame = 4; ///< Frame forwarded from another interface
```

### Core Interface Methods

#### init()

```cpp
virtual bool init(const uint32_t bitrate, const OperatingMode mode) = 0
```

**Parameters**:
- `bitrate`: CAN bus bitrate in bits per second (typically 125000, 250000, 500000, or 1000000)
- `mode`: Operating mode for the CAN interface

**Returns**: `true` if initialization successful

**Description**: Initializes the CAN controller hardware with specified bitrate and operating mode. Must be implemented by concrete hardware classes.

**Common Bitrates**:
- 125 kbps: Low-speed applications, longer cable runs
- 250 kbps: Automotive and industrial applications  
- 500 kbps: High-speed automotive networks
- 1000 kbps: Maximum standard CAN bitrate

#### init() with CAN-FD Support

```cpp
virtual bool init(const uint32_t bitrate, const uint32_t fdbitrate, const OperatingMode mode)
```

**Parameters**:
- `bitrate`: Arbitration phase bitrate
- `fdbitrate`: Data phase bitrate for CAN-FD frames
- `mode`: Operating mode

**Returns**: `true` if initialization successful

**Description**: Initializes CAN controller with dual bitrate support for CAN-FD operation.

#### send()

```cpp
virtual int16_t send(const CANFrame& frame, uint64_t tx_deadline, CanIOFlags flags)
```

**Parameters**:
- `frame`: CAN frame to transmit
- `tx_deadline`: Transmission deadline in microseconds
- `flags`: Transmission control flags

**Returns**: 
- `1`: Frame queued successfully
- `0`: No space in transmission queue
- Negative: Error occurred during queuing

**Description**: Queues a frame for transmission with specified deadline and flags. Handles frame callbacks and forwarding loop prevention.

**Implementation Notes**:
- Frames are prioritized according to CAN arbitration rules
- Loopback frames are processed through callback mechanisms
- Forwarded frames are added to the receive queue to prevent loops

#### receive()

```cpp
virtual int16_t receive(CANFrame& out_frame, uint64_t& out_ts_monotonic, CanIOFlags& out_flags)
```

**Parameters**:
- `out_frame`: Reference to store received frame
- `out_ts_monotonic`: Reference to store reception timestamp
- `out_flags`: Reference to store reception flags

**Returns**:
- `1`: Frame received successfully
- `0`: No frame available in receive queue
- Negative: Error occurred during reception

**Description**: Non-blocking frame reception with timestamp and metadata. Forwards frames to registered callbacks unless marked as forwarded.

### Event Handling and Selection

#### select()

```cpp
virtual bool select(bool &read_select, bool &write_select,
                   const CANFrame* const pending_tx, uint64_t timeout)
```

**Parameters**:
- `read_select`: Set to `true` if frame available for reading
- `write_select`: Set to `true` if space available for writing  
- `pending_tx`: Pointer to frame pending transmission
- `timeout`: Maximum wait time in microseconds

**Returns**: `true` if I/O event occurred, `false` if timeout

**Description**: Efficient I/O multiplexing for CAN frame transmission and reception with timeout support.

#### set_event_handle()

```cpp
virtual bool set_event_handle(AP_HAL::BinarySemaphore *sem_handle)
```

**Parameters**:
- `sem_handle`: Binary semaphore for event notification

**Returns**: `true` if semaphore registration successful

**Description**: Registers a semaphore for asynchronous notification of CAN I/O events.

### Frame Filtering

#### configureFilters()

```cpp
virtual bool configureFilters(const CanFilterConfig* filter_configs, uint16_t num_configs)
```

**Parameters**:
- `filter_configs`: Array of filter configurations
- `num_configs`: Number of filter configurations

**Returns**: `true` if filters configured successfully

**Description**: Configures hardware-accelerated frame filtering to reduce CPU load by rejecting unwanted frames at the hardware level.

**Filter Operation**:
```
Frame Acceptance = (received_id & filter_mask) == (filter_id & filter_mask)
```

#### getNumFilters()

```cpp
virtual uint16_t getNumFilters() const
```

**Returns**: Number of available hardware filters

**Description**: Returns the maximum number of hardware filters supported by the CAN controller.

### Statistics and Diagnostics

#### Bus Statistics Structure

```cpp
typedef struct {
    uint32_t tx_requests;       ///< Total transmission requests
    uint32_t tx_rejected;       ///< Rejected transmissions
    uint32_t tx_overflow;       ///< Transmission queue overflows
    uint32_t tx_success;        ///< Successful transmissions
    uint32_t tx_timedout;       ///< Transmission timeouts
    uint32_t tx_abort;          ///< Aborted transmissions
    uint32_t rx_received;       ///< Total frames received
    uint32_t rx_overflow;       ///< Reception buffer overflows
    uint32_t rx_errors;         ///< Reception errors
    uint32_t num_busoff_err;    ///< Bus-off error occurrences
    uint64_t last_transmit_us;  ///< Last transmission timestamp
} bus_stats_t;
```

#### get_statistics()

```cpp
virtual const bus_stats_t *get_statistics(void) const
```

**Returns**: Pointer to bus statistics structure or `nullptr` if unavailable

**Description**: Provides comprehensive statistics for network monitoring, performance analysis, and diagnostics.

#### getErrorCount()

```cpp
virtual uint32_t getErrorCount() const
```

**Returns**: Total error count since initialization

**Description**: Returns cumulative error count for fault analysis and network health monitoring.

#### get_stats()

```cpp
virtual void get_stats(ExpandingString &str)
```

**Parameters**:
- `str`: String buffer for formatted statistics output

**Description**: Formats comprehensive statistics into human-readable string format for debugging and monitoring.

#### is_busoff()

```cpp
virtual bool is_busoff() const
```

**Returns**: `true` if bus-off condition detected and not cleared

**Description**: Indicates whether the CAN controller has entered bus-off state due to excessive error conditions.

### Frame Callback System

#### Callback Registration

```cpp
typedef FUNCTOR_TYPEDEF(FrameCb, void, uint8_t, const AP_HAL::CANFrame &, CanIOFlags);

virtual bool register_frame_callback(FrameCb cb, uint8_t &cb_id)
```

**Parameters**:
- `cb`: Callback function for frame processing
- `cb_id`: Reference to store callback identifier

**Returns**: `true` if callback registered successfully

**Description**: Registers a callback function for processing received and transmitted frames. Supports up to 3 callbacks per interface.

**Callback Signature**:
- `uint8_t`: Interface number
- `const CANFrame&`: Frame data
- `CanIOFlags`: Frame metadata and flags

#### Callback Unregistration

```cpp
virtual void unregister_frame_callback(uint8_t cb_id)
```

**Parameters**:
- `cb_id`: Callback identifier returned by registration

**Description**: Removes a previously registered frame callback.

### Loop Prevention and Frame Forwarding

The CAN interface implements sophisticated forwarding loop prevention:

1. **Forwarded Frame Detection**: Frames marked with `IsForwardedFrame` flag are not re-forwarded
2. **Callback Isolation**: Forwarded frames bypass callback processing on the sending interface
3. **Queue Management**: Forwarded frames are added to receive queues to maintain normal processing flow

**Frame Processing Flow**:
```mermaid
graph TD
    A[Frame Received] --> B{Is Forwarded?}
    B -->|No| C[Process Callbacks]  
    B -->|Yes| D[Skip Callbacks]
    C --> E[Forward to Callbacks]
    D --> F[Add to RX Queue]
    E --> F
    F --> G[Complete Processing]
```

### Testing and Development Support

#### flush_tx()

```cpp
virtual void flush_tx()
```

**Description**: Flushes transmission queue for testing purposes. Not intended for normal operation.

#### clear_rx()

```cpp
virtual void clear_rx()
```

**Description**: Clears reception queue for testing purposes. Not intended for normal operation.

### Status Methods

#### is_initialized()

```cpp
virtual bool is_initialized() const = 0
```

**Returns**: `true` if interface has been successfully initialized

**Description**: Indicates whether the CAN interface is ready for operation.

#### get_operating_mode()

```cpp
OperatingMode get_operating_mode()
```

**Returns**: Current operating mode of the interface

**Description**: Returns the configured operating mode for the CAN interface.

---

## Usage Examples

### Basic Frame Creation and Transmission

```cpp
// Create a standard CAN frame with 8 bytes of data
uint8_t payload[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
AP_HAL::CANFrame frame(0x123, payload, 8, false);

// Initialize CAN interface at 500 kbps in normal mode
can_iface->init(500000, AP_HAL::CANIface::NormalMode);

// Send frame with 100ms deadline
uint64_t deadline = AP_HAL::micros64() + 100000;
int16_t result = can_iface->send(frame, deadline, 0);

if (result == 1) {
    // Frame queued successfully
} else if (result == 0) {
    // No space in queue, retry later
} else {
    // Error occurred
}
```

### CAN-FD Frame Handling

```cpp
// Create a CAN-FD frame with 32 bytes of data
uint8_t large_payload[32];
for (int i = 0; i < 32; i++) {
    large_payload[i] = i;
}

AP_HAL::CANFrame canfd_frame(0x1FFFFFFF, large_payload, 32, true);
canfd_frame.setCanFD(true);

// Initialize with dual bitrate: 500 kbps arbitration, 2 Mbps data
can_iface->init(500000, 2000000, AP_HAL::CANIface::NormalMode);

// Send CAN-FD frame
can_iface->send(canfd_frame, AP_HAL::micros64() + 50000, 0);
```

### Frame Reception and Processing

```cpp
// Non-blocking frame reception
AP_HAL::CANFrame received_frame;
uint64_t timestamp;
AP_HAL::CANIface::CanIOFlags flags;

int16_t result = can_iface->receive(received_frame, timestamp, flags);

if (result == 1) {
    // Frame received successfully
    if (received_frame.isExtended()) {
        // Process extended identifier frame
        uint32_t ext_id = received_frame.id & AP_HAL::CANFrame::MaskExtID;
    } else {
        // Process standard identifier frame  
        uint32_t std_id = received_frame.id & AP_HAL::CANFrame::MaskStdID;
    }
    
    // Access frame data
    for (int i = 0; i < received_frame.dlc; i++) {
        uint8_t data_byte = received_frame.data[i];
        // Process data byte
    }
}
```

### Frame Callback Registration

```cpp
// Define callback function
void frame_callback(uint8_t iface_num, const AP_HAL::CANFrame &frame, 
                   AP_HAL::CANIface::CanIOFlags flags) {
    if (flags & AP_HAL::CANIface::IsForwardedFrame) {
        // Handle forwarded frame
        return;
    }
    
    // Process normal frame
    uint32_t frame_id = frame.id & (frame.isExtended() ? 
                                   AP_HAL::CANFrame::MaskExtID : 
                                   AP_HAL::CANFrame::MaskStdID);
    
    // Frame-specific processing based on ID
    switch (frame_id) {
        case 0x100:
            // Handle sensor data frame
            break;
        case 0x200:
            // Handle actuator command frame
            break;
        default:
            // Handle unknown frame
            break;
    }
}

// Register callback
uint8_t callback_id;
if (can_iface->register_frame_callback(FUNCTOR_BIND_MEMBER(&frame_callback, void, 
                                      uint8_t, const AP_HAL::CANFrame &, 
                                      AP_HAL::CANIface::CanIOFlags), callback_id)) {
    // Callback registered successfully
}

// Later, unregister callback
can_iface->unregister_frame_callback(callback_id);
```

### Hardware Filter Configuration

```cpp
// Configure filters to accept only specific frame ranges
AP_HAL::CANIface::CanFilterConfig filters[2];

// Filter 1: Accept frames with IDs 0x100-0x1FF
filters[0].id = 0x100;
filters[0].mask = 0xFF00;  // Match upper 8 bits

// Filter 2: Accept specific extended frame ID
filters[1].id = 0x18FF1234 | AP_HAL::CANFrame::FlagEFF;
filters[1].mask = 0x1FFFFFFF;  // Exact match

// Apply filters
if (can_iface->configureFilters(filters, 2)) {
    // Filters configured successfully
}
```

### Statistics Monitoring

```cpp
// Retrieve and display bus statistics
const AP_HAL::CANIface::bus_stats_t *stats = can_iface->get_statistics();

if (stats != nullptr) {
    printf("CAN Bus Statistics:\n");
    printf("TX Requests: %u\n", stats->tx_requests);
    printf("TX Success: %u\n", stats->tx_success);
    printf("TX Errors: %u\n", stats->tx_rejected + stats->tx_overflow + stats->tx_timedout);
    printf("RX Received: %u\n", stats->rx_received);
    printf("RX Errors: %u\n", stats->rx_errors + stats->rx_overflow);
    printf("Bus-off Events: %u\n", stats->num_busoff_err);
    
    if (stats->last_transmit_us > 0) {
        uint64_t time_since_tx = AP_HAL::micros64() - stats->last_transmit_us;
        printf("Last TX: %llu us ago\n", time_since_tx);
    }
}

// Check for bus-off condition
if (can_iface->is_busoff()) {
    printf("WARNING: CAN interface is in bus-off state\n");
    // Implement recovery procedure
}
```

---

## Protocol Compliance and Standards

### CAN 2.0 Specification Compliance

The CANFrame implementation fully complies with ISO 11898-1 (CAN 2.0) specification:

- **Standard Identifier**: 11-bit identifier (0x000-0x7FF)
- **Extended Identifier**: 29-bit identifier (0x00000000-0x1FFFFFFF)  
- **Data Length**: 0-8 bytes for traditional CAN frames
- **Remote Transmission Request**: RTR bit support
- **Error Frame Detection**: Error frame flag handling
- **Arbitration Rules**: Compliant priority determination

### CAN-FD Specification Support

CAN-FD (Flexible Data Rate) support includes:

- **Extended Data Length**: Up to 64 bytes payload
- **Data Length Code Mapping**: Proper DLC encoding for payloads > 8 bytes
- **Dual Bitrate**: Separate arbitration and data phase bitrates
- **Backward Compatibility**: Seamless integration with traditional CAN nodes

### Network Management Features

The interface supports distributed vehicle system requirements:

- **Multi-Interface Support**: Multiple CAN buses with frame forwarding
- **Callback System**: Flexible frame processing and routing
- **Loop Prevention**: Forwarded frame detection and handling
- **Priority Management**: Hardware-compliant frame arbitration
- **Statistics Collection**: Comprehensive network monitoring and diagnostics

### Safety and Reliability

Critical safety features include:

- **Bus-off Detection**: Automatic fault condition monitoring
- **Error Counting**: Cumulative error tracking for reliability analysis
- **Transmission Deadlines**: Time-bounded frame delivery
- **Queue Management**: Priority-based transmission ordering
- **Filter Validation**: Hardware-accelerated frame filtering for performance

---

## Integration with ArduPilot Systems

### DroneCAN Protocol Support

The CAN interface provides the foundation for DroneCAN (formerly UAVCAN) protocol implementation:

- **Node Management**: Dynamic node ID allocation and heartbeat monitoring
- **Service Calls**: Request-response communication patterns
- **Parameter Distribution**: Network-wide parameter synchronization
- **Firmware Updates**: Over-the-network firmware distribution

### Sensor Integration

CAN-based sensors utilize the interface for:

- **GPS Receivers**: High-precision positioning with RTCM corrections
- **IMU Sensors**: High-rate inertial measurement distribution
- **Barometric Sensors**: Altitude and weather data communication
- **Rangefinders**: Obstacle detection and terrain following data

### Actuator Control

Electronic speed controllers and servo actuators use CAN for:

- **Command Distribution**: Real-time motor and servo commands
- **Telemetry Feedback**: Motor current, temperature, and RPM data
- **Configuration Management**: Parameter updates and calibration
- **Health Monitoring**: Fault detection and status reporting

### System Architecture Integration

```mermaid
graph TB
    subgraph "ArduPilot Core"
        FC[Flight Controller]
        AP[Autopilot Logic]
        HAL[Hardware Abstraction Layer]
    end
    
    subgraph "CAN Interface Layer"
        CI[CANIface Implementation]
        CF[CANFrame Processing]
        CB[Callback Management]
    end
    
    subgraph "CAN Network"
        ESC[Electronic Speed Controllers]
        GPS[GPS Receivers]
        IMU[IMU Sensors]
        SERVO[Servo Actuators]
    end
    
    FC --> AP
    AP --> HAL
    HAL --> CI
    CI --> CF
    CF --> CB
    
    CI --> ESC
    CI --> GPS
    CI --> IMU
    CI --> SERVO
    
    ESC --> CI
    GPS --> CI
    IMU --> CI
    SERVO --> CI
```

This comprehensive CAN interface documentation provides the foundation for implementing robust, standards-compliant CAN communication in ArduPilot autonomous vehicle systems. The interface supports both traditional CAN 2.0 and modern CAN-FD protocols while providing the flexibility needed for diverse vehicle applications and sensor integration requirements.

## References

- **Source Files**: 
  - `libraries/AP_HAL/CANIface.h` - Interface definitions and structure declarations
  - `libraries/AP_HAL/CANIface.cpp` - Core implementation and frame processing logic

- **Standards Compliance**:
  - ISO 11898-1: CAN 2.0 specification for standard and extended frames
  - ISO 11898-7: CAN-FD specification for flexible data rate support
  - DroneCAN Protocol: Application-layer protocol for UAV systems

- **Related Documentation**:
  - ArduPilot DroneCAN integration guide
  - Hardware abstraction layer architecture documentation  
  - Vehicle-specific CAN network configuration guides