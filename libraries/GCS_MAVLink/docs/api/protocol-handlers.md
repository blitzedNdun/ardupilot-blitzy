# MAVLink Protocol Handlers API Reference

## Overview

This document provides comprehensive API reference documentation for all MAVLink protocol handlers in the ArduPilot Ground Control Station (GCS) communication subsystem. These handlers implement bidirectional communication protocols between ground control stations and the autopilot for parameter management, file operations, device control, and safety-critical system operations.

## Table of Contents

1. [Parameter Management Protocol](#parameter-management-protocol)
2. [File Transfer Protocol (FTP)](#file-transfer-protocol-ftp)
3. [Device Operations Protocol](#device-operations-protocol)
4. [Serial Control Protocol](#serial-control-protocol)
5. [Servo and Relay Control](#servo-and-relay-control)
6. [Geofence Management](#geofence-management)
7. [Rally Point Management](#rally-point-management)
8. [Message Signing and Authentication](#message-signing-and-authentication)

---

## Parameter Management Protocol

### Overview

The parameter management protocol provides comprehensive access to ArduPilot's configuration system, supporting over 1000+ configurable vehicle parameters with secure validation, persistent storage, and real-time synchronization across multiple ground control stations.

### Core Classes and Interfaces

#### GCS_MAVLINK Parameter Management

```cpp
/**
 * @brief Handle MAVLink parameter protocol messages
 * @details Central router for all parameter-related MAVLink communications
 * @param[in] msg The received MAVLink message
 * @note Supports PARAM_REQUEST_LIST, PARAM_SET, and PARAM_REQUEST_READ
 */
void handle_common_param_message(const mavlink_message_t &msg);
```

#### Parameter Request Processing

```cpp
/**
 * @brief Handle bulk parameter download requests (PARAM_REQUEST_LIST)
 * @details Initiates complete parameter download session with bandwidth management
 * @param[in] msg MAVLink PARAM_REQUEST_LIST message
 * 
 * @note Typically used when ground control stations first connect
 * @warning Multiple concurrent requests will restart the download session
 * 
 * Performance Characteristics:
 * - Parameter counting: ~30ms on typical hardware
 * - Transmission time: 30-120 seconds depending on link speed
 * - Memory footprint: Minimal (iterator state only)
 */
void handle_param_request_list(const mavlink_message_t &msg);

/**
 * @brief Handle individual parameter read requests (PARAM_REQUEST_READ)
 * @details Provides immediate access to specific parameters by name or index
 * @param[in] msg MAVLink PARAM_REQUEST_READ message
 * 
 * @note Queues request for asynchronous processing via IO timer
 * @warning Request queue capacity limited to 20 entries
 * 
 * Bandwidth Reservation:
 * - Dedicated space reservation prevents transmission failures
 * - Dynamic space management based on payload availability
 * - Timeout-based reservation cleanup
 */
void handle_param_request_read(const mavlink_message_t &msg);

/**
 * @brief Handle parameter modification requests (PARAM_SET)
 * @details Secure parameter modification with comprehensive validation
 * @param[in] msg MAVLink PARAM_SET message containing parameter changes
 * 
 * @warning SAFETY CRITICAL: Parameter changes affect vehicle behavior
 * @warning Modifying flight-critical parameters can affect vehicle safety
 * 
 * Security Framework:
 * - Parameter write authorization via allow_set_via_mavlink()
 * - Arming state-based access control
 * - Value range validation and sanity checking
 * - Audit logging with timestamp and source tracking
 */
void handle_param_set(const mavlink_message_t &msg);
```

#### Intelligent Parameter Streaming

```cpp
/**
 * @brief Intelligent parameter streaming with adaptive bandwidth management
 * @details Core bulk parameter transmission with flow control
 * 
 * @note Called from deferred message handling system
 * @warning Execution time limited to 1ms to maintain real-time performance
 * 
 * Bandwidth Management:
 * - Limits parameter traffic to 30% of available link bandwidth
 * - Adapts transmission rate based on link quality
 * - Implements time-based execution limiting
 * 
 * Flow Control Integration:
 * - Detects hardware flow control capability
 * - Reduces rate on links without flow control (max 5 params/cycle)
 * - Monitors transmit buffer utilization
 */
void queued_param_send();

/**
 * @brief Detect hardware flow control capability
 * @return true if channel has reliable flow control
 * @return false if conservative transmission rates should be used
 * 
 * @note USB connections assumed to have flow control
 * @warning Incorrect detection can lead to communication stalls
 */
bool have_flow_control(void);
```

#### Asynchronous Parameter Processing

```cpp
/**
 * @brief Background IO timer for parameter request processing
 * @details Processes parameter lookup in dedicated IO timer context
 * 
 * @note Runs in separate thread to prevent main loop blocking
 * @warning Parameter counting operation (~30ms) occurs on every invocation
 * 
 * Thread Safety:
 * - Lock-free ObjectBuffer queues for inter-thread communication
 * - Atomic queue operations prevent race conditions
 * - Safe concurrent execution with main flight control loop
 */
void param_io_timer(void);

/**
 * @brief Transmit high-priority asynchronous parameter replies
 * @return Number of parameter replies successfully transmitted (0-5 per call)
 * 
 * @note Higher priority than bulk parameter streaming
 * @warning Internal queue consistency errors indicate serious system problems
 * 
 * Performance Characteristics:
 * - Processing time: <1ms per reply under normal conditions
 * - Maximum throughput: 5 replies per main loop cycle
 * - CPU utilization: <0.1% during active processing
 */
uint8_t send_parameter_async_replies();
```

#### Parameter Value Broadcasting

```cpp
/**
 * @brief Send parameter value to specific MAVLink channel
 * @param[in] param_name Parameter name (null-terminated, max 16 characters)
 * @param[in] param_type ArduPilot parameter type
 * @param[in] param_value Parameter value as floating-point
 * 
 * @note Single channel transmission only
 * @warning Returns silently if insufficient payload space
 */
void send_parameter_value(const char *param_name, ap_var_type param_type, float param_value);

/**
 * @brief Broadcast parameter value to all active MAVLink connections
 * @param[in] param_name Parameter name (automatically truncated to 16 chars)
 * @param[in] param_type ArduPilot parameter type
 * @param[in] param_value Parameter value as floating-point
 * 
 * @note Broadcasts to ALL active channels
 * @warning Excessive broadcast frequency can saturate communication links
 * 
 * Audit Trail:
 * - Automatic parameter logging to flight data logs
 * - Timestamp correlation with modification events
 * - Integration with AP_Logger for centralized management
 */
void send_parameter_value(const char *param_name, ap_var_type param_type, float param_value);
```

#### Stream Rate Configuration

```cpp
/**
 * @brief Handle MAVLink data stream rate configuration (REQUEST_DATA_STREAM)
 * @param[in] msg REQUEST_DATA_STREAM message with rate configuration
 * 
 * @warning High stream rates can saturate low-bandwidth links
 * 
 * Stream Categories:
 * - RAW_SENSORS: IMU, GPS, barometer data
 * - EXTENDED_STATUS: System health, battery, mode information
 * - RC_CHANNELS: Manual control inputs and override status
 * - RAW_CONTROLLER: PID controller outputs and tuning data
 * - POSITION: Navigation state, waypoint progress, GPS accuracy
 * - EXTRA1/2/3: Vehicle-specific additional telemetry
 */
void handle_request_data_stream(const mavlink_message_t &msg);
```

### Error Handling and Security

#### Parameter Access Control
- Parameter write authorization through `allow_set_via_mavlink()` validation
- Arming state-based restrictions for flight-critical parameters
- Value range validation and sanity checking for all parameter types
- Cryptographic validation for critical parameter modifications

#### Audit and Logging
- Complete audit trail for all parameter changes
- Timestamp and source identification for security investigations
- Integration with flight data logs for post-flight analysis
- Parameter change events with AP_Logger integration

---

## File Transfer Protocol (FTP)

### Overview

The MAVLink FTP implementation provides secure file system operations over MAVLink protocol, enabling ground control stations to upload/download files, manage directories, and perform system administration tasks with comprehensive security validation.

### Core Classes and Interfaces

#### FTP Message Handling

```cpp
/**
 * @brief Handle incoming MAVLink FILE_TRANSFER_PROTOCOL messages
 * @param[in] msg MAVLink message containing FTP protocol data
 * 
 * @note Performs lazy initialization of FTP subsystem on first use
 * @warning Message dropping occurs when request queue is full
 * 
 * Protocol Structure:
 * - Sequence number (16-bit little-endian)
 * - Session ID and operation codes
 * - File offset (32-bit little-endian)
 * - Command data payload (up to 239 bytes)
 */
void handle_file_transfer_protocol(const mavlink_message_t &msg);
```

#### FTP Subsystem Initialization

```cpp
/**
 * @brief Initialize MAVLink FTP server subsystem
 * @return true if initialization successful, false on failure
 * 
 * @note Idempotent - multiple calls safe if already initialized
 * @warning Initialization failure disables all FTP functionality
 * 
 * Memory Requirements:
 * - Request queue: ~1.2KB (5 × 240 bytes per pending_ftp)
 * - Worker thread stack: 2560 bytes
 * - Total additional memory: ~3.8KB when active
 * 
 * Thread Architecture:
 * - Dedicated worker thread at I/O priority
 * - Asynchronous processing prevents blocking flight control
 * - Queue-based request management with overflow protection
 */
bool ftp_init(void);
```

#### FTP Response Management

```cpp
/**
 * @brief Send FTP reply message with flow control
 * @param[in] reply FTP response structure containing operation results
 * @return true if message queued successfully, false if deferred
 * 
 * @note Non-blocking transmission prevents worker thread stalling
 * @warning Buffer overflow protection critical for memory safety
 * 
 * Flow Control Strategy:
 * - Lower threshold (33 vs 49 bytes) prioritizes FTP responsiveness
 * - Channel locking prevents concurrent access
 * - Payload space validation before message construction
 */
bool send_ftp_reply(const pending_ftp &reply);

/**
 * @brief Reliably transmit FTP responses with session management
 * @param[in,out] reply FTP response structure to transmit
 * 
 * @note Blocks until successful transmission (worker thread context only)
 * @warning Session timeout tracking updated on every transmission
 * 
 * Session Management:
 * - Blocking retry loop handles temporary buffer congestion
 * - Critical for maintaining protocol reliability
 * - Special compatibility for legacy parameter downloads
 */
void ftp_push_replies(pending_ftp &reply);
```

#### Security and Validation

```cpp
/**
 * @brief Validate filename length and null termination
 * @param[in] request FTP request structure containing filename data
 * @return true if filename format valid and safe, false if validation fails
 * 
 * @warning SECURITY CRITICAL: Prevents buffer overflow and path traversal
 * @warning Improper validation can lead to memory corruption
 * 
 * Security Validation:
 * - Rejects zero-length filenames
 * - Validates declared size matches actual string content
 * - Ensures proper null termination when present
 * - Prevents buffer overrun during string operations
 */
bool ftp_check_name_len(const struct pending_ftp &request);

/**
 * @brief Generate standardized FTP error responses
 * @param[in,out] response FTP response structure to populate
 * @param[in] error FTP error code identifying failure type
 * 
 * @warning errno values may not be thread-local on ChibiOS systems
 * 
 * Error Response Format:
 * - response.opcode = FTP_OP::Nack (operation failure)
 * - response.data[0] = Primary error code (FTP_ERROR enum)
 * - response.data[1] = Secondary errno value (if applicable)
 * 
 * Supported Error Translations:
 * - EEXIST → FTP_ERROR::FileExists
 * - ENOENT → FTP_ERROR::FileNotFound
 * - Other errno → FTP_ERROR::FailErrno + raw errno
 */
void ftp_error(struct pending_ftp &response, FTP_ERROR error);
```

### FTP Worker Thread Operations

The FTP subsystem operates through a dedicated worker thread that processes file operations asynchronously to prevent blocking real-time flight control operations.

#### Worker Thread Architecture
- **Thread Priority**: I/O priority (balanced with responsiveness requirements)
- **Queue Management**: Circular buffer with 5 pending request capacity
- **Session Timeout**: 3 seconds of inactivity triggers cleanup
- **Error Recovery**: Automatic retry mechanisms for transient failures

#### Supported FTP Operations
- **File Upload/Download**: Binary file transfer with integrity checking
- **Directory Operations**: Listing, creation, and navigation
- **File Management**: Creation, deletion, and attribute modification
- **CRC32 Validation**: Data integrity verification for transfers
- **Burst Mode**: Optimized high-throughput transfer capabilities

### Security Considerations

#### Path Validation
- Comprehensive validation prevents directory traversal attacks (`../`, absolute paths)
- File access restricted to authorized filesystem areas
- Input sanitization prevents buffer overflow vulnerabilities

#### Session Management
- Session timeout enforcement prevents resource leaks
- Automatic cleanup prevents file descriptor exhaustion
- Multi-session support with proper isolation

#### Access Control
- File system access limited to designated safe areas
- Operation logging for security audit purposes
- Integration with vehicle arming state for safety-critical files

---

## Device Operations Protocol

### Overview

The device operations protocol provides controlled low-level access to I2C and SPI devices for diagnostics, calibration, and advanced sensor configuration. This functionality enables ground control stations to directly interact with hardware components for troubleshooting and development purposes.

### Core Device Operation Handlers

#### Device Read Operations

```cpp
/**
 * @brief Handle MAVLink DEVICE_OP_READ messages for reading device registers
 * @param[in] msg MAVLink message containing device read parameters
 * 
 * @warning Bypasses normal sensor driver safety checks
 * @warning Can interfere with flight control systems during operation
 * @warning Limited to 10ms semaphore timeout to prevent blocking
 * 
 * Device Operation Parameters:
 * - bustype: DEVICE_OP_BUSTYPE_I2C or DEVICE_OP_BUSTYPE_SPI
 * - bus: Bus number for I2C devices (0-based index)
 * - address: I2C device address (7-bit format)
 * - busname: SPI device name identifier for SPI devices
 * - regstart: Starting register (0xFF for raw transfer mode)
 * - count: Number of bytes to read
 * - bank: Device bank/page selector for multi-bank devices
 * 
 * Error Codes:
 * - 0: Success - operation completed successfully
 * - 1: Invalid bus type - unsupported bus type specified
 * - 2: Device not found - unable to create device handle
 * - 3: Semaphore timeout - device busy or unresponsive
 * - 4: Transfer failure - device communication failed
 * - 5: Invalid count - requested bytes exceed message limits
 */
void handle_device_op_read(const mavlink_message_t &msg);

/**
 * @brief Handle MAVLink DEVICE_OP_WRITE messages for writing device registers
 * @param[in] msg MAVLink message containing device write parameters
 * 
 * @warning Device write operations can permanently modify configuration
 * @warning May affect sensor calibration or operational parameters
 * @warning Only perform during ground testing - never during flight
 * @warning Some devices have write-once registers or configuration locks
 * 
 * Register vs Raw Transfer Modes:
 * - Register Mode (regstart != 0xFF): Writes consecutive registers
 * - Raw Transfer Mode (regstart == 0xFF): Direct bus transfer
 * 
 * Error Codes:
 * - 0: Success - operation completed successfully
 * - 1: Invalid bus type - unsupported bus type
 * - 2: Device not found - unable to create device handle
 * - 3: Semaphore timeout - could not acquire device access
 * - 4: Transfer failure - device communication failed during write
 */
void handle_device_op_write(const mavlink_message_t &msg);
```

### Device Access Management

#### I2C Device Access
```cpp
// Create I2C device handle using bus number and device address
dev = hal.i2c_mgr->get_device_ptr(packet.bus, packet.address);

// Acquire device semaphore with timeout for exclusive access
if (!dev->get_semaphore()->take(10)) {
    retcode = 3; // Semaphore timeout
    goto fail;
}

// Perform register-based or raw transfer operations
bool success = dev->read_bank_registers(bank, regstart, data, count);
// or
bool success = dev->transfer_bank(bank, nullptr, 0, data, count);
```

#### SPI Device Access
```cpp
// Create SPI device handle using bus name identifier
dev = hal.spi->get_device_ptr(packet.busname);

// Device operations follow same semaphore and transfer patterns as I2C
// but use SPI-specific device naming and protocol characteristics
```

### Transfer Modes

#### Register Mode (regstart != 0xFF)
- **Purpose**: Standard register-based device protocols
- **Operation**: Reads/writes consecutive registers starting from regstart
- **Use Cases**: Standard sensor configuration, calibration parameter access
- **Benefits**: Familiar register-addressing model for most devices

#### Raw Transfer Mode (regstart == 0xFF)
- **Purpose**: Non-standard protocols or command sequences
- **Operation**: Direct bus transfer without register addressing
- **Use Cases**: Devices with special command sequences, bulk data transfers
- **Benefits**: Maximum flexibility for unusual device protocols

### Security and Safety Considerations

#### Access Control
- **Compile-time Configuration**: Disabled on resource-constrained controllers
- **Ground Operation Only**: Should never be used during flight operations
- **Semaphore Protection**: Prevents conflicts with normal sensor drivers
- **Timeout Enforcement**: 10ms limit prevents communication thread blocking

#### Hardware Protection
- **Automatic Resource Cleanup**: Device handles created and destroyed per operation
- **Thread Safety**: Semaphore-based exclusive device access
- **Error Isolation**: Failed operations don't affect other system components
- **Range Validation**: Data count validation prevents buffer overruns

---

## Serial Control Protocol

### Overview

The serial control protocol enables secure tunneling of serial data over MAVLink, providing ground control stations with controlled access to various serial ports including telemetry channels, GPS receivers, and direct UART interfaces.

### Core Serial Control Handler

```cpp
/**
 * @brief Handle MAVLink SERIAL_CONTROL messages for remote serial port access
 * @param[in] msg MAVLink SERIAL_CONTROL message with tunneling request
 * 
 * @warning SECURITY CRITICAL: Provides low-level hardware access
 * @warning Could compromise system security if misused
 * @warning Should only be enabled in trusted environments
 * 
 * Protocol Features:
 * - Device-specific port routing (TELEM1/2, GPS1/2, SERIAL0-9)
 * - Exclusive vs shared access control with channel locking
 * - Dynamic baudrate configuration for target devices
 * - Blocking vs non-blocking I/O operation modes
 * - Flow control management for bootloader compatibility
 * 
 * Security Considerations:
 * - Validates reply flag to prevent packet loops
 * - Implements exclusive locking to prevent interference
 * - Provides controlled access to system serial ports
 * - GPS port coordination for navigation safety
 */
void handle_serial_control(const mavlink_message_t &msg);
```

### Device Selection and Access Control

#### Telemetry Port Access
```cpp
// TELEMETRY PORT 1 ACCESS
case SERIAL_CONTROL_DEV_TELEM1: {
    GCS_MAVLINK *link = gcs().chan(1);
    if (link == nullptr) break;
    stream = port = link->get_uart();
    link->lock(exclusive);  // Prevent MAVLink traffic interference
    break;
}

// TELEMETRY PORT 2 ACCESS  
case SERIAL_CONTROL_DEV_TELEM2: {
    GCS_MAVLINK *link = gcs().chan(2);
    if (link == nullptr) break;
    stream = port = link->get_uart();
    link->lock(exclusive);
    break;
}
```

#### GPS Receiver Access
```cpp
// GPS RECEIVER PORT 1 ACCESS
case SERIAL_CONTROL_DEV_GPS1:
    stream = port = hal.serial(3);  // Hardware serial port 3
    AP::gps().lock_port(0, exclusive);  // Coordinate with GPS subsystem
    break;

// GPS RECEIVER PORT 2 ACCESS
case SERIAL_CONTROL_DEV_GPS2:
    stream = port = hal.serial(4);  // Hardware serial port 4
    AP::gps().lock_port(1, exclusive);  // Lock GPS port 1 (zero-indexed)
    break;
```

#### Direct UART Access
```cpp
// DIRECT UART PORT ACCESS (SERIAL0-SERIAL9)
case SERIAL_CONTROL_SERIAL0 ... SERIAL_CONTROL_SERIAL9: {
    uint8_t serial_id = packet.device - SERIAL_CONTROL_SERIAL0;
    stream = port = AP::serialmanager().get_serial_by_id(serial_id);
    
    // Search for MAVLink channels using this port and apply locking
    for (uint8_t i=0; i<gcs().num_gcs(); i++) {
        GCS_MAVLINK *link = gcs().chan(i);
        if (link != nullptr && link->get_uart() == port) {
            link->lock(exclusive);
            break;
        }
    }
    break;
}
```

### Serial Protocol Operations

#### Data Transmission and Reception
```cpp
// Handle data transmission (SERIAL_CONTROL_FLAG_REQUEST clear)
if ((packet.flags & SERIAL_CONTROL_FLAG_REQUEST) == 0) {
    // Write data to target serial port
    if (port != nullptr && packet.count > 0) {
        port->write(packet.data, packet.count);
    }
}

// Handle data reception request (SERIAL_CONTROL_FLAG_REQUEST set)
if (packet.flags & SERIAL_CONTROL_FLAG_REQUEST) {
    uint16_t bytes_read = 0;
    uint8_t read_data[70] = {};  // Match MAVLink payload limit
    
    if (stream != nullptr) {
        // Read available data from serial port
        bytes_read = stream->available();
        if (bytes_read > sizeof(read_data)) {
            bytes_read = sizeof(read_data);
        }
        if (bytes_read > 0) {
            stream->read(read_data, bytes_read);
        }
    }
    
    // Send response with read data
    mavlink_msg_serial_control_send(/* parameters */);
}
```

#### Baudrate Configuration
```cpp
// Dynamic baudrate configuration when specified
if (packet.baudrate != 0 && port != nullptr) {
    // Only change baudrate if different from current setting
    // Prevents unnecessary UART reconfiguration
    port->begin(packet.baudrate);
}
```

#### Flow Control Management
```cpp
// Disable flow control for exclusive access (bootloader compatibility)
if (exclusive && port != nullptr) {
    // Essential for firmware updates and direct device programming
    port->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
} else if (port != nullptr) {
    // Restore flow control for normal operation
    port->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_AUTO);
}
```

### Security and Safety Features

#### Access Validation
- **Reply Flag Checking**: Prevents infinite packet loops by rejecting reply packets
- **Exclusive Access Control**: Prevents multiple processes from interfering
- **Device Availability Validation**: Ensures target device exists and is accessible
- **Stream Validation**: Critical error handling for null stream pointers

#### Resource Protection
- **Session Management**: Automatic cleanup of locked resources
- **GPS Coordination**: Prevents navigation disruption during GPS port access
- **MAVLink Channel Locking**: Coordinates with existing telemetry traffic
- **Timeout Protection**: Prevents indefinite resource blocking

#### Hardware Safeguards
- **Port Isolation**: Each device access properly isolated from others
- **Configuration Preservation**: Original settings restored after exclusive access
- **Error Recovery**: Graceful handling of communication failures
- **Flow Control Adaptation**: Automatic adjustment for different operation modes

---

## Servo and Relay Control

### Overview

The servo and relay control protocol provides MAVLink interface for controlling actuators and external devices, supporting both immediate operations and sequenced automation. This system enables remote control of servos, relays, and other vehicle accessories.

### Core Control Handler

```cpp
/**
 * @brief Handle MAVLink servo and relay control commands
 * @param[in] packet MAVLink command_int packet containing servo/relay parameters
 * @return MAV_RESULT execution status
 * 
 * @warning All operations directly control vehicle actuators
 * @warning Improper use can result in vehicle damage or safety hazards
 * @warning Ensure proper parameter validation and safety interlocks
 * 
 * Command Parameters:
 * - param1: Channel/relay number (1-based indexing)
 * - param2: PWM value for servos, state for relays (0/1)
 * - param3: Repeat count for sequence operations
 * - param4: Cycle time in seconds for sequence operations
 * 
 * Return Values:
 * - MAV_RESULT_ACCEPTED: Command executed successfully
 * - MAV_RESULT_FAILED: Invalid parameters or hardware error
 * - MAV_RESULT_UNSUPPORTED: Subsystem unavailable
 */
MAV_RESULT handle_servorelay_message(const mavlink_command_int_t &packet);
```

### Servo Control Operations

#### Immediate Servo Positioning

```cpp
/**
 * MAV_CMD_DO_SET_SERVO: Immediate servo position control
 * 
 * @warning Causes immediate servo movement - ensure mechanical safety
 * 
 * Command Parameters:
 * - param1: Servo channel number (1-based, typically 1-16)
 * - param2: PWM pulse width in microseconds (typically 1000-2000μs)
 * 
 * Safety Features:
 * - Channel number validation against available servo outputs
 * - PWM range checking to prevent servo damage (800-2200μs limits)
 * - Arming state verification for safety-critical servos
 * 
 * Implementation:
 * if (handler->do_set_servo(packet.param1, packet.param2)) {
 *     result = MAV_RESULT_ACCEPTED;
 * }
 */
case MAV_CMD_DO_SET_SERVO:
```

#### Sequenced Servo Operations

```cpp
/**
 * MAV_CMD_DO_REPEAT_SERVO: Sequenced servo oscillation control
 * 
 * @warning Extended servo cycling can cause overheating and failure
 * @warning Monitor servo current draw during sequence operations
 * 
 * Command Parameters:
 * - param1: Servo channel number (1-based)
 * - param2: PWM pulse width for oscillation endpoint
 * - param3: Number of oscillation cycles to perform
 * - param4: Cycle time in seconds (converted to milliseconds)
 * 
 * Operation:
 * Creates repeating movement between current position and specified PWM value.
 * Useful for signaling, payload release, or attention-getting movements.
 * 
 * Safety Considerations:
 * - Repeated movement causes mechanical wear
 * - High cycle counts may interfere with flight operations
 * - Short cycle times may exceed servo response capabilities
 */
case MAV_CMD_DO_REPEAT_SERVO:
```

### Relay Control Operations

#### Immediate Relay Switching

```cpp
/**
 * MAV_CMD_DO_SET_RELAY: Immediate relay state control
 * 
 * @warning May control safety-critical systems
 * @warning Verify proper electrical isolation before connecting critical loads
 * 
 * Command Parameters:
 * - param1: Relay number (0-based indexing, typically 0-3)
 * - param2: Relay state (0 = OFF/LOW, 1 = ON/HIGH)
 * 
 * Hardware Integration:
 * Relay outputs typically connected to external switching circuits
 * for controlling higher voltage/current loads than flight controller
 * can directly handle.
 * 
 * Common Applications:
 * - Camera trigger control
 * - LED/strobe light switching
 * - Payload bay door actuation
 * - Auxiliary equipment power control
 */
case MAV_CMD_DO_SET_RELAY:
    if (handler->do_set_relay(packet.param1, packet.param2)) {
        result = MAV_RESULT_ACCEPTED;
    }
    break;
```

#### Sequenced Relay Operations

```cpp
/**
 * MAV_CMD_DO_REPEAT_RELAY: Sequenced relay switching control
 * 
 * @warning High-frequency switching may cause EMI or component stress
 * @warning Verify external circuit compatibility with switching frequency
 * 
 * Command Parameters:
 * - param1: Relay number (0-based indexing)
 * - param2: Number of ON/OFF cycles to perform
 * - param3: Cycle time in seconds (converted to milliseconds)
 * 
 * Operation Sequence:
 * 1. Turn relay ON for (cycle_time/2) duration
 * 2. Turn relay OFF for (cycle_time/2) duration
 * 3. Repeat for specified number of cycles
 * 
 * Timing Precision:
 * - Uses system millisecond timer for cycle timing
 * - Actual timing accuracy depends on system load
 * - Minimum practical cycle time ~100ms for reliability
 */
case MAV_CMD_DO_REPEAT_RELAY:
    if (handler->do_repeat_relay(packet.param1, packet.param2, packet.param3 * 1000)) {
        result = MAV_RESULT_ACCEPTED;
    }
    break;
```

### Hardware Integration Interface

#### AP_ServoRelayEvents Integration

```cpp
// Retrieve servo/relay events handler subsystem
AP_ServoRelayEvents *handler = AP::servorelayevents();
if (handler == nullptr) {
    // Subsystem not available - likely disabled at compile time
    return MAV_RESULT_UNSUPPORTED;
}

// All commands delegate to AP_ServoRelayEvents for actual hardware control
// This provides consistent behavior and safety checking across all interfaces
```

#### Safety and Validation Features

##### Servo Safety Checks
- **Channel Validation**: Ensures servo channel exists and is available
- **PWM Range Checking**: Prevents values outside safe servo operating range
- **Arming State Integration**: Some servos may be locked during armed state
- **Mechanical Limit Awareness**: Respects configured servo travel limits

##### Relay Safety Features
- **Relay Number Validation**: Ensures relay exists and is properly configured
- **State Validation**: Accepts only valid ON/OFF states
- **Power Supply Monitoring**: Integration with power management systems
- **Isolation Verification**: Ensures proper electrical isolation for safety

##### Sequence Operation Safety
- **Resource Management**: Prevents conflicting sequence operations
- **Timing Validation**: Ensures reasonable cycle times and repeat counts
- **Emergency Stop**: Ability to halt sequences during critical situations
- **Performance Monitoring**: Tracks sequence execution for diagnostics

### Error Handling and Diagnostics

#### Common Failure Modes
- **Hardware Not Available**: Servo/relay subsystem disabled or failed initialization
- **Invalid Channel/Relay**: Requested device number doesn't exist
- **Parameter Out of Range**: PWM values or timing parameters exceed safe limits
- **Resource Conflicts**: Device already in use by another system or sequence
- **Power Limitations**: Insufficient power supply for requested operations

#### Diagnostic Information
- **Command Acknowledgment**: Immediate response indicating command acceptance/rejection
- **Status Monitoring**: Real-time status updates during sequence operations
- **Error Reporting**: Detailed error codes for troubleshooting failures
- **Performance Metrics**: Timing accuracy and execution statistics

---

## Geofence Management

### Overview

The geofence management protocol provides MAVLink interface for configuring and controlling ArduPilot's safety boundary systems. This includes circular, polygonal, and altitude fences that prevent vehicles from operating outside designated safe areas.

### Core Fence Command Handler

```cpp
/**
 * @brief Handle MAV_CMD_DO_FENCE_ENABLE command for geofence control
 * @param[in] packet MAVLink command_int packet with fence enable/disable parameters
 * @return MAV_RESULT Command execution result
 * 
 * @warning Disabling geofences removes critical safety boundaries
 * @warning Only disable fences in controlled environments or during testing
 * @warning Enabling fences may trigger immediate failsafe if vehicle outside boundaries
 * 
 * Command Parameters:
 * - param1: Action type (DISABLE_FENCE=0, ENABLE_FENCE=1, DISABLE_ALT_MIN_FENCE=2)
 * - param2: Fence type bitmask (0=all fences, or specific AC_FENCE_TYPE_* bits)
 * 
 * Supported Fence Types:
 * - Circular boundary fences (horizontal containment)
 * - Polygonal boundary fences (complex shaped boundaries)
 * - Maximum altitude fences (ceiling enforcement)
 * - Minimum altitude fences (floor enforcement)
 */
MAV_RESULT handle_command_do_fence_enable(const mavlink_command_int_t &packet);
```

### Fence Control Operations

#### Fence Enable/Disable Logic

```cpp
// Retrieve global fence singleton instance
AC_Fence *fence = AP::fence();
if (fence == nullptr) {
    return MAV_RESULT_UNSUPPORTED;  // Fence subsystem not available
}

// Default to all fence types if no specific bitmask provided
uint8_t fences = AC_FENCE_ALL_FENCES;
if (uint8_t(packet.param2)) {
    fences = uint8_t(packet.param2);  // Use specific fence type bitmask
}

switch (AC_Fence::MavlinkFenceActions(packet.param1)) {
case AC_Fence::MavlinkFenceActions::DISABLE_FENCE:
    fence->enable(false, fences);
    return MAV_RESULT_ACCEPTED;
    
case AC_Fence::MavlinkFenceActions::ENABLE_FENCE:
    // Validate that requested fence types are configured
    if (!(fence->present() & fences)) {
        return MAV_RESULT_FAILED;  // Cannot enable unconfigured fences
    }
    fence->enable(true, fences);
    return MAV_RESULT_ACCEPTED;
    
case AC_Fence::MavlinkFenceActions::DISABLE_ALT_MIN_FENCE:
    fence->enable(false, AC_FENCE_TYPE_ALT_MIN);
    return MAV_RESULT_ACCEPTED;
}
```

### Polygon Fence Point Management

#### Fence Point Protocol Support

```cpp
/**
 * @brief Handle polygon fence point messages for boundary definition
 * @param[in] msg MAVLink message containing fence point data
 * 
 * Supported Messages:
 * - FENCE_POINT: Upload fence vertex coordinates to vehicle
 * - FENCE_FETCH_POINT: Download fence vertex from vehicle to GCS
 * 
 * @note Implements MAVLink fence point protocol with sequence tracking
 * @warning Points must be validated for geographical validity
 * 
 * Polygon Fence Features:
 * - Complex shaped boundaries beyond simple circular fences
 * - Multiple inclusion/exclusion zones
 * - Real-world geographical constraint matching
 * - Regulatory boundary compliance
 */
void handle_fence_message(const mavlink_message_t &msg);
```

#### Fence Point Upload Process

```cpp
// FENCE_POINT message handling for vertex upload
case MAVLINK_MSG_ID_FENCE_POINT: {
    mavlink_fence_point_t packet;
    mavlink_msg_fence_point_decode(&msg, &packet);
    
    // Validate fence point sequence and coordinates
    if (packet.idx >= fence->max_polygon_points()) {
        // Point index exceeds maximum supported polygon vertices
        fence_send_error(FENCE_ERROR_INVALID_INDEX);
        return;
    }
    
    // Store fence point with geographical validation
    Vector2f point(packet.lat, packet.lng);
    if (!fence->set_polygon_point(packet.idx, point)) {
        // Point coordinates invalid or storage failed
        fence_send_error(FENCE_ERROR_INVALID_COORDINATES);
        return;
    }
    
    // Send acknowledgment for successful point storage
    fence_send_ack(FENCE_ACK_POINT_STORED);
    break;
}
```

#### Fence Point Download Process

```cpp
// FENCE_FETCH_POINT message handling for vertex download
case MAVLINK_MSG_ID_FENCE_FETCH_POINT: {
    mavlink_fence_fetch_point_t packet;
    mavlink_msg_fence_fetch_point_decode(&msg, &packet);
    
    // Validate requested point index
    if (packet.idx >= fence->polygon_point_count()) {
        // Requested point doesn't exist
        fence_send_error(FENCE_ERROR_POINT_NOT_FOUND);
        return;
    }
    
    // Retrieve and transmit fence point coordinates
    Vector2f point;
    if (fence->get_polygon_point(packet.idx, point)) {
        mavlink_msg_fence_point_send(
            chan,
            packet.target_system,
            packet.target_component,
            packet.idx,
            fence->polygon_point_count(),
            point.x,  // Latitude
            point.y   // Longitude
        );
    }
    break;
}
```

### Fence Status Reporting

#### Real-time Fence Status

```cpp
/**
 * @brief Broadcast fence status information to ground control stations
 * 
 * Status Information:
 * - Current fence enable state for each fence type
 * - Breach status and breach count since boot
 * - Distance to fence boundaries
 * - Active fence mitigation actions
 * 
 * Integration Points:
 * - Autonomous navigation system integration
 * - Failsafe action triggering (RTL, Land, etc.)
 * - Ground control station alerts and warnings
 * - Flight data logging for post-flight analysis
 */
void send_fence_status();

// Fence status message content
struct fence_status {
    uint8_t breach_status;      // Current breach state bitmask
    uint16_t breach_count;      // Total breaches since boot
    uint32_t breach_time;       // Time of last breach
    uint8_t breach_type;        // Type of fence that was breached
    float breach_distance;      // Distance from breach point to fence
};
```

### Safety Integration

#### Failsafe Integration

```cpp
/**
 * Fence Breach Response Chain:
 * 1. Breach Detection: Continuous monitoring of vehicle position vs boundaries
 * 2. Mitigation Activation: Automatic engagement of avoidance systems
 * 3. Failsafe Escalation: Progressive response based on breach severity
 * 4. Emergency Actions: RTL, Land, or emergency stop as last resort
 */

// Fence breach mitigation through AC_Avoid integration
if (fence_breach_detected) {
    // Trigger velocity limiting and steering corrections
    AC_Avoid *avoid = AP::ac_avoid();
    if (avoid != nullptr) {
        avoid->adjust_velocity_for_fence_breach(velocity_correction);
    }
    
    // Escalate to failsafe if mitigation insufficient
    if (breach_time_exceeded || multiple_breaches) {
        AP::vehicle()->set_mode(Mode::Number::RTL, ModeReason::FENCE_BREACH);
    }
}
```

#### Fence Configuration Validation

```cpp
/**
 * @brief Validate fence configuration before enabling
 * @return true if fence configuration is valid and safe
 * 
 * Validation Checks:
 * - Minimum fence size requirements (prevents too-small fences)
 * - Polygon self-intersection detection
 * - Altitude fence consistency (min < max)
 * - Geographic coordinate validity
 * - Vehicle position relative to fence boundaries
 */
bool validate_fence_configuration() {
    // Check circular fence parameters
    if (fence_radius < FENCE_MIN_RADIUS_M) {
        return false;  // Fence too small for safe operation
    }
    
    // Validate polygon fence geometry
    if (!polygon_is_valid() || polygon_self_intersects()) {
        return false;  // Invalid polygon geometry
    }
    
    // Check altitude fence consistency
    if (fence_alt_min >= fence_alt_max) {
        return false;  // Inverted altitude limits
    }
    
    // Verify vehicle position compatibility
    if (vehicle_currently_outside_fence()) {
        return false;  // Would trigger immediate breach
    }
    
    return true;  // Configuration valid
}
```

---

## Rally Point Management

### Overview

The rally point management protocol provides MAVLink interface for configuring alternative landing sites and emergency return locations. Rally points serve as backup destinations when the home location is unsuitable or unreachable during emergency operations.

### Core Rally Point Commands

```cpp
/**
 * @brief Handle rally point management commands via MAVLink
 * @param[in] packet MAVLink command_int containing rally point operation
 * @return MAV_RESULT Command execution status
 * 
 * @note Rally points provide alternative RTL destinations when home unreachable
 * @warning Invalid rally points can cause emergency landing failures
 * 
 * Supported Operations:
 * - Upload new rally point locations with altitude and safety radius
 * - Download existing rally point configurations
 * - Clear all rally points for mission replanning
 * - Validate rally point accessibility and safety
 */
MAV_RESULT handle_rally_point_message(const mavlink_command_int_t &packet);
```

### Rally Point Upload Protocol

#### Rally Point Data Structure

```cpp
/**
 * Rally Point Storage Format:
 * - Location: Latitude/longitude in decimal degrees (int32_t, 1e7 scaling)
 * - Altitude: Rally point altitude in meters above mean sea level
 * - Break Altitude: Altitude to break from current path for rally approach
 * - Land Direction: Preferred landing direction in centidegrees (0-35999)
 * - Flags: Rally point options (alt_frame, break_alt, land_dir_valid)
 */
struct RallyLocation {
    int32_t lat;           // Latitude in 1e7 degrees
    int32_t lng;           // Longitude in 1e7 degrees
    int16_t alt;           // Altitude in meters (AMSL or AGL based on flags)
    int16_t break_alt;     // Break altitude for approach planning
    uint16_t land_dir;     // Landing direction in centidegrees
    uint8_t flags;         // Configuration flags and options
};
```

#### Rally Point Upload Handler

```cpp
// RALLY_POINT message processing for rally point upload
case MAVLINK_MSG_ID_RALLY_POINT: {
    mavlink_rally_point_t packet;
    mavlink_msg_rally_point_decode(&msg, &packet);
    
    // Validate rally point index and total count
    if (packet.idx >= AP_RALLY_MAX_POINTS) {
        send_rally_error(RALLY_ERROR_INVALID_INDEX);
        return;
    }
    
    // Create rally location structure from MAVLink data
    RallyLocation rally_point;
    rally_point.lat = packet.lat;
    rally_point.lng = packet.lng;
    rally_point.alt = packet.alt;
    rally_point.break_alt = packet.break_alt;
    rally_point.land_dir = packet.land_dir;
    rally_point.flags = packet.flags;
    
    // Validate rally point location and parameters
    if (!validate_rally_point(rally_point)) {
        send_rally_error(RALLY_ERROR_INVALID_LOCATION);
        return;
    }
    
    // Store rally point with persistent EEPROM backup
    AP::rally()->set_rally_point(packet.idx, rally_point);
    send_rally_ack(RALLY_ACK_POINT_STORED);
    break;
}
```

### Rally Point Download Protocol

#### Rally Point Fetch Handler

```cpp
// RALLY_FETCH_POINT message processing for rally point download
case MAVLINK_MSG_ID_RALLY_FETCH_POINT: {
    mavlink_rally_fetch_point_t packet;
    mavlink_msg_rally_fetch_point_decode(&msg, &packet);
    
    // Validate requested rally point index
    if (packet.idx >= AP::rally()->get_rally_total()) {
        send_rally_error(RALLY_ERROR_POINT_NOT_FOUND);
        return;
    }
    
    // Retrieve rally point from persistent storage
    RallyLocation rally_point;
    if (!AP::rally()->get_rally_point(packet.idx, rally_point)) {
        send_rally_error(RALLY_ERROR_STORAGE_FAILURE);
        return;
    }
    
    // Transmit rally point data to ground control station
    mavlink_msg_rally_point_send(
        chan,
        packet.target_system,
        packet.target_component,
        packet.idx,
        AP::rally()->get_rally_total(),
        rally_point.lat,
        rally_point.lng,
        rally_point.alt,
        rally_point.break_alt,
        rally_point.land_dir,
        rally_point.flags
    );
    break;
}
```

### Rally Point Validation

#### Location and Safety Validation

```cpp
/**
 * @brief Validate rally point location and safety parameters
 * @param[in] rally_point Rally point structure to validate
 * @return true if rally point is valid and safe
 * 
 * @warning Invalid rally points can cause mission failures during emergencies
 * 
 * Validation Criteria:
 * - Geographic coordinates within valid Earth bounds
 * - Altitude within vehicle operational limits
 * - Landing direction within valid compass range
 * - Break altitude logical relative to rally altitude
 * - Location accessibility from current operational area
 */
bool validate_rally_point(const RallyLocation &rally_point) {
    // Validate latitude bounds (-90 to +90 degrees)
    if (rally_point.lat < -900000000 || rally_point.lat > 900000000) {
        return false;  // Invalid latitude
    }
    
    // Validate longitude bounds (-180 to +180 degrees)
    if (rally_point.lng < -1800000000 || rally_point.lng > 1800000000) {
        return false;  // Invalid longitude
    }
    
    // Check altitude limits based on vehicle type and capabilities
    if (rally_point.alt < RALLY_MIN_ALT_M || rally_point.alt > RALLY_MAX_ALT_M) {
        return false;  // Altitude outside operational envelope
    }
    
    // Validate landing direction if specified
    if ((rally_point.flags & RALLY_FLAG_LAND_DIR_VALID) && 
        rally_point.land_dir >= 36000) {
        return false;  // Invalid compass direction
    }
    
    // Check break altitude logical consistency
    if (rally_point.break_alt >= rally_point.alt) {
        return false;  // Break altitude must be below rally altitude
    }
    
    // Verify location is not in restricted airspace or hazardous area
    if (location_in_restricted_zone(rally_point.lat, rally_point.lng)) {
        return false;  // Rally point in restricted area
    }
    
    return true;  // Rally point passes all validation checks
}
```

### Rally Point Selection Logic

#### Emergency Rally Selection

```cpp
/**
 * @brief Select best rally point for current emergency situation
 * @return RallyLocation structure of selected rally point
 * 
 * Selection Criteria (in priority order):
 * 1. Distance from current location (closest preferred)
 * 2. Wind conditions and landing direction alignment
 * 3. Terrain suitability and approach clearance
 * 4. Battery/fuel remaining for reach distance
 * 5. Weather conditions at rally location
 */
RallyLocation select_best_rally_point() {
    uint8_t rally_count = AP::rally()->get_rally_total();
    RallyLocation best_rally;
    float best_score = 0;
    
    Location current_loc;
    AP::ahrs().get_position(current_loc);
    
    for (uint8_t i = 0; i < rally_count; i++) {
        RallyLocation rally_point;
        if (!AP::rally()->get_rally_point(i, rally_point)) {
            continue;  // Skip inaccessible rally points
        }
        
        // Calculate distance from current location
        Location rally_loc;
        rally_loc.lat = rally_point.lat;
        rally_loc.lng = rally_point.lng;
        rally_loc.alt = rally_point.alt;
        
        float distance = current_loc.get_distance(rally_loc);
        
        // Score rally point based on multiple factors
        float score = calculate_rally_score(rally_point, distance);
        
        if (score > best_score) {
            best_score = score;
            best_rally = rally_point;
        }
    }
    
    return best_rally;
}
```

### Rally Point Integration

#### Flight Mode Integration

```cpp
/**
 * Rally Point RTL Integration:
 * - Standard RTL uses home location as default
 * - Rally-enabled RTL selects closest suitable rally point
 * - Automatic fallback to home if no rally points accessible
 * - Mission integration for planned rally point approaches
 */

// Rally-enabled Return to Launch mode
if (rally_enabled && AP::rally()->get_rally_total() > 0) {
    RallyLocation target_rally = select_best_rally_point();
    if (target_rally.lat != 0 && target_rally.lng != 0) {
        // Navigate to selected rally point
        set_guided_destination(target_rally);
        
        // Configure approach parameters
        set_guided_altitude(target_rally.break_alt);
        if (target_rally.flags & RALLY_FLAG_LAND_DIR_VALID) {
            set_landing_direction(target_rally.land_dir);
        }
    } else {
        // Fallback to standard home-based RTL
        set_guided_destination(AP::ahrs().get_home());
    }
}
```

#### Mission Planning Integration

```cpp
/**
 * Rally Point Mission Integration:
 * - Rally points available as waypoint destinations
 * - Automatic rally point insertion for emergency planning
 * - Mission validation against rally point accessibility
 * - Dynamic rally point selection during mission execution
 */

// Mission command integration
case MAV_CMD_NAV_RALLY_POINT: {
    // Navigate to specified rally point
    uint8_t rally_index = packet.param1;
    RallyLocation rally_point;
    
    if (AP::rally()->get_rally_point(rally_index, rally_point)) {
        Location rally_loc;
        rally_loc.lat = rally_point.lat;
        rally_loc.lng = rally_point.lng;
        rally_loc.alt = rally_point.alt;
        
        set_guided_destination(rally_loc);
        mission_command_complete();
    } else {
        mission_command_failed();
    }
    break;
}
```

---

## Message Signing and Authentication

### Overview

The message signing system implements MAVLink 2.0 cryptographic authentication using HMAC-SHA256 signatures with persistent key management and anti-replay protection. This provides message integrity verification and authentication for safety-critical communications.

### Core Signing Infrastructure

#### Signing Key Management

```cpp
/**
 * @brief Persistent signing key storage structure with integrity validation
 * 
 * @warning Contains CRYPTOGRAPHIC KEY MATERIAL - protect from unauthorized access
 * @warning Memory dumps or debug output must never expose secret_key contents
 * 
 * Security Properties:
 * - Magic number provides structure integrity validation
 * - Timestamp prevents replay attacks through monotonic advancement
 * - Secret key enables HMAC-SHA256 message authentication
 * 
 * Storage Layout (40 bytes total):
 * - magic (4 bytes): Structure version and integrity check
 * - timestamp (8 bytes): Last timestamp in 10μs units since 2015-01-01
 * - secret_key (32 bytes): HMAC-SHA256 secret key (256 bits)
 */
struct SigningKey {
    uint32_t magic;         ///< SIGNING_KEY_MAGIC validation constant
    uint64_t timestamp;     ///< Anti-replay timestamp (10μs units from 2015)
    uint8_t secret_key[32]; ///< 256-bit HMAC-SHA256 secret key material
};
```

#### Key Storage Operations

```cpp
/**
 * @brief Atomically save signing key structure to persistent storage
 * @param[in] key Complete signing key structure to persist
 * @return true if write operation successful, false if failed
 * 
 * @warning CRITICAL SECURITY FUNCTION - Failure creates replay vulnerability
 * @warning Calling code MUST check return value and handle failures
 * 
 * Security Implications:
 * - Successful saves update anti-replay protection baseline
 * - Failed saves leave system vulnerable to timestamp rollback attacks
 * - Write failures may indicate storage corruption or hardware failure
 */
bool signing_key_save(const struct SigningKey &key);

/**
 * @brief Load and validate signing key from persistent storage
 * @param[out] key Structure to populate with loaded signing key data
 * @return true if key loaded and validated successfully
 * 
 * @warning SECURITY-CRITICAL VALIDATION - Primary defense against corruption
 * @warning Failed validation MUST result in signing system deactivation
 * 
 * Validation Sequence:
 * 1. Storage capacity verification
 * 2. Atomic block read operation
 * 3. Magic number integrity check
 * 4. Structure consistency validation
 */
bool signing_key_load(struct SigningKey &key);
```

#### Persistent Storage Interface

```cpp
/**
 * @brief Persistent storage accessor for MAVLink signing key data
 * @details FRAM/EEPROM storage partition with power-cycle persistence
 * 
 * @warning Storage corruption or loss results in complete signing failure
 * @warning Backup keys should be maintained in secure external storage
 */
static StorageAccess _signing_storage(StorageManager::StorageKeys);

/**
 * @brief Magic number for signing key structure versioning
 * @details Validates integrity and detects corrupted/uninitialized storage
 * 
 * @note Value selected for low probability of random occurrence
 */
#define SIGNING_KEY_MAGIC 0x3852fcd1
```

### Message Authentication Operations

#### Signature Generation

```cpp
/**
 * @brief Generate HMAC-SHA256 signature for outgoing MAVLink message
 * @param[in] msg MAVLink message structure to sign
 * @param[in] secret_key 256-bit HMAC secret key
 * @param[out] signature 48-bit truncated HMAC signature
 * 
 * Cryptographic Process:
 * 1. Construct signing buffer with message payload and metadata
 * 2. Append current timestamp in 10μs units since 2015-01-01
 * 3. Calculate HMAC-SHA256 over complete signing buffer
 * 4. Truncate to 48 bits (6 bytes) for MAVLink signature field
 * 
 * Security Features:
 * - Timestamp inclusion prevents replay attacks
 * - Full message integrity including headers and payload
 * - Cryptographically strong HMAC-SHA256 algorithm
 */
void sign_outgoing_message(mavlink_message_t *msg, const uint8_t secret_key[32]);

/**
 * @brief Verify HMAC-SHA256 signature on incoming MAVLink message
 * @param[in] msg Received MAVLink message with signature
 * @param[in] secret_key 256-bit HMAC secret key for verification
 * @return true if signature valid, false if verification failed
 * 
 * @warning SECURITY CRITICAL - Invalid signatures must be rejected
 * @warning Timestamp validation prevents replay attacks
 * 
 * Verification Process:
 * 1. Extract signature and timestamp from message
 * 2. Reconstruct signing buffer identical to sender
 * 3. Calculate expected HMAC-SHA256 signature
 * 4. Compare calculated vs received signature (constant-time)
 * 5. Validate timestamp against anti-replay window
 */
bool verify_incoming_signature(const mavlink_message_t *msg, const uint8_t secret_key[32]);
```

#### Anti-Replay Protection

```cpp
/**
 * @brief Global anti-replay tracking for all MAVLink channels
 * @details Maintains per-system timestamp tracking to detect replayed messages
 * 
 * @note Shared across all GCS_MAVLINK instances for system-wide protection
 */
static mavlink_signing_streams_t signing_streams;

/**
 * @brief Update anti-replay timestamp tracking for remote system
 * @param[in] sysid Remote system ID that sent the message
 * @param[in] timestamp Message timestamp to validate and record
 * @return true if timestamp valid, false if replay detected
 * 
 * Anti-Replay Logic:
 * - Maintains highest seen timestamp per remote system
 * - Rejects messages with timestamps from the past
 * - 60-second minimum advancement window on startup
 * - Prevents replay attacks across multiple communication links
 */
bool update_replay_timestamp(uint8_t sysid, uint64_t timestamp);

/**
 * @brief Periodic timestamp persistence for anti-replay protection
 * @details Saves current timestamp to persistent storage periodically
 * 
 * Update Strategy:
 * - Normal saves: Every 30 seconds during operation
 * - Forced saves: When GPS provides accurate time synchronization
 * - Boot recovery: 60-second timestamp advancement on startup
 * 
 * @note Measured in milliseconds from system boot (AP_HAL::millis())
 */
void save_signing_timestamp(void);
```

### Channel-Specific Signing

#### Per-Channel Configuration

```cpp
/**
 * @brief Initialize MAVLink signing for specific communication channel
 * @param[in] secret_key 256-bit HMAC-SHA256 secret key
 * @param[in] timestamp Initial timestamp for anti-replay protection
 * @param[in] flags Signing options and configuration flags
 * 
 * Channel Configuration:
 * - Independent signing per MAVLink channel
 * - Channel 0 (USB) considered physically secure
 * - Selective unsigned message acceptance per channel
 * - Automatic key rotation and synchronization support
 */
void setup_signing(const uint8_t secret_key[32], uint64_t timestamp, uint8_t flags);

/**
 * @brief Configure unsigned message acceptance policy
 * @param[in] accept_unsigned True to accept some unsigned messages
 * 
 * Security Policy:
 * - Signed messages always accepted when signing active
 * - Unsigned messages limited to non-critical telemetry
 * - Critical commands (param set, mission upload) require signatures
 * - USB connections may bypass signing requirements
 */
void set_accept_unsigned_messages(bool accept_unsigned);
```

#### Message Processing Pipeline

```cpp
/**
 * @brief Process incoming message through signing validation
 * @param[in] msg Received MAVLink message to validate
 * @return true if message passes validation, false if rejected
 * 
 * Validation Pipeline:
 * 1. Check if message has signature extension
 * 2. Verify signature using stored secret key
 * 3. Validate timestamp against anti-replay tracking
 * 4. Update replay protection state on success
 * 5. Apply unsigned message acceptance policy
 * 
 * Security Controls:
 * - Cryptographic signature verification (HMAC-SHA256)
 * - Timestamp-based replay attack prevention
 * - Per-channel unsigned message policies
 * - Comprehensive audit logging of security events
 */
bool validate_incoming_message(const mavlink_message_t *msg);

/**
 * @brief Apply signing to outgoing message if enabled
 * @param[in,out] msg MAVLink message to sign before transmission
 * 
 * Signing Process:
 * 1. Check if signing enabled for current channel
 * 2. Generate current timestamp in 10μs units
 * 3. Calculate HMAC-SHA256 signature over message + timestamp
 * 4. Append signature extension to message
 * 5. Update message CRC to include signature
 */
void apply_message_signing(mavlink_message_t *msg);
```

### Security Configuration

#### Trust Model and Policies

```cpp
/**
 * Security Trust Model:
 * - USB connections (channel 0) considered physically secure
 * - Signed messages provide cryptographic proof of authenticity
 * - Unsigned messages limited to non-critical telemetry data
 * - Timestamp validation prevents replay attacks
 * 
 * Message Categories:
 * - Critical Commands: Always require signatures (PARAM_SET, MISSION_ITEM)
 * - Control Commands: Require signatures unless USB connection
 * - Telemetry Data: May be transmitted unsigned for efficiency
 * - Status Messages: Generally unsigned for compatibility
 */

// Critical message types requiring signatures
static const uint16_t SIGNED_MESSAGE_TYPES[] = {
    MAVLINK_MSG_ID_PARAM_SET,
    MAVLINK_MSG_ID_MISSION_ITEM,
    MAVLINK_MSG_ID_MISSION_ITEM_INT,
    MAVLINK_MSG_ID_COMMAND_LONG,
    MAVLINK_MSG_ID_COMMAND_INT,
    MAVLINK_MSG_ID_SET_MODE,
    MAVLINK_MSG_ID_ARM_DISARM,
    // Additional critical message types...
};
```

#### Key Management Security

```cpp
/**
 * Key Security Requirements:
 * - 256-bit cryptographic secret keys (32 bytes entropy)
 * - Secure key generation using hardware random number generator
 * - Key storage in tamper-resistant FRAM/EEPROM with integrity protection
 * - Key rotation capability for long-term deployments
 * - Secure key distribution mechanisms (out-of-band)
 * 
 * @warning CRITICAL: Compromised keys allow complete command injection
 * @warning Keys must be generated with cryptographically secure randomness
 * @warning Key material must never appear in debug output or logs
 */

/**
 * @brief Secure key generation for new signing setup
 * @param[out] secret_key Buffer to receive 256-bit generated key
 * @return true if key generation successful
 * 
 * @warning Use only for initial key generation - never for key recovery
 */
bool generate_signing_key(uint8_t secret_key[32]);

/**
 * @brief Validate key entropy and security properties
 * @param[in] secret_key 256-bit key to validate
 * @return true if key passes security validation
 * 
 * Validation Checks:
 * - Non-zero key (prevents uninitialized key usage)
 * - Sufficient entropy (prevents weak key detection)
 * - Not matching known test/default keys
 */
bool validate_signing_key(const uint8_t secret_key[32]);
```

---

## Error Handling and Status Codes

### Common Error Response Patterns

All protocol handlers implement consistent error reporting mechanisms:

#### MAVLink Command Results
- `MAV_RESULT_ACCEPTED`: Command executed successfully
- `MAV_RESULT_FAILED`: Command execution failed due to invalid parameters or system error
- `MAV_RESULT_UNSUPPORTED`: Command not supported or subsystem unavailable
- `MAV_RESULT_TEMPORARILY_REJECTED`: Command rejected due to current system state
- `MAV_RESULT_DENIED`: Command rejected due to security or safety constraints

#### Protocol-Specific Error Codes

**Parameter System Errors:**
- Invalid parameter name or type
- Parameter access denied (arming state restrictions)
- Parameter value out of valid range
- Storage system failure

**FTP Protocol Errors:**
- File not found (`FTP_ERROR::FileNotFound`)
- File already exists (`FTP_ERROR::FileExists`)
- Invalid session ID (`FTP_ERROR::InvalidSession`)
- Storage full or write permission denied
- Directory traversal security violation

**Device Operation Errors:**
- Invalid bus type (1) - Unsupported I2C/SPI bus specification
- Device not found (2) - Hardware device unavailable or misconfigured
- Semaphore timeout (3) - Device busy or unresponsive within 10ms limit
- Transfer failure (4) - Communication protocol error or device malfunction
- Invalid count (5) - Data size exceeds message payload limits

**Serial Control Errors:**
- Device unavailable - Target serial port not configured
- Access denied - Port in use by another system
- Invalid device type - Unsupported serial device specification
- Stream validation failure - Critical system configuration error

### Safety and Security Considerations

#### Critical Safety Warnings

⚠️ **Parameter Management**: Parameter changes directly affect vehicle behavior and flight safety. Invalid parameters can cause instability, crashes, or loss of control.

⚠️ **Device Operations**: Direct hardware access bypasses safety checks and can interfere with flight control systems. Only use during ground testing.

⚠️ **Serial Control**: Provides low-level hardware access that could compromise system security. Enable only in trusted environments.

⚠️ **Servo/Relay Control**: Actuator commands cause immediate physical movement. Ensure proper mechanical constraints and safety margins.

⚠️ **Geofence Management**: Disabling fences removes critical safety boundaries. Enabling fences may trigger immediate failsafe actions.

⚠️ **Message Signing**: Compromised signing keys allow complete vehicle control by unauthorized parties. Protect cryptographic key material.

#### Security Best Practices

1. **Authentication**: Use MAVLink 2.0 message signing for critical operations
2. **Access Control**: Implement arming-state based parameter restrictions
3. **Input Validation**: Validate all parameters and data ranges before execution
4. **Audit Logging**: Log all critical operations for security investigation
5. **Error Handling**: Fail securely - reject invalid requests rather than proceeding with unsafe operations

---

## Performance Characteristics

### Throughput and Latency

| Protocol | Typical Latency | Max Throughput | CPU Overhead |
|----------|-----------------|----------------|--------------|
| Parameter Access | <100ms individual | 30% link bandwidth | <0.1% main loop |
| FTP Operations | 1-10ms per packet | Link bandwidth dependent | Background thread |
| Device Operations | 1-5ms hardware access | Single operation only | <1ms blocking |
| Serial Control | <1ms tunneling | Port-dependent (9600-115200 bps) | Minimal |
| Servo/Relay Control | <50ms response | 50Hz command rate | <0.1% main loop |
| Signing Operations | <1ms signature | All message types | <5% CPU load |

### Memory Usage

| Component | RAM Usage | Flash Usage | Storage Usage |
|-----------|-----------|-------------|---------------|
| Parameter System | ~2KB buffers | ~50KB code | 32KB EEPROM |
| FTP Subsystem | ~3.8KB active | ~30KB code | SD card dependent |
| Device Operations | Stack only | ~10KB code | None |
| Serial Control | Minimal | ~15KB code | None |
| Servo/Relay | Minimal | ~5KB code | None |
| Message Signing | ~1KB state | ~20KB code | 40 bytes EEPROM |

### Scalability Limits

- **Parameters**: Support for 1000+ configurable parameters
- **FTP Sessions**: 5 concurrent requests, 3-second timeout
- **Device Operations**: Single operation at a time, 10ms timeout
- **Serial Ports**: Up to 10 UART interfaces (SERIAL0-9)
- **Servos**: 16 channels typical, hardware dependent
- **Relays**: 4 channels typical, GPIO dependent
- **Rally Points**: Maximum 10 rally points per vehicle

---

## Integration Examples

### Parameter Management Integration

```cpp
// Read specific parameter
mavlink_param_request_read_t read_req = {};
read_req.target_system = vehicle_sysid;
read_req.target_component = vehicle_compid;
strcpy(read_req.param_id, "BATT_CAPACITY");
read_req.param_index = -1;  // Use name-based lookup

// Set parameter with validation
mavlink_param_set_t set_req = {};
set_req.target_system = vehicle_sysid;
set_req.target_component = vehicle_compid;
strcpy(set_req.param_id, "BATT_LOW_VOLT");
set_req.param_value = 10.5f;
set_req.param_type = MAV_PARAM_TYPE_REAL32;
```

### File Transfer Integration

```cpp
// Upload configuration file
mavlink_file_transfer_protocol_t ftp_req = {};
ftp_req.target_network = 0;
ftp_req.target_system = vehicle_sysid;
ftp_req.target_component = vehicle_compid;

// Construct FTP write command
uint8_t *payload = ftp_req.payload;
put_le16_ptr(payload, sequence_number++);
payload[2] = session_id;
payload[3] = FTP_OP::WriteFile;
payload[4] = filename_length;
strcpy((char*)&payload[12], "/config.param");
```

### Device Diagnostic Integration

```cpp
// Read IMU WHO_AM_I register
mavlink_device_op_read_t dev_read = {};
dev_read.request_id = request_counter++;
dev_read.target_system = vehicle_sysid;
dev_read.target_component = vehicle_compid;
dev_read.bustype = DEVICE_OP_BUSTYPE_I2C;
dev_read.bus = 0;
dev_read.address = 0x68;  // MPU6000 I2C address
dev_read.regstart = 0x75;  // WHO_AM_I register
dev_read.count = 1;
```

---

## Conclusion

This API reference provides comprehensive documentation for all MAVLink protocol handlers in the ArduPilot GCS communication subsystem. Each protocol handler implements specific functionality while maintaining consistent patterns for error handling, security validation, and performance optimization.

For additional information, consult the individual source files and the MAVLink protocol specification at [mavlink.io](https://mavlink.io/).

**Document Version**: 1.0  
**Last Updated**: 2024  
**Source Files**: libraries/GCS_MAVLink/*.cpp  
**License**: GNU General Public License v3.0+