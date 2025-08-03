# AP_HAL::UARTDriver API Reference

## Overview

The `AP_HAL::UARTDriver` class provides a comprehensive hardware abstraction interface for UART (Universal Asynchronous Receiver-Transmitter) serial communication in ArduPilot. This interface extends `AP_HAL::BetterStream` to provide robust, thread-safe serial communication capabilities with advanced features including port locking, flow control, statistics tracking, and configurable communication parameters.

The UARTDriver interface is designed to support diverse serial communication requirements ranging from telemetry links and GPS receivers to companion computer interfaces and debugging consoles. All implementations guarantee deterministic, real-time performance suitable for safety-critical autonomous vehicle operations.

## Architecture

```mermaid
classDiagram
    class UARTDriver {
        <<abstract>>
        +begin(baud, rxSpace, txSpace)
        +write(buffer, size)
        +read(buffer, count)
        +lock_port(write_key, read_key)
        +set_options(options)
        +configure_parity(parity)
        +set_flow_control(flow_control)
        -lock_write_key: uint32_t
        -lock_read_key: uint32_t
    }
    
    class BetterStream {
        <<abstract>>
        +write(data)
        +read()
        +available()
    }
    
    UARTDriver --|> BetterStream
    
    note for UARTDriver "Thread-safe interface with\nport locking and statistics"
```

## Core Interface Methods

### Initialization and Lifecycle

#### `void begin(uint32_t baud)`
**Purpose**: Initialize UART communication with specified baud rate using default buffer sizes.

**Parameters**:
- `baud` (uint32_t): Baud rate in bits per second (typical values: 9600, 57600, 115200, 921600)

**Thread Safety**: Safe from any thread context when port is not locked.

**Usage Example**:
```cpp
// Initialize GPS UART at 38400 baud with default buffers
hal.uartA->begin(38400);
```

**Safety Considerations**: 
- ⚠️ **WARNING**: Do not call during high-frequency interrupt contexts
- Automatically fails silently if port is write-locked by another consumer

---

#### `void begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace)`
**Purpose**: Initialize UART with explicit receive and transmit buffer sizes for high-throughput applications.

**Parameters**:
- `baud` (uint32_t): Baud rate in bits per second
- `rxSpace` (uint16_t): Receive buffer size in bytes (0 = platform default, typically 128-1024 bytes)
- `txSpace` (uint16_t): Transmit buffer size in bytes (0 = platform default, typically 128-1024 bytes)

**Implementation Details**: 
- Buffer sizes are recommendations; actual allocation depends on platform constraints
- Larger buffers reduce data loss risk but consume more RAM
- Zero values use platform-optimized defaults

**Usage Example**:
```cpp
// High-bandwidth telemetry link with large buffers
hal.uartC->begin(921600, 2048, 1024);
```

**Performance Considerations**: 
- Large buffers enable burst data handling without overflow
- Buffer sizes affect memory footprint on resource-constrained hardware

---

#### `void begin_locked(uint32_t baud, uint16_t rxSpace, uint16_t txSpace, uint32_t write_key)`
**Purpose**: Initialize UART communication for exclusive use by a consumer holding a valid write lock key.

**Parameters**:
- `baud` (uint32_t): Baud rate in bits per second
- `rxSpace` (uint16_t): Receive buffer size in bytes
- `txSpace` (uint16_t): Transmit buffer size in bytes  
- `write_key` (uint32_t): Valid write lock key obtained from `lock_port()`

**Thread Safety**: Must hold valid write lock key before calling.

**Usage Example**:
```cpp
uint32_t write_key = 0x12345678;
uint32_t read_key = 0x87654321;
if (hal.uartD->lock_port(write_key, read_key)) {
    hal.uartD->begin_locked(115200, 512, 256, write_key);
    // Exclusive access guaranteed until unlock
}
```

**Security Note**: Write keys should be randomly generated to prevent unauthorized access.

---

#### `void end()`
**Purpose**: Shutdown UART communication and release hardware resources.

**Thread Safety**: Safe when port is not locked.

**Implementation Details**:
- Flushes pending transmit data before shutdown
- Releases receive and transmit buffers
- Fails silently on locked ports

**Usage Example**:
```cpp
// Clean shutdown before hardware reconfiguration
hal.uartB->end();
```

## Data Transfer Operations

### Write Operations

#### `size_t write(uint8_t c)`
**Purpose**: Transmit a single byte over UART.

**Parameters**:
- `c` (uint8_t): Byte value to transmit (0x00-0xFF)

**Returns**: Number of bytes written (0 or 1)

**Thread Safety**: Safe from any thread when port unlocked.

**Performance**: Optimized for single-byte transmission with minimal overhead.

---

#### `size_t write(const uint8_t *buffer, size_t size)`
**Purpose**: Transmit multiple bytes from buffer with non-blocking semantics.

**Parameters**:
- `buffer` (const uint8_t*): Pointer to data buffer (must remain valid during call)
- `size` (size_t): Number of bytes to transmit

**Returns**: Number of bytes successfully queued for transmission (may be less than requested)

**Thread Safety**: Safe from any thread when port unlocked.

**Implementation Details**:
- Non-blocking operation - returns immediately
- Partial writes possible when transmit buffer is nearly full
- Data copied to internal buffer for asynchronous transmission

**Usage Example**:
```cpp
uint8_t telemetry_data[] = {0x55, 0xAA, 0x12, 0x34};
size_t sent = hal.uartC->write(telemetry_data, sizeof(telemetry_data));
if (sent < sizeof(telemetry_data)) {
    // Handle partial write - queue remaining data later
}
```

**Performance Considerations**:
- Large writes may require multiple calls to transmit completely
- Monitor return value to detect buffer overflow conditions

---

#### `size_t write(const char *str)`
**Purpose**: Transmit null-terminated string over UART.

**Parameters**:
- `str` (const char*): Null-terminated C string to transmit

**Returns**: Number of bytes transmitted (excluding null terminator)

**Usage Example**:
```cpp
hal.console->write("GPS Fix Acquired\n");
```

**Safety Note**: Ensure string is properly null-terminated to prevent buffer overruns.

---

#### `size_t write_locked(const uint8_t *buffer, size_t size, uint32_t key)`
**Purpose**: Transmit data to locked port using valid access key.

**Parameters**:
- `buffer` (const uint8_t*): Data buffer to transmit
- `size` (size_t): Number of bytes to write
- `key` (uint32_t): Valid write key from `lock_port()`

**Returns**: Number of bytes written (0 if key invalid)

**Thread Safety**: Requires valid write lock key for access.

**Security**: Invalid keys result in complete data discard without error indication.

### Read Operations

#### `int16_t read(void)`
**Purpose**: Read single byte from UART receive buffer.

**Returns**: 
- `0-255`: Valid byte value received
- `-1`: No data available

**Thread Safety**: Safe from any thread when port unlocked.

**Performance**: Minimal overhead for single-byte reads.

---

#### `bool read(uint8_t &b)`
**Purpose**: Read single byte with boolean success indication.

**Parameters**:
- `b` (uint8_t&): Reference to store received byte

**Returns**: 
- `true`: Byte successfully read and stored in `b`
- `false`: No data available

**Usage Example**:
```cpp
uint8_t received_byte;
if (hal.uartA->read(received_byte)) {
    // Process received_byte
    handle_gps_data(received_byte);
}
```

---

#### `ssize_t read(uint8_t *buffer, uint16_t count)`
**Purpose**: Read multiple bytes from receive buffer into user buffer.

**Parameters**:
- `buffer` (uint8_t*): Destination buffer for received data
- `count` (uint16_t): Maximum number of bytes to read

**Returns**: Number of bytes actually read (may be less than requested)

**Thread Safety**: Safe from any thread when port unlocked.

**Implementation Details**:
- Non-blocking operation returns immediately with available data
- Returns 0 if no data available
- Buffer must be allocated by caller

**Usage Example**:
```cpp
uint8_t rx_buffer[256];
ssize_t bytes_read = hal.uartB->read(rx_buffer, sizeof(rx_buffer));
if (bytes_read > 0) {
    process_received_data(rx_buffer, bytes_read);
}
```

---

#### `ssize_t read_locked(uint8_t *buf, size_t count, uint32_t key)`
**Purpose**: Read from locked port using valid access key.

**Parameters**:
- `buf` (uint8_t*): Destination buffer
- `count` (size_t): Maximum bytes to read
- `key` (uint32_t): Valid read key from `lock_port()`

**Returns**: Number of bytes read (0 if key invalid)

**Thread Safety**: Requires valid read lock key for access.

## Port Locking and Thread Safety

### Port Locking Mechanism

The UARTDriver implements a sophisticated port locking system that enables exclusive access control for critical communication links. This mechanism prevents data corruption and ensures deterministic behavior in multi-threaded environments.

#### `bool lock_port(uint32_t write_key, uint32_t read_key)`
**Purpose**: Acquire exclusive access to UART port with separate read/write keys.

**Parameters**:
- `write_key` (uint32_t): Unique key for write operations (0 = unlock write access)
- `read_key` (uint32_t): Unique key for read operations (0 = unlock read access)

**Returns**: 
- `true`: Lock acquired successfully
- `false`: Port already locked by different keys

**Thread Safety**: Atomic operation safe from any thread context.

**Implementation Details**:
- Independent read/write locking enables asymmetric access control
- Key value 0 releases the corresponding lock
- Existing lock holders can reacquire with same keys
- Different components can hold read vs write locks simultaneously

**Usage Example**:
```cpp
// Exclusive access for firmware update protocol
uint32_t update_write_key = 0xDEADBEEF;
uint32_t update_read_key = 0xCAFEBABE;

if (hal.uartD->lock_port(update_write_key, update_read_key)) {
    // Port locked - can safely perform firmware update
    hal.uartD->begin_locked(115200, 1024, 1024, update_write_key);
    
    // ... perform update operations ...
    
    // Release locks when done
    hal.uartD->lock_port(0, 0);
} else {
    // Port unavailable - handle error
    gcs().send_text(MAV_SEVERITY_WARNING, "UART locked by another process");
}
```

**Security Considerations**:
- Use cryptographically random keys to prevent unauthorized access
- Keys should be stored securely and not logged or transmitted
- Consider key rotation for long-lived locks

---

#### `bool is_write_locked(void)`
**Purpose**: Check if port is currently write-locked.

**Returns**: 
- `true`: Port has active write lock
- `false`: Port available for normal write operations

**Usage Example**:
```cpp
if (!hal.uartC->is_write_locked()) {
    // Safe to write telemetry data
    hal.uartC->write(telemetry_packet, packet_size);
}
```

### Thread Safety Guarantees

The UARTDriver interface provides the following thread safety guarantees:

1. **Atomic Lock Operations**: Port locking is atomic and prevents race conditions
2. **Lock Validation**: All locked operations validate keys before proceeding
3. **Silent Failure**: Invalid operations fail silently without blocking
4. **Lock Independence**: Read and write locks operate independently

## Buffer Management and Flow Control

#### `uint32_t available()`
**Purpose**: Query number of bytes available in receive buffer.

**Returns**: Number of bytes ready for reading

**Thread Safety**: Safe from any thread when port unlocked.

**Usage Example**:
```cpp
// Process all available GPS data
while (hal.uartA->available() > 0) {
    uint8_t gps_byte;
    if (hal.uartA->read(gps_byte)) {
        gps_parser.parse(gps_byte);
    }
}
```

---

#### `uint32_t available_locked(uint32_t key)`
**Purpose**: Query available bytes on locked port with valid key.

**Parameters**:
- `key` (uint32_t): Valid read key

**Returns**: Number of bytes available (0 if key invalid)

---

#### `void flush()`
**Purpose**: Block until all pending transmit data has been sent.

**Thread Safety**: Safe when port unlocked.

**Implementation Details**:
- Blocks calling thread until hardware transmit FIFO is empty
- May timeout on flow-controlled links if receiver is not ready
- Essential before changing baud rates or shutting down

**Usage Example**:
```cpp
// Ensure command is sent before changing modes
hal.uartB->write("AT+MODE=1\r\n");
hal.uartB->flush();  // Wait for transmission completion
```

**Performance Warning**: Can block for extended periods on slow links or flow control conditions.

---

#### `bool discard_input()`
**Purpose**: Clear receive buffer and discard all pending input data.

**Returns**: 
- `true`: Buffer cleared successfully
- `false`: Operation failed (port locked)

**Thread Safety**: Safe when port unlocked.

**Usage Example**:
```cpp
// Clear stale GPS data after long delay
hal.uartA->discard_input();
```

## Serial Communication Configuration

### Option Flags

The UARTDriver supports extensive configuration through option flags defined in the `Option` enumeration:

```cpp
enum Option {
    OPTION_RXINV              = (1U<<0),   // Invert RX line polarity
    OPTION_TXINV              = (1U<<1),   // Invert TX line polarity
    OPTION_HDPLEX             = (1U<<2),   // Half-duplex (one-wire) mode
    OPTION_SWAP               = (1U<<3),   // Swap RX and TX pins
    OPTION_PULLDOWN_RX        = (1U<<4),   // Apply pulldown to RX pin
    OPTION_PULLUP_RX          = (1U<<5),   // Apply pullup to RX pin
    OPTION_PULLDOWN_TX        = (1U<<6),   // Apply pulldown to TX pin
    OPTION_PULLUP_TX          = (1U<<7),   // Apply pullup to TX pin
    OPTION_NODMA_RX           = (1U<<8),   // Disable DMA for RX
    OPTION_NODMA_TX           = (1U<<9),   // Disable DMA for TX
    OPTION_NOFIFO             = (1U<<11),  // Disable hardware FIFO
};
```

#### `bool set_options(uint16_t options)`
**Purpose**: Configure UART hardware options using bitwise OR of Option flags.

**Parameters**:
- `options` (uint16_t): Combination of Option flags

**Returns**: 
- `true`: All options successfully applied
- `false`: Some options not supported by hardware

**Usage Examples**:
```cpp
// Configure for RS485 half-duplex operation
uint16_t rs485_options = UARTDriver::OPTION_HDPLEX | 
                        UARTDriver::OPTION_PULLUP_TX;
hal.uartD->set_options(rs485_options);

// High-reliability GPS connection with pull-up
hal.uartA->set_options(UARTDriver::OPTION_PULLUP_RX);
```

**Hardware Limitations**: Not all options supported on every platform - check return value.

---

#### `uint16_t get_options(void)`
**Purpose**: Retrieve currently active option flags.

**Returns**: Bitwise OR of currently active Option flags

---

#### `bool option_is_set(Option option)`
**Purpose**: Test if specific option flag is currently active.

**Parameters**:
- `option` (Option): Specific option flag to test

**Returns**: 
- `true`: Option is currently active
- `false`: Option is not set

**Usage Example**:
```cpp
if (hal.uartC->option_is_set(UARTDriver::OPTION_HDPLEX)) {
    // Handle half-duplex communication protocol
    configure_rs485_timing();
}
```

### Flow Control Configuration

#### `void set_flow_control(enum flow_control flow_control_setting)`
**Purpose**: Configure hardware flow control behavior.

**Parameters**:
- `flow_control_setting` (flow_control): Flow control mode

**Flow Control Modes**:
```cpp
enum flow_control {
    FLOW_CONTROL_DISABLE = 0,   // No flow control
    FLOW_CONTROL_ENABLE = 1,    // RTS/CTS flow control
    FLOW_CONTROL_AUTO = 2,      // Automatic detection
    FLOW_CONTROL_RTS_DE = 3,    // RTS as driver enable (RS485)
};
```

**Usage Examples**:
```cpp
// Enable flow control for high-speed telemetry
hal.uartC->set_flow_control(UARTDriver::FLOW_CONTROL_ENABLE);

// Configure RTS as driver enable for RS485
hal.uartD->set_flow_control(UARTDriver::FLOW_CONTROL_RTS_DE);
```

---

#### `enum flow_control get_flow_control(void)`
**Purpose**: Query current flow control configuration.

**Returns**: Currently active flow control mode

---

#### `bool flow_control_enabled()`
**Purpose**: Test if any form of flow control is currently active.

**Returns**: 
- `true`: Flow control active (ENABLE or AUTO modes)
- `false`: Flow control disabled

### Parity and Framing Configuration

#### `void configure_parity(uint8_t v)`
**Purpose**: Set parity mode for error detection.

**Parameters**:
- `v` (uint8_t): Parity configuration (platform-specific values)

**Common Values**:
- `0`: No parity (most common)
- `1`: Odd parity  
- `2`: Even parity

**Usage Example**:
```cpp
// Configure even parity for industrial protocol
hal.uartB->configure_parity(2);
```

---

#### `uint8_t get_parity(void)`
**Purpose**: Retrieve current parity configuration.

**Returns**: Current parity setting

---

#### `void set_stop_bits(int n)`
**Purpose**: Configure number of stop bits for framing.

**Parameters**:
- `n` (int): Number of stop bits (typically 1 or 2)

**Usage Example**:
```cpp
// Use 2 stop bits for noisy environments
hal.uartA->set_stop_bits(2);
```

## Performance and Timing

### Timing Constraints and Performance

#### `uint64_t receive_time_constraint_us(uint16_t nbytes)`
**Purpose**: Estimate timestamp when specified number of bytes started arriving.

**Parameters**:
- `nbytes` (uint16_t): Number of bytes in received packet

**Returns**: Microsecond timestamp (constraint, not exact time)

**Implementation Details**:
- Accounts for baud rate and transmission time
- Provides upper bound on arrival time
- Less accurate for variable-latency transports (USB, network)

**Usage Example**:
```cpp
// Estimate when GPS message started arriving
uint64_t gps_arrival_time = hal.uartA->receive_time_constraint_us(32);
```

**Accuracy Note**: Treat as timing constraint, not precise timestamp.

---

#### `uint32_t bw_in_bytes_per_second()`
**Purpose**: Get theoretical bandwidth in bytes per second.

**Returns**: Bandwidth estimate based on current baud rate

**Default Implementation**: Returns conservative 5760 bytes/second if not overridden.

---

#### `uint32_t get_baud_rate()`
**Purpose**: Retrieve currently configured baud rate.

**Returns**: Baud rate in bits per second (0 if not available)

---

#### `bool is_dma_enabled()`
**Purpose**: Check if Direct Memory Access is enabled for this UART.

**Returns**: 
- `true`: DMA active for both RX and TX
- `false`: Interrupt-driven operation

**Performance Impact**: DMA reduces CPU overhead for high-throughput links.

### Advanced Features

#### `bool set_unbuffered_writes(bool on)`
**Purpose**: Enable unbuffered writes that bypass internal ring buffer.

**Parameters**:
- `on` (bool): True to enable unbuffered mode

**Returns**: 
- `true`: Mode successfully set
- `false`: Not supported on this platform

**Use Cases**: 
- Low-latency applications requiring immediate transmission
- Debugging output that must appear immediately

**Performance Trade-off**: Lower latency but may block calling thread.

---

#### `bool wait_timeout(uint16_t n, uint32_t timeout_ms)`
**Purpose**: Wait for specified number of bytes to arrive with timeout.

**Parameters**:
- `n` (uint16_t): Minimum number of bytes to wait for
- `timeout_ms` (uint32_t): Maximum wait time in milliseconds

**Returns**: 
- `true`: Required bytes available
- `false`: Timeout occurred

**Usage Example**:
```cpp
// Wait for complete GPS message with timeout
if (hal.uartA->wait_timeout(32, 100)) {
    uint8_t gps_buffer[32];
    hal.uartA->read(gps_buffer, 32);
    // Process complete message
}
```

## Statistics and Monitoring

### Statistics Tracking (when HAL_UART_STATS_ENABLED)

The UARTDriver provides comprehensive statistics tracking for performance monitoring and debugging:

#### StatsTracker Class

```cpp
struct StatsTracker {
    class ByteTracker {
    public:
        uint32_t update(uint32_t bytes);  // Returns delta since last call
    private:
        uint32_t last_bytes;
    };
    ByteTracker tx;           // Transmitted bytes tracker
    ByteTracker rx;           // Received bytes tracker  
    ByteTracker rx_dropped;   // Dropped receive bytes tracker
};
```

#### `void uart_info(ExpandingString &str, StatsTracker &stats, const uint32_t dt_ms)`
**Purpose**: Generate human-readable UART statistics string.

**Parameters**:
- `str` (ExpandingString&): String buffer for statistics output
- `stats` (StatsTracker&): Statistics tracking object
- `dt_ms` (uint32_t): Time interval for rate calculations

**Usage Example**:
```cpp
#if HAL_UART_STATS_ENABLED
ExpandingString stats_str;
UARTDriver::StatsTracker tracker;
hal.uartC->uart_info(stats_str, tracker, 1000);  // 1 second interval
gcs().send_text(MAV_SEVERITY_INFO, "UART Stats: %s", stats_str.get_string());
#endif
```

**Output Format**: Includes baud rate, TX/RX rates, error counts, and buffer utilization.

#### `void log_stats(const uint8_t inst, StatsTracker &stats, const uint32_t dt_ms)`
**Purpose**: Log UART statistics to flight data logger.

**Parameters**:
- `inst` (uint8_t): UART instance number for identification
- `stats` (StatsTracker&): Statistics tracking object  
- `dt_ms` (uint32_t): Time interval in milliseconds

**Log Message Format**: Creates structured log entry with timestamp, instance, and performance metrics.

### USB-Specific Methods

#### `uint32_t get_usb_baud(void)`
**Purpose**: Get requested baud rate for USB-connected UART.

**Returns**: USB-requested baud rate (0 if not USB or unavailable)

**Usage**: Allows adapting behavior based on USB host configuration.

---

#### `uint8_t get_usb_parity(void)`
**Purpose**: Get requested parity setting from USB host.

**Returns**: USB-requested parity configuration

### Hardware Control Methods

#### `bool set_RTS_pin(bool high)`
**Purpose**: Manually control RTS (Request To Send) pin state.

**Parameters**:
- `high` (bool): True to set pin high, false for low

**Returns**: 
- `true`: Pin state successfully set
- `false`: Manual control not available

**Usage**: Enables software flow control or RS485 driver enable control.

---

#### `bool set_CTS_pin(bool high)`
**Purpose**: Manually control CTS (Clear To Send) pin state.

**Parameters**:  
- `high` (bool): True to set pin high, false for low

**Returns**:
- `true`: Pin state successfully set
- `false`: Manual control not available

---

#### `void disable_rxtx(void)`
**Purpose**: Disable TX and RX pins for unused UART to save power.

**Usage**: Power optimization for unused UART peripherals.

## Usage Examples

### Basic Telemetry Link

```cpp
void setup_telemetry_uart() {
    // Configure UART for standard telemetry
    hal.uartC->begin(57600, 512, 256);  // 57.6k baud, moderate buffers
    
    // Enable flow control for reliable high-speed data
    hal.uartC->set_flow_control(UARTDriver::FLOW_CONTROL_ENABLE);
    
    // Add pull-up for reliable connection
    hal.uartC->set_options(UARTDriver::OPTION_PULLUP_RX);
}

void send_telemetry_packet(const uint8_t* packet, size_t len) {
    if (!hal.uartC->is_write_locked()) {
        size_t sent = hal.uartC->write(packet, len);
        if (sent < len) {
            // Handle partial write - queue remaining data
            telemetry_queue.push_remaining(packet + sent, len - sent);
        }
    }
}
```

### GPS Receiver Interface

```cpp
void setup_gps_uart() {
    // Standard GPS configuration
    hal.uartA->begin(38400);  // Most GPS receivers default to 38400
    
    // Ensure clean startup
    hal.uartA->discard_input();
    
    // Configure for GPS receiver characteristics
    hal.uartA->set_options(UARTDriver::OPTION_PULLUP_RX);
}

void process_gps_data() {
    while (hal.uartA->available() > 0) {
        uint8_t gps_byte;
        if (hal.uartA->read(gps_byte)) {
            if (gps_parser.parse(gps_byte)) {
                // Complete GPS message received
                handle_gps_update(gps_parser.get_data());
            }
        }
    }
}
```

### Exclusive Access for Firmware Updates

```cpp
class FirmwareUpdater {
private:
    static constexpr uint32_t UPDATE_WRITE_KEY = 0xDEADBEEF;
    static constexpr uint32_t UPDATE_READ_KEY = 0xCAFEBABE;
    
public:
    bool start_update() {
        // Acquire exclusive port access
        if (!hal.uartD->lock_port(UPDATE_WRITE_KEY, UPDATE_READ_KEY)) {
            return false;  // Port busy
        }
        
        // Configure for high-speed, reliable transfer
        hal.uartD->begin_locked(921600, 2048, 1024, UPDATE_WRITE_KEY);
        hal.uartD->set_flow_control(UARTDriver::FLOW_CONTROL_ENABLE);
        
        return true;
    }
    
    void send_firmware_chunk(const uint8_t* data, size_t len) {
        size_t sent = hal.uartD->write_locked(data, len, UPDATE_WRITE_KEY);
        if (sent < len) {
            // Handle partial write for firmware update
            handle_partial_write(data + sent, len - sent);
        }
    }
    
    void finish_update() {
        // Ensure all data transmitted
        hal.uartD->flush();
        
        // Release exclusive access
        hal.uartD->lock_port(0, 0);  // Unlock both read and write
    }
};
```

### RS485 Half-Duplex Communication

```cpp
void setup_rs485_uart() {
    // Configure for RS485 half-duplex operation
    hal.uartB->begin(9600);
    
    // Set half-duplex mode with RTS as driver enable
    uint16_t rs485_options = UARTDriver::OPTION_HDPLEX;
    hal.uartB->set_options(rs485_options);
    hal.uartB->set_flow_control(UARTDriver::FLOW_CONTROL_RTS_DE);
    
    // Configure appropriate electrical characteristics
    hal.uartB->configure_parity(2);  // Even parity for error detection
    hal.uartB->set_stop_bits(2);     // Extra stop bit for reliability
}

void rs485_transaction(const uint8_t* cmd, size_t cmd_len, 
                      uint8_t* response, size_t max_response) {
    // Clear any stale data
    hal.uartB->discard_input();
    
    // Send command (RTS automatically controlled in HDPLEX mode)
    hal.uartB->write(cmd, cmd_len);
    hal.uartB->flush();  // Wait for transmission complete
    
    // Wait for response with timeout
    if (hal.uartB->wait_timeout(1, 100)) {  // Wait max 100ms for first byte
        // Read response data
        ssize_t received = hal.uartB->read(response, max_response);
        process_rs485_response(response, received);
    }
}
```

## Safety Considerations and Best Practices

### Thread Safety Guidelines

1. **Port Locking**: Always use port locking for exclusive access scenarios
2. **Key Security**: Use cryptographically random lock keys
3. **Lock Duration**: Minimize lock duration to prevent system deadlock
4. **Error Handling**: Check lock acquisition success before proceeding

### Performance Optimization

1. **Buffer Sizing**: Size buffers appropriately for expected data rates
2. **Flow Control**: Enable flow control for high-speed, reliable links  
3. **DMA Usage**: Allow DMA for high-throughput applications
4. **Batch Operations**: Prefer batch read/write over single-byte operations

### Error Recovery Strategies

1. **Partial Writes**: Always check write return values and handle partial writes
2. **Buffer Overflow**: Monitor available space and implement flow control
3. **Timeout Handling**: Use timeouts for blocking operations
4. **Connection Monitoring**: Track statistics to detect link problems

### Power Management

1. **Unused UARTs**: Call `disable_rxtx()` on unused ports to save power
2. **Baud Rate Selection**: Lower baud rates consume less power
3. **Buffer Management**: Smaller buffers reduce memory power consumption

## Integration with ArduPilot Systems

The UARTDriver interface integrates seamlessly with ArduPilot's broader system architecture:

- **Ground Control Stations**: Primary telemetry and command interface
- **GPS Receivers**: Position and timing data acquisition  
- **Companion Computers**: High-level autonomy and payload control
- **Sensor Networks**: Industrial sensor integration via RS485
- **Debug Console**: System debugging and parameter configuration

Each integration pattern leverages different UARTDriver capabilities to meet specific communication requirements while maintaining system-wide performance and reliability standards.

## Conclusion

The AP_HAL::UARTDriver interface provides a comprehensive, thread-safe, and highly configurable foundation for serial communication in ArduPilot systems. Its sophisticated port locking mechanism, extensive configuration options, and performance monitoring capabilities make it suitable for demanding aerospace applications while remaining accessible for general-purpose use.

The interface design prioritizes safety, reliability, and deterministic performance - essential characteristics for autonomous vehicle operations where communication failures can have serious consequences. By following the documented best practices and safety guidelines, developers can build robust, maintainable serial communication systems that meet the stringent requirements of modern autonomous vehicles.