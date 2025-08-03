# AP_HAL::RCInput Interface API Documentation

## Overview

The `AP_HAL::RCInput` interface provides a standardized abstraction layer for receiving remote control (RC) signals from various receiver types in ArduPilot's autonomous vehicle control system. This interface enables consistent RC signal processing across different hardware platforms while supporting multiple RC protocols and receiver configurations.

The RCInput system is responsible for:
- **Signal Reception**: Reading pulse width modulated (PWM) signals from RC receivers
- **Multi-Channel Support**: Managing up to 18+ channels of RC input data
- **Protocol Abstraction**: Supporting diverse RC protocols (PPM, SBUS, CRSF, DSM, etc.)
- **Signal Quality Monitoring**: Providing RSSI and link quality metrics
- **Performance Optimization**: Configurable pulse input control for CPU load management

**Source:** `libraries/AP_HAL/RCInput.h`

## Architecture

The RCInput interface follows ArduPilot's Hardware Abstraction Layer (HAL) pattern, providing a pure virtual interface that is implemented by platform-specific backends:

```mermaid
classDiagram
    class RCInput {
        <<interface>>
        +init() void
        +teardown() void
        +new_input() bool
        +num_channels() uint8_t
        +read(uint8_t ch) uint16_t
        +read(uint16_t* periods, uint8_t len) uint8_t
        +get_rssi() int16_t
        +get_rx_link_quality() int16_t
        +protocol() const char*
        +pulse_input_enable(bool enable) void
    }
    
    class ChibiosRCInput {
        +init() void
        +new_input() bool
        +read(uint8_t ch) uint16_t
        +get_rssi() int16_t
    }
    
    class LinuxRCInput {
        +init() void
        +new_input() bool
        +read(uint8_t ch) uint16_t
        +protocol() const char*
    }
    
    class SITLRCInput {
        +init() void
        +new_input() bool
        +read(uint8_t ch) uint16_t
        +pulse_input_enable(bool enable) void
    }
    
    RCInput <|-- ChibiosRCInput
    RCInput <|-- LinuxRCInput
    RCInput <|-- SITLRCInput
```

### Integration Points

- **Vehicle Control**: RC inputs drive manual flight modes and pilot override capabilities
- **Failsafe Systems**: RC signal loss triggers automatic failsafe responses
- **Flight Mode Selection**: Channel values determine active flight modes
- **Parameter Tuning**: Real-time parameter adjustment via RC switches
- **Manual Override**: Safety-critical pilot intervention during autonomous operations

## API Reference

### Constants and Definitions

#### Signal Range Constants

```cpp
#define RC_INPUT_MIN_PULSEWIDTH 900   /**< Minimum valid pulse width in microseconds */
#define RC_INPUT_MAX_PULSEWIDTH 2100  /**< Maximum valid pulse width in microseconds */
```

**Purpose**: Define the valid range for RC pulse width signals following standard RC servo protocols.

**Signal Interpretation**:
- **900μs**: Minimum stick position (full left/down/backward)
- **1500μs**: Center/neutral position (typical mid-point)
- **2100μs**: Maximum stick position (full right/up/forward)
- **Invalid Range**: Values outside 900-2100μs are considered signal errors

### Core Interface Methods

#### Lifecycle Management

##### `virtual void init() = 0`

**Purpose**: Initialize the RC input subsystem and configure hardware-specific receiver interfaces.

**Implementation Requirements**:
- Configure hardware timers for pulse width measurement
- Initialize protocol decoders (PPM, SBUS, CRSF, etc.)
- Set up interrupt handlers for signal reception
- Establish communication with RC receiver hardware

**Safety Considerations**:
- Must be called during system initialization before any read operations
- Implementation must be thread-safe for interrupt-driven signal processing
- Should handle hardware initialization failures gracefully

**Platform Dependencies**: Implementation varies by HAL backend (ChibiOS, Linux, SITL)

---

##### `virtual void teardown() {}`

**Purpose**: Clean up RC input resources and disable signal processing.

**Default Behavior**: Base implementation provides empty default for backward compatibility

**Use Cases**:
- System shutdown procedures
- Hardware reset scenarios
- Resource cleanup during failsafe conditions

**Implementation Notes**: Virtual destructor alternative for embedded systems without dynamic allocation

### Signal Detection and Status

##### `virtual bool new_input(void) = 0`

**Purpose**: Check if new RC input data has been received since the last call.

**Return Value**:
- `true`: New RC data available, channel values updated
- `false`: No new data, channel values unchanged

**Update Frequency**: Typically called at 50-400Hz from the main control loop

**Thread Safety**: Must be atomic operation safe for interrupt-driven updates

**Usage Pattern**:
```cpp
if (hal.rcin->new_input()) {
    // Process new RC channel data
    uint16_t throttle = hal.rcin->read(2);  // Read throttle channel
    process_pilot_input(throttle);
}
```

**Performance Considerations**: Lightweight operation suitable for high-frequency polling

---

##### `virtual uint8_t num_channels() = 0`

**Purpose**: Return the number of valid RC channels in the most recent signal frame.

**Return Value**: Channel count (typically 4-18 channels depending on receiver and protocol)

**Channel Mapping Standards**:
- **Channel 1**: Roll/Aileron control
- **Channel 2**: Pitch/Elevator control  
- **Channel 3**: Throttle control
- **Channel 4**: Yaw/Rudder control
- **Channels 5+**: Auxiliary functions (flight modes, camera control, etc.)

**Protocol Variations**:
- **PPM**: Up to 8-12 channels typical
- **SBUS**: 16 channels standard
- **CRSF**: Up to 16 channels with telemetry
- **DSM**: 6-12 channels depending on variant

### Channel Data Access

##### `virtual uint16_t read(uint8_t ch) = 0`

**Purpose**: Read the pulse width value for a specific RC channel.

**Parameters**:
- `ch`: Channel number (0-based indexing, 0 = Channel 1)

**Return Value**: Pulse width in microseconds (900-2100μs range)

**Error Handling**:
- Returns last valid value if channel not present
- May return 0 or center value (1500μs) for invalid channels
- Implementation-specific behavior for out-of-range channels

**Channel Value Interpretation**:
```cpp
uint16_t roll_input = hal.rcin->read(0);  // Read roll channel
if (roll_input < 1400) {
    // Left stick position
} else if (roll_input > 1600) {
    // Right stick position  
} else {
    // Center/neutral position
}
```

**Performance**: Direct memory access, suitable for high-frequency reads

---

##### `virtual uint8_t read(uint16_t* periods, uint8_t len) = 0`

**Purpose**: Read multiple RC channels efficiently into a provided array.

**Parameters**:
- `periods`: Output array for pulse width values
- `len`: Maximum number of channels to read (array size)

**Return Value**: Actual number of valid channels copied to array

**Memory Safety**: Implementation must not write beyond `len` elements

**Usage Example**:
```cpp
uint16_t channels[8];
uint8_t valid_channels = hal.rcin->read(channels, 8);

for (uint8_t i = 0; i < valid_channels; i++) {
    process_channel(i, channels[i]);
}
```

**Performance Benefits**: Reduces function call overhead for multi-channel access

### Signal Quality Monitoring

##### `virtual int16_t get_rssi(void) { return -1; }`

**Purpose**: Get Received Signal Strength Indicator (RSSI) from the RC receiver.

**Return Values**:
- **-1**: RSSI not available or not supported by receiver
- **0**: No RF link detected (complete signal loss)
- **1-254**: Signal strength (higher values indicate stronger signal)
- **255**: Maximum signal strength (optimal link quality)

**Protocol Support**:
- **CRSF**: Native RSSI reporting in telemetry frames
- **SBUS**: Some receivers provide RSSI on dedicated channel
- **PPM**: RSSI not typically available
- **DSM**: Receiver-dependent RSSI support

**Failsafe Integration**: Low RSSI values can trigger preventive failsafe actions

**Update Rate**: RSSI values updated at receiver telemetry rate (typically 1-50Hz)

---

##### `virtual int16_t get_rx_link_quality(void) { return -1; }`

**Purpose**: Get receiver link quality percentage indicating connection reliability.

**Return Values**:
- **-1**: Link quality not available or not supported
- **0**: Poor/no link quality (connection unreliable)
- **1-99**: Link quality percentage
- **100**: Perfect link quality (optimal connection)

**Quality Metrics**: May include packet success rate, error correction statistics, antenna diversity status

**Failsafe Applications**: Link quality degradation can trigger proactive failsafe responses

### Protocol Identification

##### `virtual const char *protocol() const { return nullptr; }`

**Purpose**: Return a string describing the detected RC input protocol.

**Return Values**:
- **nullptr**: Protocol unknown or not determined
- **String**: Protocol identifier (implementation-specific format)

**Common Protocol Strings**:
- **"PPM"**: Pulse Position Modulation
- **"SBUS"**: FrSky SBUS protocol  
- **"CRSF"**: TBS Crossfire protocol
- **"DSM"**: Spektrum DSM protocol
- **"IBUS"**: FlySky I-Bus protocol
- **"SRXL2"**: Spektrum SRXL2 protocol

**Use Cases**:
- Diagnostic information for troubleshooting
- Protocol-specific feature enabling
- Ground control station display

### Performance Optimization

##### `virtual void pulse_input_enable(bool enable) { }`

**Purpose**: Enable or disable pulse input processing to reduce CPU load.

**Parameters**:
- `enable`: 
  - `true`: Enable pulse input processing (normal operation)
  - `false`: Disable pulse input processing (reduces CPU usage)

**Use Cases**:
- **UART-based RC Protocols**: Disable pulse measurement when using serial protocols (SBUS, CRSF)
- **CPU Load Reduction**: Disable during high-computational load scenarios
- **Power Management**: Reduce processing when RC input not required

**Default Implementation**: Empty function for backward compatibility

**Performance Impact**: Can reduce interrupt processing overhead by 10-50μs per control loop

## Protocol Support Matrix

| Protocol | Channels | Telemetry | RSSI | Link Quality | Refresh Rate |
|----------|----------|-----------|------|--------------|--------------|
| **PPM** | 8-12 | No | No | No | 50Hz |
| **SBUS** | 16 | Limited | Channel-based | No | 100Hz |
| **CRSF** | 16 | Yes | Yes | Yes | 150Hz |
| **DSM** | 6-12 | Limited | Receiver-dependent | Receiver-dependent | 22-90Hz |
| **IBUS** | 14 | Yes | Yes | No | 50Hz |
| **SRXL2** | 16 | Yes | Yes | Yes | 115Hz |

### Protocol Selection Criteria

- **PPM**: Legacy support, simple wiring, limited features
- **SBUS**: Widely compatible, single wire, moderate performance
- **CRSF**: High performance, full telemetry, excellent range
- **DSM**: Spektrum ecosystem, good reliability, varying capabilities
- **IBUS**: Cost-effective, basic telemetry, FlySky ecosystem

## Usage Examples

### Basic Channel Reading

```cpp
// Initialize RC input system
hal.rcin->init();

// Main control loop - check for new input
if (hal.rcin->new_input()) {
    // Read primary control channels
    uint16_t roll_input = hal.rcin->read(0);      // Roll/Aileron
    uint16_t pitch_input = hal.rcin->read(1);     // Pitch/Elevator  
    uint16_t throttle_input = hal.rcin->read(2);  // Throttle
    uint16_t yaw_input = hal.rcin->read(3);       // Yaw/Rudder
    
    // Process pilot inputs for flight control
    update_pilot_commands(roll_input, pitch_input, throttle_input, yaw_input);
}
```

### Multi-Channel Batch Reading

```cpp
// Read all channels efficiently
uint16_t rc_channels[18];  // Support up to 18 channels
uint8_t channel_count = hal.rcin->read(rc_channels, 18);

// Process auxiliary channels
for (uint8_t i = 4; i < channel_count; i++) {
    process_aux_channel(i, rc_channels[i]);
}
```

### Signal Quality Monitoring

```cpp
// Monitor link quality for failsafe decisions
int16_t rssi = hal.rcin->get_rssi();
int16_t link_quality = hal.rcin->get_rx_link_quality();

if (rssi >= 0 && rssi < 30) {  // Low RSSI threshold
    trigger_low_rssi_warning();
}

if (link_quality >= 0 && link_quality < 20) {  // Low link quality threshold
    prepare_signal_loss_failsafe();
}
```

### Protocol-Specific Configuration

```cpp
// Check detected protocol and configure accordingly
const char* rc_protocol = hal.rcin->protocol();
if (rc_protocol != nullptr) {
    if (strcmp(rc_protocol, "CRSF") == 0) {
        // Enable CRSF-specific features
        enable_crsf_telemetry();
        configure_high_rate_updates();
    } else if (strcmp(rc_protocol, "PPM") == 0) {
        // PPM protocol detected - basic configuration
        configure_ppm_failsafe();
    }
}
```

### Performance Optimization

```cpp
// Optimize CPU usage for UART-based protocols
const char* protocol = hal.rcin->protocol();
if (protocol && (strcmp(protocol, "SBUS") == 0 || strcmp(protocol, "CRSF") == 0)) {
    // Disable pulse input processing for serial protocols
    hal.rcin->pulse_input_enable(false);
}
```

## Error Handling and Failsafe Integration

### Signal Loss Detection

The RCInput interface integrates with ArduPilot's comprehensive failsafe system:

```cpp
// Typical failsafe check in main control loop
if (!hal.rcin->new_input()) {
    rc_signal_timeout_counter++;
    
    if (rc_signal_timeout_counter > RC_FAILSAFE_TIMEOUT) {
        // Trigger RC failsafe after timeout period
        trigger_rc_failsafe();
    }
} else {
    // Reset timeout counter on valid signal
    rc_signal_timeout_counter = 0;
}
```

### Invalid Channel Handling

```cpp
uint16_t read_channel_safe(uint8_t channel) {
    if (channel >= hal.rcin->num_channels()) {
        return 1500;  // Return center value for invalid channels
    }
    
    uint16_t value = hal.rcin->read(channel);
    
    // Validate pulse width range
    if (value < RC_INPUT_MIN_PULSEWIDTH || value > RC_INPUT_MAX_PULSEWIDTH) {
        return 1500;  // Return center value for out-of-range signals
    }
    
    return value;
}
```

## Performance Characteristics

### Timing Requirements

- **Update Rate**: 50-400Hz depending on protocol and system configuration
- **Processing Latency**: <1ms from signal reception to availability via read()
- **Interrupt Response**: <10μs for pulse edge detection (hardware-dependent)
- **Memory Usage**: 32-128 bytes per channel for buffering

### Resource Utilization

| Resource | Typical Usage | Peak Usage | Optimization Notes |
|----------|---------------|------------|-------------------|
| **CPU Load** | 0.1-0.5% | 2-5% | Varies by protocol complexity |
| **RAM** | 64-256 bytes | 512 bytes | Channel buffering and protocol state |
| **Interrupt Frequency** | 100-800 Hz | 1600 Hz | Dependent on channel count and update rate |

### Platform-Specific Considerations

- **ChibiOS/STM32**: Hardware timer-based pulse measurement with DMA support
- **Linux**: GPIO interrupt handling with kernel latency considerations  
- **SITL**: Software simulation with configurable timing characteristics
- **ESP32**: Limited hardware timer resources requiring careful resource allocation

## Integration Guide

### Adding RC Input Support to New Platform

1. **Inherit from RCInput Interface**: Create platform-specific implementation class
2. **Implement Core Methods**: Provide all pure virtual method implementations
3. **Configure Hardware**: Set up timers, interrupts, and protocol decoders
4. **Register with HAL**: Integrate with platform HAL initialization sequence
5. **Validate Protocols**: Test with supported RC receiver types
6. **Performance Tuning**: Optimize for platform-specific constraints

### Custom Protocol Integration

```cpp
class ExampleProtocolRCInput : public AP_HAL::RCInput {
private:
    uint16_t channel_values[16];
    uint8_t valid_channels;
    bool new_data_available;
    
public:
    void init() override {
        // Initialize custom protocol decoder
        setup_protocol_decoder();
    }
    
    bool new_input() override {
        bool result = new_data_available;
        new_data_available = false;
        return result;
    }
    
    uint16_t read(uint8_t ch) override {
        return ch < valid_channels ? channel_values[ch] : 1500;
    }
    
    const char* protocol() const override {
        return "CustomProtocol";
    }
};
```

## Cross-References

### Related ArduPilot Components

- **AP_HAL**: Hardware Abstraction Layer base framework
- **RC_Channel**: High-level RC channel management and interpretation  
- **RCOutput**: Servo and motor output control interface
- **AP_Radio**: Integrated radio system for some platforms
- **Failsafe Systems**: RC signal loss handling and recovery

### Documentation Links

- [RC Input Hardware Setup](../../hardware/rc_input_setup.md)
- [Failsafe Configuration Guide](../../failsafe/rc_failsafe.md)
- [Protocol Comparison Matrix](../../protocols/rc_protocols.md)
- [Performance Tuning Guide](../../performance/rc_optimization.md)

### Source Code References

- **Interface Definition**: `libraries/AP_HAL/RCInput.h`
- **ChibiOS Implementation**: `libraries/AP_HAL_ChibiOS/RCInput.cpp`
- **Linux Implementation**: `libraries/AP_HAL_Linux/RCInput.cpp`
- **SITL Implementation**: `libraries/AP_HAL_SITL/RCInput.cpp`

---

**Last Updated**: 2024
**ArduPilot Version**: 4.5+
**Maintainer**: ArduPilot Development Team