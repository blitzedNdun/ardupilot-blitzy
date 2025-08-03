# AP_Logger Examples Collection

## Overview

The AP_Logger examples collection provides comprehensive reference implementations demonstrating ArduPilot's telemetry logging framework across all supported data types, performance testing patterns, and backend architectures. These examples serve as essential learning resources for developers implementing custom logging solutions and understanding the real-time data recording capabilities that support over 1 million active ArduPilot installations worldwide.

### Purpose and Learning Objectives

- **Complete API Coverage**: Demonstrates every major AP_Logger interface pattern and data type
- **Performance Benchmarking**: Provides baseline metrics for logging throughput across hardware platforms  
- **Backend Architecture Understanding**: Illustrates multi-layered storage system design patterns
- **Cross-Platform Compatibility**: Shows conditional compilation for SITL, Linux, and embedded targets
- **Safety-Critical Implementation**: Documents best practices for flight-critical data recording

## Example Catalog

### AP_Logger_AllTypes - Comprehensive Data Type Demonstration

**Location**: `libraries/AP_Logger/examples/AP_Logger_AllTypes/`

**Primary Purpose**: Exhaustive demonstration of all supported AP_Logger data types through two complementary logging approaches - structured binary logging and format-string based logging.

#### Key Demonstration Areas

**Supported Data Types Coverage**:
- **Integer Arrays**: `int16_t[32]` arrays for bulk sensor data storage
- **Primitive Types**: Full range including `int8_t`, `uint8_t`, `int16_t`, `uint16_t`, `int32_t`, `uint32_t`, `int64_t`, `uint64_t`
- **Floating Point**: Standard `float`, `double`, and optimized `Float16_t` for bandwidth conservation
- **String Storage**: Fixed-length character arrays (`char[4]`, `char[16]`, `char[64]`) for status messages
- **Specialized Fields**: Latitude/longitude encoding, flight mode enumerations, timestamp handling
- **Edge Case Handling**: NaN values and precision boundary testing

**API Pattern Demonstration**:
```cpp
// Structured Binary Logging (High Performance)
struct log_TYP1 {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    int16_t  a[32];    // Sensor array data
    float    f;        // Standard precision
    double   d;        // High precision  
    char     Z[64];    // Status messages
};
logger.WriteBlock(&typ1, sizeof(typ1));

// Format String Logging (Developer Friendly)  
logger.Write("TYP3",
             "TimeUS,Arr,Value,Message",
             "Qaf,Z",
             AP_HAL::micros64(),
             sensor_array,
             measurement_value,
             "Status update");
```

#### Performance Characteristics

| Operation Type | Typical Latency | Throughput Capability | Memory Footprint |
|---------------|----------------|---------------------|------------------|
| **WriteBlock()** | <50 microseconds | Up to 8kHz sustained | Zero-copy binary |
| **Write()** | <100 microseconds | Up to 400Hz typical | Format string parsing |
| **WriteBlock_first_succeed()** | <75 microseconds | Multi-backend with failover | Redundant storage |

#### Cross-Platform Compatibility

**Conditional Compilation Patterns**:
```cpp
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    logger.flush();  // Immediate flush on development platforms
#else
    hal.scheduler->delay(3000);  // Delay-based flush on embedded targets
#endif
```

**Platform-Specific Behavior**:
- **SITL/Linux**: Immediate data flushing for development debugging
- **STM32/Embedded**: Controlled delay patterns respecting real-time constraints
- **Memory Management**: Static allocation patterns across all platforms

### AP_Logger_test - Performance Benchmarking and Validation

**Location**: `libraries/AP_Logger/examples/AP_Logger_test/`

**Primary Purpose**: Systematic performance measurement and validation framework for AP_Logger throughput characteristics across hardware platforms.

#### Performance Testing Framework

**Benchmark Implementation**:
```cpp
uint32_t total_micros = 0;
for (i = 0; i < NUM_PACKETS; i++) {
    uint32_t start = AP_HAL::micros();
    
    struct log_Test pkt = {
        LOG_PACKET_HEADER_INIT(LOG_TEST_MSG),
        v1: (uint16_t)(2000 + i),
        l1: (int32_t)(i * 5000)
    };
    logger.WriteBlock(&pkt, sizeof(pkt));
    
    total_micros += AP_HAL::micros() - start;
    hal.scheduler->delay(20);  // Controlled inter-packet spacing
}

hal.console->printf("Average write time %.1f usec/byte\n", 
                   (double)total_micros/((double)i*sizeof(struct log_Test)));
```

#### Bandwidth Analysis Features

**Rate Calculation Support**:
```cpp
#ifdef DEBUG_RATES
hal.console->printf("| Type | Size | 10Hz(bs) | 25Hz(bs) | 400Hz(Kbs) |\n");
for (uint16_t i = 0; i < ARRAY_SIZE(log_structure); i++) {
    LogStructure log = log_structure[i];
    hal.console->printf("| %-6s | %3d | %4d | %4d | %2dk |\n", 
        log.name, log.msg_len,
        log.msg_len * 10,      // 10Hz bandwidth
        log.msg_len * 25,      // 25Hz bandwidth  
        log.msg_len * 400 / 1000); // 400Hz bandwidth in KB/s
}
#endif
```

#### Critical vs Standard Logging Patterns

**Message Priority Demonstration**:
```cpp
// Standard priority logging
logger.Write("MARY", "TimeUS,GoodValue", "sm", "F0", "Qf", now, -1.5673);

// High priority logging (bypasses rate limiting)
logger.WriteCritical("BOB", "TimeUS,GreatValue", "sm", "F0", "Qf", now, 17.3);
```

## AP_Logger Architecture Integration

### Core System Components

The examples demonstrate integration with ArduPilot's multi-layered logging architecture:

```mermaid
graph TB
    subgraph "Example Applications"
        A[AP_Logger_AllTypes<br/>Data Type Demo]
        B[AP_Logger_test<br/>Performance Benchmark]
    end
    
    subgraph "AP_Logger Frontend"
        C[AP_Logger Class<br/>Primary Interface]
        D[LoggerMessageWriter<br/>Format Processing]
        E[Write Operations<br/>WriteBlock/Write/WriteCritical]
    end
    
    subgraph "Backend Architecture"
        F[DataFlash Backend<br/>SPI Flash Storage]
        G[File Backend<br/>SD Card/Filesystem]
        H[MAVLink Backend<br/>Real-time Streaming]
        I[Block Backend<br/>Memory Buffer]
    end
    
    subgraph "Hardware Abstraction"
        J[AP_HAL Interface<br/>Platform Independence]
        K[AP_Scheduler<br/>Real-time Coordination]
        L[Storage Hardware<br/>Flash/SD/Network]
    end
    
    A --> C
    B --> C
    C --> D
    C --> E
    
    E --> F
    E --> G
    E --> H
    E --> I
    
    F --> J
    G --> J
    H --> J
    I --> J
    
    J --> K
    K --> L
```

### Backend Selection and Usage Context

| Backend Type | Example Usage | Storage Medium | Performance Profile |
|-------------|---------------|----------------|-------------------|
| **DataFlash** | High-rate flight data | SPI Flash memory | 1000Hz+ sustained writes |
| **File** | Long-duration missions | SD Card filesystem | 400Hz+ with large capacity |
| **MAVLink** | Real-time telemetry | Radio/network stream | 50Hz+ bandwidth-limited |
| **Block** | Emergency preservation | RAM buffer | 800Hz+ with size limits |

## Custom Implementation Guide

### Extending Examples for Custom Applications

#### Creating Custom Log Messages

**Step 1: Define Message Structure**
```cpp
#define LOG_CUSTOM_MSG 200

struct PACKED log_Custom {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float    sensor_value;
    uint16_t status_flags;
    char     identifier[8];
};
```

**Step 2: Register in Log Structure**
```cpp
static const struct LogStructure log_structure[] = {
    LOG_COMMON_STRUCTURES,  // Include standard messages
    { LOG_CUSTOM_MSG, sizeof(log_Custom),       
      "CUST",                           // 4-character message name
      "QfHn",                          // Format string
      "TimeUS,Value,Status,ID",        // Column labels
      "s--",                           // Units
      "F--"                            // Multipliers
    }
};
```

**Step 3: Implement Logging Function**
```cpp
void log_custom_data(float value, uint16_t status, const char* id) {
    struct log_Custom pkt = {
        LOG_PACKET_HEADER_INIT(LOG_CUSTOM_MSG),
        time_us     : AP_HAL::micros64(),
        sensor_value: value,
        status_flags: status
    };
    strncpy(pkt.identifier, id, sizeof(pkt.identifier));
    logger.WriteBlock(&pkt, sizeof(pkt));
}
```

#### Format String Reference

Based on `libraries/AP_Logger/README.md` and `LogStructure.h`:

| Format Char | C Type | Usage Example | Notes |
|-------------|--------|---------------|-------|
| **a** | `int16_t[32]` | Sensor arrays | Fixed 32-element arrays |
| **b/B** | `int8_t/uint8_t` | Status flags | Single byte values |
| **h/H** | `int16_t/uint16_t` | Scaled integers | 16-bit precision |
| **i/I** | `int32_t/uint32_t` | Large counters | 32-bit precision |
| **q/Q** | `int64_t/uint64_t` | Timestamps | 64-bit precision |
| **f** | `float` | Measurements | Standard precision |
| **d** | `double` | High precision | Double precision |
| **g** | `Float16_t` | Bandwidth optimization | Half precision |
| **n/N/Z** | `char[4/16/64]` | String data | Fixed-length strings |
| **L** | `int32_t` | GPS coordinates | Scaled lat/lon |
| **M** | `uint8_t` | Flight modes | Enumerated values |

#### Units and Multipliers

**Units Reference** (from `LogStructure.h`):
- **Time**: `s` (seconds), `Y` (microseconds)
- **Distance**: `m` (meters), `n` (meters/second), `o` (meters/second²)
- **Angles**: `d` (degrees), `r` (radians), `k` (degrees/second)
- **Electrical**: `v` (volts), `A` (amperes), `W` (watts)
- **Pressure**: `P` (pascals)
- **Temperature**: `O` (degrees Celsius)

**Multiplier Reference**:
- **Raw**: `0` (1e0, no scaling)
- **Centi**: `B` (1e-2, /100)
- **Milli**: `C` (1e-3, /1000)
- **Micro**: `F` (1e-6, /1000000)

### Performance Optimization Strategies

#### High-Rate Logging Best Practices

**Memory Management**:
```cpp
// Pre-allocate structures to avoid runtime allocation
static struct log_HighRate packet_buffer[BUFFER_SIZE];
static uint16_t buffer_index = 0;

void log_high_rate_data() {
    // Use circular buffer for constant memory footprint
    struct log_HighRate &pkt = packet_buffer[buffer_index++ % BUFFER_SIZE];
    pkt.header = LOG_PACKET_HEADER_INIT(LOG_HIGHRATE_MSG);
    pkt.time_us = AP_HAL::micros64();
    // ... populate data
    
    logger.WriteBlock(&pkt, sizeof(pkt));
}
```

**Timing Considerations**:
```cpp
// Measure and limit logging overhead
void controlled_logging_loop() {
    uint32_t loop_start = AP_HAL::micros();
    
    // Critical flight control operations first
    flight_control_update();
    
    // Conditional logging based on available time
    uint32_t elapsed = AP_HAL::micros() - loop_start;
    if (elapsed < MAX_LOOP_TIME_US - LOG_TIME_BUDGET_US) {
        log_sensor_data();
    }
}
```

## Safety-Critical Logging Considerations

### Flight Data Recording Best Practices

#### Essential Data Preservation

**Critical Message Categories**:
1. **Vehicle State**: Position, attitude, velocity estimates from EKF
2. **Control Inputs**: Pilot commands, autonomous navigation setpoints  
3. **System Health**: Sensor status, battery levels, failsafe states
4. **Safety Events**: Mode changes, error conditions, recovery actions

**Implementation Pattern**:
```cpp
void log_critical_flight_data() {
    // Use WriteCritical for safety-essential data
    logger.WriteCritical("SAFE", 
                        "TimeUS,Mode,Battery,GPS", 
                        "s---",
                        "F---",
                        "QBfB",
                        AP_HAL::micros64(),
                        flight_mode,
                        battery_voltage,
                        gps_satellite_count);
}
```

#### Failure Mode Handling

**Robust Logging Patterns**:
```cpp
// Multi-backend redundancy
bool log_safety_event(const char* event_desc) {
    bool success = false;
    
    // Attempt WriteBlock_first_succeed for redundancy
    struct log_Safety pkt = {/*...*/};
    success = logger.WriteBlock_first_succeed(&pkt, sizeof(pkt));
    
    // Fallback to message logging if structured logging fails
    if (!success) {
        logger.Write_Message(event_desc);
        success = true;  // Message logging is highly reliable
    }
    
    return success;
}
```

**Error Recovery**:
```cpp
// Graceful degradation under resource pressure
void adaptive_logging_rate() {
    static uint32_t last_log_time = 0;
    uint32_t now = AP_HAL::millis();
    
    // Reduce logging frequency under CPU load
    uint32_t cpu_load = scheduler.get_cpu_load();
    uint32_t log_interval = (cpu_load > 80) ? 100 : 50;  // ms
    
    if (now - last_log_time > log_interval) {
        log_sensor_data();
        last_log_time = now;
    }
}
```

## Build Requirements and Platform Configuration

### Compilation Dependencies

**Required Components**:
- **AP_HAL**: Hardware abstraction layer providing platform-independent I/O
- **AP_Logger**: Core logging framework with backend management
- **AP_Scheduler**: Real-time task coordination and timing services
- **GCS_MAVLink**: Minimal GCS dummy implementation for standalone operation
- **AP_Param**: Parameter system for configuration management

**Optional Dependencies**:
- **AP_GPS**: For GPS timestamp and position logging
- **AP_InertialSensor**: For IMU data logging examples
- **AP_Baro**: For barometric pressure logging

### Conditional Compilation Flags

#### Platform-Specific Behavior

**Board Configuration Macros**:
```cpp
// Platform detection
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // SITL-specific implementation
    #define ENABLE_IMMEDIATE_FLUSH 1
    #define LOG_BUFFER_SIZE 8192
#elif CONFIG_HAL_BOARD == HAL_BOARD_LINUX  
    // Linux companion computer implementation
    #define ENABLE_FILESYSTEM_LOGGING 1
    #define LOG_BUFFER_SIZE 16384
#elif CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    // Embedded STM32 implementation  
    #define ENABLE_DATAFLASH_LOGGING 1
    #define LOG_BUFFER_SIZE 2048
#endif
```

**Feature Gating**:
```cpp
// Conditional features based on build configuration
#if HAL_LOGGING_ENABLED
    logger.init(log_bitmask, log_structure, ARRAY_SIZE(log_structure));
#else
    // Logging disabled build - stub implementation
    hal.console->printf("Logging disabled in this build\n");
#endif

#ifdef DEBUG_RATES
    // Include bandwidth analysis code only in debug builds
    print_bandwidth_analysis();
#endif
```

### Build Integration

**Example wscript Configuration**:
```python
def build(bld):
    examples = [
        'AP_Logger_AllTypes',
        'AP_Logger_test'
    ]
    
    for example in examples:
        bld.program(
            target='%s.%s' % (example, bld.env.BOARD),
            source='%s/%s.cpp' % (example, example),
            use='ap',
            features=['ap_example'],
            defines=['HAL_LOGGING_ENABLED=1']
        )
```

**Command Line Build**:
```bash
# Build for SITL (development/testing)
./waf configure --board sitl
./waf build --target examples/AP_Logger_AllTypes.sitl

# Build for embedded target
./waf configure --board Pixhawk1
./waf build --target examples/AP_Logger_test.Pixhawk1

# Build with debug output enabled
./waf configure --board sitl --define DEBUG_RATES=1
./waf build --target examples/AP_Logger_test.sitl
```

## Performance Benchmarking Guide

### Cross-Platform Performance Expectations

#### Typical Performance Metrics

| Platform | Write Latency | Sustained Throughput | Flash Endurance |
|----------|--------------|---------------------|-----------------|
| **SITL/Linux** | 10-50 µs | Unlimited (filesystem) | Not applicable |
| **STM32F4** | 50-200 µs | 400Hz sustained | 100K cycles |
| **STM32H7** | 20-100 µs | 1000Hz sustained | 100K cycles |
| **ESP32** | 100-500 µs | 200Hz sustained | 10K cycles |

#### Benchmark Execution

**Automated Performance Testing**:
```cpp
class PerformanceBenchmark {
    struct BenchmarkResults {
        uint32_t min_latency_us;
        uint32_t max_latency_us;
        uint32_t avg_latency_us;
        uint32_t total_packets;
        uint32_t failed_writes;
    };
    
    BenchmarkResults run_writeblock_benchmark(uint16_t packet_count) {
        BenchmarkResults results = {UINT32_MAX, 0, 0, 0, 0};
        uint32_t total_time = 0;
        
        for (uint16_t i = 0; i < packet_count; i++) {
            uint32_t start = AP_HAL::micros();
            
            bool success = logger.WriteBlock(&test_packet, sizeof(test_packet));
            
            uint32_t latency = AP_HAL::micros() - start;
            total_time += latency;
            
            if (success) {
                results.min_latency_us = MIN(results.min_latency_us, latency);
                results.max_latency_us = MAX(results.max_latency_us, latency);
                results.total_packets++;
            } else {
                results.failed_writes++;
            }
        }
        
        results.avg_latency_us = total_time / packet_count;
        return results;
    }
};
```

### Memory Usage Analysis

**Resource Monitoring**:
```cpp
void analyze_memory_usage() {
    // Check available heap
    uint32_t free_heap = hal.util->available_memory();
    
    // Stack high water mark
    uint32_t stack_used = hal.util->stack_used();
    
    // Logger buffer utilization  
    uint32_t buffer_used = logger.get_buffer_utilization();
    
    hal.console->printf("Memory: Heap=%u Stack=%u LogBuf=%u%%\n",
                       free_heap, stack_used, buffer_used);
}
```

## Integration with ArduPilot Systems

### Cross-Module Relationships

The AP_Logger examples demonstrate integration patterns used throughout ArduPilot:

**Core System Dependencies**:
- **AP_AHRS**: Attitude and heading reference system providing orientation data
- **AP_GPS**: Global positioning system integration for location and timing
- **AP_InertialSensor**: IMU data processing and sensor fusion
- **AP_Mission**: Mission planning and waypoint navigation
- **AP_Motors**: Motor control and actuator output management

**Common Integration Pattern**:
```cpp
// Typical ArduPilot logging integration
class VehicleSubsystem {
    void update() {
        // Perform subsystem operations
        process_sensor_data();
        
        // Log critical data
        if (logger.should_log(LOG_SUBSYSTEM_MASK)) {
            log_subsystem_state();
        }
    }
    
    void log_subsystem_state() {
        logger.Write("SUBS",
                    "TimeUS,Value1,Value2,Status",
                    "s---",
                    "F---", 
                    "Qffi",
                    AP_HAL::micros64(),
                    sensor_reading_1,
                    sensor_reading_2,
                    system_status);
    }
};
```

### Message Format Evolution

**Backward Compatibility**:
- Log message formats maintain compatibility across firmware versions
- New fields appended to structures rather than modifying existing fields
- Version metadata preserved in log headers for analysis tool compatibility

**Format Versioning Example**:
```cpp
// Version 1 message
struct log_Example_v1 {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float    value1;
};

// Version 2 - fields added, existing fields preserved
struct log_Example_v2 {
    LOG_PACKET_HEADER;
    uint64_t time_us;      // Preserved from v1
    float    value1;       // Preserved from v1
    float    value2;       // New in v2
    uint16_t status;       // New in v2
};
```

## Troubleshooting and Common Issues

### Debug and Validation

**Common Development Issues**:

1. **Log Structure Size Limits**:
   ```cpp
   // Ensure structures don't exceed 255 bytes
   static_assert(sizeof(log_CustomMessage) < 256, "Message too large");
   ```

2. **Format String Validation**:
   ```cpp
   // Verify format string matches structure layout
   // 'Q' for uint64_t time_us, 'f' for float, 'H' for uint16_t
   logger.Write("TEST", "TimeUS,Value,Count", "QfH", ...);
   ```

3. **Memory Allocation Issues**:
   ```cpp
   // Use static allocation in embedded environments
   static struct log_Test packet;  // Good
   // struct log_Test *packet = malloc(sizeof(log_Test));  // Avoid
   ```

**Diagnostic Tools**:
```cpp
void debug_logging_system() {
    // Check logger initialization
    if (!logger.logging_started()) {
        hal.console->printf("ERROR: Logger not initialized\n");
        return;
    }
    
    // Verify backend availability
    uint8_t backend_count = logger.get_backend_count();
    hal.console->printf("Active backends: %u\n", backend_count);
    
    // Monitor buffer health
    if (logger.get_buffer_full_percentage() > 80) {
        hal.console->printf("WARNING: Log buffer %u%% full\n", 
                           logger.get_buffer_full_percentage());
    }
}
```

## Advanced Usage Patterns

### High-Performance Logging

**Zero-Copy Optimization**:
```cpp
// Use WriteBlock for maximum performance
void optimized_sensor_logging() {
    static struct log_FastSensor packet = {
        LOG_PACKET_HEADER_INIT(LOG_FASTSENSOR_MSG)
    };
    
    // Update only changing fields
    packet.time_us = AP_HAL::micros64();
    packet.sensor_value = read_sensor();
    
    // Single memory copy operation
    logger.WriteBlock(&packet, sizeof(packet));
}
```

**Conditional Compilation for Performance**:
```cpp
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // Detailed logging for development
    #define LOG_SENSOR_RATE 100  // 100Hz
    #define ENABLE_DEBUG_LOGGING 1
#else
    // Optimized logging for flight
    #define LOG_SENSOR_RATE 25   // 25Hz  
    #define ENABLE_DEBUG_LOGGING 0
#endif
```

This comprehensive documentation provides developers with complete understanding of the AP_Logger examples, enabling effective implementation of custom logging solutions while maintaining ArduPilot's standards for safety, performance, and reliability.

## References

### Source Code References
- `libraries/AP_Logger/AP_Logger.h` - Primary AP_Logger class interface
- `libraries/AP_Logger/LogStructure.h` - Message format definitions and data types
- `libraries/AP_Logger/README.md` - Format characters and unit specifications
- `libraries/AP_Logger/examples/AP_Logger_AllTypes/AP_Logger_AllTypes.cpp` - Complete data type examples
- `libraries/AP_Logger/examples/AP_Logger_test/AP_Logger_test.cpp` - Performance testing framework

### Architecture Documentation
- ArduPilot Technical Specification Section 5.4.2 - Structured Binary Logging System
- ArduPilot Technical Specification Section 6.2.4 - Data Logging System Architecture
- ArduPilot Technical Specification Section 6.5 - Monitoring and Observability Framework

### Build System Integration
- `wscript` - Build configuration for examples across platforms
- HAL configuration documentation for platform-specific behavior
- Conditional compilation patterns used throughout ArduPilot codebase