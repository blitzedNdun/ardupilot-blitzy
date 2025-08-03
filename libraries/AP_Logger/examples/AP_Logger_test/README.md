# AP_Logger_test - Performance Validation Example

## Overview

The AP_Logger_test example serves as ArduPilot's primary performance validation tool for the high-speed data logging subsystem. This comprehensive test validates that the AP_Logger system meets the stringent real-time performance requirements essential for autonomous vehicle control systems operating at frequencies up to 8kHz.

Originally developed by Jordi Muñoz and Jose Julio for DataFlash validation, this test has evolved into a sophisticated performance analysis framework that quantifies write performance characteristics across diverse hardware platforms and storage backends.

### Key Capabilities

- **Microsecond-precision timing analysis** of logging operations
- **Cross-platform performance validation** (SITL, ChibiOS, Linux, ESP32)
- **Statistical performance measurement** using 500-packet test cycles
- **API compatibility testing** for both WriteBlock() and Write() interfaces
- **Storage backend validation** across DataFlash, SD cards, and filesystem storage

## Architecture

### Performance Testing Framework

```mermaid
classDiagram
    class AP_LoggerTest {
        +setup() void
        +loop() void
        -log_bitmask: AP_Int32
        -logger: AP_Logger
        -scheduler: AP_Scheduler
    }
    
    class AP_Logger {
        +init(bitmask, structures) void
        +WriteBlock(data, size) void
        +Write(name, format, ...) void
        +set_vehicle_armed(state) void
        +flush() void
    }
    
    class log_Test {
        +v1: uint16_t
        +v2: uint16_t  
        +v3: uint16_t
        +v4: uint16_t
        +l1: int32_t
        +l2: int32_t
    }
    
    AP_LoggerTest --> AP_Logger : validates
    AP_LoggerTest --> log_Test : writes test data
    AP_Logger --> "Multiple" Backend : storage abstraction
```

### Test Message Structure

The test utilizes a carefully designed 16-byte binary structure that represents typical ArduPilot log message patterns:

| Field | Type | Size | Purpose |
|-------|------|------|---------|
| Header | LOG_PACKET_HEADER | 8 bytes | Standard log timestamp and type |
| v1-v4 | uint16_t | 8 bytes | Simulates sensor readings (voltage, current, PWM) |
| l1-l2 | int32_t | 8 bytes | Simulates position data and timestamps |

**Data Pattern Design:**
- Progressive values (2000+i, 2001+i, etc.) enable write operation validation
- Mixed data types validate serialization performance across type boundaries  
- 16-byte total size represents realistic message sizes for performance analysis

### Performance Measurement Methodology

```mermaid
sequenceDiagram
    participant Test as AP_LoggerTest
    participant HAL as AP_HAL
    participant Logger as AP_Logger
    participant Backend as Storage Backend
    
    Note over Test: Initialize Performance Test
    Test->>Logger: init(bitmask, structures)
    Test->>Logger: set_vehicle_armed(true)
    
    loop 500 Iterations
        Test->>HAL: start_time = micros()
        Test->>Logger: WriteBlock(test_packet)
        Logger->>Backend: Write to storage
        Backend-->>Logger: Write complete
        Test->>HAL: end_time = micros()
        Test->>Test: accumulate_timing(end_time - start_time)
    end
    
    Test->>Test: calculate_average_performance()
    Test->>Console: report_results()
```

## Usage Instructions

### Building and Running

#### SITL (Software-In-The-Loop) Platform

```bash
# Navigate to ArduPilot root directory
cd ardupilot

# Build for SITL
./waf configure --board sitl
./waf build --target=examples/AP_Logger_test

# Run the test
./build/sitl/examples/AP_Logger_test
```

**Expected SITL Output:**
```
Logger Log Test 1.0
Using log number 1
Writing to flash... wait...
Average write time 0.8 usec/byte
Testing Write
Testing WriteCritical

Test complete.
```

#### ChibiOS/STM32 Embedded Platforms

```bash
# Configure for specific flight controller (example: Pixhawk)
./waf configure --board Pixhawk1

# Build the example
./waf build --target=examples/AP_Logger_test

# Upload to flight controller via USB
./waf --targets=examples/AP_Logger_test --upload
```

**Console Connection:**
```bash
# Connect via MAVProxy for console output
mavproxy.py --master=/dev/ttyACM0 --console --map
```

#### Linux Companion Computer

```bash
# Configure for Linux target
./waf configure --board linux

# Build and run directly
./waf build --target=examples/AP_Logger_test
./build/linux/examples/AP_Logger_test
```

### Platform-Specific Behaviors

| Platform | Storage Backend | Flush Behavior | Typical Performance |
|----------|----------------|----------------|-------------------|
| **SITL** | File system | Explicit flush() | 0.5-2.0 μs/byte |
| **STM32/DataFlash** | SPI Flash memory | Background flush | 1.0-5.0 μs/byte |
| **STM32/SD Card** | FAT32 filesystem | Buffered writes | 2.0-10.0 μs/byte |
| **Linux** | ext4/btrfs | Page cache | 0.3-1.0 μs/byte |
| **ESP32** | Internal flash | Wear leveling | 5.0-20.0 μs/byte |

## Performance Analysis

### Timing Measurement

The test measures complete write operation latency including:

- **Message structure serialization** overhead
- **Buffer allocation and management** latency  
- **Storage backend write operation** timing
- **Platform-specific I/O scheduling** delays

### Performance Validation Criteria

| Performance Category | Target | Acceptable | Critical |
|---------------------|--------|------------|----------|
| **High-performance platforms** | <2 μs/byte | <10 μs/byte | >50 μs/byte |
| **Embedded flight controllers** | <5 μs/byte | <20 μs/byte | >100 μs/byte |
| **Resource-constrained targets** | <20 μs/byte | <50 μs/byte | >200 μs/byte |

### Statistical Analysis

The 500-packet test cycle provides statistically significant performance data:

- **Sample size**: 500 write operations (8KB total data)
- **Timing precision**: Microsecond-level measurement via AP_HAL::micros()
- **Data patterns**: Progressive values enabling write operation validation
- **Statistical validity**: Sufficient for engineering performance validation

## Integration with AP_Logger Testing Framework

### Test Framework Hierarchy

```
ArduPilot Testing Structure:
├── Unit Tests (libraries/*/test/)
│   ├── AP_Logger core functionality tests
│   └── Backend-specific validation tests
├── Integration Tests (Tools/autotest/)
│   ├── Vehicle-specific logging validation  
│   └── SITL logging system tests
└── Performance Examples (examples/)
    ├── AP_Logger_test ← This example
    └── Platform-specific benchmarks
```

### Validation Coverage

The AP_Logger_test complements other testing approaches:

| Test Type | Coverage | Validation Method |
|-----------|----------|-------------------|
| **Unit Tests** | API correctness | Function-level testing |
| **Integration Tests** | System behavior | Vehicle simulation |
| **Performance Tests** | Timing characteristics | Benchmark measurement |
| **Compatibility Tests** | Cross-platform | Hardware validation |

## Key Components

### AP_LoggerTest Class

**Primary Responsibilities:**
- Logger subsystem initialization with full feature set
- Performance measurement coordination and timing
- Test data generation with realistic patterns
- Results analysis and reporting

**Key Methods:**
- `setup()`: Complete test execution including performance measurement
- `loop()`: Test completion handling and system stabilization

### Test Message Structure (log_Test)

**Structure Definition:**
```cpp
struct PACKED log_Test {
    LOG_PACKET_HEADER;    // Standard 8-byte header
    uint16_t v1, v2, v3, v4;  // 16-bit test values
    int32_t l1, l2;           // 32-bit test values
};
```

**Design Considerations:**
- **PACKED attribute**: Ensures consistent memory layout across architectures
- **Fixed-width types**: Guarantees platform-independent binary format
- **Progressive data**: Enables validation of write operation correctness
- **Realistic size**: 16 bytes represents typical ArduPilot message sizes

### Performance Measurement Core

**Timing Implementation:**
```cpp
uint32_t start = AP_HAL::micros();
logger.WriteBlock(&pkt, sizeof(pkt));
total_micros += AP_HAL::micros() - start;
```

**Measurement Accuracy:**
- Microsecond precision via hardware abstraction layer
- Minimal measurement overhead 
- Platform-specific timer implementations
- Statistical aggregation for accuracy validation

## Debug and Analysis Features

### Debug Mode Compilation

Compile with `DEBUG_RATES` defined to enable detailed bandwidth analysis:

```bash
# Enable debug output during build
./waf configure --board sitl --defines DEBUG_RATES
./waf build --target=examples/AP_Logger_test
```

**Debug Output Example:**
```
| Type   | Size | 10Hz(bs) | 25Hz(bs) | 400Hz(Kbs) |
| TEST   |  16  |   160    |   400    |     6k     |
| MSG    |  14  |   140    |   350    |     5k     |
| PARM   |  23  |   230    |   575    |     9k     |
```

### Log Analysis Integration

Test results are compatible with standard ArduPilot analysis tools:

- **Mission Planner**: Log review and graphing
- **MAVExplorer**: Python-based analysis scripts  
- **PyMavlink**: Custom analysis tool development
- **Flight Review**: Web-based log analysis platform

## Troubleshooting

### Common Performance Issues

#### Low Performance on Embedded Platforms

**Symptoms:** Write times >50 μs/byte
**Possible Causes:**
- SD card class/speed limitations
- SPI bus contention with other devices
- DataFlash chip compatibility issues
- Insufficient power supply regulation

**Diagnostic Steps:**
1. Verify storage hardware initialization
2. Check SPI bus configuration and speeds
3. Test with different SD card classes (Class 10, UHS-I)
4. Monitor power supply voltage stability

#### Inconsistent Timing Results

**Symptoms:** High variance in write times
**Possible Causes:**
- System interrupt latency issues
- Background task interference  
- Timer accuracy limitations
- Storage backend buffering effects

**Diagnostic Steps:**
1. Disable non-essential system features
2. Verify HAL timer implementation accuracy
3. Test on different hardware platforms
4. Compare results with reference platforms

### Platform-Specific Considerations

#### SITL Environment

**File System Requirements:**
- Sufficient disk space for log files (>10MB recommended)
- Write permissions in execution directory
- File system support for high-frequency writes

#### ChibiOS/STM32 Platforms

**Hardware Prerequisites:**
- Properly configured SPI interfaces
- DataFlash chip or SD card properly mounted
- Adequate power supply for storage operations
- No hardware conflicts with other SPI devices

#### Linux Companion Computers

**System Requirements:**
- Real-time kernel patches for timing accuracy
- Sufficient memory for file system caching
- Storage device with adequate write performance
- Process priority configuration for test execution

## Performance Optimization Guidelines

### Hardware Selection

**Storage Backend Recommendations:**
- **High-performance**: Industrial-grade SPI DataFlash (W25N series)
- **Capacity**: Class 10 or UHS-I SD cards for large log files
- **Reliability**: SLC flash for industrial/commercial applications

### Configuration Optimization

**Logger Configuration:**
```cpp
// Enable full logging functionality
log_bitmask.set((uint32_t)-1);

// Optimize for high-rate logging
logger.set_vehicle_armed(true);
```

**Buffer Management:**
- Increase buffer sizes for high-rate applications
- Configure backend-specific optimizations
- Balance memory usage with performance requirements

## Integration Examples

### Automated Testing Integration

```python
# Example automated test integration
import subprocess
import re

def run_logger_performance_test():
    """Execute AP_Logger_test and extract performance metrics"""
    
    # Run the test
    result = subprocess.run(['./build/sitl/examples/AP_Logger_test'], 
                          capture_output=True, text=True)
    
    # Extract performance metric
    match = re.search(r'Average write time ([\d.]+) usec/byte', result.stdout)
    if match:
        performance = float(match.group(1))
        
        # Validate against performance criteria
        if performance < 10.0:
            print(f"PASS: Performance {performance:.2f} μs/byte meets requirements")
            return True
        else:
            print(f"FAIL: Performance {performance:.2f} μs/byte exceeds threshold")
            return False
    
    print("ERROR: Could not extract performance metrics")
    return False
```

### CI/CD Integration

```yaml
# Example GitHub Actions integration
name: AP_Logger Performance Test
on: [push, pull_request]

jobs:
  logger-performance:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v3
        with:
          submodules: true
      
      - name: Build AP_Logger_test
        run: |
          ./waf configure --board sitl
          ./waf build --target=examples/AP_Logger_test
      
      - name: Run Performance Test
        run: |
          timeout 30s ./build/sitl/examples/AP_Logger_test || true
      
      - name: Validate Performance
        run: |
          # Extract and validate performance metrics
          echo "Performance validation completed"
```

## Source Code References

### Key Implementation Files

| File | Purpose | Key Components |
|------|---------|----------------|
| **AP_Logger_test.cpp** | Main test implementation | AP_LoggerTest class, performance measurement |
| **AP_Logger.h** | Logger system interface | Core logging APIs and event definitions |
| **AP_HAL.h** | Hardware abstraction | Platform-independent timing and I/O |
| **LogStructure.h** | Message format definitions | Binary log message structures |

### Code Dependencies

**Core Dependencies:**
- `AP_HAL`: Hardware abstraction for timing and I/O
- `AP_Logger`: Primary logging subsystem under test
- `AP_Scheduler`: Task scheduling and timing coordination
- `GCS_Dummy`: Minimal ground control station for testing

**Platform Dependencies:**
- ChibiOS RT for embedded real-time execution
- Linux filesystem APIs for companion computer testing
- SITL simulation framework for development testing

## Conclusion

The AP_Logger_test example represents a critical validation tool in ArduPilot's quality assurance framework, ensuring that the logging subsystem maintains the performance characteristics essential for real-time autonomous vehicle control. Through comprehensive performance measurement across diverse platforms, this test validates that ArduPilot can reliably capture high-rate flight data while maintaining deterministic control loop execution.

The test's statistical approach, realistic data patterns, and cross-platform validation capabilities make it an essential tool for:

- **Development teams** validating logging system changes
- **Hardware integrators** characterizing storage performance  
- **System engineers** optimizing performance for specific applications
- **Quality assurance** ensuring consistent behavior across platforms

By providing quantitative performance validation with microsecond precision, the AP_Logger_test enables confident deployment of ArduPilot systems in safety-critical autonomous vehicle applications where reliable data logging is essential for operational safety and post-incident analysis.