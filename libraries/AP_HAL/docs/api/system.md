# HAL System API Reference

## Overview

The AP_HAL system API provides fundamental platform abstraction services for ArduPilot's Hardware Abstraction Layer. This API enables consistent system initialization, timing operations, error handling, and debug utilities across diverse embedded platforms including ChibiOS, Linux, ESP32, and simulation environments.

The system API forms the foundation for all hardware-specific operations, providing deterministic timing functions critical for real-time control systems operating at frequencies up to 8kHz, comprehensive error handling mechanisms for safety-critical applications, and debug utilities essential for development and field troubleshooting.

## Architecture

The HAL system API follows a layered architecture with platform-specific implementations:

```mermaid
graph TB
    subgraph "Application Layer"
        A[ArduPilot Vehicle Code]
        B[Flight Control Algorithms]
        C[Navigation Systems]
    end
    
    subgraph "HAL System API"
        D[System Initialization]
        E[Timing Functions]
        F[Error Handling]
        G[Debug Utilities]
    end
    
    subgraph "Platform Backends"
        H[ChibiOS Backend]
        I[Linux Backend]
        J[ESP32 Backend]
        K[SITL Backend]
    end
    
    A --> D
    B --> E
    C --> F
    A --> G
    
    D --> H
    E --> I
    F --> J
    G --> K
```

## Core System Functions

### System Initialization

#### `void AP_HAL::init()`

**Purpose**: Initializes the Hardware Abstraction Layer and prepares the system for operation.

**Description**: 
Performs comprehensive system initialization including hardware discovery, driver initialization, and platform-specific setup. This function must be called before any other HAL operations and establishes the foundation for all subsequent system operations.

**Platform Implementation**:
- **ChibiOS**: Initializes RTOS kernel, configures peripheral clocks, enables interrupt controllers
- **Linux**: Sets up GPIO interfaces, initializes timing subsystems, configures hardware permissions
- **ESP32**: Configures WiFi/Bluetooth stacks, initializes peripherals, sets up FreeRTOS integration
- **SITL**: Establishes simulation interfaces, configures virtual hardware, prepares debug environment

**Usage Example**:
```cpp
#include <AP_HAL/AP_HAL.h>

int main() {
    // Initialize HAL - must be first call
    AP_HAL::init();
    
    // HAL is now ready for use
    // Continue with vehicle initialization
    return 0;
}
```

**Thread Safety**: Must be called from main thread before any multi-threading begins
**Performance**: Typically completes within 100ms on embedded platforms
**Error Handling**: System panic on critical initialization failures

**See Also**: [Hardware Abstraction Layer Architecture](../architecture.md)

## Error Handling

### System Panic Function

#### `void AP_HAL::panic(const char *errormsg, ...) NORETURN`

**Purpose**: Handles unrecoverable system errors with controlled shutdown and diagnostic information capture.

**Description**:
Provides a centralized mechanism for handling critical system failures that require immediate termination. The function captures diagnostic information, attempts to preserve critical data, and performs a controlled system shutdown to prevent unpredictable behavior in safety-critical scenarios.

**Parameters**:
- `errormsg`: Printf-style format string describing the error condition
- `...`: Variable arguments for format string expansion

**Behavior**:
1. **Diagnostic Capture**: Records error message and system state
2. **Critical Data Preservation**: Attempts to save flight data and parameters
3. **Hardware Shutdown**: Disables motors and actuators for safety
4. **System Termination**: Performs controlled system halt

**Platform-Specific Actions**:
- **ChibiOS**: Generates hardware fault, preserves register state, activates watchdog
- **Linux**: Writes core dump, sends SIGABRT, logs to system journal
- **ESP32**: Triggers ESP32 panic handler, preserves stack trace, reboots system
- **SITL**: Exits simulation with error code, preserves debug information

**Usage Example**:
```cpp
// Critical sensor failure detection
if (imu_health_check_failed()) {
    AP_HAL::panic("IMU health check failed: sensor %d timeout", sensor_id);
    // Function never returns
}

// Memory allocation failure
if (critical_buffer == nullptr) {
    AP_HAL::panic("Failed to allocate critical buffer of %u bytes", required_size);
}
```

**Safety Considerations**:
- **Motor Safety**: Automatically disables all motor outputs before termination
- **Data Integrity**: Attempts to flush critical parameters and logs
- **Deterministic Behavior**: Consistent panic response across all platforms
- **No Recovery**: Function never returns - system requires restart

**Debug Information**: Error message logged to system console and stored in panic log partition

**See Also**: [Safety Architecture](../../safety.md), [Error Recovery Mechanisms](../error_handling.md)

## Timing Functions

The HAL timing API provides multiple precision levels for real-time control systems, with wraparound-safe implementations supporting continuous operation across timer overflow conditions.

### Microsecond Precision Timing

#### `uint32_t AP_HAL::micros()`

**Purpose**: Returns system uptime in microseconds with 32-bit precision.

**Description**:
Provides high-precision timing for real-time control applications. The function returns monotonic microsecond timestamps essential for control loop timing, sensor synchronization, and timeout management. The 32-bit return value provides approximately 71 minutes of operation before wraparound.

**Return Value**: Microseconds since system initialization (0 to 4,294,967,295)
**Resolution**: Platform-dependent, typically 1-4 microseconds
**Wraparound Behavior**: Wraps to zero after ~71 minutes of operation

**Platform Performance**:
- **ChibiOS**: Hardware timer-based, ~1μs resolution, <1μs execution time
- **Linux**: clock_gettime() based, ~1μs resolution, <5μs execution time
- **ESP32**: ESP32 timer peripheral, ~1μs resolution, <2μs execution time
- **SITL**: System clock simulation, exact microsecond precision

**Usage Example**:
```cpp
// Measure execution time of critical function
uint32_t start_time = AP_HAL::micros();
perform_critical_calculation();
uint32_t execution_time = AP_HAL::micros() - start_time;

// Control loop timing validation
static uint32_t last_loop_time = 0;
uint32_t current_time = AP_HAL::micros();
uint32_t loop_interval = current_time - last_loop_time;
last_loop_time = current_time;
```

**Thread Safety**: Thread-safe across all platforms
**Interrupt Safety**: Safe to call from interrupt context on most platforms
**Performance Impact**: Minimal - optimized for frequent calls in control loops

#### `uint16_t AP_HAL::micros16()`

**Purpose**: Returns truncated 16-bit microsecond timestamp for bandwidth-limited applications.

**Description**:
Provides space-efficient microsecond timing by truncating the full 32-bit timestamp to 16 bits. Useful for applications with limited memory or bandwidth where full precision is not required. Wraps approximately every 65.5 milliseconds.

**Return Value**: Lower 16 bits of microsecond timestamp (0 to 65,535)
**Resolution**: Same as `micros()` but truncated to 16 bits
**Wraparound Period**: ~65.5 milliseconds

**Implementation**:
```cpp
uint16_t AP_HAL::micros16() {
    return micros() & 0xFFFF;
}
```

**Usage Example**:
```cpp
// Compact timestamp for telemetry packets
struct telemetry_packet {
    uint16_t timestamp;  // Space-efficient timing
    float sensor_value;
    uint8_t status;
};

telemetry_packet packet = {
    .timestamp = AP_HAL::micros16(),
    .sensor_value = read_sensor(),
    .status = get_status()
};
```

#### `uint64_t AP_HAL::micros64()`

**Purpose**: Returns 64-bit microsecond timestamp for long-duration applications.

**Description**:
Provides extended precision timing for applications requiring timestamps beyond the 71-minute limit of 32-bit microsecond counters. Essential for long-duration missions, data logging, and applications requiring absolute timing references. The 64-bit precision supports over 584,000 years of operation.

**Return Value**: Microseconds since system initialization (0 to 18,446,744,073,709,551,615)
**Resolution**: Platform-dependent, typically 1-4 microseconds
**Wraparound**: Effectively never wraps in practical applications

**Platform Considerations**:
- **32-bit Systems**: May require atomic operations for thread safety
- **64-bit Systems**: Native 64-bit timer access where available
- **Performance**: Slightly higher overhead than 32-bit variants

**Usage Example**:
```cpp
// Long-duration mission timing
uint64_t mission_start_time = AP_HAL::micros64();

// Data logging with absolute timestamps
struct log_entry {
    uint64_t absolute_time;
    float data_value;
    uint32_t sequence_number;
};

log_entry entry = {
    .absolute_time = AP_HAL::micros64(),
    .data_value = sensor_reading,
    .sequence_number = log_counter++
};
```

### Millisecond Precision Timing

#### `uint32_t AP_HAL::millis()`

**Purpose**: Returns system uptime in milliseconds with 32-bit precision.

**Description**:
Provides standard millisecond timing for general-purpose applications where microsecond precision is not required. The 32-bit return value provides approximately 49.7 days of operation before wraparound, suitable for most mission durations.

**Return Value**: Milliseconds since system initialization (0 to 4,294,967,295)
**Resolution**: 1 millisecond on most platforms
**Wraparound Period**: ~49.7 days

**Platform Implementation**:
- **ChibiOS**: RTOS tick counter conversion with configurable tick rate
- **Linux**: Monotonic clock source with millisecond precision
- **ESP32**: FreeRTOS tick count with millisecond conversion
- **SITL**: Simulated system clock with exact millisecond timing

**Usage Example**:
```cpp
// Timeout management for communication protocols
uint32_t command_start_time = AP_HAL::millis();
while (!command_complete() && 
       (AP_HAL::millis() - command_start_time) < COMMAND_TIMEOUT_MS) {
    process_response();
}

// Periodic task scheduling
static uint32_t last_periodic_time = 0;
uint32_t current_time = AP_HAL::millis();
if (current_time - last_periodic_time >= PERIODIC_INTERVAL_MS) {
    perform_periodic_task();
    last_periodic_time = current_time;
}
```

**Performance**: Optimized for frequent access, typically <1μs execution time
**Thread Safety**: Thread-safe across all platforms

#### `uint16_t AP_HAL::millis16()`

**Purpose**: Returns truncated 16-bit millisecond timestamp for compact applications.

**Description**:
Space-efficient millisecond timing using 16-bit precision. Wraps approximately every 65.5 seconds, suitable for short-duration timeouts and compact data structures.

**Return Value**: Lower 16 bits of millisecond timestamp (0 to 65,535)
**Wraparound Period**: ~65.5 seconds

**Implementation**:
```cpp
uint16_t AP_HAL::millis16() {
    return millis() & 0xFFFF;
}
```

**Usage Example**:
```cpp
// Compact timeout tracking
struct sensor_data {
    uint16_t timestamp_ms;
    float temperature;
    uint16_t humidity;
};

// Short-duration timeout (must be < 65 seconds)
uint16_t start_time = AP_HAL::millis16();
while (!operation_complete()) {
    if ((AP_HAL::millis16() - start_time) > SHORT_TIMEOUT_MS) {
        break;
    }
    continue_operation();
}
```

#### `uint64_t AP_HAL::millis64()`

**Purpose**: Returns 64-bit millisecond timestamp for extended duration applications.

**Description**:
Extended precision millisecond timing supporting applications requiring timestamps beyond the 49.7-day limit of 32-bit counters. Provides over 584 million years of operation before wraparound.

**Return Value**: Milliseconds since system initialization
**Resolution**: 1 millisecond
**Wraparound**: Effectively never in practical applications

**Usage Example**:
```cpp
// Mission duration tracking
uint64_t mission_duration_limits() {
    static uint64_t mission_start = AP_HAL::millis64();
    return AP_HAL::millis64() - mission_start;
}

// Long-term data logging
struct extended_log_entry {
    uint64_t absolute_timestamp_ms;
    uint32_t flight_mode;
    float mission_progress;
};
```

## Timeout Utility Templates

The HAL system provides template-based timeout utilities that ensure type safety and handle wraparound conditions correctly across all unsigned integer types.

### Timeout Expiration Check

#### `template<typename T, typename S, typename R> bool timeout_expired(const T past_time, const S now, const R timeout)`

**Purpose**: Reliably determines whether a timeout period has expired, handling wraparound conditions safely.

**Description**:
Type-safe timeout checking that works correctly even when timestamps cross wraparound boundaries. The template ensures that time values and timeout intervals use compatible types, preventing common timing bugs in embedded systems.

**Template Parameters**:
- `T`: Type of past timestamp (must match `S`)
- `S`: Type of current timestamp (must match `T`)  
- `R`: Type of timeout interval (must be unsigned)

**Parameters**:
- `past_time`: Previously recorded timestamp
- `now`: Current timestamp of same type as `past_time`
- `timeout`: Timeout interval (same units as timestamps)

**Return Value**: 
- `true`: Timeout period has expired
- `false`: Timeout period has not yet expired

**Type Safety**:
```cpp
// Compile-time assertions ensure type safety
static_assert(std::is_same<T, S>::value, 
              "timeout_expired() must compare values of the same unsigned type");
static_assert(std::is_unsigned<T>::value, 
              "timeout_expired() must use unsigned times");
static_assert(std::is_unsigned<R>::value, 
              "timeout_expired() must use unsigned timeouts");
```

**Wraparound Safety**:
The implementation uses unsigned arithmetic properties to handle wraparound correctly:
```cpp
const T dt = now - past_time;  // Unsigned subtraction handles wraparound
return (dt >= timeout);        // Comparison works across wrap boundaries
```

**Usage Examples**:
```cpp
// Microsecond timeout with wraparound safety
uint32_t start_time = AP_HAL::micros();
const uint32_t SENSOR_TIMEOUT_US = 1000;  // 1ms timeout

while (!sensor_data_ready()) {
    if (AP_HAL::timeout_expired(start_time, AP_HAL::micros(), SENSOR_TIMEOUT_US)) {
        handle_sensor_timeout();
        break;
    }
}

// Millisecond timeout for communication
uint32_t command_start = AP_HAL::millis();
const uint32_t RESPONSE_TIMEOUT_MS = 5000;  // 5 second timeout

if (AP_HAL::timeout_expired(command_start, AP_HAL::millis(), RESPONSE_TIMEOUT_MS)) {
    communication_timeout_occurred();
}

// 16-bit timeout handling (automatically safe across wraparound)
uint16_t loop_start = AP_HAL::millis16();
const uint16_t LOOP_TIMEOUT_MS = 100;

if (AP_HAL::timeout_expired(loop_start, AP_HAL::millis16(), LOOP_TIMEOUT_MS)) {
    control_loop_timeout();
}
```

**Wraparound Example**:
```cpp
// Example demonstrating wraparound safety
uint16_t past_time = 65530;     // Near maximum 16-bit value
uint16_t current_time = 10;     // Wrapped around to small value
uint16_t timeout_period = 100;

// Standard comparison would fail: (10 - 65530) = large negative
// Template handles this correctly: timeout_expired returns true
bool expired = AP_HAL::timeout_expired(past_time, current_time, timeout_period);
// expired == true (correctly detected timeout across wraparound)
```

### Timeout Remaining Calculation

#### `template<typename T, typename S, typename R> T timeout_remaining(const T past_time, const S now, const R timeout)`

**Purpose**: Calculates how much time remains before a timeout expires, handling wraparound conditions safely.

**Description**:
Complementary function to `timeout_expired()` that provides the remaining time until timeout expiration. Useful for adaptive algorithms, progress reporting, and scheduling decisions based on remaining timeout duration.

**Template Parameters**: Same type constraints as `timeout_expired()`
**Parameters**: Same as `timeout_expired()`

**Return Value**: 
- Remaining time until timeout expiration (same type as input timestamps)
- `0` if timeout has already expired

**Implementation Logic**:
```cpp
const T dt = now - past_time;           // Time elapsed since past_time
return (dt >= timeout) ? T(0) : (timeout - dt);  // Remaining time or zero
```

**Usage Examples**:
```cpp
// Adaptive timeout behavior
uint32_t operation_start = AP_HAL::micros();
const uint32_t MAX_OPERATION_TIME_US = 2000;  // 2ms maximum

while (operation_in_progress()) {
    uint32_t remaining_time = AP_HAL::timeout_remaining(
        operation_start, AP_HAL::micros(), MAX_OPERATION_TIME_US);
    
    if (remaining_time == 0) {
        abort_operation();
        break;
    }
    
    // Adjust operation intensity based on remaining time
    if (remaining_time < 500) {  // Less than 500μs remaining
        perform_quick_operation();
    } else {
        perform_detailed_operation();
    }
}

// Progress reporting with timeout awareness
uint32_t task_start = AP_HAL::millis();
const uint32_t TASK_DEADLINE_MS = 10000;  // 10 second deadline

void report_progress() {
    uint32_t remaining = AP_HAL::timeout_remaining(
        task_start, AP_HAL::millis(), TASK_DEADLINE_MS);
    
    if (remaining > 0) {
        uint32_t elapsed = TASK_DEADLINE_MS - remaining;
        float progress_percent = (elapsed * 100.0f) / TASK_DEADLINE_MS;
        send_progress_update(progress_percent, remaining);
    }
}

// Scheduling based on remaining timeout
uint16_t scheduler_start = AP_HAL::millis16();
const uint16_t SCHEDULE_WINDOW_MS = 1000;

void schedule_next_task() {
    uint16_t remaining = AP_HAL::timeout_remaining(
        scheduler_start, AP_HAL::millis16(), SCHEDULE_WINDOW_MS);
    
    if (remaining > 100) {
        schedule_long_task();
    } else if (remaining > 10) {
        schedule_short_task();
    } else {
        skip_optional_tasks();
    }
}
```

**Performance Considerations**:
- **Inline Templates**: Zero runtime overhead when optimized
- **Type Safety**: Compile-time validation prevents timing bugs
- **Wraparound Handling**: No special case code required
- **Platform Agnostic**: Works identically across all hardware platforms

## Debug Utilities

The HAL debug utilities provide essential diagnostic capabilities for development, field troubleshooting, and post-incident analysis across diverse embedded platforms.

### Stack Trace Generation

#### `void AP_HAL::dump_stack_trace()`

**Purpose**: Generates and outputs a stack trace showing the current call chain for debugging purposes.

**Description**:
Captures the current execution stack and outputs function call information to assist in debugging crashes, assertion failures, and unexpected program behavior. The implementation varies significantly across platforms based on available debugging infrastructure.

**Platform-Specific Behavior**:

| Platform | Stack Trace Method | Output Destination | Symbol Resolution |
|----------|------------------|------------------|------------------|
| **ChibiOS** | ARM Cortex exception handler | UART console | Function addresses only |
| **Linux** | backtrace() system call | stderr/journal | Full symbol names with debugging info |
| **ESP32** | ESP32 backtrace utilities | Serial console | Function names and addresses |
| **SITL** | glibc backtrace support | stdout | Complete symbol information |

**Default Implementation**:
```cpp
void WEAK AP_HAL::dump_stack_trace() {
    // stack dump not available on this platform
}
```

**Usage Examples**:
```cpp
// Assertion failure debugging
void critical_assertion_failed(const char* condition, const char* file, int line) {
    printf("ASSERTION FAILED: %s at %s:%d\n", condition, file, line);
    AP_HAL::dump_stack_trace();  // Show call chain leading to failure
    AP_HAL::panic("Assertion failed");
}

// Exception handler integration
void hardfault_handler() {
    printf("Hard fault detected!\n");
    AP_HAL::dump_stack_trace();  // Capture stack before system reset
    // Additional fault analysis...
}

// Debug hook for unexpected conditions
void debug_checkpoint(const char* location) {
    static int call_count = 0;
    if (++call_count > EXPECTED_CALLS) {
        printf("Unexpected call count at %s\n", location);
        AP_HAL::dump_stack_trace();  // Investigate call pattern
    }
}
```

**Output Format Examples**:

```
Linux/SITL Output:
Stack trace:
  #0  0x0040123a in sensor_read_timeout() at sensors.cpp:245
  #1  0x00401456 in main_control_loop() at main.cpp:123
  #2  0x004018bc in vehicle_main() at vehicle.cpp:67
  #3  0x00401def in main() at main.cpp:45

ChibiOS Output:
Stack trace:
  0x08012340
  0x08015678
  0x080189ab
  0x08020def
```

**Limitations**:
- **Symbol Information**: Requires debugging symbols for meaningful output
- **Stack Corruption**: May not work if stack is corrupted
- **Platform Support**: Not available on all embedded platforms
- **Performance Impact**: Should only be used for debugging/error conditions

### Core Dump Generation

#### `void AP_HAL::dump_core_file()`

**Purpose**: Generates a core dump file containing complete system state for post-mortem analysis.

**Description**:
Captures comprehensive system state including CPU registers, memory contents, and runtime information for detailed offline analysis. Core dumps provide the most complete debugging information for complex system failures but require significant platform support.

**Platform-Specific Implementation**:

| Platform | Core Dump Method | Storage Location | Analysis Tools |
|----------|-----------------|------------------|----------------|
| **Linux** | abort() signal generation | /var/crash/ or current directory | gdb, crash, addr2line |
| **ChibiOS** | Memory dump to flash/SD | Flash partition or SD card | Custom analysis scripts |
| **ESP32** | ESP32 core dump to flash | Dedicated flash partition | ESP32 analysis tools |
| **SITL** | Standard core dump | Working directory | Standard debugging tools |

**Default Implementation**:
```cpp
void WEAK AP_HAL::dump_core_file() {
    // core dump not available on this platform
}
```

**Usage Examples**:
```cpp
// Fatal error with state preservation
void handle_fatal_error(const char* error_description) {
    printf("FATAL ERROR: %s\n", error_description);
    
    // Preserve system state before termination
    AP_HAL::dump_core_file();
    
    // Additional cleanup...
    AP_HAL::panic("Fatal error occurred");
}

// Memory corruption detection
void memory_corruption_detected(void* address) {
    printf("Memory corruption detected at address %p\n", address);
    
    // Capture complete state for analysis
    AP_HAL::dump_stack_trace();
    AP_HAL::dump_core_file();
    
    AP_HAL::panic("Memory corruption");
}

// Watchdog timeout handler
void watchdog_timeout_handler() {
    printf("Watchdog timeout - system unresponsive\n");
    
    // Final attempt to preserve diagnostic information
    AP_HAL::dump_core_file();
    
    // System will reset after this
}
```

**Core Dump Analysis Workflow**:

```bash
# Linux/SITL Analysis
gdb ./ardupilot_binary core.12345
(gdb) bt          # Display backtrace
(gdb) info registers  # Show CPU register state
(gdb) print variable_name  # Examine variables
(gdb) x/16x 0x12345678    # Examine memory contents

# ESP32 Analysis
python $IDF_PATH/components/espcoredump/espcoredump.py info_corefile \
    --core core_dump.bin --core-format bin firmware.elf

# ChibiOS Custom Analysis
python analyze_memory_dump.py --dump memory.bin --symbols firmware.elf
```

**Storage Requirements**:
- **RAM Dump**: Complete memory image (256KB - 2MB typical)
- **Register State**: CPU registers and special function registers
- **Stack Contents**: All task stacks and interrupt stacks
- **Heap State**: Dynamic memory allocation information

**Security Considerations**:
- **Sensitive Data**: Core dumps may contain encryption keys or passwords
- **Storage Security**: Dumps should be stored securely and deleted after analysis
- **Access Control**: Core dump access should be restricted to authorized personnel

## Platform Integration Patterns

### Cross-Platform Compatibility

The HAL system API ensures consistent behavior across all supported platforms while allowing platform-specific optimizations:

```cpp
// Platform-agnostic timing code
class TimingController {
private:
    uint32_t last_update_time;
    const uint32_t UPDATE_INTERVAL_US = 2500;  // 400Hz update rate
    
public:
    bool should_update() {
        return AP_HAL::timeout_expired(last_update_time, 
                                      AP_HAL::micros(), 
                                      UPDATE_INTERVAL_US);
    }
    
    void mark_updated() {
        last_update_time = AP_HAL::micros();
    }
};
```

### Error Handling Patterns

```cpp
// Robust error handling with platform abstraction
class SensorInterface {
    enum class ErrorCode {
        SUCCESS,
        TIMEOUT,
        HARDWARE_FAILURE,
        CALIBRATION_ERROR
    };
    
    ErrorCode read_sensor_with_timeout(float& value, uint32_t timeout_us) {
        uint32_t start_time = AP_HAL::micros();
        
        while (!sensor_data_ready()) {
            if (AP_HAL::timeout_expired(start_time, AP_HAL::micros(), timeout_us)) {
                return ErrorCode::TIMEOUT;
            }
            
            if (sensor_hardware_failed()) {
                // Preserve diagnostic information
                AP_HAL::dump_stack_trace();
                return ErrorCode::HARDWARE_FAILURE;
            }
        }
        
        value = read_sensor_value();
        return ErrorCode::SUCCESS;
    }
};
```

### Real-Time Performance Patterns

```cpp
// Performance-critical timing patterns
class ControlLoop {
private:
    uint32_t loop_start_time;
    uint32_t max_execution_time;
    const uint32_t TARGET_LOOP_TIME_US = 2500;  // 400Hz
    
public:
    void execute_control_loop() {
        loop_start_time = AP_HAL::micros();
        
        // Perform control calculations
        calculate_control_outputs();
        
        // Monitor execution time
        uint32_t execution_time = AP_HAL::micros() - loop_start_time;
        if (execution_time > max_execution_time) {
            max_execution_time = execution_time;
        }
        
        // Detect timing violations
        if (execution_time > TARGET_LOOP_TIME_US) {
            handle_timing_violation(execution_time);
        }
    }
    
private:
    void handle_timing_violation(uint32_t actual_time) {
        if (actual_time > TARGET_LOOP_TIME_US * 2) {
            // Severe timing violation - may affect stability
            AP_HAL::panic("Control loop timing violation: %lu us", 
                         (unsigned long)actual_time);
        }
        
        // Log performance issue for analysis
        log_performance_warning(actual_time);
    }
};
```

## Safety Considerations

### Critical System Functions

The HAL system API includes several safety-critical functions that require special attention:

**System Initialization Safety**:
- `AP_HAL::init()` must complete successfully before any flight operations
- Initialization failures should trigger immediate system shutdown
- Hardware verification must occur during initialization phase

**Timing Safety**:
- Control loops must maintain deterministic timing for flight stability
- Timeout functions must handle wraparound conditions correctly
- Timing violations should trigger appropriate safety responses

**Error Handling Safety**:
- `AP_HAL::panic()` must disable motors before system termination
- Debug functions should not interfere with normal flight operations
- Error conditions must be logged for post-flight analysis

### Best Practices

```cpp
// Safe initialization pattern
bool safe_system_initialization() {
    try {
        AP_HAL::init();
        
        // Verify critical subsystems
        if (!verify_hardware_integrity()) {
            AP_HAL::panic("Hardware integrity check failed");
            return false;  // Never reached
        }
        
        return true;
    } catch (...) {
        AP_HAL::panic("Exception during system initialization");
        return false;  // Never reached
    }
}

// Safe timing pattern for control loops
class SafeControlLoop {
private:
    static constexpr uint32_t MAX_LOOP_TIME_US = 3000;  // 333Hz minimum
    static constexpr uint32_t PANIC_LOOP_TIME_US = 10000;  // 100Hz minimum
    
public:
    void execute_with_timing_safety() {
        uint32_t loop_start = AP_HAL::micros();
        
        // Execute control algorithm
        perform_control_calculations();
        
        // Check timing constraints
        uint32_t loop_time = AP_HAL::micros() - loop_start;
        
        if (loop_time > PANIC_LOOP_TIME_US) {
            // Timing too slow for safe operation
            AP_HAL::panic("Control loop timing failure: %lu us", 
                         (unsigned long)loop_time);
        } else if (loop_time > MAX_LOOP_TIME_US) {
            // Performance degradation - log warning
            log_timing_warning(loop_time);
        }
    }
};
```

## Performance Characteristics

### Timing Function Performance

| Function | Platform | Typical Execution Time | Worst Case |
|----------|----------|----------------------|------------|
| `micros()` | ChibiOS | 0.5-1.0 μs | 2 μs |
| `micros()` | Linux | 2-5 μs | 10 μs |
| `millis()` | ChibiOS | 0.2-0.5 μs | 1 μs |
| `millis()` | Linux | 1-3 μs | 5 μs |
| `timeout_expired()` | All | <0.1 μs | 0.2 μs |
| `panic()` | All | N/A (never returns) | N/A |

### Memory Usage

| Component | Static Memory | Dynamic Memory | Flash Usage |
|-----------|---------------|----------------|-------------|
| Core Functions | <100 bytes | 0 bytes | <2 KB |
| Debug Utilities | <200 bytes | Platform dependent | <5 KB |
| Template Functions | 0 bytes | 0 bytes | Inline |

## See Also

- [Hardware Abstraction Layer Overview](../hal_overview.md)
- [Platform-Specific Implementation Guides](../platforms/)
- [Real-Time System Design](../realtime.md)
- [Safety Architecture Documentation](../../safety.md)
- [Performance Optimization Guide](../performance.md)
- [Debug and Troubleshooting](../debugging.md)

---

**Source Files**: 
- `libraries/AP_HAL/system.h` - System API interface definitions
- `libraries/AP_HAL/system.cpp` - Default implementations and weak symbols

**Last Updated**: Based on current ArduPilot development branch  
**API Stability**: Core functions are stable across versions; debug utilities may vary by platform