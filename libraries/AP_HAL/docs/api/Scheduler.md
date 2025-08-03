# AP_HAL::Scheduler API Documentation

## Overview

The AP_HAL::Scheduler interface provides the core real-time task scheduling, delay management, interrupt control, and thread creation capabilities for ArduPilot. This Hardware Abstraction Layer (HAL) component ensures deterministic timing behavior across all supported platforms while maintaining microsecond-level precision for safety-critical control loops.

The Scheduler operates at the heart of ArduPilot's real-time architecture, supporting control loop frequencies up to 8kHz and providing essential timing primitives for autonomous vehicle control systems.

## Architecture

The Scheduler interface implements a priority-based task scheduling system with the following key capabilities:

- **Real-time Task Registration**: High-priority timer tasks and low-priority I/O operations
- **Precise Delay Management**: Microsecond-precision delays with optional priority boosting
- **Interrupt Control**: Atomic operation support through interrupt disable/restore
- **Thread Creation**: Multi-threaded execution with configurable priority levels
- **Safety Monitoring**: Expected delay tracking and timing validation utilities

```mermaid
classDiagram
    class Scheduler {
        +init() void
        +delay(uint16_t ms) void
        +delay_microseconds(uint16_t us) void
        +delay_microseconds_boost(uint16_t us) void
        +register_timer_process(MemberProc) void
        +register_io_process(MemberProc) void
        +thread_create(...) bool
        +disable_interrupts_save() void*
        +restore_interrupts(void*) void
    }
    
    class ExpectDelay {
        +ExpectDelay(uint32_t ms)
        +~ExpectDelay()
    }
    
    class TimeCheck {
        +TimeCheck(uint32_t limit_ms, const char* file, uint32_t line)
        +~TimeCheck()
    }
    
    Scheduler --> ExpectDelay : uses
    Scheduler --> TimeCheck : uses
```

## Core Interface

### AP_HAL::Scheduler Class

```cpp
class AP_HAL::Scheduler {
public:
    // Initialization and lifecycle
    virtual void init() = 0;
    virtual void reboot(bool hold_in_bootloader = false) = 0;
    
    // Delay management
    virtual void delay(uint16_t ms) = 0;
    virtual void delay_microseconds(uint16_t us) = 0;
    virtual void delay_microseconds_boost(uint16_t us);
    
    // Task registration
    virtual void register_timer_process(AP_HAL::MemberProc) = 0;
    virtual void register_io_process(AP_HAL::MemberProc) = 0;
    virtual void register_timer_failsafe(AP_HAL::Proc, uint32_t period_us) = 0;
    
    // Thread management
    virtual bool thread_create(AP_HAL::MemberProc proc, const char *name,
                              uint32_t stack_size, priority_base base, int8_t priority);
    
    // System state
    virtual void set_system_initialized() = 0;
    virtual bool is_system_initialized() = 0;
    virtual bool in_main_thread() const = 0;
    
    // Interrupt control
    virtual void *disable_interrupts_save(void);
    virtual void restore_interrupts(void *);
    
    // Advanced timing utilities
    virtual void expect_delay_ms(uint32_t ms);
    virtual bool in_expected_delay(void) const;
    virtual void boost_end(void);
};
```

## Method Documentation

### System Initialization

#### `virtual void init() = 0`

**Brief**: Initialize the scheduler subsystem and prepare for real-time operation

**Details**: This method performs platform-specific scheduler initialization including timer setup, interrupt configuration, and thread priority establishment. Must be called once during system startup before any other scheduler operations.

**Parameters**: None

**Returns**: void

**Note**: Called during HAL initialization phase at startup
**Warning**: Must be called from main thread context only

---

#### `virtual void set_system_initialized() = 0`

**Brief**: Mark the system as fully initialized and ready for normal operation

**Details**: Sets the initialization flag indicating all subsystems have completed startup. This affects timing behavior and enables certain optimizations that require complete system readiness.

**Parameters**: None

**Returns**: void

**Note**: Called once after all HAL components are initialized

---

#### `virtual bool is_system_initialized() = 0`

**Brief**: Check if the system initialization is complete

**Details**: Returns the system initialization state, used by subsystems to determine if they can perform operations that require full system readiness.

**Parameters**: None

**Returns**: `true` if system is fully initialized, `false` otherwise

**Note**: Safe to call from any thread context

---

#### `virtual void reboot(bool hold_in_bootloader = false) = 0`

**Brief**: Perform a system reboot with optional bootloader hold

**Details**: Initiates a complete system restart. When hold_in_bootloader is true, the system remains in bootloader mode for firmware updates.

**Parameters**:
- `hold_in_bootloader`: If true, system stays in bootloader mode for firmware updates

**Returns**: void (function does not return)

**Warning**: This function does not return and will reset the entire system

### Delay Management

#### `virtual void delay(uint16_t ms) = 0`

**Brief**: Delay execution for the specified number of milliseconds

**Details**: Provides millisecond-precision delays suitable for non-critical timing operations. Implementation may yield CPU time to other tasks during the delay period.

**Parameters**:
- `ms`: Delay duration in milliseconds (0-65535)

**Returns**: void

**Note**: May not be suitable for real-time control loops due to potential jitter
**Warning**: Should not be used in high-frequency control loops

---

#### `virtual void delay_microseconds(uint16_t us) = 0`

**Brief**: Delay execution for the specified number of microseconds with high precision

**Details**: Provides microsecond-precision delays essential for real-time control operations. Implementation should be accurate within 100 microseconds and minimize jitter for consistent timing behavior.

**Parameters**:
- `us`: Delay duration in microseconds (0-65535)

**Returns**: void

**Note**: Critical for maintaining control loop timing precision
**Warning**: High-precision delays may consume CPU resources

---

#### `virtual void delay_microseconds_boost(uint16_t us)`

**Brief**: Delay with priority boost for enhanced main thread performance

**Details**: Performs microsecond delay while boosting the priority of the main thread when the delay completes. This ensures the main thread runs at higher priority than drivers at the start of each control loop iteration.

**Parameters**:
- `us`: Delay duration in microseconds (0-65535)

**Returns**: void

**Note**: Optimizes main loop execution for consistent control performance
**Warning**: Priority boost should be ended with boost_end() when appropriate

---

#### `virtual void boost_end(void)`

**Brief**: End the priority boost from delay_microseconds_boost()

**Details**: Restores normal thread priority after a boost period, allowing other threads to execute at their normal priority levels.

**Parameters**: None

**Returns**: void

**Note**: Should be called to balance priority boost usage

---

#### `virtual void expect_delay_ms(uint32_t ms)`

**Brief**: Inform the scheduler of an expected extended delay operation

**Details**: Notifies the scheduler that the main thread will perform an operation taking an extended time. This prevents watchdog timeouts during legitimate long operations. Pass zero to cancel a previous expected delay.

**Parameters**:
- `ms`: Expected delay duration in milliseconds, or 0 to cancel

**Returns**: void

**Note**: Prevents false watchdog triggers during legitimate delays
**Warning**: Should be cancelled after the operation completes

---

#### `virtual bool in_expected_delay(void) const`

**Brief**: Check if currently within an expected delay period

**Details**: Returns whether the system is currently in a period of expected delay, which can be used to suppress error messages or modify behavior during legitimate long operations.

**Parameters**: None

**Returns**: `true` if in expected delay period, `false` otherwise

**Note**: Useful for suppressing timing-related error messages

### Task Registration

#### `virtual void register_timer_process(AP_HAL::MemberProc) = 0`

**Brief**: Register a high-priority timer task for real-time execution

**Details**: Registers a member function to be called at high frequency by the timer interrupt system. These tasks run at the highest priority and should complete quickly to avoid affecting system timing.

**Parameters**:
- `proc`: Member function pointer to be called by timer interrupt

**Returns**: void

**Note**: Timer tasks must complete within microseconds to maintain real-time performance
**Warning**: Long-running operations in timer tasks will affect system stability

---

#### `virtual void register_io_process(AP_HAL::MemberProc) = 0`

**Brief**: Register a low-priority I/O task for background execution

**Details**: Registers a member function for low-priority execution during I/O operations. These tasks run when the system has available CPU time and are suitable for non-critical background processing.

**Parameters**:
- `proc`: Member function pointer for I/O processing

**Returns**: void

**Note**: I/O tasks run at lower priority and may experience variable timing

---

#### `virtual void register_timer_failsafe(AP_HAL::Proc, uint32_t period_us) = 0`

**Brief**: Register a failsafe timer callback for safety monitoring

**Details**: Registers a function to be called periodically for failsafe monitoring. This provides an independent timing source for critical safety checks that must continue operating even if the main control loops fail.

**Parameters**:
- `proc`: Function pointer for failsafe callback
- `period_us`: Callback period in microseconds

**Returns**: void

**Note**: Failsafe timers provide independent safety monitoring
**Warning**: Failsafe callbacks must be extremely reliable and fast

### Thread Management

#### `virtual bool thread_create(AP_HAL::MemberProc proc, const char *name, uint32_t stack_size, priority_base base, int8_t priority)`

**Brief**: Create a new thread with specified priority and stack size

**Details**: Creates a new thread of execution with configurable priority relative to system priority levels. Thread creation may not be supported on all platforms.

**Parameters**:
- `proc`: Member function pointer to execute in new thread
- `name`: Thread name for debugging and identification
- `stack_size`: Stack size in bytes for the new thread
- `base`: Base priority level from priority_base enumeration
- `priority`: Priority offset relative to base level (-128 to +127)

**Returns**: `true` if thread creation successful, `false` if not supported or failed

**Note**: Thread support varies by platform implementation
**Warning**: Thread creation may fail on resource-constrained platforms

#### Priority Levels

The `priority_base` enumeration defines thread priority levels in descending order:

| Priority Level | Purpose | Typical Use Case |
|---------------|---------|------------------|
| `PRIORITY_BOOST` | Highest priority boost mode | Main thread priority boost |
| `PRIORITY_MAIN` | Main control thread | Primary control loops |
| `PRIORITY_SPI` | SPI device communication | High-speed sensor data |
| `PRIORITY_I2C` | I2C device communication | Sensor and peripheral I/O |
| `PRIORITY_CAN` | CAN bus communication | DroneCAN/UAVCAN protocols |
| `PRIORITY_TIMER` | Timer-based operations | Periodic maintenance tasks |
| `PRIORITY_RCOUT` | RC output generation | Servo/ESC control signals |
| `PRIORITY_LED` | LED and indicator control | Status indication |
| `PRIORITY_RCIN` | RC input processing | Manual control input |
| `PRIORITY_IO` | General I/O operations | File system, logging |
| `PRIORITY_UART` | UART communication | Telemetry, GPS protocols |
| `PRIORITY_STORAGE` | Storage operations | Parameter saves, logging |
| `PRIORITY_SCRIPTING` | Lua scripting engine | User script execution |
| `PRIORITY_NET` | Network operations | Ethernet, WiFi communication |

### Interrupt Control

#### `virtual void *disable_interrupts_save(void)`

**Brief**: Disable interrupts and return context for atomic operations

**Details**: Disables all interrupts and returns a platform-specific context that can be used to restore the previous interrupt state. This creates an atomic execution region for critical operations.

**Parameters**: None

**Returns**: Platform-specific context pointer for interrupt restoration, or nullptr if not supported

**Note**: Must be paired with restore_interrupts() call
**Warning**: Keep interrupt-disabled regions as short as possible

---

#### `virtual void restore_interrupts(void *context)`

**Brief**: Restore interrupt state from disable_interrupts_save()

**Details**: Restores the interrupt state using the context returned by disable_interrupts_save(). This completes the atomic operation region.

**Parameters**:
- `context`: Context pointer returned by disable_interrupts_save()

**Returns**: void

**Note**: Must be called to restore normal interrupt handling
**Warning**: Failure to restore interrupts will affect system operation

### System State Queries

#### `virtual bool in_main_thread() const = 0`

**Brief**: Check if currently executing in the main thread context

**Details**: Returns whether the current execution is happening in the main thread, which is essential for determining if certain operations are safe to perform.

**Parameters**: None

**Returns**: `true` if executing in main thread, `false` otherwise

**Note**: Important for thread-safety validation

---

#### `virtual void stop_clock(uint64_t time_usec)`

**Brief**: Stop system clock at specified time for log replay functionality

**Details**: Optional function used by log replay systems to freeze time progression at a specific timestamp. This enables deterministic replay of logged flight data.

**Parameters**:
- `time_usec`: Timestamp in microseconds to stop clock

**Returns**: void

**Note**: Used primarily for log replay and testing scenarios

### Delay Callback System

#### `virtual void register_delay_callback(AP_HAL::Proc proc, uint16_t min_time_ms)`

**Brief**: Register a callback function for extended delay periods

**Details**: Registers a function to be called when the scheduler needs to delay for more than the specified minimum time. This allows background tasks to execute during extended delays.

**Parameters**:
- `proc`: Function pointer to call during delays
- `min_time_ms`: Minimum delay time in milliseconds to trigger callback

**Returns**: void

**Note**: Enables useful work during extended delay periods

---

#### `virtual bool in_delay_callback() const`

**Brief**: Check if currently executing within a delay callback

**Details**: Returns whether the current execution is happening within a registered delay callback function. This prevents recursive callback execution.

**Parameters**: None

**Returns**: `true` if executing in delay callback, `false` otherwise

**Note**: Prevents infinite recursion in delay callbacks

## RAII Timing Utilities

### ExpectDelay Class

The ExpectDelay class provides RAII (Resource Acquisition Is Initialization) management for expected delay periods, ensuring proper cleanup even if exceptions occur.

```cpp
class ExpectDelay {
public:
    /**
     * @brief Constructor that sets expected delay period
     * @param ms Expected delay duration in milliseconds
     */
    ExpectDelay(uint32_t ms);
    
    /**
     * @brief Destructor that automatically cancels expected delay
     */
    ~ExpectDelay();
};
```

**Usage Example**:
```cpp
void perform_long_operation() {
    EXPECT_DELAY_MS(5000);  // Expect up to 5 second delay
    
    // Perform operation that may take several seconds
    expensive_sensor_calibration();
    
    // ExpectDelay automatically cancelled when leaving scope
}
```

**Key Features**:
- **Automatic Cleanup**: Destructor ensures expected delay is cancelled
- **Exception Safety**: Works correctly even if exceptions are thrown
- **Macro Interface**: `EXPECT_DELAY_MS(ms)` macro provides convenient usage

### TimeCheck Class

The TimeCheck class provides RAII-based timing validation to detect unexpected long delays in code execution.

```cpp
class TimeCheck {
public:
    /**
     * @brief Constructor that starts timing measurement
     * @param limit_ms Maximum expected execution time in milliseconds
     * @param file Source file name for debugging output
     * @param line Source line number for debugging output
     */
    TimeCheck(uint32_t limit_ms, const char *file, uint32_t line);
    
    /**
     * @brief Destructor that checks execution time and reports violations
     */
    ~TimeCheck();
};
```

**Usage Example**:
```cpp
void critical_function() {
    TIME_CHECK(10);  // Expect function to complete within 10ms
    
    // Perform time-sensitive operations
    process_sensor_data();
    update_control_outputs();
    
    // TimeCheck automatically reports if execution exceeded 10ms
}
```

**Key Features**:
- **Automatic Timing**: Constructor starts timer, destructor checks elapsed time
- **Debug Output**: Prints warning if execution time exceeds limit
- **Macro Interface**: `TIME_CHECK(limit_ms)` macro provides convenient usage
- **Development Tool**: Helps identify performance bottlenecks during development

## Usage Patterns

### Real-Time Control Loop

```cpp
void MainLoop::fast_loop() {
    // Precise timing for control loop
    hal.scheduler->delay_microseconds_boost(2500);  // 400Hz loop
    
    // High-priority control operations
    read_sensors();
    run_attitude_controller();
    update_motor_outputs();
    
    // End priority boost
    hal.scheduler->boost_end();
}
```

### Extended Operation with Safety

```cpp
void Copter::init_barometer() {
    // Expect calibration to take up to 10 seconds
    EXPECT_DELAY_MS(10000);
    
    // Perform extended calibration
    barometer.calibrate();
    
    // ExpectDelay automatically cancelled when leaving scope
}
```

### Atomic Critical Section

```cpp
void update_shared_data() {
    // Create atomic section
    void *irq_state = hal.scheduler->disable_interrupts_save();
    
    // Critical section - interrupts disabled
    shared_counter++;
    shared_buffer[index] = new_value;
    
    // Restore interrupts
    hal.scheduler->restore_interrupts(irq_state);
}
```

### Performance Monitoring

```cpp
void expensive_calculation() {
    TIME_CHECK(50);  // Should complete within 50ms
    
    // Complex mathematical operations
    run_kalman_filter();
    process_navigation_data();
    
    // Automatic timing check on scope exit
}
```

## Platform Considerations

### Real-Time Requirements

The Scheduler interface is designed to meet strict real-time requirements:

- **Deterministic Timing**: delay_microseconds() must be accurate within 100 microseconds
- **Priority Preservation**: Timer tasks must preempt lower-priority operations
- **Interrupt Latency**: Interrupt disable periods should be minimized
- **Thread Safety**: All methods must be thread-safe unless explicitly noted

### Resource Constraints

Implementation must consider embedded system constraints:

- **Memory Usage**: Minimize static memory allocation for scheduler data structures
- **CPU Overhead**: Scheduler operations should consume minimal CPU cycles
- **Stack Usage**: Timer callbacks execute with limited stack space
- **Power Efficiency**: Delay implementations should use low-power sleep modes when possible

### Platform-Specific Features

Different HAL backends may provide enhanced features:

- **ChibiOS**: Full thread support with priority inheritance
- **Linux**: POSIX threads with real-time scheduling policies  
- **Windows**: High-resolution timers with thread affinity
- **SITL**: Simulated timing for deterministic testing

## Safety Considerations

### Critical Timing Operations

The Scheduler is essential for flight safety through precise timing control:

- **Control Loop Timing**: Maintains stable flight control through consistent loop execution
- **Failsafe Monitoring**: Provides independent timing for safety systems
- **Sensor Sampling**: Ensures regular sensor data acquisition for state estimation
- **Actuator Updates**: Delivers control outputs at required frequencies

### Error Handling

Robust error handling prevents timing-related failures:

- **Watchdog Integration**: Expected delays prevent false watchdog triggers
- **Performance Monitoring**: TimeCheck utilities identify timing violations
- **Graceful Degradation**: System continues operating if optional features fail
- **Diagnostic Logging**: Timing violations are logged for post-flight analysis

## Thread Safety

### Safe Operations

The following operations are safe from any thread context:
- `is_system_initialized()`
- `in_main_thread()`
- `in_expected_delay()`
- `in_delay_callback()`

### Main Thread Only

These operations must only be called from the main thread:
- `init()`
- `set_system_initialized()`
- `delay_microseconds_boost()`
- `boost_end()`

### Thread Creation Context

Thread creation should typically be performed during system initialization when the threading environment is stable.

## Performance Implications

### High-Frequency Operations

Operations called at high frequency (>100Hz) should minimize overhead:
- Timer process callbacks must complete within microseconds
- Interrupt disable periods should be as short as possible
- Memory allocations should be avoided in real-time contexts

### CPU Load Management

The scheduler helps manage CPU load through priority-based execution:
- High-priority tasks preempt lower-priority operations
- I/O processes run during CPU idle time
- Thread priorities prevent priority inversion

## Debugging and Development

### Timing Analysis

Use provided utilities for timing analysis:
- `TIME_CHECK()` macro identifies slow code sections
- `EXPECT_DELAY_MS()` prevents false timeout alarms
- Performance counters track scheduler overhead

### Common Issues

Watch for these common scheduler-related issues:
- Forgetting to call `boost_end()` after priority boost
- Interrupt disable periods that are too long
- Timer callbacks that exceed available time budget
- Thread priority inversions causing timing issues

## Implementation Requirements

### Platform Backend Requirements

Each HAL backend must implement:
- Precise microsecond timing with <100μs accuracy
- Priority-based task scheduling system  
- Thread creation with configurable priorities
- Interrupt control for atomic operations
- System initialization state management

### Performance Standards

Implementations must meet these performance standards:
- Timer task registration overhead: <10μs
- Context switch time: <5μs typical
- Interrupt disable/restore: <1μs
- Thread creation time: <1ms when supported

This comprehensive API documentation provides complete coverage of the AP_HAL::Scheduler interface, enabling developers to effectively utilize ArduPilot's real-time scheduling capabilities while maintaining the deterministic timing behavior essential for safe autonomous vehicle operation.

---

**Source**: `libraries/AP_HAL/Scheduler.h`, `libraries/AP_HAL/Scheduler.cpp`
**Last Updated**: Based on current ArduPilot master branch
**Related Documentation**: AP_HAL Hardware Abstraction Layer, Real-Time System Architecture