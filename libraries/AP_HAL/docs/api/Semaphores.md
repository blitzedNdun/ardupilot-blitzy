# AP_HAL Semaphore API Documentation

## Overview

The AP_HAL semaphore subsystem provides thread synchronization primitives for protecting shared resources in the ArduPilot real-time system. The implementation supports both counting semaphores for resource management and binary semaphores for event signaling, with ISR-safe operations critical for interrupt-driven embedded systems.

## Architecture

The semaphore system consists of three primary components:

- **AP_HAL::Semaphore**: Recursive counting semaphore for mutual exclusion
- **AP_HAL::BinarySemaphore**: Binary semaphore for event signaling between threads and ISRs
- **WithSemaphore**: RAII guard ensuring automatic semaphore release

```mermaid
classDiagram
    class Semaphore {
        <<abstract>>
        +take(timeout_ms) bool
        +take_nonblocking() bool
        +take_blocking() void
        +give() bool
    }
    
    class BinarySemaphore {
        <<abstract>>
        +wait(timeout_us) bool
        +wait_blocking() bool
        +wait_nonblocking() bool
        +signal() void
        +signal_ISR() void
    }
    
    class WithSemaphore {
        -_mtx : Semaphore&
        +WithSemaphore(mtx, line)
        +~WithSemaphore()
    }
    
    Semaphore <-- WithSemaphore : protects
```

## Class: AP_HAL::Semaphore

### Purpose
Provides recursive counting semaphore functionality for protecting shared resources and implementing mutual exclusion in multi-threaded environments.

### Class Definition
```cpp
class AP_HAL::Semaphore {
public:
    Semaphore();
    virtual ~Semaphore();
    
    // Acquisition methods
    virtual bool take(uint32_t timeout_ms) WARN_IF_UNUSED = 0;
    virtual bool take_nonblocking() WARN_IF_UNUSED = 0;
    virtual void take_blocking();
    
    // Release method
    virtual bool give() = 0;
    
private:
    // Non-copyable
    CLASS_NO_COPY(Semaphore);
};
```

### Methods

#### take(uint32_t timeout_ms)
```cpp
/**
 * @brief Attempt to acquire the semaphore with timeout
 * 
 * @details Tries to acquire the semaphore, blocking the calling thread
 *          for up to timeout_ms milliseconds. This is the primary
 *          synchronization primitive for protecting shared resources.
 * 
 * @param[in] timeout_ms Maximum time to wait in milliseconds
 *                      Use HAL_SEMAPHORE_BLOCK_FOREVER (0) to block indefinitely
 * 
 * @return true if semaphore was successfully acquired
 * @return false if timeout expired before acquisition
 * 
 * @note This method is marked WARN_IF_UNUSED to prevent ignoring return value
 * @warning Acquiring the same semaphore multiple times requires equivalent give() calls
 * 
 * @code{.cpp}
 * AP_HAL::Semaphore *data_mutex = hal.util->new_semaphore();
 * 
 * // Safe resource access with timeout
 * if (data_mutex->take(100)) {  // Wait up to 100ms
 *     // Critical section - shared resource access
 *     shared_data++;
 *     data_mutex->give();
 * } else {
 *     // Handle timeout - semaphore not acquired
 *     gcs().send_text(MAV_SEVERITY_WARNING, "Mutex acquisition timeout");
 * }
 * @endcode
 */
virtual bool take(uint32_t timeout_ms) WARN_IF_UNUSED = 0;
```

#### take_nonblocking()
```cpp
/**
 * @brief Attempt immediate semaphore acquisition without blocking
 * 
 * @details Non-blocking variant that returns immediately whether or not
 *          the semaphore could be acquired. Useful for real-time threads
 *          that cannot afford to block or for implementing try-lock patterns.
 * 
 * @return true if semaphore was immediately available and acquired
 * @return false if semaphore is currently held by another thread
 * 
 * @note Equivalent to take(0) but more explicit in intent
 * @warning Must check return value to ensure proper synchronization
 * 
 * @code{.cpp}
 * // Non-blocking critical section attempt
 * if (sensor_mutex->take_nonblocking()) {
 *     // Got the lock - safe to access sensor data
 *     sensor_value = read_sensor_register();
 *     sensor_mutex->give();
 * } else {
 *     // Could not get lock - use cached value or skip update
 *     sensor_value = cached_sensor_value;
 * }
 * @endcode
 */
virtual bool take_nonblocking() WARN_IF_UNUSED = 0;
```

#### take_blocking()
```cpp
/**
 * @brief Acquire semaphore with indefinite blocking
 * 
 * @details Blocks the calling thread indefinitely until the semaphore
 *          becomes available. Use with caution as this can cause
 *          thread starvation if the semaphore is never released.
 * 
 * @note Return value checking is disabled for this method
 * @warning Can cause indefinite blocking - use timeouts when possible
 * @warning Not suitable for real-time threads with strict timing requirements
 * 
 * @code{.cpp}
 * // Blocking acquisition for non-critical threads
 * void background_task() {
 *     config_mutex->take_blocking();  // Wait forever if needed
 *     
 *     // Critical section - configuration update
 *     update_system_configuration();
 *     
 *     config_mutex->give();
 * }
 * @endcode
 */
virtual void take_blocking();
```

#### give()
```cpp
/**
 * @brief Release the semaphore
 * 
 * @details Releases the semaphore, potentially allowing waiting threads
 *          to acquire it. Must be called the same number of times as
 *          successful take() calls due to recursive behavior.
 * 
 * @return true if semaphore was successfully released
 * @return false if semaphore was not held by calling thread (error condition)
 * 
 * @note Semaphores are recursive - multiple takes require multiple gives
 * @warning Calling give() without corresponding take() is undefined behavior
 * @warning Must be called from the same thread that acquired the semaphore
 * 
 * @code{.cpp}
 * // Proper semaphore usage pattern
 * if (resource_mutex->take(50)) {
 *     // Nested acquisition (recursive behavior)
 *     if (resource_mutex->take(10)) {
 *         access_shared_resource();
 *         resource_mutex->give();  // First give()
 *     }
 *     resource_mutex->give();      // Second give() - fully released
 * }
 * @endcode
 */
virtual bool give() = 0;
```

### Usage Patterns

#### Basic Mutual Exclusion
```cpp
class DataProtection {
private:
    AP_HAL::Semaphore *_mutex;
    int _shared_counter;

public:
    DataProtection() : _shared_counter(0) {
        _mutex = hal.util->new_semaphore();
    }
    
    void increment_safe() {
        if (_mutex->take(100)) {
            _shared_counter++;  // Protected access
            _mutex->give();
        }
    }
    
    int get_value_safe() {
        int value = 0;
        if (_mutex->take(100)) {
            value = _shared_counter;  // Protected read
            _mutex->give();
        }
        return value;
    }
};
```

#### Recursive Locking Pattern
```cpp
void complex_operation() {
    if (data_mutex->take(200)) {
        // First level of protection
        simple_operation();  // This may also take the same mutex
        
        if (data_mutex->take(50)) {
            // Nested protection (recursive)
            detailed_operation();
            data_mutex->give();  // Release nested lock
        }
        
        data_mutex->give();  // Release original lock
    }
}
```

## Class: AP_HAL::BinarySemaphore

### Purpose
Provides binary semaphore functionality for event signaling between threads and interrupt service routines (ISRs). Optimized for producer-consumer patterns and ISR-to-thread communication.

### Class Definition
```cpp
class AP_HAL::BinarySemaphore {
public:
    BinarySemaphore(bool initial_state = false);
    virtual ~BinarySemaphore();
    
    // Waiting methods
    virtual bool wait(uint32_t timeout_us) WARN_IF_UNUSED = 0;
    virtual bool wait_blocking() = 0;
    virtual bool wait_nonblocking();
    
    // Signaling methods
    virtual void signal() = 0;
    virtual void signal_ISR();
    
private:
    // Non-copyable
    CLASS_NO_COPY(BinarySemaphore);
};
```

### Methods

#### BinarySemaphore(bool initial_state)
```cpp
/**
 * @brief Construct binary semaphore with initial state
 * 
 * @details Creates a binary semaphore that can be in one of two states:
 *          signaled (available) or unsignaled (not available).
 * 
 * @param[in] initial_state Initial semaphore state
 *                         true = signaled (wait() won't block initially) 
 *                         false = unsignaled (wait() will block initially)
 * 
 * @note Default initial_state is false (unsignaled)
 * @note Binary semaphores do not support recursive acquisition
 * 
 * @code{.cpp}
 * // Create semaphore for ISR event signaling (starts unsignaled)
 * AP_HAL::BinarySemaphore *isr_event = hal.util->new_binary_semaphore(false);
 * 
 * // Create semaphore for resource availability (starts signaled)
 * AP_HAL::BinarySemaphore *resource_ready = hal.util->new_binary_semaphore(true);
 * @endcode
 */
BinarySemaphore(bool initial_state = false);
```

#### wait(uint32_t timeout_us)
```cpp
/**
 * @brief Wait for semaphore signal with microsecond timeout
 * 
 * @details Blocks the calling thread until the semaphore is signaled
 *          or the timeout expires. Uses microsecond precision for
 *          fine-grained timing control in embedded systems.
 * 
 * @param[in] timeout_us Maximum wait time in microseconds
 *                      0 = non-blocking check
 *                      UINT32_MAX = block indefinitely
 * 
 * @return true if semaphore was signaled within timeout period
 * @return false if timeout expired without signal
 * 
 * @note Microsecond precision supports real-time timing requirements
 * @warning High-frequency polling with short timeouts can impact system performance
 * 
 * @code{.cpp}
 * // Wait for sensor data ready signal with 5ms timeout
 * if (sensor_ready->wait(5000)) {  // 5000 microseconds = 5ms
 *     // Sensor data is ready for reading
 *     sensor_data = read_sensor_buffer();
 * } else {
 *     // Timeout - sensor not ready, use previous data
 *     handle_sensor_timeout();
 * }
 * @endcode
 */
virtual bool wait(uint32_t timeout_us) WARN_IF_UNUSED = 0;
```

#### wait_blocking()
```cpp
/**
 * @brief Wait indefinitely for semaphore signal
 * 
 * @details Blocks the calling thread until the semaphore is signaled.
 *          Use with caution as this can cause indefinite thread blocking.
 * 
 * @return true when semaphore is signaled (always, unless system error)
 * @return false only in case of system error
 * 
 * @warning Can cause indefinite blocking if signal never occurs
 * @note Prefer wait() with timeout for robust error handling
 * 
 * @code{.cpp}
 * // Background thread waiting for configuration updates
 * void config_thread() {
 *     while (running) {
 *         config_updated->wait_blocking();  // Wait for signal
 *         process_configuration_changes();
 *     }
 * }
 * @endcode
 */
virtual bool wait_blocking() = 0;
```

#### wait_nonblocking()
```cpp
/**
 * @brief Check semaphore state without blocking
 * 
 * @details Non-blocking check of semaphore state. Returns immediately
 *          indicating whether the semaphore is currently signaled.
 * 
 * @return true if semaphore is currently signaled
 * @return false if semaphore is not signaled
 * 
 * @note Equivalent to wait(0) but more explicit in intent
 * @note Does not block the calling thread under any circumstances
 * 
 * @code{.cpp}
 * // Polling pattern for event checking
 * void main_loop() {
 *     if (event_occurred->wait_nonblocking()) {
 *         handle_event();
 *     }
 *     
 *     // Continue with other main loop tasks
 *     perform_regular_tasks();
 * }
 * @endcode
 */
virtual bool wait_nonblocking();
```

#### signal()
```cpp
/**
 * @brief Signal the semaphore from normal thread context
 * 
 * @details Sets the semaphore to signaled state, potentially unblocking
 *          threads waiting on this semaphore. Safe for use in normal
 *          thread context but not guaranteed ISR-safe.
 * 
 * @note Multiple signals do not accumulate - semaphore remains signaled until wait()
 * @note Use signal_ISR() for interrupt service routine contexts
 * @warning Not guaranteed to be ISR-safe - use signal_ISR() from interrupts
 * 
 * @code{.cpp}
 * // Producer thread signaling data availability
 * void data_producer() {
 *     while (producing_data) {
 *         // Produce data
 *         fill_data_buffer();
 *         
 *         // Signal consumers that data is ready
 *         data_ready->signal();
 *         
 *         wait_for_next_cycle();
 *     }
 * }
 * @endcode
 */
virtual void signal() = 0;
```

#### signal_ISR()
```cpp
/**
 * @brief Signal semaphore from interrupt service routine context
 * 
 * @details ISR-safe version of signal() that can be safely called from
 *          interrupt handlers. Implements appropriate synchronization
 *          mechanisms for interrupt-to-thread communication.
 * 
 * @note Default implementation calls signal() - override for ISR safety
 * @note Critical for embedded systems with interrupt-driven architectures
 * @warning Must not block or perform complex operations
 * 
 * @code{.cpp}
 * AP_HAL::BinarySemaphore *uart_rx_ready;
 * 
 * // UART receive interrupt handler
 * void uart_rx_interrupt_handler() {
 *     // Read data from UART hardware
 *     char received_byte = UART_DATA_REGISTER;
 *     uart_buffer[uart_write_index++] = received_byte;
 *     
 *     // Signal main thread that data is available
 *     uart_rx_ready->signal_ISR();  // ISR-safe signaling
 * }
 * 
 * // Main thread UART processing
 * void process_uart_data() {
 *     if (uart_rx_ready->wait(1000)) {  // Wait up to 1ms
 *         // Process received UART data
 *         handle_uart_buffer();
 *     }
 * }
 * @endcode
 */
virtual void signal_ISR();
```

### ISR-Safe Usage Patterns

#### Interrupt-to-Thread Communication
```cpp
class ISRToThreadComm {
private:
    AP_HAL::BinarySemaphore *_data_ready;
    volatile uint32_t _isr_data;
    
public:
    ISRToThreadComm() {
        _data_ready = hal.util->new_binary_semaphore(false);
    }
    
    // Called from ISR context
    void isr_data_handler(uint32_t data) {
        _isr_data = data;  // Store data
        _data_ready->signal_ISR();  // Wake up processing thread
    }
    
    // Called from main thread
    bool process_isr_data(uint32_t timeout_us) {
        if (_data_ready->wait(timeout_us)) {
            uint32_t data = _isr_data;  // Read ISR data
            // Process the data safely in thread context
            handle_processed_data(data);
            return true;
        }
        return false;  // Timeout
    }
};
```

#### Sensor Data Ready Pattern
```cpp
class SensorManager {
private:
    AP_HAL::BinarySemaphore *_sensor_ready[MAX_SENSORS];
    
public:
    // Sensor interrupt handlers
    void sensor_data_ready_isr(uint8_t sensor_id) {
        if (sensor_id < MAX_SENSORS) {
            _sensor_ready[sensor_id]->signal_ISR();
        }
    }
    
    // Main loop sensor processing
    void update_sensors() {
        for (uint8_t i = 0; i < MAX_SENSORS; i++) {
            if (_sensor_ready[i]->wait_nonblocking()) {
                read_and_process_sensor(i);
            }
        }
    }
};
```

## Class: WithSemaphore (RAII Guard)

### Purpose
Provides RAII (Resource Acquisition Is Initialization) semantics for automatic semaphore lifecycle management, ensuring proper release even in the presence of exceptions or early returns.

### Class Definition
```cpp
class WithSemaphore {
public:
    WithSemaphore(AP_HAL::Semaphore *mtx, uint32_t line);
    WithSemaphore(AP_HAL::Semaphore &mtx, uint32_t line);
    ~WithSemaphore();
    
private:
    AP_HAL::Semaphore &_mtx;
};
```

### Constructor: WithSemaphore(AP_HAL::Semaphore &mtx, uint32_t line)
```cpp
/**
 * @brief Construct RAII semaphore guard with automatic acquisition
 * 
 * @details Creates a semaphore guard that automatically acquires the
 *          semaphore using take_blocking() and releases it in the destructor.
 *          The line parameter is used for debugging deadlock detection.
 * 
 * @param[in] mtx Reference to semaphore to protect
 * @param[in] line Source line number for debugging (usually __LINE__)
 * 
 * @note Constructor blocks indefinitely until semaphore is acquired
 * @note Destructor automatically releases semaphore when object goes out of scope
 * @warning Cannot be used with binary semaphores - only counting semaphores
 * 
 * @code{.cpp}
 * void critical_function() {
 *     WithSemaphore guard(*data_mutex, __LINE__);
 *     
 *     // Semaphore automatically acquired here
 *     access_shared_data();
 *     
 *     if (error_condition) {
 *         return;  // Semaphore automatically released on early return
 *     }
 *     
 *     modify_shared_data();
 *     
 *     // Semaphore automatically released when guard goes out of scope
 * }
 * @endcode
 */
WithSemaphore(AP_HAL::Semaphore &mtx, uint32_t line);
```

### Destructor: ~WithSemaphore()
```cpp
/**
 * @brief Destructor automatically releases semaphore
 * 
 * @details Called automatically when WithSemaphore object goes out of
 *          scope, ensuring semaphore is always released regardless of
 *          how the protected code block exits.
 * 
 * @note Guaranteed to call give() on the protected semaphore
 * @note Exception-safe semaphore release (where exceptions are supported)
 * @warning Do not explicitly call destructor - let scope management handle it
 */
~WithSemaphore();
```

## Macro: WITH_SEMAPHORE

### Purpose
Convenience macro that creates an anonymous WithSemaphore guard object with automatic line number tracking for debugging purposes.

### Macro Definition
```cpp
#define WITH_SEMAPHORE(sem) JOIN(sem, __AP_LINE__, __COUNTER__)
```

### Usage
```cpp
/**
 * @brief Create RAII semaphore guard with automatic naming
 * 
 * @details Macro that creates a WithSemaphore object with a unique name
 *          based on line number and counter to prevent naming conflicts.
 *          Provides the most convenient way to use RAII semaphore protection.
 * 
 * @param[in] sem Pointer or reference to semaphore object
 * 
 * @note Semaphore is acquired when entering the scope
 * @note Semaphore is automatically released when leaving the scope
 * @warning Cannot be used with binary semaphores
 * @warning Creates blocking acquisition - thread will wait indefinitely
 * 
 * @code{.cpp}
 * void protected_operation() {
 *     WITH_SEMAPHORE(data_protection_mutex);
 *     
 *     // Semaphore acquired here - critical section begins
 *     shared_resource.critical_operation();
 *     
 *     if (need_early_exit) {
 *         return;  // Semaphore automatically released
 *     }
 *     
 *     shared_resource.another_operation();
 *     
 *     // Semaphore automatically released at end of scope
 * }
 * @endcode
 */
#define WITH_SEMAPHORE(sem) // Implementation creates unique WithSemaphore instance
```

### Advanced Usage Examples

#### Nested Critical Sections
```cpp
class ComplexDataManager {
private:
    AP_HAL::Semaphore *_primary_mutex;
    AP_HAL::Semaphore *_secondary_mutex;
    
public:
    void complex_update() {
        WITH_SEMAPHORE(_primary_mutex);  // First level protection
        
        update_primary_data();
        
        {
            WITH_SEMAPHORE(_secondary_mutex);  // Nested protection
            update_secondary_data();
            
            // Both mutexes held here
            synchronize_data_structures();
            
            // _secondary_mutex released here
        }
        
        finalize_primary_data();
        
        // _primary_mutex released here
    }
};
```

#### Conditional Critical Sections
```cpp
void conditional_access(bool need_exclusive_access) {
    if (need_exclusive_access) {
        WITH_SEMAPHORE(exclusive_access_mutex);
        perform_exclusive_operation();
    } else {
        perform_shared_operation();
    }
}
```

## Thread Synchronization Patterns

### Producer-Consumer Pattern
```cpp
class ProducerConsumerExample {
private:
    AP_HAL::Semaphore *_buffer_mutex;
    AP_HAL::BinarySemaphore *_data_available;
    AP_HAL::BinarySemaphore *_space_available;
    
    static const uint8_t BUFFER_SIZE = 10;
    uint32_t _buffer[BUFFER_SIZE];
    uint8_t _write_index = 0;
    uint8_t _read_index = 0;
    uint8_t _count = 0;
    
public:
    ProducerConsumerExample() {
        _buffer_mutex = hal.util->new_semaphore();
        _data_available = hal.util->new_binary_semaphore(false);
        _space_available = hal.util->new_binary_semaphore(true);
    }
    
    // Producer thread
    bool produce_data(uint32_t data, uint32_t timeout_ms) {
        // Wait for space in buffer
        if (!_space_available->wait(timeout_ms * 1000)) {
            return false;  // Buffer full, timeout
        }
        
        // Critical section for buffer modification
        WITH_SEMAPHORE(_buffer_mutex);
        
        _buffer[_write_index] = data;
        _write_index = (_write_index + 1) % BUFFER_SIZE;
        _count++;
        
        // Signal that data is available
        _data_available->signal();
        
        return true;
    }
    
    // Consumer thread
    bool consume_data(uint32_t &data, uint32_t timeout_ms) {
        // Wait for data availability
        if (!_data_available->wait(timeout_ms * 1000)) {
            return false;  // No data available, timeout
        }
        
        // Critical section for buffer modification
        WITH_SEMAPHORE(_buffer_mutex);
        
        data = _buffer[_read_index];
        _read_index = (_read_index + 1) % BUFFER_SIZE;
        _count--;
        
        // Signal that space is available
        _space_available->signal();
        
        return true;
    }
    
    uint8_t get_count() {
        WITH_SEMAPHORE(_buffer_mutex);
        return _count;
    }
};
```

### Event Synchronization Pattern
```cpp
class EventSynchronization {
private:
    AP_HAL::BinarySemaphore *_start_event;
    AP_HAL::BinarySemaphore *_complete_event;
    AP_HAL::Semaphore *_result_mutex;
    bool _operation_result;
    
public:
    EventSynchronization() {
        _start_event = hal.util->new_binary_semaphore(false);
        _complete_event = hal.util->new_binary_semaphore(false);
        _result_mutex = hal.util->new_semaphore();
        _operation_result = false;
    }
    
    // Coordinator thread
    bool coordinate_operation(uint32_t timeout_ms) {
        // Signal worker thread to start
        _start_event->signal();
        
        // Wait for completion
        if (_complete_event->wait(timeout_ms * 1000)) {
            WITH_SEMAPHORE(_result_mutex);
            return _operation_result;
        } else {
            return false;  // Timeout
        }
    }
    
    // Worker thread
    void worker_thread() {
        while (running) {
            // Wait for start signal
            if (_start_event->wait_blocking()) {
                // Perform work
                bool result = perform_complex_operation();
                
                // Store result safely
                {
                    WITH_SEMAPHORE(_result_mutex);
                    _operation_result = result;
                }
                
                // Signal completion
                _complete_event->signal();
            }
        }
    }
};
```

## Safety Considerations

### Thread Safety Guidelines

1. **Always pair take() with give()**: Every successful semaphore acquisition must have a corresponding release
2. **Use RAII when possible**: WITH_SEMAPHORE macro prevents resource leaks from early returns or exceptions
3. **Avoid indefinite blocking**: Use timeouts to prevent thread starvation and deadlocks
4. **ISR context awareness**: Use signal_ISR() from interrupt handlers, never signal()
5. **Recursive behavior**: Counting semaphores support recursion but require matching give() calls

### Deadlock Prevention

```cpp
// BAD: Potential deadlock with multiple mutexes
void bad_locking_order() {
    mutex_A->take_blocking();
    mutex_B->take_blocking();  // Another thread might acquire B then A
    
    // Critical section
    
    mutex_B->give();
    mutex_A->give();
}

// GOOD: Consistent ordering prevents deadlocks
void good_locking_order() {
    // Always acquire mutexes in the same order across all threads
    if (mutex_A < mutex_B) {  // Address-based ordering
        WITH_SEMAPHORE(mutex_A);
        WITH_SEMAPHORE(mutex_B);
        // Critical section
    } else {
        WITH_SEMAPHORE(mutex_B);
        WITH_SEMAPHORE(mutex_A);
        // Critical section
    }
}
```

### Real-Time Considerations

```cpp
// Real-time thread must not block indefinitely
void realtime_task() {
    // Use short timeouts in real-time contexts
    if (sensor_mutex->take(1)) {  // Maximum 1ms delay
        read_critical_sensor();
        sensor_mutex->give();
    } else {
        // Use cached data if mutex unavailable
        use_cached_sensor_data();
    }
}

// Non-real-time thread can use longer timeouts
void background_task() {
    if (config_mutex->take(1000)) {  // Up to 1 second wait
        update_configuration();
        config_mutex->give();
    }
}
```

### Memory and Performance Optimization

```cpp
class OptimizedSemaphoreUsage {
private:
    // Minimize semaphore scope for better performance
    AP_HAL::Semaphore *_data_mutex;
    volatile bool _cached_valid = false;
    uint32_t _cached_value = 0;
    
public:
    uint32_t get_optimized_value() {
        // Check cache first without locking
        if (_cached_valid) {
            return _cached_value;
        }
        
        // Only lock when cache miss occurs
        if (_data_mutex->take_nonblocking()) {
            _cached_value = expensive_calculation();
            _cached_valid = true;
            _data_mutex->give();
            return _cached_value;
        }
        
        // Return stale data if lock unavailable
        return _cached_value;
    }
    
    void invalidate_cache() {
        WITH_SEMAPHORE(_data_mutex);
        _cached_valid = false;
    }
};
```

## Best Practices

### 1. Choose the Right Semaphore Type
- **Counting Semaphore**: Use for protecting shared resources and implementing mutual exclusion
- **Binary Semaphore**: Use for event signaling and producer-consumer synchronization

### 2. Use RAII Patterns
```cpp
// PREFERRED: Automatic cleanup with RAII
void preferred_approach() {
    WITH_SEMAPHORE(resource_mutex);
    access_shared_resource();
    // Automatic cleanup on scope exit
}

// DISCOURAGED: Manual management prone to errors
void discouraged_approach() {
    if (resource_mutex->take(100)) {
        access_shared_resource();
        resource_mutex->give();  // Easy to forget in error paths
    }
}
```

### 3. Handle Timeouts Appropriately
```cpp
void robust_timeout_handling() {
    if (critical_mutex->take(100)) {
        perform_critical_operation();
        critical_mutex->give();
    } else {
        // Log timeout for debugging
        gcs().send_text(MAV_SEVERITY_WARNING, "Critical mutex timeout");
        
        // Implement fallback behavior
        perform_safe_fallback_operation();
    }
}
```

### 4. ISR-Safe Communication
```cpp
// Interrupt service routine
void sensor_isr() {
    // Read hardware register
    sensor_data_register = read_sensor_hw();
    
    // Signal main thread using ISR-safe method
    sensor_ready_semaphore->signal_ISR();
}

// Main thread processing
void main_sensor_loop() {
    while (running) {
        if (sensor_ready_semaphore->wait(10000)) {  // 10ms timeout
            process_sensor_data(sensor_data_register);
        }
    }
}
```

### 5. Performance Monitoring
```cpp
class SemaphorePerformanceMonitor {
private:
    AP_HAL::Semaphore *_monitored_mutex;
    uint32_t _contention_count = 0;
    uint32_t _timeout_count = 0;
    
public:
    bool monitored_take(uint32_t timeout_ms) {
        uint32_t start_time = AP_HAL::millis();
        
        bool acquired = _monitored_mutex->take(timeout_ms);
        
        uint32_t wait_time = AP_HAL::millis() - start_time;
        
        if (!acquired) {
            _timeout_count++;
        } else if (wait_time > 1) {  // More than 1ms wait indicates contention
            _contention_count++;
        }
        
        return acquired;
    }
    
    void report_statistics() {
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Mutex stats: %u contentions, %u timeouts",
                       (unsigned)_contention_count, 
                       (unsigned)_timeout_count);
    }
};
```

## Constants and Definitions

### HAL_SEMAPHORE_BLOCK_FOREVER
```cpp
/**
 * @brief Constant for indefinite blocking semaphore operations
 * 
 * @details Special timeout value (0) that indicates the calling thread
 *          should block indefinitely until the semaphore becomes available.
 * 
 * @note Value is 0, but use the named constant for code clarity
 * @warning Use with caution as this can cause indefinite thread blocking
 */
#define HAL_SEMAPHORE_BLOCK_FOREVER 0
```

## Integration with ArduPilot Systems

### Vehicle Control Integration
```cpp
// Example: Protecting vehicle attitude data
class AttitudeProtection {
private:
    AP_HAL::Semaphore *_attitude_mutex;
    
public:
    void update_attitude_safe(float roll, float pitch, float yaw) {
        WITH_SEMAPHORE(_attitude_mutex);
        
        // Thread-safe attitude update
        ahrs.set_attitude(roll, pitch, yaw);
    }
    
    void get_attitude_safe(float &roll, float &pitch, float &yaw) {
        WITH_SEMAPHORE(_attitude_mutex);
        
        // Thread-safe attitude read
        ahrs.get_attitude(roll, pitch, yaw);
    }
};
```

### Sensor Data Protection
```cpp
// Example: Protecting IMU sensor data
class IMUDataProtection {
private:
    AP_HAL::Semaphore *_imu_mutex;
    AP_HAL::BinarySemaphore *_imu_ready;
    
public:
    // ISR callback from IMU
    void imu_data_ready_isr() {
        _imu_ready->signal_ISR();
    }
    
    // Main loop IMU processing
    void update_imu() {
        if (_imu_ready->wait_nonblocking()) {
            WITH_SEMAPHORE(_imu_mutex);
            
            // Process new IMU data
            ins.update();
        }
    }
};
```

---

*This documentation covers the complete AP_HAL semaphore API for ArduPilot's real-time embedded system. The semaphore subsystem is critical for maintaining thread safety and enabling reliable inter-thread communication in the safety-critical autonomous vehicle control environment.*

**Source Code References:**
- Implementation: `libraries/AP_HAL/Semaphores.h`, `libraries/AP_HAL/Semaphores.cpp`
- Platform-specific implementations in `libraries/AP_HAL_*/` directories
- Usage examples throughout ArduPilot codebase demonstrating real-world applications

**Related Documentation:**
- AP_HAL Threading Model
- Real-Time Task Scheduling
- Interrupt Service Routine Guidelines
- ArduPilot Coding Standards