# AP_Scheduler Library

## Overview

The AP_Scheduler library provides ArduPilot's core real-time task scheduling system, serving as the fundamental timing foundation for all autonomous vehicle control operations. This safety-critical subsystem manages deterministic task execution at configurable rates up to 8kHz, ensuring precise timing for flight control, navigation, sensor processing, and safety monitoring across all ArduPilot vehicle types including planes, multirotors, helicopters, rovers, boats, submarines, and hybrid configurations.

**Source:** `/libraries/AP_Scheduler/AP_Scheduler.cpp`, `/libraries/AP_Scheduler/AP_Scheduler.h`  
**Integration:** AP_Vehicle task registration, AP_InertialSensor synchronization, AP_Logger performance monitoring

The scheduler operates as ArduPilot's real-time task orchestrator, implementing a priority-based cooperative multitasking system with advanced performance monitoring, adaptive resource management, and comprehensive safety interlocks. With over 1 million active installations worldwide, the scheduler provides microsecond-level timing precision essential for maintaining vehicle stability and ensuring 99.9% uptime reliability in normal operating conditions.

## Architecture

The AP_Scheduler implements a hierarchical task management architecture with four primary components working together to provide deterministic real-time execution:

```mermaid
classDiagram
    class AP_Scheduler {
        +init(tasks, num_tasks, log_bit)
        +loop()
        +run(time_available)
        +tick()
        +get_loop_rate_hz() uint16_t
        +load_average() float
        +time_available_usec() uint16_t
        +task_info(ExpandingString)
        -_vehicle_tasks Task*
        -_common_tasks Task*
        -_tick_counter uint16_t
        -_last_run uint16_t*
        -_rsem HAL_Semaphore
    }
    
    class Task {
        +function task_fn_t
        +name char*
        +rate_hz float
        +max_time_micros uint16_t
        +priority uint8_t
    }
    
    class PerfInfo {
        +get_filtered_time() float
        +get_filtered_loop_rate_hz() float
        +update(loop_time_s)
        +reset()
        -_filtered_loop_time float
        -_loop_count uint32_t
        -_min_time float
        -_max_time float
    }
    
    class HAL_Semaphore {
        +take(timeout_ms) bool
        +give()
    }
    
    AP_Scheduler --> Task : manages
    AP_Scheduler --> PerfInfo : monitors
    AP_Scheduler --> HAL_Semaphore : synchronizes
    Task --> task_fn_t : executes
    
    note for AP_Scheduler "Singleton pattern\nReal-time execution\nPriority-based scheduling"
    note for Task "SCHED_TASK_CLASS macro\nTiming constraints\nPriority management"
    note for PerfInfo "Statistical analysis\nExponential filtering\nOverrun detection"
```

### Core Components

#### AP_Scheduler Class
The central orchestrator managing all scheduled task execution with the following responsibilities:
- **Task Registration**: Manages both vehicle-specific and common system tasks through unified task tables
- **Timing Control**: Maintains precise execution timing at configured rates from 1Hz to 8kHz 
- **Priority Management**: Implements priority-based task selection with adaptive load balancing
- **Performance Monitoring**: Integrates comprehensive timing analysis and system health tracking
- **Thread Safety**: Provides recursive semaphore protection for multi-threaded environments

#### Task Structure
Defines individual scheduled tasks with complete timing and execution specifications:
- **Function Binding**: Links C++ class methods using FUNCTOR_BIND for type-safe execution
- **Rate Configuration**: Specifies target execution frequency with microsecond precision timing
- **Time Constraints**: Enforces maximum execution time limits preventing task overruns
- **Priority Levels**: Assigns execution priority from 0 (highest) to 255 (lowest) for deterministic scheduling
- **Debug Information**: Includes human-readable names for performance monitoring and debugging

#### PerfInfo Performance Monitor
Comprehensive real-time performance analysis system providing:
- **Statistical Analysis**: Running calculations of mean, variance, and standard deviation for loop timing
- **Exponential Filtering**: Smoothed timing estimates using α=0.02 filtering for noise reduction
- **Overrun Detection**: Identification and counting of tasks exceeding their time allocations
- **Load Analysis**: System utilization calculations and trending for adaptive management
- **Telemetry Integration**: MAVLink-compatible performance data for ground control station monitoring

#### HAL_Semaphore Integration
Thread-safe coordination through Hardware Abstraction Layer semaphores:
- **Recursive Locking**: Same-thread multiple acquisition without deadlock risk
- **Critical Section Protection**: Atomic updates to scheduler state during configuration changes
- **Cross-Platform Support**: Consistent synchronization across ChibiOS, Linux, ESP32, and SITL platforms

## Key Components

### Task Definition Macros

The scheduler provides two primary macros for creating task table entries with automatic function binding and parameter validation:

#### SCHED_TASK_CLASS Macro
```cpp
/**
 * @brief Primary task definition macro for vehicle-specific class methods
 * @param classname Vehicle class name (e.g., Copter, Plane, Rover)
 * @param classptr Pointer to vehicle class instance
 * @param func Method name to execute as scheduled task
 * @param _rate_hz Execution rate in Hertz (1-8000Hz)
 * @param _max_time_micros Maximum execution time in microseconds
 * @param _priority Task priority (0=highest, 255=lowest)
 */
#define SCHED_TASK_CLASS(classname, classptr, func, _rate_hz, _max_time_micros, _priority)
```

#### FAST_TASK_CLASS Macro
```cpp
/**
 * @brief Fast task definition for highest-priority control loops
 * @param classname Vehicle class implementing the fast task
 * @param classptr Pointer to vehicle class instance  
 * @param func Method name for fast task execution
 * @note Fast tasks execute every scheduler tick with FAST_TASK_PRI0 priority
 */
#define FAST_TASK_CLASS(classname, classptr, func)
```

### Priority System

The scheduler implements a sophisticated priority management system with three categories:

| Priority Range | Usage Category | Typical Tasks | Execution Guarantee |
|---------------|----------------|---------------|-------------------|
| **0-2** | Critical Control | Attitude control, motor mixing | Every tick execution |
| **3-10** | Navigation | Position control, sensor fusion | High-rate execution |
| **11-50** | Vehicle Functions | Mode management, RC processing | Moderate-rate execution |
| **51-100** | Communication | Telemetry, parameter updates | Background execution |
| **101-255** | Diagnostics | Logging, performance monitoring | Low-rate execution |

**Fast Task Priorities:**
- `FAST_TASK_PRI0`: Highest priority for critical control loops
- `FAST_TASK_PRI1`: Secondary fast tasks for important sensor processing  
- `FAST_TASK_PRI2`: Lowest fast task priority for non-critical high-rate functions

### Performance Monitoring

The integrated PerfInfo system provides comprehensive performance analysis:

```cpp
// Access performance metrics
float loop_time = scheduler.get_filtered_loop_time();     // Filtered execution time
float loop_rate = scheduler.get_filtered_loop_rate_hz();  // Actual achieved rate
float system_load = scheduler.load_average();             // CPU utilization percentage
uint16_t available_time = scheduler.time_available_usec(); // Remaining task time
```

**Key Performance Indicators:**
- **Loop Timing**: Target vs. actual execution timing with microsecond precision
- **System Load**: CPU utilization percentage with adaptive threshold management
- **Task Overruns**: Detection and counting of tasks exceeding time allocations
- **Timing Jitter**: Statistical analysis of execution time variance and stability

## Integration Guide

### Basic Scheduler Setup

```cpp
#include <AP_Scheduler/AP_Scheduler.h>

// Define vehicle-specific task table
const AP_Scheduler::Task scheduler_tasks[] = {
    // Critical control tasks (Priority 0-2)
    SCHED_TASK_CLASS(Copter, &copter, fast_loop,        400, 150,  0),  // Attitude control
    SCHED_TASK_CLASS(Copter, &copter, rc_loop,           50,  50,  3),  // RC input processing
    
    // Navigation tasks (Priority 3-10) 
    SCHED_TASK_CLASS(Copter, &copter, update_GPS,        50, 200, 10),  // GPS processing
    SCHED_TASK_CLASS(Copter, &copter, update_optical_flow, 200, 160, 8), // Optical flow
    
    // Vehicle functions (Priority 11-50)
    SCHED_TASK_CLASS(Copter, &copter, throttle_loop,     50,  75, 15),  // Throttle management
    SCHED_TASK_CLASS(Copter, &copter, update_batt,       10, 100, 20),  // Battery monitoring
    
    // Communication tasks (Priority 51-100)
    SCHED_TASK_CLASS(Copter, &copter, gcs_retry_deferred, 50,  50, 60), // GCS communication
    SCHED_TASK_CLASS(Copter, &copter, gcs_data_stream_send, 50, 550, 70), // Telemetry
    
    // Logging and diagnostics (Priority 101-255)
    SCHED_TASK_CLASS(Copter, &copter, ten_hz_logging,    10, 300, 120), // System logging
    SCHED_TASK_CLASS(Copter, &copter, compass_cal_update, 100, 100, 200), // Compass calibration
};

// Vehicle initialization
void Copter::setup() {
    // Initialize scheduler with task table and performance logging
    scheduler.init(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), MASK_LOG_PM);
}

// Main vehicle loop
void loop() {
    // This should be the ONLY statement in the main loop
    scheduler.loop();
}
```

### Advanced Task Management

```cpp
// Fast task registration for critical control loops
const AP_Scheduler::Task fast_tasks[] = {
    FAST_TASK_CLASS(Copter, &copter, ahrs_update),        // AHRS sensor fusion
    FAST_TASK_CLASS(Copter, &copter, attitude_control),   // Attitude stabilization
};

// Time-aware task implementation
void Copter::adaptive_navigation_task() {
    uint16_t time_remaining = scheduler.time_available_usec();
    
    if (time_remaining > 500) {
        // Sufficient time for complete processing
        perform_full_navigation_update();
    } else if (time_remaining > 200) {
        // Limited time - essential processing only
        perform_critical_navigation_update();
    } else {
        // Very limited time - defer to next cycle
        return;
    }
}

// Performance monitoring integration
void Copter::monitor_scheduler_performance() {
    float current_load = scheduler.load_average();
    
    if (current_load > 0.9f) {
        // System heavily loaded - reduce non-critical functions
        gcs().send_text(MAV_SEVERITY_WARNING, "High CPU load: %.1f%%", current_load * 100);
        reduce_telemetry_rates();
    }
    
    // Log performance data for analysis
    scheduler.Log_Write_Performance();
}
```

### Thread Safety Considerations

```cpp
// Safe multi-threaded access to scheduler data
void background_performance_analysis() {
    AP_Scheduler *sched = AP_Scheduler::get_singleton();
    
    // Use RAII wrapper for automatic semaphore management
    WITH_SEMAPHORE(sched->get_semaphore());
    
    // Safe access to scheduler internal data
    float current_load = sched->load_average();
    uint16_t tick_count = sched->ticks();
    
    // Perform analysis with consistent data
    analyze_performance_trends(current_load, tick_count);
    
    // Semaphore automatically released when scope exits
}
```

## Configuration Parameters

The AP_Scheduler system provides runtime configuration through the ArduPilot parameter system:

### SCHED_DEBUG (Range: 0-3, Default: 0)
**Description:** Controls scheduler debugging output and diagnostic information level
- **0 (Disabled):** No debug output for optimal performance
- **2 (ShowSlips):** Display messages when tasks are delayed due to CPU load
- **3 (ShowOverruns):** Display messages when tasks exceed their time limits

**Safety Implications:** Debug levels above 0 may impact real-time performance. Use judiciously during development and disable for production flights.

```cpp
// Enable overrun detection during development
scheduler_debug.set(3);  // Shows timing violations

// Production configuration
scheduler_debug.set(0);  // Minimal overhead
```

### SCHED_LOOP_RATE (Range: 50-400Hz, Default: 400Hz Copter/50Hz Plane)
**Description:** Main scheduler loop execution rate controlling the fundamental timing quantum for all task scheduling
- **50Hz:** Standard for fixed-wing aircraft with slower aerodynamic response
- **400Hz:** Default for multirotors requiring rapid attitude control
- **800Hz:** High-performance systems with powerful processors
- **Custom:** Platform-specific optimization based on computational capacity

**Safety Implications:** Loop rates must be achievable by the target hardware. Excessive rates cause timing violations and control instabilities.

```cpp
// High-performance multirotor configuration
scheduler_loop_rate.set(800);  // Requires powerful processor

// Standard configuration
scheduler_loop_rate.set(400);  // Balanced performance/compatibility

// Conservative configuration for resource-constrained systems
scheduler_loop_rate.set(200);  // Stable operation priority
```

### SCHED_OPTIONS (Bitmask, Default: 0)
**Description:** Optional scheduler features and behavioral modifications
- **Bit 0 (RECORD_TASK_INFO):** Enable detailed per-task performance information recording

**Memory Impact:** Task information recording adds ~32 bytes per task but provides valuable diagnostic data for optimization and troubleshooting.

```cpp
// Enable comprehensive task monitoring
scheduler_options.set(1);  // Bit 0: RECORD_TASK_INFO

// Performance-optimized configuration
scheduler_options.set(0);  // Minimal memory usage
```

## Usage Examples

### Example 1: Basic Multirotor Scheduler Configuration

```cpp
#include <AP_Scheduler/AP_Scheduler.h>

class Copter {
private:
    AP_Scheduler scheduler;
    
    // Task implementations
    void fast_loop();          // 400Hz attitude control
    void rc_loop();           // 50Hz RC input processing  
    void update_GPS();        // 10Hz GPS processing
    void ten_hz_logging();    // 10Hz system logging
    
public:
    void setup();
    void loop();
};

// Define comprehensive task table for multirotor vehicle
const AP_Scheduler::Task Copter::scheduler_tasks[] = {
    // Critical flight control (Priority 0-5)
    SCHED_TASK_CLASS(Copter, this, fast_loop,         400, 150,  0),  // Attitude control
    SCHED_TASK_CLASS(Copter, this, rc_loop,            50,  50,  3),  // RC input
    SCHED_TASK_CLASS(Copter, this, throttle_loop,      50,  75,  5),  // Throttle
    
    // Navigation and sensors (Priority 6-15)
    SCHED_TASK_CLASS(Copter, this, update_GPS,         10, 200, 10),  // GPS processing
    SCHED_TASK_CLASS(Copter, this, update_optical_flow, 200, 160, 8), // Optical flow
    SCHED_TASK_CLASS(Copter, this, read_AHRS,          400,  20,  6),  // AHRS update
    
    // System monitoring and communication (Priority 16-100)
    SCHED_TASK_CLASS(Copter, this, update_batt,        10, 100, 20),  // Battery monitor
    SCHED_TASK_CLASS(Copter, this, gcs_data_stream_send, 50, 550, 70), // Telemetry
    SCHED_TASK_CLASS(Copter, this, ten_hz_logging,     10, 300, 90),  // Data logging
};

void Copter::setup() {
    // Initialize scheduler with performance logging enabled
    scheduler.init(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), MASK_LOG_PM);
    
    // Configure for high-performance operation
    if (hal.util->get_cpu_mhz() > 168) {
        // High-performance processor - can handle higher rates
        scheduler._loop_rate_hz.set(800);
        scheduler._options.set(1);  // Enable detailed task info
    }
}

void Copter::loop() {
    // Main scheduler execution - should be only statement in main loop
    scheduler.loop();
}

// Critical attitude control task implementation
void Copter::fast_loop() {
    // Must complete within 150 microseconds at 400Hz
    read_AHRS();
    update_attitude_control();
    
    // Adaptive processing based on available time
    uint16_t time_remaining = scheduler.time_available_usec();
    if (time_remaining > 50) {
        // Extra time available - perform additional processing
        update_throttle_hover();
    }
}
```

### Example 2: Performance Monitoring and Adaptive Management

```cpp
class PerformanceManager {
private:
    AP_Scheduler *scheduler;
    uint32_t last_overrun_count;
    float load_history[10];
    uint8_t history_index;
    
public:
    void init() {
        scheduler = AP_Scheduler::get_singleton();
        last_overrun_count = 0;
        history_index = 0;
        memset(load_history, 0, sizeof(load_history));
    }
    
    // Called at 1Hz for system health monitoring
    void monitor_system_performance() {
        float current_load = scheduler->load_average();
        float loop_time = scheduler->get_filtered_loop_time();
        float target_time = scheduler->get_loop_period_s();
        
        // Update load history for trending analysis
        load_history[history_index] = current_load;
        history_index = (history_index + 1) % 10;
        
        // Calculate performance metrics
        float efficiency = target_time / loop_time;
        bool performance_degraded = efficiency < 0.8f;
        bool high_load = current_load > 0.85f;
        
        // Adaptive system management based on performance
        if (performance_degraded || high_load) {
            // System under stress - implement load reduction
            reduce_non_critical_processing();
            
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "Performance: Load=%.1f%% Efficiency=%.1f%%", 
                          current_load * 100, efficiency * 100);
        } else if (current_load < 0.5f) {
            // System lightly loaded - can enable additional features
            enable_enhanced_diagnostics();
        }
        
        // Log comprehensive performance data
        scheduler->Log_Write_Performance();
        
        // Generate detailed task information for analysis
        ExpandingString task_info;
        scheduler->task_info(task_info);
        
        // Check for task overruns and timing violations
        analyze_task_performance(task_info.get_string());
    }
    
private:
    void reduce_non_critical_processing() {
        // Reduce telemetry rates
        gcs().set_telemetry_rate_multiplier(0.5f);
        
        // Disable non-essential logging
        AP::logger().set_rate_multiplier(0.7f);
        
        // Reduce sensor update rates for non-critical sensors
        reduce_auxiliary_sensor_rates();
    }
    
    void enable_enhanced_diagnostics() {
        // System has spare capacity - enable detailed monitoring
        scheduler->_options.set(scheduler->_options.get() | 1);  // Enable task info
        
        // Increase diagnostic data collection rates
        increase_diagnostic_rates();
    }
    
    void analyze_task_performance(const char* task_info) {
        // Parse task information for automated health analysis
        if (strstr(task_info, "OVERRUN") != nullptr) {
            // Task overruns detected - trigger detailed analysis
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "Task overruns detected - investigating");
            log_detailed_task_analysis();
        }
        
        // Check for consistent timing violations
        if (strstr(task_info, "LATE") != nullptr) {
            // Tasks missing their timing deadlines
            adjust_task_priorities();
        }
    }
};
```

### Example 3: Custom Vehicle Integration

```cpp
// Custom submarine vehicle with specialized task requirements
class ArduSub {
private:
    AP_Scheduler scheduler;
    
    // Submarine-specific tasks
    void update_depth_control();      // 50Hz depth management
    void update_buoyancy();          // 10Hz buoyancy control
    void update_thrusters();         // 400Hz thruster control
    void monitor_pressure();         // 5Hz pressure monitoring
    void update_leak_detector();     // 1Hz leak detection
    
public:
    void setup();
    void loop();
};

// Submarine-optimized task table
const AP_Scheduler::Task ArduSub::scheduler_tasks[] = {
    // Critical underwater control (adapted priorities for submarine dynamics)
    SCHED_TASK_CLASS(ArduSub, this, update_thrusters,     400, 100,  0),  // Thruster control
    SCHED_TASK_CLASS(ArduSub, this, update_depth_control,  50, 150,  2),  // Depth control
    SCHED_TASK_CLASS(ArduSub, this, rc_loop,               50,  50,  3),  // RC input
    
    // Underwater navigation (specialized for submarine environment)
    SCHED_TASK_CLASS(ArduSub, this, update_buoyancy,       10, 200,  8),  // Buoyancy
    SCHED_TASK_CLASS(ArduSub, this, update_GPS_surface,     1, 300, 12),  // Surface GPS
    SCHED_TASK_CLASS(ArduSub, this, update_sonar,          20, 100,  6),  // Sonar ranging
    
    // Safety systems (submarine-specific safety monitoring)
    SCHED_TASK_CLASS(ArduSub, this, monitor_pressure,       5, 100, 15),  // Pressure safety
    SCHED_TASK_CLASS(ArduSub, this, update_leak_detector,   1, 150, 10),  // Leak detection
    SCHED_TASK_CLASS(ArduSub, this, emergency_surface_check, 1, 200,  5), // Emergency surface
    
    // Standard communication and logging
    SCHED_TASK_CLASS(ArduSub, this, gcs_data_stream_send, 10, 400, 70),  // Telemetry  
    SCHED_TASK_CLASS(ArduSub, this, ten_hz_logging,       10, 250, 90),  // Data logging
};

void ArduSub::setup() {
    // Submarine-optimized scheduler configuration
    scheduler.init(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), MASK_LOG_PM);
    
    // Conservative loop rate for underwater stability
    scheduler._loop_rate_hz.set(100);  // 100Hz for stable underwater control
    
    // Enable comprehensive monitoring for safety-critical underwater operation
    scheduler._options.set(1);  // Detailed task information
    scheduler._debug.set(2);    // Show task slips for development
}

void ArduSub::loop() {
    scheduler.loop();
}

// Safety-critical depth control implementation with adaptive timing
void ArduSub::update_depth_control() {
    uint16_t time_available = scheduler.time_available_usec();
    
    // Always perform critical depth safety check
    check_depth_safety_limits();
    
    if (time_available > 100) {
        // Sufficient time for full depth control algorithm
        calculate_depth_error();
        update_depth_pid_controller();
        apply_buoyancy_compensation();
    } else if (time_available > 50) {
        // Limited time - essential depth control only
        update_depth_pid_controller();
    } else {
        // Emergency - maintain current depth command
        hold_current_depth();
    }
    
    // Monitor depth control performance
    float depth_error = get_depth_error();
    if (fabsf(depth_error) > 2.0f) {  // 2 meter depth error threshold
        gcs().send_text(MAV_SEVERITY_WARNING, 
                      "Depth control: Error=%.1fm Time=%uus", 
                      depth_error, time_available);
    }
}
```

This comprehensive documentation provides complete guidance for integrating and using the AP_Scheduler system across diverse ArduPilot applications, from basic multirotor configurations to specialized vehicle implementations with safety-critical timing requirements.

## References

### Source Files
- **`AP_Scheduler.cpp`** - Main scheduler implementation with task execution engine and performance monitoring
- **`AP_Scheduler.h`** - Complete scheduler interface with comprehensive API documentation  
- **`PerfInfo.cpp`** - Performance monitoring system with statistical analysis and filtering
- **`PerfInfo.h`** - Performance monitoring interface and measurement infrastructure
- **`AP_Scheduler_config.h`** - Build configuration options and platform-specific settings
- **`examples/Scheduler_test/Scheduler_test.cpp`** - Reference implementation and testing framework

### Integration Points
- **AP_Vehicle Integration:** Vehicle constructor task registration and main loop execution
- **AP_HAL Synchronization:** Hardware timing integration and cross-platform support  
- **AP_InertialSensor Coordination:** IMU data synchronization for control loop timing
- **AP_Logger Performance Data:** High-rate logging of scheduler metrics and task performance
- **Parameter System:** Runtime configuration through SCHED_DEBUG, SCHED_LOOP_RATE, SCHED_OPTIONS
- **MAVLink Telemetry:** Real-time performance monitoring via ground control station integration

### Technical References
- **Real-Time Systems Theory:** Priority-based scheduling algorithms and deterministic timing analysis
- **Control Systems Integration:** Delta-time calculation for PID controllers and state estimation
- **Performance Analysis:** Statistical monitoring and exponential filtering for system optimization
- **Thread Safety:** Semaphore-based synchronization for multi-threaded vehicle architectures
- **Hardware Abstraction:** Cross-platform timing support across ChibiOS, Linux, ESP32, and SITL environments