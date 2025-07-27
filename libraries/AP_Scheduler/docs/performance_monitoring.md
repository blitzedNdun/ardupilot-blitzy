# AP_Scheduler Performance Monitoring Guide

## Overview

The ArduPilot AP_Scheduler performance monitoring system provides comprehensive real-time analysis of scheduler behavior and system performance for autonomous vehicle control applications. The monitoring system operates at the core of ArduPilot's deterministic control loops, measuring execution times with microsecond precision and providing statistical analysis essential for flight safety and system reliability.

This guide covers the complete performance monitoring capabilities provided by the `PerfInfo` class, including loop timing statistics, per-task performance tracking, diagnostic procedures, and troubleshooting techniques for maintaining optimal system performance.

## Architecture and Design

### Core Components

The performance monitoring system consists of three main components:

1. **Main Loop Performance Monitoring**: Tracks overall scheduler loop execution timing
2. **Per-Task Performance Tracking**: Monitors individual scheduled task execution statistics  
3. **Statistical Analysis Engine**: Provides running calculations for performance metrics

### Key Design Principles

- **Real-time Operation**: All monitoring operations execute in microseconds without affecting control performance
- **Memory Efficiency**: Uses running statistical calculations to avoid storing individual samples
- **Safety Integration**: Provides performance data for failsafe decision making
- **Diagnostic Support**: Enables comprehensive system health assessment and troubleshooting

## Main Loop Performance Monitoring

### Loop Timing Statistics

The system maintains comprehensive timing statistics for the main scheduler loop:

#### Basic Timing Metrics

```cpp
// Access main loop performance data
uint16_t total_loops = perf_info.get_num_loops();           // Total measured loops
uint32_t max_time = perf_info.get_max_time();              // Maximum execution time (μs)
uint32_t min_time = perf_info.get_min_time();              // Minimum execution time (μs)  
uint32_t avg_time = perf_info.get_avg_time();              // Average execution time (μs)
uint32_t stddev_time = perf_info.get_stddev_time();        // Standard deviation (μs)
uint16_t overruns = perf_info.get_num_long_running();      // Loops exceeding threshold
```

#### Statistical Implementation

The system uses **Welford's online algorithm** for computing running statistics without storing individual samples:

- **Mean (μ)**: `sigma_time / loop_count`
- **Variance (σ²)**: `(sigmasquared_time - (sigma_time²)/loop_count) / loop_count`
- **Standard Deviation (σ)**: `sqrt(variance)`

This approach provides O(1) memory usage regardless of measurement duration, enabling continuous operation over extended periods.

#### Filtered Loop Time for Control Algorithms

The system maintains a filtered estimate of loop timing specifically for flight control integration:

```cpp
float filtered_time = perf_info.get_filtered_time();       // Filtered time in seconds
float filtered_rate = perf_info.get_filtered_loop_rate_hz(); // Effective rate in Hz
```

**Filter Characteristics:**
- **Algorithm**: Exponential moving average with α=0.01, β=0.99
- **Formula**: `filtered_time(n) = 0.99 × filtered_time(n-1) + 0.01 × current_time`
- **Purpose**: Provides stable G_Dt (delta time) for control algorithms
- **Outlier Rejection**: Excludes measurements exceeding reasonable bounds to prevent filter corruption

### Overrun Detection

The system automatically detects and counts loop executions that exceed performance thresholds:

**Overtime Threshold Calculation:**
```
overtime_threshold = (1,000,000 / target_rate_hz) × 1.2
```

This provides 20% tolerance for normal timing variations while detecting genuine performance issues.

## Per-Task Performance Monitoring

### TaskInfo Structure

Individual task performance is tracked using the `TaskInfo` structure:

```cpp
struct TaskInfo {
    uint16_t max_time_us;      // Maximum execution time
    uint16_t min_time_us;      // Minimum execution time  
    uint32_t elapsed_time_us;  // Cumulative execution time
    uint16_t tick_count;       // Number of executions
    uint16_t overrun_count;    // Times task exceeded allocation
    uint16_t slip_count;       // Times task was delayed
};
```

### Task Performance Allocation

Enable per-task monitoring by allocating TaskInfo memory:

```cpp
// Allocate monitoring for up to 50 tasks
perf_info.allocate_task_info(50);

// Update task performance (called by scheduler)
perf_info.update_task_info(task_index, execution_time_us, overrun_occurred);

// Access task performance data
const PerfInfo::TaskInfo* task_stats = perf_info.get_task_info(task_index);
if (task_stats != nullptr) {
    uint16_t avg_time = task_stats->elapsed_time_us / task_stats->tick_count;
    float overrun_rate = (float)task_stats->overrun_count / task_stats->tick_count;
}
```

### @SYS/tasks.txt Interface

Task performance data is accessible through the virtual filesystem interface at `@SYS/tasks.txt`:

**Example Output:**
```
fast_loop        MIN= 145 MAX= 180 AVG= 155 OVR=  0 SLP=  0, TOT= 15.5%
rc_loop          MIN=  25 MAX=  85 AVG=  35 OVR=  2 SLP=  0, TOT=  3.5%
throttle_loop    MIN=  45 MAX= 120 AVG=  65 OVR=  1 SLP=  0, TOT=  6.5%
update_GPS       MIN=  80 MAX= 250 AVG= 125 OVR=  0 SLP=  0, TOT= 12.5%
```

**Field Descriptions:**
- **MIN**: Minimum execution time in microseconds
- **MAX**: Maximum execution time in microseconds  
- **AVG**: Average execution time in microseconds
- **OVR**: Number of times task exceeded its time allocation
- **SLP**: Number of times task execution was delayed (slip count)
- **TOT**: Total CPU usage percentage relative to system time

## Performance Analysis Techniques

### System Health Assessment

#### 1. Overrun Rate Analysis

Calculate and interpret overrun rates for system health assessment:

```cpp
float calculate_overrun_percentage() {
    uint16_t overruns = perf_info.get_num_long_running();
    uint16_t total = perf_info.get_num_loops();
    return (float)overruns * 100.0f / total;
}

// Health assessment based on overrun rate
float overrun_pct = calculate_overrun_percentage();
if (overrun_pct < 1.0f) {
    // Excellent: System performing optimally
} else if (overrun_pct < 5.0f) {
    // Acceptable: Normal system variations
} else if (overrun_pct < 15.0f) {
    // Concerning: System under stress - investigate
} else {
    // Critical: Immediate action required
}
```

#### 2. Timing Consistency Analysis

Evaluate system timing predictability using standard deviation:

```cpp
void analyze_timing_consistency() {
    uint32_t avg_time = perf_info.get_avg_time();
    uint32_t stddev = perf_info.get_stddev_time();
    float consistency_ratio = (float)stddev / avg_time;
    
    if (consistency_ratio < 0.1f) {
        // Excellent: Very consistent timing
    } else if (consistency_ratio < 0.25f) {
        // Good: Acceptable timing variability
    } else {
        // Poor: High timing variability - investigate causes
    }
}
```

#### 3. Performance Trend Monitoring

Implement trend analysis for performance regression detection:

```cpp
class PerformanceTrendMonitor {
    static constexpr uint8_t HISTORY_SIZE = 10;
    float avg_time_history[HISTORY_SIZE];
    uint8_t history_index = 0;
    
public:
    void update_trend_data() {
        avg_time_history[history_index] = perf_info.get_avg_time();
        history_index = (history_index + 1) % HISTORY_SIZE;
    }
    
    bool detect_performance_regression() {
        // Compare recent average with historical baseline
        float recent_avg = calculate_recent_average();
        float historical_avg = calculate_historical_average();
        return (recent_avg > historical_avg * 1.15f); // 15% degradation threshold
    }
};
```

### Load Average Calculation

Implement system load assessment using performance metrics:

```cpp
float calculate_system_load_average() {
    float target_loop_time = 1000000.0f / loop_rate_hz;  // Target time in μs
    float actual_avg_time = perf_info.get_avg_time();
    return actual_avg_time / target_loop_time;  // Load factor (1.0 = 100% utilization)
}
```

## MAVLink Telemetry Integration

### Performance Telemetry Transmission

The system provides real-time performance telemetry via MAVLink:

```cpp
// Automatic telemetry transmission (called periodically)
perf_info.update_logging();

// Manual telemetry with custom formatting
void send_custom_performance_telemetry() {
    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                  "PERF: %u/%u [%lu:%lu] F=%uHz sd=%lu Ex=%lu",
                  perf_info.get_num_long_running(),
                  perf_info.get_num_loops(),
                  (unsigned long)perf_info.get_max_time(),
                  (unsigned long)perf_info.get_min_time(),
                  (unsigned)(0.5f + perf_info.get_filtered_loop_rate_hz()),
                  (unsigned long)perf_info.get_stddev_time(),
                  (unsigned long)scheduler.get_extra_loop_us());
}
```

**Message Format**: `PERF: overruns/total [max:min] F=rateHz sd=stddev Ex=extra`

### Ground Station Integration

Performance data integrates with ground control stations for real-time monitoring:

- **Mission Planner**: Displays performance metrics in status panels
- **QGroundControl**: Shows scheduler performance in system health views
- **MAVProxy**: Provides command-line performance monitoring tools
- **Custom GCS**: Can access all performance data via MAVLink protocol

## Diagnostic Procedures

### Performance Issue Investigation

#### Step 1: Baseline Establishment

```cpp
void establish_performance_baseline() {
    // Reset all performance counters
    perf_info.reset();
    
    // Run system in minimal configuration for 60 seconds
    // Record baseline metrics for comparison
    
    // Document results
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                  "Baseline: avg=%luμs max=%luμs overruns=%u%%",
                  (unsigned long)perf_info.get_avg_time(),
                  (unsigned long)perf_info.get_max_time(),
                  (unsigned)(perf_info.get_num_long_running() * 100 / perf_info.get_num_loops()));
}
```

#### Step 2: Load Testing Protocol

```cpp
void perform_incremental_load_test() {
    struct FeatureTest {
        const char* name;
        bool (*enable_function)();
        bool (*disable_function)();
    };
    
    FeatureTest features[] = {
        {"Extended Kalman Filter", enable_ekf3, disable_ekf3},
        {"Optical Flow", enable_optflow, disable_optflow},
        {"Precision Landing", enable_prec_land, disable_prec_land},
        // Add more features as needed
    };
    
    for (auto& feature : features) {
        perf_info.reset();  // Clear previous measurements
        feature.enable_function();
        
        // Measure performance for 30 seconds
        uint32_t start_time = AP_HAL::millis();
        while (AP_HAL::millis() - start_time < 30000) {
            // Allow system to operate and collect statistics
            hal.scheduler->delay(100);
        }
        
        // Record impact
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "%s impact: avg=%luμs overruns=%u%%",
                      feature.name,
                      (unsigned long)perf_info.get_avg_time(),
                      (unsigned)(perf_info.get_num_long_running() * 100 / perf_info.get_num_loops()));
    }
}
```

#### Step 3: Task-Level Analysis

```cpp
void analyze_task_performance() {
    // Generate detailed task performance report
    ExpandingString str;
    str.printf("Task Performance Analysis:\n");
    
    for (uint8_t i = 0; i < num_tasks; i++) {
        const PerfInfo::TaskInfo* task = perf_info.get_task_info(i);
        if (task && task->tick_count > 0) {
            const char* task_name = get_task_name(i);  // Vehicle-specific implementation
            task->print(task_name, total_system_time, str);
        }
    }
    
    // Send comprehensive report
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", str.get_string());
}
```

### Common Performance Issues and Solutions

#### Issue: High Overrun Count

**Symptoms**: `get_num_long_running() > 5% of get_num_loops()`

**Diagnostic Steps**:
1. Check individual task performance via `@SYS/tasks.txt`
2. Examine sensor health and communication status
3. Review enabled features and disable non-essential systems
4. Monitor power supply stability and voltage levels

**Solutions**:
```cpp
void handle_high_overrun_count() {
    // Immediate actions
    if (perf_info.get_num_long_running() * 100 / perf_info.get_num_loops() > 15) {
        // Critical overrun rate - emergency response
        disable_non_critical_features();
        reduce_telemetry_rates();
        
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                      "High overrun rate detected - reducing system load");
    }
    
    // Long-term solutions
    // 1. Reduce main loop rate if acceptable for application
    // 2. Disable non-critical features
    // 3. Optimize sensor polling rates
    // 4. Consider hardware upgrade
}
```

#### Issue: High Timing Variability

**Symptoms**: `get_stddev_time() > 25% of get_avg_time()`

**Diagnostic Steps**:
1. Monitor system temperature and thermal management
2. Check power supply quality and voltage stability  
3. Review interrupt sources and handling priorities
4. Analyze timing patterns for periodic variations

**Solutions**:
```cpp
void handle_timing_variability() {
    uint32_t avg = perf_info.get_avg_time();
    uint32_t stddev = perf_info.get_stddev_time();
    
    if (stddev > avg / 4) {  // >25% coefficient of variation
        // High variability detected
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                      "High timing variability: avg=%luμs stddev=%luμs",
                      (unsigned long)avg, (unsigned long)stddev);
        
        // Implement stability improvements
        enable_cpu_frequency_scaling();
        optimize_interrupt_priorities();
        improve_power_supply_filtering();
    }
}
```

#### Issue: Filtered Rate Below Target

**Symptoms**: `get_filtered_loop_rate_hz() < 90% of target rate`

**Solutions**:
```cpp
void handle_low_filtered_rate() {
    float filtered_rate = perf_info.get_filtered_loop_rate_hz();
    float target_rate = get_target_loop_rate();
    
    if (filtered_rate < target_rate * 0.9f) {
        // Sustained system overload detected
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR,
                      "System overload: rate=%0.1fHz target=%0.1fHz",
                      filtered_rate, target_rate);
        
        // Emergency load reduction
        emergency_performance_recovery();
    }
}
```

## Emergency Performance Recovery

### Immediate Response Procedures

```cpp
void emergency_performance_recovery() {
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Initiating emergency performance recovery");
    
    // Step 1: Reduce loop rate to sustainable level
    uint16_t current_rate = get_current_loop_rate();
    uint16_t emergency_rate = current_rate / 2;  // 50% reduction
    set_loop_rate(emergency_rate);
    
    // Step 2: Disable non-essential features immediately
    disable_advanced_navigation();
    disable_computer_vision();
    disable_extended_logging();
    reduce_telemetry_to_minimum();
    
    // Step 3: Reset performance counters for fresh baseline
    perf_info.reset();
    
    // Step 4: Monitor recovery
    monitor_recovery_progress();
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                  "Emergency recovery complete - monitoring stability");
}

void monitor_recovery_progress() {
    static uint32_t recovery_start_time = AP_HAL::millis();
    static uint8_t recovery_check_count = 0;
    
    if (AP_HAL::millis() - recovery_start_time > 10000) {  // 10 second intervals
        recovery_check_count++;
        
        float overrun_rate = perf_info.get_num_long_running() * 100.0f / perf_info.get_num_loops();
        float filtered_rate = perf_info.get_filtered_loop_rate_hz();
        
        if (overrun_rate < 5.0f && filtered_rate > get_target_loop_rate() * 0.95f) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                          "Performance recovery successful after %u checks", 
                          recovery_check_count);
            return;
        }
        
        if (recovery_check_count >= 6) {  // 60 seconds of monitoring
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                          "Performance recovery incomplete - hardware limitations possible");
        }
        
        recovery_start_time = AP_HAL::millis();
    }
}
```

## Integration with Vehicle Systems

### Failsafe System Integration

The performance monitoring system integrates with ArduPilot failsafe mechanisms:

```cpp
void check_performance_failsafe_conditions() {
    // Monitor for sustained performance degradation
    static uint32_t performance_warning_start = 0;
    
    float overrun_rate = perf_info.get_num_long_running() * 100.0f / perf_info.get_num_loops();
    
    if (overrun_rate > 20.0f) {  // 20% overrun rate threshold
        if (performance_warning_start == 0) {
            performance_warning_start = AP_HAL::millis();
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                          "Performance degradation detected - monitoring");
        }
        
        // Trigger failsafe after 30 seconds of poor performance
        if (AP_HAL::millis() - performance_warning_start > 30000) {
            trigger_performance_failsafe();
        }
    } else {
        performance_warning_start = 0;  // Reset warning timer
    }
}

void trigger_performance_failsafe() {
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, 
                  "Performance failsafe triggered - entering safe mode");
                  
    // Force vehicle into stable flight mode
    set_mode_from_failsafe(Mode::Number::RTL);
    
    // Reduce system load to absolute minimum
    emergency_performance_recovery();
    
    // Log event for post-flight analysis
    AP::logger().WriteStreaming("PFAI", "TimeUS,Reason,OverrunPct,AvgTime", 
                               "QsI", AP_HAL::micros64(), "PERFORMANCE", 
                               (int32_t)(overrun_rate * 100), 
                               perf_info.get_avg_time());
}
```

### Parameter System Integration

Performance monitoring parameters can be configured via the parameter system:

```cpp
// Example parameter definitions (in vehicle-specific parameter files)
AP_GROUPINFO("SCHED_DEBUG",    1, AP_Scheduler, debug_flags, 0),
AP_GROUPINFO("SCHED_LOOP_RATE", 2, AP_Scheduler, loop_rate_hz, 400),
AP_GROUPINFO("PERF_MON_ENABLE", 3, AP_Scheduler, perf_mon_enable, 1),
```

## Best Practices and Recommendations

### Performance Monitoring Best Practices

1. **Continuous Monitoring**: Enable performance monitoring during all operations
2. **Baseline Documentation**: Establish performance baselines for each vehicle configuration
3. **Trend Analysis**: Monitor performance trends over time to detect degradation
4. **Load Testing**: Regularly test system performance under maximum expected loads
5. **Hardware Validation**: Verify performance requirements during hardware selection

### Development and Testing Guidelines

```cpp
// Development debugging support
#ifdef AP_SCHEDULER_DEBUG_ENABLED
void debug_performance_analysis() {
    // Enhanced debugging information
    perf_info.ignore_this_loop();  // Exclude debug overhead
    
    // Comprehensive system state analysis
    analyze_memory_usage();
    analyze_interrupt_timing();
    analyze_sensor_communication();
    
    // Generate detailed performance report
    generate_detailed_performance_report();
}
#endif
```

### Production Deployment Considerations

1. **Performance Thresholds**: Configure appropriate overrun thresholds for operational environment
2. **Telemetry Integration**: Ensure ground stations can display performance metrics
3. **Logging Configuration**: Enable performance logging for post-flight analysis
4. **Failsafe Integration**: Configure performance-based failsafe responses
5. **Maintenance Procedures**: Establish regular performance health checks

## Conclusion

The AP_Scheduler performance monitoring system provides comprehensive real-time analysis capabilities essential for maintaining flight safety and system reliability in ArduPilot autonomous vehicles. Through proper understanding and utilization of these monitoring capabilities, operators can ensure optimal performance, detect issues early, and maintain stable flight control under all operational conditions.

The system's combination of statistical analysis, real-time telemetry, diagnostic procedures, and failsafe integration makes it an indispensable tool for both development and operational phases of ArduPilot deployment. Regular use of these monitoring capabilities helps ensure that the sophisticated autonomous vehicle control systems continue to operate safely and reliably throughout their operational lifetime.

For additional support and advanced diagnostic procedures, consult the ArduPilot development community and reference the extensive documentation available through the official ArduPilot documentation system.