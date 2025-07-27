# AP_Vehicle Library Troubleshooting Guide

## Table of Contents

1. [Introduction](#introduction)
2. [Common Integration Issues](#common-integration-issues)
3. [Initialization and Lifecycle Problems](#initialization-and-lifecycle-problems)
4. [Performance and Timing Issues](#performance-and-timing-issues)
5. [Parameter System Troubleshooting](#parameter-system-troubleshooting)
6. [Communication and Telemetry Problems](#communication-and-telemetry-problems)
7. [Safety System Debugging](#safety-system-debugging)
8. [Scheduler Integration Issues](#scheduler-integration-issues)
9. [Memory and Resource Problems](#memory-and-resource-problems)
10. [Diagnostic Tools and Techniques](#diagnostic-tools-and-techniques)
11. [Frequently Asked Questions](#frequently-asked-questions)
12. [Advanced Debugging Procedures](#advanced-debugging-procedures)

## Introduction

The AP_Vehicle library serves as the central orchestrator for all ArduPilot autonomous vehicle operations, providing the foundational singleton-based architecture that manages the complete vehicle lifecycle from initialization through operational control to safe shutdown. This troubleshooting guide addresses common integration issues, diagnostic procedures, and performance optimization techniques encountered when working with the AP_Vehicle framework.

**Architecture Overview:**
- **Singleton Pattern**: Single vehicle instance managing all system operations
- **Real-time Control**: 400-8000Hz execution rates for critical flight control
- **Multi-Vehicle Support**: Unified interface for planes, multirotors, rovers, subs, etc.
- **Safety-Critical Design**: Comprehensive failsafe systems and error recovery
- **Hardware Abstraction**: Portable across diverse embedded platforms

**Key Source Files:**
- `/libraries/AP_Vehicle/AP_Vehicle.cpp` - Core implementation with detailed initialization sequence
- `/libraries/AP_Vehicle/AP_Vehicle.h` - Class interface and singleton pattern definition
- `/libraries/AP_Vehicle/AP_Vehicle_config.h` - Compile-time feature configuration

## Common Integration Issues

### Issue 1: Multiple Vehicle Instance Creation

**Symptoms:**
- System panic during startup: "Too many Vehicles"
- Immediate system halt with no further execution
- No LED indicators or communication activity

**Root Cause:**
The AP_Vehicle constructor enforces singleton pattern through explicit validation. Multiple vehicle instances violate this constraint and trigger an intentional system panic.

**Diagnosis:**
```cpp
// Check for multiple global vehicle declarations
// INCORRECT - causes panic:
Copter copter1;
Copter copter2;  // This triggers "Too many Vehicles" panic

// CORRECT - single instance:
Copter copter;
```

**Resolution:**
1. **Identify Multiple Declarations**: Search codebase for multiple vehicle object declarations
2. **Remove Duplicate Instances**: Ensure only one global vehicle object exists
3. **Check Library Dependencies**: Verify no libraries create their own vehicle instances
4. **Validate Build Configuration**: Ensure build system doesn't link multiple vehicle implementations

**Prevention:**
- Use `AP::vehicle()` or `AP_Vehicle::get_singleton()` for vehicle access
- Never declare additional vehicle objects in libraries or user code
- Implement vehicle-specific functionality through the existing singleton

### Issue 2: Null Singleton Access

**Symptoms:**
- Null pointer dereference crashes when calling `AP::vehicle()`
- Functions expecting vehicle instance receive null pointer
- System operates without vehicle control functionality

**Root Cause:**
Vehicle singleton accessed before constructor completion or in builds with `AP_VEHICLE_ENABLED=0`.

**Diagnosis:**
```cpp
// Check singleton availability before use
AP_Vehicle *vehicle = AP::vehicle();
if (vehicle == nullptr) {
    // Vehicle not initialized or disabled in build
    GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Vehicle singleton not available");
    return;
}
```

**Resolution:**
1. **Verify Build Configuration**: Ensure `AP_VEHICLE_ENABLED=1` in vehicle builds
2. **Check Initialization Order**: Verify vehicle construction occurs before usage
3. **Add Null Checks**: Always validate singleton pointer before use
4. **Review Call Context**: Ensure calls occur after vehicle constructor completion

### Issue 3: Parameter System Integration Failures

**Symptoms:**
- Parameters not loaded or saved correctly
- Default values not applied during initialization
- Parameter validation failures preventing vehicle operation

**Root Cause:**
Incorrect parameter metadata setup or AP_Param system integration issues.

**Diagnosis:**
```cpp
// Check parameter system status
if (!AP_Param::configured()) {
    GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Parameter system not configured");
}

// Verify parameter count
uint16_t total_params = AP_Param::count_parameters();
GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Total parameters: %u", total_params);
```

**Resolution:**
1. **Verify var_info[] Table**: Ensure parameter metadata table is properly defined
2. **Check Parameter Groups**: Validate all parameter groups are properly registered
3. **Storage Validation**: Verify EEPROM/Flash storage is functional
4. **Parameter Version Check**: Ensure parameter versions match across firmware updates

## Initialization and Lifecycle Problems

### Issue 4: Extended Initialization Times

**Symptoms:**
- Vehicle takes >30 seconds to complete initialization
- "Initialising ArduPilot" messages repeat for extended periods
- Ground control station timeout during initialization

**Root Cause:**
Slow sensor initialization, storage system delays, or misconfigured hardware.

**Diagnosis:**
```cpp
// Monitor initialization timing
uint32_t init_start = AP_HAL::millis();
// ... initialization code ...
uint32_t init_duration = AP_HAL::millis() - init_start;
GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Init phase completed in %ums", init_duration);
```

**Performance Optimization:**
1. **SD Card Speed**: Check SD card compatibility and reduce clock speed if needed
2. **Sensor Timeouts**: Review sensor initialization timeouts in driver configuration
3. **Storage Access**: Optimize parameter storage access patterns
4. **Communication Setup**: Defer non-critical communication initialization

**Configuration Example:**
```cpp
// In setup() method - optimize sensor initialization order
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    // Reduce SD card speed for compatibility
    if (AP_BoardConfig::get_sdcard_slowdown() != 0) {
        sdcard_stop();
        sdcard_retry();
    }
#endif
```

### Issue 5: Initialization Failures and Hangs

**Symptoms:**
- System hangs during setup() execution
- Initialization never completes
- Watchdog timer resets during startup

**Root Cause:**
Hardware failures, infinite loops in initialization code, or deadlocks in sensor drivers.

**Diagnosis:**
1. **Add Debug Messages**: Insert diagnostic messages throughout initialization sequence
2. **Hardware Validation**: Test individual sensors and peripherals
3. **Watchdog Monitoring**: Check for watchdog reset messages
4. **Timing Analysis**: Measure initialization phase durations

**Recovery Procedures:**
```cpp
// Add initialization stage reporting
void debug_init_stage(const char* stage) {
    static uint32_t last_stage_time = 0;
    uint32_t now = AP_HAL::millis();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Init: %s (+%ums)", stage, now - last_stage_time);
    last_stage_time = now;
}

// Usage in setup():
debug_init_stage("HAL init");
// ... HAL initialization ...
debug_init_stage("Parameter load");
// ... parameter loading ...
```

### Issue 6: Vehicle State Machine Problems

**Symptoms:**
- Incorrect vehicle mode transitions
- Mode changes rejected without clear reason
- Vehicle stuck in specific modes

**Root Cause:**
Mode validation failures, safety system interactions, or parameter constraints.

**Diagnosis:**
```cpp
// Check mode transition validation
bool mode_change_result = vehicle->set_mode(new_mode, ModeReason::GCS_COMMAND);
if (!mode_change_result) {
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mode change to %u failed", new_mode);
    // Check arming status, safety checks, and parameter constraints
}
```

**Resolution Steps:**
1. **Review Mode Requirements**: Check mode-specific prerequisites (GPS, sensors, etc.)
2. **Safety System Status**: Verify pre-arm checks and safety switch status
3. **Parameter Validation**: Ensure mode-related parameters are within valid ranges
4. **Flight Mode Blocking**: Check `FLTMODE_GCSBLOCK` parameter for GCS mode restrictions

## Performance and Timing Issues

### Issue 7: Control Loop Timing Violations

**Symptoms:**
- Main loop execution exceeds 2.5ms deadline
- "Scheduler overrun" messages in logs
- Degraded vehicle control performance and oscillations

**Root Cause:**
Excessive computational load, inefficient algorithms, or hardware performance limitations.

**Diagnosis:**
```cpp
// Monitor loop timing performance
#if AP_SCHEDULER_ENABLED
    float loop_rate = scheduler.get_loop_rate_hz();
    float loop_period = scheduler.get_loop_period_s();
    
    if (loop_period > 0.0025f) {  // 2.5ms deadline
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Loop timing violation: %.1fms (target: %.1fms)", 
                     loop_period * 1000.0f, 1000.0f / loop_rate);
    }
#endif
```

**Performance Optimization:**
1. **Task Priority Review**: Analyze scheduler task priorities and execution times
2. **Algorithm Optimization**: Profile CPU-intensive functions and optimize
3. **Feature Reduction**: Disable non-essential features via configuration
4. **Hardware Upgrade**: Consider platforms with higher performance capabilities

**Timing Optimization Example:**
```cpp
// Optimize gyro FFT processing for performance
#if HAL_GYROFFT_ENABLED
    // Use decimated update rate instead of loop rate for FFT
    if (!notch.params.hasOption(HarmonicNotchFilterParams::Options::LoopRateUpdate)) {
        // Update at 200Hz instead of main loop rate
        const uint32_t now = AP_HAL::millis();
        if (now - _last_notch_update_ms[i] > 5) {
            _last_notch_update_ms[i] = now;
            update_dynamic_notch(notch);
        }
    }
#endif
```

### Issue 8: Memory Allocation Failures

**Symptoms:**
- "Out of memory" errors during initialization
- System instability with random crashes
- Reduced functionality with subsystems failing to initialize

**Root Cause:**
Insufficient RAM for current configuration, memory leaks, or excessive dynamic allocation.

**Diagnosis:**
```cpp
// Monitor memory usage
uint32_t free_memory = hal.util->available_memory();
GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Free RAM: %u bytes", free_memory);

if (free_memory < 10240) {  // Less than 10KB free
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Low memory condition");
}
```

**Memory Optimization:**
1. **Feature Gating**: Disable unused features via `#define` configuration
2. **Buffer Size Reduction**: Reduce buffer sizes for logging and communication
3. **Static Allocation**: Replace dynamic allocation with static alternatives
4. **Memory Pool Management**: Use memory pools for frequent allocations

### Issue 9: Scheduler Task Overruns

**Symptoms:**
- Tasks consistently exceed allocated execution time
- Scheduler dropping lower-priority tasks
- System performance degradation

**Root Cause:**
Inefficient task implementation, incorrect timing estimates, or hardware limitations.

**Diagnosis:**
```cpp
// Monitor task execution times in scheduler
void monitor_task_performance() {
    const AP_Scheduler::Task *tasks;
    uint8_t task_count;
    uint32_t log_bit;
    get_scheduler_tasks(tasks, task_count, log_bit);
    
    for (uint8_t i = 0; i < task_count; i++) {
        if (tasks[i].max_time_micros > 0) {
            // Log tasks exceeding time estimates
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Task %u: %u/%uus", 
                         i, actual_time, tasks[i].max_time_micros);
        }
    }
}
```

**Resolution:**
1. **Task Time Estimation**: Update `max_time_micros` values based on actual measurements
2. **Algorithm Optimization**: Optimize slow tasks to meet timing requirements
3. **Task Frequency Reduction**: Lower update rates for non-critical tasks
4. **Load Balancing**: Distribute computational load across multiple scheduler cycles

## Parameter System Troubleshooting

### Issue 10: Parameter Loading Failures

**Symptoms:**
- Parameters reset to defaults on every boot
- "Parameter load failed" messages
- Inconsistent parameter values between boots

**Root Cause:**
EEPROM/Flash corruption, storage hardware failure, or parameter format incompatibility.

**Diagnosis:**
```cpp
// Check parameter storage integrity
bool param_load_success = AP_Param::load_all();
if (!param_load_success) {
    GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Parameter load failed - using defaults");
    
    // Check storage health
    bool storage_healthy = hal.storage->healthy();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Storage health: %s", 
                  storage_healthy ? "OK" : "FAILED");
}
```

**Resolution Steps:**
1. **Storage Hardware Test**: Verify EEPROM/Flash memory functionality
2. **Parameter Reset**: Use parameter reset procedures to restore defaults
3. **Storage Formatting**: Reformat parameter storage areas if corruption detected
4. **Hardware Replacement**: Replace storage hardware if consistently failing

**Parameter Recovery:**
```cpp
// Force parameter system reset if corruption detected
void recover_parameters() {
    // Backup current parameters before reset
    AP_Param::erase_all();
    AP_Param::load_defaults_file();
    AP_Param::setup_sketch_defaults();
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Parameters restored to defaults");
}
```

### Issue 11: Parameter Validation Errors

**Symptoms:**
- Vehicle refuses to arm with parameter errors
- "Invalid parameter value" warnings
- Parameters automatically reset to safe values

**Root Cause:**
Parameter values outside valid ranges, conflicting parameter combinations, or corrupted parameter data.

**Diagnosis:**
```cpp
// Check parameter validation status
void validate_critical_parameters() {
    // Example: Check critical flight parameters
    float param_value = g.example_param.get();
    if (param_value < PARAM_MIN || param_value > PARAM_MAX) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, 
                     "Parameter EXAMPLE_PARAM value %.2f outside valid range [%.2f, %.2f]",
                     param_value, PARAM_MIN, PARAM_MAX);
    }
}
```

**Resolution:**
1. **Parameter Range Validation**: Verify all parameters are within documented ranges
2. **Conflict Resolution**: Check for conflicting parameter combinations
3. **Documentation Review**: Compare parameters against official documentation
4. **Ground Control Validation**: Use ground control station parameter validation tools

## Communication and Telemetry Problems

### Issue 12: MAVLink Communication Failures

**Symptoms:**
- Ground control station shows "No Heartbeat" errors
- Telemetry data not updating
- Commands from GCS not acknowledged

**Root Cause:**
Serial port configuration issues, baud rate mismatches, or radio link problems.

**Diagnosis:**
```cpp
// Check MAVLink communication status
#if HAL_GCS_ENABLED
void diagnose_mavlink_status() {
    for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
        if (gcs().chan(i).is_active()) {
            uint32_t last_heartbeat = gcs().chan(i).last_heartbeat_time;
            uint32_t now = AP_HAL::millis();
            
            if (now - last_heartbeat > 5000) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                             "MAVLink channel %u: No heartbeat for %ums", 
                             i, now - last_heartbeat);
            }
        }
    }
}
#endif
```

**Resolution Steps:**
1. **Serial Configuration**: Verify SERIAL parameters match ground control station settings
2. **Baud Rate Check**: Ensure baud rates match between autopilot and GCS
3. **Radio Link Test**: Test radio modems with direct serial connection
4. **Message Rate Adjustment**: Adjust telemetry message rates for link capacity

**Communication Configuration:**
```cpp
// Optimize MAVLink communication for low-bandwidth links
void optimize_mavlink_for_bandwidth() {
    // Reduce message rates for bandwidth-limited links
    gcs().set_message_interval(MAVLINK_MSG_ID_ATTITUDE, 200);  // 5Hz instead of 10Hz
    gcs().set_message_interval(MAVLINK_MSG_ID_VFR_HUD, 500);   // 2Hz instead of 4Hz
    
    // Enable message compression for improved efficiency
    gcs().enable_signing(true);
}
```

### Issue 13: Telemetry Data Inconsistencies

**Symptoms:**
- Telemetry values don't match expected vehicle state
- Intermittent data gaps in telemetry stream
- Incorrect sensor readings in ground control station

**Root Cause:**
Sensor calibration issues, data corruption, or timing synchronization problems.

**Diagnosis:**
```cpp
// Validate telemetry data consistency
void validate_telemetry_data() {
    // Check attitude data consistency
    float roll = ahrs.get_roll_rad();
    float pitch = ahrs.get_pitch_rad();
    float yaw = ahrs.get_yaw_rad();
    
    // Validate ranges
    if (fabsf(roll) > M_PI || fabsf(pitch) > M_PI/2 || fabsf(yaw) > M_PI) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Attitude data out of range: R=%.2f P=%.2f Y=%.2f", 
                     roll, pitch, yaw);
    }
    
    // Check GPS data validity
    const Location &loc = ahrs.get_location();
    if (!loc.is_valid()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Invalid GPS location data");
    }
}
```

**Resolution:**
1. **Sensor Calibration**: Perform comprehensive sensor calibration procedures
2. **Data Validation**: Implement data range checking and consistency validation
3. **Timing Synchronization**: Verify sensor data timestamps are synchronized
4. **Filter Tuning**: Adjust sensor fusion filters for better data consistency

## Safety System Debugging

### Issue 14: Pre-arm Check Failures

**Symptoms:**
- Vehicle refuses to arm with various error messages
- LED patterns indicate safety system failures
- Ground control station shows pre-arm check failures

**Root Cause:**
Sensor calibration issues, safety system configuration problems, or actual hardware faults.

**Diagnosis:**
```cpp
// Comprehensive pre-arm check diagnosis
#if AP_ARMING_ENABLED
void diagnose_prearm_failures() {
    const AP_Arming &arming = AP::arming();
    
    // Check each pre-arm category
    if (!arming.pre_arm_checks(false)) {
        // Get specific failure reasons
        char failure_msg[50];
        if (arming.get_last_error(failure_msg, sizeof(failure_msg))) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pre-arm: %s", failure_msg);
        }
        
        // Check individual systems
        if (!arming.compass_checks(false)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Pre-arm: Compass check failed");
        }
        if (!arming.gps_checks(false)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Pre-arm: GPS check failed");
        }
        if (!arming.ins_checks(false)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Pre-arm: INS check failed");
        }
    }
}
#endif
```

**Resolution Procedures:**
1. **Sensor Calibration**: Perform calibration for compass, accelerometer, and other sensors
2. **GPS Acquisition**: Ensure GPS has adequate satellite lock and HDOP
3. **Safety Switch**: Check safety switch status and configuration
4. **Parameter Validation**: Verify all safety-related parameters are correctly set

### Issue 15: Failsafe System Malfunctions

**Symptoms:**
- Failsafes not triggering when expected
- False failsafe activations
- Incorrect failsafe recovery behavior

**Root Cause:**
Failsafe threshold configuration, sensor reliability issues, or timing problems.

**Diagnosis:**
```cpp
// Monitor failsafe system status
void monitor_failsafe_status() {
    // Check radio failsafe
    if (failsafe.radio) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Radio failsafe active");
    }
    
    // Check battery failsafe
    if (failsafe.battery) {
        float voltage = battery.voltage();
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, 
                     "Battery failsafe: %.2fV", voltage);
    }
    
    // Check GPS failsafe
    if (failsafe.gps) {
        uint8_t num_sats = gps.num_sats();
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, 
                     "GPS failsafe: %u satellites", num_sats);
    }
}
```

**Configuration Optimization:**
```cpp
// Configure failsafe thresholds for reliable operation
void configure_failsafe_thresholds() {
    // Radio failsafe - increase timeout for long-range operations
    g.failsafe_throttle_value.set(975);  // PWM threshold
    g.short_fs_action.set(1);            // RTL on short failsafe
    g.long_fs_action.set(1);             // RTL on long failsafe
    
    // Battery failsafe - set conservative thresholds
    g.fs_batt_voltage.set(10.5f);        // Low voltage threshold
    g.fs_batt_mah.set(2000);             // Low capacity threshold
    
    // GPS failsafe - configure for mission-critical applications
    g.fs_gps_enable.set(1);              // Enable GPS failsafe
    g.gps_hdop_good.set(200);            // HDOP threshold (2.0)
}
```

### Issue 16: Emergency Landing System Problems

**Symptoms:**
- Emergency landing not executed properly
- Inappropriate emergency landing triggers
- Landing detection failures

**Root Cause:**
Landing detection algorithm issues, terrain sensing problems, or motor control failures.

**Diagnosis:**
```cpp
// Monitor emergency landing system
void monitor_emergency_landing() {
    // Check landing detection status
    if (ap.land_complete) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Landing detected");
        
        // Verify appropriate disarming
        if (motors.armed()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                         "Motors still armed after landing detection");
        }
    }
    
    // Monitor descent rate during emergency landing
    float descent_rate = inertial_nav.get_velocity_z();
    if (descent_rate > 500) {  // >5m/s descent
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Excessive descent rate: %.1fm/s", descent_rate * 0.01f);
    }
}
```

**Resolution:**
1. **Landing Detection Tuning**: Adjust landing detection sensitivity parameters
2. **Terrain Sensing**: Verify rangefinder operation for terrain awareness
3. **Motor Control**: Test motor response during emergency procedures
4. **Altitude Reference**: Ensure barometric altitude reference is accurate

## Scheduler Integration Issues

### Issue 17: Task Registration Failures

**Symptoms:**
- Scheduler tasks not executing at expected rates
- Missing functionality due to unregistered tasks
- System instability from task conflicts

**Root Cause:**
Incorrect task table configuration, priority conflicts, or scheduler initialization problems.

**Diagnosis:**
```cpp
// Verify scheduler task registration
#if AP_SCHEDULER_ENABLED
void diagnose_scheduler_tasks() {
    const AP_Scheduler::Task *tasks;
    uint8_t task_count;
    uint32_t log_bit;
    
    get_scheduler_tasks(tasks, task_count, log_bit);
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Scheduler: %u tasks registered", task_count);
    
    // Check for duplicate priorities
    for (uint8_t i = 0; i < task_count; i++) {
        for (uint8_t j = i + 1; j < task_count; j++) {
            if (tasks[i].priority == tasks[j].priority) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                             "Priority conflict: Tasks %u and %u both priority %u",
                             i, j, tasks[i].priority);
            }
        }
    }
}
#endif
```

**Resolution:**
1. **Task Table Validation**: Verify task table syntax and completeness
2. **Priority Assignment**: Ensure unique priorities for all tasks
3. **Rate Configuration**: Validate task execution rates and timing
4. **Memory Allocation**: Check scheduler has adequate memory for task management

### Issue 18: Real-time Deadline Violations

**Symptoms:**
- Control loops missing timing deadlines
- Vehicle control instability
- Scheduler overrun warnings

**Root Cause:**
Excessive task execution times, incorrect priority assignments, or hardware limitations.

**Optimization Strategies:**
```cpp
// Optimize task execution for real-time performance
const AP_Scheduler::Task AP_Vehicle::scheduler_tasks[] = {
    // Critical flight control tasks - highest priority (0-50)
    SCHED_TASK(attitude_control_update,     LOOP_RATE,    100,   5),  // Attitude
    SCHED_TASK(motor_output_update,         LOOP_RATE,     50,  10),  // Motors
    
    // Navigation tasks - high priority (51-100)
    SCHED_TASK(navigation_update,                400,    200,  60),  // Navigation
    SCHED_TASK(gps_update,                        50,    200,  70),  // GPS
    
    // Communication tasks - normal priority (101-150)
    SCHED_TASK(gcs_update,                        50,    400, 120),  // Telemetry
    SCHED_TASK(logging_update,                   100,    300, 130),  // Logging
    
    // Background tasks - low priority (151-255)
    SCHED_TASK(parameter_update,                   1,    100, 200),  // Parameters
    SCHED_TASK(statistics_update,                  1,     50, 250),  // Statistics
};
```

**Performance Monitoring:**
```cpp
// Monitor real-time performance
void monitor_realtime_performance() {
    static uint32_t last_loop_time = 0;
    uint32_t loop_time = AP_HAL::micros();
    uint32_t loop_duration = loop_time - last_loop_time;
    
    // Check for timing deadline violations
    if (loop_duration > 2500) {  // 2.5ms deadline
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Loop overrun: %uus (limit: 2500us)", loop_duration);
    }
    
    last_loop_time = loop_time;
}
```

## Memory and Resource Problems

### Issue 19: Stack Overflow Detection

**Symptoms:**
- Random system crashes and resets
- Watchdog timer resets during operation
- Unpredictable behavior and memory corruption

**Root Cause:**
Deep function call stacks, large local variables, or recursive function calls.

**Diagnosis:**
```cpp
// Monitor stack usage
void monitor_stack_usage() {
    uint32_t stack_free = hal.util->get_free_stack_space();
    static uint32_t min_stack_free = UINT32_MAX;
    
    if (stack_free < min_stack_free) {
        min_stack_free = stack_free;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Min stack free: %u bytes", min_stack_free);
    }
    
    if (stack_free < 512) {  // Critical stack level
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Stack overflow risk: %u bytes free", stack_free);
    }
}
```

**Prevention Strategies:**
1. **Local Variable Optimization**: Minimize large local variables in functions
2. **Recursion Elimination**: Replace recursive algorithms with iterative ones
3. **Stack Size Monitoring**: Regular monitoring of stack high-water marks
4. **Function Optimization**: Reduce call stack depth in critical paths

### Issue 20: Flash Memory Exhaustion

**Symptoms:**
- Build failures with "region 'flash' overflowed" errors
- Features disabled due to size constraints
- Inability to add new functionality

**Root Cause:**
Feature bloat, inefficient code generation, or inadequate flash memory for configuration.

**Optimization Techniques:**
```cpp
// Conditional feature compilation for flash optimization
#ifndef HAL_MINIMIZE_FEATURES
    #define AP_SCRIPTING_ENABLED         1
    #define AP_FENCE_ENABLED            1
    #define AP_CAMERA_ENABLED           1
#else
    #define AP_SCRIPTING_ENABLED         0
    #define AP_FENCE_ENABLED            0
    #define AP_CAMERA_ENABLED           0
#endif

// Size-optimized builds
#ifdef HAL_BUILD_AP_PERIPH
    #define AP_VEHICLE_ENABLED          0
    #define AP_MISSION_ENABLED          0
    #define AP_TERRAIN_AVAILABLE        0
#endif
```

**Flash Usage Analysis:**
```cpp
// Monitor flash usage at runtime
void analyze_flash_usage() {
    uint32_t flash_size = hal.flash->get_size();
    uint32_t flash_used = hal.flash->get_used_size();
    uint32_t flash_free = flash_size - flash_used;
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                 "Flash: %u/%u bytes used (%.1f%% free)",
                 flash_used, flash_size, 
                 100.0f * flash_free / flash_size);
}
```

## Diagnostic Tools and Techniques

### Built-in Diagnostic Systems

**System Health Monitoring:**
```cpp
// Comprehensive system health check
void system_health_check() {
    // Check internal error flags
    uint32_t internal_errors = AP::internalerror().errors();
    if (internal_errors != 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, 
                     "Internal errors detected: 0x%x", internal_errors);
    }
    
    // Monitor sensor health
    const AP_InertialSensor &ins = AP::ins();
    for (uint8_t i = 0; i < ins.get_accel_count(); i++) {
        if (!ins.get_accel_health(i)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Accelerometer %u unhealthy", i);
        }
    }
    
    // Check GPS health
    const AP_GPS &gps = AP::gps();
    if (!gps.is_healthy()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS unhealthy");
    }
}
```

**Performance Profiling:**
```cpp
// Task execution time profiling
void profile_task_performance() {
    static uint32_t profile_start = 0;
    static const char* current_task = nullptr;
    
    if (current_task != nullptr) {
        uint32_t execution_time = AP_HAL::micros() - profile_start;
        if (execution_time > 1000) {  // >1ms execution time
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                         "Task '%s' took %uus", current_task, execution_time);
        }
    }
    
    current_task = "next_task";
    profile_start = AP_HAL::micros();
}
```

### External Debugging Tools

**MAVLink Inspector Usage:**
```bash
# Monitor MAVLink messages for debugging
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600 \
           --cmd="module load mavlink_inspector" \
           --cmd="mavlink_inspector start"

# Check specific message types
mavlink_inspector filter HEARTBEAT SYS_STATUS ATTITUDE
```

**Parameter Analysis:**
```bash
# Export all parameters for analysis
mavproxy.py --master=/dev/ttyUSB0 --cmd="param save all_params.txt"

# Compare parameter files
diff baseline_params.txt current_params.txt
```

**Log Analysis:**
```python
# Python script for log analysis
from pymavlink import mavutil

def analyze_vehicle_logs(log_file):
    """Analyze vehicle performance from log files"""
    mlog = mavutil.mavlink_connection(log_file)
    
    # Check for initialization timing
    setup_time = None
    ready_time = None
    
    while True:
        msg = mlog.recv_match(type=['MSG'])
        if msg is None:
            break
            
        if msg.Message.startswith("Init"):
            if setup_time is None:
                setup_time = msg.TimeUS
        elif msg.Message == "ArduPilot Ready":
            ready_time = msg.TimeUS
            break
    
    if setup_time and ready_time:
        init_duration = (ready_time - setup_time) / 1000000.0
        print(f"Initialization took {init_duration:.2f} seconds")
    
    # Analyze loop timing
    analyze_loop_timing(mlog)

def analyze_loop_timing(mlog):
    """Check for timing violations"""
    mlog.rewind()
    while True:
        msg = mlog.recv_match(type=['PM'])
        if msg is None:
            break
            
        if msg.LTime > 2500:  # >2.5ms loop time
            print(f"Loop overrun at {msg.TimeUS/1000000:.1f}s: {msg.LTime}us")
```

## Frequently Asked Questions

### Q1: Why does my vehicle panic with "Too many Vehicles" during startup?

**Answer:** This error occurs when multiple AP_Vehicle instances are created. The AP_Vehicle class uses a singleton pattern to ensure only one vehicle instance exists in the system. Check your code for multiple vehicle object declarations:

```cpp
// WRONG - causes panic
Copter copter1;
Plane plane1;    // Second vehicle instance causes panic

// CORRECT - single vehicle instance
Copter copter;   // Only one vehicle instance allowed
```

**Solution:** Remove all duplicate vehicle declarations and ensure only one global vehicle object exists in your build.

### Q2: How do I access the vehicle instance from library code?

**Answer:** Use the singleton access methods provided by the AP_Vehicle class:

```cpp
// Method 1: Direct singleton access
AP_Vehicle *vehicle = AP_Vehicle::get_singleton();
if (vehicle != nullptr) {
    // Use vehicle instance safely
    bool flying = vehicle->get_likely_flying();
}

// Method 2: Namespace function (preferred)
AP_Vehicle *vehicle = AP::vehicle();
if (vehicle != nullptr) {
    // Same functionality, shorter syntax
    vehicle->set_mode(AUTO, ModeReason::MISSION_START);
}
```

**Best Practice:** Always check for null pointer before using the vehicle instance, especially in early initialization code.

### Q3: Why are some parameters not saving between reboots?

**Answer:** Parameter persistence issues usually indicate storage system problems:

1. **Check Storage Health:**
```cpp
bool storage_ok = hal.storage->healthy();
if (!storage_ok) {
    GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Storage system unhealthy");
}
```

2. **Force Parameter Save:**
```cpp
AP_Param::flush();  // Force immediate parameter write
```

3. **Reset Corrupted Parameters:**
If parameters are consistently corrupted, perform a complete parameter reset and reconfigure from scratch.

### Q4: How can I optimize system performance for high-rate control loops?

**Answer:** Several optimization strategies can improve real-time performance:

1. **Reduce Non-Critical Features:**
```cpp
#define HAL_MINIMIZE_FEATURES 1
#define AP_SCRIPTING_ENABLED 0
#define AP_CAMERA_ENABLED 0
```

2. **Optimize Scheduler Tasks:**
```cpp
// Reduce update rates for non-critical tasks
SCHED_TASK(telemetry_update, 10, 200, 150),  // 10Hz instead of 50Hz
SCHED_TASK(logging_update,   50, 300, 200),  // Reduce logging rate
```

3. **Use Efficient Algorithms:**
- Enable optimized notch filters for specific hardware
- Use decimated update rates for FFT processing
- Minimize floating-point operations in critical paths

### Q5: What should I do if the vehicle won't arm?

**Answer:** Pre-arm failures have specific diagnostic procedures:

1. **Check Pre-arm Status:**
```cpp
#if AP_ARMING_ENABLED
const AP_Arming &arming = AP::arming();
if (!arming.is_armed() && !arming.pre_arm_checks(false)) {
    char error_msg[50];
    if (arming.get_last_error(error_msg, sizeof(error_msg))) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pre-arm: %s", error_msg);
    }
}
#endif
```

2. **Common Solutions:**
- **Compass Calibration:** Perform compass calibration procedure
- **GPS Lock:** Wait for adequate GPS lock (6+ satellites, HDOP < 2.0)
- **Safety Switch:** Check safety switch is disengaged
- **Parameter Validation:** Verify all critical parameters are within valid ranges

### Q6: How do I add custom scheduler tasks safely?

**Answer:** Custom tasks should be added through the vehicle-specific scheduler task table:

```cpp
// In vehicle-specific header file
const AP_Scheduler::Task custom_tasks[] = {
    FAST_TASK_CLASS(MyClass, &my_instance, fast_update),
    SCHED_TASK_CLASS(MyClass, &my_instance, slow_update, 10, 100, 200),
};

// Register tasks in get_scheduler_tasks()
void Vehicle::get_scheduler_tasks(const AP_Scheduler::Task*& tasks, 
                                 uint8_t& task_count, 
                                 uint32_t& log_bit) 
{
    tasks = custom_tasks;
    task_count = ARRAY_SIZE(custom_tasks);
    log_bit = MASK_LOG_PM;
}
```

**Important:** Ensure task priorities don't conflict with existing system tasks and that execution times are realistic.

### Q7: Why do I get watchdog resets during operation?

**Answer:** Watchdog resets indicate the main loop is blocked or taking too long:

1. **Check Loop Timing:**
```cpp
void monitor_watchdog_health() {
    static uint32_t last_loop = 0;
    uint32_t now = AP_HAL::millis();
    
    if (now - last_loop > 100) {  // >100ms without loop execution
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, 
                     "Main loop blocked for %ums", now - last_loop);
    }
    last_loop = now;
}
```

2. **Common Causes:**
- Infinite loops in user code
- Blocking I/O operations in main thread
- Hardware failures causing driver hangs
- Excessive interrupt load

3. **Analysis:** Check the watchdog reset diagnostic message for task and fault information.

### Q8: How do I properly handle vehicle mode transitions?

**Answer:** Mode transitions must always use the vehicle's set_mode() method:

```cpp
// CORRECT - safe mode transition
bool success = vehicle->set_mode(GUIDED, ModeReason::GCS_COMMAND);
if (!success) {
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mode change to GUIDED failed");
    // Handle failure appropriately
}

// WRONG - bypasses safety checks
current_mode = GUIDED;  // Never do this directly
```

**Mode Transition Safety:**
- Always provide appropriate ModeReason for transitions
- Check return value to handle failures gracefully
- Understand mode prerequisites (GPS lock, sensors, etc.)
- Respect flight mode blocking parameters

## Advanced Debugging Procedures

### Crash Analysis and Recovery

**Watchdog Reset Analysis:**
```cpp
// Decode watchdog reset information
void analyze_watchdog_reset() {
    if (hal.util->was_watchdog_reset()) {
        const AP_HAL::Util::PersistentData &pd = hal.util->last_persistent_data;
        
        // Decode fault information
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                     "Watchdog Reset Analysis:");
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                     "Task: %d, Line: %u, Fault: %u",
                     pd.scheduler_task, pd.fault_line, pd.fault_type);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                     "Address: 0x%x, Thread: %.4s",
                     pd.fault_addr, pd.thread_name4);
        
        // Log detailed analysis
        LOGGER_WRITE_ERROR(LogErrorSubsystem::CRASH, LogErrorCode::WATCHDOG_RESET);
    }
}
```

**System Recovery Procedures:**
```cpp
// Implement graceful system recovery
void attempt_system_recovery() {
    // Step 1: Assess system state
    bool critical_systems_ok = check_critical_systems();
    
    if (!critical_systems_ok) {
        // Emergency landing if flight critical systems failed
        set_mode(LAND, ModeReason::CRASH);
        return;
    }
    
    // Step 2: Attempt subsystem recovery
    recover_failed_subsystems();
    
    // Step 3: Validate recovery success
    if (validate_system_health()) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "System recovery successful");
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "System recovery failed");
        // Implement appropriate emergency procedures
    }
}
```

### Performance Optimization Techniques

**Advanced Scheduler Tuning:**
```cpp
// Dynamic scheduler optimization based on system load
void optimize_scheduler_performance() {
    static uint32_t last_optimization = 0;
    uint32_t now = AP_HAL::millis();
    
    // Optimize every 10 seconds
    if (now - last_optimization > 10000) {
        last_optimization = now;
        
        // Measure current system load
        float cpu_load = scheduler.get_average_performance_counters().avg_fraction;
        
        if (cpu_load > 0.8f) {
            // High load - reduce non-critical task rates
            reduce_non_critical_task_rates();
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Reduced task rates due to high CPU load");
        } else if (cpu_load < 0.5f) {
            // Low load - can increase performance features
            restore_normal_task_rates();
        }
    }
}
```

**Memory Usage Optimization:**
```cpp
// Advanced memory management
void optimize_memory_usage() {
    // Monitor memory fragmentation
    uint32_t free_memory = hal.util->available_memory();
    uint32_t largest_block = hal.util->get_largest_free_block();
    
    float fragmentation = 1.0f - (float)largest_block / free_memory;
    
    if (fragmentation > 0.3f) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Memory fragmentation: %.1f%%", fragmentation * 100);
        
        // Trigger garbage collection if available
        trigger_memory_cleanup();
    }
    
    // Monitor for memory leaks
    static uint32_t baseline_memory = 0;
    if (baseline_memory == 0) {
        baseline_memory = free_memory;
    } else if (free_memory < baseline_memory * 0.9f) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Possible memory leak detected");
    }
}
```

This comprehensive troubleshooting guide provides detailed diagnostic procedures, resolution strategies, and optimization techniques for the AP_Vehicle library integration. Regular consultation of this guide during development and deployment can prevent common issues and optimize system performance for reliable autonomous vehicle operation.

**For additional support:**
- ArduPilot Documentation: https://ardupilot.org/dev/
- Community Forums: https://discuss.ardupilot.org/
- Developer Chat: https://ardupilot.org/dev/docs/discord-server.html
- Issue Tracking: https://github.com/ArduPilot/ardupilot/issues

**Source Code References:**
- `/libraries/AP_Vehicle/AP_Vehicle.cpp` - Core implementation
- `/libraries/AP_Vehicle/AP_Vehicle.h` - Class interface definition
- `/libraries/AP_Vehicle/AP_Vehicle_config.h` - Configuration macros
- `/libraries/AP_Scheduler/AP_Scheduler.cpp` - Real-time scheduling
- `/libraries/AP_Param/AP_Param.cpp` - Parameter management system