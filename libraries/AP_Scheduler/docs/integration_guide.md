# AP_Scheduler Integration Guide

## Overview

The AP_Scheduler library provides a safety-critical real-time task scheduler essential for maintaining flight stability and deterministic behavior across all ArduPilot vehicle types. This guide demonstrates how to integrate AP_Scheduler into vehicle applications with task definition examples, initialization patterns, and configuration procedures.

## Architecture

The scheduler implements a priority-based task execution system operating at configurable rates up to 8kHz for critical control loops. Key components include:

```mermaid
classDiagram
    class AP_Scheduler {
        +init(tasks[], num_tasks, log_bit)
        +loop()
        +run(time_available)
        +tick()
        +get_semaphore()
        -Task[] _vehicle_tasks
        -Task[] _common_tasks
        -uint16_t _tick_counter
        -HAL_Semaphore _rsem
    }
    
    class Task {
        +task_fn_t function
        +const char* name
        +float rate_hz
        +uint16_t max_time_micros
        +uint8_t priority
    }
    
    AP_Scheduler --> Task : manages
    AP_Scheduler --> AP_InertialSensor : synchronizes_with
    AP_Scheduler --> PerfInfo : monitors
```

### Critical Design Principles

- **Deterministic Timing**: Microsecond-precision scheduling with guaranteed execution intervals
- **Priority-Based Execution**: Lower priority numbers indicate higher urgency (0 = highest priority)
- **INS Synchronization**: All control loops synchronized with Inertial Measurement Unit samples
- **Overrun Protection**: Tasks that exceed time budgets are monitored and logged
- **Load Balancing**: Automatic adjustment of loop timing based on computational demands

## Integration Steps

### 1. Task Definition Patterns

Tasks are defined using the `SCHED_TASK_CLASS` macro, which creates task entries with complete timing and priority specifications:

```cpp
/**
 * @brief Define scheduler tasks using SCHED_TASK_CLASS macro
 * 
 * @details Each task entry specifies the class, instance, method, execution rate,
 *          time budget, and priority for deterministic scheduling.
 * 
 * Macro Arguments:
 * - classname: C++ class containing the task method
 * - classptr: Pointer to instance of the class
 * - func: Method name to execute
 * - rate_hz: Execution frequency in Hertz (0 = every loop)
 * - max_time_micros: Maximum execution time budget in microseconds
 * - priority: Task priority (0-255, lower = higher priority)
 */

class FlightController {
public:
    void attitude_control();      // 400Hz critical control loop
    void position_control();      // 50Hz navigation updates
    void telemetry_send();       // 10Hz communication
    void log_data();             // 25Hz data logging
    void battery_check();        // 1Hz battery monitoring
    
private:
    // Class implementation...
};

static FlightController flight_controller;

// Task definition using SCHED_TASK_CLASS macro
const AP_Scheduler::Task scheduler_tasks[] = {
    // Critical flight control tasks (highest priority)
    SCHED_TASK_CLASS(FlightController, &flight_controller, attitude_control,  400,  1000, 0),
    SCHED_TASK_CLASS(FlightController, &flight_controller, position_control,   50,  2000, 1),
    
    // Sensor and navigation tasks
    SCHED_TASK_CLASS(FlightController, &flight_controller, log_data,          25,  1500, 5),
    
    // Communication and monitoring tasks (lower priority)
    SCHED_TASK_CLASS(FlightController, &flight_controller, telemetry_send,    10,  2000, 8),
    SCHED_TASK_CLASS(FlightController, &flight_controller, battery_check,      1,   500, 12),
};
```

### 2. Priority Guidelines and Safety Considerations

**Critical Priority Levels (0-5):**
```cpp
// Priority 0-2: Fast tasks - execute every loop regardless of time budget
SCHED_TASK_CLASS(AttitudeControl, &attitude,    rate_controller,      400, 1000, 0),  // Attitude stabilization
SCHED_TASK_CLASS(MotorMixer,     &motors,       output_motors,        400,  800, 1),  // Motor command output
SCHED_TASK_CLASS(SensorReader,   &sensors,      read_gyro_accel,      400,  500, 2),  // Critical sensor input

// Priority 3-5: High-frequency control tasks
SCHED_TASK_CLASS(Navigation,     &nav,          position_controller,   50, 2000, 3),  // Position control
SCHED_TASK_CLASS(EKF,           &ekf,          update_filter,         50, 3000, 4),  // State estimation
SCHED_TASK_CLASS(ModeManager,   &mode,         update_flight_mode,    50, 1000, 5),  // Flight mode logic
```

**Standard Priority Levels (6-15):**
```cpp
// Priority 6-10: Regular operational tasks
SCHED_TASK_CLASS(TelemetryMgr,  &telem,        send_heartbeat,        4,  1000, 6),   // GCS communication
SCHED_TASK_CLASS(DataLogger,    &logger,       high_rate_logging,    25,  1500, 7),   // Flight data logging
SCHED_TASK_CLASS(RCInput,       &rc,           read_rc_channels,     50,   800, 8),   // RC receiver input
SCHED_TASK_CLASS(ServoOutput,   &servos,       output_servos,        50,  1200, 9),   // Servo position output
SCHED_TASK_CLASS(GPSManager,    &gps,          update_gps_data,      10,  2000, 10),  // GPS position updates
```

**Low Priority Tasks (16+):**
```cpp
// Priority 16+: Background and maintenance tasks
SCHED_TASK_CLASS(ParameterMgr,  &params,       save_parameters,       0.1, 5000, 20), // Parameter persistence
SCHED_TASK_CLASS(SystemHealth,  &health,       check_system_status,   1,   3000, 25), // System health monitoring
SCHED_TASK_CLASS(Compass,       &compass,      compass_calibration,   0.2, 8000, 30), // Compass calibration
```

### 3. Scheduler Initialization Sequence

The scheduler must be initialized after all core systems are ready but before the main control loop begins:

```cpp
/**
 * @brief Complete scheduler initialization sequence
 * 
 * @details This initialization must occur after HAL setup and before main loop
 *          execution to ensure all timing parameters are correctly configured.
 */

class VehicleMain {
public:
    void setup() {
        // 1. Initialize Hardware Abstraction Layer first
        hal.init();
        board_config.init();
        
        // 2. Initialize core systems required by tasks
        init_sensors();
        init_motors();
        init_navigation();
        init_communication();
        
        // 3. CRITICAL: Initialize scheduler with task list
        // Arguments:
        // - tasks: Pointer to task array (must remain valid throughout execution)
        // - num_tasks: Number of tasks in array (calculated automatically with ARRAY_SIZE)
        // - log_bit: Bitmask for performance logging (typically LOG_PERFORMANCE_BIT)
        scheduler.init(&scheduler_tasks[0], 
                      ARRAY_SIZE(scheduler_tasks), 
                      LOG_PERFORMANCE_BIT);
        
        // 4. Final system readiness checks
        run_pre_arm_checks();
        
        // System ready - scheduler.loop() can now be called
        hal.console->printf("Scheduler initialized: %u tasks, %u Hz loop rate\n",
                          ARRAY_SIZE(scheduler_tasks),
                          scheduler.get_loop_rate_hz());
    }
    
private:
    AP_Scheduler scheduler;
    // ... other vehicle components
};
```

### 4. Main Loop Integration Patterns

The scheduler's `loop()` method should be the **only** operation in the vehicle's main loop:

```cpp
/**
 * @brief Main vehicle loop - scheduler integration pattern
 * 
 * @details The main loop should contain only scheduler.loop() to ensure
 *          deterministic timing and proper task execution order.
 */

void VehicleMain::loop() {
    // CRITICAL: Main loop contains only scheduler execution
    // This ensures deterministic timing and prevents timing violations
    scheduler.loop();
    
    // ❌ INCORRECT: Never add additional code in main loop
    // additional_processing();  // This would violate timing guarantees
    // delay(10);                // This would break INS synchronization
}

// Alternative pattern using AP_Scheduler singleton
void loop() {
    // Access scheduler through singleton pattern
    AP::scheduler().loop();
}

// Legacy compatibility pattern
void loop() {
    // Direct scheduler instance access
    if (AP_Scheduler *sched = AP_Scheduler::get_singleton()) {
        sched->loop();
    }
}
```

#### Integration with AP_Vehicle Base Class

For standard ArduPilot vehicles, inherit from AP_Vehicle for automatic scheduler integration:

```cpp
class CustomVehicle : public AP_Vehicle {
public:
    CustomVehicle() : AP_Vehicle() {
        // Vehicle-specific initialization
    }
    
protected:
    // Override to provide vehicle-specific scheduler tasks
    void get_scheduler_tasks(const AP_Scheduler::Task*& tasks, uint8_t& num_tasks) override {
        tasks = &scheduler_tasks[0];
        num_tasks = ARRAY_SIZE(scheduler_tasks);
    }
    
    // Define vehicle-specific tasks
    static const AP_Scheduler::Task scheduler_tasks[];
    
    // Vehicle-specific task implementations
    void flight_control_task();
    void navigation_task();
    void telemetry_task();
};

// Task table implementation
const AP_Scheduler::Task CustomVehicle::scheduler_tasks[] = {
    SCHED_TASK_CLASS(CustomVehicle, this, flight_control_task, 400, 1000, 0),
    SCHED_TASK_CLASS(CustomVehicle, this, navigation_task,      50, 2000, 3),
    SCHED_TASK_CLASS(CustomVehicle, this, telemetry_task,       10, 1500, 8),
};
```

### 5. Fast Task Integration Using FAST_TASK_CLASS

Fast tasks execute every loop iteration regardless of their configured rate and receive the full loop period as their time budget:

```cpp
/**
 * @brief Fast task definition for ultra-high-frequency operations
 * 
 * @details Fast tasks are critical control functions that must execute every loop
 *          cycle regardless of time constraints. They receive priority scheduling
 *          and full loop time budget allocation.
 */

class ControlSystem {
public:
    void attitude_stabilization();    // Critical attitude control
    void motor_mixing();             // Motor command calculation  
    void safety_monitoring();       // Emergency condition detection
    
private:
    // Implementation details...
};

static ControlSystem control_system;

// Fast task table - runs every loop with full time budget
const AP_Scheduler::Task fast_tasks[] = {
    // FAST_TASK_CLASS automatically assigns priority 0-2 (highest)
    // These tasks run every loop regardless of timing constraints
    FAST_TASK_CLASS(ControlSystem, &control_system, attitude_stabilization),  // Priority 0
    FAST_TASK_CLASS(ControlSystem, &control_system, motor_mixing),           // Priority 1  
    FAST_TASK_CLASS(ControlSystem, &control_system, safety_monitoring),     // Priority 2
};

// Integration with main scheduler
void setup_scheduler() {
    // Fast tasks are typically integrated into the main task list
    // The scheduler automatically detects and handles them appropriately
    
    const AP_Scheduler::Task combined_tasks[] = {
        // Fast tasks (priority 0-2) - execute every loop
        FAST_TASK_CLASS(ControlSystem, &control_system, attitude_stabilization),
        FAST_TASK_CLASS(ControlSystem, &control_system, motor_mixing),
        FAST_TASK_CLASS(ControlSystem, &control_system, safety_monitoring),
        
        // Regular tasks scheduled by rate
        SCHED_TASK_CLASS(Navigation, &nav_system, position_update, 50, 2000, 5),
        SCHED_TASK_CLASS(Telemetry, &telem_system, send_status, 10, 1500, 10),
    };
    
    scheduler.init(&combined_tasks[0], ARRAY_SIZE(combined_tasks), LOG_PERFORMANCE_BIT);
}
```

#### Fast Task Performance Characteristics

```cpp
/**
 * @brief Fast task execution guarantees and timing behavior
 */

// Fast task execution characteristics:
void attitude_control_fast_task() {
    // ✅ Guaranteed execution every loop (400-8000 Hz depending on loop rate)
    // ✅ Full loop period available as time budget (e.g., 2500μs at 400Hz)
    // ✅ Executes even when normal tasks are time-constrained
    // ✅ Priority over all regular tasks
    
    // Check available time within task
    uint16_t time_remaining = AP::scheduler().time_available_usec();
    
    // Implement critical control algorithm
    calculate_attitude_rates();
    update_control_outputs();
    check_safety_limits();
    
    // Fast tasks should complete quickly to preserve loop timing
    // Typical execution time: 200-1000 microseconds
}
```

### 6. Semaphore Integration for INS Synchronization

The scheduler provides a semaphore for synchronization with the Inertial Navigation System (INS), critical for flight control timing:

```cpp
/**
 * @brief INS synchronization using scheduler semaphore
 * 
 * @details The scheduler semaphore coordinates timing between IMU sampling
 *          and task execution to ensure control loops operate on synchronized data.
 */

class FlightController {
public:
    void precise_attitude_control() {
        // Get scheduler semaphore for INS synchronization
        HAL_Semaphore& sched_semaphore = AP::scheduler().get_semaphore();
        
        // CRITICAL: Acquire semaphore before accessing INS data
        // This ensures we read consistent sensor data that hasn't been
        // modified during our calculation
        WITH_SEMAPHORE(sched_semaphore);
        
        // Read synchronized IMU data
        const AP_InertialSensor& ins = AP::ins();
        Vector3f gyro = ins.get_gyro();
        Vector3f accel = ins.get_accel();
        
        // Perform attitude control calculations with synchronized data
        calculate_attitude_error(gyro, accel);
        update_pid_controllers();
        
        // Semaphore automatically released when leaving scope
        // This allows other tasks and INS updates to proceed
    }
    
    void sensor_fusion_task() {
        // Alternative semaphore usage pattern for longer operations
        HAL_Semaphore& sched_semaphore = AP::scheduler().get_semaphore();
        
        bool got_semaphore = sched_semaphore.take_nonblocking();
        if (!got_semaphore) {
            // Semaphore not available - skip this iteration
            // This prevents blocking when INS update is in progress
            return;
        }
        
        // Perform sensor fusion with exclusive access
        read_all_sensors();
        update_kalman_filter();
        publish_nav_solution();
        
        // Explicitly release semaphore
        sched_semaphore.give();
    }
    
private:
    void calculate_attitude_error(const Vector3f& gyro, const Vector3f& accel);
    void update_pid_controllers();
    void read_all_sensors();
    void update_kalman_filter();
    void publish_nav_solution();
};
```

#### INS Synchronization Best Practices

```cpp
/**
 * @brief Best practices for INS synchronization in scheduled tasks
 */

// ✅ CORRECT: Use WITH_SEMAPHORE for automatic management
void good_ins_usage() {
    WITH_SEMAPHORE(AP::scheduler().get_semaphore());
    
    // All INS access within this scope is synchronized
    Vector3f gyro = AP::ins().get_gyro();
    Vector3f accel = AP::ins().get_accel();
    
    // Process sensor data...
    // Semaphore automatically released at end of scope
}

// ✅ CORRECT: Check availability for non-critical tasks
void non_critical_task() {
    HAL_Semaphore& sem = AP::scheduler().get_semaphore();
    if (sem.take_nonblocking()) {
        // Got semaphore - safe to access INS
        process_sensor_data();
        sem.give();
    } else {
        // Semaphore busy - skip this iteration
        // This prevents blocking scheduler timing
    }
}

// ❌ INCORRECT: Never use blocking semaphore in scheduled tasks
void bad_semaphore_usage() {
    HAL_Semaphore& sem = AP::scheduler().get_semaphore();
    sem.take_blocking();  // ❌ Can cause scheduler timing violations
    
    // ... task implementation
    
    sem.give();
}
```

### 7. Configuration Examples for Different Loop Rates

The scheduler supports different loop rates optimized for various vehicle types and performance requirements:

```cpp
/**
 * @brief Loop rate configuration examples for different vehicle types
 */

// High-performance multirotor configuration (400Hz)
class HighPerformanceCopter {
    static const AP_Scheduler::Task scheduler_tasks[] = {
        // Ultra-fast attitude control for precise flight
        SCHED_TASK_CLASS(AttitudeControl, &attitude, rate_control,      400, 1000, 0),
        SCHED_TASK_CLASS(AttitudeControl, &attitude, angle_control,     400, 1200, 1),
        SCHED_TASK_CLASS(MotorMixer,     &motors,    update_motors,      400,  800, 2),
        
        // High-rate navigation for agile flight
        SCHED_TASK_CLASS(Navigation,     &nav,       position_control,   100, 2000, 3),
        SCHED_TASK_CLASS(EKF,           &ekf,       update_position,     100, 3000, 4),
        
        // Standard sensor and communication tasks
        SCHED_TASK_CLASS(SensorMgr,     &sensors,   read_all_sensors,    50, 1500, 5),
        SCHED_TASK_CLASS(Telemetry,     &telem,     send_telemetry,      10, 2000, 8),
        SCHED_TASK_CLASS(Logger,        &logger,    log_flight_data,     25, 1800, 10),
    };
    
    void setup() {
        // Set high loop rate for performance
        scheduler.get_loop_rate_hz().set(400);
        scheduler.init(&scheduler_tasks[0], ARRAY_SIZE(scheduler_tasks), LOG_PERFORMANCE_BIT);
    }
};

// Standard fixed-wing configuration (50Hz)
class StandardPlane {
    static const AP_Scheduler::Task scheduler_tasks[] = {
        // Lower rate attitude control suitable for fixed-wing dynamics
        SCHED_TASK_CLASS(AttitudeControl, &attitude, stabilize_flight,    50, 2000, 0),
        SCHED_TASK_CLASS(Navigation,     &nav,      l1_navigation,        25, 3000, 1),
        SCHED_TASK_CLASS(ServoOutput,   &servos,    update_servos,        50, 1000, 2),
        
        // Energy management for long-endurance flight
        SCHED_TASK_CLASS(TECS,          &tecs,      energy_control,       25, 2500, 3),
        SCHED_TASK_CLASS(Airspeed,      &airspeed,  airspeed_control,     10, 1500, 4),
        
        // Standard operational tasks
        SCHED_TASK_CLASS(GPSNav,        &gps_nav,   waypoint_navigation,  10, 2000, 5),
        SCHED_TASK_CLASS(Telemetry,     &telem,     send_status,          4,  2000, 8),
        SCHED_TASK_CLASS(Logger,        &logger,    log_data,            10,  1800, 12),
    };
    
    void setup() {
        // Set standard loop rate for efficiency
        scheduler.get_loop_rate_hz().set(50);
        scheduler.init(&scheduler_tasks[0], ARRAY_SIZE(scheduler_tasks), LOG_PERFORMANCE_BIT);
    }
};

// Resource-constrained rover configuration (50Hz with reduced tasks)
class EfficientRover {
    static const AP_Scheduler::Task scheduler_tasks[] = {
        // Essential ground vehicle control
        SCHED_TASK_CLASS(SteeringControl, &steering, calculate_steering,   25, 1500, 0),
        SCHED_TASK_CLASS(ThrottleControl, &throttle, calculate_throttle,   25, 1200, 1),
        SCHED_TASK_CLASS(Navigation,      &nav,      ground_navigation,    10, 2500, 2),
        
        // Minimal sensor suite for efficiency
        SCHED_TASK_CLASS(GPS,            &gps,       update_position,       5, 2000, 5),
        SCHED_TASK_CLASS(Compass,        &compass,   read_heading,         10, 1000, 6),
        
        // Reduced communication for power savings
        SCHED_TASK_CLASS(Telemetry,      &telem,     basic_telemetry,       2, 1500, 10),
        SCHED_TASK_CLASS(Logger,         &logger,    minimal_logging,       5, 1000, 15),
    };
    
    void setup() {
        // Conservative loop rate for power efficiency
        scheduler.get_loop_rate_hz().set(50);
        scheduler.init(&scheduler_tasks[0], ARRAY_SIZE(scheduler_tasks), LOG_PERFORMANCE_BIT);
    }
};
```

#### Performance Optimization Guidelines

```cpp
/**
 * @brief Task timing optimization guidelines
 */

// Timing budget allocation guidelines:
const struct {
    const char* task_type;
    uint16_t recommended_time_us;
    const char* notes;
} timing_guidelines[] = {
    {"Attitude Control",    500-1000,   "Critical - minimize for loop stability"},
    {"Motor/Servo Output",  200-800,    "Fast hardware I/O operations"},
    {"Navigation",          1500-3000,  "Complex calculations acceptable"},
    {"Sensor Reading",      300-1000,   "Hardware dependent"},
    {"Communication",       1000-2500,  "Network I/O can vary"},
    {"Logging",            800-2000,    "Disk I/O dependent"},
    {"Parameter Management", 2000-5000,  "Infrequent, can be slow"},
};

// Loop rate selection criteria:
void select_optimal_loop_rate() {
    // Multirotor (400Hz): Fast attitude control required
    if (vehicle_type == COPTER && performance_class == HIGH) {
        loop_rate = 400;
    }
    // Fixed-wing (50Hz): Slower dynamics acceptable
    else if (vehicle_type == PLANE) {
        loop_rate = 50;
    }
    // Rover/Boat (50Hz): Ground/water dynamics
    else if (vehicle_type == ROVER || vehicle_type == BOAT) {
        loop_rate = 50;
    }
    // Sub (100Hz): Underwater control requirements
    else if (vehicle_type == SUB) {
        loop_rate = 100;
    }
    
    scheduler.get_loop_rate_hz().set(loop_rate);
}
```

### 8. Common Integration Patterns and Best Practices

#### Task Organization Patterns

```cpp
/**
 * @brief Recommended task organization patterns for maintainable code
 */

// Pattern 1: Functional grouping with priority ordering
class WellOrganizedVehicle {
    // Group 1: Critical flight control (priorities 0-5)
    static const AP_Scheduler::Task flight_control_tasks[];
    
    // Group 2: Navigation and sensing (priorities 6-10)  
    static const AP_Scheduler::Task navigation_tasks[];
    
    // Group 3: Communication and logging (priorities 11-15)
    static const AP_Scheduler::Task comm_tasks[];
    
    // Group 4: Background maintenance (priorities 16+)
    static const AP_Scheduler::Task maintenance_tasks[];
    
    // Combined task list maintaining priority order
    static const AP_Scheduler::Task all_tasks[];
};

// Implementation with clear priority separation
const AP_Scheduler::Task WellOrganizedVehicle::all_tasks[] = {
    // Critical flight control - priorities 0-5
    SCHED_TASK_CLASS(FlightControl, &flight_ctrl, attitude_loop,      400, 1000, 0),
    SCHED_TASK_CLASS(FlightControl, &flight_ctrl, rate_loop,          400,  800, 1),
    SCHED_TASK_CLASS(MotorMixer,   &motors,      output_motors,       400,  600, 2),
    SCHED_TASK_CLASS(Navigation,   &nav,         position_control,     50, 2000, 3),
    SCHED_TASK_CLASS(EKF,         &ekf,         update_filter,        50, 3000, 4),
    SCHED_TASK_CLASS(FlightModes, &modes,       update_mode,          50, 1000, 5),
    
    // Navigation and sensing - priorities 6-10
    SCHED_TASK_CLASS(GPS,         &gps,         update_gps,           10, 2000, 6),
    SCHED_TASK_CLASS(Compass,     &compass,     read_compass,         75, 1000, 7),
    SCHED_TASK_CLASS(Barometer,   &baro,        read_barometer,       50,  800, 8),
    SCHED_TASK_CLASS(RangeFinder, &rangefinder, read_distance,        20, 1500, 9),
    SCHED_TASK_CLASS(OpticalFlow, &optflow,     read_flow,            20, 1200, 10),
    
    // Communication and logging - priorities 11-15
    SCHED_TASK_CLASS(GCS,         &gcs,         send_heartbeat,        1, 1000, 11),
    SCHED_TASK_CLASS(GCS,         &gcs,         send_attitude,         10, 1500, 12),
    SCHED_TASK_CLASS(Logger,      &logger,      log_data,             25, 1800, 13),
    SCHED_TASK_CLASS(RCInput,     &rc,          read_rc,              50,  500, 14),
    SCHED_TASK_CLASS(Telemetry,   &telem,       rc_telemetry,         10, 1000, 15),
    
    // Background maintenance - priorities 16+
    SCHED_TASK_CLASS(Parameters,  &params,      save_params,         0.1, 5000, 20),
    SCHED_TASK_CLASS(Compass,     &compass,     calibrate,           0.2, 8000, 25),
    SCHED_TASK_CLASS(SystemCheck, &sys_check,   health_check,          1, 3000, 30),
};
```

#### Error Handling and Fault Recovery

```cpp
/**
 * @brief Robust error handling patterns for scheduled tasks
 */

class RobustTaskImplementation {
public:
    void critical_flight_task() {
        // CRITICAL TASK: Must always complete successfully
        try {
            // Check prerequisites
            if (!system_ready()) {
                // Fail-safe: Use last known good values
                use_previous_control_outputs();
                return;
            }
            
            // Monitor execution time
            uint32_t start_time = AP_HAL::micros();
            
            // Perform critical calculations
            update_attitude_control();
            calculate_motor_outputs();
            
            // Verify execution time constraint
            uint32_t elapsed = AP_HAL::micros() - start_time;
            if (elapsed > 1000) {  // 1ms budget exceeded
                // Log overrun for analysis
                gcs().send_text(MAV_SEVERITY_WARNING, "Task overrun: %u us", elapsed);
            }
            
        } catch (...) {
            // CRITICAL: Never let exceptions propagate from scheduler tasks
            // This would crash the scheduler and potentially the vehicle
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            use_emergency_control_mode();
        }
    }
    
    void sensor_reading_task() {
        // NON-CRITICAL TASK: Can skip iterations if needed
        
        // Check time budget before starting
        if (AP::scheduler().time_available_usec() < 500) {
            // Insufficient time - skip this iteration
            sensor_read_skipped_count++;
            return;
        }
        
        // Attempt sensor reading with timeout
        bool success = read_sensor_with_timeout(2000);  // 2ms timeout
        if (!success) {
            // Sensor read failed - use previous value
            sensor_error_count++;
            if (sensor_error_count > 10) {
                // Too many failures - report sensor fault
                gcs().send_text(MAV_SEVERITY_ERROR, "Sensor failure detected");
            }
            return;
        }
        
        // Success - reset error counter
        sensor_error_count = 0;
        process_sensor_data();
    }
    
private:
    bool system_ready();
    void use_previous_control_outputs();
    void update_attitude_control();
    void calculate_motor_outputs();
    void use_emergency_control_mode();
    bool read_sensor_with_timeout(uint32_t timeout_us);
    void process_sensor_data();
    
    uint32_t sensor_read_skipped_count = 0;
    uint32_t sensor_error_count = 0;
};
```

#### Performance Monitoring Integration

```cpp
/**
 * @brief Performance monitoring patterns for scheduler optimization
 */

class PerformanceAwareVehicle {
public:
    void setup() {
        // Enable performance monitoring
        scheduler.get_options().set(AP_Scheduler::Options::RECORD_TASK_INFO);
        
        // Initialize with performance logging
        scheduler.init(&scheduler_tasks[0], 
                      ARRAY_SIZE(scheduler_tasks), 
                      LOG_PERFORMANCE_BIT);
        
        // Set up performance monitoring
        performance_monitor_timer.start();
    }
    
    void performance_monitoring_task() {
        // Check scheduler health periodically
        float load_average = AP::scheduler().load_average();
        
        if (load_average > 0.9) {
            // High CPU load - take protective action
            gcs().send_text(MAV_SEVERITY_WARNING, "High CPU load: %.1f%%", load_average * 100);
            
            // Reduce non-critical task rates
            reduce_telemetry_rate();
            disable_optional_features();
        }
        else if (load_average < 0.6 && features_disabled) {
            // Load reduced - can re-enable features
            restore_normal_operation();
        }
        
        // Log performance statistics
        Log_Write_Performance_Stats();
    }
    
    void adaptive_algorithm_task() {
        // Adapt algorithm complexity based on available time
        uint32_t time_available = AP::scheduler().time_available_usec();
        
        if (time_available > 2000) {
            // Plenty of time - use high-precision algorithm
            run_high_precision_navigation();
        }
        else if (time_available > 1000) {
            // Limited time - use standard algorithm
            run_standard_navigation();
        }
        else {
            // Very limited time - use fast approximation
            run_fast_navigation_approximation();
        }
    }
    
private:
    void reduce_telemetry_rate();
    void disable_optional_features();
    void restore_normal_operation();
    void Log_Write_Performance_Stats();
    void run_high_precision_navigation();
    void run_standard_navigation();
    void run_fast_navigation_approximation();
    
    AP_HAL::Util::perf_counter_t performance_monitor_timer;
    bool features_disabled = false;
};
```

#### Testing and Validation Patterns

```cpp
/**
 * @brief Testing patterns for scheduler integration validation
 */

class SchedulerTestFramework {
public:
    void validate_task_timing() {
        // Test 1: Verify all tasks complete within time budgets
        for (uint8_t i = 0; i < num_tasks; i++) {
            uint32_t max_observed_time = measure_task_execution_time(i);
            if (max_observed_time > scheduler_tasks[i].max_time_micros) {
                printf("FAIL: Task %s exceeded budget: %u > %u us\n",
                       scheduler_tasks[i].name,
                       max_observed_time,
                       scheduler_tasks[i].max_time_micros);
            }
        }
    }
    
    void validate_task_rates() {
        // Test 2: Verify tasks execute at configured rates
        for (uint8_t i = 0; i < num_tasks; i++) {
            float expected_rate = scheduler_tasks[i].rate_hz;
            float measured_rate = measure_task_execution_rate(i);
            
            float rate_error = fabs(measured_rate - expected_rate) / expected_rate;
            if (rate_error > 0.05) {  // 5% tolerance
                printf("FAIL: Task %s rate error: %.1f Hz vs %.1f Hz (%.1f%%)\n",
                       scheduler_tasks[i].name,
                       measured_rate,
                       expected_rate,
                       rate_error * 100);
            }
        }
    }
    
    void load_test() {
        // Test 3: System behavior under high load
        printf("Running load test...\n");
        
        // Artificially increase task execution times
        for (int load_level = 50; load_level <= 120; load_level += 10) {
            set_artificial_load_percentage(load_level);
            
            // Run for 10 seconds
            uint32_t start_time = AP_HAL::millis();
            while (AP_HAL::millis() - start_time < 10000) {
                scheduler.loop();
            }
            
            // Check scheduler health
            float load_avg = scheduler.load_average();
            float loop_rate = scheduler.get_filtered_loop_rate_hz();
            
            printf("Load %d%%: avg=%.2f, rate=%.1fHz\n", load_level, load_avg, loop_rate);
            
            // System should remain stable even under overload
            if (loop_rate < scheduler.get_loop_rate_hz() * 0.8) {
                printf("WARNING: Loop rate degraded significantly\n");
            }
        }
    }
    
private:
    uint32_t measure_task_execution_time(uint8_t task_index);
    float measure_task_execution_rate(uint8_t task_index);
    void set_artificial_load_percentage(int percentage);
};
```

## Advanced Configuration

### Dynamic Task Management

```cpp
/**
 * @brief Advanced dynamic task management for adaptive systems
 */

class AdaptiveScheduler {
public:
    void update_task_priorities() {
        // Dynamically adjust task priorities based on flight phase
        FlightMode current_mode = get_flight_mode();
        
        switch (current_mode) {
            case STABILIZE:
                // High priority for attitude control
                set_task_priority("attitude_control", 0);
                set_task_priority("navigation", 10);
                break;
                
            case AUTO:
                // High priority for navigation
                set_task_priority("navigation", 2);
                set_task_priority("mission_execution", 3);
                break;
                
            case RTL:
                // High priority for return-to-launch navigation
                set_task_priority("rtl_navigation", 1);
                set_task_priority("obstacle_avoidance", 2);
                break;
        }
    }
    
    void enable_conditional_tasks(bool enable_precision_landing) {
        if (enable_precision_landing) {
            // Add precision landing tasks to scheduler
            add_task("precision_landing", 20, 5000, 15);
            add_task("camera_gimbal", 50, 2000, 12);
        } else {
            // Remove precision landing tasks to save CPU
            remove_task("precision_landing");
            remove_task("camera_gimbal");
        }
    }
    
private:
    void set_task_priority(const char* task_name, uint8_t priority);
    void add_task(const char* name, float rate_hz, uint16_t max_time_us, uint8_t priority);
    void remove_task(const char* task_name);
    FlightMode get_flight_mode();
};
```

### Integration with Vehicle-Specific Requirements

```cpp
/**
 * @brief Vehicle-specific scheduler customization examples
 */

// Helicopter-specific scheduler with swashplate control
class HelicopterScheduler {
    static const AP_Scheduler::Task heli_tasks[] = {
        // Helicopter-specific high-frequency tasks
        SCHED_TASK_CLASS(HeliControl, &heli, swashplate_mixing,     400, 1200, 0),
        SCHED_TASK_CLASS(HeliControl, &heli, rotor_speed_control,   100, 1500, 1),
        SCHED_TASK_CLASS(HeliControl, &heli, tail_rotor_control,    400,  800, 2),
        
        // Standard vehicle tasks with helicopter tuning
        SCHED_TASK_CLASS(AttitudeControl, &attitude, heli_attitude,  400, 1000, 3),
        SCHED_TASK_CLASS(Navigation, &nav, collective_navigation,     50, 2000, 5),
    };
};

// Submarine-specific scheduler with depth control
class SubmarineScheduler {
    static const AP_Scheduler::Task sub_tasks[] = {
        // Underwater-specific control tasks
        SCHED_TASK_CLASS(DepthControl, &depth, pressure_control,     100, 1500, 0),
        SCHED_TASK_CLASS(BuoyancyControl, &buoyancy, ballast_control, 10, 2000, 1),
        SCHED_TASK_CLASS(ThrusterMixer, &thrusters, mix_thrusters,   100, 1200, 2),
        
        // Underwater navigation with sonar
        SCHED_TASK_CLASS(SonarNav, &sonar, obstacle_avoidance,        20, 3000, 5),
        SCHED_TASK_CLASS(UnderwaterNav, &nav, underwater_navigation,   5, 2500, 8),
    };
};
```

## Conclusion

The AP_Scheduler provides a robust foundation for real-time vehicle control with deterministic timing guarantees essential for flight safety. Key integration points include:

1. **Task Definition**: Use SCHED_TASK_CLASS macro with appropriate priorities and timing budgets
2. **Initialization**: Call scheduler.init() after system setup but before main loop
3. **Main Loop**: Use scheduler.loop() as the only operation in the main vehicle loop
4. **Synchronization**: Use scheduler semaphore for INS coordination when needed
5. **Performance**: Monitor load average and adapt task complexity accordingly

Following these patterns ensures reliable, deterministic behavior across all ArduPilot vehicle types while maintaining the flexibility needed for diverse autonomous applications.

### References

#### Source Files
- `libraries/AP_Scheduler/AP_Scheduler.h` - Core scheduler interface and task definitions
- `libraries/AP_Scheduler/AP_Scheduler.cpp` - Implementation with detailed timing algorithms
- `libraries/AP_Scheduler/examples/Scheduler_test/Scheduler_test.cpp` - Complete integration example

#### Key Methods
- `AP_Scheduler::init()` - Scheduler initialization with task list and parameters
- `AP_Scheduler::loop()` - Main execution loop with INS synchronization
- `AP_Scheduler::run()` - Priority-based task execution within time budget
- `AP_Scheduler::get_semaphore()` - INS synchronization semaphore access
- `SCHED_TASK_CLASS()` - Task definition macro for structured task creation
- `FAST_TASK_CLASS()` - Fast task definition for critical control loops

#### Performance Monitoring
- `AP_Scheduler::load_average()` - CPU load calculation for system health
- `AP_Scheduler::time_available_usec()` - Runtime time budget queries
- `PerfInfo` - Detailed performance statistics and timing analysis