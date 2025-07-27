# AP_Scheduler API Reference

## Overview

The AP_Scheduler library provides ArduPilot's deterministic real-time task scheduling system, enabling precise execution timing for autonomous vehicle control systems. This API reference documents all public interfaces, classes, structures, and macros available for vehicle integration and system development.

**Key Features:**
- Deterministic task execution at rates up to 8kHz
- Priority-based cooperative multitasking
- Comprehensive performance monitoring and statistics
- Thread-safe operation with HAL synchronization primitives
- Adaptive load balancing and resource management
- Integration with AP_Vehicle framework and parameter system

**Safety-Critical Architecture:**
The scheduler forms the core timing foundation for all ArduPilot systems, managing critical flight control loops, sensor processing, navigation algorithms, and safety monitoring with microsecond precision. Proper understanding and usage of this API is essential for maintaining flight safety and system stability.

---

## Core Classes

### AP_Scheduler Class

The main scheduler class providing deterministic real-time task management for autonomous vehicle control systems.

#### Constructor

```cpp
AP_Scheduler()
```

**Description:** Default constructor for the scheduler singleton. Initializes internal data structures, performance monitoring systems, and synchronization primitives.

**Usage:** 
- Called automatically during system initialization
- Uses singleton pattern - access via `get_singleton()`
- Constructor does not start task execution - call `init()` followed by `loop()`

**Thread Safety:** Not thread-safe - constructor should only be called once during system startup.

#### Static Methods

```cpp
static AP_Scheduler* get_singleton()
```

**Description:** Provides access to the single global AP_Scheduler instance used throughout the ArduPilot system.

**Returns:** 
- `AP_Scheduler*` - Pointer to global scheduler instance
- `nullptr` - If scheduler has not been initialized

**Thread Safety:** Thread-safe after initialization.

**Example:**
```cpp
AP_Scheduler *sched = AP_Scheduler::get_singleton();
if (sched) {
    uint16_t current_rate = sched->get_loop_rate_hz();
}
```

#### Core Scheduler Methods

```cpp
void init(const Task *tasks, uint8_t num_tasks, uint32_t log_performance_bit)
```

**Description:** Initialize the task scheduler with vehicle-specific task configuration. Must be called during vehicle initialization before starting the main control loop.

**Parameters:**
- `tasks` - Pointer to array of Task structures defining vehicle-specific tasks. Array must remain valid for scheduler lifetime.
- `num_tasks` - Number of tasks in the tasks array. Must be > 0 and ≤ 50 for typical configurations.
- `log_performance_bit` - Bitmask bit position for enabling performance data logging. Typically uses `MASK_LOG_PM` (bit 19). Set to 0 to disable.

**Thread Safety:** Not thread-safe - must be called from main thread only.

**Safety Considerations:**
- **⚠️ WARNING:** Calling `init()` multiple times can cause undefined behavior and system instability
- **⚠️ WARNING:** Task `rate_hz` values must be achievable given main loop rate
- **⚠️ WARNING:** `max_time_micros` values must be conservative - tasks exceeding limits will be terminated

**Example:**
```cpp
const AP_Scheduler::Task scheduler_tasks[] = {
    SCHED_TASK_CLASS(Copter, &copter, fast_loop,    400, 150,  0),  // Critical attitude control  
    SCHED_TASK_CLASS(Copter, &copter, rc_loop,       50,  50,  3),  // RC input processing
    SCHED_TASK_CLASS(Copter, &copter, update_GPS,    50, 200, 10),  // GPS processing
};
scheduler.init(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), MASK_LOG_PM);
```

---

```cpp
void loop()
```

**Description:** Main scheduler execution loop implementing real-time task processing. Should be called continuously from the vehicle's main loop.

**Execution Cycle:**
1. **Timing Synchronization** - Waits for next scheduler tick
2. **Task Execution** - Runs scheduled tasks based on rates and priorities  
3. **Performance Monitoring** - Collects execution statistics
4. **Adaptive Management** - Adjusts parameters for real-time performance

**Thread Safety:** Must be called from main vehicle thread only.

**Safety Considerations:**
- **⚠️ CRITICAL:** This method must be the ONLY function called from vehicle main loop
- **⚠️ WARNING:** Calling before `init()` results in undefined behavior
- **⚠️ WARNING:** Additional processing in main loop interferes with timing-critical operation

**Performance Characteristics:**
- Execution Rate: Matches configured main loop rate (typically 400Hz)
- Timing Precision: Microsecond-level using HAL timing services
- CPU Utilization: Adaptive management maintains <90% average utilization
- Jitter Control: Loop timing jitter typically <10 microseconds

**Example:**
```cpp
void loop() {
    // This should be the ONLY statement in the main loop
    scheduler.loop();
}
```

---

```cpp
void tick()
```

**Description:** Advance the scheduler tick counter and update task scheduling state. Typically called automatically by `loop()` but can be used manually for testing.

**Thread Safety:** Thread-safe using atomic operations for counter updates.

**Safety Considerations:**
- **⚠️ WARNING:** Manual tick advancement can disrupt normal scheduler timing
- **⚠️ WARNING:** Only use when normal `loop()` execution is not active

**Tick Counter Details:**
- 16-bit counter wraps every ~2.7 minutes at 400Hz
- 32-bit counter provides >3 hours before wraparound  
- Used for calculating task execution intervals and scheduling decisions

**Example (Testing):**
```cpp
// Manual scheduler advancement for unit testing
void test_scheduler_timing() {
    AP_Scheduler *sched = AP_Scheduler::get_singleton();
    uint16_t initial_ticks = sched->ticks();
    
    for (int i = 0; i < 100; i++) {
        sched->tick();
    }
    
    EXPECT_EQ(sched->ticks(), initial_ticks + 100);
}
```

---

```cpp
void run(uint32_t time_available)
```

**Description:** Execute scheduled tasks within the specified time budget. Core task execution engine implementing cooperative multitasking system.

**Parameters:**
- `time_available` - Maximum time budget in microseconds for task execution. Must be > 0 and ≤ 10000 microseconds.

**Execution Process:**
1. **Task Selection** - Determines ready tasks based on rates and timing
2. **Priority Ordering** - Schedules tasks in priority order with load balancing
3. **Time Budget Management** - Allocates execution time based on constraints
4. **Overrun Protection** - Monitors and terminates tasks exceeding time limits
5. **Performance Monitoring** - Collects detailed timing statistics

**Thread Safety:** Must be called from main thread only.

**Safety Considerations:**
- **⚠️ WARNING:** `time_available` is a hard constraint - exceeded tasks will be skipped
- **⚠️ WARNING:** Tasks exceeding `max_time_micros` will be forcibly terminated
- **⚠️ WARNING:** Do not call from interrupt contexts or multiple threads

**Performance Characteristics:**
- Execution Overhead: 10-50 microseconds per call
- Task Dispatch Time: 1-5 microseconds per task
- Time Precision: Microsecond-level accuracy
- Deterministic Behavior: Consistent execution patterns

---

#### Performance and Monitoring Methods

```cpp
float load_average()
```

**Description:** Calculate current system CPU load average as a percentage based on spare time analysis.

**Returns:** 
- `float` - System load average (0.0-1.0+)
  - 0.0: System completely idle
  - 0.5: System at 50% utilization  
  - 0.9: System heavily loaded
  - 1.0+: System overloaded

**Load Interpretation Guidelines:**

| Load Range | System Status | Recommended Action |
|------------|---------------|-------------------|
| 0.0 - 0.7  | Normal operation | Continue monitoring |
| 0.7 - 0.85 | Moderate load | Review task priorities |  
| 0.85 - 0.95| High load | Optimize critical tasks |
| 0.95 - 1.0 | Critical load | Reduce non-essential functions |
| > 1.0      | Overloaded | Emergency optimization required |

**Safety Considerations:**
- **⚠️ WARNING:** Load values consistently above 0.95 indicate critical overload
- **⚠️ WARNING:** Sustained values above 1.0 indicate systemic overload requiring immediate action

**Example:**
```cpp
void monitor_system_performance() {
    float current_load = scheduler.load_average();
    
    if (current_load > 0.9f) {
        // System heavily loaded - reduce non-critical functions
        disable_non_essential_logging();
        reduce_telemetry_rates();
        
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "High CPU load: %.1f%%", current_load * 100);
    }
}
```

---

```cpp
void update_logging()
```

**Description:** Update scheduler logging and telemetry systems. Performs periodic maintenance of performance data collection and log management.

**Update Rate:** Should be called at approximately 1Hz rate from a low-priority scheduled task.

**Operations Performed:**
- Updates long-term performance statistics and trending data
- Manages log file rotation and storage optimization  
- Synchronizes telemetry data with ground control stations
- Performs housekeeping for performance monitoring systems

**Thread Safety:** Thread-safe and can be called from any context.

**Safety Considerations:**
- **⚠️ WARNING:** Calling at high rates (>10Hz) can impact system performance

**Example:**
```cpp
// Scheduled task for logging updates (1Hz rate)
const AP_Scheduler::Task scheduler_tasks[] = {
    SCHED_TASK_CLASS(Copter, &copter, update_scheduler_logging, 1, 200, 100),
};

void Copter::update_scheduler_logging() {
    scheduler.update_logging();
}
```

---

```cpp
void Log_Write_Performance()
```

**Description:** Write comprehensive performance data to the flight data logger in PERF message format.

**PERF Message Contents:**
- Main loop timing statistics (min/max/average execution time)
- Per-task execution time profiling and overrun counters
- System CPU load percentage and trending information
- Memory utilization statistics and peak usage data
- Task scheduling effectiveness and missed execution counts

**Thread Safety:** Thread-safe logging operations.

**Safety Considerations:**
- **⚠️ WARNING:** High-rate calls can overwhelm logging system and impact performance
- **⚠️ WARNING:** Large PERF messages may cause buffer overruns on memory-constrained systems

**Recommended Usage:** Call at 0.1-1Hz rate for comprehensive analysis without performance impact.

---

#### Timing and Configuration Methods

```cpp
uint16_t get_loop_rate_hz()
```

**Description:** Get the configured main loop execution rate in Hertz.

**Returns:** `uint16_t` - Main loop rate in Hz (typically 50-8000Hz)

**Thread Safety:** Thread-safe after initialization.

**Rate Selection Guidelines:**

| Vehicle Type | Typical Rate | Rationale |
|-------------|--------------|-----------|
| Multirotor  | 400-800Hz    | Attitude control stability |  
| Fixed Wing  | 50-400Hz     | Aerodynamic response time |
| Rover       | 50-200Hz     | Ground vehicle dynamics |
| Submarine   | 50-100Hz     | Underwater control response |

---

```cpp
uint32_t get_loop_period_us()
```

**Description:** Get the main loop period in microseconds.

**Returns:** `uint32_t` - Loop period in microseconds (typically 125-20000µs)

**Calculation:** `1,000,000 / loop_rate_hz`

**Thread Safety:** Thread-safe with cached optimization.

**Example:**
```cpp
uint32_t loop_period_us = scheduler.get_loop_period_us();
uint32_t gyro_interval_us = loop_period_us;     // Every loop
uint32_t gps_interval_us = loop_period_us * 8;  // Every 8th loop
```

---

```cpp
float get_loop_period_s()
```

**Description:** Get the main loop period in seconds as floating-point value.

**Returns:** `float` - Loop period in seconds (typically 0.000125 - 0.02 seconds)

**Usage:** Ideal for control algorithms requiring delta-time calculations.

**Example:**
```cpp
void update_pid_controller() {
    float dt = scheduler.get_loop_period_s();
    
    // Update PID controller with precise timing
    attitude_controller.set_dt(dt);
    position_controller.set_dt(dt);
    
    // Physics integration using consistent time step
    velocity += acceleration * dt;
    position += velocity * dt;
}
```

---

#### Real-Time Status Methods

```cpp
uint16_t ticks() const
```

**Description:** Get the current 16-bit scheduler tick counter value.

**Returns:** `uint16_t` - Current tick counter (0-65535)

**Wraparound:** Occurs every ~2.7 minutes at 400Hz operation.

**Thread Safety:** Thread-safe const method.

**Safety Considerations:**
- **⚠️ WARNING:** Counter wraparound must be handled in timing calculations

---

```cpp
uint32_t ticks32() const  
```

**Description:** Get the current 32-bit scheduler tick counter value for extended precision.

**Returns:** `uint32_t` - Current 32-bit tick counter (0-4294967295)

**Wraparound:** Occurs every ~3 hours at 400Hz operation.

**Usage:** For long-duration timing measurements requiring extended precision.

---

```cpp
uint16_t time_available_usec() const
```

**Description:** Get remaining execution time available for the currently executing task.

**Returns:** 
- `uint16_t` - Remaining time in microseconds for current task
- `0` - If no task executing or time budget exceeded

**Usage:** Enables tasks to implement adaptive processing strategies based on available time.

**Thread Safety:** Thread-safe for use within scheduled tasks.

**Example:**
```cpp
void adaptive_navigation_task() {
    uint16_t time_remaining = scheduler.time_available_usec();
    
    if (time_remaining > 500) {
        // Sufficient time for full processing
        perform_complete_navigation_update();
    } else if (time_remaining > 200) {
        // Limited time - essential processing only
        perform_critical_navigation_update();
    } else {
        // Very limited time - defer to next cycle
        return;
    }
}
```

---

```cpp
float get_filtered_loop_time() const
```

**Description:** Get exponentially filtered main loop execution time for stable performance monitoring.

**Returns:** `float` - Filtered loop execution time in seconds (typically 0.001-0.01s)

**Filtering:** Uses exponential smoothing with ~0.5 second time constant.

**Usage:** Suitable for telemetry, performance trending, and automated system management.

**Safety Considerations:**
- **⚠️ WARNING:** Filtered timing consistently exceeding target indicates systematic performance problems

---

```cpp
float get_filtered_loop_rate_hz()
```

**Description:** Get exponentially filtered main loop execution rate.

**Returns:** `float` - Filtered loop execution rate in Hz (actual achieved frequency)

**Usage:** Provides actual system performance measurement for validation and monitoring.

---

```cpp
float get_last_loop_time_s() const
```

**Description:** Get execution time of the most recently completed main loop cycle.

**Returns:** `float` - Last loop execution time in seconds (typically 0.0005-0.05s)

**Usage:** Provides immediate feedback on current system performance and timing anomaly detection.

**Safety Considerations:**
- **⚠️ WARNING:** Loop times significantly exceeding target period indicate timing violations

---

```cpp
uint64_t get_loop_start_time_us() const
```

**Description:** Get timestamp when current main loop cycle began execution.

**Returns:** `uint64_t` - Loop start timestamp in microseconds since system boot

**Precision:** Microsecond-level timing suitable for detailed performance analysis.

**Usage:** Essential for precise timing analysis, synchronization, and event correlation.

---

```cpp
uint32_t get_extra_loop_us() const  
```

**Description:** Get amount of extra time being added to each scheduler loop cycle beyond standard period.

**Returns:** `uint32_t` - Extra time per loop in microseconds (typically 0-5000µs)

**Interpretation:**
- 0µs: System operating at target loop rate
- 500µs: Light adaptation for occasional overruns
- 2000µs: Moderate adaptation for consistent overload  
- 5000µs: Heavy adaptation for severely overloaded system

**Safety Considerations:**
- **⚠️ WARNING:** Consistent extra loop time indicates systematic performance problems
- **⚠️ WARNING:** Extra time reduces control bandwidth and may affect vehicle handling

---

#### Thread Safety and Diagnostics

```cpp
HAL_Semaphore& get_semaphore()
```

**Description:** Get reference to scheduler's internal recursive synchronization semaphore.

**Returns:** `HAL_Semaphore&` - Reference to internal recursive semaphore

**Usage:** For advanced applications requiring thread-safe access to scheduler data.

**Thread Safety:** Recursive semaphore supports multiple acquisitions from same thread.

**Safety Considerations:**
- **⚠️ WARNING:** Improper semaphore use can cause deadlocks or race conditions
- **⚠️ WARNING:** Holding semaphore for extended periods blocks main scheduler loop
- **⚠️ WARNING:** Do not call from interrupt contexts unless documented as interrupt-safe

**Recommended Usage:**
```cpp
// Safe access using RAII wrapper
void background_performance_analysis() {
    AP_Scheduler *sched = AP_Scheduler::get_singleton();
    
    WITH_SEMAPHORE(sched->get_semaphore());
    
    // Safe access to scheduler internal data
    float current_load = sched->load_average();
    uint16_t tick_count = sched->ticks();
    
    analyze_performance_trends(current_load, tick_count);
    // Semaphore automatically released at scope exit
}
```

---

```cpp
uint8_t debug_flags()
```

**Description:** Get current scheduler debug flags configuration controlling diagnostic output.

**Returns:** `uint8_t` - Current debug flags bitmask (0-255)

**Debug Flag Definitions:**
- Bit 0: Enable detailed task execution logging
- Bit 1: Enable timing overrun warnings  
- Bit 2: Enable load balancing diagnostics
- Bit 3: Enable priority scheduling analysis
- Bits 4-7: Reserved for future diagnostic features

**Safety Considerations:**
- **⚠️ WARNING:** Enabling extensive debugging can impact scheduler performance

---

```cpp
void task_info(ExpandingString &str)
```

**Description:** Generate comprehensive task information summary for diagnostic display.

**Parameters:**
- `str` - ExpandingString reference to receive formatted task information

**Generated Information:**
- Task name and priority level
- Configured execution rate and maximum time limit  
- Actual execution statistics (frequency, duration, overruns)
- Performance metrics (average/min/max execution times)
- Current task status and health indicators

**Safety Considerations:**
- **⚠️ WARNING:** Generating task information may briefly delay normal scheduler operation

**Example Output Format:**
```text
Task Information Summary:
========================
fast_loop        : Rate=400Hz  MaxTime=150us  Priority=0   [OK]
  Executions: 24000  Overruns: 0  AvgTime: 95us  MaxTime: 142us

rc_loop          : Rate=50Hz   MaxTime=50us   Priority=3   [OK] 
  Executions: 3000   Overruns: 2  AvgTime: 35us  MaxTime: 68us
```

---

## Task Definition Structures

### Task Structure

**Description:** Task descriptor structure defining scheduler task properties and constraints.

```cpp
struct Task {
    task_fn_t function;          // Function pointer to task implementation
    const char *name;            // Human-readable task name for debugging
    float rate_hz;               // Target execution rate in Hertz
    uint16_t max_time_micros;    // Maximum allowed execution time in microseconds
    uint8_t priority;            // Task priority level (0=highest, 255=lowest)
};
```

#### Field Descriptions

**`task_fn_t function`**
- **Type:** Function pointer to task implementation
- **Description:** Bound function called when task is scheduled to execute
- **Binding:** Typically bound to vehicle class methods using `FUNCTOR_BIND`
- **Thread Context:** Called from main vehicle thread context

**`const char *name`**
- **Type:** String identifier for debugging and monitoring
- **Description:** Human-readable task name used in performance logging and debug output
- **Generation:** Automatically generated by task definition macros
- **Usage:** Ground control station displays, debug output, performance analysis

**`float rate_hz`**
- **Type:** Target execution rate in Hertz
- **Range:** 0.1 Hz to 8000 Hz depending on hardware capabilities
- **Special Values:** 
  - `0.0` indicates fast task that runs every tick
  - Values > main loop rate will be throttled automatically
- **Safety Considerations:**
  - **⚠️ WARNING:** Rates above 1000Hz should be reserved for critical control tasks
  - **⚠️ WARNING:** Actual execution rate may be lower if system is overloaded

**`uint16_t max_time_micros`**
- **Type:** Maximum allowed execution time in microseconds  
- **Range:** 10-65535 microseconds
- **Purpose:** Hard limit preventing any single task from blocking scheduler
- **Enforcement:** Tasks exceeding limit are forcibly terminated and logged as overruns
- **Safety Considerations:**
  - **⚠️ CRITICAL:** This is a critical safety parameter affecting system stability
  - **⚠️ WARNING:** Set conservatively based on worst-case execution time
  - **⚠️ WARNING:** Tasks consistently exceeding limit can cause control instabilities

**Typical Time Limit Guidelines:**
- Simple sensor reads: 10-50 microseconds
- Basic processing tasks: 50-200 microseconds  
- Complex algorithms: 200-1000 microseconds
- Non-critical background tasks: 1000+ microseconds

**`uint8_t priority`**
- **Type:** Task priority level (0=highest, 255=lowest)
- **Purpose:** Determines execution order when multiple tasks are ready
- **Conflict Resolution:** Lower numeric values receive higher priority
- **Safety Considerations:**
  - **⚠️ WARNING:** Priority 0 should only be used for safety-critical control loops
  - **⚠️ WARNING:** Improper priority assignment can starve important system functions

**Recommended Priority Ranges:**
- 0-2: Critical control loops (attitude, motor control)
- 3-10: Important navigation and sensor processing  
- 11-50: General vehicle functions
- 51-100: Telemetry and communication
- 101-200: Logging and non-critical monitoring
- 201-255: Background and diagnostic tasks

---

## Task Definition Macros

### SCHED_TASK_CLASS Macro

**Description:** Scheduler task definition macro for vehicle-specific class methods, simplifying creation of task table entries.

```cpp
#define SCHED_TASK_CLASS(classname, classptr, func, _rate_hz, _max_time_micros, _priority)
```

**Parameters:**
- `classname` - Name of vehicle class (e.g., Copter, Plane, Rover)
- `classptr` - Pointer to vehicle class instance
- `func` - Method name to be executed as scheduled task
- `_rate_hz` - Task execution rate in Hertz (1-8000Hz range)
- `_max_time_micros` - Maximum allowed execution time in microseconds
- `_priority` - Task priority level (0=highest, 255=lowest)

**Safety Considerations:**
- **⚠️ WARNING:** `_max_time_micros` parameter is critical for system stability
- **⚠️ WARNING:** Tasks exceeding limit will be forcibly terminated
- **⚠️ WARNING:** Priority 0 tasks should only be used for safety-critical control loops
- **⚠️ WARNING:** Task rates above 1000Hz should only be used for critical control loops

**Usage Example:**
```cpp
const AP_Scheduler::Task scheduler_tasks[] = {
    SCHED_TASK_CLASS(Copter, &copter, fast_loop,     400, 150,  0),  // Critical attitude control
    SCHED_TASK_CLASS(Copter, &copter, rc_loop,        50,  50,  3),  // RC input processing  
    SCHED_TASK_CLASS(Copter, &copter, update_GPS,     50, 200, 10),  // GPS processing
    SCHED_TASK_CLASS(Copter, &copter, update_batt,    10, 100, 15),  // Battery monitoring
    SCHED_TASK_CLASS(Copter, &copter, ten_hz_logging, 10, 300, 20),  // System logging
};
```

---

### FAST_TASK_CLASS Macro

**Description:** Fast loop task definition macro for highest-priority control tasks that execute at maximum rate within main control loop.

```cpp
#define FAST_TASK_CLASS(classname, classptr, func)
```

**Parameters:**
- `classname` - Name of vehicle class implementing fast task
- `classptr` - Pointer to vehicle class instance
- `func` - Method name for fast task implementation

**Characteristics:**
- Execute at every scheduler tick (maximum possible rate)
- Bypass normal rate limiting and scheduling delays
- Automatically receive `FAST_TASK_PRI0` priority
- No explicit rate or time limits (rely on cooperative yielding)

**Safety Considerations:**
- **⚠️ WARNING:** Fast tasks must complete within minimal time (<100 microseconds)
- **⚠️ WARNING:** Only use for absolutely critical control functions
- **⚠️ WARNING:** Overuse will degrade overall system performance and stability

**Usage Example:**
```cpp
const AP_Scheduler::Task fast_tasks[] = {
    FAST_TASK_CLASS(Copter, &copter, ahrs_update),      // AHRS sensor fusion
    FAST_TASK_CLASS(Copter, &copter, attitude_control), // Attitude stabilization
};
```

---

## Enumerations

### Options Enum

**Description:** Scheduler configuration options bitmask controlling optional features.

```cpp
enum class Options : uint8_t {
    RECORD_TASK_INFO = 1 << 0  // Enable detailed task execution information recording
};
```

#### RECORD_TASK_INFO Option

**Value:** `1 << 0` (bit 0)

**Description:** Enable comprehensive timing statistics, execution counts, and performance metrics for each task.

**Features When Enabled:**
- Per-task execution time measurement with microsecond precision
- Task deadline monitoring and missed deadline detection  
- CPU load percentage calculation and trending analysis
- Task frequency analysis and timing jitter measurement
- Performance regression detection and alerting

**Resource Impact:**
- **Memory Usage:** Minimal increase for statistics storage
- **CPU Overhead:** <1% typical impact
- **Benefits:** Required for detailed performance logging and analysis tools

**Usage:**
```cpp
// Enable during scheduler initialization
scheduler.init(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), 
               MASK_LOG_PM | AP_Scheduler::Options::RECORD_TASK_INFO);
```

---

### FastTaskPriorities Enum

**Description:** Priority levels for time-critical fast tasks executing at maximum scheduler rate.

```cpp
enum FastTaskPriorities {
    FAST_TASK_PRI0 = 0,  // Highest priority fast task level
    FAST_TASK_PRI1 = 1,  // Second-level fast task priority  
    FAST_TASK_PRI2 = 2,  // Third-level fast task priority
    MAX_FAST_TASK_PRIORITIES = 3  // Maximum supported priority levels
};
```

#### Priority Level Descriptions

**`FAST_TASK_PRI0` (Priority 0)**
- **Usage:** Most critical control functions requiring execution every scheduler tick
- **Examples:** Attitude control, sensor fusion (AHRS)
- **Safety Considerations:**
  - **⚠️ WARNING:** Only use for absolutely essential control functions
  - **⚠️ WARNING:** Overuse can prevent other fast tasks from executing

**`FAST_TASK_PRI1` (Priority 1)**  
- **Usage:** Important fast tasks that can yield to PRI0 tasks when necessary
- **Examples:** Secondary control functions, critical sensor processing
- **Behavior:** Execute every tick but yield to higher priority fast tasks

**`FAST_TASK_PRI2` (Priority 2)**
- **Usage:** Lowest priority fast tasks benefiting from high-rate execution
- **Examples:** Non-critical high-frequency processing
- **Behavior:** May be skipped during high-load conditions to maintain higher priority tasks

**`MAX_FAST_TASK_PRIORITIES` (Value 3)**
- **Usage:** Defines upper bound for fast task priority enumeration
- **Purpose:** Validation and array sizing in scheduler internals

---

## Performance Monitoring System

### PerfInfo Class

**Description:** Integrated high-resolution performance monitoring and analysis system providing real-time statistical analysis of scheduler timing and system resource utilization.

#### Core Performance Methods

```cpp
float get_filtered_time() const
```

**Description:** Get exponentially filtered estimate of main loop execution time.

**Returns:** `float` - Filtered loop execution time in microseconds

**Filtering:** Exponential smoothing with α=0.02 (time constant ~49 samples)

**Usage:** Stable performance monitoring, adaptive control decisions, optimization triggers

---

```cpp
float get_filtered_loop_rate_hz() const
```

**Description:** Get exponentially filtered estimate of actual main loop execution rate.

**Returns:** `float` - Filtered loop execution rate in Hz

**Calculation:** `1000000.0f / get_filtered_time()`

**Usage:** Real-time performance validation, system health monitoring

---

```cpp
void check_loop_time(uint32_t time_in_micros)
```

**Description:** Update performance statistics with current loop execution time measurement.

**Parameters:**
- `time_in_micros` - Loop execution time in microseconds

**Operations:**
- Updates exponential filter with new measurement
- Calculates min/max timing boundaries
- Detects long-running loops and updates counters
- Manages ignore_loop flag for statistical integrity

**Thread Safety:** Thread-safe for use from main scheduler loop.

---

```cpp
void reset()
```

**Description:** Reset all performance statistics to initial state.

**Operations:**
- Clears all timing statistics and counters
- Resets filtered values to 0.0 (will converge to actual performance)
- Initializes min/max tracking boundaries
- Clears long-running loop detection

**Usage:** System initialization, diagnostic reset procedures

---

```cpp
void ignore_this_loop()
```

**Description:** Mark the next loop timing measurement for exclusion from performance statistics.

**Purpose:** Maintains statistical accuracy when known anomalous conditions occur.

**Usage Scenarios:**
- System initialization and warm-up periods
- Debug operations and development breakpoints  
- One-time calibration procedures and intensive setup
- Flash memory operations and blocking I/O activities

**Automatic Reset:** Flag cleared automatically after next `check_loop_time()` call.

**Example:**
```cpp
void perform_intensive_operation() {
    perf_monitor.ignore_this_loop();  // Mark next loop for exclusion
    
    // Perform operation known to extend loop time
    calibrate_all_sensors();         // May take 10+ milliseconds
    initialize_terrain_database();   // File I/O operations
}
```

---

### TaskInfo Structure

**Description:** Per-task performance statistics structure storing execution timing and deadline compliance data.

```cpp
struct TaskInfo {
    uint32_t tick_count;        // Number of times task has executed
    uint32_t elapsed_time_us;   // Total accumulated execution time in microseconds  
    uint16_t max_time_us;       // Maximum recorded execution time in microseconds
    uint16_t overrun_count;     // Number of times task exceeded max_time_micros limit
};
```

#### Field Descriptions

**`uint32_t tick_count`**
- **Description:** Count of successful task executions since system start or reset
- **Range:** 0 to 4,294,967,295 (sufficient for years of operation)
- **Usage:** Calculate average execution time, execution frequency analysis
- **Reset:** Returns to 0 on system restart or performance reset

**`uint32_t elapsed_time_us`**  
- **Description:** Cumulative execution time for all task invocations in microseconds
- **Range:** 0 to 4,294,967,295 microseconds (~71 minutes total execution)
- **Usage:** Average calculation: `elapsed_time_us / tick_count`
- **Overflow:** Rare but possible for very long-running tasks

**`uint16_t max_time_us`**
- **Description:** Peak execution time recorded for any single task invocation
- **Range:** 0 to 65,535 microseconds (sufficient for scheduler task limits)
- **Usage:** Worst-case timing analysis, overrun threshold validation
- **Update:** Only increases when new maximum is observed

**`uint16_t overrun_count`**
- **Description:** Count of task executions exceeding the configured `max_time_micros` limit
- **Range:** 0 to 65,535 overruns
- **Usage:** Task timing compliance analysis, system health monitoring
- **Safety Significance:** Non-zero values indicate potential system stability issues

#### Usage Examples

```cpp
// Access task performance data
const TaskInfo* task_stats = perf_monitor.get_task_info(task_id);
if (task_stats != nullptr && task_stats->tick_count > 0) {
    // Calculate average execution time
    uint32_t avg_time_us = task_stats->elapsed_time_us / task_stats->tick_count;
    
    // Check for timing violations
    if (task_stats->overrun_count > 0) {
        float overrun_rate = (float)task_stats->overrun_count / task_stats->tick_count * 100.0f;
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Task %u: %.1f%% overrun rate, max time %uus", 
                       task_id, overrun_rate, task_stats->max_time_us);
    }
}
```

---

## Parameter System Integration

### Parameter Group Definition

**Description:** AP_Param system integration enabling persistent storage and user configuration of scheduler parameters.

```cpp
static const struct AP_Param::GroupInfo var_info[];
```

**Available Parameters:**
- **SCHED_DEBUG** (`_debug`) - Debug flags controlling diagnostic output and logging detail
- **SCHED_LOOP_RATE** (`_loop_rate_hz`) - Main loop rate setting for scheduler timing
- **SCHED_OPTIONS** (`_options`) - Behavioral options and feature flags

**Parameter Characteristics:**
- **Persistence:** Stored in EEPROM/Flash across power cycles
- **Validation:** Automatic range checking and safety constraints
- **Runtime Modification:** Real-time parameter changes via ground control stations
- **Backup/Restore:** Integration with parameter backup and restoration systems

**Safety Considerations:**
- **⚠️ WARNING:** Modifying scheduler parameters incorrectly can cause timing violations
- **⚠️ WARNING:** Parameter changes may require system restart to take full effect
- **⚠️ WARNING:** Invalid configurations can lead to control instabilities or crashes

---

## Configuration System

### Build-Time Configuration

**Description:** Compile-time configuration macros controlling scheduler functionality and resource allocation.

#### AP_SCHEDULER_ENABLED

```cpp
#ifndef AP_SCHEDULER_ENABLED
#define AP_SCHEDULER_ENABLED 1
#endif
```

**Description:** Enable ArduPilot deterministic real-time task scheduler.

**Values:**
- `1` (default) - Full scheduler functionality enabled
- `0` - Scheduler disabled (NOT recommended for flight operations)

**When Enabled (1):**
- Deterministic task execution at configurable rates (1Hz to 8kHz)
- Priority-based task scheduling with deadline management  
- Real-time performance monitoring and statistics collection
- Task execution time measurement and optimization
- Failsafe detection for missed deadlines and timing violations

**When Disabled (0):**
- Eliminates scheduler overhead but sacrifices timing guarantees
- Loss of performance monitoring and diagnostic capabilities
- Reduced advanced task management and priority handling
- Loss of timing-based safety checks and failsafe mechanisms

**Safety Considerations:**
- **⚠️ CRITICAL SAFETY IMPACT:** Disabling scheduler removes timing guarantees essential for stable flight control
- **⚠️ WARNING:** Control loop timing jitter can affect vehicle stability
- **⚠️ WARNING:** Loss of real-time performance monitoring capabilities

**Platform Requirements:**
- **ChibiOS/STM32:** Required for hard real-time control loop execution
- **Linux:** Provides soft real-time scheduling with best-effort timing
- **ESP32:** Essential for resource-constrained dual-core task coordination
- **SITL:** Enables timing simulation and performance validation

---

#### AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED

```cpp
#ifndef AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED  
#define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 1
#endif
```

**Description:** Enable extended task information and debugging capabilities.

**Values:**
- `1` (default) - Extended diagnostics enabled
- `0` - Minimal overhead configuration

**Extended Features When Enabled:**
- Per-task execution time measurement with microsecond precision
- Task deadline monitoring and missed deadline detection
- CPU load percentage calculation and trending analysis  
- Task frequency analysis and timing jitter measurement
- Memory usage tracking for task-specific allocations
- Performance regression detection and alerting

**Resource Impact:**
- **Memory Usage:** 2-4KB increase depending on task count
- **CPU Overhead:** <1% typical, may increase during intensive profiling
- **Benefits:** Essential for development, testing, and field diagnostics

**Platform Optimization:**
- **ChibiOS/STM32:** High-precision timing using hardware counters, minimal overhead
- **Linux:** System timer-based profiling, moderate precision, low overhead
- **ESP32:** Dual-core timing analysis, task affinity tracking, medium overhead  
- **SITL:** Full profiling simulation with unlimited resource assumptions

---

## Thread Safety Guidelines

### Synchronization Patterns

**Main Thread Operations:**
- `init()` - Scheduler initialization must be from main thread only
- `loop()` - Main execution loop must be from main thread only  
- `run()` - Task execution must be from main thread only
- `tick()` - Tick advancement must be from main thread only

**Thread-Safe Operations:**
- `get_singleton()` - Safe after initialization
- `ticks()` and `ticks32()` - Atomic counter reads
- `get_loop_rate_hz()` and timing methods - Safe after initialization
- `load_average()` - Safe statistical calculations
- `get_semaphore()` - Safe semaphore access

**Synchronization Requirements:**
- Use `WITH_SEMAPHORE(scheduler.get_semaphore())` for multi-threaded access
- Avoid holding semaphore for extended periods (>1ms)
- Do not call from interrupt contexts unless documented as interrupt-safe
- Serialize all scheduler configuration changes

**Example Thread-Safe Access:**
```cpp
void background_analysis_thread() {
    AP_Scheduler *sched = AP_Scheduler::get_singleton();
    if (!sched) return;
    
    // Thread-safe access using RAII semaphore management
    WITH_SEMAPHORE(sched->get_semaphore());
    
    // Safe access to scheduler data
    float load = sched->load_average();
    uint16_t ticks = sched->ticks();
    
    // Perform analysis with consistent data
    analyze_system_performance(load, ticks);
    
    // Semaphore automatically released at scope exit
}
```

---

## Safety Guidelines and Best Practices

### Critical Safety Considerations

#### Task Timing Requirements

**Maximum Execution Time Limits:**
- **⚠️ CRITICAL:** Set `max_time_micros` conservatively based on worst-case execution time
- **⚠️ WARNING:** Tasks exceeding limits are forcibly terminated and logged as overruns  
- **⚠️ WARNING:** Consistent overruns can cause incomplete processing and control instabilities

**Recommended Time Limits:**
- Critical control loops: 50-200 microseconds
- Sensor processing: 100-500 microseconds
- Navigation algorithms: 200-1000 microseconds
- Communication tasks: 500-2000 microseconds
- Background processing: 1000-5000 microseconds

#### Priority Assignment Guidelines

**Priority 0-2 (Critical):**
- **Usage:** Safety-critical control loops only (attitude, motor control)
- **⚠️ WARNING:** Misuse can starve essential system functions
- **Examples:** Attitude stabilization, motor mixing, critical sensor fusion

**Priority 3-10 (High):**
- **Usage:** Important navigation and sensor processing
- **Examples:** GPS processing, EKF updates, RC input handling

**Priority 11-50 (Normal):**
- **Usage:** General vehicle functions and mode management
- **Examples:** Flight mode logic, mission processing, battery monitoring

**Priority 51+ (Low):**
- **Usage:** Telemetry, logging, non-critical monitoring
- **Examples:** GCS communication, data logging, system diagnostics

#### System Load Management

**Load Monitoring Thresholds:**
- **Normal Operation:** 0.0-0.7 load average
- **Caution:** 0.7-0.85 load average - Review task priorities
- **Warning:** 0.85-0.95 load average - Optimize critical tasks  
- **Critical:** 0.95-1.0 load average - Reduce non-essential functions
- **Emergency:** >1.0 load average - Immediate optimization required

**Load Reduction Strategies:**
```cpp
void manage_system_load() {
    float load = scheduler.load_average();
    
    if (load > 0.9f) {
        // High load - reduce non-critical functions
        reduce_telemetry_rates();
        disable_non_essential_logging();
        skip_background_processing();
        
    } else if (load < 0.5f) {
        // Low load - can enable additional features
        enable_enhanced_diagnostics();
        increase_logging_detail();
    }
}
```

#### Real-Time Performance Validation

**Timing Validation Checks:**
```cpp
void validate_scheduler_performance() {
    float target_time = scheduler.get_loop_period_s();  
    float actual_time = scheduler.get_filtered_loop_time();
    float performance_ratio = target_time / actual_time;
    
    if (performance_ratio < 0.8f) {
        // Significant performance degradation
        gcs().send_text(MAV_SEVERITY_CRITICAL,
                       "Scheduler performance degraded: %.1f%% efficiency",
                       performance_ratio * 100);
        
        // Trigger performance recovery
        enable_performance_optimization();
    }
}
```

---

### Integration Best Practices

#### Vehicle Integration Pattern

```cpp
class Copter : public AP_Vehicle {
public:
    void setup() override {
        // Initialize all subsystems first
        init_ardupilot();
        
        // Configure scheduler tasks
        const AP_Scheduler::Task scheduler_tasks[] = {
            SCHED_TASK_CLASS(Copter, this, fast_loop,     400, 150,  0),
            SCHED_TASK_CLASS(Copter, this, rc_loop,        50,  50,  3),  
            SCHED_TASK_CLASS(Copter, this, throttle_loop,  50,  75,  5),
            SCHED_TASK_CLASS(Copter, this, update_GPS,     50, 200, 10),
            SCHED_TASK_CLASS(Copter, this, update_batt,    10, 100, 15),
        };
        
        // Initialize scheduler with tasks and performance logging
        scheduler.init(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), MASK_LOG_PM);
    }
    
    void loop() override {
        // Main scheduler execution - this should be the ONLY statement
        scheduler.loop();
    }
    
private:
    // Task implementations
    void fast_loop();      // Critical attitude control - 400Hz, 150us max
    void rc_loop();        // RC input processing - 50Hz, 50us max  
    void throttle_loop();  // Throttle management - 50Hz, 75us max
    void update_GPS();     // GPS processing - 50Hz, 200us max
    void update_batt();    // Battery monitoring - 10Hz, 100us max
};
```

#### Task Implementation Guidelines

```cpp
void Copter::fast_loop() {
    // Check available time for adaptive processing
    uint16_t time_available = scheduler.time_available_usec();
    
    // Always perform critical operations
    read_AHRS();                    // ~30us - critical sensor fusion
    update_attitude_control();     // ~80us - flight control
    
    // Optional processing based on available time
    if (time_available > 100) {
        update_position_control();  // ~40us - navigation
    }
    
    if (time_available > 140) {
        motors_output();            // ~20us - motor commands  
    }
    
    // Validate execution time
    uint16_t time_remaining = scheduler.time_available_usec();
    if (time_remaining < 10) {
        // Log if cutting timing close
        gcs().send_text(MAV_SEVERITY_INFO, "fast_loop timing tight: %uus remaining", 
                       time_remaining);
    }
}
```

---

## Troubleshooting Guide

### Common Issues and Solutions

#### High CPU Load (>90%)

**Symptoms:**
- Load average consistently above 0.9
- Tasks missing execution deadlines
- Control performance degradation

**Diagnosis:**
```cpp
void diagnose_high_load() {
    ExpandingString task_info;
    scheduler.task_info(task_info);
    
    // Look for tasks with high overrun counts
    gcs().send_text(MAV_SEVERITY_INFO, "Task Analysis:");
    gcs().send_text(MAV_SEVERITY_INFO, task_info.get_string());
}
```

**Solutions:**
1. Optimize high-frequency tasks (reduce processing in critical loops)
2. Lower non-critical task execution rates  
3. Increase `max_time_micros` for tasks that consistently overrun
4. Disable non-essential features during high-load conditions
5. Consider hardware upgrade for sustained high computational demands

#### Task Overruns

**Symptoms:**
- Tasks exceeding `max_time_micros` limits
- Irregular control loop execution
- Warning messages about task termination

**Solutions:**
1. **Increase Time Limits:** Adjust `max_time_micros` based on actual requirements
2. **Optimize Task Code:** Profile and optimize expensive operations  
3. **Split Large Tasks:** Break complex tasks into smaller, incremental operations
4. **Lower Task Rates:** Reduce execution frequency for non-critical tasks

#### Timing Jitter

**Symptoms:**
- Inconsistent loop execution times
- Control instabilities
- High variance in performance measurements

**Solutions:**
1. **Identify Interference:** Check for interrupt-heavy operations
2. **Reduce System Load:** Lower overall computational demands
3. **Improve Task Distribution:** Balance processing across multiple loop cycles
4. **Hardware Validation:** Ensure adequate processing power for configuration

---

## Version Compatibility

### ArduPilot Version Support

**Current API Version:** Compatible with ArduPilot 4.5+

**Backward Compatibility:**
- API maintains compatibility with existing vehicle integrations
- Parameter system provides automatic migration for configuration changes
- New features are opt-in to preserve existing behavior

**Forward Compatibility:**
- API designed for extensibility without breaking changes
- New diagnostic features can be added without affecting core functionality
- Performance monitoring system supports additional metrics without API changes

---

## References and Further Reading

### Related Documentation
- **AP_Vehicle Integration Guide** - Vehicle-specific scheduler integration patterns
- **HAL Documentation** - Hardware abstraction layer and timing services  
- **Parameter System Guide** - Configuration management and persistent storage
- **Performance Analysis Tools** - Ground control station integration and log analysis

### Source Code References
- `libraries/AP_Scheduler/AP_Scheduler.h` - Main scheduler class definition
- `libraries/AP_Scheduler/PerfInfo.h` - Performance monitoring system
- `libraries/AP_Scheduler/AP_Scheduler_config.h` - Build-time configuration options
- `libraries/AP_Scheduler/AP_Scheduler.cpp` - Core scheduler implementation

### Development Resources
- **ArduPilot Developer Documentation** - System architecture and development guidelines
- **SITL User Guide** - Software-in-the-loop simulation for scheduler testing
- **Ground Control Station Integration** - Real-time performance monitoring displays
- **Log Analysis Tools** - Post-flight performance analysis and optimization

---

*This API reference provides comprehensive documentation for the AP_Scheduler library. For additional support, consult the ArduPilot developer community and official documentation at ardupilot.org.*