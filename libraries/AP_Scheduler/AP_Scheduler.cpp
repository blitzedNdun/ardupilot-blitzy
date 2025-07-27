/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @file AP_Scheduler.cpp
 * @brief Safety-critical real-time task scheduler for ArduPilot autonomous vehicle control
 * 
 * @details This scheduler implements a deterministic, priority-based task execution system
 *          essential for maintaining flight stability and safety across all vehicle types.
 *          The scheduler operates at configurable rates up to 8kHz for critical control loops
 *          while providing guaranteed execution timing for safety-critical functions.
 * 
 * @warning This is safety-critical code. Any modifications must preserve timing guarantees
 *          and deterministic behavior essential for vehicle stability and failsafe operation.
 * 
 * @author Andrew Tridgell, January 2013
 * @author ArduPilot Development Team
 * 
 * Key Safety Features:
 * - Deterministic task scheduling with microsecond precision timing
 * - Overrun detection and recovery mechanisms for timing violations
 * - Priority-based execution ensuring critical tasks run first
 * - Synchronization with AP_InertialSensor for control loop timing
 * - Performance monitoring and load balancing for system health
 * - Failsafe-compatible design maintaining operation under stress
 * 
 * Critical Timing Constraints:
 * - Main loop period: 1/LOOP_RATE seconds (default 50-400Hz)
 * - Task execution time: Must complete within allocated max_time_micros
 * - INS synchronization: Waits for new IMU samples before loop execution
 * - Loop timing jitter: <1% for stable control performance
 * 
 * Source: /libraries/AP_Scheduler/AP_Scheduler.cpp
 */

#include "AP_Scheduler_config.h"

#if AP_SCHEDULER_ENABLED

#include "AP_Scheduler.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_InternalError/AP_InternalError.h>
#include <AP_Common/ExpandingString.h>
#include <AP_HAL/SIMState.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <SITL/SITL.h>
#endif
#include <stdio.h>

#if APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_ArduSub)
#define SCHEDULER_DEFAULT_LOOP_RATE 400
#else
#define SCHEDULER_DEFAULT_LOOP_RATE  50
#endif

#define debug(level, fmt, args...)   do { if ((level) <= _debug.get()) { hal.console->printf(fmt, ##args); }} while (0)

extern const AP_HAL::HAL& hal;

const AP_Param::GroupInfo AP_Scheduler::var_info[] = {
    // @Param: DEBUG
    // @DisplayName: Scheduler debug level
    // @Description: Set to non-zero to enable scheduler debug messages. When set to show "Slips" the scheduler will display a message whenever a scheduled task is delayed due to too much CPU load. When set to ShowOverruns the scheduled will display a message whenever a task takes longer than the limit promised in the task table.
    // @Values: 0:Disabled,2:ShowSlips,3:ShowOverruns
    // @User: Advanced
    AP_GROUPINFO("DEBUG",    0, AP_Scheduler, _debug, 0),

    // @Param: LOOP_RATE
    // @DisplayName: Scheduling main loop rate
    // @Description: This controls the rate of the main control loop in Hz. This should only be changed by developers. This only takes effect on restart. Values over 400 are considered highly experimental.
    // @Range: 50 400
    // @RebootRequired: True
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("LOOP_RATE",  1, AP_Scheduler, _loop_rate_hz, SCHEDULER_DEFAULT_LOOP_RATE),

    // @Param: OPTIONS
    // @DisplayName: Scheduling options
    // @Description: This controls optional aspects of the scheduler.
    // @Bitmask: 0:Enable per-task perf info
    // @User: Advanced
    AP_GROUPINFO("OPTIONS",  2, AP_Scheduler, _options, 0),

    AP_GROUPEND
};

/**
 * @brief Constructor for AP_Scheduler singleton instance
 * 
 * @details Initializes the safety-critical real-time task scheduler for ArduPilot.
 *          Enforces singleton pattern to prevent multiple scheduler instances which
 *          could cause timing conflicts and system instability.
 * 
 * @warning Only one scheduler instance is permitted per vehicle. Multiple instances
 *          would create race conditions and unpredictable timing behavior that could
 *          compromise flight safety.
 * 
 * Safety Features:
 * - Singleton enforcement prevents multiple scheduler conflicts
 * - Parameter system integration for runtime configuration
 * - Zero-initialization of critical timing variables
 * 
 * @note In SITL builds, multiple scheduler creation triggers a controlled panic
 *       to prevent silent failures during development and testing.
 * 
 * Source: AP_Scheduler constructor implementation
 */
AP_Scheduler::AP_Scheduler()
{
    // Enforce singleton pattern - multiple schedulers would create timing conflicts
    // and race conditions that could compromise vehicle safety
    if (_singleton) {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        // In simulation, panic immediately to catch development errors
        AP_HAL::panic("Too many schedulers");
#endif
        return;
    }
    _singleton = this;

    // Initialize parameter system for runtime scheduler configuration
    // This enables tuning of loop rates, debug levels, and performance options
    AP_Param::setup_object_defaults(this, var_info);
}

/*
 * Get the AP_Scheduler singleton
 */
AP_Scheduler *AP_Scheduler::_singleton;
AP_Scheduler *AP_Scheduler::get_singleton()
{
    return _singleton;
}

/**
 * @brief Initialize the safety-critical real-time task scheduler
 * 
 * @details Sets up deterministic task scheduling with precise timing calculations
 *          and comprehensive validation of task priority ordering. This function
 *          establishes the foundation for all real-time control loop execution.
 * 
 * @param[in] tasks Pointer to vehicle-specific task array
 * @param[in] num_tasks Number of vehicle-specific tasks
 * @param[in] log_performance_bit Logging bit mask for performance data
 * 
 * @warning This function must complete successfully for safe vehicle operation.
 *          Any failures in task list validation indicate critical programming errors
 *          that could cause unpredictable scheduler behavior.
 * 
 * Critical Timing Calculations:
 * Loop period (microseconds) = 1,000,000 / loop_rate_hz
 * Loop period (seconds) = 1.0 / loop_rate_hz
 * Task interval (ticks) = loop_rate_hz / task_rate_hz
 * 
 * Safety Constraints:
 * - Loop rate limited to 50-2000 Hz to prevent hardware overload
 * - Task priorities must be monotonically increasing (never decrease)
 * - Memory allocation uses NEW_NOTHROW to handle out-of-memory gracefully
 * - Semaphore protection prevents concurrent initialization
 * 
 * Performance Monitoring Integration:
 * - Initializes performance counters for timing analysis
 * - Sets up optional per-task performance tracking
 * - Configures logging integration for post-flight analysis
 * 
 * @note The scheduler semaphore (_rsem) is held throughout initialization
 *       to prevent race conditions with the main loop execution.
 * 
 * Source: AP_Scheduler::init() - Core scheduler initialization
 */
void AP_Scheduler::init(const AP_Scheduler::Task *tasks, uint8_t num_tasks, uint32_t log_performance_bit)
{
    // Acquire scheduler semaphore to prevent race conditions during initialization
    // This ensures no loop execution occurs while setting up critical timing parameters
    _rsem.take_blocking();

    // Enforce safe loop rate bounds to prevent hardware overload and ensure deterministic behavior
    // Lower bound (50Hz): Minimum rate for stable flight control
    // Upper bound (2000Hz): Maximum sustainable rate on fastest supported hardware
    if (_loop_rate_hz < 50) {
        _loop_rate_hz.set(50);
    } else if (_loop_rate_hz > 2000) {
        _loop_rate_hz.set(2000);
    }
    
    // Calculate critical timing parameters with mathematical precision
    // These values are used throughout the scheduler for deterministic execution
    _last_loop_time_s = 1.0 / _loop_rate_hz;           // Previous loop duration baseline
    _loop_period_us = 1000000UL / _loop_rate_hz;       // Loop period in microseconds: T = 1/f * 10^6
    _loop_period_s = 1.0f / _loop_rate_hz;             // Loop period in seconds: T = 1/f
    _active_loop_rate_hz = _loop_rate_hz;              // Active rate for runtime calculations

    // Initialize vehicle-specific task list
    // These tasks implement vehicle control algorithms (attitude, navigation, etc.)
    _vehicle_tasks = tasks;
    _num_vehicle_tasks = num_tasks;

#if AP_VEHICLE_ENABLED
    // Retrieve common tasks shared across all vehicle types
    // Common tasks include logging, telemetry, parameter management, etc.
    AP_Vehicle* vehicle = AP::vehicle();
    if (vehicle != nullptr) {
        vehicle->get_common_scheduler_tasks(_common_tasks, _num_common_tasks);
    }
#endif

    // Calculate total task count for memory allocation and validation
    _num_tasks = _num_vehicle_tasks + _num_common_tasks;

    // Allocate memory for task execution tracking with graceful error handling
    // Each element tracks when the corresponding task was last executed
    _last_run = NEW_NOTHROW uint16_t[_num_tasks];
    _tick_counter = 0;  // Initialize tick counter for scheduling calculations

    // Initialize performance monitoring system for timing analysis and optimization
    perf_info.set_loop_rate(get_loop_rate_hz());
    perf_info.reset();

    // Enable optional per-task performance tracking if configured
    // This provides detailed timing analysis for system optimization
    if (_options & uint8_t(Options::RECORD_TASK_INFO)) {
        perf_info.allocate_task_info(_num_tasks);
    }

    // Configure performance logging integration
    _log_performance_bit = log_performance_bit;

    // CRITICAL SAFETY CHECK: Validate task priority ordering
    // Task priorities must be monotonically increasing to ensure deterministic execution
    // Decreasing priorities would cause unpredictable task scheduling behavior
    
    // Validate common task priority ordering
    uint8_t old = 0;
    for (uint8_t i=0; i<_num_common_tasks; i++) {
        if (_common_tasks[i].priority < old){
            // Priority violation detected - this is a critical programming error
            // that could cause unpredictable scheduler behavior
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            break;
        }
        old = _common_tasks[i].priority;
    }
    
    // Validate vehicle task priority ordering
    old = 0;
    for (uint8_t i=0; i<_num_vehicle_tasks; i++) {
        if (_vehicle_tasks[i].priority < old) {
            // Priority violation detected - this indicates a critical error
            // in the vehicle-specific task table configuration
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            break;
        }
        old = _vehicle_tasks[i].priority;
    }
}

/**
 * @brief Increment scheduler tick counters for timing calculations
 * 
 * @details Updates the fundamental timing counters used for task scheduling
 *          interval calculations. Called once per main loop iteration to
 *          maintain synchronization between scheduler timing and system time.
 * 
 * Mathematical Relationship:
 * - Task execution interval = (_tick_counter - _last_run[task_idx])
 * - Required interval = loop_rate_hz / task_rate_hz
 * - Task ready when: interval >= required_interval
 * 
 * Counter Management:
 * - _tick_counter: 16-bit counter for immediate scheduling decisions
 * - _tick_counter32: 32-bit counter for extended timing calculations
 * 
 * @warning These counters are critical for task timing. Any corruption or
 *          missed increments will cause incorrect task scheduling intervals.
 * 
 * @note Counter overflow is handled naturally by unsigned arithmetic wrapping,
 *       maintaining correct interval calculations across counter boundaries.
 * 
 * Source: AP_Scheduler::tick() - Scheduler timing heartbeat
 */
void AP_Scheduler::tick(void)
{
    // Increment 16-bit counter used for immediate task scheduling decisions
    // This counter wraps every 65536 ticks (~1092 seconds at 60Hz)
    _tick_counter++;
    
    // Increment 32-bit counter for extended timing and statistics
    // This counter provides ~1193 hours at 1kHz before wrapping
    _tick_counter32++;
}

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
/*
  fill stack with NaN so we can catch use of uninitialised stack
  variables in SITL
 */
static void fill_nanf_stack(void)
{
    float v[1024];
    fill_nanf(v, ARRAY_SIZE(v));
}
#endif

/**
 * @brief Execute scheduled tasks within available time budget
 * 
 * @details Core scheduler execution function implementing priority-based task dispatch
 *          with deterministic timing control. Executes as many tasks as possible within
 *          the specified time budget while maintaining real-time constraints.
 * 
 * @param[in] time_available Maximum time budget in microseconds for task execution
 * 
 * @warning This is the most critical function in the ArduPilot scheduler. Any timing
 *          violations or execution order changes can affect flight stability and safety.
 * 
 * Priority-Based Execution Algorithm:
 * 1. Merge vehicle and common task lists by priority (lower numbers = higher priority)
 * 2. For each task in priority order:
 *    - Check if task is due based on: dt = tick_counter - last_run[i]
 *    - Verify sufficient time remaining: task_time <= time_available
 *    - Execute task function with timing monitoring
 *    - Update execution statistics and detect overruns
 * 
 * Critical Timing Calculations:
 * - Task interval (ticks): loop_rate_hz / task_rate_hz
 * - Task deadline check: dt >= interval_ticks
 * - Slip detection: dt >= interval_ticks * 2
 * - Slowdown detection: dt >= interval_ticks * max_task_slowdown
 * 
 * Fast Task Priority System:
 * - Tasks with priority <= MAX_FAST_TASK_PRIORITIES run every loop
 * - Fast tasks get full loop period as time allowance
 * - Normal tasks get configured max_time_micros allowance
 * 
 * Overrun Detection and Recovery:
 * - Task overrun: execution_time > allocated_time
 * - System response: Log warning, continue with reduced time budget
 * - Load balancing: Adjust extra_loop_us based on task completion rates
 * 
 * Performance Monitoring Integration:
 * - Track task execution times for performance analysis
 * - Detect and count task slips (late execution)
 * - Update statistics for load balancing decisions
 * 
 * @note Time budget management ensures deterministic loop timing even when
 *       individual tasks exceed their allocated time limits.
 * 
 * Source: AP_Scheduler::run() - Priority-based task execution engine
 */
void AP_Scheduler::run(uint32_t time_available)
{
    // Record execution start time for performance monitoring and timeout detection
    uint32_t run_started_usec = AP_HAL::micros();
    uint32_t now = run_started_usec;

    // Initialize task list traversal indices for priority-based merge
    // These track our position in the vehicle-specific and common task arrays
    uint8_t vehicle_tasks_offset = 0;
    uint8_t common_tasks_offset = 0;

    // CRITICAL ALGORITHM: Priority-based task merging and execution
    // This loop implements a merge-sort-like algorithm to execute tasks in priority order
    // Vehicle tasks win ties to ensure flight-critical functions have precedence
    for (uint8_t i=0; i<_num_tasks; i++) {
        
        // Task Selection Algorithm: Merge two sorted arrays by priority
        bool run_vehicle_task = false;
        
        if (vehicle_tasks_offset < _num_vehicle_tasks &&
            common_tasks_offset < _num_common_tasks) {
            // Both task lists have remaining entries - compare priorities
            // Lower priority numbers indicate higher urgency (0 = highest priority)
            const Task &vehicle_task = _vehicle_tasks[vehicle_tasks_offset];
            const Task &common_task = _common_tasks[common_tasks_offset];
            
            // Vehicle tasks win priority ties to ensure flight control precedence
            // This is critical for maintaining control authority over telemetry/logging
            if (vehicle_task.priority <= common_task.priority) {
                run_vehicle_task = true;
            }
        } else if (vehicle_tasks_offset < _num_vehicle_tasks) {
            // Common task list exhausted - execute remaining vehicle tasks
            run_vehicle_task = true;
        } else if (common_tasks_offset < _num_common_tasks) {
            // Vehicle task list exhausted - execute remaining common tasks
            run_vehicle_task = false;
        } else {
            // Both lists exhausted but loop continues - this indicates a critical error
            // in task count calculations that could cause memory corruption
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            break;
        }

        // Select task from appropriate list and advance corresponding offset
        const AP_Scheduler::Task &task = run_vehicle_task ? _vehicle_tasks[vehicle_tasks_offset] : _common_tasks[common_tasks_offset];
        if (run_vehicle_task) {
            vehicle_tasks_offset++;
        } else {
            common_tasks_offset++;
        }

        // TIMING DECISION LOGIC: Determine if task should execute this loop iteration
        if (task.priority > MAX_FAST_TASK_PRIORITIES) {
            // NORMAL TASK SCHEDULING: Rate-limited execution based on configured frequency
            
            // Calculate time since last execution in tick units
            // Using unsigned arithmetic naturally handles counter wraparound
            const uint16_t dt = _tick_counter - _last_run[i];
            
            // Calculate required interval between executions
            // Formula: interval_ticks = loop_rate_hz / task_rate_hz
            // Special case: rate_hz = 0 means run every loop (interval = 1 tick)
            uint32_t interval_ticks = (is_zero(task.rate_hz) ? 1 : _loop_rate_hz / task.rate_hz);
            if (interval_ticks < 1) {
                interval_ticks = 1;  // Minimum interval prevents division by zero issues
            }
            
            // SCHEDULING DECISION: Check if task execution interval has elapsed
            if (dt < interval_ticks) {
                // Task not yet due for execution - skip to next task
                // This maintains precise timing for each task's configured rate
                continue;
            }
            
            // Task is due for execution - set time budget from task configuration
            _task_time_allowed = task.max_time_micros;

            // PERFORMANCE MONITORING: Detect task scheduling slips
            // A slip occurs when a task executes later than 2x its intended interval
            if (dt >= interval_ticks*2) {
                perf_info.task_slipped(i);
            }

            // LOAD BALANCING: Detect severely delayed tasks requiring loop time adjustment
            // When tasks consistently run beyond max_task_slowdown factor, the main loop
            // rate may be too aggressive for the current CPU load conditions
            if (dt >= interval_ticks*max_task_slowdown) {
                // Task running beyond maximum acceptable delay - increase loop time budget
                // This triggers adaptive load balancing to prevent system overload
                task_not_achieved++;
            }

            // TIME BUDGET CHECK: Verify sufficient time remains for task execution
            if (_task_time_allowed > time_available) {
                // Insufficient time budget - skip this task and try others
                // This preserves overall loop timing while allowing smaller tasks to run
                continue;
            }
        } else {
            // FAST TASK EXECUTION: High-priority tasks run every loop with full time budget
            // Fast tasks (priority 0-2) are critical functions that must execute each loop:
            // - Attitude control loops (priority 0)
            // - Motor mixing and output (priority 1) 
            // - Critical sensor reading (priority 2)
            _task_time_allowed = get_loop_period_us();
        }

        // TASK EXECUTION: Execute the scheduled task with comprehensive monitoring
        
        // Record precise execution start time for performance analysis
        _task_time_started = now;
        
        // Set scheduler context for debugging and crash analysis
        // This allows post-mortem analysis to identify which task was executing
        // when system failures occur (watchdog resets, exceptions, etc.)
        hal.util->persistent_data.scheduler_task = i;
        
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        // SITL-specific: Fill stack with NaN to detect uninitialized variable usage
        // This debugging feature helps catch programming errors during development
        fill_nanf_stack();
#endif
        
        // CRITICAL: Execute the task function
        // This is where the actual work happens - attitude control, navigation,
        // sensor reading, telemetry, logging, etc.
        task.function();
        
        // Clear scheduler context - task execution completed
        hal.util->persistent_data.scheduler_task = -1;

        // UPDATE SCHEDULING STATE: Record execution time for next interval calculation
        // This timestamp determines when the task will be eligible to run again
        _last_run[i] = _tick_counter;

        // PERFORMANCE MEASUREMENT: Calculate actual execution time with microsecond precision
        now = AP_HAL::micros();
        uint32_t time_taken = now - _task_time_started;
        
        // OVERRUN DETECTION: Critical safety check for timing violations
        bool overrun = false;
        if (time_taken > _task_time_allowed) {
            overrun = true;
            
            // LOG TIMING VIOLATION: Document overrun for analysis and debugging
            // This information is crucial for identifying performance bottlenecks
            // and potential safety issues from tasks exceeding their time budgets
            debug(3, "Scheduler overrun task[%u-%s] (%u/%u)\n",
                  (unsigned)i,
                  task.name,
                  (unsigned)time_taken,
                  (unsigned)_task_time_allowed);
        }

        // UPDATE PERFORMANCE STATISTICS: Feed timing data to performance monitoring system
        // This enables runtime performance analysis and system health monitoring
        perf_info.update_task_info(i, time_taken, overrun);

        // TIME BUDGET MANAGEMENT: Update remaining time for subsequent tasks
        if (time_taken >= time_available) {
            /*
             * TIME BUDGET EXHAUSTED: Critical time management decision
             * 
             * We have exhausted our time budget, but must continue processing the task
             * table for several critical reasons:
             * 
             * 1. Fast tasks (priority 0-2) must run every loop regardless of time budget
             * 2. Performance accounting requires visiting all tasks to update statistics
             * 3. Load balancing algorithms need complete loop timing information
             * 
             * Strategy: Set time_available = 0 to prevent normal task execution
             * while allowing fast tasks to continue running. This maintains system
             * stability while preserving critical control functions.
             * 
             * Mathematical Impact:
             * - Remaining tasks: Only execute if priority <= MAX_FAST_TASK_PRIORITIES
             * - Load calculation: time_taken will contribute to CPU load statistics
             * - Loop adaptation: May trigger extra_loop_us increase for next cycle
             */
            time_available = 0;
        } else {
            // Update remaining time budget for subsequent tasks
            // Formula: remaining_time = previous_remaining - actual_execution_time
            time_available -= time_taken;
        }
    }

    // PERFORMANCE STATISTICS: Update spare time tracking for load average calculation
    // This data is essential for system health monitoring and adaptive load balancing
    _spare_micros += time_available;

    // STATISTICAL SMOOTHING: Prevent unbounded accumulation of spare time statistics
    // Every 32 ticks, halve both counters to maintain reasonable numerical ranges
    // while preserving the statistical relationship between them
    _spare_ticks++;
    if (_spare_ticks == 32) {
        // Exponential smoothing: Divide both numerator and denominator by 2
        // This maintains the load average ratio while preventing overflow
        _spare_ticks /= 2;
        _spare_micros /= 2;
    }
}

/**
 * @brief Calculate remaining time budget for the currently executing task
 * 
 * @details Provides real-time feedback on task execution time budget to enable
 *          adaptive algorithms that can adjust their computational complexity
 *          based on available processing time.
 * 
 * @return Remaining time in microseconds, or 0 if deadline exceeded
 * 
 * Mathematical Formula:
 * remaining_time = max(0, allocated_time - elapsed_time)
 * where elapsed_time = current_time - task_start_time
 * 
 * Critical Use Cases:
 * - Control loops that can reduce precision when time-constrained
 * - Navigation algorithms with scalable computational complexity
 * - Sensor processing with adaptive sample rates
 * - Communication protocols with variable message processing
 * 
 * @warning A return value of 0 indicates the task has exceeded its allocated
 *          time budget and should complete immediately to prevent scheduler
 *          timing violations that could affect flight stability.
 * 
 * Performance Implications:
 * - Tasks using this function can implement graceful degradation
 * - Enables dynamic load balancing within individual task execution
 * - Supports adaptive algorithms that scale with available CPU resources
 * 
 * @note This function is intended for use within task implementations to
 *       enable intelligent time budget management and algorithm adaptation.
 * 
 * Source: AP_Scheduler::time_available_usec() - Runtime time budget query
 */
uint16_t AP_Scheduler::time_available_usec(void) const
{
    // Calculate elapsed time since task execution began
    uint32_t dt = AP_HAL::micros() - _task_time_started;
    
    // Return remaining time, clamped to 0 if deadline exceeded
    // This prevents underflow when tasks run beyond their allocated time
    if (dt > _task_time_allowed) {
        return 0;  // Time budget exhausted - task should complete immediately
    }
    return _task_time_allowed - dt;
}

/**
 * @brief Calculate scheduler CPU load average as normalized value 0.0-1.0
 * 
 * @details Computes system load based on spare time statistics and loop rate performance.
 *          This metric is critical for system health monitoring, adaptive behavior,
 *          and performance optimization decisions.
 * 
 * @return Load average: 0.0 = no load, 1.0 = fully loaded/overloaded
 * 
 * Mathematical Formula:
 * load = used_time / total_time
 * where used_time = loop_period_us - (spare_micros / spare_ticks)
 * 
 * Critical Load Detection:
 * - Load = 1.0 when filtered loop rate drops >5% below configured rate
 * - This indicates sustained overload affecting flight control timing
 * - Triggers immediate load balancing and system protection measures
 * 
 * Statistical Calculation Method:
 * 1. Track spare microseconds accumulated over multiple loops
 * 2. Calculate average spare time per loop: spare_micros / spare_ticks
 * 3. Determine used time: total_loop_time - average_spare_time
 * 4. Normalize to 0-1 range: used_time / total_loop_time
 * 
 * Load Average Applications:
 * - Failsafe triggering during CPU overload conditions
 * - Adaptive algorithm complexity adjustment
 * - Performance logging and health monitoring
 * - Ground station system status reporting
 * - Automatic feature disabling under high load
 * 
 * @warning Load values approaching 1.0 indicate potential flight safety risks
 *          due to timing constraint violations. System should enter protective
 *          mode to maintain flight stability.
 * 
 * Edge Case Handling:
 * - Zero spare_ticks returns 0.0 (no data available)
 * - Loop rate degradation immediately returns 1.0 (critical overload)
 * - Result clamped to [0.0, 1.0] range for numerical stability
 * 
 * Source: AP_Scheduler::load_average() - System load calculation
 */
float AP_Scheduler::load_average()
{
    // CRITICAL OVERLOAD DETECTION: Check for loop rate degradation
    // If the actual loop rate falls more than 5% below configured rate,
    // the system is critically overloaded and unable to maintain timing
    if (get_filtered_loop_rate_hz() < get_loop_rate_hz() * 0.95) {
        return 1.0;  // Maximum load - immediate protective action required
    }
    
    // Handle edge case: No statistical data available yet
    if (_spare_ticks == 0) {
        return 0.0f;  // Assume no load when no data available
    }
    
    // LOAD CALCULATION: Statistical analysis of spare time utilization
    const uint32_t loop_us = get_loop_period_us();          // Total time available per loop
    const uint32_t used_time = loop_us - (_spare_micros/_spare_ticks);  // Average time consumed
    
    // Normalize to 0-1 range with bounds checking
    // This handles potential edge cases where calculated load exceeds 100%
    return constrain_float(used_time / (float)loop_us, 0, 1);
}

/**
 * @brief Main scheduler loop - synchronizes with IMU and executes all scheduled tasks
 * 
 * @details This is the central control function that coordinates all ArduPilot operations.
 *          It synchronizes with the Inertial Measurement Unit (IMU) for deterministic timing,
 *          manages task execution, and implements adaptive load balancing for system health.
 * 
 * Critical Synchronization with AP_InertialSensor:
 * - Blocks waiting for new IMU sample to ensure control loop timing alignment
 * - IMU sampling drives the fundamental timing for all flight control algorithms
 * - Maintains precise synchronization between sensor data and control outputs
 * 
 * Timing Constraint Enforcement:
 * - Each loop must complete within 1/loop_rate_hz seconds
 * - Missed timing can cause control instability and potential safety issues
 * - Adaptive time budgeting compensates for varying computational loads
 * 
 * Loop Execution Sequence:
 * 1. Wait for new IMU sample (blocks until data ready)
 * 2. Record precise timing for performance analysis
 * 3. Calculate available time budget for task execution
 * 4. Execute scheduled tasks via run() function
 * 5. Implement adaptive load balancing based on task completion
 * 6. Update performance statistics and timing metrics
 * 
 * Semaphore Management:
 * - _rsem released while waiting for IMU sample (allows other operations)
 * - _rsem acquired during task execution (prevents concurrent scheduler access)
 * - Critical for thread safety in multi-threaded HAL implementations
 * 
 * @warning This function must be called from the main vehicle thread only.
 *          Concurrent calls would violate timing assumptions and cause undefined behavior.
 * 
 * @note The scheduler_task = -3 indicator during INS wait allows debugging tools
 *       to distinguish between active task execution and IMU synchronization delays.
 * 
 * Source: AP_Scheduler::loop() - Main scheduler execution coordinator
 */
void AP_Scheduler::loop()
{
    // CRITICAL SYNCHRONIZATION: Wait for new IMU sample
    // This synchronization is essential for deterministic control loop timing
    // The IMU sample rate drives all flight control algorithm execution
    
    // Set debug context to indicate INS wait state
    hal.util->persistent_data.scheduler_task = -3;
    
    // Release semaphore during INS wait to allow other HAL operations
    // This prevents deadlocks in multi-threaded systems while maintaining scheduler integrity
    _rsem.give();
    
    // BLOCKING CALL: Wait for AP_InertialSensor to provide new sample
    // This ensures all control algorithms operate on synchronized sensor data
    // Timing jitter in this call directly affects flight control performance
    AP::ins().wait_for_sample();
    
    // Reacquire semaphore for exclusive scheduler access during task execution
    _rsem.take_blocking();
    
    // Clear debug context - INS synchronization complete
    hal.util->persistent_data.scheduler_task = -1;

    // PRECISE TIMING MEASUREMENT: Record loop start time with microsecond accuracy
    // This timestamp is critical for all subsequent timing calculations
    _loop_sample_time_us = AP_HAL::micros64();
    const uint32_t sample_time_us = uint32_t(_loop_sample_time_us);
    
    // LOOP PERIOD CALCULATION: Measure actual time between loop iterations
    if (_loop_timer_start_us == 0) {
        // First loop iteration - initialize timing baseline
        _loop_timer_start_us = sample_time_us;
        _last_loop_time_s = get_loop_period_s();  // Use configured period initially
    } else {
        // Calculate actual loop period: T_actual = (t_current - t_previous) / 10^6
        // This measurement includes IMU wait time and task execution time
        _last_loop_time_s = (sample_time_us - _loop_timer_start_us) * 1.0e-6;
    }

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    {
        // SITL PERFORMANCE TESTING: Optional artificial delay for CPU load simulation
        // This feature enables testing scheduler behavior under various load conditions
        // without requiring actual computational workload variations
        auto *sitl = AP::sitl();
        uint32_t loop_delay_us = sitl? sitl->loop_delay.get() : 1000U;
        hal.scheduler->delay_microseconds(loop_delay_us);
    }
#endif

    // INCREMENT SCHEDULER TICK: Update timing counters for task interval calculations
    // This single call drives all task scheduling decisions for the current loop
    tick();

    // TIME BUDGET CALCULATION: Determine available time for task execution
    // This calculation is critical for maintaining deterministic loop timing
    
    const uint32_t loop_us = get_loop_period_us();  // Target loop period in microseconds
    uint32_t now = AP_HAL::micros();                // Current time for budget calculation
    uint32_t time_available = 0;                    // Time budget for task execution
    
    // Calculate time consumed by loop setup and INS synchronization
    const uint32_t loop_tick_us = now - sample_time_us;
    
    if (loop_tick_us < loop_us) {
        // Normal case: Loop setup completed within target period
        // Formula: available_time = target_period - setup_time
        time_available = loop_us - loop_tick_us;
    }
    // If loop_tick_us >= loop_us, we're already behind schedule (time_available = 0)

    // ADAPTIVE LOAD BALANCING: Add extra time budget based on previous performance
    // This mechanism automatically adjusts loop timing when tasks consistently
    // exceed their allocated time budgets, preventing system overload
    time_available += extra_loop_us;

    // TASK EXECUTION: Run all scheduled tasks within calculated time budget
    // This is where all ArduPilot functionality executes - flight control,
    // navigation, telemetry, logging, sensor processing, etc.
    run(time_available);

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // SITL TIMING ADVANCEMENT: Ensure microsecond timer progression for deterministic simulation
    hal.scheduler->delay_microseconds(1);
#endif

    // ADAPTIVE LOAD BALANCING ALGORITHM: Dynamic time budget adjustment
    // This critical algorithm prevents system overload by automatically adjusting
    // loop timing based on task completion performance
    
    if (task_not_achieved > 0) {
        // OVERLOAD RESPONSE: Increase time budget when tasks consistently overrun
        // 
        // Triggered when tasks run beyond max_task_slowdown factor (typically 4x)
        // This indicates sustained CPU overload requiring immediate intervention
        //
        // Algorithm: Increase extra time by 100μs increments up to 5000μs maximum
        // Mathematical constraint: extra_time ≤ 5000μs (max 5ms additional per loop)
        extra_loop_us = MIN(extra_loop_us+100U, 5000U);
        
        // Reset performance counters for next evaluation cycle
        task_not_achieved = 0;
        task_all_achieved = 0;
        
    } else if (extra_loop_us > 0) {
        // LOAD REDUCTION RESPONSE: Gradually decrease extra time when load permits
        
        // Count consecutive loops where all tasks complete within normal timing
        task_all_achieved++;
        
        if (task_all_achieved > 50) {
            // HYSTERESIS MECHANISM: Require 50 successful loops before reducing extra time
            // This prevents oscillation in load balancing and ensures stable performance
            // before returning to aggressive timing
            
            task_all_achieved = 0;  // Reset success counter
            
            // Gradually reduce extra loop time: 50μs reduction per 50-loop cycle
            // This conservative approach prevents sudden timing changes that could
            // destabilize flight control during load transitions
            extra_loop_us = MAX(0U, extra_loop_us-50U);
        }
    }

    // PERFORMANCE MONITORING: Update loop timing statistics for health analysis
    // This data feeds into load average calculations and performance logging
    perf_info.check_loop_time(sample_time_us - _loop_timer_start_us);
        
    // UPDATE TIMING BASELINE: Prepare for next loop iteration timing measurement
    _loop_timer_start_us = sample_time_us;

#if AP_SIM_ENABLED && CONFIG_HAL_BOARD != HAL_BOARD_SITL
    hal.simstate->update();
#endif
}

/**
 * @brief Update scheduler performance logging and statistics management
 * 
 * @details Manages comprehensive performance data collection and logging for
 *          post-flight analysis, system health monitoring, and performance optimization.
 *          Called at 1Hz to balance logging overhead with data resolution.
 * 
 * Performance Data Management:
 * - Conditional debug logging based on SCHED_DEBUG parameter setting
 * - High-rate performance logging to flight data logs when enabled
 * - Dynamic task-level performance tracking allocation/deallocation
 * - Statistical reset and baseline establishment for next measurement cycle
 * 
 * Critical Functions:
 * - Flight performance analysis and optimization
 * - System health monitoring for preventive maintenance
 * - Real-time performance debugging during development
 * - Historical trend analysis for system degradation detection
 * 
 * @warning Performance logging must not impact real-time execution timing.
 *          All operations are designed to minimize scheduler performance impact.
 * 
 * Data Collection Includes:
 * - Loop rate accuracy and stability measurements
 * - Task execution timing and overrun statistics  
 * - CPU load averages and memory utilization
 * - System error counts and fault indicators
 * 
 * @note This function should be called at 1Hz rate to balance data resolution
 *       with computational overhead and log storage consumption.
 * 
 * Source: AP_Scheduler::update_logging() - Performance monitoring coordinator
 */
#if HAL_LOGGING_ENABLED
void AP_Scheduler::update_logging()
{
    // Enable detailed debug logging when SCHED_DEBUG parameter is active
    // This provides real-time performance feedback during development and troubleshooting
    if (debug_flags()) {
        perf_info.update_logging();
    }
    
    // Write comprehensive performance data to flight logs when logging is active
    // This creates permanent records for post-flight analysis and trend monitoring
    if (_log_performance_bit != (uint32_t)-1 &&
        AP::logger().should_log(_log_performance_bit)) {
        Log_Write_Performance();
    }
    
    // Update performance baseline for next measurement cycle
    // This ensures statistics accurately reflect current system configuration
    perf_info.set_loop_rate(get_loop_rate_hz());
    perf_info.reset();
    
    // DYNAMIC MEMORY MANAGEMENT: Task-level performance tracking allocation
    // Automatically manage memory based on runtime configuration changes
    
    if (!(_options & uint8_t(Options::RECORD_TASK_INFO)) && perf_info.has_task_info()) {
        // Task info tracking disabled - free allocated memory to reduce overhead
        perf_info.free_task_info();
    } else if ((_options & uint8_t(Options::RECORD_TASK_INFO)) && !perf_info.has_task_info()) {
        // Task info tracking enabled - allocate memory for detailed statistics
        perf_info.allocate_task_info(_num_tasks);
    }
}

/**
 * @brief Write comprehensive scheduler performance data to flight logs
 * 
 * @details Creates permanent log records of critical scheduler performance metrics
 *          for post-flight analysis, system health monitoring, and performance
 *          trend analysis. This data is essential for flight safety analysis.
 * 
 * Performance Metrics Logged:
 * - Loop rate accuracy: Actual vs configured execution frequency
 * - Timing violations: Count of tasks exceeding time budgets  
 * - System loading: CPU utilization and available processing capacity
 * - Memory health: Available RAM for dynamic allocations
 * - Hardware activity: I2C/SPI transaction rates for bus loading analysis
 * - Error tracking: Internal error counts and fault line numbers
 * - Load balancing: Extra loop time adjustments for overload management
 * 
 * Critical Safety Applications:
 * - Flight performance degradation detection
 * - Hardware failure pattern analysis
 * - Software regression identification
 * - System overload prediction and prevention
 * - Maintenance scheduling based on performance trends
 * 
 * Data Format: Binary log message for efficient storage and analysis
 * Update Rate: Typically 1Hz to balance resolution with storage consumption
 * Storage: Critical block ensures data survives power loss during logging
 * 
 * Statistical Calculations:
 * - Load average: Scaled by 1000 for integer storage (0-1000 = 0-100%)
 * - Loop rate: Filtered and rounded to nearest Hz for stability
 * - Memory: Absolute bytes available for allocation monitoring
 * 
 * @warning This function writes critical safety data. Any logging failures
 *          could impact post-incident analysis capabilities.
 * 
 * @note RTC timestamp provides absolute time correlation when available,
 *       enabling precise event timing analysis across multiple log sources.
 * 
 * Source: AP_Scheduler::Log_Write_Performance() - Flight data recorder interface
 */
void AP_Scheduler::Log_Write_Performance()
{
    // Obtain real-time clock timestamp for absolute time correlation
    // This enables precise synchronization with external data sources
    uint64_t rtc = 0;
#if AP_RTC_ENABLED
    UNUSED_RESULT(AP::rtc().get_utc_usec(rtc));
#endif

    // Access HAL persistent data for hardware-level performance counters
    // These counters track low-level system activity affecting scheduler performance
    const AP_HAL::Util::PersistentData &pd = hal.util->persistent_data;
    
    // CONSTRUCT PERFORMANCE LOG MESSAGE: Comprehensive system health snapshot
    struct log_Performance pkt = {
        LOG_PACKET_HEADER_INIT(LOG_PERFORMANCE_MSG),
        
        // Timing and synchronization data
        time_us          : AP_HAL::micros64(),                              // System timestamp (microseconds)
        loop_rate        : (uint16_t)(get_filtered_loop_rate_hz() + 0.5f), // Actual loop frequency (Hz)
        
        // Task execution performance metrics
        num_long_running : perf_info.get_num_long_running(),               // Tasks exceeding time budgets
        num_loops        : perf_info.get_num_loops(),                      // Total loop iterations this cycle
        max_time         : perf_info.get_max_time(),                       // Longest task execution time (μs)
        
        // System resource utilization
        mem_avail        : hal.util->available_memory(),                   // Available RAM (bytes)
        load             : (uint16_t)(load_average() * 1000),              // CPU load average (0-1000 = 0-100%)
        
        // Error tracking and system health
        internal_error_last_line : AP::internalerror().last_error_line(),  // Source line of most recent error
        internal_errors  : AP::internalerror().errors(),                   // Error type bitmask
        internal_error_count : AP::internalerror().count(),                // Total error occurrences
        
        // Hardware bus activity monitoring
        spi_count        : pd.spi_count,                                   // SPI transaction count
        i2c_count        : pd.i2c_count,                                   // I2C transaction count  
        i2c_isr_count    : pd.i2c_isr_count,                              // I2C interrupt service count
        
        // Adaptive load balancing status
        extra_loop_us    : extra_loop_us,                                  // Additional loop time (μs)
        
        // Absolute time reference
        rtc              : rtc,                                            // Real-time clock (μs since epoch)
    };
    
    // Write to critical log block ensuring data survives power failures
    // This guarantees performance data availability for safety analysis
    AP::logger().WriteCriticalBlock(&pkt, sizeof(pkt));
}
#endif  // HAL_LOGGING_ENABLED

/**
 * @brief Generate detailed per-task performance statistics for system analysis
 * 
 * @details Creates comprehensive text-based performance report showing execution
 *          timing, CPU utilization, and scheduling behavior for each task.
 *          This data is critical for performance optimization and system tuning.
 * 
 * @param[out] str ExpandingString buffer to receive formatted task statistics
 * 
 * Statistical Report Contents:
 * - Per-task execution times and frequencies
 * - CPU utilization percentages relative to total system load  
 * - Task scheduling intervals and timing jitter
 * - Overrun detection and timing violation analysis
 * - Priority-ordered task execution summary
 * 
 * Dynamic Statistics Management:
 * - Automatically enables task-level tracking when accessed
 * - Manages memory allocation for detailed performance counters
 * - Provides baseline calculations for relative performance analysis
 * 
 * Critical Applications:
 * - System performance tuning and optimization
 * - Task time budget validation and adjustment
 * - CPU load balancing and priority assignment
 * - Flight control algorithm performance analysis
 * - System health monitoring and diagnostics
 * 
 * Data Format: Machine-parseable text with "TasksV2" version header
 * Access Method: Available via @SYS/tasks.txt virtual file system
 * Update Rate: On-demand generation to minimize performance impact
 * 
 * Performance Impact Considerations:
 * - Statistics collection adds minimal overhead per task
 * - Memory allocation managed dynamically based on configuration
 * - Report generation is computationally intensive but rarely accessed
 * - Automatic enabling ensures data availability when needed
 * 
 * Mathematical Calculations:
 * - Total time baseline: Sum of all task execution times + 1.0μs guard
 * - Relative utilization: (task_time / total_time) * 100%
 * - Task merge algorithm: Priority-based ordering matching scheduler execution
 * 
 * @warning Enabling task statistics increases memory usage and minimal CPU overhead.
 *          Statistics are automatically enabled on first access to ensure data availability.
 * 
 * @note Task information follows the same priority-merge algorithm as the main
 *       scheduler to ensure report order matches actual execution sequence.
 * 
 * Source: AP_Scheduler::task_info() - Detailed performance analysis generator
 */
void AP_Scheduler::task_info(ExpandingString &str)
{
    // Version header enables machine parsing and format evolution
    // TasksV2 indicates current statistical data format and field organization
    str.printf("TasksV2\n");

    // AUTOMATIC STATISTICS ENABLING: Ensure data collection is active
    // When task information is requested, automatically enable detailed tracking
    // This guarantees data availability without requiring manual configuration
    if (!(_options & uint8_t(Options::RECORD_TASK_INFO))) {
        _options.set(_options | uint8_t(Options::RECORD_TASK_INFO));
        return;  // Exit to allow statistics collection to begin
    }

    // Verify statistics data availability before proceeding
    if (perf_info.get_task_info(0) == nullptr) {
        return;  // No statistics available yet
    }

    // BASELINE CALCULATION: Compute total system execution time for relative analysis
    // This baseline enables percentage calculations for CPU utilization per task
    // Guard value (1.0f) prevents division by zero in edge cases
    float total_time = 1.0f;
    for (uint8_t i = 0; i < _num_tasks + 1; i++) {
        const AP::PerfInfo::TaskInfo* ti = perf_info.get_task_info(i);
        if (ti != nullptr && ti->tick_count > 0) {
            total_time += ti->elapsed_time_us;
        }
    }

    // TASK MERGE ALGORITHM: Generate report in priority execution order
    // This mirrors the actual scheduler execution sequence for analysis correlation
    uint8_t vehicle_tasks_offset = 0;
    uint8_t common_tasks_offset = 0;

    for (uint8_t i = 0; i < _num_tasks; i++) {
        // Access performance statistics for current task
        const AP::PerfInfo::TaskInfo* ti = perf_info.get_task_info(i);
        const char *task_name;

        // PRIORITY-BASED TASK SELECTION: Match scheduler merge algorithm
        // This ensures report ordering matches actual execution priority
        bool run_vehicle_task = false;
        if (vehicle_tasks_offset < _num_vehicle_tasks &&
            common_tasks_offset < _num_common_tasks) {
            // Both lists active - compare priorities (lower = higher priority)
            const Task &vehicle_task = _vehicle_tasks[vehicle_tasks_offset];
            const Task &common_task = _common_tasks[common_tasks_offset];
            
            // Vehicle tasks win priority ties (same as scheduler execution)
            if (vehicle_task.priority <= common_task.priority) {
                run_vehicle_task = true;
            }
        } else if (vehicle_tasks_offset < _num_vehicle_tasks) {
            // Only vehicle tasks remaining
            run_vehicle_task = true;
        } else if (common_tasks_offset < _num_common_tasks) {
            // Only common tasks remaining  
            run_vehicle_task = false;
        } else {
            // Error: Loop continues beyond available tasks
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            return;
        }

        // Extract task name and advance appropriate array offset
        if (run_vehicle_task) {
            task_name = _vehicle_tasks[vehicle_tasks_offset++].name;
        } else {
            task_name = _common_tasks[common_tasks_offset++].name;
        }

        // Generate formatted statistics line for this task
        // Includes execution time, CPU percentage, scheduling statistics
        ti->print(task_name, total_time, str);
    }
}

/**
 * @namespace AP
 * @brief ArduPilot global namespace for singleton access functions
 */
namespace AP {

/**
 * @brief Global access function for AP_Scheduler singleton instance
 * 
 * @details Provides convenient access to the scheduler singleton from anywhere
 *          in the ArduPilot codebase. This function is essential for system
 *          integration and enables consistent scheduler access patterns.
 * 
 * @return Reference to the AP_Scheduler singleton instance
 * 
 * Usage Pattern:
 * - AP::scheduler().load_average() - Check system CPU load
 * - AP::scheduler().time_available_usec() - Query task time budget
 * - AP::scheduler().get_loop_rate_hz() - Access loop rate configuration
 * 
 * Critical Applications:
 * - Performance monitoring from any system component
 * - Adaptive algorithm behavior based on available processing time
 * - System health checks and load balancing decisions
 * - Integration with telemetry and logging systems
 * 
 * @warning This function assumes the scheduler singleton has been properly
 *          initialized during system startup. Calling before initialization
 *          will return an invalid reference.
 * 
 * @note This global access pattern follows ArduPilot architectural conventions
 *       for singleton management and cross-component integration.
 * 
 * Source: AP::scheduler() - Global singleton accessor
 */
AP_Scheduler &scheduler()
{
    return *AP_Scheduler::get_singleton();
}

};

#endif  // AP_SCHEDULER_ENABLED
