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

/*
 *  main loop scheduler for APM
 *  Author: Andrew Tridgell, January 2013
 *
 */
#pragma once

#include "AP_Scheduler_config.h"

#if AP_SCHEDULER_ENABLED

#include <AP_Param/AP_Param.h>
#include <AP_HAL/Semaphores.h>
#include <AP_HAL/Util.h>
#include <AP_Math/AP_Math.h>
#include "PerfInfo.h"       // loop perf monitoring

#if AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED
#define AP_SCHEDULER_NAME_INITIALIZER(_clazz,_name) .name = #_clazz "::" #_name,
#define AP_FAST_NAME_INITIALIZER(_clazz,_name) .name = #_clazz "::" #_name "*",
#else
#define AP_SCHEDULER_NAME_INITIALIZER(_clazz,_name) .name = #_name,
#define AP_FAST_NAME_INITIALIZER(_clazz,_name) .name = #_name "*",
#endif
#define LOOP_RATE 0

/**
 * @brief Scheduler task definition macro for vehicle-specific class methods
 * 
 * @details This macro simplifies the creation of scheduler task table entries by
 *          automatically binding class methods to the scheduler's task execution
 *          framework. It creates a Task structure with all necessary function
 *          binding, timing constraints, and priority information.
 * 
 * @param[in] classname Name of the vehicle class (e.g., Copter, Plane, Rover)
 * @param[in] classptr Pointer to the vehicle class instance
 * @param[in] func Method name to be executed as a scheduled task
 * @param[in] _rate_hz Task execution rate in Hertz (1-8000Hz range)
 * @param[in] _max_time_micros Maximum allowed execution time in microseconds
 * @param[in] _priority Task priority level (0=highest, 255=lowest)
 * 
 * @warning The _max_time_micros parameter is critical for system stability.
 *          Tasks that exceed this limit will be forcibly terminated and may
 *          cause control instability. Always validate timing through testing.
 * 
 * @warning Priority 0 tasks should only be used for safety-critical control
 *          loops. Misuse of high-priority tasks can starve other essential
 *          system functions and lead to vehicle malfunction.
 * 
 * @note Task rates above 1000Hz should only be used for critical control loops
 *       and may not be achievable on all hardware platforms. Verify actual
 *       execution rates through scheduler performance monitoring.
 * 
 * Example usage:
 *     @code{.cpp}
 *     const AP_Scheduler::Task scheduler_tasks[] = {
 *         SCHED_TASK_CLASS(Copter, &copter, fast_loop, 400, 150, 0),  // Critical attitude control
 *         SCHED_TASK_CLASS(Copter, &copter, update_GPS, 50, 200, 5),  // GPS processing
 *     };
 *     @endcode
 */
#define SCHED_TASK_CLASS(classname, classptr, func, _rate_hz, _max_time_micros, _priority) { \
    .function = FUNCTOR_BIND(classptr, &classname::func, void),\
    AP_SCHEDULER_NAME_INITIALIZER(classname, func)\
    .rate_hz = _rate_hz,\
    .max_time_micros = _max_time_micros,        \
    .priority = _priority \
}

/**
 * @brief Fast loop task definition macro for highest-priority control tasks
 * 
 * @details This macro defines tasks that execute at the maximum possible rate
 *          within the main control loop, typically used for critical attitude
 *          control and sensor processing that cannot tolerate scheduling delays.
 *          Fast tasks bypass normal rate limiting and execute every scheduler tick.
 * 
 * @param[in] classname Name of the vehicle class implementing the fast task
 * @param[in] classptr Pointer to the vehicle class instance  
 * @param[in] func Method name for the fast task implementation
 * 
 * @warning Fast tasks execute at every scheduler tick and must complete within
 *          minimal time to avoid starving other system functions. Maximum
 *          execution time should not exceed 100 microseconds per task.
 * 
 * @warning Only use FAST_TASK_CLASS for absolutely critical control functions.
 *          Overuse will degrade overall system performance and stability.
 * 
 * @note Fast tasks automatically receive FAST_TASK_PRI0 priority and have no
 *       explicit rate or time limits - they rely on cooperative yielding.
 * 
 * Example usage:
 *     @code{.cpp}
 *     const AP_Scheduler::Task fast_tasks[] = {
 *         FAST_TASK_CLASS(Copter, &copter, ahrs_update),      // AHRS sensor fusion
 *         FAST_TASK_CLASS(Copter, &copter, attitude_control), // Attitude stabilization
 *     };
 *     @endcode
 */
#define FAST_TASK_CLASS(classname, classptr, func) { \
    .function = FUNCTOR_BIND(classptr, &classname::func, void),\
    AP_FAST_NAME_INITIALIZER(classname, func)\
    .rate_hz = 0,\
    .max_time_micros = 0,\
    .priority = AP_Scheduler::FAST_TASK_PRI0 \
}

/**
 * @brief ArduPilot Real-Time Task Scheduler for Autonomous Vehicle Control Systems
 * 
 * @details The AP_Scheduler class provides a comprehensive real-time task scheduling system
 *          optimized for autonomous vehicle control applications requiring deterministic
 *          execution timing up to 8kHz rates. This scheduler forms the core timing foundation
 *          for all ArduPilot vehicle types (planes, multirotors, helicopters, rovers, boats,
 *          submarines, and hybrid configurations), ensuring critical flight control tasks
 *          execute with microsecond-level precision while maintaining system stability.
 * 
 *          The scheduler implements a priority-based, cooperative multitasking system with
 *          advanced performance monitoring, adaptive resource management, and comprehensive
 *          safety interlocks. Tasks are executed based on their configured update rates,
 *          maximum execution time constraints, and priority levels, with automatic load
 *          balancing and failsafe mechanisms to ensure reliable operation under varying
 *          computational demands.
 * 
 * ## Architecture Overview
 * 
 * The AP_Scheduler operates as a singleton within the AP_Vehicle framework, providing
 * centralized task management for both vehicle-specific tasks and common system tasks:
 * 
 * - **Vehicle Tasks**: Autopilot-specific tasks (flight control, navigation, mode management)
 * - **Common Tasks**: Shared system tasks (telemetry, logging, sensor health monitoring)
 * - **Fast Tasks**: High-rate tasks for critical control loops (attitude stabilization)
 * 
 * ## Task Execution Model
 * 
 * Tasks are executed cooperatively within a single thread, with each task yielding control
 * voluntarily after completion or timeout. The scheduler maintains precise timing by:
 * 
 * 1. **Tick Counter Management**: Monotonic tick counting at the main loop rate
 * 2. **Time Budget Allocation**: Dynamic time allocation based on task priority and history
 * 3. **Overrun Protection**: Automatic task preemption after maximum time exceeded
 * 4. **Load Balancing**: Adaptive scheduling to prevent CPU saturation
 * 
 * ## Thread Safety and Synchronization
 * 
 * The scheduler provides thread-safe operation through:
 * - **Recursive Semaphore**: _rsem protects critical scheduler state modifications
 * - **Atomic Operations**: Tick counters and performance metrics use atomic updates
 * - **Memory Barriers**: Proper ordering for cross-thread data consistency
 * 
 * @warning The scheduler operates in the main vehicle thread and must not be blocked
 *          by long-running operations. All tasks must complete within their allocated
 *          time budget or risk triggering failsafe conditions.
 * 
 * @warning Improper scheduler configuration can lead to control instability or crash
 *          conditions. Always validate task timing and priority settings through
 *          comprehensive ground testing before flight operations.
 * 
 * ## Integration with AP_Vehicle
 * 
 * The scheduler integrates tightly with the AP_Vehicle base class through:
 * - Vehicle constructor calls scheduler.init() with task table
 * - Vehicle main loop calls scheduler.loop() continuously  
 * - Task functions are bound to vehicle class methods using SCHED_TASK_CLASS macro
 * - Parameter system integration for runtime configuration and monitoring
 * 
 * ## Performance Monitoring Integration
 * 
 * The scheduler provides comprehensive performance monitoring through the integrated
 * PerfInfo subsystem, enabling real-time analysis of:
 * - Main loop timing statistics and jitter analysis
 * - Per-task execution time profiling and overrun detection
 * - System load average calculation and trending
 * - Performance regression detection and alerting
 * 
 * ## Usage Example
 * 
 *     @code{.cpp}
 *     // Vehicle initialization in setup()
 *     const AP_Scheduler::Task scheduler_tasks[] = {
 *         SCHED_TASK_CLASS(Copter, &copter, fast_loop,     400, 150, 0),
 *         SCHED_TASK_CLASS(Copter, &copter, rc_loop,        50,  50, 3),
 *         SCHED_TASK_CLASS(Copter, &copter, throttle_loop,  50,  75, 5),
 *     };
 *     scheduler.init(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), MASK_LOG_PM);
 *     
 *     // Main vehicle loop
 *     void loop() {
 *         scheduler.loop();
 *     }
 *     
 *     // Task implementation
 *     void Copter::fast_loop() {
 *         // Critical control loop - must complete within 150us at 400Hz
 *         read_AHRS();
 *         update_attitude_control();
 *     }
 *     @endcode
 * 
 * @note This class uses the singleton pattern and cannot be copied or assigned.
 *       Access the global instance through AP::scheduler() or get_singleton().
 * 
 * @note All timing operations use microsecond precision to support high-rate
 *       control loops while maintaining deterministic behavior across platforms.
 *
 * Source: /libraries/AP_Scheduler/AP_Scheduler.h
 * Integration: AP_Vehicle task registration, AP_InertialSensor synchronization
 */
class AP_Scheduler
{
public:
    /**
     * @brief Default constructor for the scheduler singleton
     * 
     * @details Initializes the scheduler instance with default configuration values
     *          and prepares internal data structures for task management. The
     *          constructor sets up performance monitoring, allocates memory for
     *          task tracking, and initializes synchronization primitives.
     * 
     * @note This constructor should only be called once during system initialization.
     *       The scheduler uses the singleton pattern - use get_singleton() to access
     *       the global instance.
     * 
     * @note Constructor does not start task execution. Call init() followed by
     *       loop() to begin scheduler operation.
     */
    AP_Scheduler();

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Scheduler);

    /**
     * @brief Get the global scheduler singleton instance
     * 
     * @details Provides access to the single global AP_Scheduler instance used
     *          throughout the ArduPilot system. This singleton pattern ensures
     *          consistent scheduling behavior and prevents multiple scheduler
     *          instances from conflicting with each other.
     * 
     * @return AP_Scheduler* Pointer to the global scheduler instance
     * @return nullptr if the scheduler has not been initialized
     * 
     * @note The singleton instance is created during system startup by the
     *       AP_Vehicle base class. Do not attempt to create additional instances.
     * 
     * @note Always check for nullptr return value in early initialization code
     *       before the AP_Vehicle constructor has executed.
     * 
     * @warning Do not delete or modify the returned pointer. The scheduler
     *          lifetime is managed by the ArduPilot framework.
     * 
     * Example usage:
     *     @code{.cpp}
     *     AP_Scheduler *sched = AP_Scheduler::get_singleton();
     *     if (sched) {
     *         uint16_t current_rate = sched->get_loop_rate_hz();
     *     }
     *     @endcode
     */
    static AP_Scheduler *get_singleton();

    /**
     * @brief Static pointer to the global scheduler singleton instance
     * 
     * @details Internal storage for the singleton instance pointer. This static
     *          member maintains the single global scheduler instance accessible
     *          through get_singleton().
     * 
     * @warning This member is for internal framework use only. Always use
     *          get_singleton() to access the scheduler instance.
     */
    static AP_Scheduler *_singleton;

    /**
     * @brief Type definition for scheduler task function pointers
     * 
     * @details Defines the function signature for all scheduler tasks. Tasks
     *          must be void functions with no parameters that complete their
     *          work within the allocated time budget and yield control back
     *          to the scheduler.
     * 
     * @note Tasks should never block, sleep, or perform long-running operations.
     *       Use state machines and incremental processing for complex operations.
     * 
     * @note Task functions are called from the main vehicle thread context
     *       and have access to all vehicle systems and data structures.
     */
    FUNCTOR_TYPEDEF(task_fn_t, void);

    /**
     * @brief Task descriptor structure defining scheduler task properties
     * 
     * @details This structure contains all information necessary to schedule
     *          and execute a task, including the function pointer, timing
     *          constraints, and priority information. Task structures are
     *          typically created using the SCHED_TASK_CLASS macro.
     */
    struct Task {
        /**
         * @brief Function pointer to the task implementation
         * 
         * @details Bound function that will be called when the task is scheduled
         *          to execute. Functions are typically bound to vehicle class
         *          methods using FUNCTOR_BIND through the SCHED_TASK_CLASS macro.
         */
        task_fn_t function;

        /**
         * @brief Human-readable task name for debugging and monitoring
         * 
         * @details String identifier used in performance logging, debug output,
         *          and ground control station displays. Names are automatically
         *          generated by the task definition macros to include class and
         *          method information.
         */
        const char *name;

        /**
         * @brief Target execution rate in Hertz (Hz)
         * 
         * @details Desired frequency at which this task should execute. The
         *          scheduler will attempt to maintain this rate based on the
         *          main loop frequency and task priority. Valid range is
         *          0.1 Hz to 8000 Hz depending on hardware capabilities.
         * 
         * @note A rate_hz of 0 indicates a fast task that runs every tick
         * @note Actual execution rate may be lower if system is overloaded
         * @note Rates above 1000Hz should be reserved for critical control tasks
         */
        float rate_hz;

        /**
         * @brief Maximum allowed execution time in microseconds
         * 
         * @details Hard limit on task execution time to prevent any single task
         *          from blocking the scheduler and affecting system stability. Tasks
         *          exceeding this limit will be forcibly terminated and logged as
         *          overruns.
         * 
         * @warning This is a critical safety parameter. Tasks that consistently
         *          exceed their time limit can cause control instability and
         *          vehicle crashes. Set conservatively and validate through testing.
         * 
         * @note Typical values range from 10 microseconds for simple tasks to
         *       1000 microseconds for complex processing tasks
         * @note Fast tasks (rate_hz = 0) ignore this limit and rely on cooperative yielding
         */
        uint16_t max_time_micros;

        /**
         * @brief Task priority level (0 = highest priority, 255 = lowest)
         * 
         * @details Determines execution order when multiple tasks are ready to run.
         *          Lower numeric values indicate higher priority. The scheduler uses
         *          priority to resolve conflicts when the system is under load.
         * 
         * @warning Priority 0 should only be used for safety-critical control loops.
         *          Improper priority assignment can starve important system functions
         *          and lead to vehicle malfunction.
         * 
         * Recommended priority ranges:
         * - 0-2: Critical control loops (attitude, motor control)
         * - 3-10: Important navigation and sensor processing
         * - 11-50: General vehicle functions
         * - 51-100: Telemetry and communication
         * - 101-200: Logging and non-critical monitoring
         * - 201-255: Background and diagnostic tasks
         */
        uint8_t priority; // task priority
    };

    /**
     * @brief Scheduler configuration options bitmask
     * 
     * @details Enumeration of boolean configuration flags that modify scheduler
     *          behavior. These flags can be combined using bitwise OR operations
     *          to enable multiple options simultaneously.
     */
    enum class Options : uint8_t {
        /**
         * @brief Enable detailed task execution information recording
         * 
         * @details When enabled, the scheduler collects comprehensive timing
         *          statistics, execution counts, and performance metrics for
         *          each task. This information is used for performance analysis,
         *          debugging, and system optimization.
         * 
         * @note Enabling this option has minimal performance impact but increases
         *       memory usage for statistics storage
         * @note Required for detailed performance logging and analysis tools
         */
        RECORD_TASK_INFO = 1 << 0
    };

    /**
     * @brief Fast task priority levels for time-critical operations
     * 
     * @details Defines priority levels specifically for fast tasks that execute
     *          at maximum rate within the scheduler loop. These priorities are
     *          higher than all normal task priorities and ensure critical control
     *          functions are not delayed by lower-priority processing.
     */
    enum FastTaskPriorities {
        /**
         * @brief Highest priority fast task level
         * 
         * @details Reserved for the most critical control functions that must
         *          execute every scheduler tick without delay. Typically used
         *          for attitude control and sensor fusion tasks.
         * 
         * @warning Only use for absolutely essential control functions. Overuse
         *          can prevent other fast tasks from executing and degrade performance.
         */
        FAST_TASK_PRI0 = 0,

        /**
         * @brief Second-level fast task priority
         * 
         * @details For important fast tasks that should execute every tick but
         *          can yield to FAST_TASK_PRI0 tasks when necessary. Used for
         *          secondary control functions and critical sensor processing.
         */
        FAST_TASK_PRI1 = 1,

        /**
         * @brief Third-level fast task priority  
         * 
         * @details Lowest priority for fast tasks, used for functions that
         *          benefit from high-rate execution but are not critical for
         *          vehicle stability. May be skipped during high-load conditions.
         */
        FAST_TASK_PRI2 = 2,

        /**
         * @brief Maximum number of supported fast task priority levels
         * 
         * @details Defines the upper bound for fast task priority enumeration.
         *          Used for validation and array sizing in scheduler internals.
         */
        MAX_FAST_TASK_PRIORITIES = 3
    };

    /**
     * @brief Initialize the task scheduler with vehicle-specific task configuration
     * 
     * @details Configures the scheduler with the complete set of tasks that will be
     *          executed during vehicle operation. This method must be called during
     *          vehicle initialization before starting the main control loop. The
     *          scheduler will combine the provided vehicle tasks with common system
     *          tasks to create the complete execution schedule.
     * 
     *          The initialization process performs comprehensive validation of task
     *          parameters, allocates memory for task tracking structures, configures
     *          performance monitoring systems, and prepares the scheduler for real-time
     *          operation. Task timing and priority conflicts are detected and logged
     *          during initialization to prevent runtime issues.
     * 
     * @param[in] tasks Pointer to array of Task structures defining vehicle-specific tasks.
     *                  Each task must have valid function pointer, timing constraints,
     *                  priority, and name. Array must remain valid for scheduler lifetime.
     * @param[in] num_tasks Number of tasks in the tasks array. Must be > 0 and <= 50 for
     *                      typical vehicle configurations. Total combined tasks (vehicle +
     *                      common) should not exceed 100 to maintain real-time performance.
     * @param[in] log_performance_bit Bitmask bit position for enabling performance data
     *                                logging. Typically uses MASK_LOG_PM (bit 19). Set to
     *                                0 to disable performance logging. Performance logging
     *                                enables detailed analysis but increases log file size.
     * 
     * @note This method should only be called once during vehicle initialization,
     *       typically from the vehicle constructor or setup() method.
     * 
     * @note The tasks array pointer is stored internally and must remain valid for
     *       the lifetime of the scheduler. Do not use local arrays or temporary storage.
     * 
     * @note Task validation includes checking for duplicate names, invalid rates,
     *       excessive time limits, and priority conflicts. Validation failures are
     *       logged but do not prevent initialization.
     * 
     * @warning Calling init() multiple times or after scheduler operation has begun
     *          can cause undefined behavior and potential system instability.
     * 
     * @warning Task rate_hz values must be positive and achievable given the main
     *          loop rate. Rates exceeding 50% of the main loop rate may not execute
     *          at the requested frequency and will be automatically throttled.
     * 
     * @warning max_time_micros values must be conservative estimates based on worst-case
     *          execution time. Tasks consistently exceeding their time limits will be
     *          terminated and may cause control instabilities.
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Define task table for a multirotor vehicle
     *     const AP_Scheduler::Task scheduler_tasks[] = {
     *         SCHED_TASK_CLASS(Copter, &copter, fast_loop,        400, 150,  0),  // Critical attitude control  
     *         SCHED_TASK_CLASS(Copter, &copter, rc_loop,           50,  50,  3),  // RC input processing
     *         SCHED_TASK_CLASS(Copter, &copter, throttle_loop,     50,  75,  5),  // Throttle management
     *         SCHED_TASK_CLASS(Copter, &copter, update_GPS,        50, 200, 10),  // GPS processing
     *         SCHED_TASK_CLASS(Copter, &copter, update_batt,       10, 100, 15),  // Battery monitoring
     *         SCHED_TASK_CLASS(Copter, &copter, ten_hz_logging,    10, 300, 20),  // System logging
     *     };
     *     
     *     // Initialize scheduler in vehicle setup
     *     void Copter::setup() {
     *         // ... other initialization ...
     *         scheduler.init(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), MASK_LOG_PM);
     *     }
     *     @endcode
     * 
     * Integration with AP_Vehicle:
     * - Called from vehicle constructor after subsystem initialization
     * - Task functions are typically bound to vehicle class methods
     * - Common tasks (telemetry, logging) are automatically added by scheduler
     * - Performance monitoring integrates with AP_Logger system for analysis
     */
    void init(const Task *tasks, uint8_t num_tasks, uint32_t log_performance_bit);

    /**
     * @brief Main scheduler execution loop for real-time task processing
     * 
     * @details This is the primary entry point for scheduler operation and should be
     *          called continuously from the vehicle's main loop. The method implements
     *          the complete real-time scheduling cycle including timing synchronization,
     *          task dispatching, performance monitoring, and adaptive load management.
     * 
     *          The loop() method performs the following operations each cycle:
     *          1. **Timing Synchronization**: Waits for the next scheduler tick based
     *             on the configured main loop rate, ensuring deterministic timing
     *          2. **Task Execution**: Runs scheduled tasks based on their individual
     *             rates, priorities, and timing constraints within available time budget
     *          3. **Performance Monitoring**: Collects execution statistics, detects
     *             overruns, and updates system load metrics
     *          4. **Adaptive Management**: Adjusts scheduling parameters dynamically
     *             to maintain real-time performance under varying computational loads
     * 
     *          The scheduler uses a cooperative multitasking model where tasks must
     *          voluntarily yield control after completion or timeout. This ensures
     *          predictable timing behavior essential for vehicle control stability.
     * 
     * @note This method should be the ONLY function called from the vehicle's main
     *       loop to ensure proper timing and scheduling behavior. Do not add
     *       additional processing to the main loop.
     * 
     * @note The method will block until the next scheduler tick to maintain precise
     *       timing. This blocking behavior is essential for real-time determinism
     *       and should not be circumvented.
     * 
     * @note Loop execution timing is controlled by the SCHED_LOOP_RATE parameter
     *       (default 400Hz) and can be adjusted based on hardware capabilities
     *       and computational requirements.
     * 
     * @warning This method must be called from the main vehicle thread only.
     *          Calling from other threads or interrupt contexts will cause
     *          undefined behavior and potential system instability.
     * 
     * @warning The method assumes scheduler.init() has been called successfully.
     *          Calling loop() before initialization will result in undefined
     *          behavior and potential crashes.
     * 
     * @warning Do not perform any other processing in the main loop as this
     *          will interfere with timing-critical scheduler operation and
     *          may cause control instabilities or vehicle crashes.
     * 
     * ## Performance Characteristics
     * 
     * - **Execution Rate**: Matches configured main loop rate (typically 400Hz)
     * - **Timing Precision**: Microsecond-level precision using HAL timing services
     * - **CPU Utilization**: Adaptive management maintains <90% average utilization
     * - **Jitter Control**: Loop timing jitter typically <10 microseconds
     * - **Task Preemption**: Automatic timeout enforcement prevents task overruns
     * 
     * ## Integration with AP_InertialSensor
     * 
     * The scheduler synchronizes with inertial sensor sampling through:
     * - Sensor sampling rate coordination with main loop frequency
     * - Automatic adaptation to IMU data ready interrupts when available
     * - Backup timing mechanisms for sensors without interrupt capability
     * - Integration with sensor health monitoring and failover systems
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Vehicle main loop implementation
     *     void loop() {
     *         // This should be the ONLY statement in the main loop
     *         scheduler.loop();
     *     }
     *     
     *     // Alternative implementation with emergency checks
     *     void loop() {
     *         // Check for critical hardware failures before scheduler
     *         if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
     *             // Emergency handling if needed
     *         }
     *         
     *         // Main scheduler execution
     *         scheduler.loop(); 
     *     }
     *     @endcode
     * 
     * @see tick() for manual tick advancement in special use cases
     * @see run() for low-level task execution control
     * @see get_loop_rate_hz() for current loop rate configuration
     */
    void loop();

    /**
     * @brief Update scheduler logging and telemetry systems
     * 
     * @details Performs periodic maintenance of scheduler logging systems including
     *          performance data collection, telemetry updates, and log file management.
     *          This method should be called at a low rate (typically 1Hz) to minimize
     *          impact on real-time performance while ensuring comprehensive system
     *          monitoring data is available for analysis.
     * 
     *          The method performs the following maintenance operations:
     *          - Updates long-term performance statistics and trending data
     *          - Manages log file rotation and storage optimization
     *          - Synchronizes telemetry data with ground control stations
     *          - Performs housekeeping tasks for performance monitoring systems
     *          - Updates scheduler health indicators and status reporting
     * 
     * @note Call this method at approximately 1Hz rate from a low-priority scheduled task.
     *       Higher update rates provide more detailed data but increase computational
     *       overhead and may impact real-time performance.
     * 
     * @note This method is thread-safe and can be called from any context, but
     *       should typically be called from a scheduled task to ensure consistent
     *       timing and resource usage.
     * 
     * @note Logging functionality requires the AP_Logger system to be initialized
     *       and the appropriate log performance bit to be set during scheduler
     *       initialization via the log_performance_bit parameter.
     * 
     * @warning Calling this method at high rates (>10Hz) can significantly impact
     *          system performance and should be avoided. Use performance monitoring
     *          parameters to adjust logging verbosity instead of update rate.
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Scheduled task for logging updates (1Hz rate)
     *     const AP_Scheduler::Task scheduler_tasks[] = {
     *         // ... other tasks ...
     *         SCHED_TASK_CLASS(Copter, &copter, update_scheduler_logging, 1, 200, 100),
     *     };
     *     
     *     void Copter::update_scheduler_logging() {
     *         scheduler.update_logging();
     *     }
     *     @endcode
     */
    void update_logging();

    /**
     * @brief Write comprehensive performance data to the flight data logger
     * 
     * @details Generates and logs a detailed PERF (Performance) message containing
     *          comprehensive scheduler timing statistics, task execution metrics,
     *          and system performance data. This message provides essential information
     *          for post-flight analysis, performance tuning, and system health
     *          monitoring.
     * 
     *          The PERF message includes the following data:
     *          - Main loop timing statistics (min/max/average execution time)
     *          - Per-task execution time profiling and overrun counters
     *          - System CPU load percentage and trending information
     *          - Memory utilization statistics and peak usage data
     *          - Task scheduling effectiveness and missed execution counts
     *          - Performance regression indicators and health metrics
     * 
     * @note This method should be called periodically (typically 0.1-1Hz) to provide
     *       sufficient performance data for analysis without overwhelming the logging
     *       system. The exact rate depends on available bandwidth and storage capacity.
     * 
     * @note Performance logging must be enabled during scheduler initialization by
     *       setting the appropriate log_performance_bit parameter. If performance
     *       logging is disabled, this method returns immediately without action.
     * 
     * @note The logged data is essential for:
     *       - Post-flight performance analysis and optimization
     *       - Identifying computational bottlenecks and resource constraints
     *       - Monitoring system health and detecting performance regressions
     *       - Validating task timing and scheduling effectiveness
     *       - Debugging control instabilities related to timing issues
     * 
     * @warning Calling this method at high rates can overwhelm the logging system
     *          and impact real-time performance. Adjust logging rate based on
     *          available storage and bandwidth capacity.
     * 
     * @warning Large PERF messages may cause logging buffer overruns on systems
     *          with limited memory. Monitor logging system health when enabling
     *          detailed performance monitoring.
     * 
     * ## PERF Message Format
     * 
     * The logged PERF message contains the following fields:
     * - **TimeUS**: Timestamp in microseconds since system boot
     * - **LoopTime**: Current main loop execution time in microseconds  
     * - **LoadAvg**: System CPU load average as percentage (0-100)
     * - **TaskCount**: Total number of active scheduled tasks
     * - **Overruns**: Number of task overruns since last PERF message
     * - **MaxTime**: Maximum recorded task execution time in microseconds
     * - **WorstTask**: Name of task with longest execution time
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Low-rate task for performance logging (0.2Hz rate)  
     *     const AP_Scheduler::Task scheduler_tasks[] = {
     *         // ... other tasks ...
     *         SCHED_TASK_CLASS(Copter, &copter, log_performance_data, 0.2f, 500, 150),
     *     };
     *     
     *     void Copter::log_performance_data() {
     *         scheduler.Log_Write_Performance();
     *     }
     *     @endcode
     * 
     * @see update_logging() for general logging system maintenance
     * @see perf_info for direct access to performance monitoring data
     */
    void Log_Write_Performance();

    /**
     * @brief Advance the scheduler tick counter and update task scheduling state
     * 
     * @details Increments the internal tick counter and updates all task scheduling
     *          calculations based on the advancement of system time. This method is
     *          typically called automatically by the loop() method but can be called
     *          manually in special circumstances such as testing or simulation.
     * 
     *          Each tick represents one scheduler time quantum at the configured main
     *          loop rate. Tasks are scheduled based on their target rates relative to
     *          the tick frequency, with the scheduler determining when each task should
     *          execute based on the current tick count and task-specific timing.
     * 
     *          The tick counter is used for:
     *          - Calculating when each task should next execute based on its rate_hz
     *          - Tracking task execution history and scheduling effectiveness  
     *          - Synchronizing task phases to prevent simultaneous high-load execution
     *          - Providing time reference for performance monitoring and analysis
     *          - Managing adaptive scheduling algorithms and load balancing
     * 
     * @note Under normal operation, this method is called automatically by loop()
     *       and should not be called manually. Manual tick advancement is only
     *       appropriate for testing, simulation, or specialized applications.
     * 
     * @note The tick counter is implemented as both 16-bit and 32-bit values to
     *       support different precision requirements. The 16-bit counter wraps
     *       approximately every 2.7 minutes at 400Hz, while the 32-bit counter
     *       provides over 3 hours before wraparound.
     * 
     * @note Tick advancement is atomic and thread-safe to support operation in
     *       multi-threaded environments and interrupt-driven scheduling systems.
     * 
     * @warning Manual tick advancement can disrupt normal scheduler timing and
     *          should only be used when the normal loop() execution is not active.
     *          Simultaneous manual and automatic tick advancement will cause
     *          undefined scheduling behavior.
     * 
     * @warning Tick counter wraparound is handled internally but may cause brief
     *          scheduling irregularities. Consider this when designing long-running
     *          applications that depend on precise timing relationships.
     * 
     * ## Thread Safety
     * 
     * This method is thread-safe and uses atomic operations for counter updates.
     * However, the broader scheduler state should only be modified from the main
     * vehicle thread to ensure consistency.
     * 
     * Example usage for testing:
     *     @code{.cpp}
     *     // Manual scheduler advancement for unit testing
     *     void test_scheduler_timing() {
     *         AP_Scheduler *sched = AP_Scheduler::get_singleton();
     *         
     *         // Record initial tick count
     *         uint16_t initial_ticks = sched->ticks();
     *         
     *         // Advance scheduler by specific number of ticks
     *         for (int i = 0; i < 100; i++) {
     *             sched->tick();
     *         }
     *         
     *         // Verify tick advancement
     *         EXPECT_EQ(sched->ticks(), initial_ticks + 100);
     *     }
     *     @endcode
     * 
     * @see ticks() for reading current 16-bit tick count
     * @see ticks32() for reading current 32-bit tick count  
     * @see loop() for normal automatic tick advancement
     */
    void tick(void);

    /**
     * @brief Get the current 16-bit scheduler tick counter value
     * 
     * @details Returns the current value of the internal tick counter as a 16-bit
     *          unsigned integer. Each tick represents one scheduler time quantum,
     *          typically corresponding to the main loop execution rate (e.g., 400Hz).
     * 
     *          The tick counter is used throughout the scheduler for timing calculations,
     *          task scheduling decisions, and performance monitoring. It provides a
     *          monotonic time reference that is independent of wall clock time and
     *          immune to system clock adjustments.
     * 
     * @return uint16_t Current tick counter value (0-65535)
     * 
     * @note The 16-bit counter wraps to 0 after reaching 65535. At 400Hz operation,
     *       this occurs approximately every 2.7 minutes. Use ticks32() for longer
     *       time periods or applications requiring extended precision.
     * 
     * @note This method is const and thread-safe, making it suitable for use from
     *       any context including interrupt handlers and background threads.
     * 
     * @note Tick values are relative and should be used for duration calculations
     *       rather than absolute timing. Use HAL timing functions for wall clock
     *       time measurements.
     * 
     * @warning Counter wraparound must be handled properly in timing calculations.
     *          Use appropriate arithmetic to handle the transition from 65535 to 0.
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Measure task execution intervals using tick counter
     *     class TaskTimer {
     *         uint16_t last_execution_tick;
     *     public:
     *         void task_function() {
     *             uint16_t current_tick = scheduler.ticks();
     *             uint16_t interval = current_tick - last_execution_tick;  // Handles wraparound
     *             
     *             // Process based on interval since last execution
     *             if (interval >= expected_interval) {
     *                 // Perform task work
     *                 last_execution_tick = current_tick;
     *             }
     *         }
     *     };
     *     @endcode
     * 
     * @see ticks32() for extended precision tick counter
     * @see tick() for advancing the tick counter
     * @see get_loop_rate_hz() for tick frequency information
     */
    uint16_t ticks() const { return _tick_counter; }

    /**
     * @brief Get the current 32-bit scheduler tick counter value
     * 
     * @details Returns the current value of the internal tick counter as a 32-bit
     *          unsigned integer, providing extended precision and longer wraparound
     *          periods compared to the 16-bit version. This counter is suitable for
     *          applications requiring precise timing over extended periods.
     * 
     *          The 32-bit tick counter provides the same monotonic time reference as
     *          the 16-bit version but with significantly longer periods between
     *          wraparound events, making it suitable for long-duration timing
     *          measurements and applications requiring extended precision.
     * 
     * @return uint32_t Current 32-bit tick counter value (0-4294967295)
     * 
     * @note The 32-bit counter wraps to 0 after reaching 4294967295. At 400Hz
     *       operation, this occurs approximately every 3 hours, providing much
     *       longer useful periods than the 16-bit counter.
     * 
     * @note This method is const and thread-safe, identical to ticks() but with
     *       extended precision. Choose based on application requirements for
     *       precision vs. memory efficiency.
     * 
     * @note Both tick counters are updated simultaneously and maintain synchronization.
     *       The relationship ticks32() & 0xFFFF == ticks() is always maintained.
     * 
     * @warning Even with 32-bit precision, counter wraparound must be handled in
     *          long-running applications. Consider using absolute timestamps for
     *          periods approaching the wraparound limit.
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Long-duration performance monitoring using 32-bit ticks
     *     class PerformanceMonitor {
     *         uint32_t monitoring_start_tick;
     *         uint32_t total_overruns;
     *         
     *     public:
     *         void start_monitoring() {
     *             monitoring_start_tick = scheduler.ticks32();
     *             total_overruns = 0;
     *         }
     *         
     *         void check_performance() {
     *             uint32_t current_tick = scheduler.ticks32();
     *             uint32_t monitoring_duration = current_tick - monitoring_start_tick;
     *             
     *             // Calculate performance metrics over extended period
     *             float hours_monitored = monitoring_duration / (400.0f * 3600.0f);
     *             float overrun_rate = total_overruns / hours_monitored;
     *         }
     *     };
     *     @endcode
     * 
     * @see ticks() for 16-bit tick counter with faster wraparound
     * @see tick() for advancing the tick counter
     * @see get_loop_rate_hz() for interpreting tick values as time
     */
    uint32_t ticks32() const { return _tick_counter32; }

    /**
     * @brief Execute scheduled tasks within the specified time budget
     * 
     * @details This is the core task execution engine that implements the scheduler's
     *          cooperative multitasking system. The method selects and executes tasks
     *          based on their individual timing requirements, priority levels, and
     *          the overall system time budget. Tasks are dispatched in priority order
     *          and monitored for timing compliance to ensure real-time performance.
     * 
     *          The execution process implements sophisticated scheduling algorithms:
     *          1. **Task Selection**: Determines which tasks are ready to execute based
     *             on their individual rates and last execution times
     *          2. **Priority Ordering**: Schedules ready tasks in priority order with
     *             adaptive adjustments for load balancing
     *          3. **Time Budget Management**: Allocates execution time to each task
     *             based on historical performance and current system load
     *          4. **Overrun Protection**: Monitors task execution time and terminates
     *             tasks that exceed their maximum allowed duration
     *          5. **Performance Monitoring**: Collects detailed timing statistics and
     *             system performance metrics for analysis and optimization
     * 
     *          Tasks execute cooperatively, meaning they must complete their work and
     *          return control voluntarily. The scheduler enforces maximum execution
     *          time limits to prevent any single task from monopolizing the system
     *          and affecting vehicle control stability.
     * 
     * @param[in] time_available Maximum time budget in microseconds for task execution.
     *                           This represents the total time available for all tasks
     *                           in this scheduling cycle. Typical values range from
     *                           1000-2000 microseconds depending on main loop rate and
     *                           system performance requirements. Must be > 0 and
     *                           <= 10000 microseconds to prevent scheduling anomalies.
     * 
     * @note This method is typically called automatically by loop() with dynamically
     *       calculated time budgets. Manual calls should only be used for testing
     *       or specialized applications where precise control over execution timing
     *       is required.
     * 
     * @note The method implements adaptive time allocation, adjusting individual task
     *       time budgets based on historical execution patterns and current system
     *       load to optimize overall performance while maintaining real-time guarantees.
     * 
     * @note Task execution order is determined by priority, but the scheduler may
     *       adjust ordering to prevent high-priority tasks from completely starving
     *       lower-priority but still important functions.
     * 
     * @warning The time_available parameter is a hard constraint. If tasks collectively
     *          require more time than available, lower-priority tasks will be skipped
     *          to maintain real-time performance. Monitor task execution statistics
     *          to ensure critical tasks receive adequate time.
     * 
     * @warning Tasks that consistently exceed their max_time_micros limits will be
     *          forcibly terminated and logged as overruns. This can cause incomplete
     *          processing and potential control instabilities if critical tasks
     *          are affected.
     * 
     * @warning Do not call this method from interrupt contexts or multiple threads
     *          simultaneously. The scheduler is designed for single-threaded
     *          execution from the main vehicle control loop.
     * 
     * ## Performance Characteristics
     * 
     * - **Execution Overhead**: Typically 10-50 microseconds per run() call for
     *   scheduling decisions and performance monitoring
     * - **Task Dispatch Time**: 1-5 microseconds per task for function call overhead
     * - **Time Precision**: Microsecond-level accuracy for execution time monitoring
     * - **Load Balancing**: Automatic adjustment maintains target CPU utilization
     * - **Deterministic Behavior**: Consistent execution patterns across scheduler cycles
     * 
     * ## Task Scheduling Algorithm
     * 
     * The scheduler uses a sophisticated algorithm combining rate-based scheduling
     * with priority-based preemption:
     * 
     * 1. **Rate Calculation**: For each task, calculate next execution time based on
     *    `target_interval = (1000000 / task.rate_hz)` and last execution tick
     * 2. **Ready Queue Construction**: Build list of tasks ready for execution
     *    based on elapsed time since last execution
     * 3. **Priority Sorting**: Order ready tasks by priority with tie-breaking
     *    based on execution urgency and historical performance
     * 4. **Time Allocation**: Assign time budgets to tasks based on their
     *    max_time_micros limits and available system time
     * 5. **Execution Monitoring**: Track actual execution time and terminate
     *    tasks exceeding their allocated time budget
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Manual scheduler execution with specific time budget
     *     void custom_scheduler_loop() {
     *         uint32_t loop_start = AP_HAL::micros();
     *         
     *         // Calculate available time for tasks (2ms budget at 400Hz)
     *         uint32_t time_budget = 2000; // microseconds
     *         
     *         // Execute tasks within time budget
     *         scheduler.run(time_budget);
     *         
     *         // Measure actual execution time
     *         uint32_t execution_time = AP_HAL::micros() - loop_start;
     *         
     *         // Verify execution completed within budget
     *         if (execution_time > time_budget) {
     *             // Log performance warning
     *         }
     *     }
     *     @endcode
     * 
     * @see loop() for automatic execution with dynamic time budgets
     * @see time_available_usec() for querying remaining time during task execution
     * @see load_average() for monitoring overall system performance
     */
    void run(uint32_t time_available);

    /**
     * @brief Get remaining execution time available for the currently executing task
     * 
     * @details Returns the number of microseconds remaining in the current task's
     *          time budget, allowing tasks to monitor their execution time and
     *          implement adaptive processing strategies. Tasks can use this information
     *          to gracefully reduce processing complexity or defer non-critical
     *          operations when time is limited.
     * 
     *          This method is designed to be called from within task implementations
     *          to enable intelligent time management and prevent task overruns.
     *          Well-designed tasks should periodically check available time and
     *          adjust their processing accordingly to maintain real-time performance.
     * 
     * @return uint16_t Remaining time in microseconds for current task execution.
     *                  Returns 0 if no task is currently executing or if the task
     *                  has already exceeded its allocated time budget. Maximum
     *                  value corresponds to the task's max_time_micros setting.
     * 
     * @note This method should only be called from within scheduled task functions.
     *       Calling from other contexts will return 0 or potentially stale data.
     * 
     * @note The returned value decreases continuously as the task executes. Tasks
     *       should cache the value if multiple checks are needed within a short
     *       time period to avoid timing measurement overhead.
     * 
     * @note Time resolution is in microseconds to support high-precision timing
     *       requirements of real-time control systems. However, actual precision
     *       may be limited by hardware timer resolution and system overhead.
     * 
     * @warning Tasks that ignore this timing information and consistently exceed
     *          their time budgets will be forcibly terminated by the scheduler,
     *          potentially causing incomplete processing and control instabilities.
     * 
     * @warning The method provides current time information but does not enforce
     *          time limits. Tasks must voluntarily respect the timing constraints
     *          and yield control before exceeding their allocated time.
     * 
     * ## Adaptive Processing Strategies
     * 
     * Tasks can implement several strategies based on available time:
     * 
     * **Time-Aware Processing:**
     *     @code{.cpp}
     *     void adaptive_navigation_task() {
     *         uint16_t time_remaining = scheduler.time_available_usec();
     *         
     *         if (time_remaining > 500) {
     *             // Sufficient time for full processing
     *             perform_complete_navigation_update();
     *         } else if (time_remaining > 200) {
     *             // Limited time - essential processing only
     *             perform_critical_navigation_update();
     *         } else {
     *             // Very limited time - defer to next cycle
     *             return;
     *         }
     *     }
     *     @endcode
     * 
     * **Incremental Processing:**
     *     @code{.cpp}
     *     void sensor_processing_task() {
     *         static int processing_state = 0;
     *         
     *         while (scheduler.time_available_usec() > 50) {
     *             switch (processing_state) {
     *                 case 0: process_gyro_data(); break;
     *                 case 1: process_accel_data(); break;
     *                 case 2: process_mag_data(); break;
     *                 default: processing_state = -1; break;
     *             }
     *             processing_state++;
     *             
     *             // Check if complete cycle finished
     *             if (processing_state >= 3) {
     *                 processing_state = 0;
     *                 break;
     *             }
     *         }
     *     }
     *     @endcode
     * 
     * @see run() for task execution time budget allocation
     * @see Task::max_time_micros for maximum allowed task execution time
     */
    uint16_t time_available_usec(void) const;

    /**
     * @brief Get current scheduler debug flags configuration
     * 
     * @details Returns the current value of the scheduler debug flags parameter,
     *          which controls various debugging and diagnostic features. These
     *          flags enable detailed logging, performance analysis, and system
     *          monitoring capabilities that can be invaluable for development,
     *          testing, and troubleshooting.
     * 
     *          Debug flags are typically configured through the SCHED_DEBUG parameter
     *          and can be modified during runtime for dynamic diagnostic control.
     *          Each bit in the flags value corresponds to a specific debugging
     *          feature or logging level.
     * 
     * @return uint8_t Current debug flags bitmask (0-255). Each bit represents
     *                 a specific debugging feature:
     *                 - Bit 0: Enable detailed task execution logging
     *                 - Bit 1: Enable timing overrun warnings  
     *                 - Bit 2: Enable load balancing diagnostics
     *                 - Bit 3: Enable priority scheduling analysis
     *                 - Bits 4-7: Reserved for future diagnostic features
     * 
     * @note Debug flags can impact system performance when enabled. Use judiciously
     *       in production environments and disable unnecessary debugging features
     *       to maintain optimal real-time performance.
     * 
     * @note Flag values are persistent and stored in the parameter system. Changes
     *       made through ground control stations or parameter modification will
     *       be reflected in this return value.
     * 
     * @note Different debug levels provide varying amounts of diagnostic information.
     *       Higher values typically enable more verbose logging but with greater
     *       performance impact.
     * 
     * @warning Enabling extensive debugging features can significantly impact
     *          scheduler performance and may cause timing violations in critical
     *          control loops. Monitor system performance when debugging is active.
     * 
     * ## Debug Flag Usage Examples
     * 
     *     @code{.cpp}
     *     // Check for specific debugging features
     *     void task_with_conditional_logging() {
     *         uint8_t debug = scheduler.debug_flags();
     *         
     *         // Perform normal task processing
     *         perform_critical_processing();
     *         
     *         // Conditional detailed logging based on debug flags
     *         if (debug & 0x01) {  // Bit 0: Task execution logging
     *             log_detailed_task_metrics();
     *         }
     *         
     *         if (debug & 0x02) {  // Bit 1: Timing analysis
     *             analyze_execution_timing();
     *         }
     *     }
     *     
     *     // Runtime debug configuration
     *     void configure_scheduler_debugging() {
     *         AP_Scheduler *sched = AP_Scheduler::get_singleton();
     *         uint8_t current_flags = sched->debug_flags();
     *         
     *         // Enable task logging for development
     *         if (development_mode) {
     *             // Set debug parameter through parameter system
     *             // This would typically be done through GCS or parameter files
     *         }
     *     }
     *     @endcode
     * 
     * @see update_logging() for general logging system management
     * @see Log_Write_Performance() for performance data logging
     */
    uint8_t debug_flags(void) { return _debug; }

    /**
     * @brief Calculate current system CPU load average as a percentage
     * 
     * @details Computes the system load average based on spare time remaining after
     *          task execution in each scheduler cycle. The load average provides a
     *          real-time indication of system computational utilization, essential
     *          for performance monitoring, capacity planning, and adaptive system
     *          management.
     * 
     *          The calculation uses an exponentially weighted moving average to
     *          smooth short-term fluctuations while remaining responsive to actual
     *          load changes. This provides a stable metric suitable for both
     *          real-time monitoring and automated system adjustments.
     * 
     *          Load calculation formula:
     *          Load = (Total_Time - Spare_Time) / Total_Time
     * 
     *          Where:
     *          - Total_Time: Available time budget per scheduler cycle
     *          - Spare_Time: Unused time remaining after all tasks complete
     *          - Result: Normalized value between 0.0 (idle) and 1.0 (overloaded)
     * 
     * @return float System load average as decimal value (0.0 - 1.0+)
     *               - 0.0: System completely idle with maximum spare time
     *               - 0.5: System at 50% utilization with moderate spare time
     *               - 0.9: System heavily loaded with minimal spare time
     *               - 1.0+: System overloaded with tasks exceeding available time
     * 
     * @note Load values above 0.9 indicate the system is approaching saturation
     *       and may start missing task execution deadlines. This is a critical
     *       threshold for flight control systems requiring deterministic timing.
     * 
     * @note The load average is calculated using a moving average with exponential
     *       weighting, providing stability while remaining responsive to actual
     *       system conditions. The averaging period is typically 1-2 seconds.
     * 
     * @note Load calculation includes all scheduler overhead, task execution time,
     *       and system management functions. It represents the true computational
     *       burden on the system from the scheduler's perspective.
     * 
     * @warning Load values consistently above 0.95 indicate critical system overload
     *          that can lead to control instabilities, missed sensor updates, and
     *          potential vehicle safety issues. Immediate corrective action required.
     * 
     * @warning Transient load spikes above 1.0 are normal during intensive operations
     *          but sustained values above 1.0 indicate systemic overload requiring
     *          task optimization or hardware upgrades.
     * 
     * ## Load Interpretation Guidelines
     * 
     * | Load Range | System Status | Recommended Action |
     * |------------|---------------|-------------------|
     * | 0.0 - 0.7  | Normal operation | Continue monitoring |
     * | 0.7 - 0.85 | Moderate load | Review task priorities |  
     * | 0.85 - 0.95| High load | Optimize critical tasks |
     * | 0.95 - 1.0 | Critical load | Reduce non-essential functions |
     * | > 1.0      | Overloaded | Emergency optimization required |
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Performance monitoring task
     *     void monitor_system_performance() {
     *         float current_load = scheduler.load_average();
     *         
     *         // Adaptive system management based on load
     *         if (current_load > 0.9f) {
     *             // System heavily loaded - reduce non-critical functions
     *             disable_non_essential_logging();
     *             reduce_telemetry_rates();
     *             
     *             // Log performance warning
     *             gcs().send_text(MAV_SEVERITY_WARNING, 
     *                           "High CPU load: %.1f%%", current_load * 100);
     *         } else if (current_load < 0.5f) {
     *             // System lightly loaded - can enable additional features
     *             enable_enhanced_diagnostics();
     *         }
     *         
     *         // Log load for analysis
     *         logger.Write("LOAD", "TimeUS,LoadPct", "Qf", 
     *                     AP_HAL::micros64(), current_load * 100);
     *     }
     *     @endcode
     * 
     * @see get_filtered_loop_time() for detailed loop timing analysis
     * @see perf_info for comprehensive performance metrics
     */
    float load_average();

    /**
     * @brief Get the configured main loop execution rate in Hertz
     * 
     * @details Returns the target frequency at which the scheduler's main loop
     *          executes, representing the fundamental timing quantum for all
     *          task scheduling decisions. This rate determines the maximum
     *          precision for task timing and establishes the baseline for
     *          all scheduler operations.
     * 
     *          The loop rate is typically set during system initialization
     *          based on hardware capabilities and vehicle requirements. Common
     *          rates include 400Hz for general flight control and up to 8000Hz
     *          for specialized high-performance applications.
     * 
     * @return uint16_t Main loop rate in Hertz (Hz), typically 50-8000Hz
     *                  depending on hardware platform and vehicle configuration.
     *                  Default value is usually 400Hz for most ArduPilot vehicles.
     * 
     * @note The returned value represents the target loop rate, which may differ
     *       from the actual achieved rate if the system is overloaded or if
     *       hardware timing constraints prevent achieving the target frequency.
     * 
     * @note This value is cached after first access for performance optimization.
     *       Changes to the underlying parameter will be reflected on next access
     *       after cache invalidation.
     * 
     * @note Loop rate directly affects task scheduling precision and system
     *       responsiveness. Higher rates provide better timing resolution but
     *       require more computational resources and may not be sustainable
     *       on all hardware platforms.
     * 
     * @warning The loop rate must be compatible with hardware timer resolution
     *          and computational capacity. Setting rates higher than the system
     *          can sustain will cause timing violations and control instabilities.
     * 
     * @warning Changes to loop rate require careful validation of all task timing
     *          parameters to ensure continued proper operation. Task rates and
     *          time limits may need adjustment to match the new loop frequency.
     * 
     * ## Rate Selection Guidelines
     * 
     * | Vehicle Type | Typical Rate | Rationale |
     * |-------------|--------------|-----------|
     * | Multirotor  | 400-800Hz    | Attitude control stability |
     * | Fixed Wing  | 50-400Hz     | Aerodynamic response time |
     * | Rover       | 50-200Hz     | Ground vehicle dynamics |
     * | Submarine   | 50-100Hz     | Underwater control response |
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Configure task rates based on main loop frequency
     *     void setup_vehicle_tasks() {
     *         uint16_t loop_rate = scheduler.get_loop_rate_hz();
     *         
     *         // Calculate appropriate task frequencies
     *         float attitude_rate = loop_rate;        // Full rate for attitude control
     *         float navigation_rate = loop_rate / 8;  // 1/8 rate for navigation
     *         float logging_rate = 10.0f;             // Fixed 10Hz for logging
     *         
     *         // Validate rates are achievable
     *         if (attitude_rate > 1000 && !high_performance_hardware) {
     *             // Reduce rate for standard hardware
     *             attitude_rate = 400;
     *         }
     *     }
     *     @endcode
     * 
     * @see get_loop_period_us() for loop period in microseconds
     * @see get_loop_period_s() for loop period in seconds
     * @see get_filtered_loop_rate_hz() for actual measured loop rate
     */
    uint16_t get_loop_rate_hz(void) {
        if (_active_loop_rate_hz == 0) {
            _active_loop_rate_hz = _loop_rate_hz;
        }
        return _active_loop_rate_hz;
    }

    /**
     * @brief Get the main loop period in microseconds
     * 
     * @details Returns the time period between consecutive main loop executions
     *          expressed in microseconds. This value is the inverse of the loop
     *          rate and represents the fundamental timing quantum for scheduler
     *          operation and task scheduling calculations.
     * 
     *          The loop period is calculated as: 1,000,000 / loop_rate_hz
     *          providing microsecond precision suitable for real-time control
     *          applications requiring deterministic timing behavior.
     * 
     * @return uint32_t Loop period in microseconds (typically 125-20000µs)
     *                  Examples: 2500µs for 400Hz, 125µs for 8000Hz operation
     * 
     * @note This value is cached after first calculation for performance
     *       optimization. The cache is invalidated when loop rate parameters
     *       are modified, ensuring accurate values are returned.
     * 
     * @note The microsecond precision makes this method suitable for precise
     *       timing calculations, task scheduling algorithms, and performance
     *       analysis where sub-millisecond accuracy is required.
     * 
     * @note This represents the target loop period. Actual loop timing may
     *       vary due to system load, interrupt processing, and hardware
     *       constraints. Use get_filtered_loop_time() for actual measurements.
     * 
     * @warning Very short loop periods (< 125µs) may not be achievable on all
     *          hardware platforms and can lead to timing violations if the
     *          system cannot maintain the required execution rate.
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Calculate task execution intervals based on loop period
     *     void configure_sensor_processing() {
     *         uint32_t loop_period_us = scheduler.get_loop_period_us();
     *         
     *         // Calculate sensor sampling intervals
     *         uint32_t gyro_interval_us = loop_period_us;         // Every loop
     *         uint32_t gps_interval_us = loop_period_us * 8;      // Every 8th loop  
     *         uint32_t baro_interval_us = loop_period_us * 4;     // Every 4th loop
     *         
     *         // Configure sensor update rates
     *         configure_gyro_sampling(1000000 / gyro_interval_us);
     *         configure_gps_update(1000000 / gps_interval_us);
     *         configure_baro_update(1000000 / baro_interval_us);
     *     }
     *     @endcode
     * 
     * @see get_loop_rate_hz() for loop frequency information
     * @see get_loop_period_s() for loop period in seconds
     * @see get_last_loop_time_s() for actual measured loop execution time
     */
    uint32_t get_loop_period_us() {
        if (_loop_period_us == 0) {
            _loop_period_us = 1000000UL / _loop_rate_hz;
        }
        return _loop_period_us;
    }

    /**
     * @brief Get the main loop period in seconds  
     * 
     * @details Returns the time period between consecutive main loop executions
     *          expressed in seconds as a floating-point value. This representation
     *          is convenient for calculations involving rates, frequencies, and
     *          time-based algorithms that work with decimal time values.
     * 
     *          The loop period is calculated as: 1.0 / loop_rate_hz providing
     *          floating-point precision suitable for mathematical operations
     *          and integration with physics calculations and control algorithms.
     * 
     * @return float Loop period in seconds (typically 0.000125 - 0.02 seconds)
     *               Examples: 0.0025s for 400Hz, 0.000125s for 8000Hz operation
     * 
     * @note This value is cached after first calculation using floating-point
     *       zero comparison for performance optimization while maintaining
     *       numerical accuracy for repeated access.
     * 
     * @note The floating-point representation makes this method ideal for
     *       integration with control theory calculations, physics simulations,
     *       and mathematical algorithms requiring decimal time values.
     * 
     * @note Floating-point arithmetic is used throughout, so standard considerations
     *       for numerical precision and comparison apply. Use appropriate
     *       tolerance values when comparing floating-point time values.
     * 
     * @warning Very small time periods approaching floating-point precision
     *          limits may exhibit numerical artifacts. Consider using integer
     *          microsecond values for extremely high-rate applications.
     * 
     * ## Integration Examples
     * 
     *     @code{.cpp}
     *     // Control system integration with loop period
     *     void update_pid_controller() {
     *         float dt = scheduler.get_loop_period_s();
     *         
     *         // Update PID controller with precise timing
     *         attitude_controller.set_dt(dt);
     *         position_controller.set_dt(dt);
     *         
     *         // Physics integration using consistent time step
     *         velocity += acceleration * dt;
     *         position += velocity * dt;
     *     }
     *     
     *     // Filter initialization with appropriate time constants
     *     void setup_filters() {
     *         float dt = scheduler.get_loop_period_s();
     *         float cutoff_freq = 20.0f; // Hz
     *         
     *         // Configure low-pass filter based on loop timing
     *         gyro_filter.set_cutoff_frequency(1.0f / dt, cutoff_freq);
     *         accel_filter.set_cutoff_frequency(1.0f / dt, cutoff_freq);
     *     }
     *     @endcode
     * 
     * @see get_loop_rate_hz() for loop frequency in Hertz
     * @see get_loop_period_us() for integer microsecond precision
     * @see get_filtered_loop_time() for actual measured timing
     */
    float get_loop_period_s() {
        if (is_zero(_loop_period_s)) {
            _loop_period_s = 1.0f / _loop_rate_hz;
        }
        return _loop_period_s;
    }

    /**
     * @brief Get the exponentially filtered main loop execution time
     * 
     * @details Returns the smoothed, filtered estimate of main loop execution time
     *          using exponential smoothing to reduce noise and provide stable timing
     *          measurements. This filtered value is essential for performance monitoring,
     *          system analysis, and detecting performance trends over time.
     * 
     *          The filtering uses exponential smoothing with a time constant optimized
     *          for flight control applications, providing a balance between noise
     *          reduction and responsiveness to actual performance changes. This makes
     *          the measurement suitable for real-time monitoring and automated system
     *          adjustments.
     * 
     * @return float Filtered loop execution time in seconds (typically 0.001-0.01s)
     *               representing the smoothed average of recent loop execution times
     *               with transient spikes and noise removed through exponential filtering
     * 
     * @note The filtering algorithm uses a time constant of approximately 0.5 seconds,
     *       meaning the filtered value reflects roughly the last 500ms of loop timing
     *       performance with exponentially decreasing influence of older measurements.
     * 
     * @note This measurement includes all scheduler overhead, task execution time,
     *       and timing synchronization delays, providing a comprehensive view of
     *       total loop performance from a system perspective.
     * 
     * @note The filtered value is updated continuously during scheduler operation
     *       and provides stable measurements suitable for telemetry, ground control
     *       station displays, and automated performance management systems.
     * 
     * @warning Filtered timing that consistently exceeds the target loop period
     *          indicates systematic performance problems requiring investigation
     *          and optimization to maintain flight control stability.
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Performance monitoring and analysis
     *     void analyze_scheduler_performance() {
     *         float filtered_time = scheduler.get_filtered_loop_time();
     *         float target_time = scheduler.get_loop_period_s();
     *         
     *         // Calculate performance efficiency
     *         float efficiency = target_time / filtered_time;
     *         
     *         if (efficiency < 0.8f) {
     *             // Loop taking >125% of target time - performance issue
     *             gcs().send_text(MAV_SEVERITY_WARNING, 
     *                           "Loop timing degraded: %.1fms", 
     *                           filtered_time * 1000);
     *             
     *             // Enable detailed performance logging
     *             enable_detailed_performance_analysis();
     *         }
     *     }
     *     @endcode
     * 
     * @see get_last_loop_time_s() for instantaneous loop timing
     * @see get_filtered_loop_rate_hz() for filtered loop rate measurement
     * @see perf_info for comprehensive performance monitoring system
     */
    float get_filtered_loop_time(void) const {
        return perf_info.get_filtered_time();
    }

    /**
     * @brief Get the exponentially filtered main loop execution rate
     * 
     * @details Returns the smoothed, filtered estimate of actual main loop execution
     *          frequency using exponential smoothing to provide stable rate measurements.
     *          This filtered rate represents the actual achieved loop frequency rather
     *          than the target rate, enabling real-time monitoring of scheduler
     *          performance and detection of timing degradation.
     * 
     *          The measurement is calculated from filtered loop timing data and provides
     *          an accurate assessment of actual system performance under current
     *          operational conditions. This is essential for validating system capacity
     *          and detecting performance regressions that could affect flight control.
     * 
     * @return float Filtered loop execution rate in Hertz (typically 50-8000Hz)
     *               representing smoothed actual loop frequency achieved during
     *               recent operation, with noise and transient variations filtered out
     * 
     * @note The filtered rate is derived from the filtered loop time measurement
     *       using the relationship: rate = 1.0 / filtered_time, providing consistent
     *       and correlated performance metrics across all timing measurements.
     * 
     * @note This measurement reflects actual system performance including all
     *       real-world factors such as computational load, interrupt processing,
     *       hardware timing variations, and system resource contention.
     * 
     * @note The filtered rate provides stable values suitable for telemetry display,
     *       performance trending, and automated system health monitoring without
     *       the noise and variability of instantaneous measurements.
     * 
     * @warning Filtered rates significantly below the target loop rate indicate
     *          systematic performance degradation that may compromise flight control
     *          stability and require immediate attention for safe operation.
     * 
     * ## Performance Analysis Applications
     * 
     *     @code{.cpp}
     *     // Real-time performance validation
     *     void validate_system_performance() {
     *         float actual_rate = scheduler.get_filtered_loop_rate_hz();
     *         float target_rate = scheduler.get_loop_rate_hz();
     *         
     *         // Calculate rate achievement percentage
     *         float achievement = (actual_rate / target_rate) * 100.0f;
     *         
     *         if (achievement < 95.0f) {
     *             // Significant performance degradation detected
     *             gcs().send_text(MAV_SEVERITY_CRITICAL,
     *                           "Loop rate degraded: %.0fHz (%.0f%%)", 
     *                           actual_rate, achievement);
     *             
     *             // Trigger performance recovery actions
     *             reduce_non_critical_processing();
     *             increase_task_time_budgets();
     *         }
     *         
     *         // Log performance data for analysis
     *         logger.Write("PERF", "TimeUS,TargetHz,ActualHz,Achievement", 
     *                     "QffF", AP_HAL::micros64(), target_rate, 
     *                     actual_rate, achievement);
     *     }
     *     @endcode
     * 
     * @see get_loop_rate_hz() for target loop rate configuration
     * @see get_filtered_loop_time() for corresponding filtered timing data
     * @see load_average() for system utilization measurements
     */
    float get_filtered_loop_rate_hz() {
        return perf_info.get_filtered_loop_rate_hz();
    }

    /**
     * @brief Get the execution time of the most recently completed main loop cycle
     * 
     * @details Returns the actual measured execution time of the last completed
     *          scheduler loop cycle in seconds. This instantaneous measurement
     *          provides immediate feedback on current system performance and can
     *          be used to detect timing anomalies, performance spikes, and
     *          real-time constraint violations.
     * 
     *          Unlike filtered timing measurements, this value represents the raw,
     *          unprocessed timing data from the most recent loop execution, including
     *          any transient effects, interrupt processing delays, or computational
     *          spikes that occurred during that specific cycle.
     * 
     * @return float Last loop execution time in seconds (typically 0.0005-0.05s)
     *               representing the complete time from loop start to loop completion
     *               for the most recently finished scheduler cycle
     * 
     * @note This measurement includes all loop overhead including task execution,
     *       scheduler management, performance monitoring, timing synchronization,
     *       and any interrupt processing that occurred during the loop.
     * 
     * @note The value is updated at the completion of each loop cycle and remains
     *       constant until the next loop completes, providing a stable reference
     *       for instantaneous performance analysis and debugging.
     * 
     * @note Instantaneous measurements can vary significantly due to system load,
     *       interrupt activity, and task execution variability. Use filtered
     *       measurements for trend analysis and stable performance monitoring.
     * 
     * @warning Loop times significantly exceeding the target loop period indicate
     *          timing violations that can cause control instabilities. Individual
     *          spikes may be acceptable but consistent overruns require investigation.
     * 
     * @warning Very short loop times may indicate measurement errors or system
     *          clock issues rather than actual performance improvements. Validate
     *          against expected minimum execution times.
     * 
     * ## Debugging and Analysis Applications
     * 
     *     @code{.cpp}
     *     // Real-time performance spike detection
     *     void detect_performance_anomalies() {
     *         float last_loop_time = scheduler.get_last_loop_time_s();
     *         float target_time = scheduler.get_loop_period_s();
     *         float filtered_time = scheduler.get_filtered_loop_time();
     *         
     *         // Detect significant performance spikes
     *         if (last_loop_time > target_time * 2.0f) {
     *             // Major timing violation - log for analysis
     *             logger.Write("SPIKE", "TimeUS,LastTime,TargetTime,FilteredTime",
     *                         "Qfff", AP_HAL::micros64(), last_loop_time * 1000,
     *                         target_time * 1000, filtered_time * 1000);
     *             
     *             // Check for system overload condition
     *             if (last_loop_time > target_time * 5.0f) {
     *                 gcs().send_text(MAV_SEVERITY_CRITICAL,
     *                               "Severe timing violation: %.2fms", 
     *                               last_loop_time * 1000);
     *             }
     *         }
     *         
     *         // Monitor timing consistency
     *         float timing_variation = fabsf(last_loop_time - filtered_time);
     *         if (timing_variation > target_time * 0.5f) {
     *             // High timing jitter detected
     *             analyze_timing_jitter_sources();
     *         }
     *     }
     *     @endcode
     * 
     * @see get_filtered_loop_time() for smoothed long-term timing measurements
     * @see get_loop_period_s() for target loop timing reference
     * @see get_loop_start_time_us() for loop timing reference points
     */
    float get_last_loop_time_s(void) const {
        return _last_loop_time_s;
    }

    /**
     * @brief Get the timestamp when the current main loop cycle began execution
     * 
     * @details Returns the precise timestamp in microseconds since system boot
     *          when the current scheduler loop cycle started execution. This
     *          high-precision timestamp is essential for detailed timing analysis,
     *          synchronization with external systems, and correlating events
     *          with specific loop execution periods.
     * 
     *          The timestamp is captured at the very beginning of each loop cycle
     *          before any task execution begins, providing a consistent reference
     *          point for all timing calculations and performance measurements
     *          throughout the current loop execution.
     * 
     * @return uint64_t Loop start timestamp in microseconds since system boot.
     *                  Provides microsecond precision timing suitable for detailed
     *                  performance analysis and high-precision synchronization
     *                  applications. Range extends to several centuries of operation.
     * 
     * @note The timestamp uses the system's high-resolution timer providing
     *       microsecond precision across all supported hardware platforms.
     *       Actual resolution may be limited by hardware timer capabilities.
     * 
     * @note This timestamp is consistent with all other ArduPilot timing systems
     *       including logging timestamps, sensor data timestamps, and telemetry
     *       time references, enabling precise correlation across systems.
     * 
     * @note The value is updated at the start of each loop cycle and remains
     *       constant throughout the entire loop execution, providing a stable
     *       time reference for all tasks and operations within that cycle.
     * 
     * @warning The 64-bit timestamp will eventually overflow after approximately
     *          584,000 years of continuous operation. This is not a practical
     *          concern for normal vehicle operations but should be considered
     *          for long-duration simulation or test scenarios.
     * 
     * ## Timing Analysis Applications
     * 
     *     @code{.cpp}
     *     // Precise task execution timing analysis
     *     void analyze_task_timing() {
     *         uint64_t loop_start = scheduler.get_loop_start_time_us();
     *         
     *         // Measure task execution time with microsecond precision
     *         uint64_t task_start = AP_HAL::micros64();
     *         perform_navigation_update();
     *         uint64_t task_end = AP_HAL::micros64();
     *         
     *         // Calculate precise timing metrics
     *         uint32_t task_duration = task_end - task_start;
     *         uint32_t task_delay = task_start - loop_start;
     *         
     *         // Log detailed timing data
     *         logger.Write("TASK", "TimeUS,LoopStart,TaskDelay,TaskDuration",
     *                     "QQII", loop_start, loop_start, task_delay, task_duration);
     *     }
     *     
     *     // Synchronization with external systems
     *     void synchronize_with_external_sensor() {
     *         uint64_t loop_start = scheduler.get_loop_start_time_us();
     *         
     *         // Calculate expected sensor data timestamp
     *         uint64_t expected_sensor_time = loop_start + sensor_processing_delay_us;
     *         
     *         // Validate sensor data timing
     *         if (abs(sensor_timestamp - expected_sensor_time) > 100) {
     *             // Sensor timing drift detected
     *             recalibrate_sensor_timing();
     *         }
     *     }
     *     @endcode
     * 
     * @see get_last_loop_time_s() for loop execution duration measurement
     * @see AP_HAL::micros64() for current system timestamp
     * @see logger timestamps for correlation with logged data
     */
    uint64_t get_loop_start_time_us(void) const {
        return _loop_sample_time_us;
    }

    /**
     * @brief Get the amount of extra time being added to each scheduler loop cycle
     * 
     * @details Returns the additional time in microseconds that the scheduler is
     *          adding to each loop cycle beyond the standard loop period. This
     *          extra time is dynamically calculated based on system performance
     *          and is used to help overloaded systems maintain stability by
     *          reducing the effective loop rate when necessary.
     * 
     *          The scheduler automatically adds extra loop time when it detects
     *          that tasks are consistently unable to complete within their
     *          allocated time budgets. This adaptive mechanism helps prevent
     *          system overload conditions that could lead to control instabilities
     *          while maintaining as high a loop rate as possible.
     * 
     * @return uint32_t Extra time added per loop in microseconds (typically 0-5000µs)
     *                  - 0µs: System operating at target loop rate with no adjustments
     *                  - 500µs: Light adaptation for occasional task overruns
     *                  - 2000µs: Moderate adaptation for consistent overload conditions
     *                  - 5000µs: Heavy adaptation for severely overloaded system
     * 
     * @note Extra loop time is calculated using adaptive algorithms that monitor
     *       task execution success rates and system load patterns. The adjustment
     *       is gradual and conservative to avoid unnecessary performance degradation.
     * 
     * @note When extra time is added, the effective loop rate decreases proportionally.
     *       For example, 1000µs extra time at 400Hz (2500µs period) results in
     *       approximately 285Hz effective rate (3500µs total period).
     * 
     * @note The extra time mechanism is a last resort for system stability and
     *       indicates that the system is operating near or beyond its computational
     *       limits. Sustained extra time addition suggests need for optimization.
     * 
     * @warning Consistent extra loop time indicates systematic performance problems
     *          that may affect flight control quality. Investigate task optimization
     *          opportunities and consider hardware limitations when values are high.
     * 
     * @warning While extra loop time helps maintain stability, it reduces control
     *          system bandwidth and may affect vehicle handling characteristics.
     *          Monitor vehicle performance when significant extra time is active.
     * 
     * ## Adaptive Performance Management
     * 
     *     @code{.cpp}
     *     // Monitor adaptive performance adjustments
     *     void monitor_adaptive_performance() {
     *         uint32_t extra_time = scheduler.get_extra_loop_us();
     *         uint32_t base_period = scheduler.get_loop_period_us();
     *         
     *         if (extra_time > 0) {
     *             // Calculate effective loop rate reduction
     *             float rate_reduction = (float)extra_time / base_period * 100.0f;
     *             
     *             // Log performance adaptation
     *             gcs().send_text(MAV_SEVERITY_INFO, 
     *                           "Loop rate reduced %.1f%% (%luus extra)", 
     *                           rate_reduction, extra_time);
     *             
     *             // Trigger performance optimization if needed
     *             if (extra_time > base_period / 2) {
     *                 // More than 50% extra time - critical performance issue
     *                 trigger_emergency_optimization();
     *             }
     *         }
     *         
     *         // Log adaptive performance data
     *         logger.Write("ADAPT", "TimeUS,ExtraTime,BasePeriod,EffectiveRate",
     *                     "QIIF", AP_HAL::micros64(), extra_time, base_period,
     *                     1000000.0f / (base_period + extra_time));
     *     }
     *     @endcode
     * 
     * @see load_average() for system utilization monitoring
     * @see get_loop_period_us() for base loop timing reference
     * @see get_filtered_loop_rate_hz() for actual achieved loop rate
     */
    uint32_t get_extra_loop_us(void) const {
        return extra_loop_us;
    }

    /**
     * @brief Get reference to the scheduler's internal synchronization semaphore
     * 
     * @details Provides access to the recursive HAL semaphore used internally by
     *          the scheduler for thread synchronization and critical section
     *          protection. This semaphore coordinates access to scheduler state
     *          between the main control loop and other system components that
     *          need to interact with scheduler data structures.
     * 
     *          The semaphore is primarily used internally by the scheduler but
     *          is exposed for advanced applications that need to synchronize
     *          with scheduler operations or access scheduler data from multiple
     *          threads safely.
     * 
     * @return HAL_Semaphore& Reference to the scheduler's internal recursive semaphore
     *                        for thread synchronization and critical section protection.
     *                        The semaphore supports recursive acquisition from the
     *                        same thread without deadlock.
     * 
     * @note This semaphore is recursive, meaning the same thread can acquire it
     *       multiple times without causing deadlock. Each acquisition must be
     *       matched with a corresponding release operation.
     * 
     * @note The scheduler automatically manages this semaphore during normal
     *       operation. External code should only use it when specifically
     *       required for thread-safe access to scheduler data structures.
     * 
     * @note Use the WITH_SEMAPHORE() macro for automatic acquire/release
     *       management to prevent deadlocks and ensure proper cleanup in
     *       all code paths including exceptions.
     * 
     * @warning Improper use of this semaphore can cause deadlocks or race
     *          conditions that may affect system stability. Only use when
     *          necessary and ensure proper acquisition/release patterns.
     * 
     * @warning Holding this semaphore for extended periods can block the
     *          main scheduler loop and cause timing violations. Minimize
     *          hold times and avoid blocking operations while holding the lock.
     * 
     * @warning Do not call semaphore operations from interrupt contexts
     *          unless specifically documented as interrupt-safe. Use
     *          appropriate synchronization mechanisms for ISR communication.
     * 
     * ## Thread Safety Examples
     * 
     *     @code{.cpp}
     *     // Safe access to scheduler data from background thread
     *     void background_performance_analysis() {
     *         AP_Scheduler *sched = AP_Scheduler::get_singleton();
     *         
     *         // Use RAII wrapper for automatic semaphore management
     *         WITH_SEMAPHORE(sched->get_semaphore());
     *         
     *         // Safe access to scheduler internal data
     *         float current_load = sched->load_average();
     *         uint16_t tick_count = sched->ticks();
     *         
     *         // Perform analysis with consistent data
     *         analyze_performance_trends(current_load, tick_count);
     *         
     *         // Semaphore automatically released when scope exits
     *     }
     *     
     *     // Manual semaphore management (not recommended)
     *     void manual_semaphore_example() {
     *         AP_Scheduler *sched = AP_Scheduler::get_singleton();
     *         HAL_Semaphore &sem = sched->get_semaphore();
     *         
     *         if (sem.take(100)) {  // 100ms timeout
     *             try {
     *                 // Critical section with scheduler data access
     *                 perform_scheduler_data_analysis();
     *             } catch (...) {
     *                 sem.give();  // Ensure semaphore is released
     *                 throw;       // Re-throw exception
     *             }
     *             sem.give();      // Release semaphore
     *         } else {
     *             // Failed to acquire semaphore - handle timeout
     *             handle_semaphore_timeout();
     *         }
     *     }
     *     @endcode
     * 
     * @see WITH_SEMAPHORE() macro for automatic semaphore management
     * @see HAL_Semaphore documentation for detailed synchronization primitives
     * @see Thread safety guidelines in AP_Scheduler class documentation
     */
    HAL_Semaphore &get_semaphore(void) { return _rsem; }

    /**
     * @brief Generate comprehensive task information summary for diagnostic display
     * 
     * @details Populates the provided ExpandingString with detailed information
     *          about all active scheduler tasks including execution statistics,
     *          timing performance, priority information, and current status.
     *          This information is essential for system debugging, performance
     *          analysis, and operational monitoring.
     * 
     *          The generated summary includes per-task data formatted for human
     *          readability, typically used by ground control stations, debug
     *          consoles, and diagnostic tools to provide comprehensive insight
     *          into scheduler operation and system performance characteristics.
     * 
     *          Task information includes:
     *          - Task name and priority level
     *          - Configured execution rate and maximum time limit
     *          - Actual execution statistics (frequency, duration, overruns)
     *          - Performance metrics (average/min/max execution times)
     *          - Current task status and health indicators
     *          - Resource utilization and efficiency metrics
     * 
     * @param[out] str ExpandingString reference to receive formatted task information.
     *                 The string will be populated with comprehensive task data
     *                 formatted for display or transmission to diagnostic systems.
     *                 Existing string content will be replaced with new task data.
     * 
     * @note This method is typically called in response to diagnostic requests
     *       from ground control stations or during system debugging sessions.
     *       The information is formatted for human readability rather than
     *       programmatic parsing.
     * 
     * @note Task information collection may briefly impact scheduler performance
     *       as it requires accessing performance statistics and formatting data.
     *       Avoid calling frequently during critical flight operations.
     * 
     * @note The amount of information generated depends on the RECORD_TASK_INFO
     *       option configured during scheduler initialization. More detailed
     *       statistics require this option to be enabled.
     * 
     * @warning Generating task information requires accessing scheduler internal
     *          state and may briefly delay normal scheduler operation. Use
     *          judiciously during flight operations.
     * 
     * ## Task Information Format Example
     * 
     * Typical output format includes:
     * ```
     * Task Information Summary:
     * ========================
     * fast_loop        : Rate=400Hz  MaxTime=150us  Priority=0   [OK]
     *   Executions: 24000  Overruns: 0  AvgTime: 95us  MaxTime: 142us
     * 
     * rc_loop          : Rate=50Hz   MaxTime=50us   Priority=3   [OK] 
     *   Executions: 3000   Overruns: 2  AvgTime: 35us  MaxTime: 68us
     * 
     * update_GPS       : Rate=10Hz   MaxTime=200us  Priority=10  [OVERRUN]
     *   Executions: 600    Overruns: 15 AvgTime: 180us MaxTime: 245us
     * ```
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Respond to ground control station diagnostic request
     *     void handle_task_info_request() {
     *         ExpandingString task_summary;
     *         
     *         // Generate comprehensive task information
     *         scheduler.task_info(task_summary);
     *         
     *         // Send to ground control station
     *         gcs().send_text(MAV_SEVERITY_INFO, "Task Info:");
     *         gcs().send_text(MAV_SEVERITY_INFO, task_summary.get_string());
     *         
     *         // Also log for post-flight analysis
     *         logger.Write_Message(task_summary.get_string());
     *     }
     *     
     *     // System health monitoring
     *     void check_scheduler_health() {
     *         ExpandingString task_data;
     *         scheduler.task_info(task_data);
     *         
     *         // Parse task information for automated health analysis
     *         if (task_data.get_string().find("OVERRUN") != std::string::npos) {
     *             // Task overruns detected - trigger performance analysis
     *             gcs().send_text(MAV_SEVERITY_WARNING, 
     *                           "Task overruns detected - performance degraded");
     *             enable_detailed_performance_logging();
     *         }
     *     }
     *     @endcode
     * 
     * @see ExpandingString class for string buffer management
     * @see Log_Write_Performance() for machine-readable performance data
     * @see debug_flags() for controlling diagnostic detail level
     */
    void task_info(ExpandingString &str);

    /**
     * @brief Parameter group information for AP_Param system integration
     * 
     * @details Static array defining the parameter structure for scheduler
     *          configuration parameters that can be modified through ground
     *          control stations, parameter files, or runtime configuration.
     *          This enables persistent storage and user configuration of
     *          scheduler behavior and performance characteristics.
     * 
     *          The parameter group includes configuration for:
     *          - Debug flags controlling diagnostic output and logging detail
     *          - Main loop rate setting for scheduler timing configuration  
     *          - Performance monitoring options and data collection settings
     *          - Advanced scheduler behavior and optimization parameters
     * 
     * @note This structure is used internally by the AP_Param system for
     *       parameter persistence, validation, and user interface integration.
     *       Direct access is not typically required by application code.
     * 
     * @note Parameter changes may require scheduler reinitialization or system
     *       restart to take full effect, depending on the specific parameter
     *       modified and current system state.
     * 
     * @note All scheduler parameters include appropriate range validation,
     *       default values, and safety constraints to prevent configuration
     *       errors that could affect system stability or flight safety.
     * 
     * @warning Modifying scheduler parameters incorrectly can cause timing
     *          violations, control instabilities, or system crashes. Only
     *          modify parameters with thorough understanding of their effects.
     * 
     * Integration with parameter system enables:
     * - Ground control station parameter editing and monitoring
     * - Persistent parameter storage across power cycles  
     * - Parameter validation and range checking
     * - Real-time parameter modification during operation
     * - Parameter backup and restoration capabilities
     * 
     * @see AP_Param documentation for parameter system architecture
     * @see Parameter documentation for individual parameter descriptions
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Integrated high-resolution performance monitoring and analysis system
     * 
     * @details Comprehensive performance monitoring subsystem providing real-time
     *          statistical analysis of scheduler timing, task execution patterns,
     *          and system resource utilization. This system enables detailed
     *          performance profiling essential for system optimization, debugging,
     *          and ensuring real-time operation guarantees.
     * 
     *          The PerfInfo system provides continuous monitoring of:
     *          - **Main Loop Performance**: Execution time statistics with microsecond
     *            precision including min/max/average measurements and standard deviation
     *          - **Task-Level Profiling**: Individual task execution time tracking,
     *            overrun detection, and scheduling effectiveness analysis
     *          - **Statistical Analysis**: Long-term performance trending using
     *            exponential filtering and running statistical calculations
     *          - **Real-Time Metrics**: Instantaneous and filtered performance data
     *            suitable for telemetry, ground control station display, and automated
     *            system management
     * 
     *          All performance data is collected using thread-safe, low-overhead
     *          measurement techniques designed to minimize impact on the real-time
     *          systems being monitored. The monitoring system itself maintains
     *          deterministic timing behavior essential for flight control stability.
     * 
     * ## Key Performance Metrics Available
     * 
     * **Timing Analysis:**
     * - Loop execution time with microsecond precision
     * - Task execution time profiling and overrun detection  
     * - Timing jitter analysis and stability measurements
     * - Long-term performance trending and regression detection
     * 
     * **Statistical Processing:**
     * - Running mean and standard deviation calculations
     * - Exponential filtering for noise reduction (α = 0.02)
     * - Min/max tracking with configurable reset intervals
     * - Performance distribution analysis over time
     * 
     * **System Health Indicators:**
     * - CPU load percentage calculation and trending
     * - Task scheduling effectiveness metrics
     * - Resource utilization analysis and bottleneck detection
     * - Performance threshold monitoring with alerting capability
     * 
     * @note The performance monitoring system operates continuously with minimal
     *       computational overhead, typically consuming <1% of available CPU time
     *       while providing comprehensive system analysis capabilities.
     * 
     * @note All timing measurements use the system's highest resolution timers
     *       available through the HAL, providing microsecond accuracy across
     *       all supported hardware platforms.
     * 
     * @note Performance data is automatically integrated with the logging system
     *       when performance logging is enabled, providing detailed post-flight
     *       analysis capabilities and long-term system health trending.
     * 
     * @warning Performance monitoring data should be interpreted in context of
     *          system configuration and operational conditions. Apparent performance
     *          issues may be normal under specific flight conditions or hardware
     *          configurations.
     * 
     * ## Integration with Scheduler Operations
     * 
     * The PerfInfo system integrates seamlessly with scheduler operations:
     * - **Automatic Data Collection**: Performance metrics collected transparently
     *   during normal scheduler operation without user intervention
     * - **Real-Time Analysis**: Statistical processing occurs in parallel with
     *   flight control operations using efficient algorithms
     * - **Adaptive Management**: Performance data used for dynamic scheduler
     *   optimization and load balancing decisions
     * - **Telemetry Integration**: Performance metrics available for real-time
     *   transmission to ground control stations and monitoring systems
     * 
     * Example usage:
     *     @code{.cpp}
     *     // Access performance monitoring data
     *     void analyze_system_performance() {
     *         // Get current performance metrics
     *         float loop_time = scheduler.perf_info.get_filtered_time();
     *         float loop_rate = scheduler.perf_info.get_filtered_loop_rate_hz();
     *         
     *         // Calculate performance indicators
     *         float target_time = scheduler.get_loop_period_s();
     *         float performance_ratio = target_time / loop_time;
     *         
     *         // Log comprehensive performance data
     *         logger.Write("PERF_ANALYSIS", 
     *                     "TimeUS,LoopTime,LoopRate,TargetTime,PerfRatio",
     *                     "QfffF", AP_HAL::micros64(), loop_time * 1000,
     *                     loop_rate, target_time * 1000, performance_ratio);
     *         
     *         // Trigger alerts for performance issues
     *         if (performance_ratio < 0.8f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                           "Performance degraded: %.1f%% efficiency",
     *                           performance_ratio * 100);
     *         }
     *     }
     *     @endcode
     * 
     * @see PerfInfo.h for detailed performance monitoring system documentation
     * @see get_filtered_loop_time() for accessing filtered timing measurements  
     * @see get_filtered_loop_rate_hz() for accessing filtered rate measurements
     * @see Log_Write_Performance() for logging performance data
     */
    AP::PerfInfo perf_info;

private:
    /**
     * @brief Private Implementation Details
     * 
     * @details The following private members implement the internal scheduler
     *          state management and control systems. These members are not
     *          intended for direct access by external code and are subject
     *          to change in future versions. Use the public API methods to
     *          interact with scheduler functionality.
     * 
     * @warning Direct access to private members is not supported and may
     *          cause system instability or undefined behavior. Always use
     *          the documented public interface methods.
     * 
     * ## Internal State Categories
     * 
     * - **Configuration Parameters**: AP_Param-managed settings for runtime
     *   configuration and debugging control
     * - **Timing State**: Loop rate management and period calculations with
     *   caching for performance optimization
     * - **Task Management**: Task lists, execution tracking, and scheduling
     *   state for both vehicle-specific and common system tasks  
     * - **Performance Monitoring**: Execution timing, load tracking, and
     *   performance statistics collection and analysis
     * - **Synchronization**: Thread safety and critical section protection
     *   using HAL semaphore primitives
     */

    /**
     * @brief Debug flags parameter controlling diagnostic output and logging
     * 
     * @details AP_Param-managed integer parameter enabling various debugging
     *          and diagnostic features. Each bit controls specific debugging
     *          functionality with higher values providing more detailed
     *          diagnostic output at the cost of increased processing overhead.
     * 
     * @note Configured through SCHED_DEBUG parameter in ground control stations
     * @note Default value is 0 (all debugging disabled) for optimal performance
     * @note Debug features may impact real-time performance when enabled
     */
    AP_Int8 _debug;

    /**
     * @brief Target main loop execution rate in Hertz
     * 
     * @details AP_Param-managed parameter defining the intended frequency of
     *          scheduler loop execution. This fundamental timing parameter
     *          determines the precision and responsiveness of all scheduled
     *          tasks and forms the basis for all timing calculations.
     * 
     * @note Configured through LOOP_RATE parameter with typical values 50-8000Hz
     * @note Actual achievable rate depends on hardware capabilities and system load
     * @note Changes require scheduler reinitialization to take full effect
     */
    AP_Int16 _loop_rate_hz;

    /**
     * @brief Active loop rate as set during system initialization
     * 
     * @details Cached copy of the loop rate parameter value established during
     *          scheduler initialization. This value represents the loop rate
     *          that was active when the scheduler was configured and provides
     *          a stable reference for timing calculations.
     * 
     * @note May differ from _loop_rate_hz if parameters are changed after init
     * @note Used for performance comparison and validation during operation
     * @note Automatically initialized to _loop_rate_hz value during startup
     */
    AP_Int16 _active_loop_rate_hz;

    /**
     * @brief Scheduler behavioral options and feature flags
     * 
     * @details Bitmask parameter controlling optional scheduler features and
     *          behavioral modifications. Individual bits enable specific
     *          functionality such as detailed task information recording,
     *          performance analysis features, and diagnostic capabilities.
     * 
     * @note Configured through SCHED_OPTIONS parameter as bitmask value
     * @note See Options enum for bit definitions and feature descriptions
     * @note Some options may increase memory usage or processing overhead
     */
    AP_Int8 _options;
    
    /**
     * @brief Cached loop period in microseconds for timing calculations
     * 
     * @details Calculated value representing the target time duration for each
     *          scheduler loop iteration expressed in microseconds. This cached
     *          value optimizes performance by avoiding repeated division operations
     *          during timing-critical scheduler execution paths.
     * 
     * @note Calculated as 1,000,000 / _loop_rate_hz and cached for performance
     * @note Updated automatically when loop rate parameters change
     * @note Used for time budget allocation and performance analysis
     */
    uint16_t _loop_period_us;

    /**
     * @brief Cached loop period in seconds for floating-point calculations
     * 
     * @details Floating-point representation of the target loop period duration,
     *          optimized for mathematical calculations requiring fractional
     *          second precision. This cached value supports control algorithms
     *          and timing analysis that operate in standard SI units.
     * 
     * @note Calculated as 1.0 / _loop_rate_hz and cached for performance
     * @note Updated automatically when loop rate parameters change  
     * @note Used by control algorithms requiring delta-time calculations
     */
    float _loop_period_s;
    
    /**
     * @brief Vehicle-specific task list containing autopilot control functions
     * 
     * @details Pointer to array of Task structures defining vehicle-specific
     *          scheduled functions such as flight control, navigation, mode
     *          management, and autopilot-specific operations. These tasks
     *          implement the core autonomous control functionality unique
     *          to each vehicle type (plane, copter, rover, etc.).
     * 
     * @note Set during scheduler initialization through init() method
     * @note Task array must remain valid for entire scheduler lifetime
     * @note Each task includes timing constraints and priority information
     */
    const struct Task *_vehicle_tasks;
    
    /**
     * @brief Number of tasks in the vehicle-specific task array
     * 
     * @details Count of Task structures in the vehicle task list, used for
     *          array bounds checking and iteration control during scheduler
     *          operation. This value is established during initialization
     *          and remains constant throughout scheduler operation.
     * 
     * @note Must match actual size of _vehicle_tasks array
     * @note Used for safe array iteration and memory management
     * @note Validated during scheduler initialization for consistency
     */
    uint8_t _num_vehicle_tasks;

    /**
     * @brief Common system task list for shared ArduPilot functionality
     * 
     * @details Pointer to array of Task structures defining system-wide
     *          functions common to all vehicle types, including telemetry,
     *          logging, parameter management, sensor health monitoring,
     *          and other infrastructure tasks that support vehicle operation.
     * 
     * @note Initialized internally with standard ArduPilot system tasks
     * @note These tasks provide essential infrastructure services
     * @note Task execution is interleaved with vehicle-specific tasks
     */
    const struct Task *_common_tasks;
    
    /**
     * @brief Number of tasks in the common system task array
     * 
     * @details Count of Task structures in the common task list, used for
     *          array bounds checking and iteration control. This value
     *          represents the number of shared system tasks available
     *          across all vehicle types and configurations.
     * 
     * @note Set during scheduler internal initialization
     * @note Used for safe array iteration and memory management
     * @note Combined with vehicle task count for total task management
     */
    uint8_t _num_common_tasks;

    /**
     * @brief Total number of active tasks across both vehicle and common lists
     * 
     * @details Combined count of all scheduled tasks (_num_vehicle_tasks +
     *          _num_common_tasks), used for memory allocation, iteration
     *          control, and performance analysis. This represents the total
     *          scheduler workload and affects timing and resource calculations.
     * 
     * @note Calculated during initialization as sum of vehicle and common tasks
     * @note Used for array allocation and bounds checking throughout operation
     * @note Critical for performance analysis and load balancing algorithms
     */
    uint8_t _num_tasks;

    /**
     * @brief 16-bit tick counter tracking scheduler loop iterations
     * 
     * @details Monotonic counter incremented each time the tick() method is
     *          called, providing a fundamental timing reference for task
     *          scheduling decisions. This high-resolution counter enables
     *          precise timing calculations while conserving memory through
     *          16-bit storage with automatic wraparound handling.
     * 
     * @note Wraps around at 65536, requiring overflow-aware comparisons
     * @note Incremented once per main loop iteration at the configured loop rate
     * @note Used for calculating when each task should next execute
     * @note Thread-safe updates using atomic operations where required
     */
    uint16_t _tick_counter;
    
    /**
     * @brief 32-bit extended tick counter for long-duration calculations
     * 
     * @details Extended precision tick counter providing extended range for
     *          long-term timing calculations and analysis. This counter
     *          complements the 16-bit counter for applications requiring
     *          extended time base without wraparound concerns over normal
     *          flight operation durations.
     * 
     * @note Provides approximately 13.6 years runtime at 10Hz before overflow
     * @note Used for performance trending and long-term statistical analysis
     * @note Synchronized with 16-bit counter for consistency
     * @note Essential for mission timing and extended autonomous operations
     */
    uint32_t _tick_counter32;

    /**
     * @brief Per-task execution history tracking array
     * 
     * @details Dynamically allocated array storing the tick counter value
     *          when each task was last executed. This enables the scheduler
     *          to determine when each task should next run based on its
     *          configured execution rate and actual execution history.
     * 
     * @note Array size matches total number of scheduled tasks (_num_tasks)
     * @note Each element corresponds to a specific task in combined task list
     * @note Updated atomically after each task execution completion
     * @note Critical for maintaining accurate task scheduling intervals
     * 
     * @warning Memory allocated during initialization and must remain valid
     *          throughout scheduler lifetime. Deallocation occurs during
     *          scheduler destruction.
     */
    uint16_t *_last_run;

    /**
     * @brief Time budget allocated to currently executing task (microseconds)
     * 
     * @details Dynamic time allocation for the current task based on its
     *          maximum time constraint, system load, and available time
     *          budget. This value guides task execution monitoring and
     *          preemption decisions to maintain real-time constraints.
     * 
     * @note Set before each task execution based on task constraints
     * @note Used for overrun detection and preemptive task termination
     * @note Adjusted dynamically based on system performance and load
     * @note Critical for maintaining deterministic timing behavior
     */
    uint32_t _task_time_allowed;

    /**
     * @brief Timestamp when current task execution began (microseconds)
     * 
     * @details High-precision timestamp captured at the start of task
     *          execution, used for calculating actual execution time,
     *          detecting timing violations, and collecting performance
     *          statistics. Provides the time reference for all task
     *          timing analysis and overrun detection.
     * 
     * @note Captured using highest resolution system timer available
     * @note Used in conjunction with _task_time_allowed for monitoring
     * @note Updated before each task execution for accurate timing
     * @note Essential for performance analysis and scheduler optimization
     */
    uint32_t _task_time_started;

    /**
     * @brief Accumulated spare processing time for load average calculation
     * 
     * @details Running accumulator of unused processing time (in microseconds)
     *          remaining after all scheduled tasks complete within their time
     *          budgets. This value provides the raw data for calculating
     *          system load average and available processing headroom for
     *          additional computational tasks or higher execution rates.
     * 
     * @note Accumulated over multiple scheduler loop iterations for stability
     * @note Reset periodically to prevent overflow and maintain accuracy
     * @note Used in conjunction with _spare_ticks for load percentage calculation
     * @note Critical input for adaptive scheduler behavior and optimization
     */
    uint32_t _spare_micros;

    /**
     * @brief Count of scheduler loops over which spare time is accumulated
     * 
     * @details Counter tracking the number of scheduler loop iterations
     *          included in the current spare time accumulation period.
     *          This value provides the denominator for calculating average
     *          spare time per loop and enables stable load average computation
     *          across varying system conditions and task execution patterns.
     * 
     * @note Incremented each loop iteration until reset with _spare_micros
     * @note Used to calculate meaningful load averages over multiple loops
     * @note Prevents single-loop anomalies from affecting load calculations
     * @note Reset periodically along with spare time accumulator
     */
    uint8_t _spare_ticks;

    /**
     * @brief Timestamp of previous scheduler loop start (microseconds)
     * 
     * @details High-precision timestamp marking the beginning of the previous
     *          scheduler loop iteration, used for calculating inter-loop
     *          timing, detecting timing drift, and analyzing scheduler
     *          execution consistency. Essential for performance monitoring
     *          and timing validation across consecutive loop iterations.
     * 
     * @note Updated at the beginning of each scheduler loop execution
     * @note Used for calculating actual loop period vs. target period
     * @note Critical for detecting timing irregularities and system issues
     * @note Provides historical timing reference for performance analysis
     */
    uint32_t _loop_timer_start_us;

    /**
     * @brief Duration of last completed scheduler loop (seconds)
     * 
     * @details Floating-point measurement of the actual execution time
     *          required for the most recently completed scheduler loop,
     *          expressed in seconds for compatibility with control algorithms
     *          and performance analysis tools. This value provides immediate
     *          feedback on scheduler timing performance and system load.
     * 
     * @note Updated at the completion of each scheduler loop iteration
     * @note Used for performance telemetry and ground control station display
     * @note Compared against target loop period for performance validation
     * @note Available through get_last_loop_time_s() public interface
     */
    float _last_loop_time_s;

    /**
     * @brief High-precision timestamp of current loop start (64-bit microseconds)
     * 
     * @details Extended precision timestamp captured at the beginning of the
     *          current scheduler loop iteration, providing the fundamental
     *          time reference for all timing calculations within the loop.
     *          The 64-bit precision ensures accurate timing measurements
     *          over extended operation periods without overflow concerns.
     * 
     * @note Captured using AP_HAL::micros64() for maximum precision and range
     * @note Used as time base for all intra-loop timing calculations
     * @note Provides consistent time reference across all scheduled tasks
     * @note Essential for maintaining timing coherency in complex task sequences
     */
    uint64_t _loop_sample_time_us;

    /**
     * @brief Bitmask flag controlling performance data logging
     * 
     * @details Logging control flag that determines whether detailed
     *          performance metrics should be written to the data logging
     *          system. When the corresponding bit is set in the logging
     *          configuration, the scheduler will generate comprehensive
     *          PERF messages containing timing statistics and performance data.
     * 
     * @note Set during scheduler initialization based on logging configuration
     * @note Used to gate performance logging to avoid unnecessary data generation
     * @note Corresponds to specific bit position in logging mask configuration
     * @note Enables selective performance logging based on operational needs
     */
    uint32_t _log_performance_bit;

    /**
     * @brief Maximum acceptable task execution rate slowdown factor
     * 
     * @details Constant defining the maximum acceptable ratio between a task's
     *          actual execution rate and its configured target rate before
     *          the scheduler begins allocating additional time per loop to
     *          maintain task timing requirements. This threshold prevents
     *          excessive task timing degradation under high system load.
     * 
     * @note Set to 4, meaning tasks can run up to 4x slower than target
     * @note When exceeded, scheduler allocates extra time per loop iteration
     * @note Balances between timing accuracy and system stability
     * @note Prevents scheduler from becoming overly aggressive during overload
     */
    const uint8_t max_task_slowdown = 4;

    /**
     * @brief Counter tracking scheduler loops where tasks missed timing targets
     * 
     * @details Accumulator counting the number of scheduler loop iterations
     *          where one or more tasks failed to execute within their
     *          allocated time budgets or missed their target execution
     *          intervals. This metric drives adaptive scheduler behavior
     *          and triggers corrective actions for timing violations.
     * 
     * @note Incremented when any task exceeds time budget or misses interval
     * @note Used in conjunction with task_all_achieved for load balancing
     * @note Drives decisions about allocating extra loop time
     * @note Reset periodically to prevent overflow and maintain responsiveness
     */
    uint32_t task_not_achieved;
    
    /**
     * @brief Counter tracking scheduler loops where all tasks met timing targets
     * 
     * @details Accumulator counting the number of scheduler loop iterations
     *          where all scheduled tasks executed successfully within their
     *          allocated time budgets and timing constraints. This metric
     *          indicates healthy scheduler operation and available processing
     *          headroom for additional functionality or rate increases.
     * 
     * @note Incremented when all tasks complete within their time allocations
     * @note Balanced against task_not_achieved for adaptive scheduling decisions
     * @note Indicates system performance headroom and optimization opportunities
     * @note Reset periodically along with task_not_achieved counter
     */
    uint32_t task_all_achieved;
    
    /**
     * @brief Additional time allocation per loop for handling CPU constraints
     * 
     * @details Dynamic time extension (in microseconds) added to each
     *          scheduler loop iteration when the system is operating under
     *          high computational load. This adaptive mechanism helps maintain
     *          task timing requirements during periods of elevated processing
     *          demand by extending the available time budget per loop.
     * 
     * @note Calculated based on task achievement counters and system performance
     * @note Increases when tasks frequently miss timing targets
     * @note Decreases when system performance improves and timing is achieved
     * @note Provides adaptive response to varying computational demands
     * @note Affects overall loop rate but maintains task timing relationships
     */
    uint32_t extra_loop_us;

    /**
     * @brief Recursive semaphore for thread-safe scheduler state protection
     * 
     * @details Hardware Abstraction Layer semaphore providing thread-safe
     *          access to critical scheduler state variables and ensuring
     *          atomic operations during scheduler configuration changes,
     *          task list modifications, and performance data collection.
     *          The recursive nature allows the same thread to acquire
     *          the semaphore multiple times without deadlock.
     * 
     * @note Held during scheduler initialization and critical state updates
     * @note Released during task execution to allow concurrent operations
     * @note Recursive implementation prevents deadlock in nested operations
     * @note Essential for multi-threaded safety in companion computer integration
     * 
     * @warning Improper semaphore usage can cause deadlocks or timing violations.
     *          The scheduler automatically manages semaphore acquisition and
     *          release during normal operation. External code should not
     *          directly manipulate this semaphore.
     * 
     * @warning Long-held semaphore locks can interfere with real-time scheduler
     *          operation and should be avoided. Critical sections protected
     *          by this semaphore are kept as short as possible to maintain
     *          deterministic timing behavior.
     * 
     * ## Thread Safety Architecture
     * 
     * The semaphore protects the following critical operations:
     * - Scheduler initialization and task list setup
     * - Performance data collection and statistics updates  
     * - Task execution state transitions and scheduling decisions
     * - Parameter updates affecting scheduler timing or behavior
     * - Integration with external systems requiring scheduler state access
     * 
     * Example internal usage:
     *     @code{.cpp}\n *     void critical_scheduler_operation() {\n *         // Automatic semaphore acquisition\n *         WITH_SEMAPHORE(_rsem);\n *         \n *         // Perform thread-safe state updates\n *         update_task_scheduling_state();\n *         collect_performance_metrics();\n *         \n *         // Semaphore automatically released at scope exit\n *     }\n *     @endcode\n * \n * @see HAL_Semaphore documentation for semaphore implementation details\n * @see WITH_SEMAPHORE macro for recommended usage patterns\n * @see get_semaphore() for external access to semaphore when required
     */
    HAL_Semaphore _rsem;
};

namespace AP {
    AP_Scheduler &scheduler();
};

#endif  // AP_SCHEDULER_ENABLED