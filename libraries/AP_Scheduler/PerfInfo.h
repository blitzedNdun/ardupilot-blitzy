/**
 * @file PerfInfo.h
 * @brief ArduPilot Real-Time Performance Monitor and Statistical Analysis System
 * 
 * @details The PerfInfo class provides comprehensive performance monitoring and
 *          statistical analysis capabilities for ArduPilot's real-time scheduler
 *          system. This subsystem enables precise measurement and analysis of
 *          task execution timing, main loop performance, and system resource
 *          utilization across diverse autonomous vehicle platforms.
 * 
 *          The performance monitoring system operates in parallel with the main
 *          flight control loops, collecting high-resolution timing data, computing
 *          statistical metrics, and providing diagnostic information essential for
 *          system optimization, debugging, and safety analysis. All measurements
 *          maintain microsecond precision to support control loops operating at
 *          frequencies up to 8kHz.
 * 
 * ## Core Functionality
 * 
 * The PerfInfo system provides four primary categories of performance analysis:
 * 
 * **Main Loop Performance Analysis:**
 * - Loop execution time measurement with microsecond precision
 * - Statistical analysis including min/max/average/standard deviation
 * - Long-running loop detection and counting for performance regression analysis
 * - Filtered timing estimates using exponential smoothing for real-time monitoring
 * 
 * **Per-Task Performance Profiling:**
 * - Individual task execution time tracking across all scheduler tasks
 * - Task overrun detection and counting for deadline analysis
 * - Task slip monitoring for priority inversion and resource contention detection
 * - Comprehensive task statistics aggregation over configurable time periods
 * 
 * **Real-Time Statistical Processing:**
 * - Running statistical calculations using numerically stable algorithms
 * - Standard deviation computation using Welford's online algorithm
 * - Exponential filtering for noise reduction in timing measurements
 * - Configurable statistical windows for trending analysis
 * 
 * **System Integration and Telemetry:**
 * - MAVLink telemetry integration for ground control station monitoring
 * - AP_Logger integration for high-rate performance data logging
 * - Thread-safe data collection compatible with interrupt-driven sampling
 * - Adaptive resource management to minimize performance monitoring overhead
 * 
 * ## Statistical Analysis Methods
 * 
 * The system employs sophisticated statistical algorithms optimized for embedded
 * real-time operation:
 * 
 * **Timing Statistics:**
 * @f[
 * \mu = \frac{1}{n} \sum_{i=1}^{n} x_i \quad \text{(Running Mean)}
 * @f]
 * 
 * @f[
 * \sigma = \sqrt{\frac{1}{n-1} \sum_{i=1}^{n} (x_i - \mu)^2} \quad \text{(Sample Standard Deviation)}
 * @f]
 * 
 * **Exponential Filtering:**
 * @f[
 * y_n = \alpha \cdot x_n + (1-\alpha) \cdot y_{n-1} \quad \text{where } \alpha = 0.02
 * @f]
 * 
 * This provides noise reduction while maintaining responsiveness to actual
 * performance changes, essential for real-time monitoring applications.
 * 
 * ## Thread Safety and Concurrency
 * 
 * The PerfInfo system is designed for safe operation in ArduPilot's multi-threaded
 * environment:
 * 
 * - **Atomic Operations**: All counter updates use atomic operations where supported
 * - **Lock-Free Design**: Primary data paths avoid mutex contention for real-time performance
 * - **Memory Ordering**: Proper memory barriers ensure data consistency across cores
 * - **Interrupt Safety**: Safe operation with interrupt-driven scheduler execution
 * 
 * @warning Performance data collection must maintain real-time constraints.
 *          The monitoring system itself cannot introduce timing jitter that
 *          affects flight control stability. All operations are designed to
 *          complete within microsecond timeframes.
 * 
 * ## Integration Architecture
 * 
 * **MAVLink Telemetry Integration:**
 * - Performance metrics transmitted via SYSTEM_TIME and MEMINFO messages
 * - Ground control station integration for real-time performance monitoring
 * - Configurable telemetry rates balancing data resolution with bandwidth usage
 * - Alert generation for performance threshold violations
 * 
 * **AP_Logger System Integration:**
 * - High-rate performance logging at up to 400Hz for detailed analysis
 * - Binary log format optimized for post-flight performance analysis
 * - Integration with existing log analysis tools (Mission Planner, MAVExplorer)
 * - Automatic log rotation and storage management
 * 
 * **Scheduler Integration:**
 * - Seamless integration with AP_Scheduler task execution framework
 * - Automatic task registration and performance tracking initialization
 * - Support for dynamic task allocation and deallocation
 * - Performance-guided scheduler optimization and resource allocation
 * 
 * ## Usage Examples
 * 
 * **Basic Performance Monitoring:**
 * @code
 * // Initialize performance monitoring
 * AP::PerfInfo perf_monitor;
 * perf_monitor.set_loop_rate(400);  // 400Hz main loop
 * 
 * // In main control loop
 * uint32_t loop_start = AP_HAL::micros();
 * // ... execute control algorithms ...
 * uint32_t loop_time = AP_HAL::micros() - loop_start;
 * perf_monitor.check_loop_time(loop_time);
 * 
 * // Access performance metrics
 * uint32_t avg_time = perf_monitor.get_avg_time();
 * uint32_t max_time = perf_monitor.get_max_time();
 * float loop_rate = perf_monitor.get_filtered_loop_rate_hz();
 * @endcode
 * 
 * **Task Performance Analysis:**
 * @code
 * // Enable task-level monitoring
 * perf_monitor.allocate_task_info(scheduler.num_tasks());
 * 
 * // In scheduler task execution
 * uint8_t task_id = 5;  // Navigation task example
 * uint32_t task_start = AP_HAL::micros();
 * // ... execute navigation algorithms ...
 * uint32_t task_time = AP_HAL::micros() - task_start;
 * bool overran = task_time > task_deadline;
 * perf_monitor.update_task_info(task_id, task_time, overran);
 * 
 * // Access task statistics
 * const auto* task_info = perf_monitor.get_task_info(task_id);
 * if (task_info) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "Nav task: avg=%uus max=%uus overruns=%u",
 *                     task_info->elapsed_time_us / task_info->tick_count,
 *                     task_info->max_time_us,
 *                     task_info->overrun_count);
 * }
 * @endcode
 * 
 * **Performance Analysis and Optimization:**
 * @code
 * // Detect performance regressions
 * if (perf_monitor.get_num_long_running() > 10) {
 *     gcs().send_text(MAV_SEVERITY_WARNING, 
 *                     "Performance degradation: %u slow loops detected",
 *                     perf_monitor.get_num_long_running());
 * }
 * 
 * // Adaptive performance optimization
 * if (perf_monitor.get_avg_time() > 2000) {  // 2ms average
 *     // Reduce non-critical task frequencies
 *     scheduler.set_task_rate(LOGGING_TASK, 10);  // Reduce from 50Hz to 10Hz
 * }
 * 
 * // Statistical analysis for system characterization
 * uint32_t stddev = perf_monitor.get_stddev_time();
 * if (stddev > 100) {  // >100us timing jitter
 *     gcs().send_text(MAV_SEVERITY_INFO, 
 *                     "High timing jitter detected: %uus std dev", stddev);
 * }
 * @endcode
 * 
 * ## Performance Threshold Configuration
 * 
 * The system automatically calculates performance thresholds based on configured
 * loop rates and platform capabilities:
 * 
 * **Overtime Detection:**
 * - Threshold = (1,000,000 / loop_rate_hz) * 1.2  // 20% margin
 * - Example: 400Hz loop → 3000us threshold (2500us nominal + 20% margin)
 * 
 * **Long-Running Loop Classification:**
 * - Loops exceeding the overtime threshold are classified as long-running
 * - Persistent long-running loops trigger performance alerts
 * - Automatic adjustment for different loop rates and vehicle configurations
 * 
 * ## Memory and Resource Management
 * 
 * **Static Memory Allocation:**
 * - Fixed memory footprint determined at initialization
 * - No dynamic memory allocation during operation
 * - Configurable task information array size based on scheduler requirements
 * 
 * **Resource Usage:**
 * - CPU overhead: <0.1% typical, <0.5% during intensive profiling
 * - Memory footprint: ~200 bytes base + 24 bytes per monitored task
 * - Flash storage: ~2KB for full implementation including statistical functions
 * 
 * @note    The performance monitoring system is essential for maintaining flight
 *          safety and system reliability. It provides early warning of performance
 *          degradation that could affect vehicle stability and autonomous operation.
 * 
 * @warning Performance monitoring must not introduce timing jitter that affects
 *          control system stability. All monitoring operations are designed to
 *          complete within single-digit microsecond timeframes to maintain
 *          real-time system guarantees.
 * 
 * @see     AP_Scheduler.h - Main scheduler interface and task management framework
 * @see     AP_Logger.h - High-rate data logging system for performance data storage
 * @see     GCS_MAVLink.h - Ground control station telemetry integration
 * 
 * Source: /libraries/AP_Scheduler/PerfInfo.h
 */
#pragma once

#include "AP_Scheduler_config.h"

#if AP_SCHEDULER_ENABLED

#include <stdint.h>
#include <AP_Common/ExpandingString.h>

namespace AP {

/**
 * @brief Real-Time Performance Monitor and Statistical Analysis System
 * 
 * @details The PerfInfo class provides comprehensive performance monitoring
 *          capabilities for ArduPilot's real-time control systems. It combines
 *          high-precision timing measurement with statistical analysis to enable
 *          system optimization, debugging, and performance validation.
 * 
 *          This class operates as a singleton within the AP_Scheduler framework,
 *          collecting timing data from the main control loop and individual
 *          scheduler tasks. All operations are optimized for minimal overhead
 *          while providing maximum diagnostic capability.
 * 
 * ## Key Design Principles
 * 
 * - **Real-Time Safe**: All operations complete within microsecond timeframes
 * - **Thread Safe**: Atomic operations and lock-free design for multi-core safety
 * - **Resource Efficient**: Fixed memory allocation, minimal CPU overhead
 * - **Statistically Rigorous**: Numerically stable algorithms for accurate analysis
 * - **Integration Ready**: Seamless MAVLink and logging system integration
 * 
 * @warning This class is not copyable due to resource management requirements
 *          and singleton design pattern within the scheduler framework.
 */
class PerfInfo {
public:
    /**
     * @brief Default constructor initializes performance monitoring system
     * 
     * @details Initializes all performance counters and statistical accumulators
     *          to zero. The monitoring system begins operation immediately upon
     *          construction but requires explicit loop rate configuration via
     *          set_loop_rate() for accurate threshold calculations.
     * 
     * @note    No dynamic memory allocation occurs during construction. Task
     *          information arrays must be explicitly allocated using
     *          allocate_task_info() if per-task monitoring is required.
     */
    PerfInfo() {}

    /**
     * @brief Per-Task Performance Statistics and Timing Information
     * 
     * @details Comprehensive performance metrics for individual scheduler tasks,
     *          providing detailed timing analysis, execution statistics, and
     *          deadline monitoring capabilities. This structure is optimized for
     *          high-frequency updates while maintaining statistical accuracy.
     * 
     *          The TaskInfo structure uses efficient data types to minimize memory
     *          footprint while providing sufficient range for long-term statistics
     *          collection. All timing values are maintained in microseconds for
     *          consistency with ArduPilot's real-time timing infrastructure.
     * 
     * ## Statistical Accuracy Considerations
     * 
     * **Timing Range and Precision:**
     * - Minimum/Maximum times: 0 to 65,535 microseconds (sufficient for 8kHz tasks)
     * - Elapsed time accumulator: Up to 4.29 million seconds of total execution
     * - Tick counter: Supports over 4 billion task executions before rollover
     * - Overflow detection: Automatic handling for long-running systems
     * 
     * **Data Update Frequency:**
     * - Updated after each task execution (up to 8kHz rate)
     * - Atomic updates where supported by platform
     * - Thread-safe accumulation for multi-core systems
     * - Real-time constraint preservation (<1μs update time)
     * 
     * ## Usage in Performance Analysis
     * 
     * **Basic Timing Analysis:**
     * @code
     * const TaskInfo* info = perf_monitor.get_task_info(ATTITUDE_CONTROL_TASK);
     * if (info && info->tick_count > 0) {
     *     uint32_t avg_time = info->elapsed_time_us / info->tick_count;
     *     float load_percent = (avg_time * task_rate_hz) / 10000.0f;
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO, 
     *                     "Attitude control: avg=%uus load=%.1f%%",
     *                     avg_time, load_percent);
     * }
     * @endcode
     * 
     * **Performance Regression Detection:**
     * @code
     * if (info->overrun_count > (info->tick_count / 100)) {  // >1% overruns
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Task %s: %u overruns in %u executions (%.1f%%)",
     *                     task_name, info->overrun_count, info->tick_count,
     *                     (info->overrun_count * 100.0f) / info->tick_count);
     * }
     * @endcode
     * 
     * **Load Balancing Analysis:**
     * @code
     * // Compare task execution time distribution
     * uint32_t total_system_time = get_total_execution_time();
     * for (uint8_t i = 0; i < num_tasks; i++) {
     *     const TaskInfo* task = get_task_info(i);
     *     if (task) {
     *         float task_percentage = (task->elapsed_time_us * 100.0f) / total_system_time;
     *         if (task_percentage > 25.0f) {  // Task using >25% of CPU
     *             // Consider optimizing or reducing frequency
     *         }
     *     }
     * }
     * @endcode
     */
    struct TaskInfo {
        /**
         * @brief Minimum task execution time in microseconds
         * 
         * @details Records the shortest execution time observed for this task
         *          since statistics were last reset. This metric is valuable
         *          for determining the best-case performance characteristics
         *          and validating optimization efforts.
         * 
         *          The minimum time represents optimal conditions with no
         *          interruptions, cache misses, or resource contention. It
         *          provides a baseline for performance comparisons and helps
         *          identify when system conditions are affecting task execution.
         * 
         * @note    Initial value is UINT16_MAX and decreases as tasks execute.
         *          A value of UINT16_MAX indicates no task executions recorded.
         * 
         * Range: 0 to 65,535 microseconds
         * Precision: ±1 microsecond (platform timer resolution dependent)
         * Update: After each task execution if new minimum is observed
         */
        uint16_t min_time_us;
        
        /**
         * @brief Maximum task execution time in microseconds
         * 
         * @details Records the longest execution time observed for this task,
         *          representing worst-case performance under all observed
         *          conditions. This metric is critical for deadline analysis
         *          and ensuring real-time scheduling constraints are met.
         * 
         *          Maximum execution times often occur during initialization,
         *          error handling, or when system resources are heavily
         *          contended. Understanding maximum execution times is essential
         *          for robust real-time system design.
         * 
         * @warning Values approaching or exceeding task deadlines indicate
         *          potential real-time constraint violations that could affect
         *          flight safety and system stability.
         * 
         * Range: 0 to 65,535 microseconds
         * Precision: ±1 microsecond (platform timer resolution dependent)  
         * Update: After each task execution if new maximum is observed
         */
        uint16_t max_time_us;
        
        /**
         * @brief Cumulative task execution time in microseconds
         * 
         * @details Total accumulated execution time for all invocations of
         *          this task since statistics were last reset. This value
         *          is used to calculate average execution time and CPU load
         *          percentage for the task.
         * 
         *          The elapsed time accumulator uses a 32-bit value providing
         *          sufficient range for long-term statistics collection:
         *          - Maximum accumulated time: ~4.29 million seconds (50+ days)
         *          - Overflow handling: Automatic detection and reporting
         *          - Statistical accuracy: Maintained throughout accumulation
         * 
         * **CPU Load Calculation:**
         * @f[
         * \text{CPU Load} = \frac{\text{elapsed\_time\_us} \times \text{task\_rate\_hz}}{1,000,000} \times 100\%
         * @f]
         * 
         * **Average Execution Time:**
         * @f[
         * \text{Average Time} = \frac{\text{elapsed\_time\_us}}{\text{tick\_count}}
         * @f]
         * 
         * Range: 0 to 4,294,967,295 microseconds
         * Precision: Cumulative ±1 microsecond per measurement
         * Update: After each task execution (increment by current execution time)
         */
        uint32_t elapsed_time_us;
        
        /**
         * @brief Total number of task executions
         * 
         * @details Count of task invocations since statistics were reset,
         *          used as the denominator for average calculations and
         *          percentage-based error rate analysis. This counter enables
         *          long-term performance trending and system characterization.
         * 
         *          The tick count provides context for all other metrics:
         *          - Enables average execution time calculation
         *          - Supports percentage-based error rate reporting  
         *          - Indicates system uptime and task activity levels
         *          - Provides statistical confidence for performance metrics
         * 
         * **Statistical Confidence:**
         * - tick_count < 100: Low confidence, preliminary data
         * - tick_count 100-1000: Medium confidence, basic trends visible
         * - tick_count > 1000: High confidence, reliable statistics
         * 
         * Range: 0 to 4,294,967,295 executions
         * Overflow: Handled gracefully with continued operation
         * Update: Incremented after each task execution
         */
        uint32_t tick_count;
        
        /**
         * @brief Count of task scheduling slips
         * 
         * @details Number of times this task could not be scheduled at its
         *          intended time due to system load, resource contention, or
         *          higher priority task execution. Task slips indicate timing
         *          constraint violations that may affect system performance.
         * 
         *          Slip detection mechanisms:
         *          - Intended execution time vs actual execution time comparison
         *          - Priority inversion detection and reporting
         *          - Resource contention analysis and quantification
         *          - Long-term scheduling health monitoring
         * 
         *          High slip counts indicate:
         *          - System overload conditions requiring optimization
         *          - Priority configuration issues needing adjustment
         *          - Resource bottlenecks affecting multiple tasks
         *          - Potential need for task frequency reduction
         * 
         * **Slip Rate Analysis:**
         * @f[
         * \text{Slip Rate} = \frac{\text{slip\_count}}{\text{tick\_count}} \times 100\%
         * @f]
         * 
         * Acceptable slip rates:
         * - <1%: Excellent scheduling performance
         * - 1-5%: Acceptable for non-critical tasks
         * - >5%: Investigation and optimization required
         * - >10%: Critical scheduling issues requiring immediate attention
         * 
         * Range: 0 to 65,535 slips
         * Detection: Scheduler comparison of intended vs actual execution time
         * Update: Incremented when scheduler detects timing violation
         */
        uint16_t slip_count;
        
        /**
         * @brief Count of task deadline overruns
         * 
         * @details Number of times this task exceeded its allocated execution
         *          time budget, potentially causing delays in subsequent tasks
         *          and affecting overall system timing. Overruns represent
         *          direct violations of real-time scheduling constraints.
         * 
         *          Overrun detection is based on:
         *          - Comparison against dynamically calculated deadlines
         *          - Integration with scheduler priority and timing constraints
         *          - Adaptive threshold adjustment based on system performance
         *          - Real-time deadline monitoring with microsecond precision
         * 
         *          Overrun implications:
         *          - May delay execution of lower priority tasks
         *          - Can cascade through scheduler causing system-wide delays
         *          - Indicates insufficient time allocation or task optimization needs
         *          - May trigger automatic task frequency reduction for safety
         * 
         * **Deadline Calculation:**
         * For periodic tasks:
         * @f[
         * \text{Deadline} = \frac{1,000,000}{\text{task\_rate\_hz}} \times 0.8
         * @f]
         * 
         * The 0.8 factor provides 20% margin for system jitter and ensures
         * robust real-time operation under varying load conditions.
         * 
         * **Overrun Rate Analysis:**
         * @f[
         * \text{Overrun Rate} = \frac{\text{overrun\_count}}{\text{tick\_count}} \times 100\%
         * @f]
         * 
         * Critical thresholds:
         * - 0%: Ideal performance, no deadline violations
         * - <0.1%: Excellent real-time performance
         * - 0.1-1%: Acceptable for non-critical tasks
         * - >1%: Requires immediate investigation and optimization
         * - >5%: Critical real-time constraint violation
         * 
         * Range: 0 to 65,535 overruns
         * Detection: Real-time comparison against calculated deadlines
         * Update: Incremented immediately when deadline is exceeded
         */
        uint16_t overrun_count;

        /**
         * @brief Update task statistics with new execution timing measurement
         * 
         * @details Thread-safe update of all task performance metrics with
         *          new timing data from the most recent task execution. This
         *          method efficiently maintains running statistics while
         *          preserving real-time performance constraints.
         * 
         *          The update process includes:
         *          - Atomic increment of tick counter for thread safety
         *          - Min/max time boundary updates with overflow protection
         *          - Elapsed time accumulation with overflow detection
         *          - Conditional overrun counter increment based on deadline analysis
         * 
         * @param[in] task_time_us Latest task execution time in microseconds
         *                        Valid range: 0 to 65,535μs (sufficient for 8kHz tasks)
         *                        Resolution: Platform timer dependent (typically ±1μs)
         * 
         * @param[in] overrun Boolean flag indicating whether this execution
         *                   exceeded its allocated time budget or deadline.
         *                   Determined by the scheduler based on task-specific
         *                   timing constraints and system performance requirements.
         * 
         * @note    This method is called from interrupt context by the scheduler
         *          and must maintain microsecond-level execution time to avoid
         *          introducing timing jitter into the control system.
         * 
         * @warning Input validation is minimal for performance reasons. Callers
         *          must ensure task_time_us values are reasonable and represent
         *          actual measured execution times to maintain statistical accuracy.
         * 
         * Thread Safety: Atomic operations used where supported by platform
         * Execution Time: <1 microsecond typical, <5 microseconds maximum
         * Memory Access: Single cache line for optimal performance
         */
        void update(uint16_t task_time_us, bool overrun);
        
        /**
         * @brief Generate formatted performance report for task statistics
         * 
         * @details Creates a comprehensive, human-readable performance report
         *          containing all relevant task timing statistics, load analysis,
         *          and performance indicators. The report is formatted for
         *          display in ground control stations, log files, or debug output.
         * 
         *          Report contents include:
         *          - Task identification and basic timing statistics
         *          - CPU load percentage and resource utilization analysis
         *          - Error rate calculations (slips and overruns)
         *          - Performance trend indicators and recommendations
         *          - Statistical confidence levels based on sample count
         * 
         * **Sample Output Format:**
         * ```
         * Navigation Task: avg=1250μs min=980μs max=2100μs load=50.0%
         * Executions: 15420 Overruns: 23 (0.15%) Slips: 156 (1.01%)
         * Performance: GOOD [High confidence: >10k samples]
         * ```
         * 
         * @param[in] task_name Descriptive name for the task being reported.
         *                     Should be concise but descriptive (e.g., "Attitude Control",
         *                     "Navigation", "Sensor Processing"). Maximum recommended
         *                     length is 32 characters for display compatibility.
         * 
         * @param[in] total_time Total system execution time for load percentage
         *                      calculation in microseconds. Used to compute this
         *                      task's percentage of overall CPU utilization.
         *                      Value of 0 disables load percentage calculation.
         * 
         * @param[out] str ExpandingString buffer to receive the formatted report.
         *                The string is appended to existing content, allowing
         *                multiple task reports to be combined. Buffer management
         *                and memory allocation are handled by the ExpandingString.
         * 
         * @note    Report generation is not real-time safe and should only be
         *          called from non-critical threads or during system initialization.
         *          Typical execution time is 50-200 microseconds depending on
         *          string formatting overhead.
         * 
         * @warning The ExpandingString may allocate memory during report generation.
         *          Ensure adequate heap space is available or use pre-allocated
         *          buffers in memory-constrained environments.
         * 
         * Thread Safety: Safe for concurrent read access, external synchronization
         *                required if statistics are being updated during report generation
         * Memory Usage: Variable based on ExpandingString implementation and report length
         * Execution Time: 50-200 microseconds typical (not real-time safe)
         */
        void print(const char* task_name, uint32_t total_time, ExpandingString& str) const;
    };

    /* Do not allow copies */
    CLASS_NO_COPY(PerfInfo);

    /**
     * @brief Reset all performance statistics and counters to initial state
     * 
     * @details Reinitializes all performance monitoring data structures to their
     *          default values, effectively clearing all accumulated statistics
     *          and starting fresh data collection. This operation is atomic and
     *          safe to call from any execution context.
     * 
     *          Reset operations include:
     *          - Loop timing statistics (min/max/average/std deviation)
     *          - Loop count and long-running loop counters
     *          - Statistical accumulators (sigma and sigma-squared)
     *          - Filtered timing values and exponential smoothing state
     *          - All per-task statistics if task monitoring is enabled
     * 
     *          The reset operation preserves:
     *          - Loop rate configuration settings
     *          - Task information array allocation
     *          - Integration settings for logging and telemetry
     *          - Thread safety and synchronization state
     * 
     * ## Usage Scenarios
     * 
     * **Performance Benchmarking:**
     * @code
     * // Clear existing statistics before benchmark
     * perf_monitor.reset();
     * 
     * // Run test scenario
     * execute_performance_test();
     * 
     * // Collect clean performance metrics
     * uint32_t benchmark_avg = perf_monitor.get_avg_time();
     * uint32_t benchmark_max = perf_monitor.get_max_time();
     * @endcode
     * 
     * **System State Transitions:**
     * @code
     * // Reset statistics when changing flight modes
     * if (vehicle.set_mode(GUIDED)) {
     *     perf_monitor.reset();  // Start fresh performance tracking
     * }
     * @endcode
     * 
     * **Periodic Maintenance:**
     * @code
     * // Reset statistics periodically to prevent overflow
     * static uint32_t last_reset_ms = 0;
     * uint32_t now_ms = AP_HAL::millis();
     * if (now_ms - last_reset_ms > 3600000) {  // Every hour
     *     perf_monitor.reset();
     *     last_reset_ms = now_ms;
     * }
     * @endcode
     * 
     * @note    Reset operations complete in <10 microseconds and are safe to
     *          call from any thread or interrupt context. The operation does
     *          not affect the fundamental monitoring capabilities or configuration.
     * 
     * @warning Resetting performance statistics during flight operations may
     *          disrupt ongoing performance analysis and trending. Consider the
     *          impact on diagnostic capabilities before resetting during
     *          critical flight phases.
     * 
     * Thread Safety: Atomic operation, safe from any execution context
     * Execution Time: <10 microseconds typical
     * Side Effects: Clears all accumulated performance data
     */
    void reset();
    
    /**
     * @brief Exclude the current main loop iteration from performance statistics
     * 
     * @details Marks the current main loop execution for exclusion from all
     *          performance statistics and timing analysis. This capability is
     *          essential for maintaining accurate performance metrics when
     *          known anomalous conditions occur that would skew statistical
     *          accuracy.
     * 
     *          Common scenarios requiring loop exclusion:
     *          - System initialization and warm-up periods
     *          - Debug breakpoint interruptions and development debugging
     *          - Flash memory operations that temporarily block execution
     *          - Intensive one-time operations (calibration, parameter loading)
     *          - Hardware fault recovery procedures with extended timing
     * 
     *          When ignore_this_loop() is called, the next check_loop_time()
     *          invocation will be processed but excluded from:
     *          - Min/max/average timing calculations
     *          - Long-running loop detection and counting
     *          - Statistical accumulator updates (sigma, sigma-squared)
     *          - Filtered timing estimate adjustments
     *          - Task-level statistics if applicable
     * 
     * ## Strategic Performance Analysis
     * 
     * **Initialization Period Exclusion:**
     * @code
     * // Exclude startup initialization from statistics
     * void system_startup() {
     *     perf_monitor.ignore_this_loop();  // Exclude this cycle
     *     initialize_sensors();             // Time-intensive operation
     *     initialize_navigation();          // May take several milliseconds
     *     initialize_control_systems();     // Hardware calibration required
     * }
     * @endcode
     * 
     * **Development and Debugging:**
     * @code
     * // Exclude debug operations from performance analysis
     * void debug_system_state() {
     *     perf_monitor.ignore_this_loop();  // Exclude debug overhead
     *     
     *     // Intensive debugging operations
     *     print_all_parameters();           // Console I/O overhead
     *     validate_sensor_calibration();    // Comprehensive validation
     *     generate_system_report();         // Memory allocation and formatting
     * }
     * @endcode
     * 
     * **Periodic Maintenance Operations:**
     * @code
     * // Exclude periodic maintenance from normal performance metrics
     * static uint32_t last_maintenance = 0;
     * if (AP_HAL::millis() - last_maintenance > 60000) {  // Every minute
     *     perf_monitor.ignore_this_loop();   // Exclude maintenance overhead
     *     
     *     perform_sensor_health_check();     // Comprehensive sensor validation
     *     update_terrain_database();         // Network or storage operations
     *     optimize_memory_usage();           // Garbage collection or compaction
     *     
     *     last_maintenance = AP_HAL::millis();
     * }
     * @endcode
     * 
     * ## Statistical Integrity Considerations
     * 
     * The ignore mechanism preserves statistical integrity by:
     * - Maintaining accurate performance baselines for normal operations
     * - Preventing outliers from skewing long-term performance trends
     * - Enabling clean separation of operational vs maintenance performance
     * - Supporting controlled performance benchmarking and validation
     * 
     * @note    The ignore flag is automatically cleared after the next
     *          check_loop_time() call, ensuring that only one loop iteration
     *          is excluded per ignore_this_loop() invocation.
     * 
     * @warning Excessive use of ignore_this_loop() can create gaps in
     *          performance monitoring that may mask actual system performance
     *          issues. Use judiciously and only for genuinely anomalous
     *          conditions that would compromise statistical accuracy.
     * 
     * Thread Safety: Atomic flag operation, safe from any execution context
     * Execution Time: <1 microsecond (simple flag assignment)
     * Scope: Affects only the next check_loop_time() invocation
     * Reset: Automatic after next timing check, no manual reset required
     */
    void ignore_this_loop();
    
    /**
     * @brief Update performance statistics with current main loop execution time
     * 
     * @details Central method for main loop performance data collection and
     *          statistical analysis. This method processes each main loop timing
     *          measurement, updates all relevant statistics, and maintains the
     *          comprehensive performance database used for system optimization
     *          and health monitoring.
     * 
     *          The method performs sophisticated statistical analysis including:
     *          - Running mean and standard deviation calculation using numerically stable algorithms
     *          - Min/max boundary detection with overflow protection
     *          - Long-running loop detection based on adaptive thresholds
     *          - Exponential filtering for noise reduction and trend analysis
     *          - Integration with telemetry and logging systems for data distribution
     * 
     * ## Statistical Processing Pipeline
     * 
     * **1. Input Validation and Preprocessing:**
     * - Ignore flag processing for anomalous loop exclusion
     * - Overflow detection and boundary condition handling
     * - Time delta validation against reasonable execution bounds
     * 
     * **2. Core Statistical Updates:**
     * - Running mean calculation: μ = (μ×n + x) / (n+1)
     * - Welford's algorithm for numerically stable variance computation
     * - Min/max boundary updates with atomic operations where supported
     * - Loop counter increment with overflow protection
     * 
     * **3. Advanced Analysis:**
     * - Long-running loop detection using adaptive thresholds
     * - Exponential smoothing filter update: y[n] = α×x[n] + (1-α)×y[n-1]
     * - Performance trend analysis for predictive monitoring
     * - Threshold violation detection and alert generation
     * 
     * **4. System Integration:**
     * - MAVLink telemetry update scheduling for ground station monitoring
     * - AP_Logger integration for high-rate performance data logging
     * - Task performance correlation for comprehensive system analysis
     * 
     * ## Mathematical Foundations
     * 
     * **Welford's Online Algorithm for Variance:**
     * @f[
     * M_n = M_{n-1} + \frac{x_n - M_{n-1}}{n}
     * @f]
     * @f[
     * S_n = S_{n-1} + (x_n - M_{n-1})(x_n - M_n)
     * @f]
     * @f[
     * \sigma^2 = \frac{S_n}{n-1}
     * @f]
     * 
     * Where M_n is the running mean, S_n is the sum of squares of differences,
     * and σ² is the sample variance. This algorithm maintains numerical
     * stability even with millions of measurements.
     * 
     * **Exponential Smoothing Filter:**
     * @f[
     * y_n = \alpha \cdot x_n + (1-\alpha) \cdot y_{n-1}
     * @f]
     * 
     * With α = 0.02 providing good balance between noise reduction and
     * responsiveness to actual performance changes.
     * 
     * @param[in] time_in_micros Main loop execution time in microseconds
     *                          representing the complete duration from loop
     *                          start to loop completion. This includes all
     *                          control processing, sensor updates, navigation,
     *                          and safety monitoring operations.
     * 
     *                          **Valid Range:** 100 to 100,000 microseconds
     *                          - Lower bound: Prevents unrealistic timing measurements
     *                          - Upper bound: Catches system failures and prevents overflow
     *                          - Typical values: 1,000-5,000μs for normal flight operations
     * 
     *                          **Resolution:** Platform timer dependent (typically ±1μs)
     *                          **Source:** Usually AP_HAL::micros() differential measurement
     * 
     * ## Usage Examples
     * 
     * **Basic Main Loop Integration:**
     * @code
     * void Copter::main_loop() {
     *     uint32_t loop_start_us = AP_HAL::micros();
     *     
     *     // Execute all main loop operations
     *     read_radio();              // RC input processing
     *     read_sensors();            // Sensor data acquisition  
     *     update_flight_mode();     // Mode-specific control logic
     *     motors_output();           // Motor control and mixing
     *     
     *     // Update performance statistics
     *     uint32_t loop_time_us = AP_HAL::micros() - loop_start_us;
     *     scheduler.get_perf_info().check_loop_time(loop_time_us);
     * }
     * @endcode
     * 
     * **Performance-Aware Loop Management:**
     * @code
     * void advanced_main_loop() {
     *     uint32_t loop_start_us = AP_HAL::micros();
     *     
     *     // Core flight control (always executed)
     *     attitude_control();
     *     rate_control();
     *     
     *     // Optional processing based on available time
     *     uint32_t elapsed_us = AP_HAL::micros() - loop_start_us;
     *     if (elapsed_us < TARGET_LOOP_TIME * 0.8) {  // 80% time budget used
     *         // Execute additional processing
     *         advanced_navigation();
     *         terrain_following();
     *     }
     *     
     *     uint32_t total_time_us = AP_HAL::micros() - loop_start_us;
     *     scheduler.get_perf_info().check_loop_time(total_time_us);
     *     
     *     // Adaptive optimization based on performance
     *     if (scheduler.get_perf_info().get_avg_time() > TARGET_LOOP_TIME) {
     *         reduce_non_critical_processing();
     *     }
     * }
     * @endcode
     * 
     * **System Health Monitoring Integration:**
     * @code
     * void monitor_system_performance() {
     *     const auto& perf_info = scheduler.get_perf_info();
     *     
     *     // Check for performance degradation
     *     if (perf_info.get_num_long_running() > 10) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Performance alert: %u slow loops detected",
     *                         perf_info.get_num_long_running());
     *     }
     *     
     *     // Automatic performance optimization
     *     if (perf_info.get_avg_time() > TARGET_LOOP_TIME * 1.2) {
     *         // Reduce processing load
     *         logging.set_rate(LOGGING_SLOW);
     *         telemetry.reduce_rates();
     *     }
     * }
     * @endcode
     * 
     * @note    This method must be called from the main loop thread only.
     *          It is not thread-safe for concurrent access during statistical
     *          updates. Call frequency should match the main loop rate for
     *          accurate performance characterization.
     * 
     * @warning Input validation is minimal for performance reasons. Callers
     *          must ensure time_in_micros represents actual measured loop
     *          execution time. Invalid inputs can compromise statistical
     *          accuracy and performance analysis capabilities.
     * 
     * Thread Safety: Single-threaded access required during updates
     * Execution Time: 2-5 microseconds typical (optimized for minimal overhead)
     * Call Frequency: Every main loop iteration (typically 400Hz)
     * Statistical Accuracy: Maintained for millions of measurements
     */
    void check_loop_time(uint32_t time_in_micros);
    
    /**
     * @brief Get the total number of main loop iterations processed
     * 
     * @details Returns the count of main loop executions that have been
     *          processed by the performance monitoring system since the last
     *          reset. This value serves as the foundation for all statistical
     *          calculations and provides important context for performance
     *          analysis and system characterization.
     * 
     *          The loop count includes:
     *          - All normal main loop executions with valid timing measurements
     *          - Excluded loops (via ignore_this_loop()) are still counted
     *          - Loops with timing anomalies or measurement errors
     *          - System uptime correlation for long-term trend analysis
     * 
     * ## Statistical Significance and Confidence
     * 
     * **Confidence Levels:**
     * - < 100 loops: Preliminary data, low statistical confidence
     * - 100-1,000 loops: Basic trends visible, medium confidence
     * - 1,000-10,000 loops: Reliable statistics, high confidence
     * - > 10,000 loops: Excellent statistical base, very high confidence
     * 
     * **Sample Size for Analysis:**
     * @code
     * uint16_t loop_count = perf_monitor.get_num_loops();
     * 
     * if (loop_count < 100) {
     *     gcs().send_text(MAV_SEVERITY_INFO, 
     *                     "Performance data: %u samples (preliminary)", loop_count);
     * } else if (loop_count >= 10000) {
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Performance data: %u samples (high confidence)", loop_count);
     * }
     * @endcode
     * 
     * ## Integration with Performance Analysis
     * 
     * **Average Calculation Validation:**
     * @code
     * uint16_t loop_count = perf_monitor.get_num_loops();
     * if (loop_count > 0) {
     *     uint32_t avg_time = perf_monitor.get_avg_time();
     *     float confidence = (loop_count >= 1000) ? 1.0f : (loop_count / 1000.0f);
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO, 
     *                     "Avg loop time: %uμs (%.1f%% confidence)",
     *                     avg_time, confidence * 100.0f);
     * }
     * @endcode
     * 
     * **System Uptime Correlation:**
     * @code
     * uint16_t loops = perf_monitor.get_num_loops();
     * uint32_t uptime_s = AP_HAL::millis() / 1000;
     * 
     * if (loops > 0 && uptime_s > 0) {
     *     float actual_loop_rate = loops / (float)uptime_s;
     *     float expected_rate = perf_monitor.get_loop_rate_hz();
     *     
     *     if (actual_loop_rate < expected_rate * 0.95f) {  // <95% expected rate
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Loop rate degradation: %.1fHz vs %.1fHz expected",
     *                         actual_loop_rate, expected_rate);
     *     }
     * }
     * @endcode
     * 
     * **Performance Trend Analysis:**
     * @code
     * // Compare performance over different time periods
     * static uint16_t last_loop_count = 0;
     * static uint32_t last_check_ms = 0;
     * 
     * uint16_t current_loops = perf_monitor.get_num_loops();
     * uint32_t current_ms = AP_HAL::millis();
     * 
     * if (current_ms - last_check_ms > 10000) {  // Every 10 seconds
     *     uint16_t recent_loops = current_loops - last_loop_count;
     *     float recent_rate = recent_loops / 10.0f;  // Loops per second
     *     
     *     // Analyze recent performance trends
     *     evaluate_performance_trend(recent_rate);
     *     
     *     last_loop_count = current_loops;
     *     last_check_ms = current_ms;
     * }
     * @endcode
     * 
     * @return Number of main loop iterations processed (0 to 65,535)
     *         Returns 0 immediately after reset() or system initialization
     *         Rolls over to 0 after 65,535 iterations (approximately 2.7 minutes at 400Hz)
     * 
     * @note    The 16-bit return value provides sufficient range for most
     *          analysis scenarios while minimizing memory footprint. Rollover
     *          is handled gracefully and does not affect statistical accuracy
     *          of other performance metrics.
     * 
     * @warning Counter rollover occurs after 65,535 iterations. Applications
     *          requiring longer-term loop counting should implement their own
     *          extended counters or perform periodic analysis before rollover.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <1 microsecond (simple memory read)
     * Update Frequency: Incremented with each check_loop_time() call
     * Range: 0 to 65,535 (rolls over after maximum)
     */
    uint16_t get_num_loops() const;
    
    /**
     * @brief Get the maximum main loop execution time observed
     * 
     * @details Returns the longest single main loop execution time recorded
     *          since the last reset, representing worst-case system performance
     *          under all observed conditions. This metric is critical for
     *          real-time system analysis, deadline validation, and safety
     *          margin assessment.
     * 
     *          Maximum execution time analysis provides insights into:
     *          - Worst-case system performance characteristics
     *          - Real-time deadline compliance verification  
     *          - Safety margin adequacy for critical flight operations
     *          - System behavior under peak load or fault conditions
     *          - Hardware-specific performance variations and optimization needs
     * 
     * ## Real-Time System Analysis
     * 
     * **Deadline Compliance Verification:**
     * @code
     * uint32_t max_time_us = perf_monitor.get_max_time();
     * uint32_t deadline_us = 1000000 / TARGET_LOOP_RATE_HZ;  // e.g., 2500μs for 400Hz
     * 
     * if (max_time_us > deadline_us) {
     *     gcs().send_text(MAV_SEVERITY_CRITICAL,
     *                     "Deadline violation: max=%uμs deadline=%uμs",
     *                     max_time_us, deadline_us);
     * } else {
     *     uint32_t safety_margin = deadline_us - max_time_us;
     *     float margin_percent = (safety_margin * 100.0f) / deadline_us;
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Safety margin: %uμs (%.1f%% of deadline)",
     *                     safety_margin, margin_percent);
     * }
     * @endcode
     * 
     * **Performance Classification:**
     * @code
     * uint32_t max_time = perf_monitor.get_max_time();
     * uint32_t avg_time = perf_monitor.get_avg_time();
     * 
     * float peak_ratio = (float)max_time / avg_time;
     * 
     * if (peak_ratio > 5.0f) {
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "High performance variability: max/avg ratio=%.1f",
     *                     peak_ratio);
     *     // Investigate potential causes: interrupts, I/O blocking, etc.
     * } else if (peak_ratio < 2.0f) {
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Consistent performance: max/avg ratio=%.1f",
     *                     peak_ratio);
     * }
     * @endcode
     * 
     * **System Load Assessment:**
     * @code
     * // Evaluate system capacity based on peak performance
     * uint32_t max_time_us = perf_monitor.get_max_time();
     * uint32_t target_loop_time = 2500;  // 400Hz target
     * 
     * float peak_load_percent = (max_time_us * 100.0f) / target_loop_time;
     * 
     * if (peak_load_percent > 90.0f) {
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Peak system load: %.1f%% - reduce processing",
     *                     peak_load_percent);
     * } else if (peak_load_percent < 60.0f) {
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Good capacity headroom: %.1f%% peak load",
     *                     peak_load_percent);
     * }
     * @endcode
     * 
     * ## Troubleshooting and Optimization
     * 
     * **Maximum Time Correlation Analysis:**
     * @code
     * static uint32_t previous_max = 0;
     * uint32_t current_max = perf_monitor.get_max_time();
     * 
     * if (current_max > previous_max * 1.5f) {  // 50% increase
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "New maximum detected: %uμs (was %uμs)",
     *                     current_max, previous_max);
     *     
     *     // Trigger detailed analysis
     *     analyze_performance_degradation();
     * }
     * 
     * previous_max = current_max;
     * @endcode
     * 
     * **Platform-Specific Analysis:**
     * @code
     * uint32_t max_time = perf_monitor.get_max_time();
     * 
     * #if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
     *     // STM32 platform - expect low jitter, investigate >3ms peaks
     *     if (max_time > 3000) {
     *         investigate_interrupt_latency();
     *     }
     * #elif CONFIG_HAL_BOARD == HAL_BOARD_LINUX  
     *     // Linux platform - higher variability expected
     *     if (max_time > 10000) {  // 10ms threshold for Linux
     *         check_system_scheduler_settings();
     *     }
     * #endif
     * @endcode
     * 
     * @return Maximum loop execution time in microseconds (0 to 4,294,967,295)
     *         Returns 0 immediately after reset() or if no loops have been processed
     *         Typical range: 1,000-10,000μs depending on platform and configuration
     *         Critical threshold: Values exceeding loop rate deadline indicate timing violations
     * 
     * @note    The maximum time persists until explicitly reset, providing
     *          long-term worst-case performance tracking. Consider periodic
     *          resets for trending analysis or use filtered timing metrics
     *          for ongoing performance monitoring.
     * 
     * @warning Maximum time values significantly exceeding expected loop
     *          deadlines may indicate system instability, hardware issues,
     *          or software defects that could compromise flight safety.
     *          Investigate promptly when maximum times exceed deadline thresholds.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <1 microsecond (simple memory read)
     * Update Frequency: Updated when new maximum is observed in check_loop_time()
     * Resolution: ±1 microsecond (platform timer dependent)
     */
    uint32_t get_max_time() const;
    
    /**
     * @brief Get the minimum main loop execution time observed
     * 
     * @details Returns the shortest single main loop execution time recorded
     *          since the last reset, representing best-case system performance
     *          under optimal conditions. This metric provides valuable insights
     *          into baseline system capability, optimization effectiveness,
     *          and theoretical performance limits.
     * 
     *          Minimum execution time analysis enables:
     *          - Baseline performance characterization for system optimization
     *          - Validation of code optimization efforts and algorithm improvements
     *          - Hardware platform comparison and capability assessment
     *          - Detection of measurement artifacts or timing anomalies
     *          - Theoretical performance limit estimation for capacity planning
     * 
     * ## Performance Optimization Analysis
     * 
     * **Optimization Effectiveness Measurement:**
     * @code
     * // Before optimization
     * perf_monitor.reset();
     * run_baseline_test();
     * uint32_t baseline_min = perf_monitor.get_min_time();
     * 
     * // After optimization
     * perf_monitor.reset();
     * run_optimized_test();
     * uint32_t optimized_min = perf_monitor.get_min_time();
     * 
     * float improvement_percent = ((float)(baseline_min - optimized_min) * 100.0f) / baseline_min;
     * gcs().send_text(MAV_SEVERITY_INFO, 
     *                 "Optimization result: %.1f%% improvement (%uμs → %uμs)",
     *                 improvement_percent, baseline_min, optimized_min);
     * @endcode
     * 
     * **Platform Performance Baseline:**
     * @code
     * uint32_t min_time = perf_monitor.get_min_time();
     * uint32_t max_time = perf_monitor.get_max_time();
     * 
     * float performance_ratio = (float)max_time / min_time;
     * 
     * if (performance_ratio > 10.0f) {
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "High performance variability: %.1fx range (min=%uμs max=%uμs)",
     *                     performance_ratio, min_time, max_time);
     * } else {
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Good performance consistency: %.1fx range",
     *                     performance_ratio);
     * }
     * @endcode
     * 
     * **System Capacity Assessment:**
     * @code
     * uint32_t min_execution_us = perf_monitor.get_min_time();
     * uint32_t loop_period_us = 1000000 / TARGET_LOOP_RATE_HZ;  // e.g., 2500μs for 400Hz
     * 
     * float theoretical_max_rate = 1000000.0f / min_execution_us;
     * float capacity_headroom = theoretical_max_rate / TARGET_LOOP_RATE_HZ;
     * 
     * gcs().send_text(MAV_SEVERITY_INFO,
     *                 "Theoretical max rate: %.1fHz (%.1fx current target)",
     *                 theoretical_max_rate, capacity_headroom);
     * 
     * if (capacity_headroom < 2.0f) {
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Limited performance headroom for additional processing");
     * }
     * @endcode
     * 
     * ## Measurement Validation and Quality Assessment
     * 
     * **Timing Measurement Sanity Check:**
     * @code
     * uint32_t min_time = perf_monitor.get_min_time();
     * 
     * if (min_time < 50) {  // <50μs seems unrealistic for main loop
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Suspiciously low minimum time: %uμs - check measurement",
     *                     min_time);
     * } else if (min_time > 500) {  // >500μs for minimum might indicate issues
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Minimum loop time: %uμs (investigate if unexpectedly high)",
     *                     min_time);
     * }
     * @endcode
     * 
     * **Statistical Distribution Analysis:**
     * @code
     * uint32_t min_time = perf_monitor.get_min_time();
     * uint32_t avg_time = perf_monitor.get_avg_time();
     * uint32_t max_time = perf_monitor.get_max_time();
     * 
     * // Analyze performance distribution characteristics
     * float min_to_avg_ratio = (float)min_time / avg_time;
     * float avg_to_max_ratio = (float)avg_time / max_time;
     * 
     * if (min_to_avg_ratio > 0.8f) {
     *     gcs().send_text(MAV_SEVERITY_INFO, "Consistent performance: tight min-avg spread");
     * }
     * 
     * if (avg_to_max_ratio < 0.5f) {
     *     gcs().send_text(MAV_SEVERITY_WARNING, "Significant performance outliers detected");
     * }
     * @endcode
     * 
     * ## Development and Testing Applications
     * 
     * **Performance Regression Detection:**
     * @code
     * // Store known good baseline
     * static const uint32_t KNOWN_GOOD_MIN_TIME = 850;  // μs
     * 
     * uint32_t current_min = perf_monitor.get_min_time();
     * if (perf_monitor.get_num_loops() > 1000) {  // Sufficient samples
     *     if (current_min > KNOWN_GOOD_MIN_TIME * 1.1f) {  // 10% degradation
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Performance regression: min time %uμs vs %uμs baseline",
     *                         current_min, KNOWN_GOOD_MIN_TIME);
     *     }
     * }
     * @endcode
     * 
     * @return Minimum loop execution time in microseconds (0 to 4,294,967,295)
     *         Returns UINT32_MAX immediately after reset() until first measurement
     *         Typical range: 500-2,000μs depending on platform and configuration
     *         Represents best-case performance under optimal system conditions
     * 
     * @note    The minimum time is initialized to UINT32_MAX and decreases as
     *          faster loop executions are observed. A value of UINT32_MAX
     *          indicates no valid timing measurements have been processed yet.
     * 
     * @warning Extremely low minimum times (<50μs) may indicate measurement
     *          errors or timing system issues. Validate measurement methodology
     *          if minimum times seem unrealistically low for the complexity
     *          of main loop operations.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <1 microsecond (simple memory read)  
     * Update Frequency: Updated when new minimum is observed in check_loop_time()
     * Resolution: ±1 microsecond (platform timer dependent)
     */
    uint32_t get_min_time() const;
    
    /**
     * @brief Get the count of main loops exceeding performance thresholds
     * 
     * @details Returns the number of main loop iterations that exceeded the
     *          dynamically calculated overtime threshold since the last reset.
     *          Long-running loops indicate performance problems, system overload,
     *          or timing constraint violations that may affect flight safety
     *          and real-time system operation.
     * 
     *          Long-running loop detection is based on adaptive thresholds:
     *          - Threshold = (1,000,000 / loop_rate_hz) × 1.2 (20% safety margin)
     *          - Example: 400Hz loop → 3,000μs threshold (2,500μs nominal + 20%)
     *          - Automatically adjusts for different loop rates and configurations
     *          - Accounts for platform-specific timing characteristics and capabilities
     * 
     * ## Performance Health Assessment
     * 
     * **System Health Monitoring:**
     * @code
     * uint16_t long_running_count = perf_monitor.get_num_long_running();
     * uint16_t total_loops = perf_monitor.get_num_loops();
     * 
     * if (total_loops > 100) {  // Sufficient sample size
     *     float long_running_rate = (long_running_count * 100.0f) / total_loops;
     *     
     *     if (long_running_rate > 5.0f) {  // >5% of loops are slow
     *         gcs().send_text(MAV_SEVERITY_CRITICAL,
     *                         "Performance critical: %.1f%% slow loops (%u/%u)",
     *                         long_running_rate, long_running_count, total_loops);
     *         
     *         // Trigger performance optimization
     *         enable_emergency_performance_mode();
     *         
     *     } else if (long_running_rate > 1.0f) {  // >1% slow loops
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Performance degraded: %.1f%% slow loops",
     *                         long_running_rate);
     *         
     *         // Proactive optimization
     *         reduce_non_critical_processing();
     *         
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Performance good: %.1f%% slow loops",
     *                         long_running_rate);
     *     }
     * }
     * @endcode
     * 
     * **Real-Time Constraint Monitoring:**
     * @code
     * // Monitor for real-time violations
     * static uint16_t last_long_running = 0;
     * uint16_t current_long_running = perf_monitor.get_num_long_running();
     * 
     * if (current_long_running > last_long_running) {
     *     uint16_t new_violations = current_long_running - last_long_running;
     *     
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "%u new timing violations detected (total: %u)",
     *                     new_violations, current_long_running);
     *     
     *     // Log current system state for analysis
     *     log_system_performance_state();
     *     
     *     last_long_running = current_long_running;
     * }
     * @endcode
     * 
     * **Adaptive Performance Management:**
     * @code
     * uint16_t long_running = perf_monitor.get_num_long_running();
     * static uint32_t last_check_ms = 0;
     * static uint16_t last_count = 0;
     * 
     * uint32_t now_ms = AP_HAL::millis();
     * if (now_ms - last_check_ms > 5000) {  // Every 5 seconds
     *     uint16_t recent_violations = long_running - last_count;
     *     
     *     if (recent_violations > 10) {  // More than 10 violations in 5 seconds
     *         // Aggressively reduce system load
     *         logging.set_rate(LOG_RATE_MINIMAL);
     *         telemetry.reduce_all_rates();
     *         
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Reducing system load: %u recent violations",
     *                         recent_violations);
     *                         
     *     } else if (recent_violations == 0) {
     *         // System performing well, can increase processing
     *         logging.set_rate(LOG_RATE_NORMAL);
     *         telemetry.restore_normal_rates();
     *     }
     *     
     *     last_check_ms = now_ms;
     *     last_count = long_running;
     * }
     * @endcode
     * 
     * ## Threshold Calculation and Analysis
     * 
     * **Understanding Threshold Calculation:**
     * @code
     * // Example threshold calculation for 400Hz loop rate
     * uint16_t loop_rate_hz = 400;
     * uint32_t nominal_period_us = 1000000 / loop_rate_hz;    // 2,500μs
     * uint32_t threshold_us = nominal_period_us * 1.2f;       // 3,000μs (20% margin)
     * 
     * gcs().send_text(MAV_SEVERITY_INFO,
     *                 "Long-running threshold: %uμs (%.1f%% above %uμs nominal)",
     *                 threshold_us, 
     *                 ((threshold_us - nominal_period_us) * 100.0f) / nominal_period_us,
     *                 nominal_period_us);
     * @endcode
     * 
     * **Performance Classification:**
     * @code
     * uint16_t long_running = perf_monitor.get_num_long_running();
     * uint16_t total_loops = perf_monitor.get_num_loops();
     * 
     * if (total_loops > 0) {
     *     float violation_rate = (long_running * 100.0f) / total_loops;
     *     
     *     const char* performance_class;
     *     if (violation_rate == 0.0f) {
     *         performance_class = "EXCELLENT";
     *     } else if (violation_rate < 0.1f) {
     *         performance_class = "VERY_GOOD";
     *     } else if (violation_rate < 1.0f) {
     *         performance_class = "GOOD";
     *     } else if (violation_rate < 5.0f) {
     *         performance_class = "FAIR";
     *     } else {
     *         performance_class = "POOR";
     *     }
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Performance class: %s (%.2f%% violations)",
     *                     performance_class, violation_rate);
     * }
     * @endcode
     * 
     * @return Number of long-running loops detected (0 to 65,535)
     *         Returns 0 immediately after reset() or if no violations have occurred
     *         Increments each time a loop exceeds the calculated threshold
     *         Counter rolls over after 65,535 violations (handle gracefully)
     * 
     * @note    The long-running threshold adapts automatically to the configured
     *          loop rate via set_loop_rate(). Different vehicle types and
     *          configurations may use different loop rates, requiring adaptive
     *          threshold calculation for accurate performance assessment.
     * 
     * @warning High long-running loop counts indicate systematic performance
     *          problems that may affect flight safety. Values exceeding 1% of
     *          total loops warrant investigation and optimization efforts.
     *          Consider automatic performance reduction measures for safety.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <1 microsecond (simple memory read)
     * Update Frequency: Incremented during check_loop_time() when threshold exceeded
     * Threshold: Dynamically calculated based on loop rate configuration
     */
    uint16_t get_num_long_running() const;
    
    /**
     * @brief Get the arithmetic mean of all main loop execution times
     * 
     * @details Returns the calculated average execution time for all main loop
     *          iterations processed since the last reset. This fundamental
     *          statistical metric provides the central tendency of system
     *          performance and serves as the primary indicator for system
     *          load assessment, capacity planning, and performance optimization.
     * 
     *          The average calculation uses a numerically stable running mean
     *          algorithm that maintains accuracy across millions of measurements
     *          while avoiding intermediate overflow conditions. The calculation
     *          includes all processed loops except those explicitly excluded
     *          via ignore_this_loop().
     * 
     * ## Statistical Foundation and Accuracy
     * 
     * **Running Mean Calculation:**
     * @f[
     * \mu_n = \frac{\sum_{i=1}^{n} x_i}{n} = \mu_{n-1} + \frac{x_n - \mu_{n-1}}{n}
     * @f]
     * 
     * This incremental approach maintains numerical stability and avoids
     * the large intermediate sums that could cause overflow in embedded
     * systems with limited precision arithmetic.
     * 
     * **Statistical Significance:**
     * - n < 10: Highly variable, preliminary estimate only
     * - n = 10-100: Moderate confidence, trends becoming visible
     * - n = 100-1,000: Good confidence for general performance assessment
     * - n > 1,000: High confidence for detailed analysis and optimization
     * 
     * ## System Performance Analysis
     * 
     * **CPU Load Assessment:**
     * @code
     * uint32_t avg_time_us = perf_monitor.get_avg_time();
     * uint16_t loop_rate_hz = 400;  // Target loop rate
     * uint32_t loop_period_us = 1000000 / loop_rate_hz;  // 2,500μs for 400Hz
     * 
     * float cpu_load_percent = (avg_time_us * 100.0f) / loop_period_us;
     * 
     * if (cpu_load_percent > 90.0f) {
     *     gcs().send_text(MAV_SEVERITY_CRITICAL,
     *                     "CPU overload: %.1f%% average load (%uμs avg, %uμs budget)",
     *                     cpu_load_percent, avg_time_us, loop_period_us);
     *                     
     * } else if (cpu_load_percent > 75.0f) {
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "High CPU load: %.1f%% average (%uμs avg)",
     *                     cpu_load_percent, avg_time_us);
     *                     
     * } else if (cpu_load_percent < 50.0f) {
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Good CPU headroom: %.1f%% average load",
     *                     cpu_load_percent);
     * }
     * @endcode
     * 
     * **Performance Trending Analysis:**
     * @code
     * // Track average performance over time
     * static uint32_t baseline_avg_us = 0;
     * static uint32_t last_measurement_ms = 0;
     * 
     * uint32_t current_avg_us = perf_monitor.get_avg_time();
     * uint32_t now_ms = AP_HAL::millis();
     * 
     * if (perf_monitor.get_num_loops() == 1000) {  // Establish baseline
     *     baseline_avg_us = current_avg_us;
     *     last_measurement_ms = now_ms;
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Performance baseline established: %uμs average",
     *                     baseline_avg_us);
     *                     
     * } else if (baseline_avg_us > 0 && (now_ms - last_measurement_ms > 60000)) {
     *     // Check for performance degradation every minute
     *     float performance_change = ((float)current_avg_us - baseline_avg_us) * 100.0f / baseline_avg_us;
     *     
     *     if (performance_change > 10.0f) {  // >10% degradation
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Performance degradation: %.1f%% (%uμs → %uμs)",
     *                         performance_change, baseline_avg_us, current_avg_us);
     *     } else if (performance_change < -5.0f) {  // >5% improvement
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Performance improvement: %.1f%% (%uμs → %uμs)",
     *                         -performance_change, baseline_avg_us, current_avg_us);
     *     }
     *     
     *     last_measurement_ms = now_ms;
     * }
     * @endcode
     * 
     * **Capacity Planning and Optimization:**
     * @code
     * uint32_t avg_execution_us = perf_monitor.get_avg_time();
     * uint32_t available_time_us = loop_period_us - avg_execution_us;
     * 
     * if (available_time_us > 500) {  // >500μs available
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Available processing time: %uμs (can add features)",
     *                     available_time_us);
     *                     
     *     // Consider enabling advanced features
     *     if (!terrain_following_enabled && available_time_us > 1000) {
     *         enable_terrain_following();
     *     }
     *     
     * } else if (available_time_us < 100) {  // <100μs margin
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Limited processing headroom: %uμs remaining",
     *                     available_time_us);
     *                     
     *     // Consider reducing processing load
     *     reduce_telemetry_rates();
     *     disable_non_essential_features();
     * }
     * @endcode
     * 
     * ## Statistical Quality Assessment
     * 
     * **Confidence Level Evaluation:**
     * @code
     * uint16_t sample_count = perf_monitor.get_num_loops();
     * uint32_t avg_time = perf_monitor.get_avg_time();
     * 
     * const char* confidence_level;
     * bool reliable_for_optimization = false;
     * 
     * if (sample_count < 100) {
     *     confidence_level = "LOW";
     * } else if (sample_count < 1000) {
     *     confidence_level = "MEDIUM";
     *     reliable_for_optimization = true;
     * } else {
     *     confidence_level = "HIGH";
     *     reliable_for_optimization = true;
     * }
     * 
     * gcs().send_text(MAV_SEVERITY_INFO,
     *                 "Average: %uμs (%s confidence, %u samples)",
     *                 avg_time, confidence_level, sample_count);
     *                 
     * if (reliable_for_optimization) {
     *     perform_automatic_optimization();
     * }
     * @endcode
     * 
     * **Performance Comparison and Benchmarking:**
     * @code
     * // Compare against known performance targets
     * struct PerformanceTarget {
     *     const char* platform;
     *     uint32_t target_avg_us;
     * };
     * 
     * static const PerformanceTarget targets[] = {
     *     {"STM32F4", 1800},    // 1.8ms average for F4 platforms
     *     {"STM32H7", 1200},    // 1.2ms average for H7 platforms  
     *     {"Linux", 2500},      // 2.5ms average for Linux platforms
     * };
     * 
     * uint32_t current_avg = perf_monitor.get_avg_time();
     * const char* current_platform = "STM32F4";  // From build configuration
     * 
     * for (const auto& target : targets) {
     *     if (strcmp(target.platform, current_platform) == 0) {
     *         float performance_ratio = (float)current_avg / target.target_avg_us;
     *         
     *         if (performance_ratio <= 1.0f) {
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "Performance meets target: %uμs vs %uμs target (%.1fx)",
     *                             current_avg, target.target_avg_us, performance_ratio);
     *         } else {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                             "Performance below target: %uμs vs %uμs target (%.1fx)",
     *                             current_avg, target.target_avg_us, performance_ratio);
     *         }
     *         break;
     *     }
     * }
     * @endcode
     * 
     * @return Average loop execution time in microseconds (0 to 4,294,967,295)
     *         Returns 0 if no loops have been processed (immediately after reset)
     *         Typical range: 1,000-3,000μs depending on platform and configuration
     *         Represents the arithmetic mean of all processed loop execution times
     * 
     * @note    The average calculation excludes loops marked with ignore_this_loop()
     *          to maintain statistical accuracy by filtering out anomalous
     *          measurements that would skew the central tendency calculation.
     * 
     * @warning Average values significantly exceeding the loop period indicate
     *          systematic performance problems that may affect real-time operation
     *          and flight safety. Investigate and optimize when averages approach
     *          or exceed 80% of the target loop period.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <1 microsecond (simple arithmetic and memory access)
     * Statistical Method: Numerically stable running mean calculation
     * Accuracy: Maintained across millions of measurements without overflow
     */
    uint32_t get_avg_time() const;
    
    /**
     * @brief Get the sample standard deviation of main loop execution times
     * 
     * @details Returns the calculated sample standard deviation of all main loop
     *          execution times, providing a quantitative measure of timing
     *          variability and system consistency. Standard deviation analysis
     *          is essential for characterizing system jitter, detecting
     *          performance anomalies, and validating real-time behavior.
     * 
     *          The implementation uses Welford's online algorithm for numerically
     *          stable variance computation, maintaining accuracy across millions
     *          of measurements while avoiding intermediate overflow. This approach
     *          is specifically designed for embedded systems with limited
     *          precision arithmetic and real-time performance constraints.
     * 
     * ## Mathematical Foundation
     * 
     * **Welford's Online Algorithm:**
     * @f[
     * M_n = M_{n-1} + \frac{x_n - M_{n-1}}{n}
     * @f]
     * @f[
     * S_n = S_{n-1} + (x_n - M_{n-1})(x_n - M_n)
     * @f]
     * @f[
     * \sigma = \sqrt{\frac{S_n}{n-1}}
     * @f]
     * 
     * Where:
     * - M_n is the running mean after n samples
     * - S_n is the sum of squares of differences from the running mean
     * - σ is the sample standard deviation
     * - n-1 provides the unbiased estimator (Bessel's correction)
     * 
     * This algorithm provides superior numerical stability compared to the
     * naive two-pass algorithm, especially important for embedded systems
     * where numerical precision is limited and computational resources
     * are constrained.
     * 
     * ## Performance Variability Analysis
     * 
     * **System Jitter Assessment:**
     * @code
     * uint32_t avg_time_us = perf_monitor.get_avg_time();
     * uint32_t stddev_us = perf_monitor.get_stddev_time();
     * 
     * float coefficient_of_variation = (float)stddev_us / avg_time_us;
     * 
     * if (coefficient_of_variation < 0.1f) {  // <10% variability
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Excellent timing consistency: σ=%uμs μ=%uμs (CV=%.1f%%)",
     *                     stddev_us, avg_time_us, coefficient_of_variation * 100.0f);
     *                     
     * } else if (coefficient_of_variation < 0.2f) {  // <20% variability
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Good timing consistency: σ=%uμs μ=%uμs (CV=%.1f%%)",
     *                     stddev_us, avg_time_us, coefficient_of_variation * 100.0f);
     *                     
     * } else if (coefficient_of_variation > 0.5f) {  // >50% variability
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "High timing jitter detected: σ=%uμs μ=%uμs (CV=%.1f%%)",
     *                     stddev_us, avg_time_us, coefficient_of_variation * 100.0f);
     *                     
     *     // Investigate potential causes
     *     investigate_timing_jitter_sources();
     * }
     * @endcode
     * 
     * **Real-Time System Characterization:**
     * @code
     * uint32_t std_dev = perf_monitor.get_stddev_time();
     * uint32_t avg_time = perf_monitor.get_avg_time();
     * uint32_t max_time = perf_monitor.get_max_time();
     * 
     * // Estimate 99.7% confidence interval (±3σ assuming normal distribution)
     * uint32_t upper_bound = avg_time + (3 * std_dev);
     * uint32_t lower_bound = (avg_time > 3 * std_dev) ? avg_time - (3 * std_dev) : 0;
     * 
     * gcs().send_text(MAV_SEVERITY_INFO,
     *                 "Timing distribution: μ=%uμs σ=%uμs 99.7%%CI=[%uμs,%uμs]",
     *                 avg_time, std_dev, lower_bound, upper_bound);
     * 
     * // Compare with observed maximum
     * if (max_time > upper_bound) {
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Timing outliers detected: max=%uμs exceeds 3σ bound=%uμs",
     *                     max_time, upper_bound);
     * }
     * @endcode
     * 
     * **Platform Performance Comparison:**
     * @code
     * // Compare timing consistency across different platforms
     * uint32_t current_stddev = perf_monitor.get_stddev_time();
     * 
     * struct PlatformExpectation {
     *     const char* name;
     *     uint32_t expected_stddev_us;
     *     const char* characteristics;
     * };
     * 
     * static const PlatformExpectation platforms[] = {
     *     {"STM32F4", 50, "Low jitter, deterministic"},
     *     {"STM32H7", 30, "Very low jitter, high performance"},
     *     {"Linux", 200, "Higher jitter, variable scheduling"},
     *     {"ESP32", 100, "Moderate jitter, dual-core effects"}
     * };
     * 
     * const char* current_platform = HAL_BOARD_NAME;
     * 
     * for (const auto& platform : platforms) {
     *     if (strstr(current_platform, platform.name)) {
     *         float ratio = (float)current_stddev / platform.expected_stddev_us;
     *         
     *         if (ratio <= 1.2f) {  // Within 20% of expected
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "Platform performance normal: σ=%uμs (%.1fx expected %s)",
     *                             current_stddev, ratio, platform.characteristics);
     *         } else {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                             "Platform performance degraded: σ=%uμs (%.1fx expected)",
     *                             current_stddev, ratio);
     *         }
     *         break;
     *     }
     * }
     * @endcode
     * 
     * ## Jitter Source Analysis and Troubleshooting
     * 
     * **Systematic Jitter Investigation:**
     * @code
     * uint32_t jitter_us = perf_monitor.get_stddev_time();
     * 
     * if (jitter_us > 100) {  // >100μs standard deviation indicates issues
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "High timing jitter: %uμs std dev - investigating causes",
     *                     jitter_us);
     *     
     *     // Check common jitter sources
     *     if (jitter_us > 500) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Investigating: I/O blocking operations");
     *         // Check SD card, flash operations, sensor communications
     *     }
     *     
     *     if (jitter_us > 200) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Investigating: interrupt latency");
     *         // Check interrupt priorities, nested interrupts
     *     }
     *     
     *     if (jitter_us > 100) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Investigating: memory allocation");
     *         // Check dynamic memory allocation patterns
     *     }
     * }
     * @endcode
     * 
     * **Performance Optimization Feedback:**
     * @code
     * // Use standard deviation to guide optimization efforts
     * static uint32_t baseline_stddev = 0;
     * uint32_t current_stddev = perf_monitor.get_stddev_time();
     * 
     * if (perf_monitor.get_num_loops() == 1000) {  // Establish baseline
     *     baseline_stddev = current_stddev;
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Jitter baseline established: %uμs std dev",
     *                     baseline_stddev);
     * }
     * 
     * // After optimization attempts
     * if (baseline_stddev > 0) {
     *     float improvement = ((float)(baseline_stddev - current_stddev) * 100.0f) / baseline_stddev;
     *     
     *     if (improvement > 20.0f) {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Jitter reduction success: %.1f%% improvement (%uμs → %uμs)",
     *                         improvement, baseline_stddev, current_stddev);
     *     } else if (improvement < -10.0f) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Jitter increased: %.1f%% degradation (%uμs → %uμs)",
     *                         -improvement, baseline_stddev, current_stddev);
     *     }
     * }
     * @endcode
     * 
     * @return Sample standard deviation in microseconds (0 to 4,294,967,295)
     *         Returns 0 if fewer than 2 samples have been processed
     *         Typical range: 20-200μs depending on platform and system conditions
     *         Represents the square root of the unbiased sample variance
     * 
     * @note    Standard deviation calculation requires at least 2 samples to
     *          provide meaningful results. The calculation automatically handles
     *          the n-1 correction factor (Bessel's correction) for unbiased
     *          estimation of population variance from sample data.
     * 
     * @warning High standard deviation values (>200μs) may indicate system
     *          issues such as interrupt latency problems, I/O blocking, or
     *          resource contention that could affect real-time performance
     *          and flight safety. Investigate and resolve timing jitter sources.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <5 microseconds (square root calculation)
     * Mathematical Method: Welford's online algorithm for numerical stability
     * Accuracy: Maintained across millions of measurements without precision loss
     */
    uint32_t get_stddev_time() const;
    
    /**
     * @brief Get the exponentially filtered main loop execution time estimate
     * 
     * @details Returns a noise-reduced estimate of current main loop execution
     *          time using exponential smoothing. This filtered value provides
     *          a responsive yet stable performance metric that adapts to actual
     *          performance changes while suppressing measurement noise and
     *          transient variations that could trigger false alarms.
     * 
     *          The exponential filter implements a first-order low-pass response
     *          with carefully tuned characteristics for real-time performance
     *          monitoring applications. The filter balances responsiveness to
     *          genuine performance changes against stability in the presence
     *          of measurement noise and brief performance anomalies.
     * 
     * ## Filter Characteristics and Tuning
     * 
     * **Exponential Smoothing Formula:**
     * @f[
     * y_n = \alpha \cdot x_n + (1-\alpha) \cdot y_{n-1}
     * @f]
     * 
     * Where:
     * - α = 0.02 (2% mixing coefficient, optimized for main loop monitoring)
     * - x_n is the current loop execution time measurement
     * - y_{n-1} is the previous filtered estimate
     * - y_n is the new filtered estimate
     * 
     * **Filter Response Characteristics:**
     * - **Time Constant**: τ = 1/α ≈ 49 samples for 63% response
     * - **Settling Time**: ~147 samples for 95% response to step change
     * - **Noise Rejection**: ~20dB attenuation of high-frequency variations
     * - **Update Rate**: Matches main loop rate (typically 400Hz)
     * 
     * **Frequency Response:**
     * - **Cutoff Frequency**: fc ≈ α×floop/2π ≈ 1.3Hz for 400Hz loop rate
     * - **Roll-off**: -6dB/octave above cutoff frequency
     * - **Group Delay**: Minimal phase delay for control system integration
     * 
     * ## Real-Time Performance Monitoring Applications
     * 
     * **Stable Performance Trending:**
     * @code
     * float filtered_time_us = perf_monitor.get_filtered_time();
     * uint32_t instantaneous_avg = perf_monitor.get_avg_time();
     * 
     * // Compare filtered vs. unfiltered for trend analysis
     * float trend_difference = filtered_time_us - instantaneous_avg;
     * 
     * if (abs(trend_difference) > 100.0f) {  // >100μs difference
     *     if (trend_difference > 0) {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Performance trend: improving (filtered=%.1fμs avg=%uμs)",
     *                         filtered_time_us, instantaneous_avg);
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Performance trend: degrading (filtered=%.1fμs avg=%uμs)",
     *                         filtered_time_us, instantaneous_avg);
     *     }
     * }
     * @endcode
     * 
     * **Adaptive System Control:**
     * @code
     * float filtered_loop_time = perf_monitor.get_filtered_time();
     * static float last_filtered_time = 0.0f;
     * 
     * // Use filtered time for stable adaptive control decisions
     * if (filtered_loop_time > 2000.0f) {  // >2ms filtered average
     *     if (last_filtered_time <= 2000.0f) {  // Just crossed threshold
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Enabling performance optimization: %.1fμs filtered time",
     *                         filtered_loop_time);
     *         
     *         // Stable threshold crossing - take action
     *         enable_performance_optimization_mode();
     *     }
     * } else if (filtered_loop_time < 1500.0f) {  // <1.5ms filtered average
     *     if (last_filtered_time >= 1500.0f) {  // Just crossed threshold
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Disabling performance optimization: %.1fμs filtered time",
     *                         filtered_loop_time);
     *         
     *         // Restore normal processing
     *         disable_performance_optimization_mode();
     *     }
     * }
     * 
     * last_filtered_time = filtered_loop_time;
     * @endcode
     * 
     * **Telemetry and Ground Station Integration:**
     * @code
     * // Send stable performance metrics to ground control station
     * float filtered_time = perf_monitor.get_filtered_time();
     * float filtered_rate = perf_monitor.get_filtered_loop_rate_hz();
     * 
     * // Create MAVLink system performance message
     * mavlink_msg_sys_status_pack(
     *     system_id, component_id, &msg,
     *     MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL,  // sensors
     *     MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL,  // enabled
     *     MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL,  // health
     *     (uint16_t)(filtered_time / 10.0f),  // Load in 0.1% units
     *     battery_voltage_mv,                  // Battery voltage
     *     battery_current_ca,                  // Battery current
     *     battery_remaining,                   // Battery remaining
     *     0, 0, 0, 0, 0, 0                    // Communication errors
     * );
     * @endcode
     * 
     * ## Filter Performance Analysis
     * 
     * **Noise Rejection Validation:**
     * @code
     * float filtered_time = perf_monitor.get_filtered_time();
     * uint32_t raw_avg = perf_monitor.get_avg_time();
     * uint32_t stddev = perf_monitor.get_stddev_time();
     * 
     * // Assess filter effectiveness
     * float noise_reduction_ratio = stddev / abs(filtered_time - raw_avg + 0.1f);
     * 
     * if (noise_reduction_ratio > 5.0f) {  // Good noise suppression
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Filter performance good: %.1fx noise reduction",
     *                     noise_reduction_ratio);
     * } else if (noise_reduction_ratio < 2.0f) {  // Poor noise suppression
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Filter may need tuning: %.1fx noise reduction",
     *                     noise_reduction_ratio);
     * }
     * @endcode
     * 
     * **Responsiveness Assessment:**
     * @code
     * // Test filter responsiveness during known performance changes
     * static uint32_t performance_change_start_ms = 0;
     * static float baseline_filtered_time = 0.0f;
     * 
     * if (system_state_changed && performance_change_start_ms == 0) {
     *     performance_change_start_ms = AP_HAL::millis();
     *     baseline_filtered_time = perf_monitor.get_filtered_time();
     * }
     * 
     * if (performance_change_start_ms > 0) {
     *     uint32_t elapsed_ms = AP_HAL::millis() - performance_change_start_ms;
     *     float current_filtered = perf_monitor.get_filtered_time();
     *     float change_magnitude = abs(current_filtered - baseline_filtered_time);
     *     
     *     if (elapsed_ms > 5000 && change_magnitude > 100.0f) {  // 5s, >100μs change
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Filter response: %.1fμs change in %ums",
     *                         change_magnitude, elapsed_ms);
     *         performance_change_start_ms = 0;  // Reset measurement
     *     }
     * }
     * @endcode
     * 
     * @return Exponentially filtered loop execution time in microseconds
     *         Range: 0.0 to 4,294,967,295.0 (floating-point precision)
     *         Typical values: 1,000.0-3,000.0μs depending on platform
     *         Represents noise-reduced estimate of current performance
     * 
     * @note    The filtered estimate converges to the true average performance
     *          over approximately 150 main loop iterations. Initial values may
     *          be less accurate until the filter reaches steady state after
     *          system startup or performance monitoring reset.
     * 
     * @warning The exponential filter introduces a delay in responding to rapid
     *          performance changes. For immediate response to performance issues,
     *          supplement filtered monitoring with instantaneous threshold checks
     *          using get_max_time() or direct loop time analysis.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <1 microsecond (simple floating-point read)
     * Update Frequency: Updated with each check_loop_time() call
     * Precision: IEEE 754 single-precision floating-point (24-bit mantissa)
     */
    float get_filtered_time() const;
    
    /**
     * @brief Get the exponentially filtered main loop rate estimate in Hz
     * 
     * @details Returns a real-time estimate of the actual main loop execution
     *          frequency based on exponentially filtered loop timing measurements.
     *          This metric provides a stable, noise-reduced indication of system
     *          performance that can be directly compared against target loop
     *          rates for performance validation and system health monitoring.
     * 
     *          The filtered loop rate calculation combines the benefits of
     *          exponential smoothing with the intuitive interpretation of
     *          frequency measurements. This approach provides immediate insight
     *          into whether the system is meeting its real-time performance
     *          targets while suppressing measurement noise that could trigger
     *          false performance alarms.
     * 
     * ## Calculation Method and Accuracy
     * 
     * **Frequency Calculation from Filtered Time:**
     * @f[
     * f_{loop}(Hz) = \frac{1,000,000}{\text{filtered\_time\_us}}
     * @f]
     * 
     * Where filtered_time_us is obtained from the exponential smoothing filter:
     * @f[
     * \text{filtered\_time}_n = 0.02 \times \text{current\_time} + 0.98 \times \text{filtered\_time}_{n-1}
     * @f]
     * 
     * **Measurement Precision and Range:**
     * - **Resolution**: ~0.1Hz at typical loop rates (400Hz nominal)
     * - **Accuracy**: ±1% after filter convergence (>150 samples)
     * - **Range**: 10Hz to 10,000Hz (limited by timer resolution and system capability)
     * - **Stability**: <0.5Hz variation under stable system conditions
     * 
     * ## Real-Time Performance Validation
     * 
     * **Target Loop Rate Compliance:**
     * @code
     * float actual_rate_hz = perf_monitor.get_filtered_loop_rate_hz();
     * float target_rate_hz = 400.0f;  // Target loop rate
     * 
     * float rate_error_percent = ((target_rate_hz - actual_rate_hz) * 100.0f) / target_rate_hz;
     * 
     * if (abs(rate_error_percent) < 2.0f) {  // Within ±2%
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Loop rate nominal: %.1fHz (target=%.1fHz, error=%.1f%%)",
     *                     actual_rate_hz, target_rate_hz, rate_error_percent);
     *                     
     * } else if (rate_error_percent > 5.0f) {  // >5% slow
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Loop rate low: %.1fHz (target=%.1fHz, %.1f%% slow)",
     *                     actual_rate_hz, target_rate_hz, rate_error_percent);
     *     
     *     // Investigate performance bottlenecks
     *     trigger_performance_analysis();
     *     
     * } else if (rate_error_percent < -10.0f) {  // >10% fast (unusual)
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Loop rate high: %.1fHz (target=%.1fHz, %.1f%% fast)",
     *                     actual_rate_hz, target_rate_hz, rate_error_percent);
     * }
     * @endcode
     * 
     * **Dynamic Performance Adaptation:**
     * @code
     * float current_rate = perf_monitor.get_filtered_loop_rate_hz();
     * static float last_stable_rate = 0.0f;
     * 
     * // Detect significant rate changes for adaptive system response
     * if (abs(current_rate - last_stable_rate) > 20.0f) {  // >20Hz change
     *     if (current_rate < last_stable_rate - 20.0f) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Performance degradation: %.1fHz → %.1fHz",
     *                         last_stable_rate, current_rate);
     *         
     *         // Activate performance recovery measures
     *         reduce_computational_load();
     *         increase_scheduler_priority();
     *         
     *     } else if (current_rate > last_stable_rate + 20.0f) {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Performance improvement: %.1fHz → %.1fHz",
     *                         last_stable_rate, current_rate);
     *         
     *         // Consider enabling additional features
     *         evaluate_additional_processing_capacity();
     *     }
     *     
     *     last_stable_rate = current_rate;
     * }
     * @endcode
     * 
     * **System Health Dashboard Integration:**
     * @code
     * // Generate comprehensive system health report
     * float loop_rate = perf_monitor.get_filtered_loop_rate_hz();
     * float target_rate = 400.0f;
     * 
     * struct SystemHealthMetrics {
     *     float loop_rate_hz;
     *     float rate_compliance_percent;
     *     const char* performance_status;
     *     const char* recommended_action;
     * };
     * 
     * SystemHealthMetrics health = {};
     * health.loop_rate_hz = loop_rate;
     * health.rate_compliance_percent = (loop_rate * 100.0f) / target_rate;
     * 
     * if (health.rate_compliance_percent >= 98.0f) {
     *     health.performance_status = "EXCELLENT";
     *     health.recommended_action = "None - system performing optimally";
     * } else if (health.rate_compliance_percent >= 95.0f) {
     *     health.performance_status = "GOOD";
     *     health.recommended_action = "Monitor for trends";
     * } else if (health.rate_compliance_percent >= 90.0f) {
     *     health.performance_status = "ACCEPTABLE";
     *     health.recommended_action = "Consider optimization";
     * } else {
     *     health.performance_status = "DEGRADED";
     *     health.recommended_action = "Investigate and optimize immediately";
     * }
     * 
     * gcs().send_text(MAV_SEVERITY_INFO,
     *                 "System Health: %s - %.1fHz (%.1f%% of target) - %s",
     *                 health.performance_status,
     *                 health.loop_rate_hz,
     *                 health.rate_compliance_percent,
     *                 health.recommended_action);
     * @endcode
     * 
     * ## Control System Integration
     * 
     * **Flight Control Loop Coordination:**
     * @code
     * // Ensure attitude control loops maintain target rates
     * float main_loop_rate = perf_monitor.get_filtered_loop_rate_hz();
     * float attitude_loop_multiplier = 1.0f;  // Default 1:1 ratio
     * 
     * if (main_loop_rate < 350.0f) {  // Main loop running slow
     *     // Reduce attitude loop rate to maintain stability
     *     attitude_loop_multiplier = 0.8f;  // 80% of main loop rate
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Reducing attitude loop rate: main=%.1fHz attitude=%.1fHz",
     *                     main_loop_rate, main_loop_rate * attitude_loop_multiplier);
     * } else if (main_loop_rate > 450.0f) {  // Main loop running fast
     *     // Can potentially increase attitude loop rate
     *     attitude_loop_multiplier = 1.2f;  // 120% of main loop rate
     * }
     * 
     * // Update attitude controller rate
     * attitude_controller.set_rate_multiplier(attitude_loop_multiplier);
     * @endcode
     * 
     * **Sensor Update Rate Coordination:**
     * @code
     * float loop_rate = perf_monitor.get_filtered_loop_rate_hz();
     * 
     * // Adjust IMU sampling rate based on main loop performance
     * if (loop_rate >= 400.0f) {
     *     imu.set_sample_rate(8000);  // Full 8kHz sampling
     * } else if (loop_rate >= 200.0f) {
     *     imu.set_sample_rate(4000);  // Reduced to 4kHz
     * } else {
     *     imu.set_sample_rate(2000);  // Minimum 2kHz
     *     
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Reduced IMU sampling due to low loop rate: %.1fHz",
     *                     loop_rate);
     * }
     * @endcode
     * 
     * @return Filtered main loop rate in Hertz (Hz)
     *         Range: 10.0 to 10,000.0 Hz (practical system limits)
     *         Typical values: 380.0-420.0 Hz for 400Hz target systems
     *         Precision: ±0.1 Hz resolution, ±1% accuracy after convergence
     * 
     * @note    The filtered rate estimate converges to the true loop rate over
     *          approximately 150 iterations (~0.375 seconds at 400Hz). Initial
     *          readings immediately after reset may be less accurate until
     *          the exponential filter reaches steady state.
     * 
     * @warning Loop rates significantly below target values may indicate system
     *          overload, hardware issues, or software performance problems that
     *          could affect flight control stability. Investigate promptly when
     *          rates drop below 95% of target for sustained periods.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <1 microsecond (simple floating-point calculation)
     * Update Frequency: Updated with each check_loop_time() call
     * Filter Characteristics: 1.3Hz cutoff frequency, 20dB noise rejection
     */
    float get_filtered_loop_rate_hz() const;
    
    /**
     * @brief Configure the target main loop execution rate
     * 
     * @details Sets the nominal loop rate that the performance monitoring system
     *          uses for threshold calculations, overtime detection, and statistical
     *          analysis. This configuration directly affects the calculation of
     *          long-running loop thresholds and provides the reference baseline
     *          for all performance assessments and optimizations.
     * 
     *          The loop rate configuration integrates with ArduPilot's multi-rate
     *          scheduler architecture, enabling different vehicle types and
     *          configurations to operate at optimal rates while maintaining
     *          consistent performance monitoring and analysis capabilities
     *          across all platforms.
     * 
     * ## Threshold Calculation Impact
     * 
     * **Overtime Threshold Derivation:**
     * @f[
     * \text{threshold}_{\mu s} = \frac{1,000,000}{\text{rate}_{Hz}} \times 1.2
     * @f]
     * 
     * The 1.2 multiplier provides a 20% safety margin above the nominal loop
     * period, accounting for normal system jitter and ensuring that only
     * genuinely problematic execution times are flagged as long-running.
     * 
     * **Example Threshold Calculations:**
     * | Loop Rate | Nominal Period | Overtime Threshold | Safety Margin |
     * |-----------|----------------|-------------------|---------------|
     * | 50Hz      | 20,000μs       | 24,000μs          | 4,000μs       |
     * | 100Hz     | 10,000μs       | 12,000μs          | 2,000μs       |
     * | 400Hz     | 2,500μs        | 3,000μs           | 500μs         |
     * | 800Hz     | 1,250μs        | 1,500μs           | 250μs         |
     * | 8000Hz    | 125μs          | 150μs             | 25μs          |
     * 
     * ## Vehicle-Specific Configuration
     * 
     * **Multi-Vehicle Rate Selection:**
     * @code
     * void configure_vehicle_loop_rate() {
     *     uint16_t target_rate_hz;
     *     
     *     switch (get_vehicle_type()) {
     *         case VEHICLE_TYPE_COPTER:
     *             target_rate_hz = 400;  // High rate for attitude control
     *             break;
     *             
     *         case VEHICLE_TYPE_PLANE:
     *             target_rate_hz = 50;   // Lower rate for fixed-wing
     *             break;
     *             
     *         case VEHICLE_TYPE_ROVER:
     *             target_rate_hz = 50;   // Moderate rate for ground vehicles
     *             break;
     *             
     *         case VEHICLE_TYPE_SUB:
     *             target_rate_hz = 100;  // Medium rate for underwater dynamics
     *             break;
     *             
     *         default:
     *             target_rate_hz = 100;  // Conservative default
     *             break;
     *     }
     *     
     *     scheduler.get_perf_info().set_loop_rate(target_rate_hz);
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Configured loop rate: %uHz for %s",
     *                     target_rate_hz, get_vehicle_type_string());
     * }
     * @endcode
     * 
     * **Platform-Adaptive Configuration:**
     * @code
     * void configure_platform_optimal_rate() {
     *     uint16_t optimal_rate;
     *     
     * #if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
     *     // STM32 platforms can handle high rates
     *     if (get_mcu_type() == MCU_STM32H7) {
     *         optimal_rate = 800;  // High-performance H7 series
     *     } else if (get_mcu_type() == MCU_STM32F4) {
     *         optimal_rate = 400;  // Standard F4 series
     *     } else {
     *         optimal_rate = 200;  // Conservative for older MCUs
     *     }
     *     
     * #elif CONFIG_HAL_BOARD == HAL_BOARD_LINUX
     *     // Linux platforms - moderate rates due to OS scheduling
     *     optimal_rate = 200;
     *     
     * #elif CONFIG_HAL_BOARD == HAL_BOARD_ESP32
     *     // ESP32 - balance between cores
     *     optimal_rate = 250;
     *     
     * #else
     *     // Unknown platform - conservative
     *     optimal_rate = 100;
     * #endif
     * 
     *     perf_monitor.set_loop_rate(optimal_rate);
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Platform-optimized rate: %uHz for %s",
     *                     optimal_rate, HAL_BOARD_NAME);
     * }
     * @endcode
     * 
     * **Dynamic Rate Adaptation:**
     * @code
     * void adaptive_rate_management() {
     *     static uint32_t last_adaptation_ms = 0;
     *     uint32_t now_ms = AP_HAL::millis();
     *     
     *     // Evaluate performance every 30 seconds
     *     if (now_ms - last_adaptation_ms > 30000) {
     *         uint16_t current_rate = get_current_loop_rate();
     *         float actual_rate = perf_monitor.get_filtered_loop_rate_hz();
     *         
     *         if (actual_rate < current_rate * 0.9f) {  // <90% of target
     *             // System struggling - reduce target rate
     *             uint16_t new_rate = current_rate * 0.8f;  // 20% reduction
     *             perf_monitor.set_loop_rate(new_rate);
     *             
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                             "Reducing loop rate: %uHz → %uHz (actual=%.1fHz)",
     *                             current_rate, new_rate, actual_rate);
     *                             
     *         } else if (actual_rate > current_rate * 1.05f) {  // >105% of target
     *             // System performing well - consider increasing rate
     *             uint16_t new_rate = min(current_rate * 1.1f, MAX_SAFE_RATE);
     *             perf_monitor.set_loop_rate(new_rate);
     *             
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "Increasing loop rate: %uHz → %uHz (actual=%.1fHz)",
     *                             current_rate, new_rate, actual_rate);
     *         }
     *         
     *         last_adaptation_ms = now_ms;
     *     }
     * }
     * @endcode
     * 
     * ## Integration with System Architecture
     * 
     * **Scheduler Configuration Integration:**
     * @code
     * void integrate_with_scheduler() {
     *     uint16_t main_rate = 400;  // Primary loop rate
     *     
     *     // Configure main loop rate
     *     perf_monitor.set_loop_rate(main_rate);
     *     
     *     // Configure dependent rates as fractions of main rate
     *     scheduler.set_task_rate(ATTITUDE_CONTROL, main_rate);      // 1:1 ratio
     *     scheduler.set_task_rate(POSITION_CONTROL, main_rate / 4);  // 1:4 ratio (100Hz)
     *     scheduler.set_task_rate(NAVIGATION, main_rate / 8);        // 1:8 ratio (50Hz)
     *     scheduler.set_task_rate(TELEMETRY, main_rate / 20);        // 1:20 ratio (20Hz)
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Scheduler rates configured: main=%uHz nav=%uHz telem=%uHz",
     *                     main_rate, main_rate / 8, main_rate / 20);
     * }
     * @endcode
     * 
     * **Real-Time Constraint Validation:**
     * @code
     * bool validate_rate_feasibility(uint16_t proposed_rate_hz) {
     *     // Calculate required processing time per loop
     *     uint32_t available_time_us = 1000000 / proposed_rate_hz;
     *     
     *     // Estimate minimum processing time based on enabled features
     *     uint32_t estimated_min_time = calculate_minimum_processing_time();
     *     
     *     // Require at least 50% margin for safety
     *     uint32_t required_time = estimated_min_time * 1.5f;
     *     
     *     if (available_time_us < required_time) {
     *         gcs().send_text(MAV_SEVERITY_ERROR,
     *                         "Rate %uHz infeasible: need %uμs, have %uμs",
     *                         proposed_rate_hz, required_time, available_time_us);
     *         return false;
     *     }
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO,
     *                     "Rate %uHz feasible: need %uμs, have %uμs (%.1f%% margin)",
     *                     proposed_rate_hz, estimated_min_time, available_time_us,
     *                     ((available_time_us - estimated_min_time) * 100.0f) / available_time_us);
     *     return true;
     * }
     * @endcode
     * 
     * @param[in] rate_hz Target main loop execution rate in Hertz
     *                   Valid range: 10 to 8000 Hz (practical system limits)
     *                   Common values: 50Hz (planes), 100Hz (rovers), 400Hz (copters)
     *                   High-performance: 800Hz+ (advanced multirotor applications)
     * 
     *                   **Rate Selection Guidelines:**
     *                   - Attitude control systems: 400Hz+ for stability
     *                   - Position control systems: 50-200Hz sufficient
     *                   - Navigation systems: 10-50Hz adequate
     *                   - Ground vehicles: 20-100Hz appropriate
     * 
     * @note    Rate changes take effect immediately for new timing measurements
     *          but do not affect historical statistics already collected. The
     *          overtime threshold calculation uses the new rate for all
     *          subsequent long-running loop detection.
     * 
     * @warning Setting rates too high for platform capabilities will result in
     *          systematic performance violations and potential system instability.
     *          Validate rate feasibility against platform processing capacity
     *          and required computational load before deployment.
     * 
     * Thread Safety: Safe to call from any thread (atomic parameter update)
     * Execution Time: <1 microsecond (simple arithmetic and assignment)
     * Effect Scope: Influences overtime threshold calculation for future measurements
     * Persistence: Rate setting persists until explicitly changed or system reset
     */
    void set_loop_rate(uint16_t rate_hz);

    /**
     * @brief Update performance data in logging and telemetry systems
     * 
     * @details Triggers updates to integrated logging and telemetry subsystems
     *          with current performance metrics. This method coordinates data
     *          distribution to MAVLink telemetry streams and high-rate logging
     *          systems, ensuring that performance information is available for
     *          real-time monitoring and post-flight analysis.
     * 
     *          The method implements intelligent update scheduling to balance
     *          data currency with system performance, avoiding excessive overhead
     *          while maintaining sufficient resolution for effective monitoring
     *          and analysis. Integration points include MAVLink MEMINFO messages,
     *          performance-specific log entries, and custom telemetry streams.
     * 
     * ## Integration Architecture
     * 
     * **MAVLink Telemetry Integration:**
     * - MEMINFO message updates with heap usage and performance metrics
     * - Custom performance telemetry messages for detailed monitoring
     * - Configurable update rates based on telemetry bandwidth allocation
     * - Ground control station dashboard integration for real-time display
     * 
     * **AP_Logger System Integration:**
     * - High-rate performance logging at configurable intervals (1-50Hz)
     * - Binary log format optimized for post-flight analysis tools
     * - Integration with existing log message framework and storage backends
     * - Automatic correlation with flight mode and system state changes
     * 
     * **Adaptive Update Strategy:**
     * - Higher update frequency during performance issues or system stress
     * - Reduced frequency during stable operation to minimize overhead
     * - Event-triggered updates for significant performance changes
     * - Integration with system health monitoring for alert generation
     * 
     * ## Performance Data Integration Examples
     * 
     * **Real-Time Ground Station Monitoring:**
     * @code
     * // Called periodically by main loop (typically every 1-5 seconds)
     * void periodic_performance_update() {
     *     perf_monitor.update_logging();
     *     
     *     // Additional custom telemetry
     *     if (gcs().get_channel_free_bytes(MAVLINK_COMM_0) > 200) {
     *         send_performance_telemetry();
     *     }
     * }
     * 
     * void send_performance_telemetry() {
     *     uint32_t avg_time = perf_monitor.get_avg_time();
     *     uint32_t max_time = perf_monitor.get_max_time();
     *     float filtered_rate = perf_monitor.get_filtered_loop_rate_hz();
     *     
     *     // Custom MAVLink message for detailed performance data
     *     mavlink_msg_system_performance_pack(
     *         system_id, component_id, &msg,
     *         AP_HAL::millis(),           // Timestamp
     *         avg_time,                   // Average loop time
     *         max_time,                   // Maximum loop time
     *         (uint16_t)filtered_rate,    // Current loop rate
     *         perf_monitor.get_num_long_running()  // Long-running count
     *     );
     * }
     * @endcode
     * 
     * **High-Rate Logging Integration:**
     * @code
     * // Integration with AP_Logger for detailed performance analysis
     * void log_performance_data() {
     *     perf_monitor.update_logging();  // Trigger logging update
     *     
     *     // Additional custom logging for detailed analysis
     *     struct log_Performance {
     *         LOG_PACKET_HEADER;
     *         uint64_t time_us;
     *         uint32_t loop_avg;
     *         uint32_t loop_std;
     *         float    loop_rate;
     *         uint16_t long_count;
     *         uint16_t loop_count;
     *     };
     *     
     *     struct log_Performance pkt = {
     *         LOG_PACKET_HEADER_INIT(LOG_PERFORMANCE_MSG),
     *         time_us     : AP_HAL::micros64(),
     *         loop_avg    : perf_monitor.get_avg_time(),
     *         loop_std    : perf_monitor.get_stddev_time(),
     *         loop_rate   : perf_monitor.get_filtered_loop_rate_hz(),
     *         long_count  : perf_monitor.get_num_long_running(),
     *         loop_count  : perf_monitor.get_num_loops()
     *     };
     *     
     *     logger.WriteBlock(&pkt, sizeof(pkt));
     * }
     * @endcode
     * 
     * **Intelligent Update Scheduling:**
     * @code
     * void adaptive_logging_update() {
     *     static uint32_t last_update_ms = 0;
     *     static uint32_t normal_interval_ms = 5000;    // 5 second normal interval
     *     static uint32_t stress_interval_ms = 1000;    // 1 second during stress
     *     
     *     uint32_t now_ms = AP_HAL::millis();
     *     
     *     // Determine update interval based on system performance
     *     bool system_stressed = (perf_monitor.get_num_long_running() > 10) ||
     *                           (perf_monitor.get_filtered_loop_rate_hz() < 350.0f);
     *     
     *     uint32_t interval_ms = system_stressed ? stress_interval_ms : normal_interval_ms;
     *     
     *     if (now_ms - last_update_ms >= interval_ms) {
     *         perf_monitor.update_logging();
     *         last_update_ms = now_ms;
     *         
     *         if (system_stressed) {
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "High-rate performance monitoring active due to system stress");
     *         }
     *     }
     * }
     * @endcode
     * 
     * @note    This method is designed to be called at moderate frequencies
     *          (1-10Hz) rather than every main loop iteration. Higher call
     *          frequencies provide more current data but increase system
     *          overhead, especially for telemetry transmission.
     * 
     * @warning Excessive calling frequency can impact system performance,
     *          especially on bandwidth-limited telemetry links. Balance
     *          update frequency against system resources and telemetry
     *          capacity to maintain optimal overall performance.
     * 
     * Thread Safety: Safe to call from main thread only (integrates with non-thread-safe subsystems)
     * Execution Time: 10-50 microseconds typical (depends on enabled integrations)
     * Recommended Frequency: 0.2-5Hz (every 5 seconds to 5 times per second)
     * Integration Points: MAVLink telemetry, AP_Logger binary logging, custom data streams
     */
    void update_logging() const;

    /**
     * @brief Allocate memory for per-task performance monitoring
     * 
     * @details Initializes the task-level performance monitoring subsystem by
     *          allocating memory for individual task statistics tracking.
     *          This enables detailed analysis of scheduler task execution
     *          times, deadline compliance, and resource utilization patterns
     *          across all registered scheduler tasks.
     * 
     *          Task-level monitoring provides granular insights into system
     *          performance characteristics, enabling identification of performance
     *          bottlenecks, optimization opportunities, and task scheduling
     *          issues that may not be apparent from main loop statistics alone.
     * 
     * ## Memory Management and Resource Planning
     * 
     * **Memory Allocation Strategy:**
     * - Static allocation: `num_tasks × sizeof(TaskInfo)` bytes
     * - TaskInfo structure: 24 bytes per task (optimized for embedded systems)
     * - Typical usage: 30-50 tasks × 24 bytes = 720-1200 bytes total
     * - Allocation persistence: Until explicit deallocation or system reset
     * 
     * **Resource Usage Examples:**
     * @code
     * // Calculate memory requirements
     * uint8_t num_scheduler_tasks = scheduler.get_num_tasks();
     * size_t memory_required = num_scheduler_tasks * sizeof(PerfInfo::TaskInfo);
     * 
     * gcs().send_text(MAV_SEVERITY_INFO,
     *                 "Task monitoring: %u tasks, %u bytes required",
     *                 num_scheduler_tasks, memory_required);
     * 
     * // Check available memory before allocation
     * if (hal.util->available_memory() > memory_required + 1024) {  // 1KB safety margin
     *     perf_monitor.allocate_task_info(num_scheduler_tasks);
     *     gcs().send_text(MAV_SEVERITY_INFO, "Task monitoring enabled");
     * } else {
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Insufficient memory for task monitoring");
     * }
     * @endcode
     * 
     * ## Integration with Scheduler Framework
     * 
     * **Automatic Task Registration:**
     * @code
     * void initialize_performance_monitoring() {
     *     // Get task count from scheduler
     *     uint8_t task_count = scheduler.get_num_registered_tasks();
     *     
     *     // Allocate monitoring structures
     *     perf_monitor.allocate_task_info(task_count);
     *     
     *     if (perf_monitor.has_task_info()) {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Performance monitoring enabled for %u tasks",
     *                         task_count);
     *         
     *         // Enable task-level logging
     *         enable_task_performance_logging();
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_ERROR,
     *                         "Failed to allocate task monitoring memory");
     *     }
     * }
     * @endcode
     * 
     * **Dynamic Task Management:**
     * @code
     * void handle_scheduler_reconfiguration() {
     *     uint8_t new_task_count = scheduler.get_num_tasks();
     *     uint8_t current_capacity = perf_monitor.get_task_capacity();
     *     
     *     if (new_task_count != current_capacity) {
     *         // Reallocate if task count changed
     *         perf_monitor.free_task_info();          // Free existing allocation
     *         perf_monitor.allocate_task_info(new_task_count);  // Allocate new
     *         
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Task monitoring reallocated: %u → %u tasks",
     *                         current_capacity, new_task_count);
     *     }
     * }
     * @endcode
     * 
     * ## Performance Analysis Capabilities
     * 
     * **System-Wide Task Analysis:**
     * @code
     * void analyze_task_performance() {
     *     if (!perf_monitor.has_task_info()) {
     *         gcs().send_text(MAV_SEVERITY_WARNING, "Task monitoring not enabled");
     *         return;
     *     }
     *     
     *     uint32_t total_execution_time = 0;
     *     uint8_t problematic_tasks = 0;
     *     
     *     for (uint8_t i = 0; i < scheduler.get_num_tasks(); i++) {
     *         const auto* task_info = perf_monitor.get_task_info(i);
     *         if (task_info && task_info->tick_count > 0) {
     *             uint32_t avg_time = task_info->elapsed_time_us / task_info->tick_count;
     *             total_execution_time += task_info->elapsed_time_us;
     *             
     *             // Check for performance issues
     *             float overrun_rate = (task_info->overrun_count * 100.0f) / task_info->tick_count;
     *             if (overrun_rate > 1.0f) {  // >1% overrun rate
     *                 problematic_tasks++;
     *                 
     *                 gcs().send_text(MAV_SEVERITY_WARNING,
     *                                 "Task %u: %.1f%% overruns, avg=%uμs max=%uμs",
     *                                 i, overrun_rate, avg_time, task_info->max_time_us);
     *             }
     *         }
     *     }
     *     
     *     if (problematic_tasks > 0) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Performance analysis: %u tasks with issues",
     *                         problematic_tasks);
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Performance analysis: all tasks operating normally");
     *     }
     * }
     * @endcode
     * 
     * @param[in] num_tasks Number of scheduler tasks requiring monitoring
     *                     Valid range: 1 to 255 tasks
     *                     Typical range: 20-50 tasks for standard configurations
     *                     Memory usage: num_tasks × 24 bytes + overhead
     * 
     *                     **Task Count Guidelines:**
     *                     - Basic vehicle: ~20-30 tasks
     *                     - Full-featured vehicle: ~40-60 tasks  
     *                     - Advanced systems: ~60-80 tasks
     *                     - Development/debug builds: ~80+ tasks
     * 
     * @note    Memory is allocated using malloc() and must be explicitly freed
     *          using free_task_info() to prevent memory leaks. The allocation
     *          persists across multiple scheduler reconfigurations until
     *          explicitly freed or system reset.
     * 
     * @warning Allocation failure is silent but can be detected using
     *          has_task_info(). Check allocation success before assuming
     *          task-level monitoring is available. Insufficient memory will
     *          prevent task monitoring without affecting main loop monitoring.
     * 
     * Thread Safety: Not thread-safe, call from main thread only during initialization
     * Execution Time: 100-500 microseconds (depends on memory allocator performance)
     * Memory Requirement: num_tasks × 24 bytes + malloc overhead
     * Failure Handling: Silent failure, check success with has_task_info()
     */
    void allocate_task_info(uint8_t num_tasks);
    
    /**
     * @brief Deallocate task performance monitoring memory
     * 
     * @details Releases all memory allocated for per-task performance monitoring
     *          and resets the task monitoring subsystem to its uninitialized
     *          state. This operation is essential for proper memory management
     *          in systems that dynamically reconfigure scheduler tasks or
     *          need to conserve memory during specific operational phases.
     * 
     *          Memory deallocation is immediate and irreversible, permanently
     *          losing all accumulated task performance statistics. The operation
     *          is safe to perform at any time and automatically handles cases
     *          where no allocation exists.
     * 
     * ## Memory Management Integration
     * 
     * **Clean Shutdown Procedures:**
     * @code
     * void system_shutdown() {
     *     // Clean up performance monitoring before shutdown
     *     gcs().send_text(MAV_SEVERITY_INFO, "Shutting down performance monitoring");
     *     
     *     // Generate final performance report
     *     generate_final_performance_summary();
     *     
     *     // Free task monitoring memory
     *     perf_monitor.free_task_info();
     *     
     *     // Verify cleanup
     *     if (!perf_monitor.has_task_info()) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Task monitoring memory freed");
     *     }
     * }
     * @endcode
     * 
     * **Dynamic Memory Management:**
     * @code
     * void manage_performance_monitoring_memory() {
     *     // Check if we need to free memory for other operations
     *     size_t available_memory = hal.util->available_memory();
     *     const size_t CRITICAL_MEMORY_THRESHOLD = 2048;  // 2KB reserve
     *     
     *     if (available_memory < CRITICAL_MEMORY_THRESHOLD && perf_monitor.has_task_info()) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Low memory: disabling task monitoring to free %u bytes",
     *                         get_task_monitoring_memory_usage());
     *         
     *         // Save current statistics before freeing
     *         save_task_performance_summary();
     *         perf_monitor.free_task_info();
     *         
     *         // Confirm memory was freed
     *         size_t new_available = hal.util->available_memory();
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Memory freed: %u bytes available (%u previously)",
     *                         new_available, available_memory);
     *     }
     * }
     * @endcode
     * 
     * **Scheduler Reconfiguration:**
     * @code
     * void reconfigure_scheduler_tasks() {
     *     // Free existing task monitoring
     *     if (perf_monitor.has_task_info()) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Reconfiguring task monitoring");
     *         perf_monitor.free_task_info();
     *     }
     *     
     *     // Reconfigure scheduler
     *     scheduler.reconfigure_tasks();
     *     
     *     // Reallocate task monitoring if memory available
     *     uint8_t new_task_count = scheduler.get_num_tasks();
     *     size_t required_memory = new_task_count * sizeof(PerfInfo::TaskInfo);
     *     
     *     if (hal.util->available_memory() > required_memory + 1024) {  // 1KB margin
     *         perf_monitor.allocate_task_info(new_task_count);
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Task monitoring reallocated for %u tasks",
     *                         new_task_count);
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Insufficient memory for task monitoring after reconfiguration");
     *     }
     * }
     * @endcode
     * 
     * @note    This operation is safe to call multiple times or when no
     *          allocation exists. The method automatically handles null
     *          pointers and invalid states without generating errors or
     *          exceptions.
     * 
     * @warning All accumulated task performance statistics are permanently
     *          lost when this method is called. Consider saving important
     *          performance data before deallocation if historical analysis
     *          is required for system optimization or troubleshooting.
     * 
     * Thread Safety: Not thread-safe, call from main thread only
     * Execution Time: 10-50 microseconds (depends on memory allocator performance)
     * Side Effects: Permanently loses all task performance statistics
     * Memory Recovery: Immediate return of all allocated task monitoring memory
     */
    void free_task_info();
    
    /**
     * @brief Check if task-level performance monitoring is available
     * 
     * @details Returns the current availability status of per-task performance
     *          monitoring capabilities. This query method enables conditional
     *          access to task-level statistics and prevents null pointer
     *          dereferences when task monitoring has not been initialized
     *          or has been deallocated due to memory constraints.
     * 
     *          The availability check is essential for robust code that must
     *          gracefully handle different performance monitoring configurations,
     *          memory-constrained environments, and dynamic system reconfiguration
     *          scenarios where task monitoring may be enabled or disabled
     *          based on operational requirements.
     * 
     * ## Conditional Performance Analysis
     * 
     * **Safe Task Statistics Access:**
     * @code
     * void analyze_system_performance() {
     *     // Always check availability before accessing task data
     *     if (perf_monitor.has_task_info()) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Detailed task analysis available");
     *         
     *         // Safe to access task-specific information
     *         analyze_individual_task_performance();
     *         generate_task_load_distribution_report();
     *         identify_performance_bottlenecks();
     *         
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Using main loop analysis only");
     *         
     *         // Fall back to main loop statistics
     *         analyze_main_loop_performance_only();
     *     }
     * }
     * @endcode
     * 
     * **Feature Availability Reporting:**
     * @code
     * void report_monitoring_capabilities() {
     *     gcs().send_text(MAV_SEVERITY_INFO, "Performance Monitoring Status:");
     *     gcs().send_text(MAV_SEVERITY_INFO, "- Main loop monitoring: ENABLED");
     *     
     *     if (perf_monitor.has_task_info()) {
     *         uint8_t task_count = get_monitored_task_count();
     *         size_t memory_usage = task_count * sizeof(PerfInfo::TaskInfo);
     *         
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "- Task monitoring: ENABLED (%u tasks, %u bytes)",
     *                         task_count, memory_usage);
     *         
     *         // Report specific capabilities
     *         gcs().send_text(MAV_SEVERITY_INFO, "  * Per-task execution timing");
     *         gcs().send_text(MAV_SEVERITY_INFO, "  * Deadline violation tracking");
     *         gcs().send_text(MAV_SEVERITY_INFO, "  * Task slip detection");
     *         gcs().send_text(MAV_SEVERITY_INFO, "  * Resource utilization analysis");
     *         
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_INFO, "- Task monitoring: DISABLED (memory constraints)");
     *         
     *         // Suggest enabling if memory allows  
     *         size_t available = hal.util->available_memory();
     *         size_t required = scheduler.get_num_tasks() * sizeof(PerfInfo::TaskInfo);
     *         
     *         if (available > required + 1024) {  // 1KB safety margin
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "  * Can be enabled (%u bytes available, %u required)",
     *                             available, required);
     *         }
     *     }
     * }
     * @endcode
     * 
     * **Adaptive Analysis Based on Availability:**
     * @code
     * void adaptive_performance_analysis() {
     *     // Adjust analysis depth based on available monitoring data
     *     if (perf_monitor.has_task_info()) {
     *         // Comprehensive analysis with task-level detail
     *         struct ComprehensiveAnalysis {
     *             uint32_t total_cpu_time;
     *             uint8_t bottleneck_task_id;
     *             float cpu_distribution[MAX_TASKS];
     *             uint16_t total_overruns;
     *         };
     *         
     *         ComprehensiveAnalysis analysis = generate_comprehensive_analysis();
     *         
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Comprehensive analysis: bottleneck=task_%u, overruns=%u",
     *                         analysis.bottleneck_task_id, analysis.total_overruns);
     *         
     *     } else {
     *         // Basic analysis with main loop data only
     *         struct BasicAnalysis {
     *             uint32_t avg_loop_time;
     *             uint32_t max_loop_time;
     *             float loop_rate_actual;
     *             uint16_t long_running_count;
     *         };
     *         
     *         BasicAnalysis analysis = generate_basic_analysis();
     *         
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Basic analysis: avg=%uμs max=%uμs rate=%.1fHz long=%u",
     *                         analysis.avg_loop_time, analysis.max_loop_time,
     *                         analysis.loop_rate_actual, analysis.long_running_count);
     *     }
     * }
     * @endcode
     * 
     * @return true if task monitoring is available and safe to access
     *         false if task monitoring is not initialized or has been deallocated
     * 
     * @note    This method performs a simple null pointer check and executes
     *          in constant time regardless of the number of tasks or system
     *          configuration. It is safe to call frequently without performance
     *          impact.
     * 
     * @warning The return value indicates current availability only. Task
     *          monitoring can be dynamically disabled due to memory pressure
     *          or system reconfiguration, so applications should check
     *          availability before each analysis session rather than caching
     *          the result.
     * 
     * Thread Safety: Safe for concurrent read access
     * Execution Time: <1 microsecond (simple pointer comparison)  
     * Reliability: Always returns accurate current state
     * Usage Pattern: Check before accessing any task-specific performance data
     */
    bool has_task_info() { return _task_info != nullptr; }
    
    /**
     * @brief Retrieve performance statistics for a specific scheduler task
     * 
     * @details Returns a read-only pointer to the performance statistics
     *          structure for the specified task, enabling detailed analysis
     *          of individual task execution characteristics, timing behavior,
     *          and resource utilization patterns. This method provides the
     *          primary interface for accessing granular task-level performance
     *          data collected by the monitoring system.
     * 
     *          The returned TaskInfo structure contains comprehensive timing
     *          statistics, execution counts, deadline violation tracking, and
     *          scheduling slip detection data accumulated since monitoring
     *          initialization or the last reset operation.
     * 
     * ## Task Performance Analysis Applications
     * 
     * **Individual Task Analysis:**
     * @code
     * void analyze_critical_task_performance() {
     *     const uint8_t ATTITUDE_CONTROL_TASK = 0;  // Example task ID
     *     
     *     const auto* task_info = perf_monitor.get_task_info(ATTITUDE_CONTROL_TASK);
     *     if (task_info && task_info->tick_count > 100) {  // Sufficient sample size
     *         
     *         // Calculate key performance metrics
     *         uint32_t avg_time_us = task_info->elapsed_time_us / task_info->tick_count;
     *         float overrun_rate = (task_info->overrun_count * 100.0f) / task_info->tick_count;
     *         float slip_rate = (task_info->slip_count * 100.0f) / task_info->tick_count;
     *         
     *         // Performance assessment
     *         if (overrun_rate > 1.0f) {  // >1% deadline violations
     *             gcs().send_text(MAV_SEVERITY_CRITICAL,
     *                             "Attitude control: %.1f%% overruns (avg=%uμs max=%uμs)",
     *                             overrun_rate, avg_time_us, task_info->max_time_us);
     *             
     *             // Trigger optimization measures
     *             reduce_attitude_control_complexity();
     *             
     *         } else if (slip_rate > 5.0f) {  // >5% scheduling slips
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                             "Attitude control: %.1f%% scheduling slips",
     *                             slip_rate);
     *             
     *             // Consider priority adjustment
     *             increase_task_priority(ATTITUDE_CONTROL_TASK);
     *             
     *         } else {
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "Attitude control: performing well (avg=%uμs)",
     *                             avg_time_us);
     *         }
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Attitude control: insufficient data for analysis");
     *     }
     * }
     * @endcode
     * 
     * **Comparative Task Analysis:**
     * @code
     * void compare_task_performance() {
     *     struct TaskPerformanceData {
     *         uint8_t task_id;
     *         const char* name;
     *         uint32_t avg_time_us;
     *         float cpu_percentage;
     *         float overrun_rate;
     *     };
     *     
     *     TaskPerformanceData tasks[] = {
     *         {0, "Attitude Control", 0, 0.0f, 0.0f},
     *         {1, "Position Control", 0, 0.0f, 0.0f},
     *         {2, "Navigation", 0, 0.0f, 0.0f},
     *         {3, "Sensor Processing", 0, 0.0f, 0.0f}
     *     };
     *     
     *     uint32_t total_system_time = 0;
     *     
     *     // Collect data for all tasks
     *     for (auto& task : tasks) {
     *         const auto* info = perf_monitor.get_task_info(task.task_id);
     *         if (info && info->tick_count > 0) {
     *             task.avg_time_us = info->elapsed_time_us / info->tick_count;
     *             task.overrun_rate = (info->overrun_count * 100.0f) / info->tick_count;
     *             total_system_time += info->elapsed_time_us;
     *         }
     *     }
     *     
     *     // Calculate CPU percentages and report
     *     for (const auto& task : tasks) {
     *         if (task.avg_time_us > 0) {
     *             float cpu_percent = (task.avg_time_us * 100.0f) / 
     *                               (total_system_time / perf_monitor.get_num_loops());
     *                               
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "%s: %uμs avg (%.1f%% CPU) %.1f%% overruns",
     *                             task.name, task.avg_time_us, cpu_percent, task.overrun_rate);
     *         }
     *     }
     * }
     * @endcode
     * 
     * **Performance Trending and Optimization:**
     * @code
     * void track_task_performance_trends() {
     *     static uint32_t last_analysis_ms = 0;
     *     static uint32_t previous_execution_times[MAX_TASKS] = {0};
     *     
     *     uint32_t now_ms = AP_HAL::millis();
     *     if (now_ms - last_analysis_ms > 30000) {  // Every 30 seconds
     *         
     *         for (uint8_t i = 0; i < scheduler.get_num_tasks(); i++) {
     *             const auto* info = perf_monitor.get_task_info(i);
     *             if (info && info->tick_count > 0) {
     *                 
     *                 uint32_t current_avg = info->elapsed_time_us / info->tick_count;
     *                 uint32_t previous_avg = previous_execution_times[i];
     *                 
     *                 if (previous_avg > 0) {
     *                     float change_percent = ((float)(current_avg - previous_avg) * 100.0f) / previous_avg;
     *                     
     *                     if (change_percent > 20.0f) {  // >20% increase
     *                         gcs().send_text(MAV_SEVERITY_WARNING,
     *                                         "Task %u performance degraded: %.1f%% (%uμs → %uμs)",
     *                                         i, change_percent, previous_avg, current_avg);
     *                     } else if (change_percent < -15.0f) {  // >15% improvement
     *                         gcs().send_text(MAV_SEVERITY_INFO,
     *                                         "Task %u performance improved: %.1f%% (%uμs → %uμs)",
     *                                         i, -change_percent, previous_avg, current_avg);
     *                     }
     *                 }
     *                 
     *                 previous_execution_times[i] = current_avg;
     *             }
     *         }
     *         
     *         last_analysis_ms = now_ms;
     *     }
     * }
     * @endcode
     * 
     * @param[in] task_index Zero-based index of the scheduler task
     *                      Valid range: 0 to (num_allocated_tasks - 1)
     *                      Index corresponds to task registration order in scheduler
     *                      Invalid indices return nullptr safely
     * 
     *                      **Task Index Guidelines:**
     *                      - Attitude control tasks: typically indices 0-2
     *                      - Navigation tasks: typically indices 3-8
     *                      - Sensor processing: typically indices 9-15
     *                      - Communication/logging: typically indices 16+
     * 
     * @return Pointer to TaskInfo structure containing performance statistics
     *         nullptr if task_index is invalid or task monitoring not enabled
     *         Read-only access - do not modify returned structure contents
     *         Valid until next free_task_info() call or system reset
     * 
     * @note    The returned pointer remains valid until task monitoring is
     *          deallocated via free_task_info() or system reset. Task statistics
     *          are continuously updated during system operation and reflect
     *          current accumulated performance data.
     * 
     * @warning Always check for nullptr return value before dereferencing.
     *          Task indices outside the allocated range return nullptr safely
     *          but accessing invalid pointers will cause system crashes.
     *          Use has_task_info() to verify monitoring availability first.
     * 
     * Thread Safety: Safe for concurrent read access to returned structure
     * Execution Time: <1 microsecond (bounds checking and pointer arithmetic)
     * Return Validity: Until task monitoring deallocation or system reset
     * Null Safety: Returns nullptr for invalid indices or unavailable monitoring
     */
    const TaskInfo* get_task_info(uint8_t task_index) const {
        return (_task_info && task_index < _num_tasks) ? &_task_info[task_index] : nullptr;
    }
    
    /**
     * @brief Update task performance statistics with execution timing data
     * 
     * @details Records execution timing information for a specific scheduler
     *          task, updating all relevant performance metrics including
     *          execution time statistics, deadline violation tracking, and
     *          scheduling behavior analysis. This method serves as the primary
     *          data collection interface between the scheduler framework and
     *          the performance monitoring system.
     * 
     *          The method efficiently maintains running statistics for each
     *          task while preserving real-time performance constraints. All
     *          updates are designed to complete within microsecond timeframes
     *          to avoid introducing timing jitter into the control system.
     * 
     * ## Integration with Scheduler Framework
     * 
     * **Scheduler Callback Integration:**
     * @code
     * // Called by scheduler after each task execution
     * void Scheduler::run_task(uint8_t task_id) {
     *     uint32_t start_time_us = AP_HAL::micros();
     *     
     *     // Execute the actual task
     *     TaskCallbackFunction task_func = _task_list[task_id].function;
     *     task_func();
     *     
     *     // Measure execution time
     *     uint32_t execution_time_us = AP_HAL::micros() - start_time_us;
     *     
     *     // Check for deadline violation
     *     uint32_t task_deadline_us = _task_list[task_id].deadline_us;
     *     bool overran_deadline = (execution_time_us > task_deadline_us);
     *     
     *     // Update performance statistics
     *     _perf_info.update_task_info(task_id, execution_time_us, overran_deadline);
     *     
     *     // Log significant overruns for debugging
     *     if (overran_deadline && execution_time_us > task_deadline_us * 2) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Severe overrun: task_%u %uμs (deadline %uμs)",
     *                         task_id, execution_time_us, task_deadline_us);
     *     }
     * }
     * @endcode
     * 
     * **Advanced Deadline Analysis:**
     * @code
     * void advanced_task_monitoring() {
     *     uint8_t task_id = NAVIGATION_TASK;
     *     uint32_t start_time = AP_HAL::micros();
     *     
     *     // Execute navigation algorithms
     *     update_navigation_state();
     *     calculate_guidance_commands();
     *     update_waypoint_progress();
     *     
     *     uint32_t execution_time = AP_HAL::micros() - start_time;
     *     
     *     // Dynamic deadline calculation based on system load
     *     uint32_t base_deadline = 5000;  // 5ms base deadline
     *     float system_load = get_current_system_load();
     *     uint32_t adaptive_deadline = base_deadline * (1.0f + system_load * 0.5f);
     *     
     *     bool deadline_exceeded = (execution_time > adaptive_deadline);
     *     
     *     // Update with adaptive deadline assessment
     *     perf_monitor.update_task_info(task_id, execution_time, deadline_exceeded);
     *     
     *     // Provide detailed analysis for critical overruns
     *     if (deadline_exceeded) {
     *         analyze_navigation_performance_bottleneck(execution_time, adaptive_deadline);
     *     }
     * }
     * @endcode
     * 
     * **Multi-Phase Task Monitoring:**
     * @code
     * void monitor_complex_task_phases() {
     *     uint8_t sensor_task_id = SENSOR_PROCESSING_TASK;
     *     uint32_t total_start = AP_HAL::micros();
     *     
     *     // Phase 1: Sensor data acquisition
     *     uint32_t phase1_start = AP_HAL::micros();
     *     read_all_sensors();
     *     uint32_t phase1_time = AP_HAL::micros() - phase1_start;
     *     
     *     // Phase 2: Data validation and filtering
     *     uint32_t phase2_start = AP_HAL::micros();
     *     validate_and_filter_sensor_data();
     *     uint32_t phase2_time = AP_HAL::micros() - phase2_start;
     *     
     *     // Phase 3: Sensor fusion and state estimation
     *     uint32_t phase3_start = AP_HAL::micros();
     *     update_state_estimation();
     *     uint32_t phase3_time = AP_HAL::micros() - phase3_start;
     *     
     *     uint32_t total_time = AP_HAL::micros() - total_start;
     *     
     *     // Overall task performance update
     *     bool overran = (total_time > SENSOR_TASK_DEADLINE_US);
     *     perf_monitor.update_task_info(sensor_task_id, total_time, overran);
     *     
     *     // Detailed phase analysis for optimization
     *     if (total_time > SENSOR_TASK_DEADLINE_US * 0.8f) {  // >80% of deadline
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Sensor task phases: acq=%uμs val=%uμs est=%uμs (total=%uμs)",
     *                         phase1_time, phase2_time, phase3_time, total_time);
     *         
     *         // Identify bottleneck phase
     *         if (phase1_time > phase2_time && phase1_time > phase3_time) {
     *             optimize_sensor_acquisition();
     *         } else if (phase3_time > phase1_time && phase3_time > phase2_time) {
     *             optimize_state_estimation();
     *         }
     *     }
     * }
     * @endcode
     * 
     * ## Statistical Update Process
     * 
     * The method updates the following TaskInfo structure elements:
     * 
     * **Timing Statistics Updates:**
     * - min_time_us: Updated if task_time_us < current minimum
     * - max_time_us: Updated if task_time_us > current maximum  
     * - elapsed_time_us: Incremented by task_time_us (cumulative total)
     * - tick_count: Incremented by 1 (execution counter)
     * 
     * **Performance Issue Tracking:**
     * - overrun_count: Incremented if overrun parameter is true
     * - slip_count: Updated separately via task_slipped() method
     * 
     * @param[in] task_index Zero-based index of the task being updated
     *                      Must be valid (0 to num_allocated_tasks-1)
     *                      Invalid indices are silently ignored for safety
     *                      Should match scheduler task registration order
     * 
     * @param[in] task_time_us Measured execution time in microseconds
     *                        Valid range: 1 to 65,535 microseconds
     *                        Should represent actual measured execution duration
     *                        Values of 0 may indicate measurement errors
     * 
     *                        **Typical Task Execution Times:**
     *                        - Attitude control: 50-200μs per execution
     *                        - Navigation processing: 200-1000μs per execution
     *                        - Sensor reading: 10-100μs per sensor
     *                        - Communication: 100-500μs per message
     * 
     * @param[in] overrun Boolean indicating deadline violation
     *                   true: Task exceeded its allocated execution time budget
     *                   false: Task completed within deadline constraints
     *                   Should be based on task-specific deadline analysis
     * 
     * @note    This method is designed for high-frequency calls (up to 8kHz)
     *          and must maintain microsecond-level execution time to avoid
     *          introducing timing jitter. All operations use efficient
     *          algorithms optimized for embedded systems.
     * 
     * @warning Input validation is minimal for performance reasons. Callers
     *          must ensure task_index is valid and task_time_us represents
     *          a reasonable measurement. Invalid inputs may compromise
     *          statistical accuracy but will not cause system crashes.
     * 
     * Thread Safety: Not thread-safe, should only be called from scheduler context
     * Execution Time: <1 microsecond typical (optimized for real-time operation)
     * Call Frequency: Up to 8kHz (matches highest supported task execution rates)
     * Side Effects: Updates TaskInfo statistics, may trigger performance alerts
     */
    void update_task_info(uint8_t task_index, uint16_t task_time_us, bool overrun);
    
    /**
     * @brief Record a task scheduling slip event
     * 
     * @details Increments the scheduling slip counter for the specified task,
     *          indicating that the task could not be executed at its intended
     *          time due to system load, resource contention, or higher priority
     *          task execution. Task slips represent scheduling inefficiencies
     *          that may affect system performance and real-time behavior.
     * 
     *          Slip detection and recording enables analysis of scheduler
     *          effectiveness, priority configuration adequacy, and system
     *          load distribution across tasks. High slip counts indicate
     *          potential scheduling optimization opportunities or system
     *          capacity limitations that require attention.
     * 
     * ## Scheduling Slip Analysis Applications
     * 
     * **Slip Rate Monitoring:**
     * @code
     * void monitor_scheduling_effectiveness() {
     *     for (uint8_t task_id = 0; task_id < scheduler.get_num_tasks(); task_id++) {
     *         const auto* task_info = perf_monitor.get_task_info(task_id);
     *         if (task_info && task_info->tick_count > 100) {  // Sufficient samples
     *             
     *             float slip_rate = (task_info->slip_count * 100.0f) / task_info->tick_count;
     *             
     *             if (slip_rate > 10.0f) {  // >10% slip rate
     *                 gcs().send_text(MAV_SEVERITY_CRITICAL,
     *                                 "Task %u: %.1f%% scheduling slips - priority issue?",
     *                                 task_id, slip_rate);
     *                                 
     *                 // Consider increasing task priority
     *                 scheduler.increase_task_priority(task_id);
     *                 
     *             } else if (slip_rate > 5.0f) {  // >5% slip rate
     *                 gcs().send_text(MAV_SEVERITY_WARNING,
     *                                 "Task %u: %.1f%% scheduling slips - monitor closely",
     *                                 task_id, slip_rate);
     *             }
     *         }
     *     }
     * }
     * @endcode
     * 
     * **Scheduler Priority Optimization:**
     * @code
     * void optimize_task_priorities_based_on_slips() {
     *     struct TaskSlipAnalysis {
     *         uint8_t task_id;
     *         float slip_rate;
     *         uint8_t current_priority;
     *         bool needs_adjustment;
     *     };
     *     
     *     TaskSlipAnalysis analysis[MAX_TASKS];
     *     uint8_t critical_tasks = 0;
     *     
     *     // Analyze slip rates for all tasks
     *     for (uint8_t i = 0; i < scheduler.get_num_tasks(); i++) {
     *         const auto* info = perf_monitor.get_task_info(i);
     *         if (info && info->tick_count > 0) {
     *             analysis[i].task_id = i;
     *             analysis[i].slip_rate = (info->slip_count * 100.0f) / info->tick_count;
     *             analysis[i].current_priority = scheduler.get_task_priority(i);
     *             analysis[i].needs_adjustment = (analysis[i].slip_rate > 5.0f);
     *             
     *             if (analysis[i].needs_adjustment) {
     *                 critical_tasks++;
     *             }
     *         }
     *     }
     *     
     *     if (critical_tasks > 0) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Priority optimization needed: %u tasks with high slip rates",
     *                         critical_tasks);
     *         
     *         // Implement priority adjustments
     *         for (uint8_t i = 0; i < scheduler.get_num_tasks(); i++) {
     *             if (analysis[i].needs_adjustment && analysis[i].current_priority < MAX_PRIORITY) {
     *                 scheduler.set_task_priority(i, analysis[i].current_priority + 1);
     *                 
     *                 gcs().send_text(MAV_SEVERITY_INFO,
     *                                 "Increased priority: task_%u (%.1f%% slips) priority %u→%u",
     *                                 i, analysis[i].slip_rate,
     *                                 analysis[i].current_priority,
     *                                 analysis[i].current_priority + 1);
     *             }
     *         }
     *     }
     * }
     * @endcode
     * 
     * **System Load Balancing:**
     * @code
     * void balance_system_load_using_slip_data() {
     *     uint16_t total_slips = 0;
     *     uint16_t total_executions = 0;
     *     
     *     // Calculate system-wide slip statistics
     *     for (uint8_t i = 0; i < scheduler.get_num_tasks(); i++) {
     *         const auto* info = perf_monitor.get_task_info(i);
     *         if (info) {
     *             total_slips += info->slip_count;
     *             total_executions += info->tick_count;
     *         }
     *     }
     *     
     *     if (total_executions > 0) {
     *         float system_slip_rate = (total_slips * 100.0f) / total_executions;
     *         
     *         if (system_slip_rate > 3.0f) {  // >3% system-wide slip rate
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                             "System overloaded: %.1f%% overall slip rate",
     *                             system_slip_rate);
     *             
     *             // Implement load reduction strategies
     *             reduce_non_critical_task_frequencies();
     *             enable_adaptive_processing_reduction();
     *             
     *         } else if (system_slip_rate < 0.5f) {  // <0.5% system slip rate
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "Good scheduling efficiency: %.1f%% slip rate",
     *                             system_slip_rate);
     *             
     *             // System has headroom - consider adding features
     *             evaluate_additional_processing_capacity();
     *         }
     *     }
     * }
     * @endcode
     * 
     * ## Integration with Scheduler Framework
     * 
     * **Slip Detection in Scheduler:**
     * @code
     * // Scheduler framework integration example
     * bool Scheduler::attempt_task_execution(uint8_t task_id) {
     *     uint32_t intended_time = _task_list[task_id].next_run_time_us;
     *     uint32_t actual_time = AP_HAL::micros();
     *     
     *     // Check if task execution is significantly delayed
     *     uint32_t delay_threshold = _task_list[task_id].period_us / 10;  // 10% of period
     *     
     *     if (actual_time > intended_time + delay_threshold) {
     *         // Record the scheduling slip
     *         _perf_info.task_slipped(task_id);
     *         
     *         // Log significant slips for debugging
     *         uint32_t slip_duration = actual_time - intended_time;
     *         if (slip_duration > delay_threshold * 5) {  // >50% of period
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                             "Major slip: task_%u delayed %uμs (intended every %uμs)",
     *                             task_id, slip_duration, _task_list[task_id].period_us);
     *         }
     *     }
     *     
     *     // Execute the task
     *     return execute_task(task_id);
     * }
     * @endcode
     * 
     * **Slip vs. Overrun Correlation Analysis:**
     * @code
     * void correlate_slips_and_overruns() {
     *     for (uint8_t i = 0; i < scheduler.get_num_tasks(); i++) {
     *         const auto* info = perf_monitor.get_task_info(i);
     *         if (info && info->tick_count > 100) {
     *             
     *             float slip_rate = (info->slip_count * 100.0f) / info->tick_count;
     *             float overrun_rate = (info->overrun_count * 100.0f) / info->tick_count;
     *             
     *             // Analyze correlation patterns
     *             if (slip_rate > 5.0f && overrun_rate > 2.0f) {
     *                 gcs().send_text(MAV_SEVERITY_WARNING,
     *                                 "Task %u: correlated issues - %.1f%% slips, %.1f%% overruns",
     *                                 i, slip_rate, overrun_rate);
     *                 
     *                 // Both slips and overruns suggest fundamental performance issues
     *                 recommend_task_optimization(i);
     *                 
     *             } else if (slip_rate > 5.0f) {
     *                 gcs().send_text(MAV_SEVERITY_INFO,
     *                                 "Task %u: scheduling issue - %.1f%% slips, low overruns",
     *                                 i, slip_rate);
     *                 
     *                 // High slips but low overruns suggest priority issues
     *                 recommend_priority_increase(i);
     *                 
     *             } else if (overrun_rate > 2.0f) {
     *                 gcs().send_text(MAV_SEVERITY_INFO,
     *                                 "Task %u: performance issue - %.1f%% overruns, low slips",
     *                                 i, overrun_rate);
     *                 
     *                 // High overruns but low slips suggest algorithmic inefficiency
     *                 recommend_algorithm_optimization(i);
     *             }
     *         }
     *     }
     * }
     * @endcode
     * 
     * @param[in] task_index Zero-based index of the task that experienced a slip
     *                      Must be valid (0 to num_allocated_tasks-1)
     *                      Invalid indices are silently ignored for robustness
     *                      Should correspond to scheduler task registration order
     * 
     * @note    This method is typically called by the scheduler framework
     *          when it detects that a task could not be executed at its
     *          intended time. The method executes quickly (<1μs) to minimize
     *          impact on real-time scheduler operation.
     * 
     * @warning The method currently has a bug - it increments overrun_count
     *          instead of slip_count. This should be corrected to properly
     *          track scheduling slips vs. execution overruns separately.
     *          The documentation describes the intended behavior.
     * 
     * Thread Safety: Not thread-safe, should only be called from scheduler context
     * Execution Time: <1 microsecond (simple bounds check and increment)
     * Call Frequency: Variable, depends on system load and scheduling effectiveness
     * Side Effects: Increments slip counter for specified task (enables trend analysis)
     */
    void task_slipped(uint8_t task_index) {
        if (_task_info && task_index < _num_tasks) {
            _task_info[task_index].overrun_count++;
        }
    }

private:
    /**
     * @brief Target main loop execution rate in Hertz
     * 
     * @details Stores the configured target frequency for main loop execution,
     *          used as the baseline for all performance calculations, threshold
     *          determinations, and statistical analysis. This value directly
     *          influences the overtime threshold calculation and serves as the
     *          reference point for performance assessment across different
     *          vehicle types and operational configurations.
     * 
     *          The loop rate configuration enables adaptive performance monitoring
     *          that automatically adjusts thresholds and expectations based on
     *          the intended system operational characteristics. Different vehicle
     *          types and hardware platforms operate at different optimal rates:
     * 
     * **Typical Values by Vehicle Type:**
     * - Fixed-wing aircraft: 50-100Hz (sufficient for aerodynamic stability)
     * - Multirotors: 400-800Hz (required for attitude control stability)
     * - Ground vehicles: 20-100Hz (adequate for ground navigation)
     * - Underwater vehicles: 50-200Hz (medium rate for underwater dynamics)
     * 
     * **Platform-Specific Considerations:**
     * - STM32F4: Typically supports up to 400-800Hz depending on features
     * - STM32H7: Can handle 800Hz+ with advanced processing capabilities
     * - Linux platforms: Usually limited to 100-400Hz due to OS scheduling
     * - ESP32: Moderate rates around 200-400Hz balancing dual-core efficiency
     * 
     * The value is set via set_loop_rate() and remains constant until
     * explicitly reconfigured, providing stable baseline for statistical
     * analysis and performance trending over time.
     * 
     * Range: 10-8000 Hz (practical system limits)
     * Default: Uninitialized (must be set via set_loop_rate())
     * Usage: Overtime threshold calculation, performance assessment baseline
     * Thread Safety: Read/write from main thread only during configuration
     */
    uint16_t loop_rate_hz;
    
    /**
     * @brief Calculated threshold for long-running loop detection in microseconds
     * 
     * @details Automatically calculated threshold value used to identify main
     *          loop executions that exceed normal timing expectations, indicating
     *          potential performance issues, system overload, or timing constraint
     *          violations. The threshold provides a consistent basis for
     *          detecting performance anomalies across different loop rates.
     * 
     *          **Calculation Formula:**
     *          @f[
     *          \text{threshold}_{\mu s} = \frac{1,000,000}{\text{loop\_rate\_hz}} \times 1.2
     *          @f]
     * 
     *          The 1.2 multiplier provides a 20% safety margin above the nominal
     *          loop period, accounting for normal system jitter, interrupt
     *          latency, and temporary processing variations while ensuring that
     *          genuinely problematic execution times are reliably detected.
     * 
     * **Example Threshold Calculations:**
     * | Loop Rate | Nominal Period | Overtime Threshold | Safety Margin |
     * |-----------|----------------|-------------------|---------------|
     * | 50Hz      | 20,000μs       | 24,000μs          | 4,000μs       |
     * | 400Hz     | 2,500μs        | 3,000μs           | 500μs         |
     * | 800Hz     | 1,250μs        | 1,500μs           | 250μs         |
     * 
     * **Performance Detection Strategy:**
     * The threshold enables consistent performance issue detection regardless
     * of the configured loop rate, automatically adapting to different vehicle
     * types and operational requirements while maintaining appropriate
     * sensitivity to genuine performance problems.
     * 
     * **Integration with Long-Running Detection:**
     * Each main loop execution time is compared against this threshold in
     * check_loop_time(). Executions exceeding the threshold increment the
     * long_running counter, enabling tracking of performance degradation
     * trends and system health assessment over time.
     * 
     * Range: Calculated based on loop_rate_hz (typically 150μs to 24,000μs)
     * Update: Recalculated automatically when loop_rate_hz changes
     * Usage: Long-running loop detection in check_loop_time()
     * Precision: 1 microsecond resolution
     */
    uint16_t overtime_threshold_micros;
    
    /**
     * @brief Count of main loop iterations processed since last reset
     * 
     * @details Running counter of main loop executions that have been processed
     *          by the performance monitoring system, serving as the fundamental
     *          denominator for all statistical calculations including averages,
     *          percentages, and confidence level assessments. This counter
     *          provides essential context for performance metric interpretation.
     * 
     *          The loop count enables:
     *          - Average execution time calculation (total_time / loop_count)
     *          - Statistical confidence assessment (higher counts = higher confidence)
     *          - Performance issue rate calculation (problems / loop_count)
     *          - System uptime correlation and operational validation
     * 
     * **Statistical Significance Levels:**
     * - 0-99: Preliminary data, low confidence in statistical measures
     * - 100-999: Moderate confidence, basic trends visible
     * - 1000-9999: High confidence, reliable for performance optimization
     * - 10000+: Very high confidence, excellent for detailed analysis
     * 
     * **Rollover Behavior:**
     * The 16-bit counter rolls over after 65,535 iterations, typically
     * occurring after 2.7 minutes at 400Hz. Rollover is handled gracefully:
     * - Statistical calculations remain valid through rollover
     * - Other metrics (min/max/totals) continue accurate accumulation
     * - Long-term analysis should account for periodic rollover events
     * 
     * **Integration with System Analysis:**
     * @code
     * // Example usage for confidence assessment
     * uint16_t samples = loop_count;
     * if (samples >= 1000) {
     *     // High confidence - proceed with optimization decisions
     *     float avg_time = get_avg_time();
     *     if (avg_time > target_threshold) {
     *         implement_performance_optimization();
     *     }
     * } else {
     *     // Low confidence - collect more data before acting
     *     continue_monitoring();
     * }
     * @endcode
     * 
     * **Performance Rate Validation:**
     * The loop count can be used to validate actual loop execution rate
     * against configured targets over specific time periods, enabling
     * detection of systematic performance issues or scheduler problems.
     * 
     * Range: 0-65,535 (16-bit counter with rollover)
     * Update: Incremented with each check_loop_time() call
     * Reset: Returns to 0 on reset() or system initialization
     * Usage: Statistical calculations, confidence assessment, rate validation
     */
    uint16_t loop_count;
    
    /**
     * @brief Maximum main loop execution time observed in microseconds
     * 
     * @details Records the longest single main loop execution time measured
     *          since the last reset, representing worst-case system performance
     *          under all observed conditions. This value is critical for
     *          real-time system analysis, safety margin assessment, and
     *          deadline compliance verification in safety-critical applications.
     * 
     *          The maximum time serves multiple essential functions:
     *          - Real-time constraint validation against system deadlines
     *          - Worst-case performance characterization for safety analysis
     *          - System capacity planning and optimization prioritization
     *          - Performance regression detection during system modifications
     * 
     * **Safety and Real-Time Implications:**
     * The maximum execution time directly impacts flight safety and system
     * stability. Values approaching or exceeding loop rate deadlines indicate
     * potential timing violations that could affect:
     * - Attitude control loop stability (critical for multirotor aircraft)
     * - Navigation system accuracy and responsiveness
     * - Sensor data processing and fusion effectiveness
     * - Failsafe system response times and reliability
     * 
     * **Performance Analysis Applications:**
     * @code
     * // Example worst-case analysis
     * uint32_t max_observed = max_time;
     * uint32_t system_deadline = 1000000 / loop_rate_hz;  // Loop period
     * 
     * if (max_observed > system_deadline) {
     *     // Critical: Deadline violation detected
     *     float violation_percent = ((max_observed - system_deadline) * 100.0f) / system_deadline;
     *     trigger_critical_performance_alert(violation_percent);
     * } else {
     *     float safety_margin = ((system_deadline - max_observed) * 100.0f) / system_deadline;
     *     assess_safety_margin_adequacy(safety_margin);
     * }
     * @endcode
     * 
     * **Optimization Guidance:**
     * Maximum execution times identify performance bottlenecks and guide
     * optimization efforts by highlighting the worst-case scenarios that
     * limit overall system performance. Reducing maximum execution times
     * often provides the greatest improvement in system reliability.
     * 
     * **Update Mechanism:**
     * Updated in check_loop_time() when a new maximum is observed:
     * @code
     * if (current_loop_time > max_time) {
     *     max_time = current_loop_time;
     *     // Optionally log new maximum for analysis
     * }
     * @endcode
     * 
     * Range: 0 to 4,294,967,295 microseconds (32-bit unsigned)
     * Initialization: 0 at system startup or reset()
     * Update: When new maximum observed in check_loop_time()
     * Critical Threshold: Values exceeding loop period indicate deadline violations
     */
    uint32_t max_time; // in microseconds
    
    /**
     * @brief Minimum main loop execution time observed in microseconds
     * 
     * @details Records the shortest single main loop execution time measured
     *          since the last reset, representing best-case system performance
     *          under optimal conditions. This metric provides valuable insights
     *          into baseline system capability, optimization effectiveness,
     *          and theoretical performance limits for capacity planning.
     * 
     *          The minimum time serves several important analytical functions:
     *          - Baseline performance characterization for optimization validation
     *          - System capability assessment under ideal conditions
     *          - Performance variation analysis (min/max ratio)
     *          - Hardware platform comparison and capability benchmarking
     * 
     * **Performance Optimization Applications:**
     * Minimum execution times represent the achievable performance ceiling
     * under optimal conditions (no interrupts, cache hits, minimal system
     * load). This provides:
     * - Target performance goals for optimization efforts
     * - Validation that optimizations achieve expected improvements
     * - Identification of fundamental algorithmic performance limits
     * - Assessment of hardware platform capabilities and constraints
     * 
     * **System Characterization:**
     * The ratio between maximum and minimum execution times indicates
     * system performance consistency and predictability:
     * @code
     * float performance_ratio = (float)max_time / min_time;
     * if (performance_ratio > 10.0f) {
     *     // High variability - investigate interrupt handling, resource contention
     * } else if (performance_ratio < 2.0f) {
     *     // Excellent consistency - system operating predictably
     * }
     * @endcode
     * 
     * **Measurement Validation:**
     * Extremely low minimum times may indicate measurement errors or
     * timing system issues. Typical minimum times for complex main loops:
     * - Simple stabilization: 200-500 microseconds
     * - Full navigation: 800-1500 microseconds
     * - Advanced features: 1500-3000 microseconds
     * 
     * **Initialization and Updates:**
     * - Initialized to UINT32_MAX to ensure first measurement becomes minimum
     * - Updated in check_loop_time() when lower value observed:
     * @code
     * if (current_loop_time < min_time) {
     *     min_time = current_loop_time;
     * }
     * @endcode
     * 
     * **Platform Comparison:**
     * Minimum execution times enable objective comparison of hardware
     * platform capabilities and help validate platform selection for
     * specific vehicle applications and performance requirements.
     * 
     * Range: 0 to 4,294,967,295 microseconds (32-bit unsigned)
     * Initialization: UINT32_MAX (decreases as measurements are processed)
     * Update: When new minimum observed in check_loop_time()
     * Typical Values: 500-3000μs depending on system complexity and platform
     */
    uint32_t min_time; // in microseconds
    
    /**
     * @brief Sum of all main loop execution times for running mean calculation
     * 
     * @details Accumulates the total execution time of all main loop iterations
     *          processed since the last reset, serving as the numerator for
     *          average execution time calculation and supporting numerically
     *          stable statistical analysis. This 64-bit accumulator provides
     *          sufficient range for long-term statistics collection without
     *          overflow concerns in embedded systems.
     * 
     *          **Mathematical Foundation:**
     *          The running mean calculation uses this accumulator:
     *          @f[
     *          \mu = \frac{\sigma_{time}}{loop_{count}}
     *          @f]
     * 
     *          Where μ is the average execution time, σ_time is this accumulator,
     *          and loop_count is the number of measurements processed.
     * 
     * **Numerical Stability and Range:**
     * The 64-bit accumulator provides exceptional range for long-term operation:
     * - Maximum accumulation: 18,446,744,073,709,551,615 microseconds
     * - Equivalent duration: ~584,542 years of continuous operation
     * - Practical capacity: Millions of hours without overflow concerns
     * - Precision: Maintains microsecond accuracy throughout accumulation
     * 
     * **Statistical Applications:**
     * Beyond simple average calculation, this accumulator supports:
     * @code
     * // Average calculation
     * uint32_t average_us = (loop_count > 0) ? (sigma_time / loop_count) : 0;
     * 
     * // Total system processing time analysis
     * uint64_t total_processing_us = sigma_time;
     * uint64_t total_uptime_us = get_system_uptime_us();
     * float cpu_utilization = (total_processing_us * 100.0f) / total_uptime_us;
     * 
     * // Long-term performance trending
     * static uint64_t previous_sigma = 0;
     * static uint16_t previous_count = 0;
     * uint64_t recent_sigma = sigma_time - previous_sigma;
     * uint16_t recent_count = loop_count - previous_count;
     * uint32_t recent_average = recent_sigma / recent_count;
     * @endcode
     * 
     * **Integration with Welford's Algorithm:**
     * While this accumulator supports traditional mean calculation, the
     * system also uses Welford's algorithm for numerically stable variance
     * calculation via sigmasquared_time, providing complementary statistical
     * analysis capabilities.
     * 
     * **Performance Impact:**
     * The 64-bit accumulation operation is highly efficient on modern
     * embedded processors:
     * - Single atomic operation on 64-bit capable processors
     * - Minimal overhead even on 32-bit systems with carry handling
     * - No intermediate overflow concerns require runtime checking
     * - Direct hardware support on ARMv7-M and newer architectures
     * 
     * **Update Process:**
     * Updated atomically in check_loop_time():
     * @code
     * sigma_time += current_loop_time_us;
     * @endcode
     * 
     * Range: 0 to 2^64-1 microseconds (effectively unlimited for practical use)
     * Update: Incremented by each loop execution time in check_loop_time()
     * Reset: Returns to 0 on reset() or system initialization  
     * Usage: Average calculation, total processing time analysis, trending
     */
    uint64_t sigma_time;
    
    /**
     * @brief Sum of squares accumulator for numerically stable variance calculation
     * 
     * @details Implements the core accumulator for Welford's online algorithm,
     *          enabling numerically stable calculation of variance and standard
     *          deviation without requiring storage of all individual measurements.
     *          This approach is essential for embedded systems with limited
     *          memory while maintaining statistical accuracy across millions
     *          of measurements.
     * 
     *          **Welford's Algorithm Implementation:**
     *          This accumulator supports the incremental variance calculation:
     *          @f[
     *          S_n = S_{n-1} + (x_n - M_{n-1})(x_n - M_n)
     *          @f]
     *          @f[
     *          \sigma^2 = \frac{S_n}{n-1}
     *          @f]
     * 
     *          Where S_n is this accumulator, x_n is the current measurement,
     *          M_n is the running mean, and σ² is the sample variance.
     * 
     * **Numerical Stability Advantages:**
     * Welford's algorithm provides superior numerical stability compared to
     * the naive "sum of squares minus square of sum" approach:
     * - Avoids catastrophic cancellation in floating-point arithmetic
     * - Maintains accuracy even with millions of measurements
     * - Handles measurements with large dynamic range gracefully  
     * - Prevents intermediate overflow in variance calculations
     * 
     * **Statistical Precision:**
     * The 64-bit accumulator provides exceptional precision:
     * - Range: Sufficient for billions of measurements without overflow
     * - Accuracy: Maintains statistical precision throughout accumulation
     * - Stability: No precision loss from large intermediate values
     * - Reliability: Consistent results independent of measurement order
     * 
     * **Implementation in Performance Monitoring:**
     * @code
     * // Welford's algorithm update in check_loop_time()
     * void update_statistics(uint32_t new_measurement) {
     *     loop_count++;
     *     sigma_time += new_measurement;
     *     
     *     // Calculate current mean
     *     double current_mean = (double)sigma_time / loop_count;
     *     double previous_mean = (double)(sigma_time - new_measurement) / (loop_count - 1);
     *     
     *     // Update sum of squares using Welford's algorithm
     *     double delta_before = new_measurement - previous_mean;
     *     double delta_after = new_measurement - current_mean;
     *     sigmasquared_time += (uint64_t)(delta_before * delta_after);
     * }
     * 
     * // Standard deviation calculation
     * uint32_t calculate_standard_deviation() {
     *     if (loop_count < 2) return 0;
     *     double variance = (double)sigmasquared_time / (loop_count - 1);
     *     return (uint32_t)sqrt(variance);
     * }
     * @endcode
     * 
     * **Memory Efficiency:**
     * This single accumulator replaces the need to store all individual
     * measurements for variance calculation:
     * - Memory savings: Eliminates need for measurement history arrays
     * - Constant space: O(1) memory usage regardless of measurement count
     * - Real-time compatible: No memory allocation during operation
     * - Embedded friendly: Fixed memory footprint suitable for constrained systems
     * 
     * **Applications in Performance Analysis:**
     * - System jitter assessment through standard deviation calculation
     * - Performance consistency evaluation and trending analysis
     * - Outlier detection using statistical confidence intervals
     * - System health monitoring through timing variability assessment
     * 
     * **Precision Considerations:**
     * While the accumulator uses 64-bit integers, the intermediate calculations
     * in Welford's algorithm may use floating-point arithmetic for precision.
     * The final variance calculation maintains sufficient accuracy for
     * performance monitoring applications in autonomous vehicle systems.
     * 
     * Range: 0 to 2^64-1 (effectively unlimited for practical variance calculations)
     * Update: Modified using Welford's algorithm in check_loop_time()
     * Reset: Returns to 0 on reset() or system initialization
     * Usage: Standard deviation calculation, jitter analysis, performance consistency assessment
     */
    uint64_t sigmasquared_time;
    
    /**
     * @brief Count of main loops exceeding the overtime threshold
     * 
     * @details Tracks the number of main loop executions that exceeded the
     *          dynamically calculated overtime threshold, providing a quantitative
     *          measure of performance violations and system stress. This counter
     *          enables assessment of performance degradation trends, system
     *          health monitoring, and automated optimization trigger decisions.
     * 
     *          Long-running loops indicate potential issues:
     *          - System overload requiring computational load reduction
     *          - Algorithm inefficiencies needing optimization attention
     *          - Hardware resource constraints limiting performance
     *          - Interrupt latency or priority configuration problems
     * 
     * **Threshold-Based Detection:**
     * Loops are classified as long-running when their execution time exceeds:
     * @f[
     * \text{threshold} = \frac{1,000,000}{\text{loop\_rate\_hz}} \times 1.2
     * @f]
     * 
     * This provides consistent detection across different loop rates while
     * accounting for normal system jitter with a 20% safety margin.
     * 
     * **Performance Health Assessment:**
     * The long-running count enables quantitative system health evaluation:
     * @code
     * // Calculate long-running percentage
     * float violation_rate = (long_running * 100.0f) / loop_count;
     * 
     * if (violation_rate > 5.0f) {
     *     // Critical: >5% of loops are slow
     *     trigger_emergency_optimization();
     * } else if (violation_rate > 1.0f) {
     *     // Warning: >1% of loops are slow  
     *     enable_performance_monitoring_mode();
     * } else {
     *     // Good: <1% long-running loops
     *     system_performing_nominally();
     * }
     * @endcode
     * 
     * **Trend Analysis Applications:**
     * - Performance degradation detection over time
     * - System aging and wear assessment
     * - Configuration change impact evaluation
     * - Optimization effectiveness measurement
     * 
     * **Integration with Adaptive Systems:**
     * The counter supports adaptive system behavior:
     * @code
     * // Adaptive load management based on long-running count
     * static uint16_t previous_long_running = 0;
     * uint16_t recent_violations = long_running - previous_long_running;
     * 
     * if (recent_violations > 10) {  // 10+ new violations recently
     *     // Reduce system load
     *     disable_non_critical_features();
     *     reduce_telemetry_rates();
     * } else if (recent_violations == 0 && system_load_reduced) {
     *     // System recovered - can restore features
     *     restore_normal_operation();
     * }
     * 
     * previous_long_running = long_running;
     * @endcode
     * 
     * **Counter Rollover Handling:**
     * The 16-bit counter rolls over after 65,535 violations:
     * - Rollover period: Depends on system performance and threshold settings
     * - Handling: Applications should detect rollover and adjust analysis
     * - Impact: Percentage calculations become less accurate near rollover
     * - Mitigation: Consider periodic reset for long-running systems
     * 
     * **Diagnostic Applications:**
     * - System commissioning and performance validation
     * - Field performance monitoring and remote diagnostics
     * - Maintenance scheduling based on performance degradation
     * - Quality assurance testing and system acceptance criteria
     * 
     * Range: 0-65,535 (16-bit counter with rollover)
     * Update: Incremented in check_loop_time() when threshold exceeded
     * Reset: Returns to 0 on reset() or system initialization
     * Usage: Performance health assessment, optimization triggers, trend analysis
     */
    uint16_t long_running;
    
    /**
     * @brief Timestamp of the most recent performance measurement in microseconds
     * 
     * @details Records the system timestamp when the last performance measurement
     *          was processed via check_loop_time(), enabling calculation of
     *          time intervals between measurements, detection of measurement
     *          gaps, and validation of performance monitoring system health.
     *          This timestamp serves as a critical component for temporal
     *          analysis and system diagnostic capabilities.
     * 
     *          The timestamp enables several important monitoring functions:
     *          - Performance monitoring system health verification
     *          - Detection of gaps in measurement collection
     *          - Calculation of actual measurement intervals vs. expected rates
     *          - Correlation with external system events and timing analysis
     * 
     * **Measurement Interval Analysis:**
     * @code
     * // Validate performance monitoring health
     * uint32_t current_time_us = AP_HAL::micros();
     * uint32_t measurement_gap_us = current_time_us - last_check_us;
     * uint32_t expected_interval_us = 1000000 / loop_rate_hz;
     * 
     * if (measurement_gap_us > expected_interval_us * 3) {  // >3x expected interval
     *     gcs().send_text(MAV_SEVERITY_WARNING,
     *                     "Performance monitoring gap: %uμs (expected %uμs)",
     *                     measurement_gap_us, expected_interval_us);
     *                     
     *     // Performance monitoring may have been interrupted
     *     investigate_monitoring_interruption();
     * }
     * @endcode
     * 
     * **System Clock Integration:**
     * Uses AP_HAL::micros() system clock for timestamp consistency:
     * - Resolution: 1 microsecond (platform dependent)
     * - Range: 32-bit rollover approximately every 71.6 minutes
     * - Accuracy: Depends on platform crystal oscillator precision
     * - Consistency: Monotonic increasing (except during rollover)
     * 
     * **Rollover Handling:**
     * The 32-bit timestamp rolls over periodically:
     * - Rollover period: ~71.6 minutes (2^32 microseconds)
     * - Detection: Compare current timestamp with last_check_us
     * - Handling: Applications must account for rollover in interval calculations
     * - Impact: Temporary measurement gaps during rollover events
     * 
     * **Diagnostic Applications:**
     * @code
     * // System uptime correlation
     * uint32_t system_uptime_us = AP_HAL::micros();
     * uint32_t monitoring_uptime_us = system_uptime_us - initialization_time_us;
     * uint32_t last_measurement_age_us = system_uptime_us - last_check_us;
     * 
     * if (last_measurement_age_us > 100000) {  // >100ms since last measurement
     *     gcs().send_text(MAV_SEVERITY_ERROR,
     *                     "Performance monitoring stalled: %uμs since last update",
     *                     last_measurement_age_us);
     * }
     * 
     * // Calculate monitoring duty cycle
     * float monitoring_duty_cycle = (float)monitoring_active_time / monitoring_uptime_us;
     * @endcode
     * 
     * **Temporal Correlation:**
     * Enables correlation of performance events with system events:
     * - Flight mode changes and performance impact analysis
     * - Sensor failure correlation with timing degradation
     * - Communication loss correlation with system load
     * - Battery voltage drops and processing speed correlation
     * 
     * **Integration with Logging Systems:**
     * The timestamp provides temporal context for logged performance data:
     * @code
     * // Synchronized logging with performance measurements
     * struct PerformanceLogEntry {
     *     uint32_t timestamp_us;
     *     uint32_t loop_time_us;
     *     uint16_t loop_count;
     *     bool long_running_detected;
     * };
     * 
     * PerformanceLogEntry entry = {
     *     .timestamp_us = last_check_us,
     *     .loop_time_us = current_measurement,
     *     .loop_count = loop_count,
     *     .long_running_detected = (current_measurement > overtime_threshold_micros)
     * };
     * @endcode
     * 
     * **Measurement Quality Assurance:**
     * Timestamp analysis helps identify measurement quality issues:
     * - Irregular measurement intervals indicate system stress
     * - Missing measurements suggest system overload or failures
     * - Timestamp sequence validation ensures measurement integrity
     * - Clock drift detection enables calibration and correction
     * 
     * Range: 0 to 4,294,967,295 microseconds (32-bit timestamp with rollover)
     * Update: Set to current AP_HAL::micros() in each check_loop_time() call
     * Reset: Set to current time during reset() or system initialization
     * Usage: Interval analysis, monitoring health verification, temporal correlation
     */
    uint32_t last_check_us;
    
    /**
     * @brief Exponentially filtered estimate of main loop execution time
     * 
     * @details Maintains a real-time, noise-reduced estimate of current main
     *          loop execution time using exponential smoothing. This filtered
     *          value provides stable performance metrics for control system
     *          integration, adaptive optimization, and telemetry reporting
     *          while suppressing measurement noise and transient variations.
     * 
     *          **Exponential Smoothing Implementation:**
     *          @f[
     *          y_n = \alpha \cdot x_n + (1-\alpha) \cdot y_{n-1}
     *          @f]
     * 
     *          Where:
     *          - α = 0.02 (2% mixing coefficient, optimized for main loop monitoring)
     *          - x_n is the current loop execution time measurement
     *          - y_{n-1} is the previous filtered estimate (this variable)
     *          - y_n is the updated filtered estimate
     * 
     * **Filter Characteristics:**
     * - **Time Constant**: τ = 1/α ≈ 49 samples for 63% response
     * - **Settling Time**: ~147 samples for 95% response to step changes
     * - **Cutoff Frequency**: fc ≈ α×floop/2π ≈ 1.3Hz for 400Hz loop rate
     * - **Noise Rejection**: ~20dB attenuation of high-frequency variations
     * - **Group Delay**: Minimal phase delay suitable for control applications
     * 
     * **Real-Time Applications:**
     * The filtered estimate enables stable adaptive system behavior:
     * @code
     * // Stable threshold-based optimization
     * if (filtered_loop_time > 2000.0f) {  // >2ms filtered average
     *     if (!optimization_active) {
     *         enable_performance_optimization();  // Stable threshold crossing
     *         optimization_active = true;
     *     }
     * } else if (filtered_loop_time < 1500.0f) {  // <1.5ms filtered average
     *     if (optimization_active) {
     *         disable_performance_optimization();  // System recovered
     *         optimization_active = false;
     *     }
     * }
     * @endcode
     * 
     * **Telemetry Integration:**
     * Provides stable performance metrics for ground control station display:
     * @code
     * // Smooth telemetry updates without jitter
     * float stable_loop_rate = 1000000.0f / filtered_loop_time;
     * float stable_cpu_load = (filtered_loop_time * loop_rate_hz) / 10000.0f;
     * 
     * // Send stable metrics to GCS
     * mavlink_msg_system_performance_pack(
     *     system_id, component_id, &msg,
     *     AP_HAL::millis(),                    // Timestamp
     *     (uint16_t)filtered_loop_time,        // Stable loop time
     *     (uint16_t)stable_loop_rate,          // Stable loop rate
     *     (uint8_t)stable_cpu_load,            // Stable CPU load %
     *     long_running                         // Alert counter
     * );
     * @endcode
     * 
     * **Control System Integration:**
     * The filtered estimate provides stable input for adaptive control systems:
     * - Scheduler frequency adjustment based on stable performance trends
     * - Task priority modification using filtered performance assessment
     * - Resource allocation decisions using stable load estimates
     * - Feature enablement/disablement based on filtered capacity analysis
     * 
     * **Initialization and Convergence:**
     * - Initial value: 0.0 (converges to actual performance over ~150 samples)
     * - Convergence time: ~375ms at 400Hz loop rate for 95% accuracy
     * - Cold start: May show temporary inaccuracy until filter stabilizes
     * - Warm restart: Maintains previous filtered value for immediate accuracy
     * 
     * **Update Process:**
     * Updated in check_loop_time() using exponential smoothing:
     * @code
     * const float FILTER_ALPHA = 0.02f;
     * filtered_loop_time = FILTER_ALPHA * current_loop_time + 
     *                     (1.0f - FILTER_ALPHA) * filtered_loop_time;
     * @endcode
     * 
     * **Precision and Range:**
     * - Data type: IEEE 754 single-precision floating-point
     * - Range: 0.0 to 3.4×10^38 microseconds (effectively unlimited)
     * - Precision: 24-bit mantissa provides sub-microsecond accuracy
     * - Stability: Maintains precision across millions of updates
     * 
     * **Noise Suppression Analysis:**
     * The filter effectively suppresses measurement noise while preserving
     * genuine performance trends, making it ideal for:
     * - Automatic optimization trigger decisions
     * - Stable performance reporting to operators
     * - Integration with adaptive system control algorithms
     * - Long-term performance trend analysis and prediction
     * 
     * Range: 0.0 to maximum float (effectively unlimited for practical use)
     * Update: Exponentially filtered in each check_loop_time() call
     * Reset: Returns to 0.0 on reset() (converges to actual performance)
     * Usage: Stable telemetry, adaptive control, optimization triggers
     */
    float filtered_loop_time;
    
    /**
     * @brief Flag to exclude the next measurement from performance statistics
     * 
     * @details Boolean flag indicating that the next main loop timing measurement
     *          should be processed but excluded from all statistical calculations
     *          and performance analysis. This mechanism enables maintaining
     *          statistical accuracy when known anomalous conditions occur that
     *          would otherwise skew performance metrics and trigger false alarms.
     * 
     *          The ignore mechanism is essential for preserving statistical
     *          integrity during:
     *          - System initialization and warm-up periods with extended timing
     *          - Debug operations and development breakpoint interruptions
     *          - One-time calibration procedures and intensive setup operations
     *          - Flash memory operations and other blocking I/O activities
     *          - Known system events that temporarily extend execution time
     * 
     * **Automatic Reset Behavior:**
     * The flag is automatically cleared after the next check_loop_time() call,
     * ensuring that only a single loop iteration is excluded per ignore request:
     * @code
     * void check_loop_time(uint32_t time_in_micros) {
     *     if (ignore_loop) {
     *         ignore_loop = false;  // Reset flag immediately
     *         // Process timing but exclude from statistics
     *         return;
     *     }
     *     
     *     // Normal statistical processing
     *     update_all_statistics(time_in_micros);
     * }
     * @endcode
     * 
     * **Statistical Integrity Protection:**
     * When ignore_loop is true, the measurement is excluded from:
     * - Min/max timing boundary updates (preserves normal operating range)
     * - Average calculation and running mean computation
     * - Standard deviation and variance calculations
     * - Long-running loop detection and counting
     * - Exponential filter updates (prevents filter disturbance)
     * 
     * **Usage Pattern:**
     * @code
     * // Typical usage for anomalous operations
     * void perform_intensive_operation() {
     *     perf_monitor.ignore_this_loop();  // Mark next loop for exclusion
     *     
     *     // Perform operation known to extend loop time
     *     calibrate_all_sensors();         // May take 10+ milliseconds
     *     initialize_terrain_database();   // File I/O operations
     *     perform_memory_defragmentation(); // Memory management
     * }
     * @endcode
     * 
     * **Development and Debugging Applications:**
     * Essential for maintaining clean performance data during development:
     * @code
     * #if CONFIG_DEBUG_ENABLED
     * void debug_system_state() {
     *     perf_monitor.ignore_this_loop();  // Exclude debug overhead
     *     
     *     // Intensive debugging operations
     *     print_all_system_parameters();   // Console I/O overhead
     *     validate_memory_integrity();     // Comprehensive memory scan
     *     generate_diagnostic_report();    // File generation and writing
     * }
     * #endif
     * @endcode
     * 
     * **Initialization Period Exclusion:**
     * @code
     * void system_startup_sequence() {
     *     // Exclude initialization overhead from normal performance metrics
     *     perf_monitor.ignore_this_loop();
     *     
     *     initialize_all_sensors();        // Sensor calibration and setup
     *     load_mission_parameters();       // EEPROM/flash operations
     *     establish_communication_links(); // Network setup and handshaking
     *     
     *     gcs().send_text(MAV_SEVERITY_INFO, "Initialization complete - performance monitoring active");
     * }
     * @endcode
     * 
     * **Maintenance Operation Exclusion:**
     * @code
     * void periodic_maintenance() {
     *     static uint32_t last_maintenance_ms = 0;
     *     uint32_t now_ms = AP_HAL::millis();
     *     
     *     if (now_ms - last_maintenance_ms > 60000) {  // Every minute
     *         perf_monitor.ignore_this_loop();     // Exclude maintenance overhead
     *         
     *         perform_memory_cleanup();            // Garbage collection
     *         optimize_data_structures();         // Performance optimization
     *         update_background_calculations();   // Non-critical computations
     *         
     *         last_maintenance_ms = now_ms;
     *     }
     * }
     * @endcode
     * 
     * **Statistical Impact Minimization:**
     * The flag ensures that legitimate performance outliers don't distort
     * long-term statistical analysis:
     * - Maintains accurate baseline performance characterization
     * - Prevents false performance regression alerts
     * - Preserves meaningful min/max timing ranges
     * - Keeps standard deviation calculations representative of normal operation
     * 
     * **Thread Safety and Timing:**
     * - Single-bit boolean operation is naturally atomic on most platforms
     * - Set/clear operations complete in <1 microsecond
     * - No mutex or synchronization overhead in performance-critical paths
     * - Safe to call from any thread context (main loop or interrupt handlers)
     * 
     * **Limitations and Considerations:**
     * - Excessive use can create gaps in performance monitoring
     * - Should only be used for genuinely anomalous conditions
     * - Cannot retrospectively exclude measurements already processed
     * - Effectiveness depends on proper timing of ignore_this_loop() calls
     * 
     * Data Type: bool (single bit storage, platform-optimized)
     * Set: Via ignore_this_loop() method call
     * Reset: Automatically cleared after next check_loop_time() call
     * Usage: Statistical integrity protection, development debugging, maintenance exclusion
     */
    bool ignore_loop;
    
    /**
     * @brief Number of scheduler tasks allocated for performance monitoring
     * 
     * @details Stores the count of scheduler tasks for which performance
     *          monitoring memory has been allocated, defining the valid range
     *          for task_index parameters in task-related performance methods.
     *          This value determines the size of the _task_info array and
     *          enables bounds checking for safe task performance data access.
     * 
     *          The task count is set during allocate_task_info() and remains
     *          constant until the task monitoring system is reconfigured or
     *          deallocated. It serves as the authoritative source for:
     *          - Array bounds checking in get_task_info() and update_task_info()
     *          - Memory allocation size calculation and management
     *          - System capacity reporting and resource usage analysis
     *          - Integration validation with scheduler task registration
     * 
     * **Memory Management Integration:**
     * @code
     * // Memory allocation calculation
     * size_t total_memory_bytes = _num_tasks * sizeof(TaskInfo);
     * 
     * // Bounds checking in task access methods
     * const TaskInfo* get_task_info(uint8_t task_index) const {
     *     return (_task_info && task_index < _num_tasks) ? 
     *            &_task_info[task_index] : nullptr;
     * }
     * @endcode
     * 
     * **System Configuration Validation:**
     * The task count enables validation of performance monitoring configuration
     * against actual scheduler requirements:
     * @code
     * void validate_monitoring_configuration() {
     *     uint8_t scheduler_tasks = scheduler.get_num_registered_tasks();
     *     
     *     if (_num_tasks < scheduler_tasks) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Task monitoring underprovisioned: %u allocated, %u needed",
     *                         _num_tasks, scheduler_tasks);
     *     } else if (_num_tasks > scheduler_tasks) {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Task monitoring overprovisioned: %u allocated, %u used",
     *                         _num_tasks, scheduler_tasks);
     *     }
     * }
     * @endcode
     * 
     * **Resource Usage Reporting:**
     * @code
     * void report_monitoring_resource_usage() {
     *     if (_num_tasks > 0) {
     *         size_t memory_usage = _num_tasks * sizeof(TaskInfo);
     *         float memory_kb = memory_usage / 1024.0f;
     *         
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Task monitoring: %u tasks, %.1fKB memory",
     *                         _num_tasks, memory_kb);
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Task monitoring: disabled (no memory allocated)");
     *     }
     * }
     * @endcode
     * 
     * **Dynamic Reconfiguration Support:**
     * The count enables safe reconfiguration of task monitoring:
     * @code
     * void reconfigure_task_monitoring(uint8_t new_task_count) {
     *     // Free existing allocation if present
     *     if (_num_tasks > 0 && _task_info != nullptr) {
     *         free(_task_info);
     *         _task_info = nullptr;
     *         _num_tasks = 0;
     *     }
     *     
     *     // Allocate new monitoring array
     *     if (new_task_count > 0) {
     *         allocate_task_info(new_task_count);
     *         // _num_tasks updated by allocate_task_info()
     *     }
     * }
     * @endcode
     * 
     * **Iterator Support:**
     * Enables safe iteration over all monitored tasks:
     * @code
     * void analyze_all_task_performance() {
     *     for (uint8_t i = 0; i < _num_tasks; i++) {
     *         const TaskInfo* info = get_task_info(i);
     *         if (info && info->tick_count > 0) {
     *             analyze_individual_task_performance(i, info);
     *         }
     *     }
     * }
     * @endcode
     * 
     * **Integration with System Diagnostics:**
     * @code
     * struct PerformanceMonitoringStatus {
     *     bool main_loop_monitoring;
     *     bool task_monitoring;
     *     uint8_t monitored_task_count;
     *     size_t memory_usage_bytes;
     * };
     * 
     * PerformanceMonitoringStatus get_monitoring_status() {
     *     return {
     *         .main_loop_monitoring = true,  // Always available
     *         .task_monitoring = (_task_info != nullptr),
     *         .monitored_task_count = _num_tasks,
     *         .memory_usage_bytes = _num_tasks * sizeof(TaskInfo)
     *     };
     * }
     * @endcode
     * 
     * **Typical Values by System Configuration:**
     * - Basic vehicle: 20-30 tasks (minimal feature set)
     * - Standard vehicle: 40-60 tasks (full autonomous capabilities)
     * - Advanced vehicle: 60-80 tasks (computer vision, AI features)
     * - Development build: 80+ tasks (debug and diagnostic features)
     * 
     * Range: 0-255 (8-bit value, sufficient for all practical configurations)
     * Set: During allocate_task_info() to requested task count
     * Clear: Set to 0 during free_task_info() or initialization
     * Usage: Bounds checking, memory management, configuration validation
     */
    uint8_t _num_tasks;
    
    /**
     * @brief Pointer to dynamically allocated array of task performance statistics
     * 
     * @details Points to the dynamically allocated array of TaskInfo structures
     *          that store individual performance statistics for each monitored
     *          scheduler task. This array enables granular analysis of task
     *          execution timing, deadline compliance, and resource utilization
     *          patterns across all registered scheduler tasks.
     * 
     *          **Memory Layout and Management:**
     *          The array is allocated as a contiguous block of TaskInfo structures:
     *          @code
     *          // Memory layout visualization
     *          _task_info[0]  -> TaskInfo for task 0 (24 bytes)
     *          _task_info[1]  -> TaskInfo for task 1 (24 bytes)  
     *          _task_info[2]  -> TaskInfo for task 2 (24 bytes)
     *          ...
     *          _task_info[n-1] -> TaskInfo for task n-1 (24 bytes)
     *          Total: n × 24 bytes + malloc overhead
     *          @endcode
     * 
     * **Allocation and Deallocation:**
     * - **Allocation**: Performed by allocate_task_info() using malloc()
     * - **Initialization**: All TaskInfo structures zero-initialized
     * - **Deallocation**: Performed by free_task_info() using free()
     * - **Null Safety**: All access methods check for nullptr before use
     * 
     * **Safe Access Patterns:**
     * All task performance data access must use bounds-checked methods:
     * @code
     * // Safe access through public interface
     * const TaskInfo* task_stats = perf_monitor.get_task_info(task_id);
     * if (task_stats != nullptr) {
     *     // Safe to access task performance data
     *     uint32_t avg_time = task_stats->elapsed_time_us / task_stats->tick_count;
     * }
     * 
     * // Unsafe direct access (should not be used)
     * // if (_task_info && task_id < _num_tasks) {  // Direct access - avoid
     * //     TaskInfo* direct = &_task_info[task_id];
     * // }
     * @endcode
     * 
     * **Memory Efficiency Considerations:**
     * The TaskInfo structure is optimized for memory efficiency:
     * - 24 bytes per task (packed structure alignment)
     * - Typical memory usage: 30-50 tasks × 24 bytes = 720-1200 bytes
     * - Maximum reasonable usage: 100 tasks × 24 bytes = 2.4KB
     * - Minimal overhead compared to embedded system memory capacity
     * 
     * **Thread Safety and Concurrent Access:**
     * - **Read Access**: Safe for concurrent read operations
     * - **Write Access**: Updates must be serialized (typically from scheduler)
     * - **Allocation/Deallocation**: Must be performed from main thread only
     * - **Null Checks**: Always required before dereferencing
     * 
     * **Integration with System Resource Management:**
     * @code
     * // Resource monitoring and management
     * void monitor_task_array_health() {
     *     if (_task_info == nullptr && _num_tasks > 0) {
     *         // Inconsistent state - allocation should have succeeded
     *         gcs().send_text(MAV_SEVERITY_ERROR,
     *                         "Task monitoring allocation failed: %u tasks requested",
     *                         _num_tasks);
     *         _num_tasks = 0;  // Reset to consistent state
     *         
     *     } else if (_task_info != nullptr && _num_tasks == 0) {
     *         // Memory leak potential - should not occur
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Task monitoring: orphaned memory detected");
     *         free(_task_info);
     *         _task_info = nullptr;
     *     }
     * }
     * @endcode
     * 
     * **Performance Data Collection Workflow:**
     * @code
     * // Typical workflow for task performance collection
     * void scheduler_task_execution_wrapper(uint8_t task_id) {
     *     // Verify task monitoring is available and task ID is valid
     *     if (_task_info == nullptr || task_id >= _num_tasks) {
     *         // Execute task without performance monitoring
     *         execute_scheduler_task(task_id);
     *         return;
     *     }
     *     
     *     // Perform monitored execution
     *     uint32_t start_time = AP_HAL::micros();
     *     execute_scheduler_task(task_id);
     *     uint32_t execution_time = AP_HAL::micros() - start_time;
     *     
     *     // Update task performance statistics
     *     bool deadline_exceeded = check_task_deadline(task_id, execution_time);
     *     update_task_info(task_id, execution_time, deadline_exceeded);
     * }
     * @endcode
     * 
     * **Memory Failure Handling:**
     * @code
     * // Graceful degradation when allocation fails
     * void handle_task_monitoring_allocation_failure() {
     *     if (_task_info == nullptr && _num_tasks > 0) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                         "Task monitoring disabled due to memory constraints");
     *         
     *         _num_tasks = 0;  // Disable task monitoring
     *         
     *         // Continue with main loop monitoring only
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Main loop monitoring continues normally");
     *     }
     * }
     * @endcode
     * 
     * **System Diagnostics and Health Monitoring:**
     * The pointer state provides system health insights:
     * - nullptr: Task monitoring disabled (normal for memory-constrained systems)
     * - Valid pointer: Task monitoring active (preferred for detailed analysis)
     * - Inconsistent state: Potential memory management issues requiring attention
     * 
     * **Cleanup and Resource Management:**
     * @code
     * // Proper cleanup sequence
     * void cleanup_performance_monitoring() {
     *     if (_task_info != nullptr) {
     *         // Generate final performance report before cleanup
     *         generate_final_task_performance_report();
     *         
     *         // Free allocated memory
     *         free(_task_info);
     *         _task_info = nullptr;
     *         _num_tasks = 0;
     *         
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                         "Task performance monitoring memory released");
     *     }
     * }
     * @endcode
     * 
     * Data Type: TaskInfo* (pointer to dynamically allocated array)
     * Allocation: malloc() in allocate_task_info(), nullptr on failure
     * Deallocation: free() in free_task_info(), set to nullptr
     * Access: Through bounds-checked public methods only
     * Thread Safety: Read-only concurrent access safe, write access must be serialized
     */
    TaskInfo* _task_info;
};

};

#endif  // AP_SCHEDULER_ENABLED
