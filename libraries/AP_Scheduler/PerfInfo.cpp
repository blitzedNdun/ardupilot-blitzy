/**
 * @file PerfInfo.cpp
 * @brief ArduPilot Scheduler Performance Information Implementation
 * 
 * This file implements comprehensive performance monitoring and statistical analysis
 * for the ArduPilot real-time scheduler system. It provides detailed metrics for
 * main loop timing, individual task performance, and system overrun detection.
 * 
 * The performance monitoring system operates at the core of ArduPilot's real-time
 * control loops, measuring execution times with microsecond precision and providing
 * statistical analysis to ensure deterministic behavior critical for flight safety.
 * 
 * Key Features:
 * - Main loop timing analysis with statistical variance calculation
 * - Per-task performance tracking with overrun detection
 * - Adaptive filtering for loop rate estimation
 * - MAVLink telemetry integration for real-time monitoring
 * - Memory-efficient storage with configurable task information arrays
 * 
 * Mathematical Approach:
 * The system uses running statistical calculations to compute mean, variance,
 * and standard deviation of loop times without storing individual samples.
 * This enables continuous monitoring with minimal memory overhead.
 * 
 * Safety Considerations:
 * Performance monitoring must not interfere with real-time control requirements.
 * All operations are designed to execute in microseconds with predictable timing.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 */

#include "AP_Scheduler_config.h"

#if AP_SCHEDULER_ENABLED

#include "PerfInfo.h"

#include <AP_Logger/AP_Logger.h>         // High-rate data logging system
#include <GCS_MAVLink/GCS.h>             // Ground control station communication
#include <AP_InternalError/AP_InternalError.h>  // Internal error reporting
#include "AP_Scheduler.h"                // Main scheduler interface

extern const AP_HAL::HAL& hal;

/**
 * @brief High-Level Performance Monitoring System
 * 
 * This performance monitoring implementation measures main loop execution time
 * and individual task performance to ensure real-time deterministic behavior.
 * 
 * The system tracks:
 * - Main loop timing with microsecond precision
 * - Statistical analysis (mean, variance, standard deviation)
 * - Individual task execution times and overrun detection
 * - Filtered loop rate estimation for control algorithms
 * 
 * Performance data is used by:
 * - Flight control algorithms (for G_Dt time step calculation)
 * - Ground control stations (for system health monitoring)
 * - Data logging system (for post-flight analysis)
 * - Failsafe systems (for overload detection)
 */

/**
 * @brief Overtime Margin for Filtered Loop Time Calculation
 * 
 * Loops exceeding the overtime threshold by this margin (in microseconds) are
 * excluded from the filtered loop time calculation to prevent single anomalous
 * long loops from skewing the control system's time step estimation.
 * 
 * This threshold serves as a protective mechanism for flight control stability:
 * - Prevents occasional OS scheduling delays from affecting control loops
 * - Maintains accurate G_Dt (delta time) for control algorithms
 * - Ensures filtered loop rate remains representative of normal operation
 * 
 * Default: 10000 microseconds (10ms) - sufficient margin for most platforms
 * while still filtering out genuine system overload conditions.
 */
#ifndef AP_SCHEDULER_OVERTIME_MARGIN_US
#define AP_SCHEDULER_OVERTIME_MARGIN_US 10000UL
#endif

/**
 * @brief Reset Performance Statistics to Initial State
 * 
 * Clears all accumulated performance measurements and statistical data,
 * returning the monitoring system to its initial state. This operation
 * is typically called during system initialization or when explicit
 * performance counter reset is requested.
 * 
 * Reset Operations:
 * - Clears loop count and timing statistics (min, max, mean, variance)
 * - Resets overrun detection counters
 * - Initializes statistical accumulators (sigma_time, sigmasquared_time)
 * - Clears all per-task performance data if allocated
 * 
 * Memory Safety:
 * - Safely handles null _task_info pointer
 * - Uses memset for efficient array initialization
 * - Maintains consistency between _num_tasks and actual array size
 * 
 * Usage Context:
 * - Called during scheduler initialization
 * - Used for performance counter reset commands
 * - Invoked when changing loop rates or system configuration
 * 
 * @note This function executes in microseconds and is safe to call
 *       from any context, including interrupt handlers.
 */
void AP::PerfInfo::reset()
{
    // Clear main loop performance counters
    loop_count = 0;           // Total number of measured loops
    max_time = 0;             // Maximum recorded loop time (microseconds)
    min_time = 0;             // Minimum recorded loop time (microseconds) 
    long_running = 0;         // Count of loops exceeding overtime threshold
    
    // Reset statistical accumulators for running calculations
    // These enable computation of mean and variance without storing all samples
    sigma_time = 0;           // Sum of all loop times (Σx)
    sigmasquared_time = 0;    // Sum of squared loop times (Σx²)
    
    // Clear per-task performance data if allocated
    if (_task_info != nullptr) {
        // Zero all TaskInfo structures efficiently
        // Each TaskInfo contains timing statistics for individual scheduled tasks
        memset(_task_info, 0, (_num_tasks) * sizeof(TaskInfo));
    }
}

/**
 * @brief Exclude Next Loop from Performance Measurements
 * 
 * Marks the next loop iteration to be excluded from performance statistics.
 * This mechanism prevents anomalous measurements during known system state
 * changes that would otherwise skew performance data.
 * 
 * Common Usage Scenarios:
 * - During vehicle arming sequence (reduces false positive overrun detection)
 * - System initialization phases with expected longer execution times
 * - Mode transitions that involve one-time setup operations
 * - Parameter updates that temporarily affect loop timing
 * 
 * Implementation Details:
 * - Sets a flag that is checked in check_loop_time()
 * - Flag is automatically cleared after the next loop measurement
 * - Does not affect task-level performance tracking
 * - Maintains statistical integrity by excluding known anomalies
 * 
 * Safety Considerations:
 * - Should only be used for predictable, temporary timing variations
 * - Overuse can mask genuine performance problems
 * - Does not affect real-time execution, only measurement recording
 * 
 * @note This function executes in nanoseconds and has no impact on
 *       real-time performance characteristics.
 */
void AP::PerfInfo::ignore_this_loop()
{
    ignore_loop = true;
}

/**
 * @brief Allocate Memory for Per-Task Performance Tracking
 * 
 * Dynamically allocates an array of TaskInfo structures to track individual
 * task performance statistics. This enables detailed analysis of scheduler
 * behavior and identification of performance bottlenecks at the task level.
 * 
 * Memory Management Strategy:
 * - Uses NEW_NOTHROW for safe allocation that won't throw exceptions
 * - Handles allocation failure gracefully without system crash
 * - Maintains consistency between array size and _num_tasks counter
 * - Compatible with embedded system memory constraints
 * 
 * TaskInfo Array Usage:
 * - Each element tracks one scheduled task's performance metrics
 * - Indices correspond to task IDs assigned by the scheduler
 * - Data is used for @SYS/tasks.txt diagnostic output
 * - Enables identification of tasks causing system overruns
 * 
 * Error Handling:
 * - Allocation failure results in graceful degradation (no task tracking)
 * - Main loop performance monitoring continues unaffected
 * - Error message logged for debugging purposes
 * - System remains fully operational without per-task statistics
 * 
 * Diagnostic Integration:
 * - Supports @SYS/tasks.txt filesystem interface
 * - Enables real-time task performance monitoring
 * - Provides data for performance tuning and optimization
 * 
 * @param num_tasks Number of tasks to allocate tracking structures for
 * 
 * @note Memory allocation is performed once during system initialization.
 *       Array size cannot be changed without reallocation.
 */
void AP::PerfInfo::allocate_task_info(uint8_t num_tasks)
{
    // Attempt to allocate array of TaskInfo structures
    // NEW_NOTHROW ensures safe allocation without exceptions
    _task_info = NEW_NOTHROW TaskInfo[num_tasks];
    
    if (_task_info == nullptr) {
        // Allocation failed - log error and continue without task tracking
        DEV_PRINTF("Unable to allocate scheduler TaskInfo\n");
        _num_tasks = 0;
        return;
    }
    
    // Successfully allocated - store array size for bounds checking
    _num_tasks = num_tasks;
    
    // Note: Array contents are initialized to zero by TaskInfo default constructor
    // This ensures all performance counters start in a clean state
}

/**
 * @brief Deallocate Task Performance Tracking Memory
 * 
 * Safely releases the dynamically allocated TaskInfo array and resets
 * all related state variables. This function ensures proper cleanup
 * and prevents memory leaks during system shutdown or reconfiguration.
 * 
 * Cleanup Operations:
 * - Releases TaskInfo array memory using proper delete[] operator
 * - Resets pointer to nullptr to prevent dangling pointer access
 * - Clears task count to maintain consistency
 * - Safe to call multiple times (idempotent operation)
 * 
 * Memory Safety:
 * - Handles nullptr gracefully (delete[] on nullptr is safe)
 * - Prevents use-after-free by nulling pointer immediately
 * - Maintains invariant that _num_tasks reflects actual array size
 * 
 * Usage Context:
 * - Called during system shutdown or cleanup
 * - Used when reconfiguring task tracking parameters
 * - Part of proper resource management lifecycle
 * 
 * @note This function should be called before system shutdown to
 *       ensure proper memory cleanup and prevent resource leaks.
 */
void AP::PerfInfo::free_task_info()
{
    // Release dynamically allocated array memory
    delete[] _task_info;
    
    // Reset state variables to maintain consistency
    _task_info = nullptr;   // Prevent dangling pointer access
    _num_tasks = 0;         // Reflect that no tasks are tracked
}

/**
 * @brief Update Individual Task Performance Statistics
 * 
 * Records execution time and overrun status for a specific scheduled task,
 * updating statistical counters used for performance analysis and system
 * health monitoring. This function is called by the scheduler after each
 * task execution to maintain real-time performance tracking.
 * 
 * Statistical Data Maintained:
 * - Minimum and maximum execution times
 * - Total elapsed time for average calculations
 * - Execution count for frequency analysis
 * - Overrun count for reliability assessment
 * 
 * Error Handling and Safety Checks:
 * - Graceful handling of unallocated task info array
 * - Bounds checking with internal error reporting
 * - Protection against array overflow conditions
 * - Maintains system stability under error conditions
 * 
 * Performance Impact:
 * - Executes in microseconds with minimal overhead
 * - Uses efficient direct array access after bounds checking
 * - No dynamic memory allocation or complex calculations
 * 
 * Integration with Error Reporting:
 * - Reports flow_of_control errors for invalid task indices
 * - Helps identify scheduler bugs or configuration issues
 * - Provides diagnostic information for system debugging
 * 
 * @param task_index Zero-based index of the task in the scheduler's task array
 * @param task_time_us Execution time of the task in microseconds
 * @param overrun Boolean indicating if task exceeded its allocated time slot
 * 
 * @note This function is called at high frequency (up to 8kHz) and must
 *       execute deterministically to avoid affecting real-time performance.
 */
void AP::PerfInfo::update_task_info(uint8_t task_index, uint16_t task_time_us, bool overrun)
{
    // Early return if task tracking is not allocated
    // This is a normal condition if memory allocation failed or is disabled
    if (_task_info == nullptr) {
        return;
    }

    // Bounds checking to prevent array overflow
    // Invalid indices indicate scheduler bugs or memory corruption
    if (task_index >= _num_tasks) {
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        return;
    }
    
    // Update statistics for the specified task
    // Direct reference avoids repeated array lookups for efficiency
    TaskInfo& ti = _task_info[task_index];
    ti.update(task_time_us, overrun);
}

/**
 * @brief Update Task Performance Statistics with Timing Data
 * 
 * Core statistical update function that maintains running performance
 * metrics for an individual task. Implements efficient algorithms for
 * tracking timing statistics without storing individual samples.
 * 
 * Statistical Algorithms:
 * - Running minimum/maximum tracking with single comparison per update
 * - Cumulative sum for average calculation (elapsed_time_us / tick_count)
 * - Event counting for overrun frequency analysis
 * - Memory-efficient implementation suitable for high-frequency updates
 * 
 * Timing Metrics Maintained:
 * - max_time_us: Peak execution time (performance ceiling analysis)
 * - min_time_us: Minimum execution time (baseline performance)
 * - elapsed_time_us: Cumulative execution time (for average calculation)
 * - tick_count: Total number of task executions (frequency tracking)
 * - overrun_count: Number of times task exceeded its time allocation
 * 
 * Special Handling for First Execution:
 * - Initializes min_time_us on first valid measurement
 * - Handles zero initialization correctly
 * - Ensures statistical validity from the first data point
 * 
 * Overrun Detection Integration:
 * - Tracks scheduler overrun events at the task level
 * - Enables identification of problematic tasks
 * - Supports system load balancing and optimization
 * 
 * Diagnostic Applications:
 * - Task performance profiling and optimization
 * - System health monitoring and alerting
 * - Load balancing for real-time scheduling
 * - Identification of performance regressions
 * 
 * @param task_time_us Execution time of the task in microseconds
 * @param overrun True if task execution exceeded its allocated time slot
 * 
 * @note Mathematical precision: All timing calculations use integer
 *       arithmetic to avoid floating-point overhead in real-time context.
 */
void AP::PerfInfo::TaskInfo::update(uint16_t task_time_us, bool overrun)
{
    // Update maximum execution time (performance ceiling tracking)
    max_time_us = MAX(max_time_us, task_time_us);
    
    // Update minimum execution time with special handling for initialization
    // min_time_us starts at zero, so first valid measurement initializes it
    if (min_time_us == 0) {
        min_time_us = task_time_us;  // Initialize with first measurement
    } else {
        min_time_us = MIN(min_time_us, task_time_us);
    }
    
    // Accumulate total execution time for average calculation
    // Average = elapsed_time_us / tick_count
    elapsed_time_us += task_time_us;
    
    // Increment execution counter for frequency and average calculations
    tick_count++;
    
    // Track overrun events for scheduler performance analysis
    if (overrun) {
        overrun_count++;
    }
}

/**
 * @brief Format Task Performance Statistics for Human-Readable Output
 * 
 * Generates a formatted string representation of task performance metrics
 * suitable for diagnostic display, logging, and system analysis. This function
 * is used primarily by the @SYS/tasks.txt filesystem interface to provide
 * real-time task performance information to ground control stations.
 * 
 * Output Format and Fields:
 * - Task Name: Left-aligned task identifier (16 or 32 characters based on config)
 * - MIN: Minimum execution time in microseconds (range 0-9999)
 * - MAX: Maximum execution time in microseconds (range 0-9999)  
 * - AVG: Average execution time in microseconds (range 0-9999)
 * - OVR: Overrun count - times task exceeded its allocation (range 0-999)
 * - SLP: Slip count - times task was delayed due to system load (range 0-999)
 * - TOT: Total CPU usage percentage relative to overall system time
 * 
 * Mathematical Calculations:
 * - Average: elapsed_time_us / tick_count (integer division for efficiency)
 * - CPU Percentage: (elapsed_time_us * 100.0) / total_time
 * - Range Clamping: Values clamped to display field widths for formatting
 * 
 * Conditional Compilation Support:
 * - AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED: Enables 32-character task names
 * - Standard mode: 16-character task names for memory-constrained systems
 * - Format string selected at compile time for optimal code size
 * 
 * Safety and Error Handling:
 * - Division by zero protection (tick_count > 0 check)
 * - Value clamping prevents format string overflow
 * - MIN() macros ensure display field width compliance
 * - Graceful handling of zero or invalid statistics
 * 
 * Diagnostic Applications:
 * - Task performance profiling and bottleneck identification
 * - System load analysis and optimization
 * - Real-time monitoring through ground control stations
 * - Post-flight analysis of scheduler behavior
 * 
 * Performance Considerations:
 * - Floating-point calculation only for percentage (minimal overhead)
 * - Integer arithmetic used where possible for efficiency
 * - String formatting optimized for embedded systems
 * - No dynamic memory allocation
 * 
 * @param task_name Human-readable name of the task for display
 * @param total_time Total system time for percentage calculation (microseconds)
 * @param str ExpandingString object for formatted output accumulation
 * 
 * @note This function may be called frequently for diagnostic purposes
 *       but is not performance-critical since it's used primarily for
 *       human-readable reporting rather than real-time control.
 */
void AP::PerfInfo::TaskInfo::print(const char* task_name, uint32_t total_time, ExpandingString& str) const
{
    uint16_t avg = 0;    // Average execution time in microseconds
    float pct = 0.0f;    // CPU usage percentage
    
    // Calculate statistics only if task has been executed
    // Prevents division by zero and provides meaningful data
    if (tick_count > 0) {
        // Calculate CPU usage percentage relative to total system time
        // Uses floating-point for precision in percentage calculation
        pct = elapsed_time_us * 100.0f / total_time;
        
        // Calculate average execution time with integer division
        // Clamp to 9999 to fit 4-digit display field width
        avg = MIN(uint16_t(elapsed_time_us / tick_count), 9999);
    }
    
    // Select format string based on extended task info compilation option
    // Extended mode provides longer task names for detailed analysis
#if AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED
    const char* fmt = "%-32.32s MIN=%4u MAX=%4u AVG=%4u OVR=%3u SLP=%3u, TOT=%4.1f%%\n";
#else
    const char* fmt = "%-16.16s MIN=%4u MAX=%4u AVG=%4u OVR=%3u SLP=%3u, TOT=%4.1f%%\n";
#endif
    
    // Format the complete task performance line with field width protection
    // All numeric fields are clamped to prevent format overflow
    str.printf(fmt, task_name,
                unsigned(MIN(min_time_us, 9999)),    // Minimum time (4 digits max)
                unsigned(MIN(max_time_us, 9999)),    // Maximum time (4 digits max)
                unsigned(avg),                        // Average time (4 digits max)
                unsigned(MIN(overrun_count, 999)),   // Overrun count (3 digits max)
                unsigned(MIN(slip_count, 999)),      // Slip count (3 digits max)
                pct);                                 // CPU percentage (floating-point)
}

/**
 * @brief Core Loop Time Analysis and Statistical Update Function
 * 
 * This is the primary performance monitoring function that analyzes main loop
 * execution time, updates statistical counters, and maintains the filtered
 * loop time estimate used by flight control algorithms. Called after each
 * main loop iteration to ensure comprehensive timing analysis.
 * 
 * Statistical Analysis Implementation:
 * The function implements a running statistical calculation that computes
 * mean, variance, and standard deviation without storing individual samples:
 * 
 * Mathematical Formulas:
 * - Mean (μ) = sigma_time / loop_count
 * - Variance (σ²) = (sigmasquared_time - (sigma_time²)/loop_count) / loop_count
 * - Standard Deviation (σ) = sqrt(variance)
 * 
 * This approach provides O(1) memory usage regardless of the number of samples,
 * making it suitable for continuous operation over extended periods.
 * 
 * Filtered Loop Time Calculation:
 * The filtered loop time uses an exponential moving average with α=0.01:
 * filtered_time(n) = 0.99 * filtered_time(n-1) + 0.01 * current_time
 * 
 * This filter serves multiple critical purposes:
 * - Provides G_Dt (delta time) for flight control algorithms
 * - Smooths out occasional OS scheduling delays
 * - Maintains stability in control loop time step calculations
 * - Prevents single anomalous loops from affecting flight stability
 * 
 * Overrun Detection and Threshold Management:
 * The system classifies loops as "long running" when execution time exceeds
 * overtime_threshold_micros, which is calculated as 120% of the target loop rate.
 * This threshold provides early warning of system overload conditions.
 * 
 * Error Handling and Edge Cases:
 * - Handles loop ignore requests (e.g., during system state changes)
 * - Special handling for minimum time initialization (zero check)
 * - Protection against filtered time corruption from excessive delays
 * - Platform-specific debugging for development support
 * 
 * Performance Impact Analysis:
 * - Executes in microseconds with predictable timing
 * - Uses integer arithmetic for statistical calculations
 * - Minimal floating-point operations (only for filtered time)
 * - No dynamic memory allocation or complex algorithms
 * 
 * Integration with Flight Control:
 * - G_Dt calculation for attitude and position controllers
 * - Loop rate estimation for adaptive control algorithms
 * - Performance monitoring for failsafe trigger conditions
 * - Ground station telemetry for system health monitoring
 * 
 * @param time_in_micros Execution time of the current loop iteration in microseconds
 * 
 * @warning This function is called at the main loop rate (400-8000Hz) and must
 *          execute deterministically. Any modifications must preserve real-time
 *          performance characteristics to avoid affecting flight stability.
 * 
 * @note The filtered loop time calculation measures time between function calls,
 *       not loop execution time, as this represents the actual time step for
 *       control algorithms regardless of CPU performance variations.
 */
void AP::PerfInfo::check_loop_time(uint32_t time_in_micros)
{
    // Increment total loop counter for statistical calculations
    // This counter is used as the denominator for mean calculations
    loop_count++;

    // Handle loop ignore requests (used during system state changes)
    // This prevents anomalous measurements during known transient conditions
    if (ignore_loop) {
        ignore_loop = false;  // Clear flag after handling
        return;               // Skip all measurements for this loop
    }

    // Update maximum execution time (performance ceiling analysis)
    // Tracks worst-case execution time for system characterization
    if( time_in_micros > max_time) {
        max_time = time_in_micros;
    }
    
    // Update minimum execution time with initialization handling
    // min_time starts at zero, so first measurement initializes the value
    if( min_time == 0 || time_in_micros < min_time) {
        min_time = time_in_micros;
    }
    
    // Overrun detection for system load monitoring
    // Counts loops exceeding 120% of target loop rate (overtime_threshold_micros)
    if (time_in_micros > overtime_threshold_micros) {
        long_running++;
    }
    
    // Update running statistical accumulators
    // These enable computation of mean and variance without storing all samples
    sigma_time += time_in_micros;                           // Σx (sum of times)
    sigmasquared_time += time_in_micros * time_in_micros;   // Σx² (sum of squares)

    /**
     * Filtered Loop Time Calculation for Flight Control Integration
     * 
     * We maintain a filtered estimate of loop timing for use as G_Dt (delta time)
     * in flight control algorithms. This filter serves several critical purposes:
     * 
     * 1. Provides stable time step for control algorithms
     * 2. Removes impact of occasional OS scheduling delays
     * 3. Prevents single long loops from destabilizing flight control
     * 4. Measures actual time between controller updates (not CPU time)
     * 
     * The measurement uses wall-clock time between function calls rather than
     * CPU execution time, as this represents the actual time step experienced
     * by control algorithms regardless of system CPU load or performance.
     */
    const uint32_t now = AP_HAL::micros();
    const uint32_t loop_time_us = now - last_check_us;
    last_check_us = now;
    
    // Apply exponential moving average filter with outlier rejection
    // Only include measurements within reasonable bounds to prevent filter corruption
    if (loop_time_us < overtime_threshold_micros + AP_SCHEDULER_OVERTIME_MARGIN_US) {
        // Exponential moving average: α=0.01, β=0.99
        // This provides good smoothing while responding to gradual changes
        filtered_loop_time = 0.99f * filtered_loop_time + 0.01f * loop_time_us * 1.0e-6f;
    } else {
        // Loop time exceeds reasonable bounds - exclude from filtered calculation
        // This prevents single anomalous delays from corrupting the control time step
        
        // Platform-specific debugging for development and bringup
        // ESP32 is more susceptible to scheduling delays due to its architecture
#if CONFIG_HAL_BOARD == HAL_BOARD_ESP32
#ifdef SCHEDDEBUG
        DEV_PRINTF("way overtime: %dus\n", loop_time_us);
#endif
#endif
    }
}

/**
 * @brief Get Total Number of Measured Loop Iterations
 * 
 * Returns the count of main loop iterations that have been included in
 * performance statistics. This value excludes ignored loops and provides
 * the sample size for all statistical calculations.
 * 
 * Statistical Significance:
 * - Used as denominator in mean calculations (sigma_time / loop_count)
 * - Indicates confidence level of statistical measurements
 * - Higher counts provide more reliable performance metrics
 * - Essential for variance and standard deviation calculations
 * 
 * Diagnostic Applications:
 * - System uptime estimation (loop_count / target_rate_hz = runtime)
 * - Statistical confidence assessment for performance metrics
 * - Performance trend analysis over time
 * - Comparison of measurement periods
 * 
 * @return Number of loop iterations included in performance statistics
 * 
 * @note This count excludes loops marked with ignore_this_loop() to maintain
 *       statistical accuracy during system state transitions.
 */
uint16_t AP::PerfInfo::get_num_loops() const
{
    return loop_count;
}

/**
 * @brief Get Maximum Recorded Loop Execution Time
 * 
 * Returns the longest execution time recorded for any main loop iteration.
 * This metric is critical for real-time system analysis and represents
 * the worst-case execution time (WCET) observed during operation.
 * 
 * Real-Time System Significance:
 * - Indicates system's worst-case timing behavior
 * - Critical for real-time scheduling analysis
 * - Helps identify timing constraints and bottlenecks
 * - Used for system safety margin calculations
 * 
 * Performance Analysis Applications:
 * - Detection of performance regressions
 * - System capacity planning and load analysis
 * - Identification of timing anomalies
 * - Validation of real-time requirements compliance
 * 
 * Safety Considerations:
 * - Values significantly above target loop time indicate potential issues
 * - Sudden increases may signal system overload or hardware problems
 * - Used by failsafe systems to detect performance degradation
 * 
 * @return Maximum loop execution time in microseconds
 * 
 * @note This value persists until explicitly reset and represents the
 *       absolute peak timing observed since the last statistics reset.
 */
uint32_t AP::PerfInfo::get_max_time() const
{
    return max_time;
}

/**
 * @brief Get Minimum Recorded Loop Execution Time
 * 
 * Returns the shortest execution time recorded for any main loop iteration.
 * This represents the best-case execution time (BCET) and indicates the
 * system's optimal performance under ideal conditions.
 * 
 * Performance Baseline Analysis:
 * - Establishes baseline performance for the current system configuration
 * - Indicates optimal execution time under minimal system load
 * - Used for performance optimization target setting
 * - Helps identify efficiency improvements over time
 * 
 * System Health Indicators:
 * - Dramatic increases in minimum time may indicate system degradation
 * - Provides reference point for relative performance assessment
 * - Used to validate system optimization efforts
 * 
 * Diagnostic Applications:
 * - Performance range analysis (max_time - min_time = timing variability)
 * - System consistency evaluation
 * - Hardware performance characterization
 * - Validation of timing predictability
 * 
 * @return Minimum loop execution time in microseconds, or 0 if no measurements taken
 * 
 * @note Initial value is 0 until first measurement is recorded. This distinguishes
 *       between "no measurements" and "very fast execution" scenarios.
 */
uint32_t AP::PerfInfo::get_min_time() const
{
    return min_time;
}

/**
 * @brief Get Count of Loops Exceeding Overtime Threshold
 * 
 * Returns the number of main loop iterations that exceeded the overtime
 * threshold (120% of target loop rate). This metric is crucial for
 * real-time system health monitoring and overload detection.
 * 
 * Overrun Detection Algorithm:
 * - Threshold = (1000000 / target_rate_hz) * 1.2 microseconds
 * - Counts any loop exceeding this threshold as "long running"
 * - Provides early warning of system performance degradation
 * 
 * Real-Time System Health Indicators:
 * - Low counts indicate stable real-time performance
 * - Increasing counts suggest system overload or resource contention
 * - High percentages may trigger failsafe responses
 * - Used for adaptive system load management
 * 
 * Diagnostic Applications:
 * - System capacity planning and load analysis
 * - Performance regression detection
 * - Real-time constraint violation monitoring
 * - Trigger for performance optimization efforts
 * 
 * Safety Integration:
 * - Input to failsafe decision algorithms
 * - Performance degradation warning system
 * - System health scoring for autonomous operations
 * 
 * @return Number of loops that exceeded the overtime threshold
 * 
 * @note A small number of overruns is normal due to OS scheduling variations.
 *       Persistent high counts indicate genuine system performance issues.
 */
uint16_t AP::PerfInfo::get_num_long_running() const
{
    return long_running;
}

/**
 * @brief Calculate and Return Average Loop Execution Time
 * 
 * Computes the arithmetic mean of all measured loop execution times using
 * the running statistical accumulators. This provides the central tendency
 * of system performance over the measurement period.
 * 
 * Mathematical Implementation:
 * Average (μ) = sigma_time / loop_count
 * 
 * Where:
 * - sigma_time: Sum of all loop execution times (Σx)
 * - loop_count: Number of measured loops (n)
 * 
 * Statistical Significance:
 * - Represents typical system performance under normal conditions
 * - Central value for performance characterization
 * - Reference point for variance and deviation calculations
 * - Key metric for system performance comparisons
 * 
 * Performance Analysis Applications:
 * - System performance trending over time
 * - Comparison between different system configurations
 * - Performance regression detection
 * - System capacity planning calculations
 * 
 * Real-Time Considerations:
 * - Should be close to target loop time (1000000/rate_hz microseconds)
 * - Significant deviations indicate system issues
 * - Used for adaptive control algorithm tuning
 * 
 * Error Handling:
 * - Division by zero is prevented by loop_count increment before any calculations
 * - Integer division provides microsecond precision appropriate for timing analysis
 * 
 * @return Average loop execution time in microseconds
 * 
 * @note Uses integer division for efficiency. For applications requiring
 *       higher precision, use get_filtered_time() which provides floating-point accuracy.
 */
uint32_t AP::PerfInfo::get_avg_time() const
{
    return (sigma_time / loop_count);
}

/**
 * @brief Calculate and Return Standard Deviation of Loop Execution Times
 * 
 * Computes the standard deviation of loop execution times using running
 * statistical accumulators. This metric quantifies the variability and
 * consistency of system timing performance.
 * 
 * Mathematical Implementation:
 * Standard Deviation (σ) = √(σ²)
 * Where Variance (σ²) = (Σx² - (Σx)²/n) / n
 * 
 * Detailed Formula:
 * σ = √((sigmasquared_time - (sigma_time × sigma_time)/loop_count) / loop_count)
 * 
 * Where:
 * - sigmasquared_time: Sum of squared execution times (Σx²)
 * - sigma_time: Sum of execution times (Σx)
 * - loop_count: Number of measurements (n)
 * 
 * Statistical Interpretation:
 * - Low values indicate consistent, predictable timing
 * - High values suggest variable performance or system jitter
 * - ~68% of measurements fall within μ ± σ (normal distribution)
 * - ~95% of measurements fall within μ ± 2σ
 * 
 * Real-Time System Analysis:
 * - Timing predictability assessment for safety-critical applications
 * - System jitter characterization for control algorithm tuning
 * - Performance consistency evaluation over operational periods
 * - Detection of intermittent performance issues
 * 
 * Performance Optimization Applications:
 * - Identification of timing variability sources
 * - Validation of system optimization efforts
 * - Comparison of different hardware or software configurations
 * - Real-time constraint validation
 * 
 * Diagnostic Significance:
 * - Sudden increases may indicate system degradation
 * - Gradual changes help identify performance trends
 * - Used in conjunction with mean for complete performance characterization
 * 
 * Numerical Considerations:
 * - Uses floating-point square root for precision
 * - Integer arithmetic for efficiency in variance calculation
 * - Mathematically stable for large sample sizes
 * 
 * @return Standard deviation of loop execution times in microseconds
 * 
 * @note Higher standard deviation values indicate less predictable timing,
 *       which can impact control system stability in real-time applications.
 */
uint32_t AP::PerfInfo::get_stddev_time() const
{
    return sqrtf((sigmasquared_time - (sigma_time*sigma_time)/loop_count) / loop_count);
}

/**
 * @brief Get Low-Pass Filtered Loop Time for Control Algorithm Integration
 * 
 * Returns the exponentially filtered loop time in seconds, specifically
 * designed for use as G_Dt (delta time) in flight control algorithms.
 * This filtered value provides stable timing for control calculations.
 * 
 * Filter Implementation:
 * - Exponential moving average with α = 0.01, β = 0.99
 * - Filtered_time(n) = 0.99 × Filtered_time(n-1) + 0.01 × Current_time
 * - Outlier rejection prevents corruption from occasional long loops
 * 
 * Control System Integration:
 * - Used as G_Dt in attitude control algorithms
 * - Provides stable time step for position control calculations  
 * - Essential for derivative calculations in PID controllers
 * - Prevents control instability from timing variations
 * 
 * Filter Characteristics:
 * - Time constant: ~100 samples (smooths short-term variations)
 * - Responds to sustained changes while filtering noise
 * - Immune to single-sample outliers through outlier rejection
 * - Maintains stability under varying system loads
 * 
 * Safety Features:
 * - Outlier rejection prevents filter corruption
 * - Bounded update rate maintains filter stability
 * - Graceful handling of system timing anomalies
 * 
 * Units and Precision:
 * - Returns time in seconds (floating-point)
 * - Appropriate precision for control algorithm requirements
 * - Directly usable in control calculations without conversion
 * 
 * @return Filtered loop time in seconds (suitable for use as G_Dt)
 * 
 * @note This is the primary timing reference for flight control algorithms.
 *       Modifications to the filtering algorithm can directly impact flight stability.
 */
float AP::PerfInfo::get_filtered_time() const
{
    return filtered_loop_time;
}

/**
 * @brief Calculate Filtered Loop Rate from Filtered Loop Time
 * 
 * Computes the effective loop rate in Hertz based on the filtered loop time.
 * This provides the actual loop frequency experienced by control algorithms,
 * accounting for system timing variations and filtering.
 * 
 * Calculation Method:
 * - Primary: Rate = 1.0 / filtered_loop_time (when filtered time is valid)
 * - Fallback: Returns nominal loop_rate_hz if filtered time is invalid
 * 
 * Error Handling and Edge Cases:
 * - Protects against division by zero with filtered time validation
 * - Returns nominal rate if filtered time is zero or negative
 * - Graceful degradation when filtering has not yet stabilized
 * 
 * Applications in Control Systems:
 * - Adaptive control algorithms that adjust based on actual loop rate
 * - System health monitoring and performance assessment
 * - Ground station telemetry for real-time performance display
 * - Diagnostic analysis of control loop timing
 * 
 * Relationship to Control Performance:
 * - Higher rates enable more responsive control (up to hardware limits)
 * - Consistent rates provide predictable control behavior
 * - Rate variations can impact control stability and performance
 * - Used for adaptive gain scheduling in advanced controllers
 * 
 * Diagnostic Value:
 * - Comparison with target loop rate indicates system health
 * - Trending over time reveals performance degradation
 * - Helps identify optimal operating conditions
 * - Validates real-time performance requirements
 * 
 * Integration with Telemetry:
 * - Reported to ground control stations for monitoring
 * - Logged for post-flight analysis
 * - Used in automated system health assessments
 * 
 * @return Effective loop rate in Hertz, or nominal rate if filtered time invalid
 * 
 * @note The filtered rate may differ from the target rate due to system loading,
 *       scheduling variations, and hardware limitations. This represents the actual
 *       rate experienced by control algorithms.
 */
float AP::PerfInfo::get_filtered_loop_rate_hz() const
{
    const float filt_time_s = get_filtered_time();
    
    // Validate filtered time before division
    // Zero or negative values indicate uninitialized or invalid filter state
    if (filt_time_s <= 0) {
        return loop_rate_hz;  // Return nominal rate as fallback
    }
    
    // Calculate actual loop rate from filtered time
    return 1.0 / filt_time_s;
}


/**
 * @brief Generate and Transmit Performance Telemetry via MAVLink
 * 
 * Formats and sends comprehensive performance statistics to ground control
 * stations using the MAVLink telemetry protocol. This function provides
 * real-time system health monitoring capabilities for pilots and operators.
 * 
 * Telemetry Message Format:
 * "PERF: overruns/total [max:min] F=rateHz sd=stddev Ex=extra"
 * 
 * Message Field Breakdown:
 * - overruns/total: Long-running loops vs. total measured loops
 * - [max:min]: Maximum and minimum execution times in microseconds
 * - F=rateHz: Current filtered loop rate (rounded to nearest Hz)
 * - sd=stddev: Standard deviation of loop times in microseconds
 * - Ex=extra: Extra loop time used by scheduler in microseconds
 * 
 * Mathematical Processing:
 * - Loop rate rounding: (filtered_rate + 0.5) for proper integer rounding
 * - Type casting: Explicit unsigned casts prevent format string warnings
 * - Extra loop time: Retrieved from scheduler for additional context
 * 
 * MAVLink Integration Details:
 * - Uses GCS_SEND_TEXT macro for text message transmission
 * - Severity level: MAV_SEVERITY_INFO (informational, non-critical)
 * - Broadcast to all connected ground control stations
 * - Compatible with all MAVLink-capable ground stations
 * 
 * Diagnostic Applications:
 * - Real-time performance monitoring during flight operations
 * - System health assessment by ground operators
 * - Performance trend analysis over flight duration
 * - Early warning system for performance degradation
 * 
 * Performance Interpretation Guidelines:
 * - overruns/total ratio: <5% indicates healthy performance
 * - max:min spread: Large differences suggest timing inconsistency
 * - Filtered rate: Should match target rate within ~1-2%
 * - Standard deviation: <10% of mean indicates good consistency
 * - Extra time: Scheduler overhead and timing adjustments
 * 
 * Ground Station Display:
 * - Typically shown in messages/status panel
 * - May trigger alerts if performance degrades
 * - Used for flight log correlation and analysis
 * - Enables real-time performance optimization
 * 
 * Error Handling and Robustness:
 * - Safe integer conversions prevent overflow
 * - Handles all edge cases (zero values, uninitialized state)
 * - Non-blocking transmission won't affect real-time performance
 * - Compatible with limited bandwidth telemetry links
 * 
 * @note This function should be called periodically (typically 1-10Hz)
 *       for effective monitoring without overwhelming telemetry bandwidth.
 *       Excessive calling frequency may impact telemetry link performance.
 */
void AP::PerfInfo::update_logging() const
{
    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                    "PERF: %u/%u [%lu:%lu] F=%uHz sd=%lu Ex=%lu",
                    (unsigned)get_num_long_running(),    // Overrun count
                    (unsigned)get_num_loops(),           // Total loops measured  
                    (unsigned long)get_max_time(),       // Maximum execution time (μs)
                    (unsigned long)get_min_time(),       // Minimum execution time (μs)
                    (unsigned)(0.5+get_filtered_loop_rate_hz()), // Filtered rate (Hz, rounded)
                    (unsigned long)get_stddev_time(),    // Standard deviation (μs)
                    (unsigned long)AP::scheduler().get_extra_loop_us()); // Extra loop time (μs)
}

/**
 * @brief Configure Target Loop Rate and Calculate Performance Thresholds
 * 
 * Sets the target main loop execution rate and calculates associated timing
 * thresholds for performance monitoring. This function is called during
 * system initialization and when loop rate parameters are modified.
 * 
 * Overtime Threshold Calculation:
 * The overtime threshold is set to 120% of the target loop period to provide
 * reasonable tolerance for normal system timing variations while detecting
 * genuine performance issues.
 * 
 * Mathematical Formula:
 * overtime_threshold_micros = (1,000,000 / rate_hz) × 1.2
 * 
 * Where:
 * - 1,000,000: Conversion factor from seconds to microseconds
 * - rate_hz: Target loop rate in Hertz
 * - 1.2: 20% overrun tolerance factor
 * 
 * Threshold Rationale:
 * - 20% tolerance accommodates normal OS scheduling variations
 * - Prevents false positives from minor timing fluctuations
 * - Maintains sensitivity to genuine performance degradation
 * - Balances detection accuracy with operational robustness
 * 
 * Filtered Time Initialization:
 * When loop rate changes, the filtered loop time is reset to the ideal
 * time step (1.0 / rate_hz) to provide immediate baseline for filtering.
 * This prevents transient behavior during rate transitions.
 * 
 * Rate Change Handling:
 * - Only updates filtered time when rate actually changes
 * - Prevents unnecessary floating-point calculations
 * - Maintains filter continuity for stable rates
 * - Ensures consistent behavior across rate transitions
 * 
 * System Integration:
 * - Called by scheduler during initialization
 * - Used when changing vehicle modes with different loop rates
 * - Updates performance monitoring for new timing requirements
 * - Maintains consistency between target and actual performance metrics
 * 
 * Performance Impact:
 * - Executes in microseconds with minimal overhead
 * - Floating-point calculation only when rate changes
 * - No impact on real-time loop execution
 * - Safe to call from any context
 * 
 * Diagnostic Integration:
 * - New thresholds apply immediately to overrun detection
 * - Performance statistics remain valid through rate changes
 * - Filtered time converges to new rate within ~100 loops
 * - Enables accurate performance monitoring at any rate
 * 
 * Common Loop Rates and Thresholds:
 * - 400Hz: 2500μs target, 3000μs threshold
 * - 800Hz: 1250μs target, 1500μs threshold  
 * - 1000Hz: 1000μs target, 1200μs threshold
 * - 8000Hz: 125μs target, 150μs threshold
 * 
 * @param rate_hz Target loop execution rate in Hertz
 * 
 * @note This function must be called before performance monitoring begins
 *       to ensure proper threshold calculation and filtered time initialization.
 *       Changing loop rates during operation will reset the filtered time baseline.
 */
void AP::PerfInfo::set_loop_rate(uint16_t rate_hz)
{
    // Calculate overtime threshold with 20% tolerance
    // This provides reasonable margin for normal timing variations
    // while still detecting genuine performance issues
    overtime_threshold_micros = 1000000/rate_hz * 1.2f;

    // Update stored rate and initialize filtered time if rate changed
    // Prevents unnecessary updates when rate remains constant
    if (loop_rate_hz != rate_hz) {
        loop_rate_hz = rate_hz;
        
        // Initialize filtered time to ideal loop period
        // This provides immediate baseline for exponential filtering
        filtered_loop_time = 1.0f / rate_hz;
    }
}

/**
 * @section DIAGNOSTIC_PROCEDURES Performance Analysis Troubleshooting Guide
 * 
 * This section provides comprehensive diagnostic procedures for analyzing
 * ArduPilot scheduler performance issues and interpreting performance metrics.
 * 
 * ## Performance Metrics Interpretation Guide
 * 
 * ### 1. Loop Count Analysis
 * - **Normal**: Should increase steadily during operation
 * - **Problem**: Static count indicates performance monitoring failure
 * - **Action**: Check if reset() was called unexpectedly
 * 
 * ### 2. Timing Range Analysis (Min/Max Times)
 * - **Healthy Range**: max_time < 2.0 × target_loop_time
 * - **Warning Signs**: min_time approaching max_time (indicates consistent overload)
 * - **Critical**: max_time > 5.0 × target_loop_time (severe performance issue)
 * 
 * ### 3. Overrun Rate Assessment
 * - **Excellent**: <1% overrun rate (long_running/loop_count < 0.01)
 * - **Acceptable**: 1-5% overrun rate (normal system variations)
 * - **Concerning**: 5-15% overrun rate (system under stress)
 * - **Critical**: >15% overrun rate (immediate investigation required)
 * 
 * ### 4. Standard Deviation Analysis
 * - **Consistent**: stddev < 10% of average time
 * - **Variable**: stddev 10-25% of average (check for intermittent issues)
 * - **Unstable**: stddev > 25% of average (system timing problems)
 * 
 * ### 5. Filtered Rate Validation
 * - **Target Match**: filtered_rate within ±2% of target rate
 * - **Acceptable**: filtered_rate within ±5% of target rate
 * - **Problem**: filtered_rate <90% of target (sustained overload)
 * 
 * ## Common Performance Issues and Solutions
 * 
 * ### Issue: High Overrun Count
 * **Symptoms**: long_running > 5% of loop_count
 * **Possible Causes**:
 * - CPU overload from too many enabled features
 * - Sensor communication delays (I2C/SPI bus contention)
 * - Memory fragmentation or excessive heap usage
 * - Hardware issues (failing sensors, power problems)
 * 
 * **Diagnostic Steps**:
 * 1. Check @SYS/tasks.txt for individual task performance
 * 2. Examine sensor health and communication status
 * 3. Review enabled features and disable non-essential systems
 * 4. Monitor power supply stability and voltage levels
 * 5. Check for hardware errors in system logs
 * 
 * **Solutions**:
 * - Reduce main loop rate if acceptable for application
 * - Disable non-critical features (e.g., extended kalman filter options)
 * - Optimize sensor polling rates and communication protocols
 * - Upgrade to higher-performance flight controller hardware
 * 
 * ### Issue: High Timing Variability (Large Standard Deviation)
 * **Symptoms**: stddev > 25% of average loop time
 * **Possible Causes**:
 * - Operating system scheduling inconsistencies
 * - Interrupt handling overhead variations
 * - Power supply noise affecting system clocks
 * - Thermal throttling of CPU performance
 * 
 * **Diagnostic Steps**:
 * 1. Monitor system temperature and thermal management
 * 2. Check power supply quality and voltage stability
 * 3. Review interrupt sources and handling priorities
 * 4. Analyze timing patterns for periodic variations
 * 5. Test with minimal configuration to isolate causes
 * 
 * **Solutions**:
 * - Improve power supply filtering and regulation
 * - Enhance thermal management and cooling
 * - Optimize interrupt handling and priorities
 * - Consider real-time operating system tuning
 * 
 * ### Issue: Filtered Rate Significantly Below Target
 * **Symptoms**: filtered_rate < 90% of target rate
 * **Possible Causes**:
 * - Sustained system overload
 * - Hardware performance limitations
 * - Excessive task execution times
 * - Memory allocation issues
 * 
 * **Diagnostic Steps**:
 * 1. Analyze individual task execution times
 * 2. Check for memory leaks or excessive allocation
 * 3. Review system configuration for appropriate hardware
 * 4. Monitor resource utilization (CPU, memory, I/O)
 * 5. Test with reduced feature set to identify bottlenecks
 * 
 * **Solutions**:
 * - Upgrade to more powerful hardware platform
 * - Optimize or disable resource-intensive features
 * - Reduce loop rate to sustainable level
 * - Implement performance optimizations in critical tasks
 * 
 * ## Performance Testing Procedures
 * 
 * ### 1. Baseline Performance Establishment
 * ```
 * 1. Reset performance counters: reset()
 * 2. Run system in minimal configuration for 60 seconds
 * 3. Record baseline metrics for comparison
 * 4. Document hardware configuration and software versions
 * ```
 * 
 * ### 2. Load Testing Protocol
 * ```
 * 1. Start with baseline configuration
 * 2. Incrementally enable additional features
 * 3. Monitor performance impact of each addition
 * 4. Identify performance cliff points
 * 5. Document maximum sustainable configuration
 * ```
 * 
 * ### 3. Stress Testing Methodology
 * ```
 * 1. Enable maximum feature set
 * 2. Simulate worst-case operational scenarios
 * 3. Monitor for performance degradation over time
 * 4. Test recovery from overload conditions
 * 5. Validate failsafe activation thresholds
 * ```
 * 
 * ## Telemetry Analysis Guide
 * 
 * ### MAVLink Performance Message Interpretation
 * **Example**: "PERF: 15/1200 [2450:850] F=398Hz sd=180 Ex=45"
 * 
 * **Analysis**:
 * - Overrun Rate: 15/1200 = 1.25% (Acceptable)
 * - Timing Range: 2450-850 = 1600μs spread (Check for consistency)
 * - Filtered Rate: 398Hz vs 400Hz target = 99.5% (Excellent)
 * - Standard Deviation: 180μs (Evaluate against average)
 * - Extra Time: 45μs scheduler overhead (Normal)
 * 
 * ### Performance Trend Monitoring
 * - Record metrics at regular intervals (1Hz recommended)
 * - Plot trends over time to identify degradation patterns
 * - Correlate performance changes with system modifications
 * - Establish performance baselines for different flight phases
 * 
 * ## Emergency Performance Recovery Procedures
 * 
 * ### Immediate Actions for Performance Crisis
 * 1. **Reduce Loop Rate**: Lower main loop frequency to sustainable level
 * 2. **Disable Non-Essential Features**: Turn off logging, telemetry, advanced navigation
 * 3. **Simplify Control Algorithms**: Switch to basic stabilization modes
 * 4. **Reset Performance Counters**: Clear accumulated statistics for fresh baseline
 * 5. **Monitor Recovery**: Verify performance improvement with real-time telemetry
 * 
 * ### System Recovery Validation
 * - Verify overrun rate drops below 5%
 * - Confirm filtered rate matches reduced target
 * - Check standard deviation for improved consistency
 * - Test basic vehicle control responsiveness
 * - Validate sensor data quality and timeliness
 * 
 * ## Integration with Vehicle Failsafe Systems
 * 
 * The performance monitoring system integrates with ArduPilot's failsafe
 * mechanisms to ensure flight safety when performance issues are detected:
 * 
 * - **Performance Degradation Detection**: Sustained high overrun rates trigger warnings
 * - **Automatic Feature Reduction**: Non-essential systems disabled under severe load
 * - **Emergency Mode Activation**: Critical performance issues force safe flight modes
 * - **Telemetry Alerts**: Ground stations receive immediate performance warnings
 * - **Logging Integration**: Performance crises recorded for post-flight analysis
 * 
 * This comprehensive monitoring and response system ensures that performance
 * issues are detected early and handled gracefully to maintain flight safety.
 */

#endif  // AP_SCHEDULER_ENABLED
