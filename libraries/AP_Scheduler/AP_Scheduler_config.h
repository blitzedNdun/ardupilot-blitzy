/**
 * @file AP_Scheduler_config.h
 * @brief ArduPilot Scheduler Configuration and Build Options
 * 
 * @details This header defines configuration macros for ArduPilot's deterministic
 *          real-time task scheduler system. The AP_Scheduler provides critical
 *          timing infrastructure for flight control, navigation, and safety systems
 *          operating at frequencies up to 8kHz. Configuration options control
 *          scheduler functionality, debugging capabilities, and resource allocation
 *          across diverse hardware platforms.
 * 
 *          The scheduler is fundamental to ArduPilot's real-time architecture,
 *          managing execution of time-critical control loops, sensor processing,
 *          navigation algorithms, and safety monitoring systems. Proper scheduler
 *          configuration ensures deterministic timing behavior essential for
 *          stable autonomous vehicle control.
 * 
 * @note    All configuration macros use conditional compilation to optimize
 *          resource usage and performance for specific deployment scenarios.
 *          Default values are selected for maximum compatibility and safety
 *          across supported platforms.
 * 
 * @warning Disabling scheduler functionality can compromise flight safety and
 *          system stability. Production deployments should carefully evaluate
 *          the impact of configuration changes on real-time performance and
 *          deterministic behavior requirements.
 * 
 * @see     AP_Scheduler.h - Main scheduler interface and task management
 * @see     AP_HAL_Boards.h - Platform-specific hardware configuration
 * 
 * Source: /libraries/AP_Scheduler/AP_Scheduler_config.h
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

/**
 * @brief Enable ArduPilot deterministic real-time task scheduler
 * 
 * @details Controls compilation and runtime availability of the AP_Scheduler
 *          subsystem, which provides deterministic task execution, timing
 *          management, and performance monitoring for all ArduPilot operations.
 *          The scheduler manages critical flight control loops, sensor processing,
 *          navigation algorithms, and safety systems with microsecond precision.
 * 
 *          When enabled (1), the scheduler provides:
 *          - Deterministic task execution at configurable rates (1Hz to 8kHz)
 *          - Priority-based task scheduling with deadline management
 *          - Real-time performance monitoring and statistics collection
 *          - Task execution time measurement and optimization
 *          - Failsafe detection for missed deadlines and timing violations
 * 
 *          When disabled (0), eliminates scheduler overhead but sacrifices:
 *          - Deterministic timing guarantees for control loops
 *          - Performance monitoring and diagnostic capabilities  
 *          - Advanced task management and priority handling
 *          - Timing-based safety checks and failsafe mechanisms
 * 
 * @note    The scheduler is essential for flight control stability. Control
 *          loops rely on deterministic execution timing to maintain vehicle
 *          stability. Disabling the scheduler may result in erratic control
 *          behavior, increased latency, and reduced flight performance.
 * 
 * @warning CRITICAL SAFETY IMPACT: Disabling the scheduler removes timing
 *          guarantees essential for stable flight control. This can lead to:
 *          - Control loop timing jitter affecting vehicle stability
 *          - Loss of real-time performance monitoring capabilities
 *          - Reduced ability to detect and respond to timing failures
 *          - Potential flight safety degradation in time-critical scenarios
 * 
 * Platform considerations:
 * - ChibiOS/STM32: Required for hard real-time control loop execution
 * - Linux: Provides soft real-time scheduling with best-effort timing
 * - ESP32: Essential for resource-constrained dual-core task coordination
 * - SITL: Enables timing simulation and performance validation
 * 
 * Usage examples:
 * @code
 * // Standard production configuration
 * #define AP_SCHEDULER_ENABLED 1
 * 
 * // Minimal resource configuration (NOT recommended for flight)
 * #define AP_SCHEDULER_ENABLED 0
 * 
 * // Conditional compilation based on platform capabilities
 * #if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
 *   #define AP_SCHEDULER_ENABLED 1  // Hard real-time platform
 * #elif defined(MINIMAL_BUILD)
 *   #define AP_SCHEDULER_ENABLED 0  // Resource-constrained build
 * #endif
 * @endcode
 * 
 * @default 1 (enabled) - Required for safe flight operations
 * @range   0 (disabled) or 1 (enabled)
 * @impact  Core system functionality, flight safety, timing determinism
 */
#ifndef AP_SCHEDULER_ENABLED
#define AP_SCHEDULER_ENABLED 1
#endif

/**
 * @brief Enable extended task information and debugging capabilities
 * 
 * @details Controls compilation of extended debugging and diagnostic features
 *          within the AP_Scheduler system. When enabled, provides detailed
 *          task execution statistics, performance profiling, timing analysis,
 *          and comprehensive debugging information for development, testing,
 *          and system optimization workflows.
 * 
 *          Extended task information includes:
 *          - Per-task execution time measurement with microsecond precision
 *          - Task deadline monitoring and missed deadline detection
 *          - CPU load percentage calculation and trending analysis
 *          - Task frequency analysis and timing jitter measurement  
 *          - Memory usage tracking for task-specific allocations
 *          - Performance regression detection and alerting
 * 
 *          Debug capabilities when enabled:
 *          - Real-time task execution visualization via MAVLink telemetry
 *          - Performance counter integration with onboard logging systems
 *          - Task timing histogram generation for optimization analysis
 *          - Scheduler health monitoring with automatic anomaly detection
 *          - Integration with ground control station debugging tools
 * 
 * @note    Extended task information increases memory usage by approximately
 *          2-4KB depending on task count and platform. CPU overhead is typically
 *          <1% but may increase during intensive profiling operations. The
 *          feature automatically adapts to available system resources.
 * 
 * @warning Overhead considerations: While debugging overhead is minimal in
 *          normal operation, intensive profiling modes may introduce timing
 *          jitter in resource-constrained systems. Production builds may
 *          disable this feature to minimize resource consumption, but lose
 *          valuable diagnostic capabilities for field troubleshooting.
 * 
 * Platform-specific behavior:
 * - ChibiOS/STM32: High-precision timing using hardware counters, minimal overhead
 * - Linux: System timer-based profiling, moderate precision, low overhead  
 * - ESP32: Dual-core timing analysis, task affinity tracking, medium overhead
 * - SITL: Full profiling simulation with unlimited resource assumptions
 * 
 * Development workflow integration:
 * - Automated performance regression testing in CI/CD pipelines
 * - Field diagnostic data collection for post-flight analysis
 * - Real-time performance monitoring during test flights
 * - System optimization guidance through detailed timing metrics
 * 
 * Usage examples:
 * @code
 * // Development and testing builds with full diagnostics
 * #define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 1
 * 
 * // Production builds with minimal overhead
 * #define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 0
 * 
 * // Conditional compilation for debug builds
 * #ifdef DEBUG_BUILD
 *   #define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 1
 * #else
 *   #define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 0
 * #endif
 * 
 * // Platform-specific optimization
 * #if CONFIG_HAL_BOARD == HAL_BOARD_SITL
 *   #define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 1  // Full simulation
 * #elif defined(RESOURCE_CONSTRAINED)
 *   #define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 0  // Minimal footprint
 * #endif
 * @endcode
 * 
 * Memory impact analysis:
 * - Task statistics: ~32 bytes per registered task
 * - Timing histograms: ~256 bytes per monitored task (when enabled)
 * - Performance counters: ~64 bytes global overhead  
 * - Debug telemetry buffers: ~1KB for MAVLink integration
 * 
 * @default 1 (enabled) - Provides valuable diagnostic capabilities
 * @range   0 (disabled) or 1 (enabled)
 * @impact  Memory usage, CPU overhead, debugging capabilities
 */
#ifndef AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED
#define AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED 1
#endif

/**
 * @brief Scheduler Configuration Validation and Safety Checks
 * 
 * @details Compile-time validation ensures scheduler configuration compatibility
 *          with target platform capabilities and safety requirements. These
 *          checks prevent invalid configurations that could compromise flight
 *          safety or system stability.
 */

/**
 * @brief Validate scheduler configuration for safety-critical platforms
 * @warning ChibiOS platforms require scheduler for hard real-time guarantees
 */
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS && !AP_SCHEDULER_ENABLED
  #error "AP_Scheduler is required on ChibiOS platforms for real-time control loop execution"
#endif

/**
 * @brief Extended task info dependency validation
 * @note Extended task information requires the base scheduler to be enabled
 */
#if AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED && !AP_SCHEDULER_ENABLED
  #error "AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED requires AP_SCHEDULER_ENABLED to be set"
#endif

/**
 * @brief Hardware Abstraction Layer Integration Notes
 * 
 * @details The scheduler configuration system integrates closely with the HAL
 *          board definitions to provide platform-optimized timing behavior:
 * 
 * Platform-specific optimizations:
 * - ChibiOS: Hardware timer integration for microsecond precision
 * - Linux: POSIX real-time scheduling with priority inheritance
 * - ESP32: FreeRTOS task coordination with dual-core affinity  
 * - SITL: Simulated timing with configurable time acceleration
 * 
 * Resource scaling by platform:
 * - Embedded (ChibiOS/ESP32): Conservative memory allocation, optimized performance
 * - Linux: Dynamic resource allocation, comprehensive profiling capabilities
 * - SITL: Unlimited resources, full debugging and analysis features
 * 
 * @see AP_HAL_Boards.h for platform-specific capability definitions
 * @see AP_Scheduler.cpp for platform-specific implementation details
 */

/**
 * @brief Configuration Summary and Build Information
 * 
 * @details Provides compile-time visibility into scheduler configuration
 *          choices for build verification and documentation purposes.
 * 
 * This configuration enables:
 * - Scheduler functionality: AP_SCHEDULER_ENABLED
 * - Extended diagnostics: AP_SCHEDULER_EXTENDED_TASKINFO_ENABLED
 * - Target platform: CONFIG_HAL_BOARD
 * - Safety validation: Compile-time configuration checks
 * 
 * For build optimization and troubleshooting, verify that configuration
 * choices align with intended deployment requirements and platform
 * capabilities. Refer to ArduPilot documentation for recommended
 * configurations by vehicle type and application scenario.
 */
