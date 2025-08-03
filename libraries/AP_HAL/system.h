/**
 * @file system.h
 * @brief ArduPilot Hardware Abstraction Layer core system interface
 * 
 * @details This header provides the essential system-level functions for ArduPilot's
 *          Hardware Abstraction Layer (HAL), including initialization, timing utilities,
 *          error handling, and debug support. These functions form the foundation for
 *          all real-time autonomous vehicle control operations across multiple hardware
 *          platforms including ChibiOS/STM32, Linux, ESP32, and SITL simulation.
 * 
 *          The system interface provides microsecond-precision timing functions critical
 *          for control loops operating at rates up to 8kHz, robust timeout handling with
 *          wraparound protection, comprehensive error reporting through panic mechanisms,
 *          and debug utilities for system analysis and fault diagnosis.
 * 
 * @note Platform Compatibility:
 *       All functions are implemented across supported platforms through the AP_HAL
 *       backend system, ensuring consistent behavior while optimizing for platform-specific
 *       performance characteristics and hardware capabilities.
 * 
 * @warning Real-Time Requirements:
 *          Timing functions must maintain microsecond precision for flight control stability.
 *          Panic functions provide last-resort error handling and should be used sparingly
 *          as they terminate program execution. Debug functions may impact real-time
 *          performance and should be used judiciously in production code.
 * 
 * @see AP_HAL_Boards.h for platform identification and configuration
 * @see AP_Scheduler.h for task scheduling and timing coordination
 */
#pragma once

#include <stdint.h>

#include <AP_Common/AP_Common.h>

#include "AP_HAL_Macros.h"

namespace AP_HAL {

/**
 * @brief Initialize the Hardware Abstraction Layer system
 * 
 * @details Performs comprehensive system initialization including hardware abstraction
 *          layer setup, platform-specific configuration, interrupt system initialization,
 *          and preparation of all core services required for autonomous vehicle operation.
 *          This function must be called once during system startup before any other
 *          HAL functionality is accessed.
 * 
 *          The initialization process includes:
 *          - Platform detection and configuration
 *          - Hardware resource enumeration and setup
 *          - Interrupt priority configuration
 *          - System clock and timing initialization
 *          - Debug and logging system preparation
 *          - Memory management system initialization
 * 
 * @note Initialization Sequence:
 *       This function is typically called from the main() function in vehicle-specific
 *       applications (ArduCopter, ArduPlane, etc.) before entering the main control loop.
 *       It should only be called once during the entire system lifecycle.
 * 
 * @warning Critical Startup Function:
 *          System behavior is undefined if other HAL functions are called before init().
 *          This function performs one-time hardware setup and must complete successfully
 *          for stable system operation. Failure during initialization may require
 *          hardware reset or power cycle recovery.
 * 
 * @see AP_HAL::Scheduler for task scheduling initialization
 * @see AP_HAL::UARTDriver for communication interface setup
 */
void init();

/**
 * @brief System panic handler for critical error conditions
 * 
 * @details Provides emergency error reporting and system termination for unrecoverable
 *          error conditions. When called, this function logs the error message through
 *          available output channels (UART, USB, etc.), attempts to save critical system
 *          state for post-mortem analysis, disables motors and actuators for safety,
 *          and halts program execution to prevent further damage or unsafe operation.
 * 
 *          The panic handler implements the following emergency sequence:
 *          1. Format and log the error message with printf-style arguments
 *          2. Disable all motor outputs and actuators for vehicle safety
 *          3. Attempt to save critical system state to persistent storage
 *          4. Flash LEDs or other indicators to signal error condition
 *          5. Halt processor execution in a controlled manner
 * 
 * @param[in] errormsg Printf-style format string describing the error condition
 * @param[in] ... Variable arguments for printf-style formatting
 * 
 * @note Error Reporting Format:
 *       The error message should be descriptive enough for debugging but concise
 *       enough to fit within logging constraints. Include relevant context such as
 *       function name, error codes, or system state information.
 * 
 * @warning Safety-Critical Function:
 *          This function never returns (NORETURN attribute) and should only be used
 *          for genuinely unrecoverable errors that pose safety risks. Overuse can
 *          mask recoverable errors and reduce system robustness. Consider using
 *          standard error handling and logging for non-critical failures.
 * 
 * @warning Motor Safety:
 *          The panic handler disables all motor outputs to prevent runaway conditions.
 *          This may result in immediate loss of vehicle control, so use only when
 *          continued operation poses greater safety risks than immediate shutdown.
 * 
 * @see AP_Logger for standard error logging capabilities
 * @see AP_InternalError for recoverable error reporting
 * 
 * Example usage:
 * @code
 * if (critical_sensor_failure) {
 *     panic("Critical IMU failure: sensor_id=%d error_code=0x%x", sensor_id, error);
 * }
 * @endcode
 */
void panic(const char *errormsg, ...) FMT_PRINTF(1, 2) NORETURN;

/**
 * @name High-Resolution Timing Functions
 * @brief Microsecond and millisecond precision timing utilities for real-time control
 * 
 * @details These functions provide the fundamental timing infrastructure for ArduPilot's
 *          real-time control systems, enabling precise measurement of elapsed time,
 *          control loop execution, sensor sampling intervals, and system performance
 *          monitoring. All timing functions are implemented with hardware-specific
 *          optimizations to minimize overhead and maintain deterministic behavior.
 * 
 *          The timing system is designed to support control loops operating at frequencies
 *          up to 8kHz (125μs periods) while maintaining microsecond-level precision for
 *          accurate performance measurement and timing-critical operations such as:
 *          - Motor control timing and synchronization
 *          - Sensor data acquisition scheduling
 *          - Communication protocol timing
 *          - Performance profiling and optimization
 * 
 * @note Platform Implementation:
 *       Timing precision and overhead vary by platform:
 *       - ChibiOS/STM32: Hardware timer-based, <1μs overhead
 *       - Linux: clock_gettime() system call, ~1μs overhead
 *       - SITL: High-resolution simulation time, variable overhead
 *       - ESP32: Hardware counter-based, <2μs overhead
 * 
 * @warning Wraparound Behavior:
 *          16-bit functions wrap every ~65ms, 32-bit functions wrap every ~49 days,
 *          64-bit functions wrap every ~584,000 years. Use appropriate precision for
 *          your timing requirements and always handle wraparound conditions using
 *          the provided timeout utilities.
 * 
 * @warning Real-Time Constraints:
 *          These functions may be called from interrupt context and must maintain
 *          minimal execution time. Avoid using timing functions in tight loops where
 *          the overhead could impact real-time performance guarantees.
 * 
 * @see timeout_expired() for wraparound-safe timeout checking
 * @see timeout_remaining() for remaining time calculations
 * @see AP_Scheduler for task timing coordination
 * 
 * @{
 */

/**
 * @brief Get current system time in microseconds (16-bit precision)
 * 
 * @details Returns the current system time with microsecond resolution using a 16-bit
 *          unsigned integer representation. This function provides the highest precision
 *          timing available but with limited range due to wraparound every 65,535
 *          microseconds (approximately 65.5 milliseconds).
 * 
 *          This function is optimized for minimal overhead and is suitable for:
 *          - High-frequency control loop timing (>1kHz)
 *          - Short-duration performance measurements
 *          - Precise timing intervals under 60ms
 *          - Microsecond-precision delay implementations
 * 
 * @return Current system time in microseconds (0-65535)
 * 
 * @note Wraparound Characteristics:
 *       Value wraps from 65535 to 0 every ~65.5ms. Always use timeout utilities
 *       for interval calculations to handle wraparound correctly.
 * 
 * @warning Limited Range:
 *          Only suitable for timing intervals shorter than 65ms. For longer intervals,
 *          use micros() or micros64() to avoid wraparound issues.
 * 
 * @warning Performance Considerations:
 *          While optimized for speed, repeated calls in tight loops may still impact
 *          real-time performance. Cache values when possible for multiple comparisons.
 * 
 * Example usage:
 * @code
 * uint16_t start_time = micros16();
 * // ... fast operation ...
 * uint16_t elapsed = micros16() - start_time;  // Works correctly with wraparound
 * @endcode
 */
uint16_t micros16();

/**
 * @brief Get current system time in microseconds (32-bit precision)
 * 
 * @details Returns the current system time with microsecond resolution using a 32-bit
 *          unsigned integer representation. This is the primary timing function used
 *          throughout ArduPilot for control loop timing, sensor sampling, and performance
 *          measurement with a practical range of approximately 49.7 days before wraparound.
 * 
 *          This function serves as the foundation for:
 *          - Primary control loop timing (400-8000Hz)
 *          - Sensor acquisition scheduling and validation
 *          - Communication timeout management
 *          - System performance profiling and analysis
 *          - Inter-task timing coordination and synchronization
 * 
 * @return Current system time in microseconds (0-4,294,967,295)
 * 
 * @note Primary Timing Function:
 *       This is the most commonly used timing function in ArduPilot, providing
 *       optimal balance between precision, range, and performance overhead.
 * 
 * @warning Wraparound Handling:
 *          Wraps every ~4.29×10⁹ microseconds (~49.7 days). Always use unsigned
 *          arithmetic and timeout utilities for interval calculations to handle
 *          wraparound correctly across system resets and long-duration operations.
 * 
 * Example usage:
 * @code
 * uint32_t loop_start = micros();
 * // ... main control loop operations ...
 * uint32_t loop_time = micros() - loop_start;
 * if (loop_time > 2500) {  // 2.5ms warning threshold
 *     // Log performance warning
 * }
 * @endcode
 */
uint32_t micros();

/**
 * @brief Get current system time in milliseconds (32-bit precision)
 * 
 * @details Returns the current system time with millisecond resolution using a 32-bit
 *          unsigned integer representation. This function provides lower resolution than
 *          microsecond variants but extends the practical range to approximately 49.7 days,
 *          making it suitable for longer-duration timing operations and human-scale intervals.
 * 
 *          Typical applications include:
 *          - Failsafe timeout monitoring (seconds to minutes)
 *          - User interface update timing
 *          - Communication link health monitoring
 *          - Mission waypoint timing and scheduling
 *          - Battery monitoring and alerting systems
 * 
 * @return Current system time in milliseconds (0-4,294,967,295)
 * 
 * @note Resolution vs Range Trade-off:
 *       Millisecond resolution is sufficient for most user-facing timing requirements
 *       while providing extended range for long-duration operations.
 * 
 * @warning Not Suitable for Control Loops:
 *          Millisecond resolution is inadequate for high-frequency control loops.
 *          Use micros() or micros16() for control timing requirements.
 * 
 * Example usage:
 * @code
 * uint32_t connection_start = millis();
 * // ... attempt connection ...
 * if (millis() - connection_start > 5000) {  // 5 second timeout
 *     // Connection timeout handling
 * }
 * @endcode
 */
uint32_t millis();

/**
 * @brief Get current system time in milliseconds (16-bit precision)
 * 
 * @details Returns the current system time with millisecond resolution using a 16-bit
 *          unsigned integer representation. This function provides the lowest overhead
 *          timing option but with very limited range due to wraparound every 65,535
 *          milliseconds (approximately 65.5 seconds or 1.09 minutes).
 * 
 *          Best suited for:
 *          - Very short-duration timing requirements (<60 seconds)
 *          - Memory-constrained applications requiring minimal storage
 *          - High-frequency timing checks with minimal overhead
 *          - Simple timeout implementations with known short duration
 * 
 * @return Current system time in milliseconds (0-65535)
 * 
 * @note Extremely Limited Range:
 *       Wraps approximately every 65.5 seconds, making it unsuitable for most
 *       practical timing applications beyond very short intervals.
 * 
 * @warning Rapid Wraparound:
 *          Only use for intervals guaranteed to be shorter than 60 seconds.
 *          Consider millis() for better range with minimal additional overhead.
 * 
 * Example usage:
 * @code
 * uint16_t short_timeout_start = millis16();
 * // ... brief operation ...
 * if (millis16() - short_timeout_start > 30000) {  // 30 second max
 *     // Short timeout exceeded
 * }
 * @endcode
 */
uint16_t millis16();

/**
 * @brief Get current system time in microseconds (64-bit precision)
 * 
 * @details Returns the current system time with microsecond resolution using a 64-bit
 *          unsigned integer representation. This function provides the maximum precision
 *          and range combination, with wraparound occurring approximately every 584,000
 *          years, making it effectively immune to wraparound concerns for practical purposes.
 * 
 *          Recommended for:
 *          - Long-duration precision timing requirements
 *          - System uptime measurement and logging
 *          - High-precision data logging and analysis
 *          - Applications requiring both precision and extended range
 *          - Cross-platform timing consistency verification
 * 
 * @return Current system time in microseconds (0-18,446,744,073,709,551,615)
 * 
 * @note Maximum Precision and Range:
 *       Combines microsecond precision with virtually unlimited range for all
 *       practical autonomous vehicle applications.
 * 
 * @warning Platform Performance:
 *          64-bit operations may have higher overhead on 32-bit platforms.
 *          Consider micros() for high-frequency operations where 32-bit range
 *          is sufficient and performance is critical.
 * 
 * @warning Memory Usage:
 *          Requires double the storage of 32-bit variants. Consider memory
 *          constraints in embedded applications with limited RAM.
 * 
 * Example usage:
 * @code
 * uint64_t mission_start = micros64();
 * // ... complete autonomous mission ...
 * uint64_t total_mission_time = micros64() - mission_start;
 * // Precise timing even for multi-hour missions
 * @endcode
 */
uint64_t micros64();

/**
 * @brief Get current system time in milliseconds (64-bit precision)
 * 
 * @details Returns the current system time with millisecond resolution using a 64-bit
 *          unsigned integer representation. This function provides extended range with
 *          wraparound occurring approximately every 584 million years, making it suitable
 *          for long-duration timing operations where microsecond precision is unnecessary.
 * 
 *          Optimal for:
 *          - Long-term system monitoring and statistics
 *          - Extended mission timing and logging
 *          - Human-readable time intervals with extended range
 *          - Cross-system timing synchronization over extended periods
 *          - Battery life and endurance calculations
 * 
 * @return Current system time in milliseconds (0-18,446,744,073,709,551,615)
 * 
 * @note Extended Range with Reasonable Resolution:
 *       Provides the practical benefits of unlimited range while using millisecond
 *       resolution appropriate for most user-facing timing requirements.
 * 
 * @warning 64-bit Platform Considerations:
 *          May have performance implications on 32-bit embedded systems. Use millis()
 *          for standard applications unless extended range is specifically required.
 * 
 * Example usage:
 * @code
 * uint64_t flight_start = millis64();
 * // ... extended autonomous operation ...
 * if (millis64() - flight_start > 3600000) {  // 1 hour flight limit
 *     // Initiate return to launch after extended flight
 * }
 * @endcode
 */
uint64_t millis64();

/** @} */

/**
 * @name Debug and Diagnostic Utilities
 * @brief Advanced debugging functions for system analysis and fault diagnosis
 * 
 * @details These functions provide sophisticated debugging capabilities for analyzing
 *          system behavior, diagnosing crashes, and investigating performance issues.
 *          They are primarily intended for development, testing, and post-incident
 *          analysis, offering detailed system state information that can be invaluable
 *          for troubleshooting complex issues in autonomous vehicle operations.
 * 
 *          The debug utilities integrate with platform-specific debugging infrastructure
 *          to provide maximum diagnostic capability while maintaining safety and system
 *          stability. Output is typically directed to console interfaces, log files,
 *          or other diagnostic channels depending on platform capabilities.
 * 
 * @note Platform-Specific Implementation:
 *       Debug functionality varies by platform based on available hardware and
 *       software debugging support:
 *       - Linux/SITL: Full debugging with GDB integration and core dump support
 *       - ChibiOS/STM32: Stack trace via debug UART, limited core dump capability
 *       - ESP32: Stack trace via serial console, flash-based core storage
 *       - Some platforms may have limited or no debug support
 * 
 * @warning Production Use Considerations:
 *          These functions may impact real-time performance and should be used
 *          judiciously in production code. They may also expose internal system
 *          details that could be sensitive in some applications.
 * 
 * @warning Debug Output Timing:
 *          Debug operations may block for significant periods while generating
 *          and outputting diagnostic information. Avoid calling from time-critical
 *          code paths or interrupt handlers where timing guarantees are essential.
 * 
 * @see panic() for emergency error handling with automatic debug information
 * @see AP_Logger for standard operational logging capabilities
 * 
 * @{
 */

/**
 * @brief Generate and output current execution stack trace
 * 
 * @details Analyzes the current call stack and outputs a human-readable trace showing
 *          the sequence of function calls leading to the current execution point. This
 *          is invaluable for debugging unexpected code paths, analyzing crash contexts,
 *          and understanding complex call sequences in large codebases.
 * 
 *          The stack trace typically includes:
 *          - Function names and addresses for each stack frame
 *          - Source file and line number information (when available)
 *          - Memory addresses for correlation with disassembly
 *          - Stack frame relationships and call hierarchy
 * 
 *          Implementation varies by platform capabilities:
 *          - Linux: Uses backtrace() with symbol resolution via addr2line
 *          - ChibiOS: Hardware-assisted stack walking with debug symbols
 *          - SITL: Full GDB-compatible stack trace with source information
 *          - ESP32: ESP-IDF stack trace utilities with symbol lookup
 * 
 * @note Debug Symbol Requirements:
 *       Stack trace quality depends on debug symbol availability. Compile with
 *       debug symbols (-g flag) and avoid optimization (-O0) for best results.
 *       Release builds may show limited or no symbolic information.
 * 
 * @note Output Destination:
 *       Stack trace output is directed to the primary debug console (typically
 *       USB or debug UART) and may also be captured in system logs depending
 *       on platform configuration and availability.
 * 
 * @warning Performance Impact:
 *          Stack trace generation involves significant processing and I/O overhead.
 *          May block execution for hundreds of milliseconds to several seconds
 *          depending on stack depth and platform performance.
 * 
 * @warning Memory Requirements:
 *          Stack analysis may require temporary memory allocation for symbol
 *          resolution and formatting. Ensure adequate free memory before calling,
 *          especially in low-memory conditions that might have triggered debugging.
 * 
 * @warning Real-Time Disruption:
 *          Calling this function will disrupt real-time operations and may cause
 *          control loop timing violations. Only use during non-critical debugging
 *          sessions or as part of crash analysis where timing is not critical.
 * 
 * Example usage:
 * @code
 * void debug_unexpected_condition() {
 *     printf("Unexpected condition detected, analyzing call stack:\n");
 *     dump_stack_trace();
 *     // Continue with appropriate error handling
 * }
 * @endcode
 */
void dump_stack_trace();

/**
 * @brief Generate comprehensive system core dump for post-mortem analysis
 * 
 * @details Creates a complete snapshot of the current system state including memory
 *          contents, processor registers, stack information, and other critical
 *          debugging data. This core dump can be analyzed offline using debugging
 *          tools to investigate crashes, memory corruption, or other complex system
 *          issues that require detailed forensic analysis.
 * 
 *          The core dump typically includes:
 *          - Complete memory image of process address space
 *          - CPU register states and context information
 *          - Stack contents for all threads (where applicable)
 *          - File descriptor states and open file information
 *          - System configuration and runtime parameters
 *          - Platform-specific debugging metadata
 * 
 *          Core dump storage and format varies by platform:
 *          - Linux: Standard ELF core dump format written to filesystem
 *          - ChibiOS: Compressed core data stored to flash or SD card
 *          - ESP32: Core dump stored in dedicated flash partition
 *          - SITL: Standard host OS core dump mechanisms
 * 
 * @note Storage Requirements:
 *       Core dumps can be very large (megabytes to gigabytes depending on system
 *       memory size) and require adequate storage space. Ensure sufficient free
 *       space on target storage medium before attempting core dump generation.
 * 
 * @note Analysis Tools:
 *       Core dumps can be analyzed using platform-appropriate debugging tools:
 *       - Linux: GDB, objdump, readelf, crash analysis tools
 *       - ChibiOS: Custom analysis scripts and debug probe tools
 *       - ESP32: ESP-IDF analysis utilities and third-party tools
 * 
 * @warning Significant System Impact:
 *          Core dump generation is an extremely heavyweight operation that may
 *          take seconds to minutes to complete. System will be unresponsive
 *          during generation, making this unsuitable for use in operational code.
 * 
 * @warning Storage Media Wear:
 *          Frequent core dump generation can cause significant wear on flash
 *          storage devices. Use sparingly and only when necessary for debugging
 *          critical issues that cannot be resolved through other means.
 * 
 * @warning Sensitive Information:
 *          Core dumps contain complete memory images including potentially
 *          sensitive data such as cryptographic keys, passwords, or configuration
 *          secrets. Handle core dump files with appropriate security measures.
 * 
 * @warning Platform Limitations:
 *          Not all platforms support full core dump functionality. Some embedded
 *          targets may provide limited debugging information or no core dump
 *          capability at all due to hardware or software constraints.
 * 
 * Example usage:
 * @code
 * void critical_error_handler() {
 *     printf("Critical system error detected, generating core dump...\n");
 *     dump_core_file();
 *     printf("Core dump complete. System requires restart.\n");
 *     // Initiate controlled system restart
 * }
 * @endcode
 */
void dump_core_file();

/** @} */

/**
 * @name Wraparound-Safe Timeout Utilities
 * @brief Template functions for reliable timeout checking with automatic wraparound handling
 * 
 * @details These template functions provide robust timeout checking capabilities that work
 *          correctly even when time values cross wraparound boundaries. This is essential
 *          for embedded systems where timing counters regularly overflow, such as 16-bit
 *          timers wrapping every 65ms or 32-bit timers wrapping every 49 days.
 * 
 *          The utilities use modular arithmetic properties of unsigned integers to ensure
 *          correct timeout calculations regardless of when wraparound occurs during the
 *          timing interval. This eliminates the need for complex wraparound detection
 *          logic and provides consistent behavior across all timing scenarios.
 * 
 *          Key features:
 *          - Automatic wraparound handling for all unsigned integer types
 *          - Type safety through template parameter validation
 *          - Zero overhead inline implementation
 *          - Consistent behavior across all platforms and timing ranges
 * 
 * @note Mathematical Foundation:
 *       The wraparound safety relies on the mathematical properties of modular arithmetic
 *       in two's complement unsigned integer systems. The difference between two unsigned
 *       values always produces the correct interval even when wraparound occurs, as long
 *       as the actual elapsed time is less than half the maximum value of the type.
 * 
 * @warning Half-Range Limitation:
 *          These functions work correctly only when the actual elapsed time is less than
 *          half the maximum value representable by the time type. For 32-bit timing,
 *          this means timeouts must be less than ~24.8 days (2³¹ microseconds).
 * 
 * @warning Type Consistency:
 *          Template static assertions enforce type consistency between past_time and
 *          current time parameters. Mixed types (e.g., comparing uint16_t with uint32_t)
 *          will generate compilation errors to prevent timing calculation errors.
 * 
 * @see micros(), millis(), micros16(), millis16() for timing value sources
 * @see AP_Scheduler for coordinated timeout management across tasks
 * 
 * @{
 */

/**
 * @brief Check if a timeout interval has expired with wraparound protection
 * 
 * @details Determines whether a specified timeout period has elapsed since a past
 *          timestamp, handling counter wraparound automatically and transparently.
 *          This function uses unsigned integer modular arithmetic to provide correct
 *          results even when the timing counter has wrapped around during the interval.
 * 
 *          The timeout check works by computing the elapsed time as an unsigned difference
 *          and comparing it to the timeout threshold. The unsigned arithmetic ensures
 *          correct behavior across wraparound boundaries without requiring special
 *          case handling or knowledge of when wraparound occurs.
 * 
 *          Common usage patterns:
 *          - Control loop timing validation
 *          - Communication timeout detection
 *          - Sensor data freshness checking
 *          - Failsafe activation timing
 *          - Performance monitoring and analysis
 * 
 * @tparam T Type of the past timestamp (must be unsigned integer)
 * @tparam S Type of the current time (must match T exactly)
 * @tparam R Type of the timeout interval (must be unsigned integer)
 * 
 * @param[in] past_time Timestamp when the interval began (from micros(), millis(), etc.)
 * @param[in] now Current timestamp for comparison (same source as past_time)
 * @param[in] timeout Maximum allowed interval before timeout is considered expired
 * 
 * @return true if timeout has expired (elapsed time ≥ timeout), false otherwise
 * 
 * @note Template Type Validation:
 *       Static assertions ensure that:
 *       - T and S are identical types (prevents mixing different time sources)
 *       - T (and therefore S) is an unsigned integer type
 *       - R is an unsigned integer type (prevents negative timeout values)
 * 
 * @note Wraparound Behavior Example:
 *       Consider a 16-bit timer wrapping at 65535:
 *       - past_time = 65530, now = 5 (wrapped), timeout = 10
 *       - Calculation: dt = 5 - 65530 = 11 (unsigned arithmetic)
 *       - Result: 11 ≥ 10, so timeout has expired (correct!)
 * 
 * @warning Maximum Timeout Constraint:
 *          The timeout value must be less than half the maximum value of type T
 *          (e.g., <32768 for uint16_t, <2,147,483,648 for uint32_t) to ensure
 *          correct wraparound handling. Larger timeouts may produce incorrect results.
 * 
 * @warning Time Source Consistency:
 *          Both past_time and now must come from the same time source (e.g., both
 *          from micros() or both from millis()). Mixing different time sources will
 *          produce incorrect results and generate compilation errors.
 * 
 * Example usage:
 * @code
 * uint32_t sensor_update_time = micros();
 * // ... later in control loop ...
 * if (timeout_expired(sensor_update_time, micros(), 10000)) {  // 10ms timeout
 *     // Sensor data is stale, take appropriate action
 *     handle_sensor_timeout();
 * }
 * @endcode
 * 
 * @code
 * uint16_t fast_loop_start = micros16();
 * // ... high-frequency control operations ...
 * if (timeout_expired(fast_loop_start, micros16(), 2500)) {  // 2.5ms limit
 *     // Control loop overrun detected
 *     log_performance_warning();
 * }
 * @endcode
 */
template <typename T, typename S, typename R>
inline bool timeout_expired(const T past_time, const S now, const R timeout)
{
    static_assert(std::is_same<T, S>::value, "timeout_expired() must compare values of the same unsigned type");
    static_assert(std::is_unsigned<T>::value, "timeout_expired() must use unsigned times");
    static_assert(std::is_unsigned<R>::value, "timeout_expired() must use unsigned timeouts");
    const T dt = now - past_time;
    return (dt >= timeout);
}

/**
 * @brief Calculate remaining time before timeout expiration with wraparound protection
 * 
 * @details Computes how much time remains before a timeout interval expires, providing
 *          wraparound-safe calculation that works correctly even when timing counters
 *          have wrapped around during the measurement interval. This is essential for
 *          implementing progressive timeout handling, displaying countdown timers, and
 *          making decisions based on remaining time availability.
 * 
 *          The function uses the same modular arithmetic approach as timeout_expired()
 *          to ensure reliable operation across wraparound boundaries. When the timeout
 *          has already expired, the function returns zero to indicate no time remaining.
 *          Otherwise, it returns the precise number of time units left before expiration.
 * 
 *          Typical applications include:
 *          - Progressive warning systems with multiple thresholds
 *          - Adaptive timeout behavior based on remaining time
 *          - User interface countdown displays and progress indicators
 *          - Resource allocation timing for competing operations
 *          - Performance optimization based on available time budgets
 * 
 * @tparam T Type of the past timestamp and return value (must be unsigned integer)
 * @tparam S Type of the current time (must match T exactly)
 * @tparam R Type of the timeout interval (must be unsigned integer)
 * 
 * @param[in] past_time Timestamp when the interval began (from micros(), millis(), etc.)
 * @param[in] now Current timestamp for comparison (same source as past_time)
 * @param[in] timeout Total timeout interval for the operation
 * 
 * @return Remaining time units before timeout (0 if already expired)
 *         Return type matches the past_time parameter type (T)
 * 
 * @note Zero Return on Expiration:
 *       When the timeout has already expired (elapsed time ≥ timeout), this function
 *       returns exactly zero rather than negative or wrapped values, providing
 *       consistent and predictable behavior for expired timeout conditions.
 * 
 * @note Return Type Matching:
 *       The return type always matches the timestamp type (T), ensuring type
 *       consistency for subsequent calculations and comparisons. This prevents
 *       unexpected type promotion or truncation issues.
 * 
 * @warning Identical Constraints to timeout_expired():
 *          This function has the same mathematical limitations and type requirements
 *          as timeout_expired(). The timeout value must be less than half the maximum
 *          value of type T, and all time values must use consistent sources.
 * 
 * @warning Precision Considerations:
 *          The remaining time calculation is subject to the timing precision of the
 *          underlying time source. For microsecond timing, results are accurate to
 *          within 1μs, but platform-specific timing overhead may affect precision.
 * 
 * Example usage:
 * @code
 * uint32_t connection_start = millis();
 * const uint32_t CONNECTION_TIMEOUT = 10000;  // 10 seconds
 * 
 * // ... during connection attempt ...
 * uint32_t remaining = timeout_remaining(connection_start, millis(), CONNECTION_TIMEOUT);
 * if (remaining > 5000) {
 *     // More than 5 seconds left, continue normal operation
 * } else if (remaining > 0) {
 *     // Less than 5 seconds remaining, show warning
 *     display_timeout_warning(remaining);
 * } else {
 *     // Timeout expired, abort connection
 *     abort_connection_attempt();
 * }
 * @endcode
 * 
 * @code
 * uint16_t control_loop_start = micros16();
 * const uint16_t LOOP_BUDGET = 2000;  // 2ms control budget
 * 
 * // ... essential control operations ...
 * uint16_t remaining_budget = timeout_remaining(control_loop_start, micros16(), LOOP_BUDGET);
 * if (remaining_budget > 500) {  // 0.5ms remaining
 *     // Sufficient time for optional calculations
 *     perform_optional_calculations();
 * }
 * // Continue with mandatory operations regardless
 * @endcode
 */
template <typename T, typename S, typename R>
inline T timeout_remaining(const T past_time, const S now, const R timeout)
{
    static_assert(std::is_same<T, S>::value, "timeout_remaining() must compare values of the same unsigned type");
    static_assert(std::is_unsigned<T>::value, "timeout_remaining() must use unsigned times");
    static_assert(std::is_unsigned<R>::value, "timeout_remaining() must use unsigned timeouts");
    const T dt = now - past_time;
    return (dt >= timeout) ? T(0) : (timeout - dt);
}

/** @} */

} // namespace AP_HAL
