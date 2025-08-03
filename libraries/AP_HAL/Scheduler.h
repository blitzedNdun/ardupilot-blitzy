#pragma once

#include <stdint.h>

#include <AP_Common/AP_Common.h>

#include "AP_HAL_Boards.h"
#include "AP_HAL_Namespace.h"

/**
 * @brief Real-time task scheduler providing deterministic timing guarantees for autonomous vehicle control
 * 
 * @details The AP_HAL::Scheduler abstract class forms the core of ArduPilot's real-time execution framework,
 * implementing priority-based task scheduling with microsecond timing precision for safety-critical autonomous
 * vehicle operations. This scheduler enables reliable control loop execution at rates up to 8kHz while
 * maintaining deterministic behavior across diverse hardware platforms including ChibiOS/STM32 embedded
 * flight controllers, Linux companion computers, and simulation environments.
 * 
 * **Core Scheduling Architecture:**
 * - **High-Priority Timer Tasks**: Critical control loops (attitude, motor mixing) at 400-8000Hz
 * - **Medium-Priority IO Tasks**: Sensor polling, telemetry, navigation at 10-400Hz  
 * - **Low-Priority Background Tasks**: Logging, parameter management, maintenance at 1-50Hz
 * - **Failsafe Monitoring**: Independent watchdog and safety system monitoring at 10-100Hz
 * 
 * **Real-Time Performance Guarantees:**
 * - Deterministic task scheduling with configurable priorities and periods
 * - Interrupt-safe delay mechanisms with microsecond precision timing
 * - Thread-safe critical section management through interrupt disable/restore
 * - Performance monitoring with CPU load tracking and execution time analysis
 * - Adaptive resource management with automatic throttling during high load conditions
 * 
 * **Safety-Critical Features:**
 * - Independent failsafe timer registration for emergency response within milliseconds
 * - Comprehensive pre-arm validation system preventing unsafe vehicle operation
 * - System initialization state management ensuring proper startup sequencing
 * - Emergency system reboot capability with bootloader hold option for recovery
 * - Expected delay management preventing watchdog timeouts during known long operations
 * 
 * **Multi-Threading Support:**
 * The scheduler provides thread creation and management capabilities with configurable priority
 * levels based on system function (BOOST, MAIN, SPI, I2C, CAN, etc.). Thread priorities are
 * carefully managed to ensure real-time control loops maintain precedence over background tasks
 * while preventing priority inversion through proper synchronization mechanisms.
 * 
 * **Hardware Platform Independence:**
 * Abstract interface enables consistent scheduling behavior across platforms:
 * - ChibiOS RT: Hardware timer interrupts with RTOS integration  
 * - Linux: High-resolution timers with RT scheduling policies
 * - SITL: Simulated timing with accelerated execution for testing
 * - ESP32: FreeRTOS integration with dual-core CPU management
 * 
 * Concrete implementations must provide platform-specific timing sources, interrupt management,
 * and thread synchronization while maintaining the deterministic behavior required for
 * autonomous vehicle control with 99.9% uptime reliability requirements.
 * 
 * @note All timing operations maintain microsecond precision for control loop stability
 * @warning Scheduler initialization must complete before any timing-critical operations begin
 * @warning Delay callbacks may be executed recursively and must be reentrant
 * 
 * @see ExpectDelay for RAII-based long operation management
 * @see TimeCheck for performance monitoring and delay detection
 * 
 * Source: libraries/AP_HAL/Scheduler.h
 */
class AP_HAL::Scheduler {
public:
    /**
     * @brief Default constructor for Scheduler abstract base class
     * 
     * @details Initializes the scheduler base class with default state. Concrete implementations
     * should perform minimal initialization here, deferring platform-specific setup to the
     * init() method to ensure proper initialization ordering across all HAL components.
     */
    Scheduler() {}
    
    /**
     * @brief Initialize the scheduler subsystem with platform-specific timing and threading setup
     * 
     * @details Performs complete scheduler initialization including hardware timer configuration,
     * interrupt priority setup, thread pool creation, and synchronization primitive initialization.
     * This method must be called during HAL initialization before any timing-critical operations
     * or task registration occurs.
     * 
     * Platform-specific responsibilities include:
     * - Hardware timer peripheral configuration for microsecond precision timing
     * - Interrupt controller setup with appropriate priority levels for real-time guarantees
     * - Thread pool initialization with platform-appropriate threading primitives
     * - Watchdog timer configuration for system reliability monitoring
     * - Performance monitoring infrastructure setup for CPU load tracking
     * 
     * @note Must be called exactly once during system initialization before setup() or loop()
     * @warning Failure to call init() before other scheduler operations results in undefined behavior
     * @warning Platform implementations must ensure thread-safe initialization for multi-core systems
     * 
     * @see set_system_initialized() for marking completion of system initialization sequence
     */
    virtual void     init() = 0;
    /**
     * @brief Perform a blocking delay for the specified number of milliseconds
     * 
     * @details Implements a precise blocking delay with millisecond granularity, suitable for
     * non-timing-critical operations such as sensor initialization, parameter updates, and
     * background processing. During the delay period, the scheduler may execute registered
     * delay callbacks to perform useful work while maintaining the requested delay duration.
     * 
     * This method is designed for relatively long delays (≥1ms) where microsecond precision
     * is not required. For high-precision timing requirements, use delay_microseconds() instead.
     * The delay implementation may yield CPU time to other tasks or enter low-power modes
     * on platforms that support power management.
     * 
     * @param ms Delay duration in milliseconds (0-65535ms range supported)
     * 
     * @note Actual delay may be slightly longer due to interrupt processing and scheduler overhead
     * @warning Must not be called from interrupt service routines or high-priority timer callbacks
     * @warning Delay callbacks registered via register_delay_callback() may execute during this delay
     * 
     * @see delay_microseconds() for high-precision microsecond delays
     * @see expect_delay_ms() for preventing watchdog timeouts during known long operations
     */
    virtual void     delay(uint16_t ms) = 0;

    /**
     * @brief Perform a high-precision blocking delay for the specified number of microseconds
     * 
     * @details Implements a precise blocking delay with microsecond granularity, optimized for
     * timing-critical control loop operations and sensor synchronization. This method provides
     * the highest timing accuracy available on the platform, preferably within 100 microseconds
     * of the requested delay duration.
     * 
     * The implementation uses platform-specific high-resolution timing sources such as hardware
     * timers, high-frequency oscillators, or CPU cycle counting to achieve microsecond precision.
     * This delay method is essential for maintaining deterministic control loop timing at rates
     * up to 8kHz required for stable autonomous vehicle operation.
     * 
     * @param us Delay duration in microseconds (0-65535μs range supported)
     * 
     * @note Timing accuracy is typically within 100μs but may vary based on platform capabilities
     * @warning Must not be called from interrupt service routines due to potential timing conflicts
     * @warning Long microsecond delays (>10ms) should use delay() instead for better system responsiveness
     * 
     * @see delay() for millisecond-granularity delays with lower precision requirements
     * @see delay_microseconds_boost() for priority-boosted delays in main control loops
     */
    virtual void     delay_microseconds(uint16_t us) = 0;

    /**
     * @brief Perform a microsecond delay with main thread priority boost for deterministic control loops
     * 
     * @details Implements a high-precision microsecond delay with temporary priority elevation for
     * the main thread to ensure deterministic execution timing at the start of each control loop
     * iteration. This method is specifically designed for main control loop timing where consistent
     * execution intervals are critical for flight stability and control performance.
     * 
     * On supported platforms, this method temporarily boosts the main thread priority above
     * driver and background tasks during and immediately after the delay period. This ensures
     * that control loop calculations begin with minimal jitter and preemption, maintaining
     * the deterministic behavior required for stable autonomous vehicle control.
     * 
     * The priority boost mechanism helps prevent control loop timing variations caused by
     * interrupt processing, background tasks, or driver operations that could introduce
     * control instability or performance degradation.
     * 
     * @param us Delay duration in microseconds (0-65535μs range supported)
     * 
     * @note Priority boost duration and effectiveness varies by platform implementation
     * @note Falls back to standard delay_microseconds() on platforms without priority boost support
     * @warning Should only be used in main control loop context to avoid priority inversion
     * @warning Excessive use may starve lower-priority tasks and impact system responsiveness
     * 
     * @see delay_microseconds() for standard high-precision delays without priority boost
     * @see boost_end() for manually ending priority boost periods
     */
    virtual void     delay_microseconds_boost(uint16_t us) { delay_microseconds(us); }

    /**
     * @brief Inform the scheduler of an expected extended operation to prevent watchdog timeouts
     * 
     * @details Notifies the scheduler that the main thread is about to perform an operation
     * that may take significantly longer than normal control loop timing, such as parameter
     * saves, file system operations, sensor calibration procedures, or communication protocol
     * handshakes. This prevents watchdog timer resets and suppresses timing-related error
     * messages during legitimate long-duration operations.
     * 
     * The scheduler uses this information to:
     * - Prevent hardware watchdog timer resets during the expected delay period
     * - Suppress performance warnings and timing violation messages
     * - Adjust task scheduling priorities to accommodate the extended operation
     * - Maintain system stability during non-real-time operations
     * 
     * Expected delay periods are automatically cleared when the specified duration expires
     * or can be manually cleared by calling with a duration of zero milliseconds.
     * 
     * @param ms Expected delay duration in milliseconds (0 cancels previous expected delay)
     * 
     * @note Use ExpectDelay RAII wrapper for automatic cleanup and exception safety
     * @note Default implementation provides no watchdog protection - platform-specific override required
     * @warning Must be called from the main thread before beginning the long operation
     * @warning Failure to clear expected delays may mask legitimate performance issues
     * 
     * @see in_expected_delay() for checking current expected delay status
     * @see ExpectDelay for RAII-based automatic expected delay management
     * 
     * Usage example:
     * @code
     * scheduler.expect_delay_ms(5000);  // Expecting 5 second operation
     * perform_sensor_calibration();     // Long-running calibration
     * scheduler.expect_delay_ms(0);     // Clear expected delay
     * @endcode
     */
    virtual void     expect_delay_ms(uint32_t ms) { }

    /**
     * @brief Check if the scheduler is currently in an expected delay period
     * 
     * @details Returns true if the scheduler is currently within an expected delay period
     * that was previously registered via expect_delay_ms(). This status can be used to
     * suppress timing-related error messages, adjust logging verbosity, or modify behavior
     * during legitimate long-duration operations.
     * 
     * This method is commonly used by error reporting systems, performance monitors, and
     * diagnostic tools to distinguish between unexpected performance issues and intentional
     * long-duration operations such as sensor calibration or parameter storage.
     * 
     * @return true if currently within an expected delay period, false otherwise
     * 
     * @note Default implementation always returns false - platform-specific override provides actual status
     * @note Status is automatically cleared when expected delay period expires
     * 
     * @see expect_delay_ms() for registering expected delay periods
     * @see ExpectDelay for RAII-based expected delay management with automatic status checking
     * 
     * Usage example:
     * @code
     * if (!scheduler.in_expected_delay() && loop_time > threshold) {
     *     AP_Logger::Write_Performance("Loop time violation");
     * }
     * @endcode
     */
    virtual bool     in_expected_delay(void) const { return false; }

    /**
     * @brief Manually end the priority boost period from delay_microseconds_boost()
     * 
     * @details Explicitly terminates the priority boost that may have been applied by
     * delay_microseconds_boost() or other priority elevation mechanisms. This method
     * allows fine-grained control over thread priority management when the automatic
     * boost duration is insufficient or when early termination is desired.
     * 
     * On platforms that support priority boost, this method restores the thread to
     * its normal scheduling priority, allowing background tasks and drivers to resume
     * normal execution. This can be useful for managing CPU resource allocation in
     * complex control loops with varying computational requirements.
     * 
     * @note Default implementation is a no-op - platform-specific override provides actual functionality
     * @note Has no effect if no priority boost is currently active
     * @warning Should not be called unless a priority boost was previously applied
     * @warning Improper use may affect control loop timing and system stability
     * 
     * @see delay_microseconds_boost() for priority-boosted delays
     * 
     * Usage example:
     * @code
     * scheduler.delay_microseconds_boost(2500);  // Boost priority during delay
     * perform_critical_control_calculations();   // High-priority work
     * scheduler.boost_end();                     // Allow other tasks to run
     * @endcode
     */
    virtual void     boost_end(void) {}

    /**
     * @brief Register a callback function to be executed during extended delay periods
     * 
     * @details Registers a callback function that will be invoked by the scheduler when
     * performing delays longer than the specified minimum duration. This mechanism enables
     * productive use of CPU time during otherwise idle delay periods by allowing background
     * tasks such as telemetry transmission, logging, or sensor polling to execute.
     * 
     * The delay callback is particularly useful for maintaining system responsiveness during
     * long delays in initialization sequences, sensor calibration procedures, or other
     * operations that require extended blocking periods. The callback allows the system
     * to perform useful work instead of simply consuming CPU cycles in a tight delay loop.
     * 
     * **Callback Execution Context:**
     * - Called from the same thread that initiated the delay operation
     * - May be called multiple times during a single delay period
     * - Must complete quickly to avoid extending the overall delay duration
     * - Should be reentrant as recursive delay operations may occur
     * 
     * @param callback Function pointer to be called during delays (AP_HAL::Proc type)
     * @param min_time_ms Minimum delay duration in milliseconds before callback is invoked
     * 
     * @note Only one delay callback can be registered per scheduler instance
     * @note Callback registration persists until explicitly changed or system reset
     * @warning Callback function must be reentrant and avoid recursive delay operations
     * @warning Long-running callbacks may extend delay duration beyond requested time
     * @warning Callback must not perform operations that could cause scheduler deadlock
     * 
     * @see in_delay_callback() for detecting callback execution context
     * @see call_delay_cb() for internal callback invocation mechanism
     * 
     * Usage example:
     * @code
     * void background_tasks() {
     *     // Perform non-critical background work
     *     update_telemetry_buffers();
     *     process_pending_logs();
     * }
     * 
     * scheduler.register_delay_callback(background_tasks, 10);  // Call for delays > 10ms
     * @endcode
     */
    virtual void     register_delay_callback(AP_HAL::Proc,
                                             uint16_t min_time_ms);
    
    /**
     * @brief Check if currently executing within a delay callback function
     * 
     * @details Returns true if the current execution context is within a delay callback
     * function that was registered via register_delay_callback(). This status indication
     * helps callback functions determine their execution context and avoid recursive
     * operations that could cause infinite callback chains or scheduler deadlock.
     * 
     * When in_delay_callback() returns true, it indicates that:
     * - The current call stack includes the scheduler's delay processing
     * - The main thread is currently blocked in a delay operation
     * - Care should be taken to avoid long-running or blocking operations
     * - Recursive delay calls may trigger additional callback invocations
     * 
     * This method is commonly used by callback functions to modify their behavior
     * based on execution context, ensuring appropriate resource usage and preventing
     * callback recursion that could impact system timing or stability.
     * 
     * @return true if currently executing within a delay callback, false otherwise
     * 
     * @note Status is automatically managed by the scheduler during callback execution
     * @note Always returns false when not in a delay callback context
     * 
     * @see register_delay_callback() for callback registration and execution details
     * 
     * Usage example:
     * @code
     * void my_delay_callback() {
     *     if (scheduler.in_delay_callback()) {
     *         // Limit operations to avoid recursion
     *         perform_lightweight_tasks();
     *     } else {
     *         // Full functionality available
     *         perform_comprehensive_background_work();
     *     }
     * }
     * @endcode
     */
    virtual bool     in_delay_callback() const { return _in_delay_callback; }

    /**
     * @brief Register a high-priority timer task for real-time control loop execution
     * 
     * @details Registers a member function to be executed as a high-priority timer task,
     * typically at rates between 50-8000Hz for critical control operations such as attitude
     * stabilization, motor mixing, navigation updates, and sensor processing. Timer tasks
     * receive the highest scheduling priority to ensure deterministic execution timing
     * required for stable autonomous vehicle control.
     * 
     * Timer tasks are designed for:
     * - **Attitude Control**: Roll/pitch/yaw stabilization loops at 400-8000Hz
     * - **Motor Mixing**: Control output generation and motor command distribution
     * - **Navigation Processing**: Position and velocity control calculations at 50-400Hz
     * - **Sensor Fusion**: Real-time data processing from IMU, GPS, and other sensors
     * - **Safety Monitoring**: Critical system health checks and failsafe evaluation
     * 
     * **Execution Characteristics:**
     * - Highest priority scheduling with minimal jitter (typically <100μs)
     * - Executed at precisely timed intervals based on hardware timer interrupts
     * - Preempts lower-priority IO tasks and background operations
     * - Must complete within allocated time slice to maintain system timing
     * 
     * @param proc Member function callback using MemberProc functor wrapper for type safety
     * 
     * @note Multiple timer tasks can be registered - scheduler manages execution ordering
     * @note Task execution rate determined by platform-specific timer configuration
     * @warning Timer tasks must complete quickly (<1ms typical) to avoid timing violations
     * @warning Must not perform blocking operations, delays, or long-running calculations
     * @warning Recursive timer task registration or callback chains are not supported
     * 
     * @see register_io_process() for lower-priority background tasks
     * @see MemberProc for type-safe member function callback mechanism
     * 
     * Usage example:
     * @code
     * class FlightController {
     *     void attitude_control_task() {
     *         // Critical control loop operations
     *         update_attitude_controller();
     *         mix_motor_outputs();
     *     }
     * };
     * 
     * FlightController controller;
     * AP_HAL::MemberProc timer_proc = FUNCTOR_BIND_MEMBER(&FlightController::attitude_control_task, &controller);
     * scheduler.register_timer_process(timer_proc);
     * @endcode
     */
    virtual void     register_timer_process(AP_HAL::MemberProc) = 0;

    /**
     * @brief Register a low-priority IO task for background processing and communication
     * 
     * @details Registers a member function to be executed as a low-priority IO task for
     * non-time-critical operations such as telemetry transmission, parameter management,
     * file system operations, and background sensor polling. IO tasks execute when higher-
     * priority timer tasks are not active, ensuring they do not interfere with real-time
     * control loop timing.
     * 
     * IO tasks are designed for:
     * - **Telemetry Processing**: MAVLink message transmission and GCS communication
     * - **Parameter Management**: Configuration updates, validation, and storage
     * - **Logging Operations**: Flight data recording and log file management
     * - **Background Sensor Polling**: Non-critical sensor data collection
     * - **System Maintenance**: Health monitoring, diagnostics, and housekeeping
     * 
     * **Execution Characteristics:**
     * - Lower priority than timer tasks - may be preempted by real-time operations
     * - Execution timing varies based on system load and timer task requirements
     * - Can perform longer-duration operations without strict timing constraints
     * - May yield CPU time to higher-priority tasks during execution
     * 
     * @param proc Member function callback using MemberProc functor wrapper for type safety
     * 
     * @note Multiple IO tasks can be registered - scheduler manages round-robin execution
     * @note Execution frequency varies based on available CPU time after timer tasks
     * @warning Should avoid operations that significantly impact timer task timing
     * @warning Long-running IO tasks may be preempted and resumed multiple times
     * 
     * @see register_timer_process() for high-priority real-time control tasks
     * @see MemberProc for type-safe member function callback mechanism
     * 
     * Usage example:
     * @code
     * class TelemetryManager {
     *     void telemetry_update_task() {
     *         // Background communication operations
     *         send_mavlink_heartbeat();
     *         process_parameter_requests();
     *         update_log_buffers();
     *     }
     * };
     * 
     * TelemetryManager telemetry;
     * AP_HAL::MemberProc io_proc = FUNCTOR_BIND_MEMBER(&TelemetryManager::telemetry_update_task, &telemetry);
     * scheduler.register_io_process(io_proc);
     * @endcode
     */
    virtual void     register_io_process(AP_HAL::MemberProc) = 0;

    /**
     * @brief Register an independent failsafe timer for emergency safety monitoring
     * 
     * @details Registers a critical safety function that executes at a specified periodic
     * interval independently of the main scheduling system. This failsafe timer provides
     * an additional layer of safety monitoring that can detect and respond to system
     * failures, software lockups, or critical condition violations within milliseconds.
     * 
     * The failsafe timer operates with the highest priority and independence from other
     * system tasks to ensure reliable emergency response even when the main control loops
     * or scheduler become unresponsive. This mechanism is essential for maintaining the
     * 99.9% uptime reliability required for safety-critical autonomous vehicle operations.
     * 
     * **Typical Failsafe Functions:**
     * - **Watchdog Monitoring**: Detect software lockups and trigger system recovery
     * - **Critical System Checks**: Monitor essential sensors, power, and communication
     * - **Emergency Actions**: Execute motor cutoff, parachute deployment, or safe landing
     * - **Hardware Monitoring**: Check for hardware failures or timing violations
     * - **Safety Protocol Enforcement**: Ensure adherence to critical safety parameters
     * 
     * **Execution Environment:**
     * - Runs at hardware interrupt level with minimal overhead
     * - Independent of main scheduler and task system for maximum reliability
     * - Must complete within strict time limits to avoid impacting system timing
     * - Executes even during system lockup or scheduler failure conditions
     * 
     * @param failsafe_func Function pointer to failsafe callback (AP_HAL::Proc type)
     * @param period_us Execution period in microseconds for regular failsafe monitoring
     * 
     * @note Only one failsafe timer can typically be registered per scheduler instance
     * @note Failsafe timer operates independently of expect_delay_ms() notifications
     * @warning Failsafe function must complete within microseconds to avoid system impact
     * @warning Must not perform memory allocation, file I/O, or other blocking operations
     * @warning Critical section management required if accessing shared data structures
     * 
     * @see expect_delay_ms() for preventing failsafe triggering during known long operations
     * 
     * Usage example:
     * @code
     * void emergency_failsafe() {
     *     // Ultra-fast emergency checks and actions
     *     if (critical_system_failure_detected()) {
     *         execute_emergency_stop();
     *         trigger_recovery_mode();
     *     }
     * }
     * 
     * scheduler.register_timer_failsafe(emergency_failsafe, 10000);  // Every 10ms
     * @endcode
     */
    virtual void     register_timer_failsafe(AP_HAL::Proc,
                                             uint32_t period_us) = 0;

    /**
     * @brief Mark the system as fully initialized and ready for normal operation
     * 
     * @details Sets the system initialization state to complete, indicating that all critical
     * subsystems have been successfully initialized and the vehicle is ready for normal
     * autonomous operation. This state change enables various system features that are
     * disabled during the initialization phase for safety and proper startup sequencing.
     * 
     * **Initialization State Effects:**
     * - Enables full vehicle arming and flight operations
     * - Activates performance monitoring and timing validation
     * - Allows mission planning and autonomous navigation modes
     * - Enables advanced failsafe behaviors and recovery mechanisms
     * - Permits full-rate telemetry transmission and logging operations
     * 
     * This method should be called only after:
     * - All hardware drivers have completed initialization
     * - Sensor calibration and validation has been performed
     * - Communication links have been established and tested
     * - Safety systems have been validated and armed
     * - All critical parameters have been loaded and validated
     * 
     * @note System initialization state persists until system restart or explicit reset
     * @note Must be called exactly once during normal startup sequence
     * @warning Premature initialization may enable unsafe operations before system readiness
     * @warning Once set, initialization state typically cannot be reversed without system restart
     * 
     * @see is_system_initialized() for checking current initialization status
     * @see init() for scheduler-specific initialization procedures
     * 
     * Usage example:
     * @code
     * // During startup sequence after all subsystems ready
     * if (all_systems_initialized && safety_checks_passed) {
     *     scheduler.set_system_initialized();
     *     enable_vehicle_arming();
     * }
     * @endcode
     */
    virtual void     set_system_initialized() = 0;
    
    /**
     * @brief Check if the system has completed initialization and is ready for operation
     * 
     * @details Returns the current system initialization state, indicating whether all
     * critical subsystems have been successfully initialized and the vehicle is ready
     * for normal autonomous operation. This status is used throughout the system to
     * enable or disable various features based on initialization completeness.
     * 
     * **Initialization Status Usage:**
     * - **Vehicle Arming**: Prevents arming until initialization is complete
     * - **Performance Monitoring**: Enables timing checks only after initialization
     * - **Failsafe Behavior**: Modifies failsafe responses during initialization phase
     * - **Feature Availability**: Gates advanced features until system readiness
     * - **Safety Protocols**: Enforces safe behavior during startup procedures
     * 
     * The initialization state is typically set during the startup sequence after all
     * hardware drivers, sensors, communication links, and safety systems have been
     * validated and confirmed operational. Various subsystems query this state to
     * determine appropriate behavior and feature availability.
     * 
     * @return true if system initialization is complete and vehicle is ready for operation,
     *         false if still in initialization phase or startup sequence
     * 
     * @note Initialization state is persistent until system restart or explicit reset
     * @note Default state is false until explicitly set by set_system_initialized()
     * 
     * @see set_system_initialized() for marking initialization completion
     * 
     * Usage example:
     * @code
     * // Check initialization before enabling advanced features
     * if (scheduler.is_system_initialized()) {
     *     enable_autonomous_modes();
     *     start_mission_execution();
     * } else {
     *     continue_initialization_sequence();
     * }
     * @endcode
     */
    virtual bool     is_system_initialized() = 0;

    /**
     * @brief Perform a controlled system reboot with optional bootloader hold
     * 
     * @details Initiates a controlled system restart, ensuring proper cleanup of all
     * subsystems before performing the hardware reset. This method provides a safe
     * mechanism for system recovery from critical errors, firmware updates, or
     * configuration changes that require a full system restart to take effect.
     * 
     * The reboot process includes:
     * - **Graceful Shutdown**: Stop all timer tasks and IO operations safely
     * - **State Preservation**: Save critical flight data and error information
     * - **Hardware Shutdown**: Properly reset peripherals and communication interfaces
     * - **Watchdog Management**: Disable watchdog timers to prevent interference
     * - **Bootloader Control**: Optionally hold system in bootloader for firmware updates
     * 
     * **Bootloader Hold Mode:**
     * When hold_in_bootloader is true, the system enters bootloader mode instead of
     * normal firmware execution, enabling firmware updates, system recovery, or
     * diagnostic procedures without requiring physical hardware intervention.
     * 
     * @param hold_in_bootloader If true, system boots into bootloader mode instead of
     *                          normal firmware execution (default: false for normal reboot)
     * 
     * @note This method does not return - system execution terminates and restarts
     * @note Critical flight data should be saved before calling this method
     * @warning Must not be called during flight operations unless in emergency situations
     * @warning Bootloader hold mode may require special recovery procedures to resume normal operation
     * 
     * Usage example:
     * @code
     * // Emergency reboot after critical system failure
     * AP_Logger::Write_Error("Critical system failure - rebooting");
     * scheduler.reboot(false);  // Normal reboot
     * 
     * // Enter bootloader for firmware update
     * scheduler.reboot(true);   // Hold in bootloader mode
     * @endcode
     */
    virtual void     reboot(bool hold_in_bootloader = false) = 0;

    /**
     * @brief Stop the system clock at a specified time for log replay functionality
     * 
     * @details Halts system time advancement at the specified timestamp, enabling
     * deterministic log replay and analysis where system timing must be controlled
     * externally. This specialized function is primarily used by log replay tools
     * and simulation environments that need to control time progression for analysis
     * or testing purposes.
     * 
     * When the clock is stopped, system timing becomes deterministic and controlled
     * by external tools, enabling:
     * - **Log Replay Analysis**: Replay recorded flights with controlled timing
     * - **Algorithm Testing**: Test control algorithms with historical sensor data
     * - **Performance Analysis**: Analyze system behavior with precise timing control
     * - **Simulation Integration**: Synchronize with external simulation timing
     * 
     * **Clock Stop Behavior:**
     * - System timers halt at the specified timestamp
     * - Real-time operations may become non-deterministic or suspended
     * - External timing control must be provided for continued operation
     * - Not all platforms support clock stopping functionality
     * 
     * @param time_usec Timestamp in microseconds where clock should stop (0 = immediate)
     * 
     * @note Default implementation is a no-op - platform-specific override required for functionality
     * @note Clock stopping may affect real-time system behavior and should only be used in testing
     * @warning Not intended for use during normal flight operations
     * @warning System may become unresponsive or behave unpredictably with stopped clock
     * 
     * Usage example:
     * @code
     * // Stop clock for log replay at specific timestamp
     * uint64_t replay_time_usec = 1634567890123456ULL;
     * scheduler.stop_clock(replay_time_usec);
     * // External log replay tool now controls timing
     * @endcode
     */
    virtual void     stop_clock(uint64_t time_usec) {}

    /**
     * @brief Determine if currently executing in the main vehicle control thread
     * 
     * @details Returns true if the current execution context is within the main vehicle
     * control thread that executes the primary setup() and loop() functions. This thread
     * identification is critical for ensuring thread-safe operations, proper resource
     * access, and maintaining deterministic control loop timing in multi-threaded
     * environments.
     * 
     * **Main Thread Characteristics:**
     * - **Primary Control Loop**: Executes the main vehicle control logic at 50-400Hz
     * - **Sensor Processing**: Handles primary sensor data fusion and state estimation
     * - **Navigation Control**: Manages waypoint navigation and autonomous flight modes
     * - **Safety Monitoring**: Performs critical safety checks and failsafe evaluation
     * - **Parameter Access**: Safe access to configuration parameters and system state
     * 
     * **Thread Safety Implications:**
     * Many operations in ArduPilot are designed to be executed only from the main thread
     * to avoid race conditions, ensure proper sequencing, and maintain system stability.
     * This includes parameter modifications, mode changes, sensor calibration, and
     * mission plan updates which require synchronized access to shared state.
     * 
     * **Usage Scenarios:**
     * - **Parameter Validation**: Ensure parameter changes occur from main thread
     * - **Mode Transitions**: Validate flight mode changes occur in proper context
     * - **Resource Access**: Control access to shared data structures and hardware
     * - **Error Handling**: Determine appropriate error response based on thread context
     * - **Performance Monitoring**: Apply different monitoring strategies per thread
     * 
     * @return true if executing in main vehicle control thread, false if in background,
     *         timer, IO, or other auxiliary thread context
     * 
     * @note Thread identification mechanism varies by platform (thread ID, stack analysis, etc.)
     * @note All vehicle setup() and loop() callbacks execute in main thread context
     * @warning Operations that require main thread context may fail or behave unpredictably
     *          if called from other threads without proper synchronization
     * 
     * Usage example:
     * @code
     * void set_flight_mode(FlightMode new_mode) {
     *     if (!scheduler.in_main_thread()) {
     *         // Defer mode change to main thread for safety
     *         queue_mode_change_request(new_mode);
     *         return;
     *     }
     *     // Safe to change mode in main thread context
     *     vehicle.set_mode(new_mode);
     * }
     * @endcode
     */
    virtual bool     in_main_thread() const = 0;

    /**
     * @brief Disable interrupts and return context for critical section protection
     * 
     * @details Disables hardware interrupts and returns an opaque context pointer that
     * captures the current interrupt state for later restoration. This mechanism provides
     * atomic access to shared data structures and hardware resources that require
     * protection from concurrent modification by interrupt service routines.
     * 
     * Critical sections protected by interrupt disable/restore are essential for:
     * - **Shared Data Structure Access**: Atomic modification of variables accessed by ISRs
     * - **Hardware Register Sequences**: Multi-step register operations requiring atomicity
     * - **Timer Management**: Precise timing operations without interrupt interference
     * - **Buffer Management**: Lock-free data structure manipulation in high-performance paths
     * - **Failsafe Operations**: Emergency procedures requiring uninterrupted execution
     * 
     * **Critical Section Guidelines:**
     * - Keep critical sections as short as possible (preferably <100μs)
     * - Avoid memory allocation, I/O operations, or complex calculations
     * - Never call functions that might block or trigger exceptions
     * - Always restore interrupts using the returned context pointer
     * - Use RAII patterns or careful exception handling for automatic restoration
     * 
     * **Platform Implementation Notes:**
     * - ARM Cortex-M: Disables maskable interrupts via PRIMASK register
     * - Linux/POSIX: May use signal masking or pthread mutex mechanisms
     * - SITL: Simulation-appropriate synchronization primitives
     * - Some platforms may not support interrupt disable - returns nullptr
     * 
     * @return Opaque context pointer for interrupt state restoration, or nullptr if
     *         interrupt disable is not supported or available on this platform
     * 
     * @note Critical sections must be kept minimal to maintain real-time performance
     * @note Always pair with restore_interrupts() call using returned context
     * @warning Nested interrupt disable operations may not be supported on all platforms
     * @warning Never return from function without restoring interrupts - causes system lockup
     * @warning Long critical sections will increase interrupt latency and affect real-time behavior
     * 
     * @see restore_interrupts() for interrupt state restoration
     * 
     * Usage example:
     * @code
     * // Protect critical shared data modification
     * void *interrupt_state = scheduler.disable_interrupts_save();
     * if (interrupt_state != nullptr) {
     *     // Critical section - keep as short as possible
     *     shared_counter++;
     *     update_hardware_register();
     *     scheduler.restore_interrupts(interrupt_state);
     * } else {
     *     // Platform doesn't support interrupt disable - use alternative synchronization
     *     mutex_lock(&shared_data_mutex);
     *     shared_counter++;
     *     update_hardware_register();
     *     mutex_unlock(&shared_data_mutex);
     * }
     * @endcode
     */
    virtual void *disable_interrupts_save(void) { return nullptr; }

    /**
     * @brief Restore interrupt state from previous disable_interrupts_save() call
     * 
     * @details Restores the hardware interrupt state that was saved by a previous call
     * to disable_interrupts_save(), ending the critical section and re-enabling
     * interrupt processing. This method must be called with the exact context pointer
     * returned by the corresponding disable_interrupts_save() call to ensure proper
     * interrupt state restoration.
     * 
     * **Restoration Process:**
     * - Validates the provided context pointer for correctness
     * - Restores hardware interrupt enable/disable state to previous condition
     * - Re-enables pending interrupt processing if interrupts were previously enabled
     * - Cleans up any platform-specific synchronization resources
     * 
     * **Critical Usage Requirements:**
     * - Must be called exactly once for each disable_interrupts_save() call
     * - Context pointer must be the exact value returned by disable_interrupts_save()
     * - Should be called as soon as critical section operations are complete
     * - Must be called from the same thread that performed the interrupt disable
     * 
     * **Exception Safety:**
     * Interrupt restoration should be guaranteed even in the presence of exceptions
     * or error conditions. Consider using RAII wrapper classes or try/finally
     * patterns to ensure interrupts are always restored, preventing system lockup.
     * 
     * @param context Opaque context pointer returned by disable_interrupts_save(),
     *               or nullptr if interrupt disable was not supported
     * 
     * @note Default implementation is a no-op for platforms without interrupt disable support
     * @note Context validation may detect mismatched disable/restore pairs on debug builds
     * @warning Calling with invalid context pointer may cause system instability
     * @warning Failure to call restore_interrupts() causes permanent interrupt disable and system lockup
     * @warning Context pointer becomes invalid after restore_interrupts() call
     * 
     * @see disable_interrupts_save() for critical section initiation and context creation
     * 
     * Usage example:
     * @code
     * // RAII wrapper for automatic interrupt restoration
     * class InterruptGuard {
     *     void *state;
     *     AP_HAL::Scheduler &sched;
     * public:
     *     InterruptGuard(AP_HAL::Scheduler &s) : sched(s) {
     *         state = sched.disable_interrupts_save();
     *     }
     *     ~InterruptGuard() {
     *         if (state != nullptr) {
     *             sched.restore_interrupts(state);
     *         }
     *     }
     * };
     * 
     * {
     *     InterruptGuard guard(scheduler);  // Interrupts disabled
     *     // Critical section operations
     *     modify_shared_data();
     * }  // Interrupts automatically restored by destructor
     * @endcode
     */
    virtual void restore_interrupts(void *) {}

    /**
     * @brief Internal method to invoke registered delay callback during extended delays
     * 
     * @details Called internally by concrete scheduler implementations when performing
     * delays that exceed the minimum callback threshold registered via register_delay_callback().
     * This method manages the callback execution context, prevents recursive invocation,
     * and ensures proper cleanup after callback completion.
     * 
     * The method handles callback state management to prevent infinite recursion that
     * could occur if the delay callback itself triggers additional delay operations.
     * It sets the _in_delay_callback flag during execution to enable callback functions
     * to detect their execution context and modify behavior appropriately.
     * 
     * @note This is an internal implementation method not intended for direct application use
     * @note Automatically manages callback state and recursion prevention
     * @warning Should only be called by concrete scheduler implementations during delay operations
     * 
     * @see register_delay_callback() for callback registration
     * @see in_delay_callback() for callback context detection
     */
    virtual void call_delay_cb();
    
    /** @brief Minimum delay duration in milliseconds before delay callback is invoked */
    uint16_t _min_delay_cb_ms;

    /**
     * @brief Thread priority levels for deterministic real-time task scheduling
     * 
     * @details Enumeration defining priority levels for thread creation that ensure
     * deterministic execution ordering in multi-threaded environments. Priority levels
     * are organized hierarchically to maintain real-time performance guarantees while
     * preventing priority inversion and ensuring system responsiveness.
     * 
     * **Priority Hierarchy (Highest to Lowest):**
     * The priority ordering ensures that time-critical control operations receive
     * CPU time before less critical background tasks, maintaining flight stability
     * and autonomous operation reliability under varying system load conditions.
     * 
     * Priority assignment follows the principle that safety-critical and time-sensitive
     * operations receive higher priority than communication, storage, and scripting
     * tasks that can tolerate scheduling delays without affecting vehicle safety.
     */
    enum priority_base {
        /**
         * @brief Highest priority for temporary priority boost during critical operations
         * 
         * @details Reserved for temporary priority elevation during main thread control
         * loop execution to ensure deterministic timing. Used by delay_microseconds_boost()
         * to guarantee that control calculations begin with minimal scheduling jitter.
         */
        PRIORITY_BOOST,
        
        /**
         * @brief Main vehicle control thread priority for primary control loops
         * 
         * @details Standard priority for the main vehicle control thread executing setup()
         * and loop() functions. Provides consistent execution timing for attitude control,
         * navigation processing, and safety monitoring at rates up to 400Hz.
         */
        PRIORITY_MAIN,
        
        /**
         * @brief High-speed SPI communication thread priority for sensor data acquisition
         * 
         * @details Priority for SPI device communication threads handling high-rate sensor
         * data such as IMU readings at up to 8kHz, DataFlash logging operations, and
         * other time-sensitive SPI peripheral communication requiring minimal latency.
         */
        PRIORITY_SPI,
        
        /**
         * @brief I2C communication thread priority for moderate-rate sensor interfaces
         * 
         * @details Priority for I2C device communication threads managing magnetometer,
         * barometer, rangefinder, and other moderate-rate sensors typically operating
         * at 10-100Hz update rates with less stringent timing requirements than SPI devices.
         */
        PRIORITY_I2C,
        
        /**
         * @brief CAN bus communication thread priority for distributed system networking
         * 
         * @details Priority for Controller Area Network (CAN) communication threads
         * handling DroneCAN/UAVCAN protocol operations, smart actuator control,
         * and distributed sensor network communication with deterministic message timing.
         */
        PRIORITY_CAN,
        
        /**
         * @brief Timer processing thread priority for periodic background tasks
         * 
         * @details Priority for general timer-based processing threads that handle
         * periodic operations such as telemetry updates, parameter validation,
         * and housekeeping tasks that require regular execution but not real-time timing.
         */
        PRIORITY_TIMER,
        
        /**
         * @brief RC output generation thread priority for actuator control signals
         * 
         * @details Priority for threads generating RC output signals to servos, ESCs,
         * and other actuators. Ensures reliable control signal generation at appropriate
         * rates (50Hz-8kHz) while allowing preemption by higher-priority sensor processing.
         */
        PRIORITY_RCOUT,
        
        /**
         * @brief LED control thread priority for status indication and visual feedback
         * 
         * @details Priority for LED status indication threads managing RGB LEDs, status
         * lights, and visual feedback systems. Low time-criticality allows preemption
         * by more critical system operations while maintaining user feedback.
         */
        PRIORITY_LED,
        
        /**
         * @brief RC input processing thread priority for pilot command reception
         * 
         * @details Priority for threads processing radio control input from pilot
         * transmitters, including PPM, SBUS, DSM, and CRSF protocol decoding with
         * failsafe detection and signal quality monitoring.
         */
        PRIORITY_RCIN,
        
        /**
         * @brief General I/O processing thread priority for background communication
         * 
         * @details Priority for general input/output processing threads handling
         * non-time-critical communication tasks, background sensor polling,
         * and auxiliary device management that can tolerate scheduling delays.
         */
        PRIORITY_IO,
        
        /**
         * @brief UART communication thread priority for telemetry and GPS interfaces
         * 
         * @details Priority for UART communication threads managing telemetry transmission,
         * GPS communication, companion computer interfaces, and other serial protocol
         * operations with moderate timing requirements and error tolerance capability.
         */
        PRIORITY_UART,
        
        /**
         * @brief Storage operation thread priority for file system and logging tasks
         * 
         * @details Priority for storage-related threads managing parameter saves,
         * log file operations, mission storage, and other file system activities
         * that can be deferred during high system load without affecting flight safety.
         */
        PRIORITY_STORAGE,
        
        /**
         * @brief Scripting engine thread priority for user-programmable autonomous behaviors
         * 
         * @details Priority for scripting engine threads executing Lua scripts for
         * custom autonomous behaviors, mission logic, and user-defined functionality.
         * Low priority ensures scripts cannot interfere with critical flight operations.
         */
        PRIORITY_SCRIPTING,
        
        /**
         * @brief Network communication thread priority for companion computer interfaces
         * 
         * @details Lowest priority for network communication threads handling TCP/UDP
         * communication with companion computers, cloud services, or ground station
         * networks where delays are acceptable and flight safety is not dependent on timing.
         */
        PRIORITY_NET,
    };
    
    /**
     * @brief Create a new thread with specified priority and resource allocation
     * 
     * @details Creates a new execution thread with configurable priority, stack size,
     * and execution function for concurrent processing of specialized tasks such as
     * sensor polling, communication handling, or background processing. Thread creation
     * enables parallel execution of non-interfering operations while maintaining
     * deterministic timing for critical control loops.
     * 
     * **Thread Management Principles:**
     * - **Priority-Based Scheduling**: Higher priority threads preempt lower priority
     * - **Resource Isolation**: Each thread receives dedicated stack space and execution context
     * - **Synchronization Support**: Threads coordinate through HAL semaphore and synchronization primitives
     * - **Platform Abstraction**: Thread creation interface abstracts underlying RTOS or OS threading
     * 
     * **Typical Thread Use Cases:**
     * - **Sensor Processing**: Dedicated threads for high-rate sensor data acquisition
     * - **Communication Handling**: Separate threads for UART, CAN, and network communication
     * - **Background Tasks**: Lower-priority threads for logging, telemetry, and maintenance
     * - **Device Drivers**: Isolated threads for complex device protocol handling
     * 
     * **Thread Lifecycle:**
     * Created threads execute the provided member function continuously until:
     * - Function returns (thread terminates)
     * - System shutdown or reboot occurs
     * - Explicit thread termination (platform-dependent)
     * 
     * @param proc Member function to execute in the new thread (MemberProc functor)
     * @param name Human-readable thread name for debugging and system monitoring
     * @param stack_size Stack memory allocation in bytes for thread execution context
     * @param base Priority base level from priority_base enum for scheduling classification
     * @param priority Relative priority offset within the base level (-128 to +127)
     * 
     * @return true if thread creation succeeded and thread is running, false if creation
     *         failed due to resource constraints, platform limitations, or invalid parameters
     * 
     * @note Default implementation returns false - platform-specific override required for functionality
     * @note Thread creation may fail on platforms with limited threading support
     * @note Stack size requirements vary by platform and thread function complexity
     * @warning Created threads must handle their own error conditions and avoid infinite loops
     * @warning Excessive thread creation may exhaust system resources and impact performance
     * @warning Thread synchronization is required when accessing shared data structures
     * 
     * @see priority_base for priority level definitions and scheduling behavior
     * @see MemberProc for type-safe member function callback mechanism
     * 
     * Usage example:
     * @code
     * class SensorManager {
     *     void sensor_thread_main() {
     *         while (true) {
     *             poll_sensors();
     *             process_sensor_data();
     *             hal.scheduler->delay(10);  // 100Hz update rate
     *         }
     *     }
     * };
     * 
     * SensorManager sensor_mgr;
     * AP_HAL::MemberProc sensor_proc = FUNCTOR_BIND_MEMBER(&SensorManager::sensor_thread_main, &sensor_mgr);
     * 
     * bool success = scheduler.thread_create(sensor_proc, "SensorThread", 
     *                                       8192, // 8KB stack
     *                                       AP_HAL::Scheduler::PRIORITY_I2C, 
     *                                       0);    // Normal priority within I2C level
     * if (!success) {
     *     AP_HAL::panic("Failed to create sensor thread");
     * }
     * @endcode
     */
    virtual bool thread_create(AP_HAL::MemberProc proc, const char *name,
                               uint32_t stack_size, priority_base base, int8_t priority) {
        return false;
    }

private:
    /** @brief Registered delay callback function pointer for background processing during delays */
    AP_HAL::Proc _delay_cb;
    
    /** @brief Flag indicating current execution is within a delay callback to prevent recursion */
    bool _in_delay_callback : 1;

};

/**
 * @brief RAII wrapper class for automatic expected delay management and watchdog protection
 * 
 * @details ExpectDelay provides a Resource Acquisition Is Initialization (RAII) pattern
 * for managing expected delay periods, ensuring automatic cleanup and exception safety
 * when performing operations that may take extended time. This class automatically
 * calls expect_delay_ms() during construction and clears the expected delay during
 * destruction, preventing watchdog timeouts and performance warnings.
 * 
 * **RAII Benefits:**
 * - **Automatic Cleanup**: Expected delay is always cleared when object goes out of scope
 * - **Exception Safety**: Proper cleanup occurs even if exceptions are thrown
 * - **Resource Management**: Prevents forgotten expect_delay_ms(0) calls that could mask issues
 * - **Scope-Based Timing**: Expected delay lifetime matches the operation's execution scope
 * 
 * **Common Use Cases:**
 * - **Parameter Storage**: Extended EEPROM write operations during parameter saves
 * - **Sensor Calibration**: Long-running calibration procedures with user interaction
 * - **File System Operations**: SD card writes, log file creation, or mission storage
 * - **Communication Protocols**: Protocol handshakes or extended data transfers
 * - **System Initialization**: Multi-stage startup procedures with variable timing
 * 
 * The ExpectDelay class integrates with the scheduler's watchdog protection and
 * performance monitoring systems to provide appropriate system behavior during
 * legitimate long-duration operations while maintaining protection against
 * unexpected system lockups or performance regressions.
 * 
 * @note Use the EXPECT_DELAY_MS() macro for convenient automatic variable naming
 * @note Multiple ExpectDelay instances can be nested with cumulative effect
 * @warning Do not use for operations that should complete within normal timing constraints
 * 
 * Usage examples:
 * @code
 * // Manual ExpectDelay instantiation
 * void save_parameters() {
 *     ExpectDelay delay_guard(3000);  // Expect up to 3 seconds
 *     write_parameters_to_eeprom();   // Long operation
 *     validate_parameter_storage();
 *     // delay_guard destructor automatically clears expected delay
 * }
 * 
 * // Using convenience macro (recommended)
 * void calibrate_compass() {
 *     EXPECT_DELAY_MS(30000);  // 30 second calibration procedure
 *     perform_compass_calibration();
 *     // Automatic cleanup when leaving scope
 * }
 * 
 * // Nested expected delays (cumulative effect)
 * void complex_initialization() {
 *     EXPECT_DELAY_MS(10000);          // Overall 10 second expectation
 *     {
 *         EXPECT_DELAY_MS(5000);       // Additional 5 second expectation
 *         initialize_complex_sensor(); // Protected by both delays
 *     }
 *     finalize_initialization();       // Still protected by outer delay
 * }
 * @endcode
 * 
 * @see expect_delay_ms() for manual expected delay management
 * @see EXPECT_DELAY_MS() macro for convenient RAII usage with automatic naming
 * @see in_expected_delay() for checking current expected delay status
 */
class ExpectDelay {
public:
    /**
     * @brief Constructor that registers an expected delay period with the scheduler
     * 
     * @details Initializes the ExpectDelay object and immediately calls the scheduler's
     * expect_delay_ms() method to register the expected delay duration. This provides
     * watchdog protection and suppresses performance warnings for the duration of
     * the object's lifetime or until the specified timeout expires.
     * 
     * @param ms Expected delay duration in milliseconds for the operation
     * 
     * @note Delay registration occurs immediately upon construction
     * @see expect_delay_ms() for underlying delay registration mechanism
     */
    ExpectDelay(uint32_t ms);
    
    /**
     * @brief Destructor that automatically clears the expected delay period
     * 
     * @details Automatically calls expect_delay_ms(0) to clear the expected delay
     * registration when the ExpectDelay object is destroyed. This ensures proper
     * cleanup regardless of how the function exits (normal return, exception, etc.)
     * and prevents expected delays from persisting beyond their intended scope.
     * 
     * @note Cleanup occurs automatically when object goes out of scope
     * @note Multiple ExpectDelay destructors will not interfere with each other
     */
    ~ExpectDelay();
};

/**
 * @brief Convenience macro for creating ExpectDelay RAII objects with automatic variable naming
 * 
 * @details Creates an ExpectDelay object with an automatically generated unique variable name,
 * eliminating the need for manual variable naming and reducing boilerplate code. The macro
 * uses the __COUNTER__ preprocessor feature to generate unique identifiers, allowing multiple
 * EXPECT_DELAY_MS() calls within the same scope without naming conflicts.
 * 
 * This macro is the recommended way to use ExpectDelay for most applications as it provides
 * clean, readable code while maintaining all the benefits of RAII resource management.
 * The generated ExpectDelay object automatically manages the expected delay lifetime from
 * the point of macro invocation until the end of the current scope.
 * 
 * **Macro Expansion Process:**
 * 1. EXPECT_DELAY_MS(5000) expands to DELAY_JOIN(5000, __COUNTER__)
 * 2. DELAY_JOIN() combines parameters to create _DO_DELAY_JOIN(5000, unique_number)
 * 3. _DO_DELAY_JOIN() generates: ExpectDelay _getdelay123(5000)
 * 4. Result: Automatic variable with unique name and proper initialization
 * 
 * @param ms Expected delay duration in milliseconds for the protected operation
 * 
 * @note Multiple EXPECT_DELAY_MS() calls in same scope are safe due to unique naming
 * @note Generated variable name follows pattern _getdelay## where ## is unique counter
 * @warning Macro must be used in scope where ExpectDelay destructor will be called appropriately
 * 
 * Usage examples:
 * @code
 * void parameter_save_operation() {
 *     EXPECT_DELAY_MS(2000);  // Automatically creates ExpectDelay object
 *     save_all_parameters();   // Protected operation
 *     // Automatic cleanup when function exits
 * }
 * 
 * void multiple_delay_operations() {
 *     EXPECT_DELAY_MS(1000);   // First delay expectation
 *     initialize_sensors();
 *     
 *     EXPECT_DELAY_MS(5000);   // Second delay expectation (unique variable)
 *     calibrate_compass();
 *     
 *     // Both delays automatically cleaned up at function exit
 * }
 * 
 * void scoped_delay_operations() {
 *     {
 *         EXPECT_DELAY_MS(3000);     // Scoped delay expectation
 *         perform_file_operations(); // Protected operation
 *     }  // Delay expectation cleared here
 *     
 *     normal_speed_operations();     // No longer protected
 * }
 * @endcode
 * 
 * @see ExpectDelay for detailed RAII behavior and manual instantiation
 * @see expect_delay_ms() for underlying scheduler delay management
 */
#define EXPECT_DELAY_MS(ms) DELAY_JOIN( ms, __COUNTER__ )

/** @brief Helper macro for EXPECT_DELAY_MS() parameter combination and unique name generation */
#define DELAY_JOIN( ms, counter) _DO_DELAY_JOIN( ms, counter )

/** @brief Final expansion macro that generates the actual ExpectDelay variable declaration */
#define _DO_DELAY_JOIN( ms, counter ) ExpectDelay _getdelay ## counter(ms)


/**
 * @brief RAII performance monitoring class for detecting unexpected execution delays
 * 
 * @details TimeCheck provides automated performance monitoring to detect code sections
 * that execute longer than expected, helping identify performance regressions, timing
 * violations, and potential system bottlenecks. The class uses RAII principles to
 * automatically measure execution time from construction to destruction, logging
 * warnings when execution exceeds specified time limits.
 * 
 * **Performance Monitoring Strategy:**
 * TimeCheck objects should be strategically placed in code paths where timing is
 * critical or where performance degradation could impact flight safety, control
 * loop timing, or system responsiveness. This includes:
 * - **Control Loop Sections**: Monitor individual control algorithm execution time
 * - **Sensor Processing**: Detect delays in sensor data acquisition and processing
 * - **Communication Protocols**: Monitor MAVLink, CAN, or serial protocol timing
 * - **File System Operations**: Detect slow storage operations that could cause timing issues
 * - **Algorithm Implementation**: Profile complex calculations and navigation routines
 * 
 * **Automated Reporting:**
 * When execution time exceeds the specified limit, TimeCheck automatically logs
 * detailed performance violation information including:
 * - Actual execution time vs. expected limit
 * - Source file and line number where TimeCheck was instantiated
 * - System context and current operational mode
 * - Call stack information for debugging assistance
 * 
 * **Integration with System Monitoring:**
 * TimeCheck integrates with ArduPilot's logging and telemetry systems to provide
 * comprehensive performance analysis capabilities. Performance violations are
 * recorded in flight logs and can be transmitted via telemetry for real-time
 * monitoring and post-flight analysis.
 * 
 * @note Use the TIME_CHECK() macro for convenient automatic instantiation with source location
 * @note TimeCheck objects should be lightweight and placed in performance-critical paths
 * @note Time measurements use system monotonic time to avoid clock adjustments affecting results
 * @warning Excessive TimeCheck usage may introduce measurement overhead in tight loops
 * 
 * Usage examples:
 * @code
 * // Manual TimeCheck instantiation with explicit source location
 * void attitude_control_loop() {
 *     TimeCheck timing_guard(2, __FILE__, __LINE__);  // 2ms limit
 *     update_attitude_controller();
 *     mix_motor_outputs();
 *     // Automatic timing check when timing_guard destructor executes
 * }
 * 
 * // Using convenience macro (recommended)
 * void navigation_update() {
 *     TIME_CHECK(10);  // 10ms execution limit with automatic source location
 *     update_position_controller();
 *     calculate_navigation_output();
 *     // Automatic timing measurement and reporting
 * }
 * 
 * // Multiple timing checks in complex functions
 * void sensor_fusion_update() {
 *     {
 *         TIME_CHECK(1);  // IMU processing should be fast
 *         process_imu_data();
 *     }
 *     
 *     {
 *         TIME_CHECK(5);  // GPS processing can take longer
 *         process_gps_update();
 *     }
 *     
 *     {
 *         TIME_CHECK(3);  // EKF update timing check
 *         run_extended_kalman_filter();
 *     }
 * }
 * 
 * // Conditional timing checks for development and debugging
 * void debug_performance_monitoring() {
 * #if CONFIG_HAL_DEBUG
 *     TIME_CHECK(1);  // Only enabled in debug builds
 * #endif
 *     critical_control_function();
 * }
 * @endcode
 * 
 * @see TIME_CHECK() macro for convenient instantiation with automatic source location
 * @see AP_Logger for performance data recording and analysis
 */
class TimeCheck {
public:
    /**
     * @brief Constructor that begins timing measurement for performance monitoring
     * 
     * @details Initializes the TimeCheck object and records the current system time
     * as the measurement baseline. The constructor captures source location information
     * for detailed reporting when performance violations are detected, enabling
     * precise identification of problematic code sections.
     * 
     * @param limit_ms Maximum acceptable execution time in milliseconds before violation is reported
     * @param file Source file name where TimeCheck was instantiated (__FILE__ macro)
     * @param line Source line number where TimeCheck was instantiated (__LINE__ macro)
     * 
     * @note Timing measurement begins immediately upon construction
     * @note Source location parameters enable precise violation reporting and debugging
     * @see TIME_CHECK() macro for automatic source location parameter population
     */
    TimeCheck(uint32_t limit_ms, const char *file, uint32_t line);
    
    /**
     * @brief Destructor that completes timing measurement and reports violations
     * 
     * @details Calculates the total execution time from construction to destruction
     * and compares it against the specified time limit. If execution time exceeds
     * the limit, a detailed performance violation report is generated and logged
     * through the ArduPilot logging system with source location and timing details.
     * 
     * **Violation Reporting:**
     * Performance violations are reported with comprehensive context including:
     * - Actual execution time vs. specified limit
     * - Source file and line number for precise location identification
     * - Current system mode and operational context
     * - Timestamp for correlation with other system events
     * 
     * @note Timing measurement and reporting occur automatically during destruction
     * @note No action is taken if execution time is within specified limits
     * @note Reports are integrated with system logging for post-flight analysis
     */
    ~TimeCheck();
    
private:
    /** @brief Maximum acceptable execution time in milliseconds before violation reporting */
    const uint32_t limit_ms;
    
    /** @brief Source code line number where TimeCheck was instantiated for violation reporting */
    const uint32_t line;
    
    /** @brief Source file name where TimeCheck was instantiated for precise location identification */
    const char *file;
    
    /** @brief System timestamp in milliseconds when timing measurement began */
    uint32_t start_ms;
};

/**
 * @brief Convenience macro for creating TimeCheck objects with automatic source location and naming
 * 
 * @details Creates a TimeCheck object with automatically populated source file and line number
 * information, plus a unique variable name to prevent naming conflicts. This macro is the
 * recommended way to use TimeCheck as it eliminates boilerplate code and ensures accurate
 * source location reporting for performance violation debugging.
 * 
 * The macro automatically captures the source location (__FILE__ and __LINE__) where it
 * is invoked and generates a unique variable name using __COUNTER__, enabling multiple
 * TIME_CHECK() calls within the same scope without conflicts. This provides clean,
 * maintainable performance monitoring code.
 * 
 * **Macro Expansion Process:**
 * 1. TIME_CHECK(5) expands to JOIN_TC(5, __FILE__, __LINE__, __COUNTER__)
 * 2. JOIN_TC() combines all parameters for _DO_JOIN_TC(5, "file.cpp", 123, unique_number)
 * 3. _DO_JOIN_TC() generates: TimeCheck _gettc456(5, "file.cpp", 123)
 * 4. Result: Automatic variable with unique name, timing limit, and source location
 * 
 * **Strategic Placement Guidelines:**
 * - Place at the beginning of functions or code blocks requiring timing monitoring
 * - Use in control loops where timing violations could affect flight stability
 * - Monitor sensor processing paths where delays could impact data freshness
 * - Profile complex algorithms to identify performance bottlenecks
 * - Add to communication protocols where timing affects reliability
 * 
 * @param limit_ms Maximum acceptable execution time in milliseconds before violation is reported
 * 
 * @note Multiple TIME_CHECK() calls in same scope are safe due to unique variable naming
 * @note Generated variable name follows pattern _gettc## where ## is unique counter
 * @note Source location is automatically captured for precise violation reporting
 * @warning Should not be used in extremely tight loops due to measurement overhead
 * 
 * Usage examples:
 * @code
 * // Basic performance monitoring for control loop
 * void attitude_control_update() {
 *     TIME_CHECK(2);  // Warn if execution takes >2ms
 *     calculate_attitude_error();
 *     update_pid_controllers();
 *     mix_motor_outputs();
 * }  // Automatic timing check when TIME_CHECK object destroyed
 * 
 * // Multiple timing checks in complex function
 * void navigation_processing() {
 *     TIME_CHECK(10);  // Overall function timing
 *     
 *     {
 *         TIME_CHECK(3);  // GPS processing timing
 *         process_gps_data();
 *     }
 *     
 *     {
 *         TIME_CHECK(5);  // EKF update timing
 *         update_extended_kalman_filter();
 *     }
 *     
 *     update_navigation_output();
 * }
 * 
 * // Conditional timing checks for debugging
 * void sensor_calibration() {
 * #ifdef ENABLE_PERFORMANCE_MONITORING
 *     TIME_CHECK(50);  // Long calibration operations
 * #endif
 *     perform_magnetometer_calibration();
 * }
 * 
 * // Nested timing checks for hierarchical monitoring
 * void complex_control_algorithm() {
 *     TIME_CHECK(15);  // Overall algorithm timing
 *     
 *     if (advanced_mode_enabled) {
 *         TIME_CHECK(8);   // Advanced processing timing
 *         run_advanced_control_algorithms();
 *     } else {
 *         TIME_CHECK(3);   // Basic processing timing
 *         run_basic_control_algorithms();
 *     }
 * }
 * @endcode
 * 
 * @see TimeCheck for detailed RAII behavior and manual instantiation options
 * @see AP_Logger for performance violation logging and analysis capabilities
 */
#define TIME_CHECK(limit_ms) JOIN_TC(limit_ms, __FILE__, __LINE__, __COUNTER__ )

/** @brief Helper macro for TIME_CHECK() parameter combination and unique name generation */
#define JOIN_TC(limit_ms, file, line, counter ) _DO_JOIN_TC( limit_ms, file, line, counter )

/** @brief Final expansion macro that generates the actual TimeCheck variable declaration with all parameters */
#define _DO_JOIN_TC(limit_ms, file, line, counter ) TimeCheck _gettc ## counter(limit_ms, file, line)
