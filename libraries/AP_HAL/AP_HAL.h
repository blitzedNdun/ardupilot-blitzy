/**
 * @file AP_HAL.h
 * @brief Master header file for ArduPilot Hardware Abstraction Layer (HAL)
 * 
 * @details This file serves as the primary umbrella header for the ArduPilot Hardware
 *          Abstraction Layer, providing a unified interface for accessing all hardware
 *          functionality across multiple target platforms. The HAL enables ArduPilot's
 *          single codebase to run on diverse hardware platforms including ChibiOS/STM32,
 *          Linux, ESP32, and SITL simulation environments.
 * 
 *          The HAL follows a pure virtual interface pattern where platform-specific
 *          implementations are provided by backend drivers, ensuring complete hardware
 *          independence for ArduPilot core libraries while maintaining real-time
 *          performance characteristics essential for autonomous vehicle control.
 * 
 * @note The includes in this file follow a specific dependency order:
 *       1. Foundation headers (namespace, boards, macros)
 *       2. HAL module interfaces (pure virtual classes)
 *       3. Utility components and helper classes
 *       4. Platform abstraction layer (HAL class)
 *       5. System-level integration headers
 * 
 * @warning This header must be included by all ArduPilot libraries that require
 *          hardware access. The HAL instance must be properly initialized by
 *          platform-specific code before any HAL methods are called.
 * 
 * @example Basic HAL header inclusion pattern:
 * @code
 * #include <AP_HAL/AP_HAL.h>
 * 
 * // Access HAL singleton instance
 * const AP_HAL::HAL& hal = AP_HAL::get_HAL();
 * 
 * // Use HAL interfaces through global instance
 * hal.uart0->begin(57600);
 * hal.gpio->pinMode(13, HAL_GPIO_OUTPUT);
 * @endcode
 * 
 * @see AP_HAL::HAL for the main HAL class definition
 * @see AP_HAL_Namespace.h for HAL namespace organization
 * @see Platform-specific implementations in libraries/AP_HAL_*
 */
#pragma once

#include <stdint.h>

/**
 * @brief Core HAL namespace and type definitions
 * @details Establishes the AP_HAL namespace and fundamental type definitions
 *          used throughout the hardware abstraction layer. This must be
 *          included first to ensure proper symbol resolution.
 */
#include "AP_HAL_Namespace.h"

/**
 * @brief Platform and board-specific configuration definitions
 * @details Contains compile-time board identification, feature flags, and
 *          platform-specific configuration constants. Determines which
 *          hardware features are available on the target platform.
 */
#include "AP_HAL_Boards.h"

/**
 * @brief HAL utility macros and compile-time helpers
 * @details Provides essential macros for HAL implementations including
 *          unused parameter handling, likely/unlikely branch hints,
 *          and other compiler-specific optimizations.
 */
#include "AP_HAL_Macros.h"

/**
 * @brief HAL main entry point and initialization framework
 * @details Defines the main() function framework and HAL initialization
 *          sequence used by platform backends to bootstrap the system
 *          and establish the global HAL instance.
 */
#include "AP_HAL_Main.h"

/**
 * @name HAL Module Interface Classes
 * @brief Pure virtual interface classes defining hardware abstraction contracts
 * @details All HAL module classes are pure virtual interfaces that must be
 *          implemented by platform-specific backends. These interfaces provide
 *          the foundation for hardware-independent ArduPilot operation across
 *          diverse embedded platforms and simulation environments.
 * 
 * @note These interfaces follow the Interface Segregation Principle, providing
 *       focused, minimal APIs for each hardware subsystem. Platform backends
 *       implement concrete versions of these interfaces using native hardware
 *       APIs and drivers.
 * 
 * @warning All methods in these interface classes are pure virtual and will
 *          cause undefined behavior if called without proper platform backend
 *          initialization through the HAL instance.
 * @{
 */

/**
 * @brief Serial communication interface for UART/USB connections
 * @details Provides buffered, non-blocking serial I/O with configurable baud
 *          rates, flow control, and protocol support. Essential for telemetry,
 *          GPS communication, and debug output.
 */
#include "UARTDriver.h"

/**
 * @brief Analog-to-digital converter interface for sensor readings
 * @details Enables reading of analog voltages from sensors, battery monitors,
 *          and user-defined analog inputs. Supports multi-channel sampling
 *          with configurable resolution and averaging.
 */
#include "AnalogIn.h"

/**
 * @brief Persistent storage interface for parameters and configuration
 * @details Abstracts EEPROM, Flash, and other non-volatile storage mechanisms
 *          for parameter persistence, mission storage, and system configuration.
 *          Provides wear leveling and power-safe storage operations.
 */
#include "Storage.h"

/**
 * @brief General Purpose Input/Output pin control interface
 * @details Provides digital pin control for LEDs, relays, servos, and other
 *          discrete I/O devices. Supports both interrupt-driven input and
 *          high-frequency output operations with microsecond timing precision.
 */
#include "GPIO.h"

/**
 * @brief Radio Control input interface for pilot commands
 * @details Handles RC receiver input processing including PPM, SBUS, CRSF,
 *          and other RC protocols. Provides failsafe detection, channel mapping,
 *          and input validation for manual flight control.
 */
#include "RCInput.h"

/**
 * @brief Motor and servo output interface for vehicle control
 * @details Manages PWM, DShot, and other actuator output protocols for motors,
 *          servos, and auxiliary devices. Supports high-frequency updates up to
 *          8kHz for precise vehicle control with safety interlocks.
 */
#include "RCOutput.h"

/**
 * @brief Real-time task scheduling and timing interface
 * @details Provides deterministic task scheduling with priority-based execution,
 *          precise timing services, and interrupt management. Critical for
 *          maintaining real-time control loop performance up to 8kHz rates.
 */
#include "Scheduler.h"

/**
 * @brief Thread synchronization primitives interface
 * @details Offers semaphores, mutexes, and other synchronization mechanisms
 *          for safe multi-threaded operation. Essential for protecting shared
 *          data structures in concurrent sensor processing and control loops.
 */
#include "Semaphores.h"

/**
 * @brief Platform utility functions and system services interface
 * @details Provides platform-specific utilities including system information,
 *          memory management, performance monitoring, and hardware-specific
 *          helper functions that don't fit other HAL categories.
 */
#include "Util.h"

/**
 * @brief Optical flow sensor interface for vision-based navigation
 * @details Abstracts optical flow sensors used for position estimation in
 *          GPS-denied environments. Supports multiple sensor protocols and
 *          provides motion vector data for Extended Kalman Filter integration.
 */
#include "OpticalFlow.h"

/**
 * @brief Flash memory interface for high-speed data logging
 * @details Provides access to external flash memory devices for high-rate
 *          data logging operations. Supports sector-based operations with
 *          wear leveling for long-term reliability.
 */
#include "Flash.h"

/**
 * @brief Digital Signal Processing interface for signal analysis
 * @details Offers hardware-accelerated or optimized DSP functions for
 *          sensor filtering, signal analysis, and mathematical operations
 *          required by navigation and control algorithms.
 */
#include "DSP.h"

/** @} */

/**
 * @brief Controller Area Network (CAN) bus interface
 * @details Provides access to CAN bus hardware for DroneCAN/UAVCAN communication
 *          with ESCs, sensors, and other avionics equipment. Supports multiple
 *          CAN interfaces with filtering, message queuing, and error handling.
 * 
 * @note CAN interface availability depends on hardware platform capabilities.
 *       Not all flight controllers provide CAN bus interfaces.
 */
#include "CANIface.h"

/**
 * @name HAL Utility Components
 * @brief Support classes and utilities for HAL operation
 * @details These components provide enhanced functionality and helper classes
 *          that extend the basic HAL interfaces with additional capabilities
 *          commonly needed by ArduPilot libraries.
 * @{
 */

/**
 * @brief Enhanced stream interface with additional I/O capabilities
 * @details Extends standard stream functionality with printf-style formatting,
 *          binary I/O operations, and enhanced buffer management. Used primarily
 *          for advanced UART and debugging operations.
 * 
 * @note Located in utility subdirectory to indicate its supporting role
 *       rather than core HAL interface status.
 */
#include "utility/BetterStream.h"

/** @} */

/**
 * @brief Main HAL class definition and global instance declaration
 * @details Defines the central HAL class that aggregates all hardware interfaces
 *          into a single, globally accessible instance. This class serves as the
 *          primary entry point for all hardware access throughout ArduPilot.
 * 
 * @details The HAL class contains pointers to all hardware interface implementations
 *          and is instantiated as a global singleton accessible through the
 *          AP_HAL::get_HAL() function. Platform backends are responsible for
 *          providing concrete implementations of all interface classes.
 * 
 * @note This include must come after all interface definitions to ensure
 *       proper compilation dependency resolution.
 * 
 * @warning The HAL instance must be properly initialized by platform-specific
 *          startup code before any ArduPilot libraries attempt hardware access.
 */
#include "HAL.h"

/**
 * @brief System-level integration and startup framework
 * @details Provides system initialization hooks, platform-specific startup
 *          sequences, and integration points for RTOS or bare-metal operation.
 *          Contains the fundamental system setup required before HAL initialization.
 * 
 * @details This header typically contains platform-specific system calls,
 *          memory management setup, interrupt vector initialization, and other
 *          low-level system requirements that must be established before the
 *          HAL becomes operational.
 * 
 * @note Must be included last to ensure all HAL dependencies are resolved
 *       before system integration code attempts to use HAL interfaces.
 * 
 * @warning Modifying system-level integration requires deep understanding
 *          of the target platform's startup requirements and real-time
 *          operating system constraints.
 */
#include "system.h"

/**
 * @section hal_compilation HAL Compilation Process and Platform Considerations
 * 
 * @note The HAL compilation process involves several critical steps:
 *       1. Platform detection through board configuration headers
 *       2. Interface class compilation (this header provides prototypes)
 *       3. Platform-specific backend compilation in AP_HAL_* libraries
 *       4. HAL instance instantiation and global registration
 *       5. System integration and main() function binding
 * 
 * @note Supported target platforms include:
 *       - ChibiOS/STM32: Real-time embedded systems (libraries/AP_HAL_ChibiOS)
 *       - Linux: Companion computers and development (libraries/AP_HAL_Linux)
 *       - ESP32: IoT and lightweight applications (libraries/AP_HAL_ESP32)
 *       - SITL: Software simulation and testing (libraries/AP_HAL_SITL)
 *       - Windows: Development and simulation (libraries/AP_HAL_SITL)
 * 
 * @warning Critical integration requirements:
 *          - HAL backend must implement ALL pure virtual interface methods
 *          - Platform main() function must call AP_HAL_MAIN_CALLBACKS()
 *          - HAL instance must be registered with AP_HAL::get_HAL()
 *          - System interrupts must be properly integrated with Scheduler
 *          - Memory management must be compatible with ArduPilot's patterns
 * 
 * @section hal_examples HAL Usage Examples and Patterns
 * 
 * @example Complete HAL initialization in platform backend:
 * @code
 * // In platform-specific HAL implementation
 * #include <AP_HAL/AP_HAL.h>
 * 
 * // Implement all required interfaces
 * static ChibiOS::UARTDriver uart0;
 * static ChibiOS::AnalogIn analogin;
 * static ChibiOS::Storage storage;
 * // ... other interface implementations
 * 
 * // Create HAL instance with all interfaces
 * const AP_HAL::HAL& hal = ChibiOS::HAL_ChibiOS(
 *     &uart0, &uart1, &uart2, // UART interfaces
 *     &i2c,                   // I2C interface  
 *     &spi0, &spi1,          // SPI interfaces
 *     &analogin,             // Analog input
 *     &storage,              // Storage interface
 *     &uart0,                // Console (can reuse UART)
 *     &gpio,                 // GPIO interface
 *     &rcin,                 // RC input
 *     &rcout,                // RC output
 *     &scheduler,            // Scheduler
 *     &util,                 // Utilities
 *     &optical_flow,         // OpticalFlow
 *     &flash                 // Flash memory
 * );
 * @endcode
 * 
 * @example Typical HAL usage in ArduPilot library:
 * @code
 * #include <AP_HAL/AP_HAL.h>
 * 
 * // Access global HAL instance
 * extern const AP_HAL::HAL& hal;
 * 
 * void setup_gps() {
 *     // Configure GPS UART
 *     hal.uart1->begin(38400);
 *     hal.uart1->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
 *     
 *     // Set up GPIO for GPS enable pin
 *     hal.gpio->pinMode(GPS_ENABLE_PIN, HAL_GPIO_OUTPUT);
 *     hal.gpio->write(GPS_ENABLE_PIN, 1);
 * }
 * 
 * void read_sensors() {
 *     // Read analog battery voltage
 *     float battery_voltage = hal.analogin->channel(BATTERY_VOLTAGE_PIN)->voltage_average();
 *     
 *     // Check for GPS data
 *     if (hal.uart1->available()) {
 *         uint8_t data = hal.uart1->read();
 *         // Process GPS data...
 *     }
 * }
 * @endcode
 * 
 * @example High-frequency control loop with HAL scheduler:
 * @code
 * #include <AP_HAL/AP_HAL.h>
 * 
 * extern const AP_HAL::HAL& hal;
 * 
 * void fast_loop() {
 *     // Read IMU at high rate
 *     Vector3f gyro = imu.get_gyro();
 *     Vector3f accel = imu.get_accel();
 *     
 *     // Update attitude control
 *     attitude_control.rate_controller_run();
 *     
 *     // Output to motors via RCOutput
 *     hal.rcout->cork();  // Begin atomic update
 *     hal.rcout->write(0, motor1_pwm);
 *     hal.rcout->write(1, motor2_pwm);
 *     hal.rcout->write(2, motor3_pwm);
 *     hal.rcout->write(3, motor4_pwm);
 *     hal.rcout->push();  // Commit all outputs simultaneously
 * }
 * 
 * void setup() {
 *     // Schedule fast loop at 400Hz
 *     hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&fast_loop, void), 2500);
 * }
 * @endcode
 * 
 * @see libraries/AP_HAL_ChibiOS for STM32 embedded implementation example
 * @see libraries/AP_HAL_Linux for Linux platform implementation example  
 * @see libraries/AP_HAL_SITL for simulation backend implementation example
 */
