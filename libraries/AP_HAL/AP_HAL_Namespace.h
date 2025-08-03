/**
 * @file AP_HAL_Namespace.h
 * @brief Central forward declaration header for the AP_HAL (ArduPilot Hardware Abstraction Layer) namespace
 * 
 * @details This header serves as the foundational namespace declaration file for ArduPilot's Hardware
 * Abstraction Layer (AP_HAL). It provides forward declarations of all core HAL classes, interfaces, 
 * and utility types used throughout the system, enabling efficient compilation by avoiding the need 
 * to include full class definitions in every header file.
 * 
 * The AP_HAL namespace encapsulates all hardware abstraction functionality, providing a consistent
 * interface that enables ArduPilot to run across diverse hardware platforms including:
 * - ChibiOS/STM32 embedded flight controllers
 * - Linux-based companion computers and single-board computers
 * - ESP32 microcontroller systems
 * - Software-In-The-Loop (SITL) simulation environments
 * - QURT real-time operating system targets
 * 
 * Key architectural principles implemented through this namespace structure:
 * - **Platform Independence**: Abstract interfaces hide hardware-specific implementation details
 * - **Polymorphic Drivers**: Vehicle-agnostic driver interfaces support planes, multirotors, rovers, boats, submarines
 * - **Real-time Performance**: Designed for deterministic execution up to 8kHz control loop rates
 * - **Resource Efficiency**: Optimized for embedded systems with limited memory (256KB-2MB RAM typical)
 * - **Safety-Critical Operation**: 99.9% uptime reliability requirements with comprehensive failsafe systems
 * 
 * This header is included by all HAL interface and implementation files to obtain forward declarations
 * without pulling in complete definitions, thereby reducing compilation dependencies and build times.
 * The forward declarations enable pointer and reference usage while deferring actual class instantiation
 * to concrete HAL backend implementations.
 * 
 * @note This file must remain lightweight and dependency-minimal as it's included throughout the codebase
 * @warning Changing forward declarations here triggers widespread recompilation across all HAL backends
 * 
 * @see AP_HAL.h for the main HAL umbrella header that includes full class definitions
 * @see HAL.h for the central HAL singleton class that aggregates all driver interfaces
 * 
 * Source: libraries/AP_HAL/AP_HAL_Namespace.h
 */

#pragma once

#include "string.h"
#include "utility/functor.h"

namespace AP_HAL {

    /**
     * @brief Central hardware abstraction layer class providing unified driver interface aggregation
     * 
     * @details The HAL class serves as the primary singleton that aggregates all peripheral driver
     * interfaces into a unified hardware abstraction. Concrete implementations provide platform-specific
     * driver instances while maintaining a consistent API across all supported hardware targets.
     * 
     * The HAL class coordinates initialization of all subsystems and provides the main execution
     * loop that drives setup() and loop() callbacks for vehicle control logic.
     */
    class HAL;

    // ============================================================================
    // COMMUNICATION AND DEVICE INTERFACES
    // ============================================================================

    /**
     * @brief Abstract serial communication interface for UART/USART peripherals
     * 
     * @details Provides a unified interface for serial communication across all platforms,
     * supporting configurable baud rates (9600-921600 bps), data framing (parity, stop bits),
     * flow control (hardware/software), and thread-safe operation through port locking mechanisms.
     * 
     * Responsibilities include console output, telemetry streaming, GPS communication,
     * companion computer interfaces, and inter-module serial protocols.
     */
    class UARTDriver;

    /**
     * @brief Abstract I2C peripheral device interface for sensor and actuator communication
     * 
     * @details Provides low-level I2C device communication with support for register read/write
     * operations, multi-byte transfers, bus speed configuration (100kHz-3.4MHz), and semaphore-based
     * concurrency control. Enables integration of IMU sensors, magnetometers, barometers, and
     * other I2C-based peripherals.
     */
    class I2CDevice;

    /**
     * @brief Factory interface for creating and managing I2C device instances
     * 
     * @details Manages I2C device lifecycle, bus enumeration, and provides device discovery
     * services. Implements factory pattern to create I2CDevice instances with appropriate
     * bus assignments, address configuration, and resource management through OwnPtr wrappers.
     */
    class I2CDeviceManager;

    /**
     * @brief Abstract base class for all bus-connected peripheral devices
     * 
     * @details Provides common functionality for devices connected via I2C, SPI, UART, or other
     * bus protocols. Includes register integrity checking, device identification, bus ID management,
     * and periodic verification mechanisms for safety-critical sensor operations.
     */
    class Device;

    /**
     * @brief High-speed SPI (Serial Peripheral Interface) device abstraction
     * 
     * @details Provides deterministic SPI communication for high-bandwidth sensors and storage devices.
     * Supports configurable clock speeds (125kHz-42MHz), multiple chip select management, DMA transfers
     * for minimal CPU overhead, and transaction atomicity for multi-byte operations.
     * 
     * Critical for IMU communication at high rates (8kHz), DataFlash logging, and SD card interfaces.
     */
    class SPIDevice;

    /**
     * @brief Low-level SPI bus driver interface for hardware-specific implementations
     * 
     * @details Handles platform-specific SPI peripheral configuration, interrupt management,
     * DMA channel allocation, and GPIO chip select control. Provides the foundation for
     * SPIDevice instances with hardware-optimized transfer implementations.
     */
    class SPIDeviceDriver;

    /**
     * @brief Factory and resource manager for SPI device instances
     * 
     * @details Manages SPI bus allocation, device registration, and provides factory methods
     * for creating SPIDevice instances. Handles bus sharing between multiple devices through
     * semaphore-based arbitration and ensures proper device isolation.
     */
    class SPIDeviceManager;

    // ============================================================================
    // ANALOG, DIGITAL, AND SYSTEM INTERFACES
    // ============================================================================

    /**
     * @brief Single-channel analog-to-digital converter (ADC) input source
     * 
     * @details Provides access to individual ADC channels for battery voltage monitoring,
     * current sensing, airspeed pressure differentials, and custom analog sensors.
     * Includes noise filtering, moving averages, and configurable sampling rates.
     */
    class AnalogSource;

    /**
     * @brief Multi-channel analog input manager with system-wide ADC coordination
     * 
     * @details Manages all ADC channels, implements round-robin sampling, provides voltage
     * reference calibration, and handles temperature compensation for accurate measurements.
     * Critical for battery monitoring, power management, and flight envelope protection.
     */
    class AnalogIn;

    /**
     * @brief Non-volatile parameter and configuration storage interface
     * 
     * @details Provides persistent storage for vehicle parameters, mission waypoints, and
     * configuration data using EEPROM or flash memory. Implements wear leveling, integrity
     * checking with checksums, and atomic updates for parameter consistency across power cycles.
     */
    class Storage;

    /**
     * @brief Individual GPIO pin control interface for digital I/O operations
     * 
     * @details Encapsulates single GPIO pin operations including read/write state, interrupt
     * configuration, pull-up/pull-down resistor control, and edge detection for event-driven
     * processing of discrete sensor inputs and actuator control signals.
     */
    class DigitalSource;

    /**
     * @brief Pulse-width measurement interface for RC receivers and frequency sensors
     * 
     * @details Captures pulse timing measurements with microsecond precision for RC input
     * decoding, RPM sensors, and external timing-based sensors. Provides interrupt-driven
     * measurement with configurable timeout and range validation.
     */
    class PWMSource;

    /**
     * @brief General-purpose input/output (GPIO) control and management interface
     * 
     * @details Provides comprehensive GPIO functionality including pin direction control,
     * interrupt handling with callback registration, LED control for status indication,
     * buzzer/relay control, and safety switch monitoring. Abstracts platform-specific
     * GPIO registers and interrupt controllers.
     */
    class GPIO;

    /**
     * @brief Radio control input decoder for manual pilot commands
     * 
     * @details Decodes RC receiver signals (PPM, PWM, SBUS, DSM, CRSF) with failsafe detection,
     * channel mapping, range calibration, and exponential curve application. Provides real-time
     * pilot input with comprehensive error handling and signal quality monitoring.
     */
    class RCInput;

    /**
     * @brief PWM/servo output generation for actuators and motor control
     * 
     * @details Generates precise PWM signals for servo control, motor speed control (ESCs),
     * and auxiliary functions. Supports multiple protocols (PWM, OneShot125, OneShot42, DShot),
     * configurable output rates (50Hz-8kHz), and failsafe output values for safe vehicle operation.
     */
    class RCOutput;

    /**
     * @brief Real-time task scheduler with deterministic timing guarantees
     * 
     * @details Implements priority-based task scheduling for real-time control loops, sensor
     * polling, telemetry transmission, and background processing. Provides microsecond timing
     * precision, task performance monitoring, and CPU load balancing for reliable operation
     * up to 8kHz control rates.
     */
    class Scheduler;

    /**
     * @brief Mutual exclusion semaphore for thread-safe resource sharing
     * 
     * @details Provides thread synchronization primitive for protecting shared resources
     * from concurrent access in multi-threaded environments. Implements priority inheritance
     * to prevent priority inversion and supports timeout-based acquisition for deadlock avoidance.
     */
    class Semaphore;

    /**
     * @brief Binary semaphore for simple signaling and event notification
     * 
     * @details Lightweight synchronization primitive for thread signaling, event notification,
     * and producer-consumer coordination. Optimized for minimal overhead in interrupt service
     * routines and high-frequency control loop operations.
     */
    class BinarySemaphore;

    /**
     * @brief Optical flow sensor interface for vision-based navigation
     * 
     * @details Provides interface to optical flow sensors for velocity estimation, position
     * hold without GPS, and terrain-relative navigation. Supports multiple sensor types with
     * gyroscope integration for motion compensation and configurable sensor fusion parameters.
     */
    class OpticalFlow;

    /**
     * @brief Digital Signal Processing acceleration interface
     * 
     * @details Provides hardware-accelerated DSP operations for computationally intensive
     * algorithms including FFT analysis, digital filtering, and sensor fusion calculations.
     * Optimized for embedded processors with dedicated DSP units or SIMD instruction sets.
     */
    class DSP;

    // ============================================================================
    // SPECIALIZED COMMUNICATION INTERFACES
    // ============================================================================

    /**
     * @brief Winbond SPI flash memory device interface for high-speed data storage
     * 
     * @details Specialized interface for Winbond SPI flash memory chips commonly used for
     * high-rate data logging and firmware storage. Provides optimized read/write operations,
     * sector erase management, and wear leveling for reliable data persistence in flight
     * data recording applications.
     */
    class WSPIDevice;

    /**
     * @brief Low-level Winbond SPI flash driver with hardware-specific optimizations
     * 
     * @details Platform-specific driver implementation for Winbond flash memory controllers,
     * providing direct hardware access, memory-mapped I/O where supported, and optimized
     * bulk transfer operations for maximum throughput in data logging scenarios.
     */
    class WSPIDeviceDriver;

    /**
     * @brief Factory and lifecycle manager for Winbond SPI flash devices
     * 
     * @details Manages detection, initialization, and configuration of Winbond SPI flash
     * devices. Provides device enumeration, capacity detection, and creates appropriately
     * configured WSPIDevice instances for use by logging and storage subsystems.
     */
    class WSPIDeviceManager;

    /**
     * @brief Controller Area Network (CAN) bus interface for avionics communication
     * 
     * @details Provides CAN bus communication capabilities for DroneCAN/UAVCAN protocol
     * implementation. Supports message transmission/reception, acceptance filtering,
     * error frame handling, and bus arbitration for distributed sensor networks and
     * smart actuator control in safety-critical applications.
     */
    class CANIface;

    /**
     * @brief CAN message frame encapsulation with identifier and data payload
     * 
     * @details Represents individual CAN bus messages with standard or extended identifiers,
     * data length codes, remote transmission requests, and error frame indicators.
     * Provides message validation, priority handling, and payload encoding/decoding
     * for DroneCAN protocol implementation.
     */
    class CANFrame;

    // ============================================================================
    // SYSTEM UTILITIES AND I/O STREAM INTERFACES
    // ============================================================================

    /**
     * @brief Platform utility functions for system information and hardware control
     * 
     * @details Provides platform-specific utility functions including system identification,
     * safety switch monitoring, tone generation for audio feedback, system restart capabilities,
     * and hardware-specific feature detection. Abstracts platform differences for portable
     * utility access across all supported hardware targets.
     */
    class Util;

    /**
     * @brief Flash memory programming and management interface
     * 
     * @details Provides direct flash memory access for bootloader operations, firmware updates,
     * and persistent storage management. Includes sector erase, page programming, protection
     * bit management, and read-while-write capabilities for in-field firmware updates.
     */
    class Flash;

    /**
     * @brief Basic output stream interface with printf-style formatting
     * 
     * @details Provides fundamental text output capabilities with printf-compatible formatting,
     * character and string output methods, and basic stream operations. Forms the base class
     * for console output, telemetry formatting, and debug message generation.
     */
    class Print;

    /**
     * @brief Bidirectional I/O stream interface extending Print with input capabilities
     * 
     * @details Extends Print interface with input stream operations including character and
     * line reading, input buffering, and timeout-based read operations. Provides foundation
     * for interactive console interfaces and protocol parsers.
     */
    class Stream;

    /**
     * @brief Enhanced stream interface with improved buffering and performance
     * 
     * @details Advanced stream implementation with optimized buffering strategies, bulk
     * transfer operations, and enhanced performance characteristics for high-throughput
     * applications such as telemetry streaming and data logging.
     */
    class BetterStream;

    // ============================================================================
    // CALLBACK FUNCTION TYPEDEFS
    // ============================================================================

    /**
     * @brief Simple function pointer typedef for C-style callback procedures
     * 
     * @details Defines a standard function pointer type for simple callbacks that take no
     * parameters and return void. Commonly used for timer callbacks, interrupt service
     * routine registration, and simple event notification mechanisms where minimal overhead
     * is required.
     * 
     * @param void No parameters - procedures are expected to access state through global
     *             variables or closure mechanisms
     * @return void No return value - side effects are achieved through global state modification
     * 
     * @note Prefer MemberProc for object-oriented callback scenarios with instance data access
     * @warning Function must be reentrant if used in interrupt contexts
     * 
     * Usage example:
     * @code
     * void timer_callback() {
     *     // Perform timer-based operation
     * }
     * AP_HAL::Proc callback = timer_callback;
     * scheduler->register_timer_process(callback);
     * @endcode
     */
    typedef void(*Proc)(void);

    /**
     * @brief Type-safe member function callback wrapper using FastDelegate pattern
     * 
     * @details Provides object-oriented callback functionality by encapsulating both object
     * instance and member function pointers into a single callable entity. Uses the FUNCTOR_TYPEDEF
     * macro to create a type-safe wrapper that preserves object context and enables clean
     * callback registration without losing access to instance variables.
     * 
     * The underlying FastDelegate mechanism enables efficient member function calls with
     * minimal overhead compared to std::function or virtual function approaches, making it
     * suitable for real-time control loop callbacks and high-frequency timer operations.
     * 
     * @param void No parameters - member functions access object state through 'this' pointer
     * @return void No return value - object state modifications provide callback functionality
     * 
     * @note Automatically maintains object lifetime and type safety through template mechanisms
     * @warning Object must remain valid for the lifetime of the callback registration
     * 
     * Usage example:
     * @code
     * class ExampleClass {
     * public:
     *     void member_callback() {
     *         // Access member variables safely
     *         counter++;
     *     }
     * private:
     *     int counter = 0;
     * };
     * 
     * ExampleClass obj;
     * AP_HAL::MemberProc callback = FUNCTOR_BIND_MEMBER(&ExampleClass::member_callback, &obj);
     * scheduler->register_timer_process(callback);
     * @endcode
     */
    FUNCTOR_TYPEDEF(MemberProc, void);

    // ============================================================================
    // DEVICE TYPE ENUMERATIONS AND SIMULATION INTERFACE
    // ============================================================================

    /**
     * @brief Global enumeration for SPI device type identification across all platforms
     * 
     * @details Provides standardized device type identifiers for SPI-connected peripherals
     * to enable consistent device recognition and driver selection across different hardware
     * platforms. This enumeration historically contained specific device types but has been
     * consolidated to use the modern AP_HAL::SPIDevice abstraction pattern.
     * 
     * @note Modern implementations should use AP_HAL::SPIDevice abstraction instead of
     *       explicit device type enumeration for better hardware portability
     * @warning This enumeration is maintained for backward compatibility - new code should
     *          avoid direct device type checking in favor of capability-based detection
     */
    enum SPIDeviceType {
        /**
         * @brief Generic device type for modern SPIDevice abstraction
         * 
         * @details All SPI devices now use the unified SPIDevice interface rather than
         * device-specific type enumeration. This provides better abstraction and enables
         * runtime device discovery and configuration.
         */
        SPIDevice_Type              = -1,
    };

    /**
     * @brief Software-In-The-Loop (SITL) simulation state management interface
     * 
     * @details Provides state management and coordination for SITL simulation environments,
     * including physics engine integration, sensor simulation, actuator modeling, and
     * environment parameter control. Enables comprehensive flight testing and algorithm
     * development without physical hardware requirements.
     * 
     * Responsibilities include vehicle dynamics simulation, sensor noise modeling,
     * GPS constellation simulation, weather condition modeling, and terrain interaction
     * for realistic flight behavior simulation across all supported vehicle types.
     */
    class SIMState;

    // ============================================================================
    // GLOBAL HAL ACCESSOR FUNCTIONS
    // ============================================================================

    /**
     * @brief Global accessor function for read-only HAL singleton instance
     * 
     * @details Provides const access to the global HAL singleton that aggregates all hardware
     * driver interfaces. This function must be implemented by each concrete HAL backend
     * (ChibiOS, Linux, SITL, etc.) and must always return the same HAL reference throughout
     * the program lifetime to ensure consistent hardware abstraction.
     * 
     * The returned HAL instance provides access to all initialized driver interfaces including
     * UART, I2C, SPI, GPIO, scheduler, and other hardware abstractions. This is the primary
     * mechanism for accessing hardware functionality throughout the ArduPilot codebase.
     * 
     * @return const HAL& Immutable reference to the global HAL singleton
     * 
     * @note Each HAL backend must implement this function to return its specific HAL instance
     * @warning This function must be thread-safe and return the same reference across calls
     * @warning HAL must be fully initialized before this function is called from setup() or loop()
     * 
     * Usage example:
     * @code
     * const AP_HAL::HAL& hal = AP_HAL::get_HAL();
     * hal.console->printf("System initialized\n");
     * hal.scheduler->delay(1000);
     * @endcode
     * 
     * @see HAL.h for the complete HAL interface definition
     * @see get_HAL_mutable() for mutable access to HAL functionality
     */
    const HAL& get_HAL();

    /**
     * @brief Global accessor function for mutable HAL singleton instance
     * 
     * @details Provides mutable access to the global HAL singleton for operations that require
     * modification of driver state, configuration changes, or initialization procedures.
     * Like get_HAL(), this function must be implemented by concrete HAL backends and must
     * return the same HAL reference throughout program execution.
     * 
     * Mutable access is required for operations such as driver initialization, parameter
     * configuration, callback registration, and resource allocation. Care should be taken
     * to use mutable access only when necessary, preferring const access for read-only
     * operations to maintain code clarity and prevent accidental state modification.
     * 
     * @return HAL& Mutable reference to the global HAL singleton
     * 
     * @note Use sparingly - prefer const access via get_HAL() for read-only operations
     * @warning Concurrent modification may require synchronization in multi-threaded contexts
     * @warning HAL must be fully initialized before this function provides meaningful access
     * 
     * Usage example:
     * @code
     * AP_HAL::HAL& hal = AP_HAL::get_HAL_mutable();
     * hal.scheduler->register_timer_process(callback_function);
     * hal.gpio->pinMode(LED_PIN, HAL_GPIO_OUTPUT);
     * @endcode
     * 
     * @see HAL.h for the complete HAL interface definition
     * @see get_HAL() for immutable access to HAL functionality
     */
    HAL& get_HAL_mutable();

} // namespace AP_HAL

/**
 * @namespace AP_HAL
 * @brief ArduPilot Hardware Abstraction Layer namespace containing all platform-independent interfaces
 * 
 * @details The AP_HAL namespace encapsulates ArduPilot's complete hardware abstraction layer,
 * providing unified interfaces for all hardware-dependent functionality. This abstraction enables
 * the same ArduPilot firmware to run across diverse hardware platforms while maintaining
 * consistent behavior and performance characteristics.
 * 
 * Key organizational principles within the AP_HAL namespace:
 * 
 * **Interface Segregation**: Each hardware subsystem (UART, I2C, SPI, GPIO, etc.) is represented
 * by dedicated interface classes that define pure virtual APIs. This enables clean separation
 * between platform-independent logic and hardware-specific implementations.
 * 
 * **Factory Pattern**: Device manager classes (I2CDeviceManager, SPIDeviceManager) provide
 * factory methods for creating device instances with appropriate platform-specific backends,
 * enabling runtime hardware detection and configuration.
 * 
 * **Resource Management**: Smart pointer wrappers (OwnPtr) and RAII patterns ensure proper
 * resource cleanup and prevent resource leaks in embedded environments with limited memory.
 * 
 * **Thread Safety**: Semaphore and synchronization primitives provide thread-safe access to
 * shared hardware resources in multi-threaded environments while maintaining real-time
 * performance characteristics.
 * 
 * @note All forward declarations in this file enable efficient compilation by avoiding
 *       circular dependencies and minimizing header inclusion overhead
 * @warning Modifying interface declarations requires careful consideration of backward
 *          compatibility across all HAL backends and vehicle implementations
 * 
 * This namespace serves as the foundation for ArduPilot's "write once, run anywhere" philosophy,
 * enabling the same high-level vehicle control logic to operate across embedded flight controllers,
 * Linux companion computers, simulation environments, and specialized hardware platforms.
 */
