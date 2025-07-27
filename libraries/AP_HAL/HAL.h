#pragma once

class AP_Param;

#include "AP_HAL_Namespace.h"

#include "AnalogIn.h"
#include "GPIO.h"
#include "RCInput.h"
#include "RCOutput.h"
#include "SPIDevice.h"
#include "WSPIDevice.h"
#include "Storage.h"
#include "UARTDriver.h"
#include "system.h"
#include "OpticalFlow.h"
#include "DSP.h"
#include "CANIface.h"


/**
 * @class AP_HAL::HAL
 * @brief Central hardware abstraction layer providing unified access to all vehicle peripheral drivers and system interfaces
 * 
 * @details The HAL (Hardware Abstraction Layer) class serves as the primary interface aggregator
 *          for ArduPilot's hardware abstraction system, implementing a singleton pattern that
 *          provides centralized access to all peripheral drivers and system services across
 *          diverse hardware platforms. This design enables a single ArduPilot codebase to
 *          operate consistently on embedded flight controllers (ChibiOS/STM32), Linux computers,
 *          Windows/macOS simulation environments, and specialized embedded systems.
 * 
 *          **Architecture Overview:**
 *          The HAL class aggregates over 15 distinct hardware driver interfaces, each providing
 *          platform-independent access to specific hardware subsystems. These drivers include
 *          serial communication (UART), analog-to-digital conversion (ADC), digital I/O (GPIO),
 *          storage interfaces (EEPROM/Flash), communication buses (I2C, SPI, CAN), and specialized
 *          peripherals for autonomous vehicle operations.
 * 
 *          **Singleton Pattern Implementation:**
 *          The HAL follows a singleton design where a single global instance (hal) provides
 *          system-wide access to all hardware interfaces. This pattern ensures consistent
 *          hardware state management and prevents resource conflicts between subsystems.
 *          Platform-specific HAL implementations initialize their respective driver instances
 *          during system startup and maintain them throughout the vehicle's operational lifecycle.
 * 
 *          **Driver Aggregation Strategy:**
 *          Each peripheral driver type is instantiated once per physical interface and aggregated
 *          within the HAL instance. For example, multiple UART interfaces are managed through
 *          a serial port array (serial0-serial9) while maintaining individual driver instances
 *          for specialized functions (console, GPS, telemetry). This approach provides both
 *          direct access for performance-critical operations and organized access for
 *          configuration management.
 * 
 *          **Platform Independence Guarantee:**
 *          The HAL interface remains identical across all supported platforms, with platform-specific
 *          behavior encapsulated within individual driver implementations. This abstraction enables
 *          vehicle-specific code (ArduCopter, ArduPlane, ArduRover) to operate without modification
 *          across diverse hardware configurations while maintaining optimal performance for each
 *          target platform.
 * 
 *          **Real-time Performance Characteristics:**
 *          The HAL is designed for hard real-time operation with deterministic access patterns
 *          supporting control loop frequencies up to 8kHz. Driver interfaces minimize latency
 *          through direct hardware register access, interrupt-driven I/O operations, and
 *          lock-free data structures where appropriate for the target platform.
 * 
 * @note    HAL instances are platform-specific and initialized during early system startup.
 *          The global 'hal' instance provides access to all hardware interfaces and should be
 *          used consistently throughout the codebase rather than direct driver instantiation.
 * 
 * @note    Platform-specific implementations must initialize all required drivers before
 *          calling the run() method. Missing or incorrectly initialized drivers will result
 *          in undefined behavior or system crashes during operation.
 * 
 * @note    Serial port numbering follows the SERIALn_ parameter convention (SERIAL0 through SERIAL9)
 *          with dedicated assignments for console output, telemetry links, and GPS receivers.
 *          Consult platform documentation for physical pin assignments and capabilities.
 * 
 * @warning The HAL is not inherently thread-safe. While individual drivers may implement
 *          thread-safe operations, concurrent access to HAL members requires appropriate
 *          synchronization mechanisms. Use driver-specific locking where available or
 *          external synchronization for multi-threaded access patterns.
 * 
 * @warning Real-time constraints must be respected when accessing HAL interfaces from
 *          time-critical contexts. Some drivers may block or introduce variable latency
 *          depending on platform implementation and hardware characteristics.
 * 
 * @warning Driver initialization order dependencies exist between certain peripheral types.
 *          Platform implementations must ensure proper initialization sequencing to avoid
 *          resource conflicts or initialization failures.
 * 
 * Source: libraries/AP_HAL/HAL.h
 */
class AP_HAL::HAL {
public:
    /**
     * @brief Constructs the Hardware Abstraction Layer with all required peripheral driver instances
     * 
     * @details Initializes the HAL singleton with platform-specific driver implementations for all
     *          supported hardware interfaces. This constructor aggregates individual driver instances
     *          into a unified interface while maintaining direct access to each peripheral type.
     *          The constructor performs driver instance aggregation and calls AP_HAL::init() to
     *          complete platform-specific initialization sequences.
     * 
     * @param _serial0      UART driver for primary console output and debug communication
     * @param _serial1      UART driver for primary telemetry link (TELEM1)
     * @param _serial2      UART driver for secondary telemetry link (TELEM2)
     * @param _serial3      UART driver for primary GPS receiver interface
     * @param _serial4      UART driver for secondary GPS receiver for redundancy
     * @param _serial5      UART driver for auxiliary communication (EXTRA1)
     * @param _serial6      UART driver for auxiliary communication (EXTRA2)
     * @param _serial7      UART driver for auxiliary communication (EXTRA3)
     * @param _serial8      UART driver for auxiliary communication (EXTRA4)
     * @param _serial9      UART driver for auxiliary communication (EXTRA5)
     * @param _i2c_mgr      I2C device manager for sensor bus communication and device enumeration
     * @param _spi          SPI device manager for high-speed peripheral communication
     * @param _wspi         Winbond SPI device manager for specialized flash memory interfaces
     * @param _analogin     Analog input interface for ADC voltage measurements and sensor readings
     * @param _storage      Non-volatile storage interface for parameter and mission data persistence
     * @param _console      Dedicated console UART driver for system output and debugging
     * @param _gpio         General-purpose I/O interface for digital pin control and monitoring
     * @param _rcin         RC input interface for manual control signal reception and decoding
     * @param _rcout        RC output interface for servo and motor control signal generation
     * @param _scheduler    Real-time task scheduler for deterministic control loop execution
     * @param _util         Utility interface for platform-specific system services and helpers
     * @param _opticalflow  Optical flow sensor interface for velocity estimation and position control
     * @param _flash        Flash memory interface for high-capacity data storage and logging
     * @param _simstate     Simulator state interface for SITL environment integration (conditional)
     * @param _dsp          Digital signal processing interface for advanced filtering operations (conditional)
     * @param _can_ifaces   Array of CAN bus interfaces for advanced peripheral communication (conditional)
     * 
     * @note All driver pointers must be valid and point to properly initialized driver instances.
     *       Null pointers will result in undefined behavior during hardware operations.
     * 
     * @note The constructor automatically calls AP_HAL::init() to complete platform-specific
     *       initialization. Platform implementations should ensure all drivers are ready
     *       for operation before HAL instantiation.
     * 
     * @warning Driver instances must remain valid for the entire HAL lifetime. Destroying
     *          driver instances while the HAL is active will result in undefined behavior.
     */
    HAL(AP_HAL::UARTDriver* _serial0, // console
        AP_HAL::UARTDriver* _serial1, // telem1
        AP_HAL::UARTDriver* _serial2, // telem2
        AP_HAL::UARTDriver* _serial3, // 1st GPS
        AP_HAL::UARTDriver* _serial4, // 2nd GPS
        AP_HAL::UARTDriver* _serial5, // extra1
        AP_HAL::UARTDriver* _serial6, // extra2
        AP_HAL::UARTDriver* _serial7, // extra3
        AP_HAL::UARTDriver* _serial8, // extra4
        AP_HAL::UARTDriver* _serial9, // extra5
        AP_HAL::I2CDeviceManager* _i2c_mgr,
        AP_HAL::SPIDeviceManager* _spi,
        AP_HAL::WSPIDeviceManager* _wspi,
        AP_HAL::AnalogIn*   _analogin,
        AP_HAL::Storage*    _storage,
        AP_HAL::UARTDriver* _console,
        AP_HAL::GPIO*       _gpio,
        AP_HAL::RCInput*    _rcin,
        AP_HAL::RCOutput*   _rcout,
        AP_HAL::Scheduler*  _scheduler,
        AP_HAL::Util*       _util,
        AP_HAL::OpticalFlow*_opticalflow,
        AP_HAL::Flash*      _flash,
#if AP_SIM_ENABLED && CONFIG_HAL_BOARD != HAL_BOARD_SITL
        class AP_HAL::SIMState*   _simstate,
#endif
#if HAL_WITH_DSP
        AP_HAL::DSP*        _dsp,
#endif
#if HAL_NUM_CAN_IFACES > 0
        AP_HAL::CANIface* _can_ifaces[HAL_NUM_CAN_IFACES])
#else
        AP_HAL::CANIface** _can_ifaces)
#endif
        :
        i2c_mgr(_i2c_mgr),
        spi(_spi),
        wspi(_wspi),
        analogin(_analogin),
        storage(_storage),
        console(_console),
        gpio(_gpio),
        rcin(_rcin),
        rcout(_rcout),
        scheduler(_scheduler),
        util(_util),
        opticalflow(_opticalflow),
        flash(_flash),
#if HAL_WITH_DSP
        dsp(_dsp),
#endif
        serial_array{
            _serial0,
            _serial1,
            _serial2,
            _serial3,
            _serial4,
            _serial5,
            _serial6,
            _serial7,
            _serial8,
            _serial9}
#if AP_SIM_ENABLED && CONFIG_HAL_BOARD != HAL_BOARD_SITL
            ,simstate(_simstate)
#endif
    {
#if HAL_NUM_CAN_IFACES > 0
        if (_can_ifaces == nullptr) {
            for (uint8_t i = 0; i < HAL_NUM_CAN_IFACES; i++)
                can[i] = nullptr;
        } else {
            for (uint8_t i = 0; i < HAL_NUM_CAN_IFACES; i++)
                can[i] = _can_ifaces[i];
        }
#endif

        AP_HAL::init();
    }

    /**
     * @brief Abstract interface defining application lifecycle callbacks for vehicle initialization and main loop execution
     * 
     * @details The Callbacks interface provides the fundamental structure for ArduPilot application
     *          execution, defining the two-phase initialization and continuous operation pattern
     *          used across all vehicle types. Platform-specific HAL implementations use this
     *          interface to invoke application code at appropriate execution stages while
     *          maintaining platform independence.
     * 
     * @note Implementations must ensure setup() completes before any loop() invocations.
     *       The setup() method typically performs sensor initialization, parameter loading,
     *       and subsystem configuration that must occur before normal vehicle operation.
     */
    struct Callbacks {
        /**
         * @brief One-time application initialization callback executed during system startup
         * 
         * @details This method is called exactly once during system initialization to perform
         *          all application-specific setup operations including sensor calibration,
         *          parameter loading, subsystem initialization, and pre-flight checks.
         *          The setup phase must complete successfully before the main loop begins.
         */
        virtual void setup() = 0;
        
        /**
         * @brief Main application loop callback executed continuously during normal operation
         * 
         * @details This method implements the primary vehicle control loop and is called
         *          continuously at the platform's main loop frequency. The loop contains
         *          sensor reading, state estimation, control computation, and actuator output
         *          operations that maintain vehicle stability and execute mission objectives.
         */
        virtual void loop() = 0;
    };

    /**
     * @brief Function-pointer based implementation of the Callbacks interface for C-style callback integration
     * 
     * @details FunCallbacks provides a bridge between the C++ callback interface and traditional
     *          C-style function pointers, enabling integration with legacy code or simplified
     *          callback registration. This adapter maintains the same execution semantics as
     *          the abstract Callbacks interface while supporting function pointer parameters.
     */
    struct FunCallbacks : public Callbacks {
        /**
         * @brief Constructs function callback adapter with setup and loop function pointers
         * 
         * @param setup_fun Function pointer for one-time initialization operations
         * @param loop_fun  Function pointer for continuous main loop execution
         */
        FunCallbacks(void (*setup_fun)(void), void (*loop_fun)(void));

        void setup() override { _setup(); }
        void loop() override { _loop(); }

    private:
        void (*_setup)(void);
        void (*_loop)(void);
    };

    /**
     * @brief Platform-specific main execution entry point managing application lifecycle and system integration
     * 
     * @details The run() method serves as the primary execution entry point for ArduPilot applications,
     *          implementing platform-specific initialization sequences, main loop scheduling, and
     *          system integration patterns. This pure virtual method must be implemented by each
     *          platform-specific HAL to provide appropriate execution context, resource management,
     *          and real-time scheduling characteristics for the target hardware environment.
     * 
     *          **Execution Flow Requirements:**
     *          1. Platform-specific system initialization (hardware setup, interrupt configuration)
     *          2. HAL subsystem initialization and driver validation
     *          3. Single invocation of callbacks->setup() for application initialization
     *          4. Continuous invocation of callbacks->loop() at platform-appropriate frequencies
     *          5. Platform-specific error handling and recovery mechanisms
     * 
     *          **Platform Implementation Responsibilities:**
     *          - **ChibiOS Platform**: Thread creation, priority assignment, and RTOS integration
     *          - **Linux Platform**: Signal handling, process management, and timing precision
     *          - **SITL Platform**: Simulation integration, time scaling, and virtual hardware
     *          - **Windows/macOS**: Console management, timing accuracy, and resource cleanup
     * 
     *          **Real-time Scheduling Constraints:**
     *          The main loop frequency directly impacts vehicle control stability and must maintain
     *          consistent timing characteristics. Target loop rates vary by platform capability:
     *          - Embedded platforms: 400-1000Hz for basic control, up to 8kHz for advanced control
     *          - Linux platforms: 400-1000Hz with kernel scheduling dependencies
     *          - Simulation platforms: Variable rates supporting time scaling and debugging
     * 
     * @param argc      Command-line argument count for application configuration and debugging
     * @param argv      Command-line argument vector containing configuration parameters and options
     * @param callbacks Application callback interface providing setup() and loop() implementations
     * 
     * @note This method typically does not return during normal operation and runs continuously
     *       until system shutdown or fatal error conditions. Platform implementations should
     *       include appropriate cleanup mechanisms for graceful shutdown scenarios.
     * 
     * @note Command-line arguments provide platform-specific configuration options including
     *       simulation parameters, debug modes, hardware overrides, and diagnostic features.
     *       Consult platform documentation for supported argument formats and meanings.
     * 
     * @warning Platform implementations must ensure callbacks->setup() executes exactly once
     *          and completes successfully before any callbacks->loop() invocations. Failure
     *          to observe this requirement will result in undefined vehicle behavior.
     * 
     * @warning The run() method operates in a privileged execution context and must handle
     *          all error conditions gracefully. Unhandled exceptions or crashes in this
     *          context may result in vehicle loss or safety hazards.
     */
    virtual void run(int argc, char * const argv[], Callbacks* callbacks) const = 0;

public:
    /**
     * @brief I2C device manager providing centralized access to I2C bus interfaces and device enumeration
     * 
     * @details Manages multiple I2C bus instances with device discovery, address management,
     *          and bus arbitration for sensor communication. Supports sensor auto-detection,
     *          address conflict resolution, and hot-plug device management across platforms.
     *          Critical for IMU, compass, barometer, and external sensor integration.
     * 
     * @note Requires platform-specific I2C bus initialization before device operations.
     *       Bus speeds and pull-up configurations are platform-dependent.
     */
    AP_HAL::I2CDeviceManager* i2c_mgr;
    
    /**
     * @brief SPI device manager providing high-speed serial peripheral interface management
     * 
     * @details Coordinates access to SPI bus interfaces for high-bandwidth sensor communication
     *          including IMU sensors, external flash memory, and specialized peripherals.
     *          Manages chip select signals, bus arbitration, and DMA operations for optimal
     *          performance in real-time control applications.
     * 
     * @note SPI operations may block other bus users during transaction execution.
     *       Device initialization order affects bus sharing and performance.
     */
    AP_HAL::SPIDeviceManager* spi;
    
    /**
     * @brief Winbond SPI device manager for specialized flash memory interface operations
     * 
     * @details Provides dedicated interface for Winbond SPI flash memory devices commonly
     *          used for high-capacity data logging and firmware storage. Implements
     *          wear leveling, bad block management, and optimized read/write operations
     *          for embedded flash memory characteristics.
     * 
     * @note WSPI interface availability depends on platform flash memory configuration.
     *       May be nullptr on platforms without dedicated flash memory support.
     */
    AP_HAL::WSPIDeviceManager* wspi;
    
    /**
     * @brief Analog input interface for ADC voltage measurements and sensor signal acquisition
     * 
     * @details Abstracts platform-specific ADC hardware for battery voltage monitoring,
     *          current sensing, airspeed measurement, and auxiliary analog sensors.
     *          Provides calibrated voltage readings with configurable reference voltages
     *          and measurement averaging for stable control system inputs.
     * 
     * @note ADC reference voltages and resolution vary by platform hardware design.
     *       Calibration parameters must be configured for accurate measurements.
     */
    AP_HAL::AnalogIn*   analogin;
    
    /**
     * @brief Non-volatile storage interface for persistent parameter and configuration data
     * 
     * @details Provides block-based access to EEPROM, flash memory, or file-based storage
     *          for vehicle parameters, mission waypoints, calibration data, and system
     *          configuration. Implements atomic write operations, wear leveling, and
     *          corruption detection essential for flight safety and system reliability.
     * 
     * @note Storage corruption can result in parameter loss and vehicle instability.
     *       Regular parameter backups are recommended for critical configurations.
     */
    AP_HAL::Storage*    storage;
    
    /**
     * @brief Dedicated console UART driver for system debug output and user interaction
     * 
     * @details Provides dedicated serial interface for console output, debug messages,
     *          and command-line interaction during development and troubleshooting.
     *          Typically operates at fixed baud rates with buffered output to prevent
     *          real-time control loop interference.
     * 
     * @note Console output may impact real-time performance during high-rate debug output.
     *       Production systems should minimize console usage during flight operations.
     */
    AP_HAL::UARTDriver* console;
    
    /**
     * @brief General-purpose I/O interface for digital pin control and signal monitoring
     * 
     * @details Manages digital I/O pins for LED indicators, relay control, sensor enable
     *          signals, and auxiliary device interfaces. Supports both input and output
     *          operations with interrupt capability for time-sensitive signal detection
     *          and external event processing.
     * 
     * @note GPIO pin assignments are platform-specific and may conflict with other
     *       peripheral functions. Consult hardware documentation for pin availability.
     */
    AP_HAL::GPIO*       gpio;
    
    /**
     * @brief RC input interface for manual control signal reception and decoding
     * 
     * @details Handles radio control receiver input signal processing including PPM,
     *          SBUS, DSM, and other RC protocols. Provides stick position decoding,
     *          switch state monitoring, and signal quality assessment for manual
     *          flight control and mode switching operations.
     * 
     * @note RC signal loss detection is critical for failsafe operation. Signal
     *       quality monitoring prevents erratic control inputs during poor reception.
     */
    AP_HAL::RCInput*    rcin;
    
    /**
     * @brief RC output interface for servo and motor control signal generation
     * 
     * @details Generates PWM, DShot, and other control signals for servo actuators,
     *          electronic speed controllers (ESCs), and auxiliary devices. Supports
     *          multiple output protocols with configurable update rates, signal ranges,
     *          and failsafe positions for precise vehicle control.
     * 
     * @note Output signal timing directly affects actuator response and vehicle
     *       control authority. Incorrect timing may cause servo damage or control instability.
     */
    AP_HAL::RCOutput*   rcout;
    
    /**
     * @brief Real-time task scheduler for deterministic control loop execution and timing management
     * 
     * @details Provides priority-based task scheduling with microsecond timing precision
     *          for control loops, sensor reading, navigation updates, and communication
     *          tasks. Manages interrupt priorities, task preemption, and execution time
     *          monitoring essential for real-time autonomous vehicle control.
     * 
     * @note Scheduler timing accuracy directly impacts control system stability.
     *       Task overruns and timing jitter can cause vehicle instability or crashes.
     */
    AP_HAL::Scheduler*  scheduler;
    
    /**
     * @brief Platform utility interface for system services and platform-specific operations
     * 
     * @details Provides access to platform-specific services including memory management,
     *          timing functions, system information, and hardware-specific utilities.
     *          Enables platform-independent access to system resources while maintaining
     *          optimal performance characteristics for each target environment.
     * 
     * @note Utility functions may have platform-specific behavior and performance
     *       characteristics. Consult platform documentation for implementation details.
     */
    AP_HAL::Util        *util;
    
    /**
     * @brief Optical flow sensor interface for velocity estimation and position control
     * 
     * @details Integrates optical flow sensors for ground velocity measurement and
     *          position estimation in GPS-denied environments. Provides pixel flow
     *          measurements, integration time data, and quality metrics for navigation
     *          algorithms and precision positioning applications.
     * 
     * @note Optical flow accuracy depends on surface texture, lighting conditions,
     *       and sensor height. May be nullptr on platforms without optical flow support.
     */
    AP_HAL::OpticalFlow *opticalflow;
    
    /**
     * @brief Flash memory interface for high-capacity data storage and logging operations
     * 
     * @details Provides access to large-capacity flash memory for flight data logging,
     *          firmware storage, and bulk data operations. Implements wear leveling,
     *          bad block management, and high-speed data transfer optimized for
     *          continuous logging during extended flight operations.
     * 
     * @note Flash memory endurance is limited by write cycles. Logging rates should
     *       be balanced against storage lifetime requirements for operational use.
     */
    AP_HAL::Flash       *flash;
    
    /**
     * @brief Digital signal processing interface for advanced filtering and computational operations
     * 
     * @details Provides hardware-accelerated DSP operations for sensor filtering,
     *          frequency analysis, and computationally intensive algorithms. Enables
     *          advanced control algorithms and signal processing while maintaining
     *          real-time performance requirements.
     * 
     * @note DSP acceleration availability depends on platform hardware capabilities.
     *       May be nullptr on platforms without dedicated DSP hardware support.
     */
    AP_HAL::DSP         *dsp;
    
#if HAL_NUM_CAN_IFACES > 0
    /**
     * @brief Array of CAN bus interfaces for advanced peripheral communication and networking
     * 
     * @details Provides access to Controller Area Network (CAN) interfaces for
     *          DroneCAN/UAVCAN communication with intelligent peripherals including
     *          ESCs, GPS receivers, sensors, and actuators. Supports redundant CAN
     *          networks, automatic device discovery, and distributed system architectures.
     * 
     * @note CAN interface count is platform-dependent and configured at compile time.
     *       Not all array elements may be available on every platform configuration.
     */
    AP_HAL::CANIface* can[HAL_NUM_CAN_IFACES];
#else
    /**
     * @brief Dynamic CAN interface array pointer for platforms with runtime CAN configuration
     * 
     * @details Points to dynamically allocated array of CAN interfaces for platforms
     *          supporting runtime CAN bus configuration. Interface availability depends
     *          on hardware detection and platform-specific initialization sequences.
     * 
     * @note May be nullptr if no CAN interfaces are available or configured.
     *       Check for null before accessing CAN interface functionality.
     */
    AP_HAL::CANIface** can;
#endif

    /**
     * @brief Access serial ports using SERIALn_ parameter numbering convention
     * 
     * @details Provides indexed access to UART drivers using the standard ArduPilot
     *          SERIALn_ parameter numbering (SERIAL0 through SERIAL9). This method
     *          enables dynamic serial port access based on parameter configuration
     *          while maintaining consistent port identification across platforms.
     * 
     * @param sernum Serial port number (0-9) corresponding to SERIALn_ parameters
     * @return UARTDriver* Pointer to requested UART driver or nullptr if invalid
     * 
     * @note Serial port assignments follow standard ArduPilot conventions:
     *       SERIAL0: Primary console and USB connection
     *       SERIAL1: Primary telemetry link (TELEM1)
     *       SERIAL2: Secondary telemetry link (TELEM2)  
     *       SERIAL3: Primary GPS receiver
     *       SERIAL4: Secondary GPS receiver
     *       SERIAL5-SERIAL9: Auxiliary ports for user configuration
     * 
     * @warning Always check return value for nullptr before use. Invalid port
     *          numbers or unconfigured ports will return nullptr.
     */
    UARTDriver* serial(uint8_t sernum) const;

    /**
     * @brief Total number of available serial ports in the HAL interface
     * 
     * @details Compile-time constant defining the maximum number of serial ports
     *          supported by the HAL abstraction. Used for array bounds checking
     *          and port enumeration operations across all platform implementations.
     */
    static constexpr uint8_t num_serial = 10;

private:
    /**
     * @brief Internal array storing UART drivers in SERIALn_ parameter order for indexed access
     * 
     * @details Private storage array maintaining UART driver pointers in standard
     *          SERIALn_ parameter order (SERIAL0 through SERIAL9). This array enables
     *          the serial() method to provide consistent indexed access while
     *          maintaining the driver instance aggregation pattern used throughout the HAL.
     * 
     * @note Array elements correspond directly to SERIALn_ parameter indices.
     *       Unused serial ports may contain nullptr values on some platforms.
     */
    AP_HAL::UARTDriver* serial_array[num_serial];

public:
#if AP_SIM_ENABLED && CONFIG_HAL_BOARD != HAL_BOARD_SITL
    /**
     * @brief Simulator state interface for SITL environment integration and state management
     * 
     * @details Provides access to simulation-specific state information and control
     *          interfaces when running in Software-In-The-Loop (SITL) mode. Enables
     *          vehicle physics simulation, sensor simulation, and environment modeling
     *          for development, testing, and training applications.
     * 
     * @note Only available when AP_SIM_ENABLED is defined and not running on actual SITL board.
     *       This interface bridges between the autopilot code and external simulation engines.
     * 
     * @warning Simulation state interface behavior differs significantly from hardware
     *          implementations. Code accessing simstate should verify simulation context.
     */
    AP_HAL::SIMState *simstate;
#endif

/**
 * @brief Development printf macro for console output with conditional compilation support
 * 
 * @details Provides a convenient macro for console output that automatically routes
 *          to the HAL console interface when available. The macro is conditionally
 *          compiled based on HAL_CONSOLE_DISABLED to allow console functionality
 *          to be removed entirely on resource-constrained platforms or production
 *          builds where console output is not desired.
 * 
 * @param fmt Format string compatible with standard printf format specifiers
 * @param args Variable arguments corresponding to format string placeholders
 * 
 * @note When HAL_CONSOLE_DISABLED is defined, this macro expands to nothing,
 *       completely removing console output from the compiled code without
 *       requiring conditional compilation in calling code.
 * 
 * @warning Console output during real-time operations may impact control loop
 *          timing and should be used judiciously in time-critical code paths.
 * 
 * @example Basic usage for debug output:
 * @code
 * DEV_PRINTF("GPS fix: %d satellites, HDOP: %.2f\n", num_sats, hdop);
 * @endcode
 */
#ifndef HAL_CONSOLE_DISABLED
# define DEV_PRINTF(fmt, args ...)  do { hal.console->printf(fmt, ## args); } while(0)
#else
# define DEV_PRINTF(fmt, args ...)
#endif

};

/**
 * @brief Inline implementation of serial port access method with bounds checking
 * 
 * @details Provides efficient indexed access to UART drivers with automatic bounds
 *          checking to prevent array overflow conditions. The inline implementation
 *          ensures optimal performance for frequent serial port access operations
 *          while maintaining safety through parameter validation.
 * 
 * @param sernum Serial port index (0-9) corresponding to SERIALn_ parameters
 * @return UARTDriver* Valid driver pointer or nullptr for invalid indices
 * 
 * @note Bounds checking prevents undefined behavior when invalid port numbers
 *       are requested, ensuring graceful degradation rather than crashes.
 */
inline AP_HAL::UARTDriver* AP_HAL::HAL::serial(uint8_t sernum) const
{
    if (sernum >= ARRAY_SIZE(serial_array)) {
        return nullptr;
    }
    return serial_array[sernum];
}
