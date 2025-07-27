/*
 * Copyright (C) 2015-2016  Intel Corporation. All rights reserved.
 *
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include <inttypes.h>

#include "AP_HAL_Namespace.h"
#include "Device.h"
#include "utility/OwnPtr.h"

/**
 * @file I2CDevice.h
 * @brief I2C device abstraction layer for ArduPilot Hardware Abstraction Layer
 * 
 * @details This file provides the I2C device abstraction interfaces that enable 
 *          platform-independent I2C communication throughout ArduPilot's sensor and
 *          peripheral ecosystem. The abstraction supports multiple hardware platforms
 *          including ChibiOS/STM32 embedded systems, Linux-based companion computers,
 *          ESP32 microcontrollers, and SITL simulation environments.
 *
 *          The I2C abstraction layer provides:
 *          - **Hardware Independence**: Single driver interface across diverse platforms
 *          - **Bus Management**: Multi-bus support with configurable speeds and timeouts
 *          - **Device Factory**: Automatic device instantiation with memory management
 *          - **Semaphore Integration**: Thread-safe bus access for multi-device scenarios
 *          - **Address Management**: 7-bit I2C addressing with conflict detection
 *          - **Error Handling**: Comprehensive timeout and error recovery mechanisms
 *          - **Performance Optimization**: Configurable bus speeds from 100kHz to 1MHz+
 *          - **Register Operations**: High-level register access with integrity checking
 *
 * @note    I2C communication operates at standard rates of 100kHz (SPEED_LOW) and 
 *          400kHz (SPEED_HIGH) by default, with platform-specific extensions supporting
 *          higher speeds where hardware permits. All operations include built-in
 *          timeout protection to prevent system lockups.
 *
 * @warning I2C bus sharing requires careful semaphore management to prevent conflicts
 *          between multiple devices or threads accessing the same physical bus. Always
 *          use the provided semaphore mechanisms or periodic callbacks for thread-safe
 *          device access in multi-threaded environments.
 *
 * @see     Device.h for base device abstraction and common functionality
 * @see     SPIDevice.h for SPI-specific device abstraction
 * @see     AP_HAL::Semaphore for bus synchronization mechanisms
 * 
 * Source: libraries/AP_HAL/I2CDevice.h
 */

namespace AP_HAL {

/**
 * @brief I2C device abstraction providing platform-independent I2C sensor communication
 * 
 * @details The I2CDevice class extends the base Device abstraction to provide I2C-specific
 *          communication capabilities for sensors, actuators, and peripheral devices connected
 *          via Inter-Integrated Circuit (I2C) bus. This abstraction enables a single device
 *          driver implementation to operate across multiple hardware platforms while maintaining
 *          optimal performance and reliability characteristics.
 *
 *          **I2C Bus Characteristics:**
 *          - **Two-Wire Protocol**: Clock (SCL) and data (SDA) lines with open-drain signaling
 *          - **7-bit Addressing**: Standard I2C addressing scheme supporting 128 device addresses
 *          - **Multi-Master Capable**: Support for multiple bus masters with arbitration
 *          - **Configurable Speed**: Standard (100kHz), Fast (400kHz), and Fast+ (1MHz) modes
 *          - **Built-in Error Detection**: Hardware-level acknowledgment and timeout protection
 *
 *          **ArduPilot Integration Features:**
 *          - **Semaphore-Based Synchronization**: Thread-safe bus access for multi-device scenarios
 *          - **Periodic Callback Support**: Automated sensor polling with deterministic timing
 *          - **Register Integrity Checking**: Automatic validation of critical device registers
 *          - **Split Transfer Support**: Separate send/receive phases for complex device protocols
 *          - **Multiple Register Access**: Optimized multi-register read operations with auto-increment
 *          - **Timeout Protection**: Configurable timeouts preventing system lockups from failed devices
 *
 *          **Typical Usage Pattern:**
 *          ```cpp
 *          // Device initialization in sensor driver
 *          auto dev = hal.i2c_mgr->get_device(1, 0x68, 400000); // Bus 1, address 0x68, 400kHz
 *          if (!dev) { return false; }
 *          
 *          // Configure for periodic sensor reading
 *          dev->register_periodic_callback(1000, // 1ms period
 *              FUNCTOR_BIND_MEMBER(&MyDriver::_timer, void));
 *              
 *          // Register-based device configuration
 *          if (!dev->write_register(REG_CONFIG, 0x80)) { return false; }
 *          ```
 *
 * @note    I2CDevice instances are typically created through the I2CDeviceManager factory
 *          rather than direct construction. The factory ensures proper platform-specific
 *          initialization and resource allocation for optimal performance on each hardware target.
 *
 * @warning I2C devices on the same physical bus share electrical connections and must coordinate
 *          access through semaphore mechanisms. Simultaneous access attempts can cause bus conflicts,
 *          communication errors, or permanent bus lockup requiring hardware reset.
 *
 * @see     I2CDeviceManager for device creation and bus management
 * @see     Device for common device abstraction methods and concepts
 * @see     libraries/AP_HAL/examples/ for complete I2C device driver examples
 * 
 * Source: libraries/AP_HAL/I2CDevice.h:28-69
 */
class I2CDevice : public Device {
public:
    /**
     * @brief Construct an I2C device with bus type identification
     * 
     * @details Initializes the I2C device abstraction by configuring the base Device
     *          with I2C bus type identification. This constructor sets up the basic
     *          device identification structure but does not establish hardware communication.
     *          Actual I2C bus initialization and device addressing configuration occurs
     *          in platform-specific derived classes during device factory instantiation.
     * 
     * @note    Direct construction of I2CDevice instances is not recommended for application
     *          code. Use the I2CDeviceManager factory methods to ensure proper platform-specific
     *          initialization, hardware resource allocation, and bus configuration.
     * 
     * @see     I2CDeviceManager::get_device() for proper device instantiation
     * @see     Device::Device(BusType) for base device initialization
     */
    I2CDevice() : Device(BUS_TYPE_I2C) { }

    /**
     * @brief Virtual destructor ensuring proper cleanup of I2C device resources
     * 
     * @details Provides proper cleanup for derived I2C device implementations by enabling
     *          polymorphic destruction through base class pointers. Platform-specific
     *          implementations use this to release hardware resources, unregister callbacks,
     *          and clean up any allocated memory or system resources.
     * 
     * @note    The base Device destructor handles cleanup of checked registers and other
     *          common resources. Platform-specific destructors handle I2C hardware cleanup
     *          including bus resource deallocation and semaphore management.
     * 
     * @warning Device destruction should not occur while periodic callbacks are active
     *          or bus operations are in progress. Ensure proper shutdown sequence to
     *          avoid resource leaks or bus instability.
     */
    virtual ~I2CDevice() { }

    /* Device implementation */

    /**
     * @brief Configure I2C bus communication speed for subsequent transfers
     * 
     * @details Sets the I2C bus clock frequency for all subsequent communication with this
     *          device. The actual speed achieved depends on hardware capabilities, bus loading,
     *          and signal integrity requirements. On shared I2C buses, speed changes may affect
     *          all devices connected to the same physical bus, depending on the hardware
     *          implementation and platform-specific behavior.
     *
     *          **Standard I2C Speed Modes:**
     *          - **SPEED_LOW**: Standard mode (~100kHz) - Maximum reliability, longer cables
     *          - **SPEED_HIGH**: Fast mode (~400kHz) - Standard high-performance operation
     *          - **Platform Extensions**: Some platforms support Fast+ mode (~1MHz) and higher speeds
     *
     *          **Speed Selection Considerations:**
     *          - **Signal Integrity**: Higher speeds require shorter cables and better routing
     *          - **EMC Compliance**: Lower speeds reduce electromagnetic emissions
     *          - **Device Compatibility**: Verify device specifications support selected speed
     *          - **Bus Loading**: Multiple devices may limit maximum achievable speed
     *
     * @param speed       Desired communication speed level (SPEED_HIGH or SPEED_LOW)
     * @return bool       True if speed was set successfully, false if speed change failed
     * 
     * @note    Speed changes may require bus re-initialization and could introduce brief
     *          communication interruptions. Some platforms implement speed changes at the
     *          next transfer operation rather than immediately.
     * 
     * @warning High-speed I2C operation may reduce noise immunity and require shorter
     *          cable lengths. Test thoroughly across operational temperature ranges and
     *          electromagnetic interference conditions to ensure reliable communication.
     * 
     * @see     Device::Speed enumeration for available speed levels
     * @see     Device::set_speed() for base implementation details
     */
    virtual bool set_speed(Device::Speed speed) override = 0;

    /**
     * @brief Perform I2C bus transaction with separate send and receive phases
     * 
     * @details Executes a complete I2C transaction consisting of an optional transmission
     *          phase followed by an optional reception phase. This method handles the
     *          low-level I2C protocol including START condition generation, device addressing,
     *          data transfer, acknowledgment handling, and STOP condition generation.
     *
     *          **I2C Transaction Sequence:**
     *          1. **START Condition**: Bus arbitration and start signal generation
     *          2. **Device Addressing**: 7-bit device address with write bit for send phase
     *          3. **Data Transmission**: Send send_len bytes from send buffer (if send_len > 0)
     *          4. **Repeated START**: Address device with read bit for receive phase (if recv_len > 0)
     *          5. **Data Reception**: Receive recv_len bytes into recv buffer
     *          6. **STOP Condition**: Bus release and transaction termination
     *
     *          **Transfer Mode Support:**
     *          - **Write-only**: send_len > 0, recv_len = 0, recv = nullptr
     *          - **Read-only**: send_len = 0, send = nullptr, recv_len > 0
     *          - **Write-then-read**: Both phases active (most common for register access)
     *          - **Zero-length**: Both lengths = 0 (bus availability test)
     *
     * @param send        Pointer to transmission buffer (nullptr if send_len == 0)
     * @param send_len    Number of bytes to transmit (0 for receive-only transfers)
     * @param recv        Pointer to reception buffer (nullptr if recv_len == 0)
     * @param recv_len    Number of bytes to receive (0 for transmit-only transfers)
     * @return bool       True on successful transfer, false on bus error, timeout, or NACK
     * 
     * @note    Transfer operations include built-in timeout protection typically ranging
     *          from 4-100ms depending on transfer size and platform configuration. Bus
     *          semaphore is automatically acquired and released during the transfer.
     * 
     * @warning Buffer pointers must remain valid for the entire transfer duration.
     *          Some implementations may use DMA, requiring buffers in DMA-accessible
     *          memory regions and cache coherency considerations.
     * 
     * @see     Device::transfer() for detailed transfer operation documentation
     * @see     read_registers_multiple() for optimized multi-register read operations
     */
    virtual bool transfer(const uint8_t *send, uint32_t send_len,
                          uint8_t *recv, uint32_t recv_len) override = 0;

    /**
     * @brief Read multiple consecutive registers with optimized multi-access operations
     * 
     * @details Performs optimized reading of consecutive register locations by leveraging
     *          I2C auto-increment addressing modes supported by many devices. This method
     *          can significantly reduce bus overhead compared to individual register reads
     *          by performing a single I2C transaction to read multiple register values
     *          sequentially, with the device automatically incrementing the register
     *          address for each subsequent byte.
     *
     *          **Operation Sequence:**
     *          - Single register address transmission to establish starting position
     *          - Continuous data reception for recv_len * times total bytes  
     *          - Device auto-increments register address between each recv_len block
     *          - Buffer advancement between each iteration for proper data organization
     *
     *          **Performance Benefits:**
     *          - **Reduced Bus Overhead**: Single addressing phase for multiple registers
     *          - **Lower Latency**: Eliminates repeated START/STOP conditions
     *          - **Improved Throughput**: Continuous data streaming without gaps
     *          - **Atomic Operations**: Complete register set read without interruption
     *
     *          **Typical Use Cases:**
     *          - **Sensor Data Buffers**: Reading accelerometer X/Y/Z data in single operation
     *          - **FIFO Data Retrieval**: Streaming data from device internal buffers
     *          - **Configuration Snapshots**: Reading complete configuration register sets
     *          - **Diagnostic Data**: Bulk reading of status and diagnostic registers
     *
     * @param first_reg   Starting register address for the multi-register read operation
     * @param recv        Buffer to receive register data (must be recv_len * times bytes)
     * @param recv_len    Number of bytes to read per iteration (typically register block size)
     * @param times       Number of read iterations (total bytes = recv_len * times)
     * @return bool       True on successful multi-register read, false on communication failure
     * 
     * @note    Not all I2C devices support auto-increment addressing. Verify device
     *          behavior before using this method, as some devices may return repeated
     *          values from the same register or undefined data for unsupported addressing.
     * 
     * @warning Buffer overflow protection is the caller's responsibility. Ensure recv
     *          buffer has at least recv_len * times bytes of available space to prevent
     *          memory corruption and system instability.
     * 
     * @see     Device::read_registers() for single-shot consecutive register reads
     * @see     transfer() for general-purpose I2C communication
     */
    virtual bool read_registers_multiple(uint8_t first_reg, uint8_t *recv,
                                         uint32_t recv_len, uint8_t times) = 0;

    /**
     * @brief Get the I2C bus semaphore for device synchronization and critical sections
     * 
     * @details Returns the semaphore object associated with this device's I2C bus, enabling
     *          explicit synchronization control during device initialization, configuration,
     *          and critical operation sequences. The semaphore provides mutual exclusion
     *          for I2C bus access, preventing conflicts between multiple threads, periodic
     *          callbacks, or concurrent device operations on the same physical bus.
     *
     *          **Synchronization Scenarios:**
     *          - **Device Initialization**: Multi-step configuration requiring atomic completion
     *          - **Critical Configuration**: Sensitive register sequences that must not be interrupted
     *          - **Diagnostic Operations**: Test sequences requiring exclusive bus access
     *          - **Manual Threading**: Custom threading patterns outside periodic callbacks
     *
     *          **Semaphore Usage Pattern:**
     *          ```cpp
     *          auto semaphore = dev->get_semaphore();
     *          if (semaphore->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
     *              // Perform critical I2C operations
     *              dev->write_register(REG_CONTROL, value1);
     *              dev->write_register(REG_CONFIG, value2);
     *              semaphore->give();
     *          }
     *          ```
     *
     * @return AP_HAL::Semaphore*   Pointer to I2C bus semaphore for synchronization control
     * 
     * @note    Semaphore usage is typically limited to device initialization and special
     *          operations. Normal device access should use periodic callbacks or other
     *          high-level methods that provide automatic semaphore management.
     * 
     * @warning Improper semaphore usage can cause deadlocks, bus starvation, or system
     *          performance degradation. Always ensure semaphores are released promptly,
     *          avoid nested locking, and never hold semaphores across blocking operations
     *          or extended computations that could impact other devices.
     * 
     * @see     Device::get_semaphore() for detailed semaphore usage guidelines
     * @see     register_periodic_callback() for automatic semaphore management
     */
    virtual Semaphore *get_semaphore() override = 0;

    /**
     * @brief Register periodic callback for automated I2C device operations
     * 
     * @details Registers a callback function to execute at regular intervals on a dedicated
     *          per-bus thread with the I2C bus semaphore automatically acquired. This enables
     *          continuous sensor polling, device monitoring, and maintenance operations without
     *          blocking main control loops or requiring explicit thread synchronization.
     *
     *          **Callback Execution Environment:**
     *          - **Dedicated Thread**: Executes on separate per-bus thread (not main thread)
     *          - **Automatic Semaphore**: Bus semaphore acquired before callback execution  
     *          - **Shared Thread Model**: All callbacks on same bus execute sequentially
     *          - **Self-Termination**: Callback can return false to unregister automatically
     *          - **Best-Effort Timing**: Period timing subject to system load and bus utilization
     *
     *          **Performance Considerations:**
     *          - **Bus Sharing**: Multiple devices on same bus share single callback thread
     *          - **Execution Order**: Callbacks execute in registration order within each period
     *          - **Jitter Tolerance**: Actual timing may vary due to bus contention and system load
     *          - **Priority**: Callback thread priority optimized for sensor data collection
     *
     * @param period_usec Period between callback executions in microseconds (minimum ~1000)
     * @param callback    Callback function to execute periodically with automatic bus access
     * @return PeriodicHandle  Handle for callback management operations, nullptr on registration failure
     * 
     * @note    After successful callback registration, avoid direct device method calls from
     *          other contexts unless the bus semaphore is explicitly acquired. The periodic
     *          callback thread becomes the primary context for device operations.
     * 
     * @warning Callback functions must complete quickly to avoid impacting other devices
     *          sharing the same I2C bus. Long-running operations in callbacks can cause
     *          timing violations, communication failures, and system performance degradation.
     * 
     * @see     Device::register_periodic_callback() for base implementation details
     * @see     adjust_periodic_callback() for runtime period modification
     */
    virtual Device::PeriodicHandle register_periodic_callback(
        uint32_t period_usec, Device::PeriodicCb) override = 0;

    /**
     * @brief Adjust the execution period of an existing periodic callback
     * 
     * @details Modifies the execution period of a previously registered I2C device callback,
     *          enabling dynamic adjustment of sensor polling rates, power management optimization,
     *          and adaptive performance tuning based on system conditions, operational modes,
     *          or sensor data characteristics. Period changes take effect immediately with
     *          timing recalculated from the moment this method is called.
     *
     *          **Dynamic Period Adjustment Scenarios:**
     *          - **Navigation Modes**: Higher rates during precision navigation, lower during cruise
     *          - **Power Management**: Reduced rates during battery conservation modes
     *          - **Adaptive Sampling**: Rates adjusted based on sensor data variation or noise
     *          - **System Load**: Period extension during high computational load periods
     *          - **Calibration Phases**: Temporary rate changes for sensor calibration procedures
     *
     * @param h           Handle returned by register_periodic_callback()
     * @param period_usec New period between callback executions in microseconds
     * @return bool       True if period was successfully adjusted, false on invalid handle or failure
     * 
     * @note    Period changes take effect at the next callback execution cycle. There may
     *          be a brief transition period where timing reflects the previous period
     *          before the new timing is fully established and stabilized.
     * 
     * @warning Extremely short periods may not be achievable due to I2C bus speed limitations,
     *          system timing constraints, and bus utilization by other devices. Verify actual
     *          execution timing matches requirements for time-critical sensor applications.
     * 
     * @see     Device::adjust_periodic_callback() for detailed period adjustment behavior
     * @see     register_periodic_callback() for initial callback registration
     */
    virtual bool adjust_periodic_callback(
        Device::PeriodicHandle h, uint32_t period_usec) override = 0;

    /**
     * @brief Configure I2C transfer splitting for devices requiring separate transaction phases
     * 
     * @details Forces I2C transfers to be split between send and receive phases with explicit
     *          STOP and START conditions between them, rather than using repeated START conditions
     *          for write-then-read operations. This accommodation enables continued use of standard
     *          read_* and transfer() methods with devices that have specific I2C protocol timing
     *          requirements or cannot properly handle repeated START conditions.
     *
     *          **Split Transfer Protocol Sequence:**
     *          - **Standard Mode**: WRITE data → Repeated START → READ data → STOP
     *          - **Split Mode**: WRITE data → STOP → START → READ data → STOP
     *
     *          **Device Compatibility Requirements:**
     *          - **Legacy I2C Devices**: Older devices that don't support repeated START
     *          - **Timing-Sensitive Devices**: Devices requiring specific inter-command delays
     *          - **Protocol Variations**: Non-standard I2C implementations with timing constraints
     *          - **Multi-Master Scenarios**: Environments where repeated START may cause issues
     *
     *          **Platform Behavior:**
     *          - **Always Split Platforms**: Some platforms implement transfers as split by default
     *          - **Configurable Platforms**: This method enables split mode on capable platforms
     *          - **Performance Impact**: Split transfers may have slightly higher bus overhead
     *
     * @param set         True to enable split transfers, false to use standard repeated START mode
     * 
     * @note    Split transfer mode is persistent for the device instance and affects all
     *          subsequent transfer operations. The setting does not affect platforms that
     *          always implement split transfers due to hardware limitations.
     * 
     * @warning Split transfers may introduce timing delays between write and read phases,
     *          potentially affecting time-sensitive device operations. Some devices may
     *          reset internal state between STOP and START conditions, altering expected behavior.
     * 
     * @see     transfer() for standard I2C transfer operations
     * @see     Device::transfer() for base transfer implementation details
     */
    virtual void set_split_transfers(bool set) {};
};

/**
 * @brief I2C device factory and bus management interface providing platform-independent device creation
 * 
 * @details The I2CDeviceManager serves as the central factory and configuration interface for
 *          I2C device creation and bus management across ArduPilot's diverse hardware platforms.
 *          It implements the factory design pattern to create platform-specific I2CDevice instances
 *          while providing a unified interface for device instantiation, bus discovery, and
 *          hardware resource management.
 *
 *          **Factory Pattern Implementation:**
 *          - **Abstract Factory**: Provides uniform device creation interface across platforms
 *          - **Platform Abstraction**: Hides hardware-specific initialization complexity
 *          - **Resource Management**: Handles platform-specific bus allocation and configuration
 *          - **Memory Management**: Integrates with ArduPilot's OwnPtr system for automatic cleanup
 *          - **Configuration Validation**: Ensures bus/address combinations are valid and available
 *
 *          **Multi-Platform Support:**
 *          - **ChibiOS/STM32**: Hardware I2C peripherals with DMA acceleration
 *          - **Linux**: I2C device file interface (/dev/i2c-N) with ioctl control
 *          - **ESP32**: ESP-IDF I2C driver integration with FreeRTOS
 *          - **SITL**: Software simulation with configurable device behavior
 *
 *          **Bus Management Features:**
 *          - **Bus Discovery**: Automatic detection of available I2C bus instances
 *          - **Internal/External Classification**: Distinction between onboard and expansion buses
 *          - **Speed Configuration**: Per-device bus speed optimization (100kHz-1MHz+)
 *          - **Timeout Management**: Configurable communication timeouts for different device types
 *          - **SMBus Support**: System Management Bus protocol extensions where supported
 *
 *          **Typical Usage Pattern:**
 *          ```cpp
 *          // Modern approach with raw pointer management
 *          auto dev = hal.i2c_mgr->get_device_ptr(1, 0x68, 400000, false, 4);
 *          if (!dev) { return false; }
 *          
 *          // Legacy approach with OwnPtr automatic cleanup (being phased out)
 *          auto dev = hal.i2c_mgr->get_device(1, 0x68, 400000);
 *          if (!dev) { return false; }
 *          ```
 *
 * @note    Device creation is lightweight and typically occurs during sensor driver initialization.
 *          The factory validates bus availability and address conflicts before creating device
 *          instances, ensuring consistent behavior across different hardware configurations.
 *
 * @warning Multiple device instances for the same bus/address combination may cause conflicts
 *          and unpredictable behavior. The factory does not prevent duplicate device creation,
 *          relying on driver implementors to maintain proper device uniqueness and resource sharing.
 *
 * @see     I2CDevice for device interface and usage patterns
 * @see     AP_HAL::OwnPtr for memory management and automatic cleanup
 * @see     HAL_I2CDeviceManager platform-specific implementations
 * 
 * Source: libraries/AP_HAL/I2CDevice.h:71-102
 */
class I2CDeviceManager {
public:
    /**
     * @brief Create a new I2C device instance with manual lifetime management
     * 
     * @details Creates a platform-specific I2CDevice instance configured for the specified
     *          bus, device address, and communication parameters. This is the primary device
     *          creation method providing maximum flexibility and performance by allowing
     *          manual lifetime management without the overhead of smart pointer abstractions.
     *
     *          **Device Configuration Process:**
     *          1. **Bus Validation**: Verify bus number exists and is accessible
     *          2. **Address Validation**: Ensure 7-bit I2C address is valid (0x08-0x77 range)
     *          3. **Platform Initialization**: Create platform-specific device implementation
     *          4. **Speed Configuration**: Set initial bus clock frequency
     *          5. **Timeout Configuration**: Set communication timeout parameters
     *          6. **SMBus Setup**: Configure SMBus extensions if requested and supported
     *
     *          **Bus Clock Frequency Guidelines:**
     *          - **100kHz**: Maximum compatibility, noise immunity, long cables
     *          - **400kHz**: Standard high-performance operation (recommended default)
     *          - **1MHz+**: Fast+ mode for high-performance sensors (platform dependent)
     *          - **Custom**: Device-specific optimized frequencies
     *
     *          **SMBus Extensions:**
     *          - **Packet Error Checking (PEC)**: CRC-8 error detection for critical data
     *          - **Alert Response**: Interrupt-driven device status monitoring
     *          - **Host Notify**: Device-initiated communication for events
     *
     * @param bus         I2C bus number (0-31 range, platform-specific availability)
     * @param address     7-bit I2C device address (0x08-0x77 valid range, excluding reserved addresses)
     * @param bus_clock   Bus clock frequency in Hz (default: 400000 = 400kHz Fast mode)
     * @param use_smbus   Enable SMBus protocol extensions if supported (default: false)
     * @param timeout_ms  Communication timeout in milliseconds (default: 4ms, range: 1-100ms)
     * @return AP_HAL::I2CDevice*   Pointer to new device instance, nullptr on creation failure
     * 
     * @note    The returned device pointer must be manually deleted when no longer needed.
     *          Platform-specific implementations handle proper hardware resource cleanup
     *          during device destruction including bus deallocation and semaphore cleanup.
     * 
     * @warning Device creation failure (nullptr return) indicates invalid parameters,
     *          hardware unavailability, or resource exhaustion. Check bus availability
     *          with get_bus_mask() and verify address validity before device creation.
     * 
     * @see     get_device() for OwnPtr-managed device creation (legacy approach)
     * @see     get_bus_mask() for bus availability discovery
     */
    virtual AP_HAL::I2CDevice *get_device_ptr(uint8_t bus, uint8_t address,
                                              uint32_t bus_clock=400000,
                                              bool use_smbus = false,
                                              uint32_t timeout_ms=4) = 0;

    /**
     * @brief Create a new I2C device instance with automatic memory management via OwnPtr
     * 
     * @details Creates an I2C device instance wrapped in an OwnPtr smart pointer for automatic
     *          memory management and exception-safe resource cleanup. This method provides
     *          convenient RAII (Resource Acquisition Is Initialization) semantics but is
     *          being progressively eliminated in favor of manual lifetime management for
     *          improved performance and reduced memory overhead in embedded environments.
     *
     *          **OwnPtr Benefits:**
     *          - **Automatic Cleanup**: Device automatically deleted when OwnPtr goes out of scope
     *          - **Exception Safety**: Resources cleaned up even during exception unwinding
     *          - **Move Semantics**: Efficient transfer of ownership between functions
     *          - **Null Safety**: Explicit boolean conversion for validity checking
     *
     *          **Memory Management Pattern:**
     *          ```cpp
     *          auto dev = hal.i2c_mgr->get_device(1, 0x68);
     *          if (!dev) { return false; }  // Automatic null checking
     *          
     *          // Device used normally
     *          dev->write_register(REG_CONFIG, 0x80);
     *          
     *          // Device automatically deleted when dev goes out of scope
     *          ```
     *
     * @param bus         I2C bus number (0-31 range, platform-specific availability)
     * @param address     7-bit I2C device address (0x08-0x77 valid range)
     * @param bus_clock   Bus clock frequency in Hz (default: 400000 = 400kHz)
     * @param use_smbus   Enable SMBus protocol extensions if supported (default: false)
     * @param timeout_ms  Communication timeout in milliseconds (default: 4ms)
     * @return OwnPtr<AP_HAL::I2CDevice>   Smart pointer to device instance, null OwnPtr on failure
     * 
     * @note    This method is being progressively eliminated throughout ArduPilot in favor
     *          of get_device_ptr() for better performance characteristics and reduced
     *          memory overhead in resource-constrained embedded environments.
     * 
     * @warning OwnPtr instances cannot be copied and must be moved when transferring
     *          ownership. Improper usage may result in premature device destruction
     *          or resource leaks if ownership transfer fails.
     * 
     * @see     get_device_ptr() for modern manual memory management approach
     * @see     AP_HAL::OwnPtr for smart pointer implementation details
     */
    OwnPtr<AP_HAL::I2CDevice> get_device(uint8_t bus, uint8_t address,
                                         uint32_t bus_clock=400000,
                                         bool use_smbus = false,
                                         uint32_t timeout_ms=4) {
        return AP_HAL::OwnPtr<AP_HAL::I2CDevice>(get_device_ptr(bus, address, bus_clock, use_smbus, timeout_ms));
    }

    /**
     * @brief Get bitmask of all configured I2C bus numbers available on this platform
     * 
     * @details Returns a 32-bit bitmask where each set bit represents an available I2C bus
     *          number. This enables device drivers and system initialization code to
     *          discover and enumerate all I2C buses present on the current hardware platform
     *          without requiring platform-specific knowledge or configuration files.
     *
     *          **Bitmask Interpretation:**
     *          - **Bit 0 set**: I2C bus number 0 is available
     *          - **Bit 1 set**: I2C bus number 1 is available  
     *          - **Bit N set**: I2C bus number N is available (N = 0-31)
     *          - **Bit clear**: Corresponding bus number is not available
     *
     *          **Platform Examples:**
     *          - **STM32F4**: Buses 0,1,2 available → 0x07 (bits 0,1,2 set)
     *          - **Linux Raspberry Pi**: Buses 0,1 available → 0x03 (bits 0,1 set)
     *          - **ESP32**: Bus 0 available → 0x01 (bit 0 set)
     *          - **SITL**: Configurable virtual buses → variable mask
     *
     * @return uint32_t   Bitmask of available I2C bus numbers (default: 0x0F = buses 0-3)
     * 
     * @note    The bus mask is determined during platform initialization and remains
     *          constant throughout system operation. Bus availability depends on hardware
     *          configuration, pin assignments, and platform-specific resource allocation.
     * 
     * @warning Bus numbers in the mask do not guarantee successful device creation,
     *          as individual buses may be temporarily unavailable due to hardware
     *          errors or resource conflicts. Always check device creation return values.
     * 
     * @see     get_bus_mask_external() for external expansion bus discovery
     * @see     get_bus_mask_internal() for internal/onboard bus identification
     */
    virtual uint32_t get_bus_mask(void) const { return 0x0F; }

    /**
     * @brief Get bitmask of external I2C buses available for sensor expansion
     * 
     * @details Returns a bitmask identifying I2C buses that are designated for external
     *          device connections, typically through expansion connectors, breakout boards,
     *          or user-accessible pin headers. This classification helps distinguish between
     *          internal buses used for onboard sensors and external buses available for
     *          user-connected peripherals, enabling appropriate device discovery and
     *          initialization strategies.
     *
     *          **External Bus Characteristics:**
     *          - **User-Accessible**: Connected to external connectors or pin headers
     *          - **Expansion-Oriented**: Intended for additional sensors and peripherals
     *          - **Flexible Configuration**: Support diverse device types and protocols
     *          - **Higher Noise Immunity**: May use lower speeds for reliable external connections
     *          - **Hot-Plug Capable**: Some platforms support runtime device connection/disconnection
     *
     *          **Typical External Bus Applications:**
     *          - **Additional Sensors**: Extra compass, barometer, or rangefinder modules
     *          - **Payload Interfaces**: Camera gimbals, servo controllers, custom hardware
     *          - **Communication Modules**: Radio modems, GPS receivers, telemetry devices
     *          - **Development Testing**: Prototyping new sensors and expansion modules
     *
     * @return uint32_t   Bitmask of external I2C bus numbers (default: 0x0F = buses 0-3 external)
     * 
     * @note    External bus classification is platform-specific and depends on hardware
     *          design choices. Some platforms may designate all buses as external if
     *          no onboard I2C devices are present, while others clearly separate internal
     *          and external bus domains.
     * 
     * @warning External buses may have different electrical characteristics, speed
     *          limitations, or reliability compared to internal buses. Consider using
     *          lower bus speeds and enhanced error handling for external connections.
     * 
     * @see     get_bus_mask_internal() for internal/onboard bus identification
     * @see     FOREACH_I2C_EXTERNAL() macro for external bus iteration
     */
    virtual uint32_t get_bus_mask_external(void) const { return 0x0F; }

    /**
     * @brief Get bitmask of internal I2C buses used for onboard system components
     * 
     * @details Returns a bitmask identifying I2C buses that are designated for internal
     *          hardware connections, typically linking the flight controller to onboard
     *          sensors, memory devices, and system components. Internal buses are usually
     *          optimized for high reliability, consistent performance, and integration
     *          with the flight controller's core sensor suite.
     *
     *          **Internal Bus Characteristics:**
     *          - **Onboard Connections**: Direct PCB traces or short cable connections
     *          - **System Critical**: Often connected to primary navigation sensors
     *          - **High Performance**: Optimized for speed and reliability
     *          - **Fixed Configuration**: Device population determined during manufacturing
     *          - **EMI Shielded**: Protected routing for noise immunity
     *
     *          **Typical Internal Bus Devices:**
     *          - **Primary IMU**: Main inertial measurement unit for attitude control
     *          - **Primary Compass**: Onboard magnetometer for heading reference
     *          - **Barometer**: Primary altitude/pressure sensor
     *          - **System Memory**: EEPROM, FRAM, or other non-volatile storage
     *          - **Power Management**: Battery monitors, power distribution controllers
     *
     * @return uint32_t   Bitmask of internal I2C bus numbers (default: 0x01 = bus 0 internal)
     * 
     * @note    Internal bus classification helps prioritize device initialization and
     *          ensures critical system components are initialized before external devices.
     *          The classification also informs redundancy and failover strategies for
     *          safety-critical flight systems.
     * 
     * @warning Internal bus failures may indicate serious hardware problems requiring
     *          immediate attention. Implement appropriate health monitoring and failsafe
     *          responses for internal bus communication failures to maintain flight safety.
     * 
     * @see     get_bus_mask_external() for external expansion bus identification  
     * @see     FOREACH_I2C_INTERNAL() macro for internal bus iteration
     */
    virtual uint32_t get_bus_mask_internal(void) const { return 0x01; }
};

/**
 * @brief Iteration macros for convenient I2C bus enumeration and device discovery
 * 
 * @details These preprocessor macros provide convenient iteration constructs for enumerating
 *          I2C buses based on platform-specific bus masks. They enable device drivers and
 *          system initialization code to automatically discover and configure I2C devices
 *          across all available buses without requiring hardcoded bus numbers or
 *          platform-specific conditional compilation.
 *
 *          **Macro Design Philosophy:**
 *          - **Platform Independence**: Automatic adaptation to different hardware configurations
 *          - **Bus Classification**: Separate iteration over internal, external, and all buses
 *          - **Efficient Implementation**: Minimal overhead bit-manipulation for bus enumeration
 *          - **Readable Code**: Clean loop syntax with automatic bus number extraction
 *
 *          **Performance Characteristics:**
 *          - **Compile-Time Expansion**: Macros expand to efficient for-loop constructs
 *          - **Bit Manipulation**: Fast bit-testing operations for bus mask evaluation
 *          - **Early Termination**: Loop automatically skips non-existent bus numbers
 *          - **Stack Usage**: Minimal additional stack usage for mask storage
 */

/**
 * @brief Generic I2C bus iteration macro supporting custom bus masks
 * 
 * @details Low-level iteration macro that forms the foundation for all other I2C bus
 *          iteration macros. It efficiently iterates through all set bits in a bus mask,
 *          providing the bus number for each available bus. This macro is typically
 *          used indirectly through the specialized macros below.
 *
 *          **Implementation Details:**
 *          - Creates temporary variable `_bmask` to store the input mask
 *          - Iterates `i` from 0 to 31 (maximum bus count)
 *          - Tests bit position `i` in the mask using bitwise AND operation
 *          - Executes loop body only when bit `i` is set in the mask
 *
 *          **Usage Example:**
 *          ```cpp
 *          // Iterate over buses 0, 2, and 4 (mask = 0x15 = binary 10101)
 *          uint32_t custom_mask = 0x15;
 *          FOREACH_I2C_MASK(bus_num, custom_mask) {
 *              auto dev = hal.i2c_mgr->get_device_ptr(bus_num, device_addr);
 *              if (dev && initialize_device(dev)) {
 *                  devices[bus_num] = dev;
 *              }
 *          }
 *          ```
 * 
 * @param i       Loop variable name to receive current bus number (must be valid C++ identifier)
 * @param mask    32-bit bus mask with set bits indicating available buses
 * 
 * @note    The loop variable `i` is declared within the macro and has loop scope only.
 *          The temporary variable `_bmask` uses an underscore prefix to avoid naming
 *          conflicts with user code.
 * 
 * @warning The mask parameter is evaluated once and stored in a temporary variable.
 *          Expressions with side effects in the mask parameter will execute only once
 *          at loop initialization, not on each iteration.
 */
#define FOREACH_I2C_MASK(i,mask) for (uint32_t _bmask=mask, i=0; i<32; i++) if ((1U<<i)&_bmask)

/**
 * @brief Iterate over all external I2C buses available for sensor expansion
 * 
 * @details Convenience macro that iterates over all I2C buses classified as external,
 *          typically those connected to expansion connectors or user-accessible headers.
 *          This macro is essential for automatic discovery and initialization of
 *          user-connected sensors, peripherals, and expansion modules.
 *
 *          **Common Usage Patterns:**
 *          - **Sensor Auto-Discovery**: Automatically detect and configure optional sensors
 *          - **Expansion Module Support**: Initialize payload controllers and custom hardware
 *          - **Development Testing**: Probe for development sensors and test equipment
 *          - **Configuration Validation**: Verify expected external devices are connected
 *
 *          **Example Implementation:**
 *          ```cpp
 *          // Auto-discover compass sensors on external buses
 *          void Compass::_detect_external_compasses() {
 *              FOREACH_I2C_EXTERNAL(bus) {
 *                  // Try each known compass device type
 *                  for (auto& detector : compass_detectors) {
 *                      detector(bus, this);
 *                  }
 *              }
 *          }
 *          ```
 * 
 * @param i       Loop variable name to receive current external bus number
 * 
 * @note    External bus classification is platform-specific and may vary between
 *          hardware designs. Some platforms designate all buses as external if no
 *          onboard I2C devices are present.
 * 
 * @warning External buses may have different electrical characteristics and reliability
 *          compared to internal buses. Consider using enhanced error handling and
 *          possibly lower bus speeds for external device communication.
 * 
 * @see     I2CDeviceManager::get_bus_mask_external() for external bus mask determination
 * @see     FOREACH_I2C_INTERNAL() for internal bus iteration
 */
#define FOREACH_I2C_EXTERNAL(i) FOREACH_I2C_MASK(i,hal.i2c_mgr->get_bus_mask_external())

/**
 * @brief Iterate over all internal I2C buses used for onboard system components
 * 
 * @details Convenience macro that iterates over all I2C buses classified as internal,
 *          typically those connecting the flight controller to onboard sensors and
 *          system components. This macro is crucial for initializing critical flight
 *          systems and ensuring proper startup sequence for safety-critical sensors.
 *
 *          **Priority Usage Scenarios:**
 *          - **Primary Sensor Initialization**: Configure main IMU, compass, and barometer
 *          - **System Component Setup**: Initialize power monitoring and memory devices
 *          - **Health Monitoring**: Verify critical onboard sensor connectivity
 *          - **Failsafe Configuration**: Ensure backup sensors are properly initialized
 *
 *          **Example Implementation:**
 *          ```cpp
 *          // Initialize critical navigation sensors on internal buses first
 *          void NavSensors::init_internal_sensors() {
 *              FOREACH_I2C_INTERNAL(bus) {
 *                  // High-priority sensor initialization
 *                  init_primary_imu(bus);
 *                  init_primary_compass(bus);
 *                  init_barometer(bus);
 *              }
 *          }
 *          ```
 * 
 * @param i       Loop variable name to receive current internal bus number
 * 
 * @note    Internal buses are typically initialized before external buses to ensure
 *          critical flight systems are operational before optional expansion devices.
 *          The initialization order helps maintain system stability and predictable
 *          startup behavior.
 * 
 * @warning Internal bus communication failures may indicate serious hardware problems
 *          affecting flight safety. Implement appropriate health monitoring and failsafe
 *          responses for internal bus devices to maintain operational safety margins.
 * 
 * @see     I2CDeviceManager::get_bus_mask_internal() for internal bus mask determination
 * @see     FOREACH_I2C_EXTERNAL() for external bus iteration
 */
#define FOREACH_I2C_INTERNAL(i) FOREACH_I2C_MASK(i,hal.i2c_mgr->get_bus_mask_internal())

/**
 * @brief Iterate over all available I2C buses on the current platform
 * 
 * @details Comprehensive iteration macro that covers all I2C buses available on the
 *          current hardware platform, including both internal and external buses.
 *          This macro is ideal for comprehensive device discovery, system diagnostics,
 *          and situations where the internal/external bus distinction is not relevant.
 *
 *          **Comprehensive Usage Scenarios:**
 *          - **Complete System Scan**: Probe all buses for device presence and health
 *          - **Diagnostic Procedures**: Comprehensive I2C bus testing and validation
 *          - **Device Migration**: Support devices that may be connected to any available bus
 *          - **Development Tools**: Bus analysis and debugging utilities
 *
 *          **Example Implementation:**
 *          ```cpp
 *          // Comprehensive I2C bus health check
 *          bool I2CSystem::health_check() {
 *              bool all_healthy = true;
 *              FOREACH_I2C(bus) {
 *                  if (!test_bus_integrity(bus)) {
 *                      hal.console->printf("I2C bus %u failed health check\\n", bus);
 *                      all_healthy = false;
 *                  }
 *              }
 *              return all_healthy;
 *          }
 *          ```
 * 
 * @param i       Loop variable name to receive current bus number (internal and external)
 * 
 * @note    This macro combines both internal and external buses in a single iteration.
 *          The order of bus iteration depends on the platform-specific bus mask
 *          implementation and typically follows numerical bus number sequence.
 * 
 * @warning Complete bus iteration may take significant time if many buses are present
 *          or if bus operations involve timeouts. Consider using targeted iteration
 *          macros (INTERNAL/EXTERNAL) when comprehensive coverage is not required.
 * 
 * @see     I2CDeviceManager::get_bus_mask() for complete bus mask determination
 * @see     FOREACH_I2C_INTERNAL() for internal-only bus iteration
 * @see     FOREACH_I2C_EXTERNAL() for external-only bus iteration
 */
#define FOREACH_I2C(i) FOREACH_I2C_MASK(i,hal.i2c_mgr->get_bus_mask())

}
