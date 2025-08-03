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

namespace AP_HAL {

/**
 * @brief Abstract SPI device interface providing hardware-independent SPI communication
 * 
 * @details The SPIDevice class provides a comprehensive abstraction layer for Serial Peripheral Interface
 *          communication within ArduPilot's Hardware Abstraction Layer. This interface enables consistent
 *          SPI device driver implementation across diverse hardware platforms including ChibiOS/STM32
 *          embedded systems, Linux-based companion computers, ESP32 microcontrollers, and SITL simulation
 *          environments.
 * 
 *          **SPI Bus Abstraction Architecture:**
 *          The SPIDevice abstraction encapsulates the complexity of SPI bus management including:
 *          - **Device Selection**: Automatic Chip Select (CS) assertion and deassertion during transfers
 *          - **Clock Management**: Configurable SPI clock frequencies with speed optimization
 *          - **Transfer Modes**: Support for half-duplex, full-duplex, and specialized transfer patterns
 *          - **DMA Integration**: Hardware-accelerated transfers with zero-copy operation where supported
 *          - **Multi-Device Bus Sharing**: Semaphore-based coordination for multiple devices on shared buses
 * 
 *          **Transfer Mode Support:**
 *          - **Half-duplex transfers**: Separate send and receive operations with different buffer sizes
 *          - **Full-duplex transfers**: Simultaneous bidirectional communication with equal-length buffers
 *          - **In-place transfers**: DMA-optimized operations using single buffer for send/receive
 *          - **Clock pulse generation**: Device initialization sequences without data transfer
 * 
 *          **Device Selection and Bus Management:**
 *          SPI devices are uniquely identified through string-based device names that map to
 *          hardware-specific configurations including:
 *          - SPI bus number and device address
 *          - Chip Select (CS) pin assignments
 *          - Default clock frequency and SPI mode settings
 *          - DMA channel assignments where available
 * 
 *          **Real-time Performance Characteristics:**
 *          The SPI interface is optimized for real-time sensor communication with:
 *          - Deterministic transfer timing with microsecond precision
 *          - Support for high-frequency sensor polling up to 8kHz
 *          - Minimal CPU overhead through DMA and interrupt-driven operation
 *          - Lockless ring buffer integration for continuous data streaming
 * 
 * @note    SPI devices inherit from the base Device class, providing unified interface patterns
 *          for parameter management, periodic callbacks, and semaphore-based synchronization
 *          consistent with other bus types in the HAL architecture.
 * 
 * @warning SPI transfers are inherently not thread-safe. Multiple threads accessing the same
 *          SPI device must coordinate through the device semaphore obtained via get_semaphore().
 * 
 * @see     AP_HAL::Device base class for common device interface patterns
 * @see     AP_HAL::SPIDeviceManager for device instantiation and management
 * @see     libraries/AP_HAL/examples/ for SPI device driver implementation examples
 * 
 * Source: libraries/AP_HAL/SPIDevice.h
 */
class SPIDevice : public Device {
public:
    /**
     * @brief Construct a new SPI Device object with bus type initialization
     * 
     * @details Initializes the SPIDevice with BUS_TYPE_SPI designation for proper device
     *          identification and parameter storage. The constructor establishes the device
     *          as an SPI-type device in the HAL device hierarchy, enabling consistent
     *          device ID generation and parameter management across system reboots.
     */
    SPIDevice() : Device(BUS_TYPE_SPI) { }

    /**
     * @brief Virtual destructor ensuring proper cleanup of derived SPI device implementations
     * 
     * @details The virtual destructor enables proper cleanup of platform-specific SPI device
     *          implementations when SPIDevice instances are destroyed through base class pointers.
     *          Derived implementations should ensure proper release of hardware resources including
     *          DMA channels, interrupt handlers, and GPIO pin assignments in their destructors.
     */
    virtual ~SPIDevice() { }
    /* Device implementation */

    /**
     * @brief Set SPI communication speed for optimal device performance
     * 
     * @details Configures the SPI clock frequency for this device based on the specified speed level.
     *          The actual clock frequency is platform-dependent and optimized for each hardware target.
     *          Speed changes affect signal integrity, power consumption, and EMC characteristics.
     *          
     *          **Speed Level Mapping (typical values):**
     *          - SPEED_HIGH: 10-50MHz for high-performance sensors and flash memory devices
     *          - SPEED_LOW: 1-5MHz for noise-sensitive devices or longer cable connections
     * 
     * @param[in]  speed    Desired communication speed level (SPEED_HIGH or SPEED_LOW)
     * 
     * @return     true if speed change was successful, false if unsupported or hardware error
     * 
     * @note    Speed changes may affect all devices on the same physical SPI bus depending on
     *          hardware implementation. Some platforms support per-device speed configuration
     *          while others require bus-wide speed settings.
     * 
     * @warning Higher speeds require shorter cable lengths and proper signal routing to maintain
     *          reliable communication. EMC compliance testing may be required for speed changes
     *          in certified systems.
     * 
     * @see     Device::Speed enumeration for available speed levels
     */
    virtual bool set_speed(Device::Speed speed) override = 0;

    /**
     * @brief Perform half-duplex SPI transfer with separate send and receive phases
     * 
     * @details Executes a complete SPI transaction consisting of separate transmit and receive
     *          phases with automatic Chip Select (CS) management. This method is optimized for
     *          devices requiring different send and receive buffer sizes, such as command-response
     *          protocols where a short command generates a longer response.
     *          
     *          **Transfer Sequence:**
     *          1. Assert device Chip Select (CS) signal
     *          2. Transmit send_len bytes from send buffer (if send != nullptr)
     *          3. Receive recv_len bytes into recv buffer (if recv != nullptr)
     *          4. Deassert Chip Select (CS) signal
     *          
     *          **Buffer Management:**
     *          - Send and receive buffers can be different sizes for asymmetric protocols
     *          - Either send or recv buffer may be nullptr for transmit-only or receive-only operations
     *          - Buffers must remain valid for the entire transfer duration (no DMA aliasing)
     * 
     * @param[in]  send      Pointer to transmit data buffer, or nullptr for receive-only operation
     * @param[in]  send_len  Number of bytes to transmit from send buffer
     * @param[out] recv      Pointer to receive data buffer, or nullptr for transmit-only operation  
     * @param[in]  recv_len  Number of bytes to receive into recv buffer
     * 
     * @return     true if transfer completed successfully, false on hardware error or timeout
     * 
     * @note    The transfer is atomic with respect to other SPI operations on the same device.
     *          CS remains asserted for the entire duration of both send and receive phases.
     * 
     * @warning Concurrent access to the same SPI device from multiple threads requires
     *          synchronization through the device semaphore. Buffer pointers must remain
     *          valid throughout the transfer for DMA-enabled implementations.
     * 
     * @see     transfer_fullduplex() for simultaneous bidirectional communication
     * @see     get_semaphore() for thread synchronization requirements
     */
    virtual bool transfer(const uint8_t *send, uint32_t send_len,
                          uint8_t *recv, uint32_t recv_len) override = 0;

    /**
     * @brief Perform full-duplex SPI transfer with simultaneous bidirectional communication
     * 
     * @details Executes a full-duplex SPI transaction where data is simultaneously transmitted
     *          and received using separate buffers of equal length. This method is optimized
     *          for devices requiring continuous bidirectional data flow, such as shift registers,
     *          ADCs with SPI interfaces, or devices implementing register read-modify-write cycles.
     *          
     *          **Full-Duplex Transfer Characteristics:**
     *          - Data transmission and reception occur simultaneously during each clock cycle
     *          - Both buffers must be exactly the same length for proper synchronization
     *          - CS assertion remains active for the entire transfer duration
     *          - MOSI and MISO lines are both active throughout the transaction
     *          
     *          **Buffer Management Requirements:**
     *          - Send and receive buffers must be non-overlapping memory regions
     *          - Both buffers must remain accessible for the entire transfer duration
     *          - Buffer alignment requirements may apply for DMA-enabled transfers
     *          - Memory barriers may be required for cache-coherent systems
     *          
     *          **Performance Optimizations:**
     *          - DMA transfers eliminate CPU overhead for large data blocks
     *          - Hardware-based CS control reduces timing jitter
     *          - Zero-copy operation possible with properly aligned buffers
     * 
     * @param[in]  send  Pointer to transmit data buffer containing len bytes to send
     * @param[out] recv  Pointer to receive data buffer with capacity for len bytes
     * @param[in]  len   Number of bytes to transfer in both directions (must be > 0)
     * 
     * @return     true if full-duplex transfer completed successfully, false on error
     * 
     * @note    Full-duplex transfers provide maximum SPI bus utilization and are preferred
     *          for high-throughput applications where both data directions are utilized.
     *          The method guarantees atomic operation with consistent CS timing.
     * 
     * @warning Send and receive buffers must be exactly the same size and must not overlap
     *          in memory. DMA implementations may have additional alignment requirements
     *          for optimal performance. Buffer contents may be accessed simultaneously
     *          during transfer execution.
     * 
     * @see     transfer() for half-duplex transfers with different buffer sizes
     * @see     transfer_fullduplex(uint8_t*, uint32_t) for in-place transfers
     */
    virtual bool transfer_fullduplex(const uint8_t *send, uint8_t *recv,
                                     uint32_t len) = 0;

    /**
     * @brief Perform DMA-optimized in-place full-duplex SPI transfer using single buffer
     * 
     * @details Executes a full-duplex SPI transfer where the same buffer serves as both
     *          source and destination, enabling zero-copy DMA operation with optimal memory
     *          efficiency. This method is particularly effective for register read-modify-write
     *          operations, data streaming applications, and memory-constrained environments
     *          where buffer copying overhead must be minimized.
     *          
     *          **In-Place Transfer Benefits:**
     *          - Zero memory copying reduces CPU overhead and improves cache performance
     *          - Single buffer allocation minimizes memory fragmentation
     *          - DMA controllers can optimize transfers with unified addressing
     *          - Reduced memory bandwidth requirements for high-frequency operations
     *          
     *          **Buffer State Transformation:**
     *          - Initial buffer contents represent data to be transmitted
     *          - After transfer completion, buffer contains received data
     *          - Original transmit data is overwritten during the transfer process
     *          - Buffer must be preserved/copied before transfer if transmit data is needed later
     * 
     * @param[in,out] send_recv  Pointer to buffer containing transmit data on entry,
     *                          receive data on successful completion
     * @param[in]     len        Number of bytes to transfer bidirectionally (must be > 0)
     * 
     * @return     true if in-place transfer completed successfully, false on hardware error
     * 
     * @note    This implementation uses the standard transfer() method with the same buffer
     *          for both send and receive parameters, leveraging the underlying half-duplex
     *          infrastructure while providing full-duplex semantics to the caller.
     * 
     * @warning The original buffer contents will be overwritten with received data.
     *          Applications requiring preservation of transmit data must copy the buffer
     *          before calling this method. DMA cache coherency requirements apply.
     * 
     * @see     transfer_fullduplex(const uint8_t*, uint8_t*, uint32_t) for separate buffer transfers
     */
    bool transfer_fullduplex(uint8_t *send_recv, uint32_t len) override {
        return transfer(send_recv, len, send_recv, len);
    }

    /* 
     *  send N bytes of clock pulses without taking CS. This is used
     *  when initialising microSD interfaces over SPI
    */
    /**
     * @brief Generate SPI clock pulses without Chip Select assertion for device initialization
     * 
     * @details Generates the specified number of SPI clock cycles without asserting the device
     *          Chip Select (CS) signal, effectively sending clock pulses to all devices on the
     *          SPI bus simultaneously. This functionality is essential for initializing certain
     *          types of SPI devices that require clock synchronization before normal communication
     *          can begin, most commonly microSD cards and some flash memory devices.
     *          
     *          **Clock Pulse Applications:**
     *          - **MicroSD Card Initialization**: SD cards require 74+ clock cycles with CS high
     *            to enter SPI mode and complete internal initialization sequences  
     *          - **Flash Memory Wake-up**: Some flash devices need clock pulses to exit deep
     *            power-down modes before responding to commands
     *          - **Shift Register Clearing**: Clock pulses can clear unknown states in daisy-chained
     *            shift registers or similar serial devices
     *          - **Bus Synchronization**: Synchronizing multiple devices to a known clock phase
     *          
     *          **Electrical Characteristics:**
     *          - MOSI line typically held high (0xFF pattern) during clock generation
     *          - MISO line ignored as no devices are selected for response
     *          - Clock frequency matches current device speed settings
     *          - CS lines remain deasserted (high) for all devices on the bus
     * 
     * @param[in]  len  Number of clock bytes to generate (each byte = 8 clock cycles)
     * 
     * @return     true if clock pulse generation completed successfully, false if unsupported
     *             or hardware error occurred
     * 
     * @note    The default implementation returns false indicating that clock pulse generation
     *          is not supported by this device implementation. Platform-specific implementations
     *          should override this method if the underlying hardware supports CS-independent
     *          clock generation.
     * 
     * @note    Clock pulse generation is typically performed only during system initialization
     *          and should not be used during normal device operation as it affects all devices
     *          on the shared SPI bus.
     * 
     * @warning Clock pulses affect ALL devices on the SPI bus since CS signals are not asserted.
     *          This operation should only be performed when it is safe for all bus devices to
     *          receive unexpected clock transitions. Some devices may interpret clock pulses
     *          as valid communications and change their internal state.
     * 
     * @see     microSD card initialization sequences in SPI mode
     * @see     SPI flash memory datasheet power-up timing requirements
     */
    virtual bool clock_pulse(uint32_t len) { return false; }
    
    /**
     * @brief Get exclusive access semaphore for thread-safe SPI device operation
     * 
     * @details Returns a pointer to the semaphore that controls exclusive access to this SPI
     *          device for thread-safe operation. The semaphore must be acquired before performing
     *          any SPI transactions to prevent concurrent access that could corrupt data transfers
     *          or interfere with device communication protocols.
     *          
     *          **Thread Safety Requirements:**
     *          - All SPI operations on the same device must be protected by this semaphore
     *          - Multiple devices on the same SPI bus may share a single bus-level semaphore
     *          - Semaphore must be held for the entire duration of multi-transaction sequences
     *          - Proper acquisition/release patterns prevent deadlock and priority inversion
     *          
     *          **Semaphore Usage Pattern:**
     *          ```cpp
     *          auto sem = spi_device->get_semaphore();
     *          if (sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
     *              // Perform SPI operations
     *              spi_device->transfer(data, len, response, resp_len);
     *              sem->give();
     *          }
     *          ```
     * 
     * @return     Pointer to device semaphore for exclusive access control
     * 
     * @note    The returned semaphore pointer remains valid for the lifetime of the device
     *          object and should not be deleted by the caller. The semaphore implementation
     *          is platform-specific but provides consistent blocking and non-blocking semantics.
     * 
     * @warning Failure to acquire the semaphore before SPI operations may result in corrupted
     *          transfers, device communication errors, or unpredictable system behavior.
     *          Always verify successful semaphore acquisition before proceeding with transfers.
     * 
     * @see     Device::get_semaphore() for base interface documentation
     * @see     AP_HAL::Semaphore for semaphore usage patterns and timeout handling
     */
    virtual Semaphore *get_semaphore() override = 0;

    /**
     * @brief Register periodic callback for scheduled SPI device operations
     * 
     * @details Registers a periodic callback function that will be executed at regular intervals
     *          for this SPI device. This mechanism is essential for continuous sensor polling,
     *          device maintenance operations, and real-time data acquisition that requires
     *          deterministic timing characteristics.
     *          
     *          **Periodic Callback Applications:**
     *          - **Sensor Data Polling**: Regular IMU, magnetometer, or GPS data acquisition
     *          - **Device Health Monitoring**: Periodic status register checks and error detection
     *          - **Calibration Sequences**: Timed calibration operations requiring precise intervals
     *          - **Streaming Operations**: Continuous data transfer for high-bandwidth devices
     *          
     *          **Timing Characteristics:**
     *          - Callback execution occurs at interrupt level with microsecond precision
     *          - Timing jitter is minimized through hardware timer integration
     *          - Callbacks must complete quickly to avoid blocking other system operations
     *          - Period values are subject to hardware timer resolution limitations
     *          
     *          **Callback Implementation Requirements:**
     *          - Callbacks run in interrupt context with limited stack space
     *          - No blocking operations permitted within callback functions
     *          - SPI transfers must use non-blocking methods or separate task context
     *          - Minimal processing to maintain real-time system performance
     * 
     * @param[in]  period_usec  Callback period in microseconds (>= 1000μs typical minimum)
     * @param[in]  callback     Function pointer to callback implementation (Device::PeriodicCb)
     * 
     * @return     Handle for callback management (adjust period, unregister) or nullptr on failure
     * 
     * @note    Periodic callbacks provide deterministic timing for sensor fusion algorithms
     *          requiring consistent sample intervals. The callback registration integrates
     *          with the system scheduler for optimal resource utilization.
     * 
     * @note    Multiple callbacks can be registered for the same device with different periods
     *          to support complex sensor protocols requiring multiple update rates.
     * 
     * @warning Callback functions execute in interrupt context and must not perform blocking
     *          operations, memory allocation, or lengthy computations. Violations may cause
     *          system instability or timing violations in critical control loops.
     * 
     * @see     adjust_periodic_callback() for dynamic period adjustment
     * @see     Device::PeriodicCb for callback function signature requirements
     * @see     Device::register_periodic_callback() for base interface documentation
     */
    virtual Device::PeriodicHandle register_periodic_callback(
        uint32_t period_usec, Device::PeriodicCb) override = 0;

    /**
     * @brief Adjust the period of an existing periodic callback for dynamic timing control
     * 
     * @details Modifies the execution period of a previously registered periodic callback
     *          without requiring callback re-registration. This capability enables dynamic
     *          adaptation of sensor sampling rates based on operational conditions, system
     *          load, or application requirements while maintaining callback state and context.
     *          
     *          **Dynamic Period Adjustment Use Cases:**
     *          - **Adaptive Sampling**: Reducing sensor rates during low-activity periods
     *          - **Load Balancing**: Adjusting callback frequencies based on CPU utilization
     *          - **Power Management**: Lowering update rates to conserve battery power
     *          - **Performance Optimization**: Fine-tuning rates for optimal system performance
     *          
     *          **Period Adjustment Constraints:**
     *          - New period takes effect at the next scheduled callback execution
     *          - Period changes do not reset the current callback timing phase
     *          - Hardware timer resolution limits minimum achievable periods
     *          - Some platforms may have restrictions on period adjustment ranges
     * 
     * @param[in]  h            Handle returned from register_periodic_callback()
     * @param[in]  period_usec  New callback period in microseconds
     * 
     * @return     true if period adjustment was successful, false if unsupported or invalid handle
     * 
     * @note    The default implementation returns false indicating that dynamic period
     *          adjustment is not supported by this device implementation. Platform-specific
     *          implementations should override this method if hardware supports period modification.
     * 
     * @note    Period adjustment is more efficient than unregistering and re-registering
     *          callbacks as it preserves callback state and avoids potential timing gaps
     *          during the transition.
     * 
     * @warning Invalid handles or unsupported period values may cause undefined behavior.
     *          Always verify the return value to confirm successful period adjustment
     *          before relying on the new timing characteristics.
     * 
     * @see     register_periodic_callback() for initial callback registration
     * @see     Device::adjust_periodic_callback() for base interface documentation
     */
    virtual bool adjust_periodic_callback(
        PeriodicHandle h, uint32_t period_usec) override { return false; }

    /**
     * @brief Configure SPI bus clock slowdown factor for signal integrity optimization
     * 
     * @details Sets a clock division factor to reduce the SPI bus frequency below the
     *          standard speed setting for improved signal integrity, noise reduction,
     *          or compatibility with devices that have specific timing requirements.
     *          The slowdown factor provides fine-grained control over SPI timing
     *          characteristics beyond the basic SPEED_HIGH/SPEED_LOW settings.
     *          
     *          **Slowdown Factor Applications:**
     *          - **EMC Compliance**: Reducing clock frequency to meet electromagnetic
     *            compatibility requirements in noise-sensitive environments
     *          - **Cable Length Compensation**: Slower clocks for longer cable runs or
     *            poor signal integrity conditions
     *          - **Device Compatibility**: Accommodating devices with strict setup/hold
     *            timing requirements or limited frequency response
     *          - **Debug and Analysis**: Slower speeds for oscilloscope analysis and
     *            signal integrity debugging
     *          
     *          **Slowdown Factor Calculation:**
     *          - Slowdown value of 1 = normal speed (no reduction)
     *          - Slowdown value of 2 = half speed (clock divided by 2)
     *          - Slowdown value of 4 = quarter speed (clock divided by 4)
     *          - Maximum slowdown values are platform-dependent
     *          
     *          **Performance Impact:**
     *          - Higher slowdown factors increase transfer latency linearly
     *          - Reduced data throughput may affect real-time performance requirements
     *          - CPU overhead per byte transferred remains approximately constant
     * 
     * @param[in]  slowdown  Clock division factor (1 = no slowdown, higher = slower)
     * 
     * @note    The default implementation provides no operation, indicating that
     *          slowdown factor configuration is not supported by this device implementation.
     *          Platform-specific implementations should override this method if the
     *          underlying hardware supports configurable clock division.
     * 
     * @note    Slowdown settings affect the individual device and may be independent
     *          of other devices on the same SPI bus, depending on hardware capabilities.
     *          Some platforms may require bus-wide slowdown affecting all devices.
     * 
     * @warning Excessive slowdown factors may violate minimum clock frequency requirements
     *          for some devices or cause timeout conditions in time-sensitive protocols.
     *          Verify device specifications before applying significant slowdown factors.
     * 
     * @see     set_speed() for basic high/low speed selection
     * @see     Device-specific datasheets for timing requirements and limitations
     */
    virtual void set_slowdown(uint8_t slowdown) {}
};

/**
 * @brief SPI device factory and lifecycle management interface
 * 
 * @details The SPIDeviceManager provides centralized management for SPI device instantiation,
 *          configuration, and lifecycle control within ArduPilot's Hardware Abstraction Layer.
 *          This interface abstracts platform-specific device enumeration and configuration,
 *          enabling consistent device access patterns across diverse hardware implementations
 *          including embedded flight controllers, Linux-based companion computers, and
 *          simulation environments.
 *          
 *          **Device Management Architecture:**
 *          The SPIDeviceManager serves as a factory interface for creating and configuring
 *          SPI device instances based on string-based device names that map to hardware-specific
 *          configurations. This approach provides:
 *          - **Platform Independence**: Device names map to different hardware configurations
 *            on each platform while maintaining consistent driver code
 *          - **Configuration Abstraction**: Hardware-specific settings (bus numbers, CS pins,
 *            clock frequencies) are encapsulated within the device name mapping
 *          - **Resource Management**: Automatic device lifecycle management with proper
 *            resource allocation and cleanup
 *          - **Device Discovery**: Runtime enumeration of available SPI devices and capabilities
 *          
 *          **Device Naming Convention:**
 *          SPI devices are identified through hierarchical names that encode device location
 *          and type information:
 *          - Format: "bus_type:bus_number:device_address" (e.g., "spi:1:0", "spi:3:2")
 *          - Platform-specific aliases may provide more descriptive names (e.g., "imu", "baro")
 *          - Names are resolved to hardware configurations through platform-specific tables
 *          
 *          **Memory Management:**
 *          The manager provides both raw pointer and smart pointer interfaces for device access:
 *          - Raw pointers for performance-critical applications requiring minimal overhead
 *          - OwnPtr smart pointers for automatic resource management and exception safety
 *          - Proper resource cleanup when devices are no longer needed
 * 
 * @note    SPIDeviceManager instances are typically implemented as singletons within
 *          each HAL backend, providing system-wide device management services.
 * 
 * @warning Device names are platform-specific and may not be portable between different
 *          hardware implementations. Driver code should handle device instantiation
 *          failures gracefully to maintain cross-platform compatibility.
 * 
 * @see     AP_HAL::SPIDevice for device interface documentation
 * @see     AP_HAL::OwnPtr for smart pointer memory management
 * @see     Platform-specific device configuration tables in HAL backends
 * 
 * Source: libraries/AP_HAL/SPIDevice.h
 */
class SPIDeviceManager {
public:
    /**
     * @brief Create SPI device instance by name with raw pointer interface
     * 
     * @details Creates and configures a new SPI device instance based on the provided
     *          device name, returning a raw pointer for direct device access. This method
     *          provides the fundamental device instantiation mechanism with minimal overhead
     *          suitable for performance-critical applications requiring direct memory management.
     *          
     *          **Device Creation Process:**
     *          1. Device name lookup in platform-specific configuration tables
     *          2. Hardware resource allocation (SPI bus, CS pin, DMA channels)
     *          3. Device-specific configuration (clock frequency, SPI mode, timing)
     *          4. Device initialization and readiness verification
     *          
     *          **Resource Management:**
     *          - Caller assumes ownership of the returned device pointer
     *          - Manual device cleanup through delete operator when no longer needed
     *          - Hardware resources remain allocated until device destruction
     *          - Multiple requests for the same device name may return different instances
     * 
     * @param[in]  name  Platform-specific SPI device name string (null-terminated)
     * 
     * @return     Pointer to configured SPIDevice instance, or nullptr if device creation failed
     * 
     * @note    Device names are resolved through platform-specific lookup tables that map
     *          symbolic names to hardware configurations. Available device names vary by
     *          hardware platform and board configuration.
     * 
     * @warning The returned pointer must be manually deleted by the caller to prevent
     *          memory leaks and resource exhaustion. Consider using get_device() with
     *          smart pointer management for automatic resource cleanup.
     * 
     * @warning Device creation may fail due to invalid names, resource exhaustion, or
     *          hardware configuration errors. Always verify non-null return values
     *          before attempting device operations.
     * 
     * @see     get_device() for smart pointer interface with automatic resource management
     * @see     get_device_name() for device enumeration and name discovery
     */
    virtual SPIDevice *get_device_ptr(const char *name) = 0;
    /**
     * @brief Create SPI device instance by name with smart pointer interface
     * 
     * @details Creates and configures a new SPI device instance with automated resource
     *          management through the OwnPtr smart pointer interface. This method provides
     *          the same device instantiation capabilities as get_device_ptr() while adding
     *          automatic resource cleanup and exception safety for robust device lifecycle
     *          management.
     *          
     *          **Smart Pointer Benefits:**
     *          - **Automatic Cleanup**: Device resources automatically released when OwnPtr goes out of scope
     *          - **Exception Safety**: Proper resource cleanup even if exceptions occur during device usage
     *          - **Move Semantics**: Efficient device ownership transfer between functions and objects
     *          - **Null Safety**: Built-in null pointer checking and safe dereferencing operations
     *          
     *          **Resource Lifecycle:**
     *          - Device created and wrapped in OwnPtr container
     *          - Hardware resources allocated during device construction
     *          - Resources automatically released when OwnPtr is destroyed or reset
     *          - No manual memory management required by caller
     * 
     * @param[in]  name  Platform-specific SPI device name string (null-terminated)
     * 
     * @return     OwnPtr<SPIDevice> wrapping configured device instance, or empty OwnPtr on failure
     * 
     * @note    This method internally calls get_device_ptr() and wraps the result in an
     *          OwnPtr container for automatic resource management. The OwnPtr interface
     *          provides move semantics for efficient device passing without copying.
     * 
     * @note    Empty OwnPtr instances (containing nullptr) are returned for invalid device
     *          names or creation failures. Use OwnPtr::get() or boolean conversion to
     *          verify successful device creation before use.
     * 
     * @warning While automatic resource cleanup prevents memory leaks, device creation
     *          can still fail due to invalid names or hardware limitations. Always verify
     *          successful device creation through null pointer checking.
     * 
     * @see     AP_HAL::OwnPtr for smart pointer usage patterns and lifetime management
     * @see     get_device_ptr() for raw pointer interface with manual resource management
     */
    OwnPtr<SPIDevice> get_device(const char *name) {
        return AP_HAL::OwnPtr<AP_HAL::SPIDevice>(get_device_ptr(name));
    }

    /**
     * @brief Get the total number of SPI devices available on this platform
     * 
     * @details Returns the count of SPI devices that are configured and available
     *          for instantiation on the current hardware platform. This count represents
     *          the total number of device entries in the platform-specific device
     *          configuration table, including devices that may not be physically
     *          connected or currently in use.
     *          
     *          **Device Count Applications:**
     *          - **Device Enumeration**: Iterating through all available devices
     *          - **Platform Capability Discovery**: Determining SPI device support
     *          - **Diagnostic Tools**: System configuration analysis and reporting
     *          - **Driver Validation**: Testing device availability during initialization
     * 
     * @return     Number of SPI devices registered in platform configuration (0-255)
     * 
     * @note    The default implementation returns 0, indicating that device enumeration
     *          is not supported by this device manager implementation. Platform-specific
     *          implementations should override this method to provide accurate device counts.
     * 
     * @note    The returned count represents configured devices, not necessarily
     *          physically present or functional devices. Device creation may still
     *          fail for devices included in this count due to hardware limitations.
     * 
     * @see     get_device_name() for retrieving device names by index
     * @see     Platform-specific device configuration documentation
     */
    virtual uint8_t get_count() { return 0; }

    /**
     * @brief Get SPI device name by index for device enumeration
     * 
     * @details Returns the string name of the SPI device at the specified index
     *          within the platform's device configuration table. This method enables
     *          systematic enumeration of all available SPI devices for discovery,
     *          diagnostic, and configuration purposes.
     *          
     *          **Device Enumeration Pattern:**
     *          ```cpp
     *          SPIDeviceManager* manager = hal.spi;
     *          for (uint8_t i = 0; i < manager->get_count(); i++) {
     *              const char* name = manager->get_device_name(i);
     *              if (name != nullptr) {
     *                  // Process device name
     *              }
     *          }
     *          ```
     *          
     *          **Name Index Mapping:**
     *          - Index values range from 0 to (get_count() - 1)
     *          - Device names are returned in platform-specific ordering
     *          - Index-to-name mapping remains consistent across multiple calls
     *          - Invalid indices return nullptr for bounds checking
     * 
     * @param[in]  idx  Zero-based index of device in configuration table
     * 
     * @return     Pointer to null-terminated device name string, or nullptr for invalid index
     * 
     * @note    The default implementation returns nullptr, indicating that device
     *          enumeration is not supported by this device manager implementation.
     *          Platform-specific implementations should override this method to provide
     *          meaningful device name lookup capabilities.
     * 
     * @note    The returned string pointer remains valid for the lifetime of the
     *          SPIDeviceManager instance and should not be modified or freed by the caller.
     *          String contents represent the exact names accepted by get_device() methods.
     * 
     * @warning Index bounds are not automatically validated. Callers should ensure
     *          index values are within the range [0, get_count()) to avoid undefined
     *          behavior or null pointer returns.
     * 
     * @see     get_count() for determining valid index range
     * @see     get_device() for creating devices using discovered names
     */
    virtual const char *get_device_name(uint8_t idx) { return nullptr; }

    /**
     * @brief Register callback for SPI device register read/write monitoring
     * 
     * @details Installs a callback function that will be invoked whenever register
     *          read or write operations are performed on the specified SPI device.
     *          This monitoring capability enables debugging, validation, and analysis
     *          of device communication patterns for development and diagnostic purposes.
     *          
     *          **Callback Applications:**
     *          - **Device Communication Debugging**: Monitoring register access patterns
     *          - **Protocol Analysis**: Validating device driver implementations
     *          - **Performance Profiling**: Measuring register access frequency and timing
     *          - **Security Auditing**: Tracking sensitive register modifications
     *          - **Hardware Validation**: Verifying correct device operation
     *          
     *          **Callback Function Signature:**
     *          The RegisterRWCb callback receives detailed information about each register
     *          access including:
     *          - Device identification and register address
     *          - Operation type (read/write) and data values
     *          - Timing information and operation results
     *          
     *          **Performance Considerations:**
     *          - Callbacks execute in the same context as register operations
     *          - Minimal processing recommended to avoid impacting device timing
     *          - Callback overhead may affect real-time performance requirements
     * 
     * @param[in]  name  SPI device name to monitor (must match get_device() names)
     * @param[in]  cb    Callback function pointer (RegisterRWCb signature)
     * 
     * @note    The default implementation provides no operation, indicating that register
     *          monitoring is not supported by this device manager implementation.
     *          Platform-specific implementations should override this method if register
     *          access logging capabilities are available.
     * 
     * @note    Only one callback can be registered per device. Subsequent calls with
     *          the same device name will replace the previous callback registration.
     *          Passing a null callback pointer disables monitoring for the device.
     * 
     * @warning Callback functions execute in the same thread context as register
     *          operations and must not perform blocking operations or lengthy
     *          computations that could interfere with device timing requirements.
     * 
     * @see     AP_HAL::Device::RegisterRWCb for callback function signature details
     * @see     Device register access methods for monitored operations
     */
    virtual void set_register_rw_callback(const char* name, AP_HAL::Device::RegisterRWCb cb) {}
};

}
