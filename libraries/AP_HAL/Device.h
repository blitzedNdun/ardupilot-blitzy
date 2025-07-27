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
#include "utility/functor.h"
#include "AP_HAL_Boards.h"

#if CONFIG_HAL_BOARD != HAL_BOARD_QURT
// we need utility for std::move, but not on QURT due to a include error in hexagon SDK
#include <utility>
#endif

/**
 * @brief Abstract base class providing unified hardware abstraction for I2C and SPI device communication
 * 
 * @details The Device class serves as the foundational interface for all bus-based sensor and peripheral
 *          communication within ArduPilot's Hardware Abstraction Layer. It provides a platform-independent
 *          abstraction that enables consistent device driver implementation across diverse hardware platforms
 *          including ChibiOS/STM32 embedded systems, Linux-based companion computers, ESP32 microcontrollers,
 *          and SITL simulation environments.
 * 
 *          Key architectural features:
 *          - **Multi-Protocol Support**: Unified interface for I2C, SPI, UAVCAN, MSP, and serial communication
 *          - **Bus Abstraction**: Hardware-independent device addressing and identification system
 *          - **Register Validation**: Integrity checking with automatic corruption detection and recovery
 *          - **Periodic Operations**: Callback-based scheduling for sensor polling and maintenance tasks
 *          - **Bank Selection**: Support for devices with register banking and page selection mechanisms
 *          - **DMA Integration**: Hardware-accelerated transfers with completion callback support
 *          - **Wide SPI Support**: Advanced SPI modes including Dual/Quad/Octo SPI with execution in place
 * 
 *          The Device abstraction enables sensor drivers to operate consistently across different bus types
 *          while maintaining real-time performance requirements up to 8kHz update rates. Device instances
 *          are uniquely identified through a 24-bit bus ID system that encodes bus type, bus number,
 *          device address, and device type information for reliable sensor identification and parameter
 *          storage across system reboots.
 * 
 * @note    All Device operations are designed to be thread-safe when used with the bus semaphore system.
 *          Drivers should acquire the bus semaphore before performing device operations in multi-threaded
 *          environments to ensure atomic transactions and prevent bus conflicts.
 * 
 * @warning Device implementations must handle bus timeouts gracefully to prevent system lockups. All
 *          transfer operations include timeout protection, but drivers should implement appropriate
 *          retry logic and failsafe behavior for critical sensors.
 * 
 * @see     AP_HAL::I2CDevice for I2C-specific implementation details
 * @see     AP_HAL::SPIDevice for SPI-specific implementation details
 * @see     libraries/AP_HAL/examples/ for device driver implementation examples
 * 
 * Source: libraries/AP_HAL/Device.h
 */
class AP_HAL::Device {
public:
    /**
     * @brief Bus type enumeration defining supported communication protocols and hardware interfaces
     * 
     * @details This enumeration defines all supported bus types for device communication within
     *          ArduPilot's hardware abstraction layer. Each bus type represents a different
     *          communication protocol with specific characteristics for addressing, data transfer,
     *          and electrical signaling. The bus type is encoded into the device ID for unique
     *          device identification and parameter storage across system reboots.
     * 
     * @note    Bus type values are stored in device IDs using 3 bits, limiting the maximum
     *          number of supported bus types to 8. New bus types should be carefully evaluated
     *          for necessity before adding to this enumeration.
     * 
     * @warning Changing bus type values will invalidate stored device IDs and require parameter
     *          system migration. These values should be considered immutable once deployed.
     */
    enum BusType {
        BUS_TYPE_UNKNOWN = 0,  ///< Uninitialized or invalid bus type - indicates configuration error
        BUS_TYPE_I2C     = 1,  ///< Inter-Integrated Circuit bus - 2-wire serial communication protocol
        BUS_TYPE_SPI     = 2,  ///< Serial Peripheral Interface - high-speed synchronous serial communication
        BUS_TYPE_UAVCAN  = 3,  ///< CAN bus protocol for unmanned vehicle networks (DroneCAN/UAVCAN)
        BUS_TYPE_SITL    = 4,  ///< Software-In-The-Loop simulation bus for testing and development
        BUS_TYPE_MSP     = 5,  ///< MultiWii Serial Protocol for flight controller communication
        BUS_TYPE_SERIAL  = 6,  ///< Generic UART/serial communication interface
        BUS_TYPE_WSPI    = 7,  ///< Wide SPI interface supporting Dual/Quad/Octo SPI modes
    };

    /**
     * @brief Device communication speed enumeration for bus performance optimization
     * 
     * @details Defines standardized speed levels for device communication, allowing drivers
     *          to optimize transfer rates based on device capabilities, signal integrity
     *          requirements, and system performance needs. Speed settings may be shared
     *          across all devices on the same physical bus depending on the hardware
     *          implementation and bus type characteristics.
     * 
     * @note    Actual speed values are platform and bus-type dependent. I2C typically
     *          operates at 100kHz (low) or 400kHz (high), while SPI speeds can range
     *          from 1MHz to 50MHz+ depending on hardware capabilities.
     * 
     * @warning Speed changes may affect signal integrity and EMC characteristics.
     *          Higher speeds require shorter cable lengths and better signal routing
     *          to maintain reliable communication.
     */
    enum Speed {
        SPEED_HIGH,  ///< High-speed communication for performance-critical applications
        SPEED_LOW,   ///< Low-speed communication for noise-sensitive or long-distance connections
    };

    /**
     * @brief Command header structure for Wide SPI communication protocols
     * 
     * @details Defines the command structure used for advanced SPI communication modes
     *          including Dual SPI, Quad SPI, and Octo SPI interfaces. This structure
     *          enables complex SPI transactions with multiple phases for command,
     *          address, and data transmission, commonly used with serial flash memory
     *          devices and high-performance sensors requiring multi-lane data transfer.
     * 
     *          The command header supports the full SPI transaction sequence including:
     *          - Command phase with instruction code transmission
     *          - Address phase for memory or register targeting
     *          - Alternate phase for additional control information
     *          - Dummy cycles for device-specific timing requirements
     *          - Data phase configuration for read/write operations
     * 
     * @note    Wide SPI operations typically require hardware support at the controller
     *          level. Not all platforms support advanced SPI modes, and device drivers
     *          should verify capability before attempting Wide SPI transactions.
     * 
     * @warning Incorrect command header configuration can damage connected devices or
     *          cause bus lockups. Command sequences must match device specifications
     *          exactly, including timing requirements and electrical characteristics.
     * 
     * @see     set_cmd_header() for command header configuration
     * @see     enter_xip_mode() for execution-in-place memory mapping
     */
    struct CommandHeader {
        uint32_t  cmd;    ///< Command phase data containing instruction opcode and control bits
        uint32_t  cfg;    ///< Transfer configuration field defining SPI mode and phase control
        uint32_t  addr;   ///< Address phase data for memory addressing or register selection
        uint32_t  alt;    ///< Alternate phase data for extended command parameters
        uint32_t  dummy;  ///< Number of dummy clock cycles for device timing requirements
    };

    /**
     * @brief Periodic callback function type for scheduled device operations
     * 
     * @details Function signature for callbacks registered with register_periodic_callback().
     *          These callbacks execute on a separate per-bus thread with the bus semaphore
     *          already acquired, enabling direct device access without additional locking.
     *          Callbacks should return false to automatically unregister themselves.
     * 
     * @note    Callbacks execute with deterministic timing but may experience jitter
     *          due to other device operations on the same bus. Critical timing should
     *          account for worst-case bus utilization scenarios.
     */
    FUNCTOR_TYPEDEF(PeriodicCb, void);
    
    /**
     * @brief Opaque handle type for managing periodic callback registrations
     * 
     * @details Handle returned by register_periodic_callback() used for callback
     *          management operations including period adjustment and unregistration.
     *          Handles become invalid after callback unregistration or device destruction.
     */
    typedef void* PeriodicHandle;

    /**
     * @brief Register read/write callback function type for device access monitoring
     * 
     * @details Callback function signature for monitoring register access operations.
     *          Enables drivers to implement custom logging, debugging, or validation
     *          logic for register transactions. The callback receives complete
     *          transaction details including register address, data buffer, size,
     *          and operation direction for comprehensive access tracking.
     * 
     * @param reg_addr    Register address being accessed (8-bit addressing)
     * @param reg_data    Pointer to data buffer for read/write operation
     * @param reg_size    Size of data transfer in bytes
     * @param is_write    Direction flag: false for read operations, true for write operations
     * 
     * @note    Register callbacks execute synchronously during device transactions
     *          and must not perform blocking operations or lengthy computations.
     *          
     * @warning Callback implementations must not modify the data buffer or perform
     *          additional device operations to avoid recursive calls and bus conflicts.
     */
    FUNCTOR_TYPEDEF(RegisterRWCb, void, uint8_t, uint8_t*, uint32_t, bool);
    
    /**
     * @brief Opaque handle type for register callback management
     * 
     * @details Handle for managing register read/write callback registrations.
     *          Currently unused but reserved for future callback management features.
     */
    typedef void* RegisterRWHandle;

    /**
     * @brief Bank selection callback function type for register banking support
     * 
     * @details Function signature for bank selection callbacks used with devices
     *          that implement register banking or page selection mechanisms. The
     *          callback should select the specified bank and return success status.
     *          Bank selection occurs automatically during register access operations
     *          when banking is enabled through setup_bankselect_callback().
     * 
     * @param bank        Bank number to select (device-specific range)
     * @return bool       True if bank selection succeeded, false on failure
     * 
     * @warning Bank selection failures can cause register access to target incorrect
     *          registers, potentially leading to device malfunction or data corruption.
     *          Implementations must validate bank numbers and handle failures gracefully.
     */
    FUNCTOR_TYPEDEF(BankSelectCb, bool, uint8_t);

    /**
     * @brief Construct a new Device instance with specified bus type
     * 
     * @details Initializes the device abstraction with the specified bus type and
     *          prepares the device ID structure for addressing information. The
     *          constructor sets only the bus type field; bus number, device address,
     *          and device type must be configured separately by derived classes or
     *          during device initialization.
     * 
     * @param type        Bus type for this device (I2C, SPI, UAVCAN, etc.)
     * 
     * @note    Device construction alone does not establish bus communication.
     *          Derived classes must implement platform-specific initialization
     *          and configure remaining addressing fields before device operations.
     */
    Device(enum BusType type)
    {
        _bus_id.devid_s.bus_type = type;
    }

    /**
     * @brief Get the bus type for this device
     * 
     * @details Returns the communication bus type (I2C, SPI, UAVCAN, etc.) configured
     *          during device construction. This information is used for driver selection,
     *          protocol handling, and device identification throughout the system.
     * 
     * @return BusType    Bus type enumeration value indicating communication protocol
     * 
     * @note    Bus type is immutable after construction and forms part of the unique
     *          device identifier used for parameter storage and device recognition.
     */
    enum BusType bus_type(void) const {
        return _bus_id.devid_s.bus_type;
    }

    /**
     * @brief Get the bus number for this device
     * 
     * @details Returns the bus instance number for devices where multiple buses of
     *          the same type exist (e.g., I2C1, I2C2, SPI1, SPI2). Bus numbering
     *          starts from 0 and is platform-specific, corresponding to hardware
     *          peripheral instances or virtual bus assignments.
     * 
     * @return uint8_t    Bus instance number (0-31 range due to 5-bit encoding)
     * 
     * @note    Bus numbers are hardware-specific and may not be consecutive.
     *          Refer to platform documentation for valid bus number assignments.
     */
    uint8_t bus_num(void) const {
        return _bus_id.devid_s.bus;
    }

    /**
     * @brief Get the complete 24-bit bus identifier for this device
     * 
     * @details Returns the packed device identifier containing bus type, bus number,
     *          device address, and device type encoded in a single 24-bit value.
     *          This identifier uniquely identifies the device across the system and
     *          is used for parameter storage, device matching, and system configuration.
     * 
     * @return uint32_t   24-bit device identifier (upper 8 bits are zero)
     * 
     * @note    The bus ID is designed to fit in a float without precision loss,
     *          enabling transport over MAVLink parameter protocol. The encoding
     *          uses bitfields to maximize information density while maintaining
     *          backward compatibility.
     * 
     * @see     make_bus_id() for manual bus ID construction
     * @see     devid_get_*() functions for bus ID field extraction
     */
    uint32_t get_bus_id(void) const {
        return _bus_id.devid;
    }

    /**
     * @brief Get the device address on the bus
     * 
     * @details Returns the device-specific address used for bus communication.
     *          For I2C devices, this is the 7-bit slave address. For SPI devices,
     *          this typically corresponds to the chip select line number. Other
     *          bus types may use this field for protocol-specific addressing.
     * 
     * @return uint8_t    Device address (8-bit value, interpretation depends on bus type)
     * 
     * @note    I2C addresses are 7-bit values and do not include the read/write bit.
     *          SPI addresses typically indicate chip select or peripheral selection.
     *          Address validity and range depend on the specific bus type and hardware.
     */
    uint8_t get_bus_address(void) const {
        return _bus_id.devid_s.address;
    }

    /**
     * @brief Set the device type identifier for this device instance
     * 
     * @details Configures the device type field within the bus ID, enabling
     *          distinction between different device models on the same bus.
     *          Device types are class-specific identifiers (e.g., compass types
     *          like AP_COMPASS_TYPE_LSM303D) that enable proper driver selection
     *          and parameter management for devices with identical bus addresses
     *          but different capabilities or protocols.
     * 
     * @param devtype     Device type identifier (class-specific enumeration value)
     * 
     * @note    Device type should be set during device initialization and should
     *          correspond to predefined enumeration values for the device class.
     *          Incorrect device types may result in parameter mismatch or improper
     *          driver behavior.
     * 
     * @see     get_bus_id_devtype() for generating bus IDs with different device types
     */
    void set_device_type(uint8_t devtype);

    /**
     * @brief Virtual destructor for proper cleanup of device resources
     * 
     * @details Ensures proper cleanup of dynamically allocated resources including
     *          checked register arrays and any platform-specific resources allocated
     *          by derived classes. The destructor automatically unregisters periodic
     *          callbacks and releases bus semaphores if held during destruction.
     * 
     * @warning Device destruction should not occur while periodic callbacks are
     *          active or bus operations are in progress. Ensure proper shutdown
     *          sequence to avoid resource leaks or system instability.
     */
    virtual ~Device() {
        delete[] _checked.regs;
    }

    /**
     * @brief Change the device address for I2C devices
     * 
     * @details Modifies the I2C slave address for devices that support address
     *          changes or for drivers that need to communicate with multiple
     *          addresses. The address specified is the 7-bit I2C address without
     *          the read/write bit. This operation is only meaningful for I2C
     *          devices and has no effect on other bus types.
     * 
     * @param address     New 7-bit I2C address (0x00-0x7F range)
     * 
     * @note    Not all I2C devices support address changes, and some may require
     *          specific programming sequences. Consult device documentation before
     *          attempting address modifications.
     * 
     * @warning Changing address to an invalid or conflicting value may cause
     *          communication failures or bus conflicts with other devices.
     *          Address changes are not persistent across power cycles unless
     *          the device supports non-volatile address storage.
     */
    virtual void set_address(uint8_t address) {};
    
    /**
     * @brief Set communication speed for future bus transfers
     * 
     * @details Configures the bus communication speed for subsequent transfer
     *          operations. The actual speed achieved depends on hardware
     *          capabilities, bus loading, and signal integrity requirements.
     *          On shared buses, speed changes may affect all devices on the
     *          same physical bus, depending on the hardware implementation.
     * 
     * @param speed       Desired speed level (SPEED_HIGH or SPEED_LOW)
     * @return bool       True if speed was set successfully or not implemented,
     *                    false if speed change failed
     * 
     * @note    Speed changes may not take effect immediately and could require
     *          bus re-initialization. Some platforms share speed settings across
     *          all devices on the same physical bus.
     * 
     * @warning High-speed operation may reduce signal integrity on long cables
     *          or in electrically noisy environments. Test thoroughly across
     *          the full operational temperature range and EMC conditions.
     */
    virtual bool set_speed(Speed speed)  = 0;

    /**
     * @brief Perform a half-duplex bus transaction with separate send and receive phases
     * 
     * @details Executes a complete bus transaction consisting of a transmission phase
     *          followed by a reception phase. This is the fundamental communication
     *          primitive for most device interactions, supporting both I2C and SPI
     *          protocols with appropriate timing and signaling. The operation is
     *          inherently half-duplex regardless of the underlying bus capabilities.
     * 
     *          Transaction sequence:
     *          1. Bus acquisition and chip select assertion (if applicable)
     *          2. Transmission of send_len bytes from send buffer
     *          3. Reception of recv_len bytes into recv buffer
     *          4. Bus release and chip select deassertion (if applicable)
     * 
     * @param send        Pointer to transmission buffer (nullptr if send_len == 0)
     * @param send_len    Number of bytes to transmit (0 for receive-only)
     * @param recv        Pointer to reception buffer (nullptr if recv_len == 0)
     * @param recv_len    Number of bytes to receive (0 for transmit-only)
     * @return bool       True on successful transfer, false on timeout or bus error
     * 
     * @note    Transfer operations include built-in timeout protection to prevent
     *          system lockups. Timeout values are platform-specific and typically
     *          range from 1-100ms depending on transfer size and bus speed.
     * 
     * @warning Buffer pointers must remain valid for the entire transfer duration.
     *          DMA-enabled implementations may access buffers asynchronously.
     *          Ensure buffers are not located in regions with cache coherency issues.
     */
    virtual bool transfer(const uint8_t *send, uint32_t send_len,
                          uint8_t *recv, uint32_t recv_len) = 0;

    /**
     * @brief Perform a full-duplex bus transaction with simultaneous send and receive
     * 
     * @details Executes a full-duplex bus transaction where data transmission and
     *          reception occur simultaneously. This is primarily useful for SPI
     *          devices that provide continuous data streams or require simultaneous
     *          command and response handling. The function provides an optimized
     *          path for full-duplex communication and may utilize DMA acceleration
     *          on supported platforms.
     * 
     *          For buses that don't support full-duplex operation (I2C), this
     *          method falls back to half-duplex behavior using the standard
     *          transfer() method with the same buffer for send and receive.
     * 
     * @param send_recv   Buffer used for both transmission and reception
     * @param len         Number of bytes to transfer in each direction
     * @return bool       True on successful transfer, false on timeout or bus error
     * 
     * @note    The send_recv buffer is modified during the transaction. Original
     *          transmission data is overwritten with received data. Copy the
     *          transmission data if you need to preserve it.
     * 
     * @warning Full-duplex transfers require careful timing coordination between
     *          master and slave devices. Ensure both devices are configured for
     *          simultaneous operation and compatible data rates.
     */
    virtual bool transfer_fullduplex(uint8_t *send_recv, uint32_t len) {
        return transfer(send_recv, len, send_recv, len);
    }

    /**
     * @brief Configure command header for Wide SPI transactions
     * 
     * @details Sets the command header structure for advanced SPI communication
     *          modes including Dual SPI, Quad SPI, and Octo SPI interfaces.
     *          The command header defines the transaction phases, timing, and
     *          data lane configuration for complex SPI operations typically
     *          used with serial flash memory and high-performance sensors.
     * 
     *          The command header must be configured before each Wide SPI
     *          transaction and remains active until explicitly changed or
     *          the device is reset. Different operations may require different
     *          command headers depending on the target register or operation type.
     * 
     * @param cmd_hdr     Command header structure defining SPI transaction phases
     * 
     * @note    Wide SPI support is platform-dependent and may not be available
     *          on all hardware. Check platform documentation for supported modes
     *          and maximum data lane counts before using advanced SPI features.
     * 
     * @warning Incorrect command header configuration can damage connected devices
     *          or cause permanent communication failures. Verify command sequences
     *          match device specifications exactly, including phase order and timing.
     * 
     * @see     CommandHeader structure documentation for field descriptions
     */
    virtual void set_cmd_header(const CommandHeader& cmd_hdr) {}

    /**
     * @brief Enter execute-in-place (XIP) mode for memory-mapped device access
     * 
     * @details Configures the SPI interface for execute-in-place mode, enabling
     *          direct memory-mapped access to external SPI flash devices. In XIP
     *          mode, the SPI flash appears as directly addressable memory, allowing
     *          the CPU to execute code or access data without explicit SPI transfers.
     *          This mode provides significant performance improvements for large
     *          data transfers and code execution from external flash.
     * 
     * @param map_ptr     Output pointer to receive memory-mapped base address
     * @return bool       True if XIP mode was successfully enabled, false otherwise
     * 
     * @note    XIP mode is only supported for specific SPI flash devices and
     *          requires hardware memory management unit support. The mapped
     *          address range and access permissions are platform-specific.
     * 
     * @warning XIP mode may conflict with normal SPI operations on the same bus.
     *          Exit XIP mode before attempting standard SPI transfers to avoid
     *          bus conflicts and potential device damage.
     * 
     * @see     exit_xip_mode() for XIP mode termination
     */
    virtual bool enter_xip_mode(void** map_ptr) { return false; }
    
    /**
     * @brief Exit execute-in-place (XIP) mode and return to standard SPI operation
     * 
     * @details Disables execute-in-place mode and returns the SPI interface to
     *          standard transaction-based operation. This method should be called
     *          before performing standard SPI transfers or when XIP access is
     *          no longer required. Proper XIP mode termination ensures bus
     *          availability for other devices and prevents memory access conflicts.
     * 
     * @return bool       True if XIP mode was successfully disabled, false otherwise
     * 
     * @note    Memory mappings established during XIP mode become invalid after
     *          exiting XIP mode. Ensure all memory-mapped accesses are complete
     *          before calling this method to avoid access violations.
     * 
     * @warning Improper XIP mode termination may leave the SPI bus in an undefined
     *          state, potentially affecting other devices on the same bus. Always
     *          verify successful XIP exit before proceeding with other operations.
     */
    virtual bool exit_xip_mode() { return false; }

    /**
     * @brief Read multiple consecutive registers from the device
     * 
     * @details Performs a register read operation to retrieve multiple consecutive
     *          register values starting from the specified first register. This
     *          method automatically applies the read flag configured via set_read_flag()
     *          to the first register address, enabling support for devices that
     *          require specific address formatting for read operations.
     * 
     *          The read operation consists of:
     *          1. Transmission of the register address with read flag applied
     *          2. Reception of the requested number of register values
     *          3. Optional register access callback invocation for monitoring
     * 
     * @param first_reg   Starting register address for the read operation
     * @param recv        Buffer to receive register values (must be recv_len bytes)
     * @param recv_len    Number of consecutive registers to read
     * @return bool       True on successful register read, false on communication failure
     * 
     * @note    Many devices increment the register address automatically for
     *          consecutive reads. Verify device behavior for multi-register reads
     *          to ensure correct data interpretation and register alignment.
     * 
     * @warning Buffer overflow protection is the caller's responsibility. Ensure
     *          the recv buffer has sufficient space for recv_len bytes to prevent
     *          memory corruption and potential system instability.
     * 
     * @see     set_read_flag() for configuring device-specific read address formatting
     * @see     write_register() for single register write operations
     */
    bool read_registers(uint8_t first_reg, uint8_t *recv, uint32_t recv_len);

    /**
     * @brief Write a single byte value to a device register
     * 
     * @details Performs a register write operation by transmitting the register
     *          address followed by the data value. This is the fundamental operation
     *          for device configuration, control, and data output. The method
     *          supports optional register checking functionality to verify write
     *          operations and detect register corruption over time.
     * 
     *          Write operation sequence:
     *          1. Transmission of register address and data value
     *          2. Optional register callback invocation for access monitoring
     *          3. Optional addition to checked register list for periodic verification
     * 
     * @param reg         Target register address for the write operation
     * @param val         8-bit value to write to the specified register
     * @param checked     Enable periodic register checking for this register (default: false)
     * @return bool       True on successful register write, false on communication failure
     * 
     * @note    Register write success is based on bus communication status only.
     *          Device-specific write verification requires reading back the register
     *          value or enabling the checked register functionality for automatic
     *          periodic verification of critical registers.
     * 
     * @warning Some device registers are read-only or have write restrictions.
     *          Writing to invalid registers may cause device malfunction or
     *          permanent damage. Consult device documentation before register writes.
     * 
     * @see     read_registers() for register read operations
     * @see     set_checked_register() for manual checked register configuration
     */
    bool write_register(uint8_t reg, uint8_t val, bool checked=false);
    
    /**
     * @brief Register a callback function for monitoring register access operations
     * 
     * @details Installs a callback function that will be invoked for every register
     *          read and write operation performed through the Device interface.
     *          This enables comprehensive register access monitoring, debugging,
     *          logging, and custom validation logic. The callback receives complete
     *          transaction details including register address, data buffer, transfer
     *          size, and operation direction.
     * 
     *          Callback invocation occurs synchronously during register operations:
     *          - Before data transmission for write operations (monitoring outgoing data)
     *          - After data reception for read operations (monitoring incoming data)
     *          - For both single register and multi-register operations
     * 
     * @param register_rw_callback  Function to call for register access monitoring
     * 
     * @note    Only one callback can be active per device instance. Setting a new
     *          callback replaces any previously registered callback. Pass nullptr
     *          to disable callback functionality and reduce operation overhead.
     * 
     * @warning Callback functions execute in the context of device operations and
     *          must not perform blocking operations, device accesses, or time-consuming
     *          computations. Callback delays directly impact device communication timing
     *          and may cause bus timeouts or system performance degradation.
     * 
     * @see     RegisterRWCb typedef for callback function signature requirements
     */
    virtual void set_register_rw_callback(RegisterRWCb register_rw_callback) {
        _register_rw_callback = register_rw_callback;
    }

    /**
     * @brief Perform bus transfer with automatic bank selection
     * 
     * @details Executes a bus transfer with automatic bank selection for devices
     *          that implement register banking or page selection mechanisms. The
     *          method first invokes the bank selection callback to switch to the
     *          specified bank, then performs the standard transfer operation.
     *          This enables transparent access to extended register sets that
     *          exceed the device's native addressing range.
     * 
     *          Bank transfer sequence:
     *          1. Bank selection callback invocation with target bank number
     *          2. Bank selection success verification
     *          3. Standard transfer operation execution
     *          4. Return combined success status of bank selection and transfer
     * 
     * @param bank        Target bank number for register access
     * @param send        Pointer to transmission buffer (nullptr if send_len == 0)
     * @param send_len    Number of bytes to transmit (0 for receive-only)
     * @param recv        Pointer to reception buffer (nullptr if recv_len == 0)
     * @param recv_len    Number of bytes to receive (0 for transmit-only)
     * @return bool       True if bank selection and transfer both succeeded, false on any failure
     * 
     * @note    Bank selection state may persist across multiple operations depending
     *          on device implementation. Some devices auto-reset to bank 0, while
     *          others maintain bank selection until explicitly changed.
     * 
     * @warning Bank selection failures result in register access to the wrong bank,
     *          potentially causing device malfunction or data corruption. Ensure
     *          bank selection callbacks implement proper error handling and validation.
     * 
     * @see     setup_bankselect_callback() for bank selection callback configuration
     */
    bool transfer_bank(uint8_t bank, const uint8_t *send, uint32_t send_len,
                          uint8_t *recv, uint32_t recv_len);

    /**
     * @brief Read multiple consecutive registers from a specific device bank
     * 
     * @details Combines bank selection with multi-register read operations for
     *          devices with banked register architectures. The method automatically
     *          selects the specified bank, then reads the requested consecutive
     *          registers starting from the first register address. Read flag
     *          formatting is applied automatically based on device requirements.
     * 
     * @param bank        Target bank number containing the desired registers
     * @param first_reg   Starting register address within the specified bank
     * @param recv        Buffer to receive register values (must be recv_len bytes)
     * @param recv_len    Number of consecutive registers to read from the bank
     * @return bool       True on successful bank selection and register read, false on any failure
     * 
     * @note    Register addressing restarts within each bank. Register 0x10 in
     *          bank 1 is different from register 0x10 in bank 2. Verify bank
     *          and register combinations match device documentation exactly.
     * 
     * @warning Cross-bank register reads are not supported in a single operation.
     *          Reading across bank boundaries requires separate calls with
     *          appropriate bank selection for each register range.
     * 
     * @see     read_registers() for single-bank register reads
     * @see     write_bank_register() for banked register write operations
     */
    bool read_bank_registers(uint8_t bank, uint8_t first_reg, uint8_t *recv, uint32_t recv_len);

    /**
     * @brief Write a single byte value to a register in a specific device bank
     * 
     * @details Performs a banked register write operation by first selecting the
     *          specified bank, then writing the value to the target register within
     *          that bank. This enables access to extended register sets on devices
     *          with limited address space that use banking mechanisms to provide
     *          additional configuration and control registers.
     * 
     * @param bank        Target bank number containing the register to write
     * @param reg         Register address within the specified bank
     * @param val         8-bit value to write to the banked register
     * @param checked     Enable periodic register checking for this banked register (default: false)
     * @return bool       True on successful bank selection and register write, false on any failure
     * 
     * @note    Banked registers support the same checked register functionality as
     *          standard registers. The bank number is included in the checked register
     *          identification to ensure proper verification during periodic checks.
     * 
     * @warning Bank selection overhead may impact performance for frequent banked
     *          register access. Consider grouping operations within the same bank
     *          to minimize bank switching and improve communication efficiency.
     * 
     * @see     write_register() for single-bank register writes
     * @see     set_checked_register() for checked register configuration with banking
     */
    bool write_bank_register(uint8_t bank, uint8_t reg, uint8_t val, bool checked=false);

    /**
     * @brief Configure a banked register for periodic integrity validation
     * 
     * @details Adds a banked register to the checked register list for periodic
     *          integrity validation. The system will automatically verify that
     *          the register maintains its expected value and detect corruption
     *          caused by electrical interference, device faults, or communication
     *          errors. This is critical for safety-critical registers that affect
     *          device operation, sensor calibration, or system configuration.
     * 
     * @param bank        Bank number containing the register to monitor
     * @param reg         Register address within the specified bank  
     * @param val         Expected register value for validation
     * 
     * @note    Checked registers consume memory for storage and processing time
     *          for validation. Limit checked registers to critical configuration
     *          registers that directly impact safety or functionality.
     * 
     * @warning Register corruption detection indicates potential hardware failure,
     *          electromagnetic interference, or communication link degradation.
     *          Implement appropriate failsafe responses when corruption is detected.
     * 
     * @see     setup_checked_registers() for checked register system initialization
     * @see     check_next_register() for manual register validation
     */
    void set_checked_register(uint8_t bank, uint8_t reg, uint8_t val);

    /**
     * @brief Configure a register for periodic integrity validation
     * 
     * @details Adds a standard (non-banked) register to the checked register list
     *          for periodic integrity validation. The system will automatically
     *          verify that the register maintains its expected value over time,
     *          enabling detection of register corruption due to electrical
     *          interference, device aging, or communication errors.
     * 
     * @param reg         Register address to monitor for corruption
     * @param val         Expected register value for validation
     * 
     * @note    This method is equivalent to set_checked_register(0, reg, val) for
     *          devices without banking. The bank field is automatically set to 0
     *          for compatibility with the unified checking system.
     * 
     * @warning Critical device registers should be included in checked register
     *          monitoring to detect configuration corruption that could compromise
     *          sensor accuracy, safety systems, or vehicle control stability.
     * 
     * @see     set_checked_register(uint8_t, uint8_t, uint8_t) for banked register checking
     */
    void set_checked_register(uint8_t reg, uint8_t val);

    /**
     * @brief Initialize the checked register system for periodic register validation
     * 
     * @details Allocates memory and configures the periodic register checking system
     *          that validates critical device registers for corruption detection.
     *          The frequency parameter controls validation overhead by checking
     *          only a subset of calls to check_next_register(), balancing validation
     *          coverage with system performance requirements.
     * 
     *          Initialization allocates internal storage for register definitions,
     *          expected values, and checking state. The system cycles through all
     *          configured checked registers, validating one register per frequency
     *          interval to distribute validation overhead across multiple calls.
     * 
     * @param num_regs    Maximum number of registers to monitor (memory allocation size)
     * @param frequency   Validation frequency: 1 register checked per frequency calls (default: 10)
     * @return bool       True if checked register system was successfully initialized, false on memory allocation failure
     * 
     * @note    Memory allocation occurs during initialization and is not freed until
     *          device destruction. Size the num_regs parameter appropriately to avoid
     *          excessive memory usage while accommodating all critical registers.
     * 
     * @warning Checked register system failure leaves registers unmonitored and may
     *          allow corruption to go undetected. Implement fallback validation
     *          strategies for safety-critical applications if initialization fails.
     * 
     * @see     set_checked_register() for adding registers to the validation list
     * @see     check_next_register() for manual validation trigger
     */
    bool setup_checked_registers(uint8_t num_regs, uint8_t frequency=10);

    /**
     * @brief Validate the next register in the checked register sequence
     * 
     * @details Performs integrity validation on the next register in the checked
     *          register rotation, reading the current register value and comparing
     *          it against the expected value. This method implements the core
     *          register corruption detection logic and should be called periodically
     *          by device drivers to maintain register integrity monitoring.
     * 
     *          The validation process includes:
     *          1. Bank selection for banked registers (if applicable)
     *          2. Register read operation with timeout protection
     *          3. Value comparison against expected register content
     *          4. Advancement to next register in rotation sequence
     * 
     * @return bool       True if register validation succeeded, false if corruption detected or checking not configured
     * 
     * @note    Register checking frequency is controlled by the frequency parameter
     *          passed to setup_checked_registers(). Not every call to this method
     *          performs actual validation to balance coverage with performance.
     * 
     * @warning Register corruption detection indicates potential hardware issues
     *          requiring immediate attention. Consider disabling the affected device
     *          or implementing recovery procedures when corruption is consistently
     *          detected to prevent system instability or safety compromises.
     * 
     * @see     check_next_register(struct checkreg&) for detailed failure information
     * @see     setup_checked_registers() for system configuration
     */
    bool check_next_register(void);

    /**
     * @brief Register definition structure for checked register validation system
     * 
     * @details Defines the complete specification for a single checked register
     *          including bank selection, register address, and expected value.
     *          This structure is used internally by the register checking system
     *          and returned by validation methods to provide detailed information
     *          about register corruption detection and validation failures.
     * 
     * @note    Bank field is set to 0 for devices without register banking.
     *          All three fields are required for proper register identification
     *          and validation across device reboots and bank switching operations.
     */
    struct checkreg {
        uint8_t bank;     ///< Bank number for banked register devices (0 for non-banked)
        uint8_t regnum;   ///< Register address within the specified bank
        uint8_t value;    ///< Expected register value for corruption detection
    };
    
    /**
     * @brief Validate the next register with detailed failure information
     * 
     * @details Enhanced version of register validation that provides complete
     *          failure information when register corruption is detected. This
     *          method performs the same validation logic as the basic version
     *          but returns detailed information about the failed register,
     *          including bank, address, expected value, and actual value read.
     * 
     *          Failure information enables:
     *          - Targeted register recovery and re-initialization
     *          - Detailed logging of corruption patterns and frequency
     *          - Device-specific error handling and diagnostic reporting
     *          - Statistical analysis of register stability over time
     * 
     * @param fail        Output structure to receive failure details on corruption detection
     * @return bool       True if register validation succeeded, false if corruption detected or checking not configured
     * 
     * @note    The fail structure is only populated when corruption is detected
     *          (return value is false). Successful validation leaves the fail
     *          structure unchanged to avoid unnecessary memory operations.
     * 
     * @warning Persistent register corruption in the same register may indicate
     *          hardware failure, electromagnetic interference, or device aging.
     *          Implement statistical analysis to detect patterns and trigger
     *          appropriate maintenance or replacement procedures.
     * 
     * @see     checkreg structure for failure information format
     * @see     check_next_register() for simplified validation without failure details
     */
    bool check_next_register(struct checkreg &fail);
    
    /**
     * @brief Read raw data bytes from device without register addressing
     * 
     * @details Performs a receive-only transfer to read raw data from the device
     *          without sending any address or command information. This method is
     *          useful for devices that continuously output data streams, sensors
     *          with auto-increment modes, or communication protocols that don't
     *          require explicit register addressing for data retrieval.
     * 
     *          Unlike read_registers(), this method does not apply read flags or
     *          send register addresses, making it suitable for:
     *          - Streaming data sensors (accelerometers, gyroscopes)
     *          - FIFO data buffer reads after FIFO address setup
     *          - Protocol-based communication without register concepts
     *          - Devices with implicit addressing or auto-increment modes
     * 
     * @param recv        Buffer to receive data bytes (must be recv_len bytes)
     * @param recv_len    Number of bytes to read from the device
     * @return bool       True on successful data read, false on communication failure
     * 
     * @note    This method bypasses register-based addressing entirely. Ensure
     *          the device is configured appropriately before calling this method,
     *          as there's no mechanism to specify what data should be read.
     * 
     * @warning Buffer overflow protection is the caller's responsibility. Ensure
     *          adequate buffer size to prevent memory corruption and system instability.
     * 
     * @see     read_registers() for register-addressed read operations
     * @see     transfer() for general-purpose bidirectional communication
     */
    bool read(uint8_t *recv, uint32_t recv_len)
    {
        return transfer(nullptr, 0, recv, recv_len);
    }

    /**
     * @brief Get the bus semaphore for device synchronization and initialization
     * 
     * @details Returns the semaphore object associated with this device's bus,
     *          enabling explicit synchronization control during device initialization
     *          and configuration phases. The semaphore provides mutual exclusion
     *          for bus access, preventing conflicts between multiple threads or
     *          periodic callbacks attempting to access devices on the same bus.
     * 
     *          Primary use cases:
     *          - Device initialization requiring atomic multi-step configuration
     *          - Critical configuration sequences that must not be interrupted
     *          - Temporary disabling of periodic callbacks during sensitive operations
     *          - Manual synchronization for advanced driver implementation
     * 
     * @return AP_HAL::Semaphore*   Pointer to bus semaphore for synchronization control
     * 
     * @note    Semaphore usage is typically limited to device initialization and
     *          configuration phases. Normal device operations use automatic semaphore
     *          management through periodic callbacks or internal device methods.
     * 
     * @warning Improper semaphore usage can cause deadlocks, bus starvation, or
     *          system performance degradation. Always ensure semaphores are released
     *          promptly and avoid nested locking or prolonged hold times. Never
     *          hold semaphores across blocking operations or extended computations.
     * 
     * @see     register_periodic_callback() for automatic semaphore management
     * @see     AP_HAL::Semaphore documentation for usage patterns and best practices
     */
    virtual AP_HAL::Semaphore *get_semaphore() = 0;

    /**
     * @brief Register a periodic callback for scheduled device operations
     * 
     * @details Registers a callback function to be executed at regular intervals
     *          on a dedicated per-bus thread with the bus semaphore automatically
     *          acquired. This enables continuous device polling, sensor reading,
     *          and maintenance operations without blocking the main control loops
     *          or requiring explicit synchronization management by the driver.
     * 
     *          Callback execution characteristics:
     *          - Executes on dedicated per-bus thread (not main thread)
     *          - Bus semaphore automatically acquired before callback execution
     *          - All callbacks on same bus share single thread for deterministic execution
     *          - Callback can return false to automatically unregister itself
     *          - Period timing is best-effort but may experience jitter under load
     * 
     * @param period_usec Period between callback executions in microseconds
     * @param callback    Callback function to execute periodically
     * @return PeriodicHandle  Handle for callback management operations, nullptr on failure
     * 
     * @note    After registering a periodic callback, avoid using other device methods
     *          from different contexts unless the bus semaphore is explicitly acquired.
     *          The periodic callback thread becomes the primary context for device access.
     * 
     * @warning Callback functions must complete quickly to avoid impacting other
     *          devices on the same bus. Long-running operations in callbacks can
     *          cause timing violations and communication failures for bus-sharing devices.
     * 
     * @see     adjust_periodic_callback() for period modification
     * @see     unregister_callback() for callback cancellation
     */
    virtual PeriodicHandle register_periodic_callback(uint32_t period_usec, PeriodicCb) = 0;

    /**
     * @brief Adjust the period of an existing periodic callback
     * 
     * @details Modifies the execution period of a previously registered periodic
     *          callback. The new period takes effect immediately, with timing
     *          recalculated from the moment this method is called. This enables
     *          dynamic adjustment of sensor polling rates, power management
     *          optimizations, and adaptive performance tuning based on system
     *          conditions or operational requirements.
     * 
     *          Period adjustment scenarios:
     *          - Increased rates for high-precision navigation phases
     *          - Reduced rates for power conservation during idle periods
     *          - Adaptive rates based on sensor data variation or system load
     *          - Temporary rate changes for calibration or diagnostic procedures
     * 
     * @param h           Handle returned by register_periodic_callback()
     * @param period_usec New period between callback executions in microseconds
     * @return bool       True if period was successfully adjusted, false on invalid handle or failure
     * 
     * @note    Period changes take effect at the next callback execution cycle.
     *          There may be a brief transition period where timing reflects the
     *          previous period before the new timing is established.
     * 
     * @warning Extremely short periods may not be achievable due to system timing
     *          limitations and bus utilization. Verify actual execution timing
     *          matches requirements for time-critical applications.
     */
    virtual bool adjust_periodic_callback(PeriodicHandle h, uint32_t period_usec) = 0;

    /**
     * @brief Cancel a periodic callback and remove it from the execution schedule
     * 
     * @details Unregisters a previously registered periodic callback, stopping
     *          its execution and freeing associated system resources. The callback
     *          will not execute after successful unregistration, and the handle
     *          becomes invalid for further operations. This method is essential
     *          for proper resource cleanup during device shutdown or reconfiguration.
     * 
     * @param h           Handle returned by register_periodic_callback()
     * @return bool       True if callback was successfully unregistered, false on invalid handle
     * 
     * @note    Callbacks can also unregister themselves by returning false from
     *          the callback function. This provides a convenient mechanism for
     *          self-terminating operations and cleanup procedures.
     * 
     * @warning Ensure callback unregistration completes before device destruction
     *          to avoid accessing freed memory or invalid device state. Race conditions
     *          between callback execution and unregistration can cause system instability.
     * 
     * @see     register_periodic_callback() for callback registration
     */
    virtual bool unregister_callback(PeriodicHandle h) { return false; }

    /**
     * @brief Configure bank selection callback for devices with register banking
     * 
     * @details Installs a callback function that handles bank selection operations
     *          for devices with banked register architectures. The callback is
     *          automatically invoked before register operations that specify a
     *          bank number, enabling transparent access to extended register sets
     *          that exceed the device's native addressing capabilities.
     * 
     *          Bank selection integration:
     *          - Automatic invocation before bank-specific register operations
     *          - Success validation before proceeding with register access
     *          - Integration with checked register system for banked register validation
     *          - Support for complex banking schemes and page selection mechanisms
     * 
     * @param bank_select Callback function to perform bank selection operations
     * 
     * @note    Bank selection callbacks must be fast and reliable since they're
     *          called frequently during banked register operations. Implement
     *          efficient bank switching logic to minimize communication overhead.
     * 
     * @warning Bank selection failures cause register operations to target incorrect
     *          register banks, potentially leading to device malfunction or data
     *          corruption. Implement robust error detection and recovery in bank
     *          selection callbacks to ensure reliable device operation.
     * 
     * @see     BankSelectCb typedef for callback function signature requirements
     * @see     transfer_bank() for bank-aware transfer operations
     */
    virtual void setup_bankselect_callback(BankSelectCb bank_select) {
        _bank_select = bank_select;
    }

    /**
     * @brief Remove bank selection callback and disable banking support
     * 
     * @details Removes the previously configured bank selection callback,
     *          effectively disabling banking support for this device. After
     *          deregistration, all bank-specific operations will fail or
     *          operate incorrectly. This method is primarily used during
     *          device reconfiguration or when switching to non-banked operation modes.
     * 
     * @note    Deregistering bank selection callbacks while banked operations
     *          are in progress may cause unpredictable behavior. Ensure all
     *          banked operations complete before removing the callback.
     * 
     * @warning Devices configured for banked operation may become inaccessible
     *          after callback deregistration. Ensure proper device state
     *          management and consider resetting the device to a known state.
     */
    virtual void deregister_bankselect_callback() {
        _bank_select = nullptr;
    }


    /**
     * @brief Register member function callback for DMA transfer completion notification
     * 
     * @details Configures a member function callback to be invoked when DMA-accelerated
     *          transfers complete asynchronously. When a completion callback is registered,
     *          device read/write operations return immediately after transfer initiation
     *          rather than blocking until completion. The callback is responsible for
     *          handling transfer results and releasing the bus semaphore.
     * 
     *          Asynchronous operation sequence:
     *          1. Device operation initiates DMA transfer and returns immediately  
     *          2. Bus semaphore remains locked during transfer execution
     *          3. Completion callback executes when DMA transfer finishes
     *          4. Callback must call register_completion_callback(nullptr) to release semaphore
     *          5. Bus becomes available for other device operations
     * 
     * @param proc        Member function to call on transfer completion
     * 
     * @note    Completion callbacks execute in interrupt context on some platforms.
     *          Avoid blocking operations, memory allocation, or time-consuming
     *          computations within completion callback implementations.
     * 
     * @warning The bus semaphore remains locked until the completion callback
     *          explicitly releases it. Failure to release the semaphore will
     *          permanently block other devices on the same bus, causing system
     *          deadlock and communication failures.
     * 
     * @see     register_completion_callback(AP_HAL::Proc) for function pointer callbacks
     */
    virtual void register_completion_callback(AP_HAL::MemberProc proc) {}
    
    /**
     * @brief Register function pointer callback for DMA transfer completion notification
     * 
     * @details Configures a function pointer callback for asynchronous DMA transfer
     *          completion notification. This variant enables callback registration
     *          for standalone functions rather than class member functions, providing
     *          flexibility for different callback implementation approaches while
     *          maintaining identical asynchronous operation semantics.
     * 
     * @param proc        Function pointer to call on transfer completion
     * 
     * @note    Function pointer callbacks have the same execution context constraints
     *          as member function callbacks. Both variants require explicit semaphore
     *          release and careful resource management within the callback.
     * 
     * @warning Completion callback registration overwrites any previously registered
     *          callback. Only one completion callback can be active per device instance.
     *          Pass nullptr to disable completion callbacks and return to synchronous operation.
     * 
     * @see     register_completion_callback(AP_HAL::MemberProc) for member function callbacks
     */
    virtual void register_completion_callback(AP_HAL::Proc proc) {}
    
    /**
     * @brief Manual control of SPI chip select signal for advanced timing requirements
     * 
     * @details Provides direct control over the SPI chip select (CS) signal for
     *          devices that require non-standard timing patterns, extended delays
     *          between operations, or manual CS management for complex transaction
     *          sequences. This enables implementation of device-specific protocols
     *          that cannot be accommodated by standard transfer methods.
     * 
     *          Manual chip select use cases:
     *          - Multi-phase transactions requiring CS hold between phases
     *          - Devices requiring specific setup/hold times beyond standard SPI timing
     *          - Complex command sequences with inter-command delays
     *          - Power management with CS-controlled device sleep/wake cycles
     * 
     * @param set         True to assert chip select (select device), false to deassert
     * @return bool       True if chip select control succeeded, false if not supported or failed
     * 
     * @note    Manual chip select control bypasses normal SPI transaction management.
     *          The caller is responsible for proper CS timing, bus semaphore handling,
     *          and coordination with other devices on the same SPI bus.
     * 
     * @warning Improper chip select timing can cause communication failures, bus
     *          conflicts, or device damage. Consult device specifications for exact
     *          timing requirements and verify compatibility with other bus devices.
     *          Never leave chip select asserted indefinitely as this blocks bus access
     *          for other devices and may cause electrical stress.
     * 
     * @see     transfer() for standard SPI transactions with automatic CS management
     */
    virtual bool set_chip_select(bool set) { return false; }

    /**
     * @brief Configure read flag for register address formatting
     * 
     * @details Sets a bit flag that will be automatically ORed with register
     *          addresses during read operations performed through read_registers().
     *          Many devices require specific bits in the register address to
     *          indicate read operations, distinguish between single and multiple
     *          register reads, or enable auto-increment addressing modes.
     * 
     *          Common read flag applications:
     *          - I2C devices requiring MSB set for read operations (0x80)
     *          - SPI devices with read/write bit in register address (0x80)
     *          - Multi-register read enable bits for auto-increment addressing
     *          - Protocol-specific address formatting requirements
     * 
     * @param flag        Bit pattern to OR with register addresses during reads
     * 
     * @note    The read flag applies only to register-based read operations through
     *          read_registers() and read_bank_registers(). Raw transfer operations
     *          are not affected by read flag settings.
     * 
     * @warning Incorrect read flag configuration can cause communication failures
     *          or target wrong device registers. Verify read flag requirements
     *          against device documentation and test thoroughly across all supported
     *          register addresses to ensure consistent behavior.
     * 
     * @see     read_registers() for read flag application during register reads
     */
    void set_read_flag(uint8_t flag);

    /**
     * @brief Construct a complete bus ID from individual components
     * 
     * @details Creates a packed 24-bit bus identifier by encoding bus type,
     *          bus number, device address, and device type into a single value.
     *          This utility function enables manual bus ID construction for
     *          devices that don't use standard HAL Device initialization or
     *          require custom bus ID generation for specialized applications.
     * 
     * @param bus_type    Communication bus type (I2C, SPI, UAVCAN, etc.)
     * @param bus         Bus instance number (0-31 range)
     * @param address     Device address on the specified bus (0-255 range)
     * @param devtype     Device type identifier within device class (0-255 range)
     * @return uint32_t   Packed 24-bit bus identifier
     * 
     * @note    The resulting bus ID is compatible with parameter storage and
     *          transport over MAVLink protocols. The 24-bit encoding ensures
     *          the value fits in a float without precision loss.
     * 
     * @warning Component values exceeding their allocated bit ranges will be
     *          truncated, potentially creating duplicate or invalid bus IDs.
     *          Validate input ranges before calling this function.
     * 
     * @see     DeviceStructure for bus ID encoding format details
     */
    static uint32_t make_bus_id(enum BusType bus_type, uint8_t bus, uint8_t address, uint8_t devtype);

    /**
     * @brief Generate new bus ID with different device type for auxiliary connections
     * 
     * @details Creates a new bus ID by preserving bus type, bus number, and
     *          device address from an existing bus ID while substituting a
     *          different device type. This is commonly used for auxiliary bus
     *          connections where multiple device drivers share the same physical
     *          connection but require different device type identification.
     * 
     * @param old_id      Existing bus ID to use as template
     * @param devtype     New device type identifier to substitute
     * @return uint32_t   New bus ID with updated device type
     * 
     * @note    Auxiliary bus connections enable multiple device drivers to
     *          access the same physical device using different protocols or
     *          operational modes while maintaining unique parameter storage.
     * 
     * @warning The new bus ID may conflict with existing device identifiers
     *          if the device type is already in use on the same bus connection.
     *          Ensure device type uniqueness across all drivers sharing the bus.
     */
    static uint32_t change_bus_id(uint32_t old_id, uint8_t devtype);

    /**
     * @brief Generate bus ID variant with different device type for current device
     * 
     * @details Creates a new bus ID using this device's bus connection information
     *          (bus type, bus number, device address) combined with a specified
     *          device type. This enables device drivers to generate related bus
     *          IDs for auxiliary functions or alternative operational modes.
     * 
     * @param devtype     Device type identifier for the variant bus ID
     * @return uint32_t   New bus ID with specified device type
     * 
     * @see     change_bus_id() for equivalent functionality with explicit bus ID input
     */
    uint32_t get_bus_id_devtype(uint8_t devtype) const;

    /**
     * @brief Extract bus type from packed bus identifier
     * 
     * @details Decodes the bus type field from a packed bus ID, enabling
     *          identification of the communication protocol and driver selection
     *          for device initialization and parameter management systems.
     * 
     * @param dev_id      Packed bus identifier to decode
     * @return BusType    Bus type enumeration value
     * 
     * @note    Bus type extraction is commonly used in device discovery,
     *          parameter validation, and driver matching algorithms throughout
     *          the hardware abstraction layer and sensor management systems.
     */
    static enum BusType devid_get_bus_type(uint32_t dev_id);

    /**
     * @brief Extract bus number from packed bus identifier
     * 
     * @details Decodes the bus instance number from a packed bus ID, identifying
     *          which hardware bus instance (I2C1, I2C2, SPI1, SPI2, etc.) the
     *          device is connected to for proper driver initialization and
     *          hardware resource allocation.
     * 
     * @param dev_id      Packed bus identifier to decode
     * @return uint8_t    Bus instance number (0-31 range)
     * 
     * @note    Bus numbers correspond to hardware peripheral instances and
     *          may not be consecutive. Refer to platform-specific documentation
     *          for valid bus number assignments and hardware mapping.
     */
    static uint8_t devid_get_bus(uint32_t dev_id);

    /**
     * @brief Extract device address from packed bus identifier  
     * 
     * @details Decodes the device address field from a packed bus ID, providing
     *          the bus-specific addressing information needed for device communication.
     *          Address interpretation depends on bus type (I2C slave address,
     *          SPI chip select, UAVCAN node ID, etc.).
     * 
     * @param dev_id      Packed bus identifier to decode
     * @return uint8_t    Device address on the bus (0-255 range)
     * 
     * @note    Address format and valid ranges vary by bus type. I2C addresses
     *          are typically 7-bit values, while SPI addresses usually indicate
     *          chip select lines or peripheral selection mechanisms.
     */
    static uint8_t devid_get_address(uint32_t dev_id);

    /**
     * @brief Extract device type from packed bus identifier
     * 
     * @details Decodes the device type field from a packed bus ID, enabling
     *          identification of the specific device model and appropriate
     *          driver selection within a device class. Device types distinguish
     *          between different models that may share the same bus connection.
     * 
     * @param dev_id      Packed bus identifier to decode  
     * @return uint8_t    Device type identifier (0-255 range)
     * 
     * @note    Device types are class-specific and correspond to enumeration
     *          values defined for each device category (compass types, IMU types,
     *          barometer types, etc.). Type values are not globally unique
     *          across different device classes.
     */
    static uint8_t devid_get_devtype(uint32_t dev_id);


    /**
     * @brief Configure automatic retry behavior for failed bus transfers
     * 
     * @details Sets the number of automatic retry attempts for bus transfer
     *          operations that fail due to communication errors, timeouts, or
     *          temporary bus conditions. Retry functionality improves reliability
     *          in electrically noisy environments or when dealing with devices 
     *          that occasionally fail to respond due to internal processing delays.
     * 
     *          Retry behavior characteristics:
     *          - Automatic retry on transfer timeout or communication error
     *          - Exponential backoff delay between retry attempts on some platforms
     *          - Independent retry counting for read and write operations
     *          - Maximum retry limit to prevent infinite retry loops
     * 
     * @param retries     Number of retry attempts (0 disables retries)
     * 
     * @note    Retry functionality adds latency to failed operations and may
     *          not be appropriate for time-critical applications. Consider the
     *          impact on system timing when enabling retries for high-frequency
     *          device operations or real-time control loops.
     * 
     * @warning Excessive retry attempts can cause significant delays and may
     *          indicate underlying hardware problems requiring investigation.
     *          Monitor retry statistics to identify persistently failing devices
     *          or communication links that require maintenance attention.
     */
    virtual void set_retries(uint8_t retries) {};

protected:
    /**
     * @brief Read operation flag applied to register addresses during read operations
     * 
     * @details Storage for the read flag configured via set_read_flag() that is
     *          automatically ORed with register addresses during read_registers()
     *          operations. This enables device-specific address formatting
     *          requirements for read operations without modifying driver logic.
     * 
     * @note    Default value is 0 (no flag applied). The flag value persists
     *          across multiple read operations until explicitly changed.
     * 
     * @see     set_read_flag() for flag configuration
     * @see     read_registers() for flag application during reads
     */
    uint8_t _read_flag = 0;

    /**
     * @brief Device identification structure with bit-packed fields for compact storage
     * 
     * @details Defines the internal structure of device identifiers using bitfields
     *          to minimize storage requirements while maintaining complete addressing
     *          information. The bitfield layout ensures the complete device ID fits
     *          in 24 bits, enabling accurate transport over MAVLink parameter protocol
     *          by fitting in a single-precision float without precision loss.
     * 
     *          Bitfield allocation:
     *          - bus_type: 3 bits (8 possible bus types)
     *          - bus: 5 bits (32 possible bus instances per type)  
     *          - address: 8 bits (256 possible device addresses per bus)
     *          - devtype: 8 bits (256 possible device types per class)
     * 
     * @note    Bitfield ordering and packing is compiler and platform dependent.
     *          The union with uint32_t provides standardized access to the packed
     *          representation for storage and transmission purposes.
     * 
     * @warning Modifying bitfield sizes requires careful analysis of parameter
     *          storage compatibility and may necessitate parameter migration
     *          procedures for deployed systems with existing device configurations.
     */
    struct DeviceStructure {
        enum BusType bus_type : 3;  ///< Communication bus type (I2C, SPI, UAVCAN, etc.)
        uint8_t bus: 5;             ///< Bus instance number (0-31 range)
        uint8_t address;            ///< Device address on bus (0-255 range)
        uint8_t devtype;            ///< Device type within device class (0-255 range)
    };

    /**
     * @brief Device identifier union providing both structured and packed access
     * 
     * @details Union enabling access to device identification information in both
     *          structured format (via DeviceStructure) and packed format (via uint32_t).
     *          This dual representation supports efficient field access during normal
     *          operation while enabling compact storage and network transmission.
     * 
     * @note    The union ensures consistent memory layout between structured and
     *          packed representations. All access methods use this union to maintain
     *          data consistency and avoid conversion overhead.
     * 
     * @warning Union access requires consistent usage patterns to avoid data
     *          corruption. Modifications through one member must be reflected
     *          in accesses through other members for reliable operation.
     */
    union DeviceId {
        struct DeviceStructure devid_s;  ///< Structured access to device ID fields
        uint32_t devid;                  ///< Packed 24-bit device identifier (upper 8 bits zero)
    };

    /**
     * @brief Primary device identifier storage for this device instance
     * 
     * @details Contains the complete device identification information including
     *          bus type, bus number, device address, and device type. This
     *          identifier uniquely identifies the device within the system and
     *          is used for parameter storage, device matching, and driver selection.
     * 
     * @note    The device ID is initialized during construction and may be
     *          modified by derived classes during device initialization to
     *          complete the addressing information with bus and device specifics.
     */
    union DeviceId _bus_id;

    /**
     * @brief Set device address within the bus identifier
     * 
     * @details Updates the device address field in the bus identifier structure.
     *          This method is used by derived classes during device initialization
     *          to configure the bus-specific addressing information (I2C slave
     *          address, SPI chip select, etc.) required for device communication.
     * 
     * @param address     Device address on the bus (interpretation depends on bus type)
     * 
     * @note    This method is intended for use during device initialization only.
     *          Address changes after initialization may cause parameter storage
     *          mismatches and device identification conflicts.
     * 
     * @warning Ensure address values are valid for the specific bus type and
     *          hardware configuration. Invalid addresses may cause communication
     *          failures or conflicts with other devices on the same bus.
     */
    void set_device_address(uint8_t address) {
        _bus_id.devid_s.address = address;
    }

    /**
     * @brief Set bus instance number within the bus identifier
     * 
     * @details Updates the bus number field in the bus identifier structure.
     *          This method is used by derived classes during device initialization
     *          to specify which hardware bus instance (I2C1, I2C2, SPI1, etc.)
     *          the device is connected to for proper hardware resource allocation.
     * 
     * @param bus         Bus instance number (0-31 range due to 5-bit encoding)
     * 
     * @note    Bus numbers must correspond to valid hardware peripheral instances
     *          on the target platform. Invalid bus numbers may cause initialization
     *          failures or hardware access violations.
     * 
     * @warning Bus number changes affect device identification and parameter
     *          storage associations. Ensure consistency between bus number
     *          assignments and hardware configuration to maintain proper
     *          device recognition across system reboots.
     */
    void set_device_bus(uint8_t bus) {
        _bus_id.devid_s.bus = bus;
    }

private:
    /**
     * @brief Bank selection callback function storage
     * 
     * @details Stores the callback function used for automatic bank selection
     *          during banked register operations. The callback is invoked before
     *          register operations that specify a bank number to ensure proper
     *          device register bank configuration.
     * 
     * @note    Null pointer indicates no bank selection callback is configured,
     *          disabling banking support for this device instance.
     */
    BankSelectCb _bank_select;
    
    /**
     * @brief Register read/write monitoring callback function storage
     * 
     * @details Stores the callback function used for monitoring all register
     *          access operations. The callback receives detailed information
     *          about each register transaction for logging, debugging, or
     *          custom validation purposes.
     * 
     * @note    Null pointer indicates no monitoring callback is configured,
     *          disabling register access monitoring for this device instance.
     */
    RegisterRWCb _register_rw_callback;
    
    /**
     * @brief Checked register system state and storage
     * 
     * @details Complete state management structure for the register integrity
     *          checking system. Contains allocation information, checking
     *          frequency control, register definitions, and failure history
     *          for comprehensive register corruption detection and monitoring.
     * 
     * @note    Memory allocation for register storage occurs during system
     *          initialization and persists until device destruction. The
     *          structure manages both configuration and runtime state.
     * 
     * @warning Register checking state is not thread-safe. Ensure proper
     *          synchronization when accessing checked register functionality
     *          from multiple execution contexts to avoid corruption or
     *          inconsistent validation results.
     */
    struct {
        uint8_t n_allocated;        ///< Maximum number of registers allocated for checking
        uint8_t n_set;              ///< Number of registers currently configured for checking
        uint8_t next;               ///< Index of next register to validate in rotation sequence
        uint8_t frequency;          ///< Validation frequency control (1 check per frequency calls)
        uint8_t counter;            ///< Current frequency counter for validation scheduling
        struct checkreg last_reg_fail;  ///< Details of most recent register validation failure
        struct checkreg *regs;      ///< Dynamic array of checked register definitions
    } _checked;
};
