# AP_HAL Device Interface

## Overview

The `AP_HAL::Device` class provides a unified abstraction layer for hardware device communication across different bus types in ArduPilot. This interface enables sensor drivers and other hardware components to operate consistently across I2C, SPI, UAVCAN, and other communication protocols while maintaining hardware reliability through advanced error detection and correction mechanisms.

**Source Files:**
- `libraries/AP_HAL/Device.h` - Interface definitions and data structures
- `libraries/AP_HAL/Device.cpp` - Core implementation of register checking and utility functions

## Architecture

The Device interface implements a hardware abstraction pattern that isolates bus-specific communication details from device drivers, enabling consistent operation across diverse hardware platforms.

```mermaid
classDiagram
    class Device {
        <<abstract>>
        +enum BusType
        +enum Speed
        +struct CommandHeader
        +struct checkreg
        
        +bus_type() BusType
        +get_bus_id() uint32_t
        +set_speed(Speed) bool*
        +transfer(send, recv) bool*
        +read_registers(reg, data, len) bool
        +write_register(reg, val, checked) bool
        +setup_checked_registers(num, freq) bool
        +check_next_register() bool
        +register_periodic_callback(period, cb) PeriodicHandle*
    }
    
    class I2CDevice {
        +set_address(addr)
        +transfer(send, recv) bool
        +get_semaphore() Semaphore*
        +register_periodic_callback() PeriodicHandle
    }
    
    class SPIDevice {
        +set_speed(speed) bool
        +transfer_fullduplex(data, len) bool
        +set_chip_select(set) bool
        +enter_xip_mode() bool
    }
    
    class UAVCANDevice {
        +transfer(send, recv) bool
        +register_periodic_callback() PeriodicHandle
    }
    
    Device <|-- I2CDevice
    Device <|-- SPIDevice  
    Device <|-- UAVCANDevice
    
    note for Device "Base abstraction providing\nbus-independent interface\nwith hardware reliability features"
    note for I2CDevice "I2C bus implementation\nwith address management"
    note for SPIDevice "SPI bus implementation\nwith chip select control"
```

## Key Components

### Bus Type Abstraction

The Device interface supports multiple communication bus types through a unified API:

**Supported Bus Types:**
- `BUS_TYPE_I2C` - Inter-Integrated Circuit communication
- `BUS_TYPE_SPI` - Serial Peripheral Interface
- `BUS_TYPE_UAVCAN` - Unified Avionics CAN protocol
- `BUS_TYPE_SITL` - Software-in-the-loop simulation
- `BUS_TYPE_MSP` - MultiWii Serial Protocol
- `BUS_TYPE_SERIAL` - Generic serial communication
- `BUS_TYPE_WSPI` - Wide SPI (Quad/Dual/Octo SPI)

### Device Identification System

Each device maintains a unique 24-bit bus identifier encoding bus type, bus number, device address, and device type information:

```mermaid
graph TD
    A[Bus ID - 24 bits] --> B[Bus Type - 3 bits]
    A --> C[Bus Number - 5 bits]  
    A --> D[Device Address - 8 bits]
    A --> E[Device Type - 8 bits]
    
    B --> F[I2C=1, SPI=2, UAVCAN=3, etc.]
    C --> G[Bus instance number 0-31]
    D --> H[I2C address or SPI CS]
    E --> I[Device-specific type identifier]
```

### Checked Register System

The Device interface implements a sophisticated register monitoring system for hardware reliability in safety-critical applications:

```mermaid
flowchart TD
    A[Register Write] --> B{Checked Flag Set?}
    B -->|Yes| C[Store Expected Value]
    B -->|No| D[Normal Write Operation]
    
    C --> E[Execute Write Transaction]
    D --> E
    
    F[Periodic Check Timer] --> G[Check Next Register]
    G --> H[Bank Select if Needed]
    H --> I[Read Register Value]
    I --> J{Value Matches Expected?}
    
    J -->|Yes| K[Register OK]
    J -->|No| L[Attempt Correction]
    
    L --> M[Write Correct Value]
    M --> N[Return Failure Status]
    
    K --> O[Continue to Next Register]
    N --> P[Mark Sensor Unhealthy]
```

## API Reference

### Core Interface Methods

#### Constructor and Bus Information

```cpp
/**
 * @brief Construct a Device with specified bus type
 * 
 * @details Initializes the device interface with the specified bus type and
 *          sets up the bus identifier structure for device management.
 * 
 * @param[in] type Bus communication type (I2C, SPI, UAVCAN, etc.)
 * 
 * @note This is the base constructor called by all derived device classes
 */
Device(enum BusType type);

/**
 * @brief Get the bus type for this device
 * 
 * @return BusType enumeration value indicating the communication protocol
 * 
 * @note Used for runtime bus type identification and protocol selection
 */
enum BusType bus_type(void) const;

/**
 * @brief Get the bus number for this device
 * 
 * @return uint8_t Bus instance number (0-31)
 * 
 * @details Returns the specific bus instance when multiple buses of the same
 *          type are present in the system.
 */
uint8_t bus_num(void) const;

/**
 * @brief Get the complete 24-bit bus identifier
 * 
 * @return uint32_t Encoded bus ID containing type, number, address, and device type
 * 
 * @details The bus ID uniquely identifies this device across the entire system
 *          and is used for parameter storage, logging, and device management.
 * 
 * @note Bus IDs are transported via MAVLink without loss of precision
 */
uint32_t get_bus_id(void) const;

/**
 * @brief Get the device address on the bus
 * 
 * @return uint8_t Device address (I2C address, SPI chip select, etc.)
 * 
 * @details For I2C devices, this is the 7-bit device address.
 *          For SPI devices, this typically represents the chip select line.
 */
uint8_t get_bus_address(void) const;
```

#### Speed and Configuration Control

```cpp
/**
 * @brief Set the communication speed for future transfers
 * 
 * @details Configures the bus speed for subsequent operations. The actual
 *          speed may be shared across all devices on the same physical bus
 *          depending on the underlying bus implementation.
 * 
 * @param[in] speed Speed setting (SPEED_HIGH or SPEED_LOW)
 * 
 * @return true if speed was successfully set or platform doesn't implement it
 * @return false if speed setting failed
 * 
 * @warning Changing speed during active operations may affect other devices
 *          on the same bus
 */
virtual bool set_speed(Speed speed) = 0;

/**
 * @brief Change device address for I2C devices
 * 
 * @details Updates the device address for I2C communication. This is the
 *          7-bit address and does not include the read/write bit.
 * 
 * @param[in] address New 7-bit I2C device address
 * 
 * @note Only functional for I2C devices - no effect on other bus types
 * @warning Address changes affect all subsequent communications
 */
virtual void set_address(uint8_t address);

/**
 * @brief Set read flag for register operations
 * 
 * @details Some devices require a specific bit pattern in the register address
 *          to indicate read operations. This flag is ORed with register addresses
 *          during read_registers() calls.
 * 
 * @param[in] flag Bit pattern to OR with register addresses for reads
 * 
 * @note Default value is zero - no modification of register addresses
 */
void set_read_flag(uint8_t flag);

/**
 * @brief Set number of retries for failed transfers
 * 
 * @details Configures automatic retry behavior for communication failures.
 *          Higher retry counts improve reliability but increase latency.
 * 
 * @param[in] retries Number of automatic retries (0 = no retries)
 * 
 * @note Implementation depends on specific bus backend
 */
virtual void set_retries(uint8_t retries);
```

#### Core Transfer Operations

```cpp
/**
 * @brief Perform a half-duplex bus transaction
 * 
 * @details Executes a single bus transaction that first sends data, then
 *          receives data. This is half-duplex regardless of bus capabilities
 *          and is the fundamental communication primitive.
 * 
 * @param[in]  send     Pointer to data to transmit (can be nullptr)
 * @param[in]  send_len Number of bytes to transmit
 * @param[out] recv     Pointer to receive buffer (can be nullptr)  
 * @param[in]  recv_len Number of bytes to receive
 * 
 * @return true on successful transfer completion
 * @return false on communication failure or timeout
 * 
 * @note This is the core method that all communication ultimately uses
 * @warning Ensure buffers remain valid for the entire transfer duration
 */
virtual bool transfer(const uint8_t *send, uint32_t send_len,
                      uint8_t *recv, uint32_t recv_len) = 0;

/**
 * @brief Perform a full-duplex bus transaction
 * 
 * @details Executes simultaneous send and receive on full-duplex buses like SPI.
 *          On half-duplex buses, this falls back to the standard transfer() method.
 *          May be DMA-optimized on supported implementations.
 * 
 * @param[in,out] send_recv Buffer used for both transmit and receive data
 * @param[in]     len       Number of bytes to transfer
 * 
 * @return true on successful transfer completion
 * @return false on communication failure
 * 
 * @note Primarily beneficial for SPI devices requiring simultaneous I/O
 * @warning Input data is overwritten with received data
 */
virtual bool transfer_fullduplex(uint8_t *send_recv, uint32_t len);

/**
 * @brief Read data without sending register address
 * 
 * @details Reads a sequence of bytes from the device without first sending
 *          a register address. Useful for streaming sensors and devices that
 *          automatically increment addresses.
 * 
 * @param[out] recv     Pointer to receive buffer
 * @param[in]  recv_len Number of bytes to read
 * 
 * @return true on successful read operation
 * @return false on communication failure
 * 
 * @note Different from read_registers() - no register address sent
 */
bool read(uint8_t *recv, uint32_t recv_len);
```

#### Register Access Operations

```cpp
/**
 * @brief Read registers starting from a specified address
 * 
 * @details Reads multiple consecutive registers beginning at first_reg.
 *          The read flag set by set_read_flag() is automatically ORed with
 *          the register address before transmission.
 * 
 * @param[in]  first_reg Starting register address
 * @param[out] recv      Buffer to store read data
 * @param[in]  recv_len  Number of bytes to read
 * 
 * @return true on successful register read
 * @return false on communication failure
 * 
 * @note Automatically applies read flag for devices requiring it
 * @note Triggers register R/W callback if configured
 */
bool read_registers(uint8_t first_reg, uint8_t *recv, uint32_t recv_len);

/**
 * @brief Write a single byte to a register
 * 
 * @details Writes one byte to the specified register address. Optionally
 *          adds the register to the checked register list for ongoing
 *          integrity monitoring.
 * 
 * @param[in] reg     Register address to write
 * @param[in] val     Value to write to the register
 * @param[in] checked If true, monitor this register for corruption
 * 
 * @return true on successful register write
 * @return false on communication failure
 * 
 * @note Setting checked=true enables automatic corruption detection
 * @note Triggers register R/W callback if configured
 * @warning Checked registers consume memory - use judiciously
 */
bool write_register(uint8_t reg, uint8_t val, bool checked = false);
```

#### Bank-Based Register Operations

```cpp
/**
 * @brief Read registers from a specific register bank
 * 
 * @details Selects the specified register bank using the bank select callback,
 *          then reads consecutive registers starting from first_reg.
 * 
 * @param[in]  bank      Register bank to select
 * @param[in]  first_reg Starting register address within the bank
 * @param[out] recv      Buffer to store read data
 * @param[in]  recv_len  Number of bytes to read
 * 
 * @return true on successful bank selection and register read
 * @return false on bank selection failure or communication error
 * 
 * @note Requires bank select callback to be configured
 * @note Automatically applies read flag for devices requiring it
 */
bool read_bank_registers(uint8_t bank, uint8_t first_reg, uint8_t *recv, uint32_t recv_len);

/**
 * @brief Write a single byte to a register in a specific bank
 * 
 * @details Selects the specified register bank, then writes one byte to
 *          the register address. Optionally monitors the register for corruption.
 * 
 * @param[in] bank    Register bank to select
 * @param[in] reg     Register address within the bank
 * @param[in] val     Value to write to the register
 * @param[in] checked If true, monitor this register for corruption
 * 
 * @return true on successful bank selection and register write
 * @return false on bank selection failure or communication error
 * 
 * @note Requires bank select callback to be configured
 * @note Setting checked=true enables automatic corruption detection
 */
bool write_bank_register(uint8_t bank, uint8_t reg, uint8_t val, bool checked = false);

/**
 * @brief Execute transfer with bank selection
 * 
 * @details Selects the specified register bank using the bank select callback,
 *          then performs the requested transfer operation.
 * 
 * @param[in]  bank     Register bank to select  
 * @param[in]  send     Pointer to data to transmit
 * @param[in]  send_len Number of bytes to transmit
 * @param[out] recv     Pointer to receive buffer
 * @param[in]  recv_len Number of bytes to receive
 * 
 * @return true on successful bank selection and transfer
 * @return false on bank selection failure or communication error
 * 
 * @note Fundamental operation underlying bank register access methods
 */
bool transfer_bank(uint8_t bank, const uint8_t *send, uint32_t send_len,
                   uint8_t *recv, uint32_t recv_len);
```

### Checked Register System

The checked register system provides hardware reliability monitoring for safety-critical applications by continuously verifying that critical register values remain unchanged.

#### Setup and Configuration

```cpp
/**
 * @brief Initialize the checked register monitoring system
 * 
 * @details Allocates memory for storing expected register values and configures
 *          the checking frequency. This must be called before using checked
 *          register functionality.
 * 
 * @param[in] num_regs  Maximum number of registers to monitor
 * @param[in] frequency Check frequency divisor (default: 10)
 * 
 * @return true if memory allocation successful
 * @return false if memory allocation failed
 * 
 * @note Frequency of 10 means every 10th call to check_next_register() 
 *       will actually perform a register check
 * @warning Previous checked register configuration is cleared
 */
bool setup_checked_registers(uint8_t num_regs, uint8_t frequency = 10);

/**
 * @brief Add a register to the monitoring list
 * 
 * @details Records the expected value for a specific register address.
 *          The register will be periodically verified to ensure it maintains
 *          this value.
 * 
 * @param[in] reg Register address to monitor
 * @param[in] val Expected register value
 * 
 * @note Automatically called when write_register() is called with checked=true
 * @warning Requires setup_checked_registers() to be called first
 */
void set_checked_register(uint8_t reg, uint8_t val);

/**
 * @brief Add a banked register to the monitoring list
 * 
 * @details Records the expected value for a register within a specific bank.
 *          Both bank and register address are monitored.
 * 
 * @param[in] bank Register bank containing the register
 * @param[in] reg  Register address within the bank
 * @param[in] val  Expected register value
 * 
 * @note Requires both bank select callback and checked register setup
 * @warning Bank selection must be functional for checking to work
 */
void set_checked_register(uint8_t bank, uint8_t reg, uint8_t val);
```

#### Register Verification

```cpp
/**
 * @brief Check the next register in the monitoring sequence
 * 
 * @details Verifies one register from the checked register list, reading its
 *          current value and comparing against the expected value. If corruption
 *          is detected, attempts to correct the register and returns false.
 * 
 * @return true if register value is correct or no registers configured
 * @return false if register corruption detected (value corrected automatically)
 * 
 * @note Should be called periodically at 10-50Hz for effective monitoring
 * @note Automatically advances to next register in sequence
 * @warning Register corruption indicates potential hardware problems
 */
bool check_next_register(void);

/**
 * @brief Check next register with detailed failure information
 * 
 * @details Extended version of check_next_register() that provides detailed
 *          information about register failures including bank, register address,
 *          expected value, and actual value read.
 * 
 * @param[out] fail Structure containing failure details if check fails
 * 
 * @return true if register value is correct
 * @return false if register corruption detected (details in fail parameter)
 * 
 * @note Provides diagnostic information for hardware failure analysis
 * @note Failed register value is automatically corrected
 */
bool check_next_register(struct checkreg &fail);
```

### Periodic Callback System

The Device interface provides a thread-safe periodic callback system for implementing regular sensor polling and data processing.

```cpp
/**
 * @brief Register a periodic callback function
 * 
 * @details Registers a function to be called periodically on a dedicated
 *          per-bus thread. All callbacks on the same bus execute sequentially
 *          with the bus lock already acquired.
 * 
 * @param[in] period_usec Callback period in microseconds
 * @param[in] cb          Callback function to execute
 * 
 * @return PeriodicHandle Handle for managing this callback
 * 
 * @note After registration, other device functions should not be called
 *       from different threads without acquiring the bus lock
 * @note Callback executes in dedicated thread, not main thread
 * @warning Callback should return false to automatically unregister
 */
virtual PeriodicHandle register_periodic_callback(uint32_t period_usec, PeriodicCb cb) = 0;

/**
 * @brief Adjust the period of an existing periodic callback
 * 
 * @details Changes the timing of a previously registered callback. The new
 *          period takes effect from the moment this function is called.
 * 
 * @param[in] h          Handle returned by register_periodic_callback()
 * @param[in] period_usec New callback period in microseconds
 * 
 * @return true if callback period successfully adjusted
 * @return false if handle is invalid or adjustment failed
 * 
 * @note Period is recalculated from the time this function is called
 */
virtual bool adjust_periodic_callback(PeriodicHandle h, uint32_t period_usec) = 0;

/**
 * @brief Cancel a periodic callback
 * 
 * @details Unregisters a previously registered periodic callback, stopping
 *          future invocations and freeing associated resources.
 * 
 * @param[in] h Handle returned by register_periodic_callback()
 * 
 * @return true if callback successfully unregistered
 * @return false if handle is invalid or unregistration failed
 * 
 * @note Handle becomes invalid after successful unregistration
 */
virtual bool unregister_callback(PeriodicHandle h);

/**
 * @brief Get the bus semaphore for manual locking
 * 
 * @details Returns the semaphore protecting this device's bus. Intended for
 *          use during driver initialization when manual synchronization is
 *          required.
 * 
 * @return Pointer to the bus semaphore
 * 
 * @note Should only be used during initialization phase
 * @warning Manual locking can cause deadlocks if used improperly
 */
virtual AP_HAL::Semaphore *get_semaphore() = 0;
```

### Advanced Features

#### Wide SPI Support

```cpp
/**
 * @brief Configure command header for Wide SPI operations
 * 
 * @details Sets up command, configuration, address, alternate, and dummy cycle
 *          parameters for advanced SPI modes like Dual/Quad/Octo SPI.
 * 
 * @param[in] cmd_hdr Command header structure with transaction parameters
 * 
 * @note Only relevant for devices supporting Wide SPI protocols
 * @note Implementation depends on hardware capabilities
 */
virtual void set_cmd_header(const CommandHeader& cmd_hdr);

/**
 * @brief Enter execute-in-place (XIP) mode
 * 
 * @details Configures the peripheral for memory-mapped access, allowing
 *          direct CPU access to external memory devices.
 * 
 * @param[out] map_ptr Pointer to memory-mapped region
 * 
 * @return true if XIP mode successfully entered
 * @return false if XIP mode not supported or setup failed
 * 
 * @note Only supported on platforms with memory mapping hardware
 * @warning XIP mode changes bus behavior significantly
 */
virtual bool enter_xip_mode(void** map_ptr);

/**
 * @brief Exit execute-in-place (XIP) mode
 * 
 * @details Disables memory-mapped access and returns the peripheral to
 *          normal SPI communication mode.
 * 
 * @return true if XIP mode successfully exited
 * @return false if exit failed or XIP mode not active
 * 
 * @note Must be called to restore normal SPI functionality
 */
virtual bool exit_xip_mode();
```

#### Chip Select Control

```cpp
/**
 * @brief Manual chip select control for SPI devices
 * 
 * @details Provides direct control over SPI chip select signals for devices
 *          requiring unusual transfer patterns with specific timing delays.
 * 
 * @param[in] set true to assert chip select, false to deassert
 * 
 * @return true if chip select control successful
 * @return false if chip select control not supported or failed
 * 
 * @note Only functional for SPI devices with controllable chip select
 * @warning Manual chip select control can interfere with normal transfers
 */
virtual bool set_chip_select(bool set);
```

#### Callback Registration

```cpp
/**
 * @brief Register bank selection callback
 * 
 * @details Sets up a callback function for selecting register banks on devices
 *          with banked register architectures. Required for bank-based operations.
 * 
 * @param[in] bank_select Callback function that selects the specified bank
 * 
 * @note Callback must return true on successful bank selection
 * @note Required for all bank-based register operations
 */
virtual void setup_bankselect_callback(BankSelectCb bank_select);

/**
 * @brief Remove bank selection callback
 * 
 * @details Clears the bank selection callback, disabling bank-based register
 *          operations until a new callback is registered.
 * 
 * @note Bank-based operations will fail after deregistration
 */
virtual void deregister_bankselect_callback();

/**
 * @brief Register callback for register read/write monitoring
 * 
 * @details Sets up a callback that is invoked after every successful register
 *          read or write operation, providing visibility into device communication.
 * 
 * @param[in] register_rw_callback Callback function receiving register details
 * 
 * @note Callback parameters: register address, data pointer, data size, direction
 * @note Direction parameter: false for read, true for write
 */
virtual void set_register_rw_callback(RegisterRWCb register_rw_callback);

/**
 * @brief Register completion callback for DMA operations
 * 
 * @details Sets up a callback for asynchronous DMA transfer completion.
 *          When set, read/write operations return immediately after setup
 *          and the bus semaphore must be held until the callback executes.
 * 
 * @param[in] proc Completion callback function
 * 
 * @note Bus semaphore must not be released until callback calls 
 *       register_completion_callback(nullptr)
 * @warning Improper semaphore handling causes deadlocks
 */
virtual void register_completion_callback(AP_HAL::MemberProc proc);
virtual void register_completion_callback(AP_HAL::Proc proc);
```

### Bus ID Utility Functions

The Device class provides static utility functions for creating and manipulating bus identifiers.

```cpp
/**
 * @brief Create a bus ID from components
 * 
 * @details Constructs a 24-bit bus identifier from individual components.
 *          Used for devices that don't use standard HAL Device types.
 * 
 * @param[in] bus_type Bus type enumeration value
 * @param[in] bus      Bus instance number (0-31)
 * @param[in] address  Device address on the bus
 * @param[in] devtype  Device-specific type identifier
 * 
 * @return uint32_t Complete bus ID encoding all parameters
 * 
 * @note Particularly useful for UAVCAN and other non-standard bus types
 */
static uint32_t make_bus_id(enum BusType bus_type, uint8_t bus, 
                           uint8_t address, uint8_t devtype);

/**
 * @brief Change device type in existing bus ID
 * 
 * @details Creates a new bus ID with the same bus connection parameters
 *          but a different device type. Used for auxiliary bus connections.
 * 
 * @param[in] old_id  Existing bus ID
 * @param[in] devtype New device type identifier
 * 
 * @return uint32_t New bus ID with updated device type
 * 
 * @note Bus type, bus number, and address remain unchanged
 */
static uint32_t change_bus_id(uint32_t old_id, uint8_t devtype);

/**
 * @brief Get bus ID with modified device type
 * 
 * @details Instance method version of change_bus_id() that operates on
 *          this device's bus ID.
 * 
 * @param[in] devtype New device type identifier
 * 
 * @return uint32_t Bus ID with updated device type
 */
uint32_t get_bus_id_devtype(uint8_t devtype) const;
```

#### Bus ID Decoding Functions

```cpp
/**
 * @brief Extract bus type from bus ID
 * 
 * @param[in] dev_id Bus identifier to decode
 * 
 * @return BusType Bus type enumeration value
 */
static enum BusType devid_get_bus_type(uint32_t dev_id);

/**
 * @brief Extract bus number from bus ID
 * 
 * @param[in] dev_id Bus identifier to decode
 * 
 * @return uint8_t Bus instance number
 */
static uint8_t devid_get_bus(uint32_t dev_id);

/**
 * @brief Extract device address from bus ID
 * 
 * @param[in] dev_id Bus identifier to decode
 * 
 * @return uint8_t Device address on the bus
 */
static uint8_t devid_get_address(uint32_t dev_id);

/**
 * @brief Extract device type from bus ID
 * 
 * @param[in] dev_id Bus identifier to decode
 * 
 * @return uint8_t Device type identifier
 */
static uint8_t devid_get_devtype(uint32_t dev_id);
```

## Integration Guide

### Basic Device Usage

```cpp
// Example: Basic device initialization and register access
class MySensorDriver {
private:
    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    
public:
    bool init(AP_HAL::OwnPtr<AP_HAL::Device> dev) {
        _dev = std::move(dev);
        
        // Configure device speed
        if (!_dev->set_speed(AP_HAL::Device::SPEED_HIGH)) {
            return false;
        }
        
        // Set read flag if device requires it
        _dev->set_read_flag(0x80);  // MSB set for reads
        
        // Read device ID register
        uint8_t device_id;
        if (!_dev->read_registers(0x0F, &device_id, 1)) {
            return false;
        }
        
        // Configure device with checked register
        if (!_dev->write_register(0x20, 0x80, true)) {  // checked=true
            return false;
        }
        
        return true;
    }
};
```

### Checked Register Implementation

```cpp
// Example: Setting up hardware reliability monitoring
class SafetyCriticalSensor {
private:
    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    
public:
    bool init(AP_HAL::OwnPtr<AP_HAL::Device> dev) {
        _dev = std::move(dev);
        
        // Setup checked register monitoring for 5 critical registers
        if (!_dev->setup_checked_registers(5, 10)) {
            return false;  // Memory allocation failed
        }
        
        // Write critical configuration registers with checking enabled
        _dev->write_register(0x20, 0x80, true);  // Control register
        _dev->write_register(0x21, 0x04, true);  // Filter settings
        _dev->write_register(0x22, 0x0F, true);  // Range configuration
        
        return true;
    }
    
    // Called periodically at 50Hz to verify register integrity
    void check_hardware_integrity() {
        AP_HAL::Device::checkreg failed_reg;
        
        if (!_dev->check_next_register(failed_reg)) {
            // Register corruption detected
            printf("Register corruption: bank=%d, reg=0x%02x, expected=0x%02x, actual=0x%02x\n",
                   failed_reg.bank, failed_reg.regnum, failed_reg.value, 
                   /* actual value from failed_reg.value after corruption */);
            
            // Mark sensor as unhealthy for further investigation
            mark_sensor_unhealthy();
        }
    }
};
```

### Banked Register Access

```cpp
// Example: Working with devices that use register banks
class BankedRegisterDevice {
private:
    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    
    // Bank selection callback - device-specific implementation
    bool select_bank(uint8_t bank) {
        return _dev->write_register(0x7F, bank);  // Bank select register
    }
    
public:
    bool init(AP_HAL::OwnPtr<AP_HAL::Device> dev) {
        _dev = std::move(dev);
        
        // Setup bank selection callback
        _dev->setup_bankselect_callback(FUNCTOR_BIND_MEMBER(&BankedRegisterDevice::select_bank, 
                                                           bool, uint8_t));
        
        // Access registers in different banks
        uint8_t data[6];
        
        // Read gyroscope data from bank 0
        if (!_dev->read_bank_registers(0, 0x43, data, 6)) {
            return false;
        }
        
        // Configure accelerometer in bank 2 with checking
        if (!_dev->write_bank_register(2, 0x1C, 0x18, true)) {
            return false;
        }
        
        return true;
    }
};
```

### Periodic Callback Usage

```cpp
// Example: High-rate sensor polling using periodic callbacks
class HighRateSensor {
private:
    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    AP_HAL::Device::PeriodicHandle _periodic_handle;
    
    // Periodic callback function - executes on dedicated bus thread
    void periodic_callback() {
        uint8_t sensor_data[12];
        
        // Read sensor data - bus lock is already held
        if (_dev->read_registers(0x3B, sensor_data, 12)) {
            // Process sensor data
            process_sensor_reading(sensor_data);
        }
    }
    
public:
    bool init(AP_HAL::OwnPtr<AP_HAL::Device> dev) {
        _dev = std::move(dev);
        
        // Register periodic callback for 1kHz operation (1000 microseconds)
        _periodic_handle = _dev->register_periodic_callback(
            1000,  // 1kHz
            FUNCTOR_BIND_MEMBER(&HighRateSensor::periodic_callback, void)
        );
        
        return _periodic_handle != nullptr;
    }
    
    // Adjust sampling rate dynamically
    void set_sample_rate(uint16_t rate_hz) {
        uint32_t period_us = 1000000 / rate_hz;
        _dev->adjust_periodic_callback(_periodic_handle, period_us);
    }
};
```

## Configuration Parameters

The Device interface integrates with ArduPilot's parameter system through device-specific parameters:

### Device Type Parameters
- **Device Type Classification**: Each device reports its type through the bus ID system
- **Bus Configuration**: Bus speed, addressing, and protocol parameters
- **Health Monitoring**: Register checking frequency and failure thresholds

### Safety Configuration
- **Checked Register Frequency**: How often to verify critical registers (1-100Hz)
- **Failure Response**: Actions to take when register corruption is detected
- **Retry Behavior**: Number of communication retries before declaring failure

## Testing Procedures

### Hardware Reliability Testing

```cpp
// Example: Comprehensive device testing with failure injection
void test_device_reliability(AP_HAL::Device* device) {
    // Setup checked registers
    device->setup_checked_registers(10);
    
    // Write test patterns to monitored registers
    for (uint8_t i = 0; i < 10; i++) {
        device->set_checked_register(i, 0xAA + i);
    }
    
    // Simulate 1000 register checks
    uint32_t failures = 0;
    for (uint32_t i = 0; i < 1000; i++) {
        if (!device->check_next_register()) {
            failures++;
        }
        delay_microseconds(100);  // 10kHz check rate
    }
    
    printf("Register check reliability: %u failures in 1000 checks\n", failures);
}
```

### Communication Performance Testing

```cpp
// Example: Bus performance characterization
void test_bus_performance(AP_HAL::Device* device) {
    uint32_t start_time = AP_HAL::micros();
    uint32_t transactions = 0;
    
    // Test burst read performance
    uint8_t data[64];
    while (AP_HAL::micros() - start_time < 1000000) {  // 1 second test
        if (device->read_registers(0x00, data, sizeof(data))) {
            transactions++;
        }
    }
    
    printf("Bus throughput: %u transactions/second\n", transactions);
    printf("Average latency: %u microseconds\n", 1000000 / transactions);
}
```

## Architecture Diagrams

### Device Communication Flow

```mermaid
sequenceDiagram
    participant Driver as Device Driver
    participant Device as AP_HAL::Device
    participant Backend as Bus Backend
    participant Hardware as Physical Device
    
    Note over Driver,Hardware: Register Write with Checking
    Driver->>Device: write_register(0x20, 0x80, true)
    Device->>Device: set_checked_register(0x20, 0x80)
    Device->>Backend: transfer({0x20, 0x80}, 2, nullptr, 0)
    Backend->>Hardware: SPI/I2C Transaction
    Hardware-->>Backend: ACK/NACK
    Backend-->>Device: transfer result
    Device->>Device: trigger register_rw_callback(0x20, 0x80, 1, true)
    Device-->>Driver: write success/failure
    
    Note over Driver,Hardware: Periodic Register Verification
    loop Every 10th call
        Driver->>Device: check_next_register()
        Device->>Device: select next checked register
        Device->>Backend: transfer({0x20}, 1, data, 1)
        Backend->>Hardware: Read Register 0x20
        Hardware-->>Backend: Current Value
        Backend-->>Device: received data
        Device->>Device: compare with expected 0x80
        alt Values Match
            Device-->>Driver: true (register OK)
        else Values Differ
            Device->>Backend: transfer({0x20, 0x80}, 2, nullptr, 0)
            Device-->>Driver: false (corruption corrected)
        end
    end
```

### Multi-Bus Device Architecture

```mermaid
graph TB
    subgraph "Device Driver Layer"
        D1[IMU Driver]
        D2[GPS Driver]
        D3[Compass Driver]
        D4[CAN Sensor Driver]
    end
    
    subgraph "AP_HAL::Device Interface"
        DI[Device Interface<br/>- transfer()<br/>- read/write_register()<br/>- check_next_register()]
    end
    
    subgraph "Bus Backend Implementations"
        I2C[I2CDevice<br/>- 7-bit addressing<br/>- Clock stretching<br/>- Multi-master support]
        SPI[SPIDevice<br/>- Chip select control<br/>- Full/half duplex<br/>- Variable speed]
        CAN[UAVCANDevice<br/>- Node discovery<br/>- Parameter distribution<br/>- Redundant buses]
        SERIAL[SerialDevice<br/>- Protocol tunneling<br/>- Configurable baud<br/>- Flow control]
    end
    
    subgraph "Hardware Abstraction Layer"
        HAL[AP_HAL<br/>- Platform abstraction<br/>- Interrupt handling<br/>- DMA management]
    end
    
    subgraph "Physical Hardware"
        H_I2C[I2C Bus<br/>SCL/SDA]
        H_SPI[SPI Bus<br/>MISO/MOSI/SCK/CS]
        H_CAN[CAN Bus<br/>CAN_H/CAN_L]
        H_UART[UART<br/>TX/RX/RTS/CTS]
    end
    
    D1 --> DI
    D2 --> DI
    D3 --> DI
    D4 --> DI
    
    DI --> I2C
    DI --> SPI
    DI --> CAN
    DI --> SERIAL
    
    I2C --> HAL
    SPI --> HAL
    CAN --> HAL
    SERIAL --> HAL
    
    HAL --> H_I2C
    HAL --> H_SPI
    HAL --> H_CAN
    HAL --> H_UART
```

## Safety Considerations

### Hardware Reliability Features

The Device interface includes several safety-critical features for autonomous vehicle applications:

#### Register Integrity Monitoring
- **Continuous Verification**: Critical configuration registers are continuously monitored
- **Automatic Correction**: Detected corruption is immediately corrected
- **Failure Reporting**: Register failures trigger sensor health warnings
- **Statistical Analysis**: Failure patterns indicate hardware degradation

#### Communication Reliability
- **Automatic Retries**: Configurable retry mechanisms for transient failures
- **Error Detection**: CRC and acknowledgment validation where supported
- **Timeout Protection**: Prevents indefinite blocking on failed communications
- **Graceful Degradation**: Fallback modes when primary communication fails

### Critical System Integration

#### Pre-flight Checks
Register integrity verification is integrated into ArduPilot's comprehensive pre-flight check system:

```cpp
// Pre-flight register verification example
bool pre_flight_check_device(AP_HAL::Device* device) {
    // Verify all checked registers before flight
    for (uint8_t i = 0; i < 5; i++) {  // Check multiple times
        AP_HAL::Device::checkreg failed_reg;
        if (!device->check_next_register(failed_reg)) {
            printf("Pre-flight check failed: device 0x%x, reg 0x%02x\n",
                   device->get_bus_id(), failed_reg.regnum);
            return false;
        }
        delay_milliseconds(1);
    }
    return true;
}
```

#### Runtime Health Monitoring
Device health status contributes to overall vehicle health assessment:
- **EKF Integration**: Sensor health affects navigation filter confidence
- **Failsafe Triggers**: Communication failures can trigger emergency procedures
- **Mission Abort**: Critical sensor failures may abort autonomous missions
- **Landing Decision**: Degraded sensors influence landing site selection

### Best Practices

#### Memory Management
- **Static Allocation**: Use setup_checked_registers() early in initialization
- **Resource Limits**: Monitor memory usage with limited checked registers
- **Cleanup**: Properly deallocate resources in destructors

#### Performance Optimization
- **Check Frequency**: Balance reliability monitoring with CPU usage
- **Burst Operations**: Group register accesses to minimize bus overhead
- **Priority Scheduling**: Critical sensors get higher callback priorities

#### Error Handling
- **Graceful Degradation**: Design for partial functionality with failed devices
- **User Notification**: Report device issues through ground control interface
- **Diagnostic Logging**: Comprehensive failure logging for post-flight analysis

## Conclusion

The AP_HAL::Device interface provides a robust, hardware-agnostic foundation for all device communication in ArduPilot. Its combination of flexible bus abstraction, comprehensive error handling, and safety-critical reliability features makes it essential for autonomous vehicle applications where hardware integrity is paramount.

The checked register system represents a significant advancement in embedded system reliability, providing continuous hardware monitoring that can detect and correct register corruption before it affects vehicle safety. Combined with the flexible callback system and comprehensive bus support, the Device interface enables ArduPilot to maintain consistent operation across diverse hardware platforms while meeting the demanding reliability requirements of autonomous flight systems.

**Source Citations:**
- Interface definitions: `libraries/AP_HAL/Device.h:33-407`
- Checked register implementation: `libraries/AP_HAL/Device.cpp:40-275`
- Bus ID management: `libraries/AP_HAL/Device.cpp:222-274`
- Transfer operations: `libraries/AP_HAL/Device.cpp:183-203`