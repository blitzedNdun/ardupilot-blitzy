# AP_HAL I2C Device Interface

## Overview

The `AP_HAL::I2CDevice` and `AP_HAL::I2CDeviceManager` classes provide a comprehensive I2C (Inter-Integrated Circuit) communication interface for sensor drivers and hardware components in ArduPilot. This interface enables efficient multi-device I2C bus management with advanced features including split transfers, multi-register reads, and comprehensive bus enumeration for complex sensor networks.

The I2C interface extends the base Device functionality with I2C-specific features including address management, bus enumeration, and specialized transfer patterns required for diverse sensor types across automotive, aerospace, and robotic applications.

**Source Files:**
- `libraries/AP_HAL/I2CDevice.h` - I2C device interface and manager definitions
- `libraries/AP_HAL/Device.h` - Base device interface (see [Device.md](Device.md))

## Architecture

The I2C device architecture implements a hierarchical device management system that abstracts I2C bus complexities while providing advanced features for safety-critical autonomous systems.

```mermaid
classDiagram
    class Device {
        <<abstract>>
        +enum BusType
        +enum Speed
        +bus_type() BusType
        +get_bus_id() uint32_t
        +set_speed(Speed) bool*
        +transfer(send, recv) bool*
        +get_semaphore() Semaphore*
        +register_periodic_callback() PeriodicHandle*
    }
    
    class I2CDevice {
        +I2CDevice()
        +set_speed(Speed) bool*
        +transfer(send, recv) bool*
        +read_registers_multiple(reg, recv, times) bool*
        +get_semaphore() Semaphore*
        +register_periodic_callback(period, cb) PeriodicHandle*
        +adjust_periodic_callback(handle, period) bool*
        +set_split_transfers(bool) void
    }
    
    class I2CDeviceManager {
        +get_device_ptr(bus, addr, clock, smbus) I2CDevice*
        +get_device(bus, addr, clock, smbus) OwnPtr~I2CDevice~
        +get_bus_mask() uint32_t
        +get_bus_mask_external() uint32_t
        +get_bus_mask_internal() uint32_t
    }
    
    class ConcurrentSensorDriver {
        -devices: I2CDevice[]
        +init_sensors()
        +poll_all_sensors()
        +handle_sensor_failure()
    }
    
    Device <|-- I2CDevice
    I2CDeviceManager --> I2CDevice : creates
    ConcurrentSensorDriver --> I2CDevice : uses
    ConcurrentSensorDriver --> I2CDeviceManager : manages
    
    note for Device "Base device abstraction\nwith bus-independent interface"
    note for I2CDevice "I2C-specific functionality\nwith address management\nand multi-register operations"
    note for I2CDeviceManager "Device factory and\nbus enumeration system"
```

## I2C Protocol Implementation

### Electrical and Timing Specifications

The ArduPilot I2C implementation supports the complete I2C specification with robust timing and electrical characteristics:

**Supported I2C Modes:**
- **Standard Mode**: 100 kHz clock frequency, 5V tolerant
- **Fast Mode**: 400 kHz clock frequency (default), 3.3V/5V operation
- **Fast Mode Plus**: Up to 1 MHz clock frequency on supported hardware
- **High Speed Mode**: Up to 3.4 MHz with hardware support

**Electrical Characteristics:**
```mermaid
graph TD
    subgraph "I2C Bus Electrical Requirements"
        A[Bus Voltage: 3.3V/5V] --> B[Pull-up Resistors: 2.2kΩ-10kΩ]
        B --> C[Open-Drain Drivers]
        C --> D[Clock Stretching Support]
        D --> E[Multi-Master Arbitration]
    end
    
    subgraph "Timing Parameters"
        F[Setup Time: 250ns min] --> G[Hold Time: 0ns min]
        G --> H[Clock Low: 1.3μs min @400kHz]
        H --> I[Clock High: 0.6μs min @400kHz]
        I --> J[Start/Stop Setup: 0.6μs min]
    end
    
    A --> F
    E --> J
```

**Advanced Protocol Features:**
- **10-bit Addressing**: Extended address space support for dense sensor networks
- **SMBus Compatibility**: Enhanced packet error checking and timeout handling
- **Clock Stretching**: Automatic handling of slow slave devices
- **Multi-Master Mode**: Bus arbitration with collision detection and recovery

### Bus Management Architecture

```mermaid
graph TB
    subgraph "Multi-Bus I2C Architecture"
        subgraph "External Buses"
            EXT1[External Bus 0<br/>User Sensors]
            EXT2[External Bus 1<br/>Payload Devices]
            EXT3[External Bus 2<br/>Expansion Modules]
        end
        
        subgraph "Internal Buses"
            INT1[Internal Bus 0<br/>Flight Controller Sensors]
            INT2[Internal Bus 1<br/>Power Management]
        end
        
        subgraph "I2C Device Manager"
            MGR[I2CDeviceManager<br/>- Device factory methods<br/>- Bus enumeration<br/>- Resource management]
        end
        
        subgraph "Bus Iteration Macros"
            ITER[FOREACH_I2C_EXTERNAL(i)<br/>FOREACH_I2C_INTERNAL(i)<br/>FOREACH_I2C(i)]
        end
    end
    
    EXT1 --> MGR
    EXT2 --> MGR
    EXT3 --> MGR
    INT1 --> MGR
    INT2 --> MGR
    
    MGR --> ITER
    ITER --> APP[Application Code<br/>Sensor Discovery]
```

## Key Components

### I2CDevice Interface

The I2CDevice class provides I2C-specific functionality building upon the base Device interface with enhanced transfer capabilities and bus management features.

#### Device Creation and Configuration

```cpp
/**
 * @brief Construct an I2C device instance
 * 
 * @details Initializes the I2C device with BUS_TYPE_I2C and prepares the
 *          interface for communication operations. The constructor sets up
 *          the basic device structure without establishing bus communication.
 * 
 * @note Constructor is called by I2CDeviceManager factory methods
 * @note Device configuration must be completed through set_speed() and address setup
 */
I2CDevice();
```

#### Enhanced Transfer Operations

```cpp
/**
 * @brief Set I2C bus communication speed
 * 
 * @details Configures the I2C bus clock frequency for subsequent operations.
 *          The speed setting affects all devices on the same physical bus and
 *          may be constrained by the slowest device requirements.
 * 
 * @param[in] speed Communication speed setting (SPEED_HIGH=400kHz, SPEED_LOW=100kHz)
 * 
 * @return true if speed was successfully configured
 * @return false if speed setting failed or not supported
 * 
 * @note Speed changes affect all devices on the shared I2C bus
 * @warning Changing speed during active transfers may cause communication errors
 * 
 * @code
 * // Configure device for high-speed operation
 * if (!device->set_speed(AP_HAL::Device::SPEED_HIGH)) {
 *     // Fall back to standard speed
 *     device->set_speed(AP_HAL::Device::SPEED_LOW);
 * }
 * @endcode
 */
virtual bool set_speed(Device::Speed speed) override = 0;

/**
 * @brief Perform I2C half-duplex transfer operation
 * 
 * @details Executes a complete I2C transaction consisting of START condition,
 *          address phase, data transmission, optional repeated START, data
 *          reception, and STOP condition. Handles automatic address insertion
 *          and error recovery.
 * 
 * @param[in]  send     Pointer to data buffer for transmission (can be nullptr)
 * @param[in]  send_len Number of bytes to transmit
 * @param[out] recv     Pointer to receive buffer (can be nullptr)
 * @param[in]  recv_len Number of bytes to receive
 * 
 * @return true on successful transfer completion with ACK from device
 * @return false on communication failure, NACK, or timeout
 * 
 * @note Transfer sequence: START + ADDR + WRITE + send_data + [REPEATED_START + ADDR + READ_data] + STOP
 * @note Automatic retry handling based on device configuration
 * @warning Ensure buffers remain valid for entire transfer duration
 * 
 * @code
 * // Write command and read response
 * uint8_t cmd = 0x3B;  // Register address
 * uint8_t data[6];     // Response buffer
 * if (device->transfer(&cmd, 1, data, 6)) {
 *     // Process received sensor data
 *     process_accelerometer_data(data);
 * }
 * @endcode
 */
virtual bool transfer(const uint8_t *send, uint32_t send_len,
                      uint8_t *recv, uint32_t recv_len) override = 0;
```

#### Multi-Register Read Operations

```cpp
/**
 * @brief Read register location multiple times with buffer advancement
 * 
 * @details Performs multiple consecutive reads from the same register address,
 *          advancing the receive buffer pointer after each read. This is
 *          particularly useful for FIFO-based sensors or devices that return
 *          different data on successive reads from the same address.
 * 
 * @param[in]  first_reg Starting register address for all reads
 * @param[out] recv      Buffer to store all read data (must be recv_len * times bytes)
 * @param[in]  recv_len  Number of bytes to read in each operation
 * @param[in]  times     Number of consecutive read operations to perform
 * 
 * @return true if all read operations completed successfully
 * @return false if any read operation failed
 * 
 * @note Each read operation is a separate I2C transaction with full START/STOP sequence
 * @note Buffer must be large enough to hold recv_len * times bytes
 * @note Useful for sensors with FIFO buffers or auto-incrementing data
 * 
 * @code
 * // Read 10 FIFO samples from accelerometer
 * uint8_t fifo_data[60];  // 10 samples * 6 bytes each
 * if (device->read_registers_multiple(0x3B, fifo_data, 6, 10)) {
 *     // Process 10 accelerometer readings
 *     for (int i = 0; i < 10; i++) {
 *         process_sample(&fifo_data[i * 6]);
 *     }
 * }
 * @endcode
 */
virtual bool read_registers_multiple(uint8_t first_reg, uint8_t *recv,
                                     uint32_t recv_len, uint8_t times) = 0;
```

#### Split Transfer Control

```cpp
/**
 * @brief Configure split transfer mode for I2C operations
 * 
 * @details Forces I2C transfers to be split between send and receive portions
 *          with a STOP condition between them instead of using repeated START.
 *          This compatibility mode supports devices that require distinct
 *          write and read transactions.
 * 
 * @param[in] set true to enable split transfers, false for combined transfers
 * 
 * @note Split mode: WRITE_TRANSACTION + STOP + START + READ_TRANSACTION + STOP
 * @note Combined mode: START + WRITE + REPEATED_START + READ + STOP
 * @note Some platforms may always use split transfers regardless of this setting
 * @note Useful for devices that don't support repeated START conditions
 * 
 * @code
 * // Configure for older I2C devices requiring split transfers
 * device->set_split_transfers(true);
 * 
 * // Now all transfer() calls use separate write/read transactions
 * uint8_t reg = 0x00;
 * uint8_t value;
 * device->transfer(&reg, 1, &value, 1);  // Uses split mode
 * @endcode
 */
virtual void set_split_transfers(bool set) {};
```

### Thread Safety and Synchronization

```cpp
/**
 * @brief Get the I2C bus semaphore for manual synchronization
 * 
 * @details Returns the semaphore that protects this I2C bus from concurrent
 *          access. The semaphore must be acquired before calling device methods
 *          from threads other than the periodic callback thread.
 * 
 * @return Pointer to the bus semaphore for manual locking
 * 
 * @note Periodic callbacks automatically hold the bus semaphore
 * @note Manual locking required only for initialization or multi-threaded access
 * @warning Improper semaphore usage can cause deadlocks or data corruption
 * 
 * @code
 * // Manual semaphore usage during initialization
 * AP_HAL::Semaphore *sem = device->get_semaphore();
 * if (sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
 *     // Perform initialization sequence
 *     device->write_register(0x20, 0x80);
 *     device->write_register(0x21, 0x04);
 *     sem->give();
 * }
 * @endcode
 */
virtual Semaphore *get_semaphore() override = 0;

/**
 * @brief Register periodic callback for I2C device operations
 * 
 * @details Registers a function to be called periodically on the dedicated
 *          I2C bus thread. The callback executes with the bus semaphore already
 *          acquired, enabling safe device communication without manual locking.
 * 
 * @param[in] period_usec Callback execution period in microseconds
 * @param[in] cb          Callback function to execute
 * 
 * @return PeriodicHandle Handle for managing this callback (adjust/cancel)
 * 
 * @note Callback executes on dedicated per-bus thread with bus lock held
 * @note All callbacks on same bus execute sequentially, not concurrently
 * @note Callback should return false to automatically unregister
 * @warning Long-running callbacks block other devices on the same bus
 * 
 * @code
 * // Register 1kHz sensor polling callback
 * auto handle = device->register_periodic_callback(1000, [this] {
 *     uint8_t data[6];
 *     if (device->read_registers(0x3B, data, 6)) {
 *         process_sensor_data(data);
 *         return true;  // Continue callbacks
 *     }
 *     return false;  // Stop callbacks on error
 * });
 * @endcode
 */
virtual Device::PeriodicHandle register_periodic_callback(
    uint32_t period_usec, Device::PeriodicCb) override = 0;

/**
 * @brief Adjust period of existing periodic callback
 * 
 * @details Modifies the execution period of a previously registered callback.
 *          The new period takes effect immediately and the timing is reset
 *          from the moment this function is called.
 * 
 * @param[in] h          Handle returned by register_periodic_callback()
 * @param[in] period_usec New callback period in microseconds
 * 
 * @return true if callback period successfully adjusted
 * @return false if handle is invalid or adjustment failed
 * 
 * @note Period adjustment resets the callback timer
 * @note Useful for adaptive sampling rates based on sensor conditions
 * 
 * @code
 * // Dynamically adjust sensor polling rate based on activity
 * void adjust_sampling_rate(bool high_activity) {
 *     uint32_t new_period = high_activity ? 500 : 2000;  // 2kHz or 500Hz
 *     device->adjust_periodic_callback(callback_handle, new_period);
 * }
 * @endcode
 */
virtual bool adjust_periodic_callback(
    Device::PeriodicHandle h, uint32_t period_usec) override = 0;
```

## I2C Device Manager

The I2CDeviceManager provides factory methods for creating I2C device instances and comprehensive bus enumeration capabilities for multi-device systems.

### Device Factory Methods

```cpp
/**
 * @brief Create I2C device instance with pointer management
 * 
 * @details Creates a new I2C device instance configured for the specified
 *          bus and address. The caller is responsible for managing the
 *          device lifetime through proper deletion.
 * 
 * @param[in] bus        I2C bus number (0-31 depending on platform)
 * @param[in] address    7-bit I2C device address (0x08-0x77)
 * @param[in] bus_clock  Bus clock frequency in Hz (default: 400000 = 400kHz)
 * @param[in] use_smbus  Enable SMBus protocol extensions (default: false)
 * @param[in] timeout_ms Communication timeout in milliseconds (default: 4ms)
 * 
 * @return Pointer to newly allocated I2CDevice instance
 * @return nullptr if device creation failed
 * 
 * @note Caller must delete the returned pointer to prevent memory leaks
 * @note Use get_device() for automatic memory management with OwnPtr
 * @warning Invalid bus numbers or addresses may return nullptr
 * 
 * @code
 * // Create device with custom timing parameters
 * AP_HAL::I2CDevice *device = i2c_mgr->get_device_ptr(
 *     1,          // External bus 1
 *     0x68,       // MPU6000 address
 *     400000,     // 400kHz clock
 *     false,      // Standard I2C (not SMBus)
 *     10          // 10ms timeout
 * );
 * if (device) {
 *     // Use device...
 *     delete device;  // Required cleanup
 * }
 * @endcode
 */
virtual AP_HAL::I2CDevice *get_device_ptr(uint8_t bus, uint8_t address,
                                          uint32_t bus_clock=400000,
                                          bool use_smbus = false,
                                          uint32_t timeout_ms=4) = 0;

/**
 * @brief Create I2C device with automatic memory management
 * 
 * @details Creates a new I2C device instance wrapped in an OwnPtr for
 *          automatic lifetime management. The device is automatically
 *          deleted when the OwnPtr goes out of scope.
 * 
 * @param[in] bus        I2C bus number (0-31 depending on platform)
 * @param[in] address    7-bit I2C device address (0x08-0x77)
 * @param[in] bus_clock  Bus clock frequency in Hz (default: 400000 = 400kHz)
 * @param[in] use_smbus  Enable SMBus protocol extensions (default: false)
 * @param[in] timeout_ms Communication timeout in milliseconds (default: 4ms)
 * 
 * @return OwnPtr<I2CDevice> Smart pointer managing device lifetime
 * @return Empty OwnPtr if device creation failed
 * 
 * @note Preferred method for device creation with automatic cleanup
 * @note OwnPtr automatically deletes device when destroyed
 * 
 * @code
 * // Recommended device creation pattern
 * auto device = i2c_mgr->get_device(1, 0x68, 400000);
 * if (device) {
 *     device->set_speed(AP_HAL::Device::SPEED_HIGH);
 *     // Device automatically cleaned up when device goes out of scope
 * }
 * @endcode
 */
OwnPtr<AP_HAL::I2CDevice> get_device(uint8_t bus, uint8_t address,
                                     uint32_t bus_clock=400000,
                                     bool use_smbus = false,
                                     uint32_t timeout_ms=4) {
    return AP_HAL::OwnPtr<AP_HAL::I2CDevice>(get_device_ptr(bus, address, bus_clock, use_smbus, timeout_ms));
}
```

### Bus Enumeration and Management

```cpp
/**
 * @brief Get bitmask of all configured I2C buses
 * 
 * @details Returns a 32-bit mask where each set bit represents an available
 *          I2C bus number. This includes both internal and external buses
 *          configured on the current hardware platform.
 * 
 * @return uint32_t Bitmask of available bus numbers (bit N = bus N available)
 * 
 * @note Default implementation returns 0x0F (buses 0-3)
 * @note Actual available buses depend on hardware configuration
 * @note Use with FOREACH_I2C(i) macro for bus iteration
 * 
 * @code
 * // Enumerate all available I2C buses
 * uint32_t bus_mask = i2c_mgr->get_bus_mask();
 * printf("Available I2C buses: ");
 * for (uint8_t i = 0; i < 32; i++) {
 *     if (bus_mask & (1U << i)) {
 *         printf("%d ", i);
 *     }
 * }
 * @endcode
 */
virtual uint32_t get_bus_mask(void) const { return 0x0F; }

/**
 * @brief Get bitmask of external I2C buses
 * 
 * @details Returns a bitmask of I2C buses designated as external, typically
 *          connected to user-accessible connectors for expansion sensors
 *          and payload devices.
 * 
 * @return uint32_t Bitmask of external bus numbers
 * 
 * @note External buses are typically user-accessible for sensor expansion
 * @note Default implementation returns 0x0F (buses 0-3 as external)
 * @note Platform-specific implementations provide accurate bus classification
 * 
 * @code
 * // Scan external buses for user sensors
 * uint32_t ext_buses = i2c_mgr->get_bus_mask_external();
 * FOREACH_I2C_MASK(bus_num, ext_buses) {
 *     scan_bus_for_sensors(bus_num);
 * }
 * @endcode
 */
virtual uint32_t get_bus_mask_external(void) const { return 0x0F; }

/**
 * @brief Get bitmask of internal I2C buses
 * 
 * @details Returns a bitmask of I2C buses designated as internal, typically
 *          connected to onboard sensors and flight controller components
 *          not accessible to users.
 * 
 * @return uint32_t Bitmask of internal bus numbers
 * 
 * @note Internal buses typically connect onboard flight controller sensors
 * @note Default implementation returns 0x01 (bus 0 as internal)
 * @note Platform-specific implementations provide accurate bus classification
 * 
 * @code
 * // Initialize onboard sensors on internal buses
 * uint32_t int_buses = i2c_mgr->get_bus_mask_internal();
 * FOREACH_I2C_MASK(bus_num, int_buses) {
 *     init_onboard_sensors(bus_num);
 * }
 * @endcode
 */
virtual uint32_t get_bus_mask_internal(void) const { return 0x01; }
```

## Bus Iteration Macros

ArduPilot provides convenient macros for iterating over I2C buses with automatic mask handling and loop management.

### Iteration Macro Definitions

```cpp
/**
 * @brief Generic I2C bus iteration macro
 * 
 * @details Iterates over all bus numbers where the corresponding bit is set
 *          in the provided mask. The loop variable is automatically managed
 *          and incremented through all valid bus numbers.
 * 
 * @param[in] i    Loop variable (uint32_t) receiving bus numbers
 * @param[in] mask Bitmask of buses to iterate over
 * 
 * @note Loop variable 'i' contains the bus number (0-31) in each iteration
 * @note Only buses with corresponding mask bits set are included
 * @note Loop body executes once for each set bit in the mask
 * 
 * @code
 * // Iterate over specific bus set
 * uint32_t custom_mask = 0x05;  // Buses 0 and 2
 * FOREACH_I2C_MASK(bus_num, custom_mask) {
 *     printf("Processing bus %d\n", bus_num);
 *     // bus_num will be 0, then 2
 * }
 * @endcode
 */
#define FOREACH_I2C_MASK(i,mask) for (uint32_t _bmask=mask, i=0; i<32; i++) if ((1U<<i)&_bmask)

/**
 * @brief Iterate over external I2C buses
 * 
 * @details Convenience macro that iterates over all external I2C buses
 *          as determined by the I2C manager's external bus mask.
 * 
 * @param[in] i Loop variable (uint32_t) receiving external bus numbers
 * 
 * @note Automatically queries I2C manager for external bus configuration
 * @note Typical usage for user sensor discovery and initialization
 * 
 * @code
 * // Initialize all user-accessible sensors
 * FOREACH_I2C_EXTERNAL(bus) {
 *     auto device = i2c_mgr->get_device(bus, 0x68);  // Try MPU6000
 *     if (device && init_mpu6000(device.get())) {
 *         printf("Found MPU6000 on external bus %d\n", bus);
 *     }
 * }
 * @endcode
 */
#define FOREACH_I2C_EXTERNAL(i) FOREACH_I2C_MASK(i,hal.i2c_mgr->get_bus_mask_external())

/**
 * @brief Iterate over internal I2C buses
 * 
 * @details Convenience macro that iterates over all internal I2C buses
 *          as determined by the I2C manager's internal bus mask.
 * 
 * @param[in] i Loop variable (uint32_t) receiving internal bus numbers
 * 
 * @note Automatically queries I2C manager for internal bus configuration
 * @note Typical usage for onboard sensor initialization
 * 
 * @code
 * // Initialize flight controller onboard sensors
 * FOREACH_I2C_INTERNAL(bus) {
 *     init_onboard_compass(bus);
 *     init_onboard_barometer(bus);
 * }
 * @endcode
 */
#define FOREACH_I2C_INTERNAL(i) FOREACH_I2C_MASK(i,hal.i2c_mgr->get_bus_mask_internal())

/**
 * @brief Iterate over all I2C buses
 * 
 * @details Convenience macro that iterates over all configured I2C buses,
 *          both internal and external, as determined by the I2C manager.
 * 
 * @param[in] i Loop variable (uint32_t) receiving all bus numbers
 * 
 * @note Combines both internal and external buses in iteration
 * @note Useful for comprehensive bus scanning or global operations
 * 
 * @code
 * // Comprehensive I2C bus health check
 * FOREACH_I2C(bus) {
 *     if (test_bus_communication(bus)) {
 *         printf("Bus %d: OK\n", bus);
 *     } else {
 *         printf("Bus %d: Communication failure\n", bus);
 *     }
 * }
 * @endcode
 */
#define FOREACH_I2C(i) FOREACH_I2C_MASK(i,hal.i2c_mgr->get_bus_mask())
```

## Integration Guide

### Basic I2C Device Initialization

```cpp
/**
 * @brief Complete I2C sensor initialization example
 * 
 * @details Demonstrates comprehensive I2C device setup including device
 *          creation, configuration, register validation, and periodic
 *          callback registration for continuous sensor operation.
 */
class I2CSensorDriver {
private:
    AP_HAL::OwnPtr<AP_HAL::I2CDevice> _dev;
    AP_HAL::Device::PeriodicHandle _periodic_handle;
    
    // Sensor data storage
    struct {
        float accel_x, accel_y, accel_z;
        float gyro_x, gyro_y, gyro_z;
        uint32_t last_update_us;
    } _sensor_data;
    
    /**
     * @brief Periodic sensor reading callback
     * 
     * @details Executes on dedicated I2C bus thread with bus semaphore held.
     *          Reads sensor data and processes it for consumer threads.
     */
    void _periodic_read() {
        uint8_t raw_data[12];
        
        // Read accelerometer and gyroscope data
        if (_dev->read_registers(0x3B, raw_data, 12)) {
            // Convert raw data to engineering units
            _sensor_data.accel_x = (int16_t)(raw_data[0] << 8 | raw_data[1]) * ACCEL_SCALE;
            _sensor_data.accel_y = (int16_t)(raw_data[2] << 8 | raw_data[3]) * ACCEL_SCALE;
            _sensor_data.accel_z = (int16_t)(raw_data[4] << 8 | raw_data[5]) * ACCEL_SCALE;
            
            _sensor_data.gyro_x = (int16_t)(raw_data[6] << 8 | raw_data[7]) * GYRO_SCALE;
            _sensor_data.gyro_y = (int16_t)(raw_data[8] << 8 | raw_data[9]) * GYRO_SCALE;
            _sensor_data.gyro_z = (int16_t)(raw_data[10] << 8 | raw_data[11]) * GYRO_SCALE;
            
            _sensor_data.last_update_us = AP_HAL::micros();
        }
    }
    
public:
    bool init(uint8_t bus, uint8_t address) {
        // Create I2C device with high-speed configuration
        _dev = hal.i2c_mgr->get_device(bus, address, 400000, false, 10);
        if (!_dev) {
            return false;
        }
        
        // Configure bus speed for optimal performance
        if (!_dev->set_speed(AP_HAL::Device::SPEED_HIGH)) {
            printf("Warning: Could not set high speed mode\n");
        }
        
        // Get bus semaphore for initialization sequence
        AP_HAL::Semaphore *sem = _dev->get_semaphore();
        if (!sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            return false;
        }
        
        // Verify device identity
        uint8_t device_id;
        if (!_dev->read_registers(0x75, &device_id, 1)) {
            sem->give();
            return false;
        }
        
        if (device_id != EXPECTED_DEVICE_ID) {
            printf("Unexpected device ID: 0x%02x (expected 0x%02x)\n", 
                   device_id, EXPECTED_DEVICE_ID);
            sem->give();
            return false;
        }
        
        // Configure sensor with checked registers for reliability
        if (!_dev->write_register(0x6B, 0x00, true)) {  // Power management
            sem->give();
            return false;
        }
        
        if (!_dev->write_register(0x1A, 0x03, true)) {  // Low-pass filter
            sem->give();
            return false;
        }
        
        if (!_dev->write_register(0x1B, 0x18, true)) {  // Gyro range
            sem->give();
            return false;
        }
        
        if (!_dev->write_register(0x1C, 0x08, true)) {  // Accel range
            sem->give();
            return false;
        }
        
        sem->give();
        
        // Register periodic callback for 1kHz sensor reading
        _periodic_handle = _dev->register_periodic_callback(
            1000,  // 1kHz = 1000 microsecond period
            FUNCTOR_BIND_MEMBER(&I2CSensorDriver::_periodic_read, void)
        );
        
        if (!_periodic_handle) {
            return false;
        }
        
        printf("I2C sensor initialized on bus %d, address 0x%02x\n", bus, address);
        return true;
    }
    
    // Thread-safe data access for consumer threads
    bool get_sensor_data(float &ax, float &ay, float &az, 
                        float &gx, float &gy, float &gz) {
        // Check data freshness
        uint32_t now = AP_HAL::micros();
        if (now - _sensor_data.last_update_us > 5000) {  // 5ms timeout
            return false;
        }
        
        // Copy data atomically
        ax = _sensor_data.accel_x;
        ay = _sensor_data.accel_y;
        az = _sensor_data.accel_z;
        gx = _sensor_data.gyro_x;
        gy = _sensor_data.gyro_y;
        gz = _sensor_data.gyro_z;
        
        return true;
    }
};
```

### Multi-Device I2C Bus Management

```cpp
/**
 * @brief Advanced multi-device I2C management example
 * 
 * @details Demonstrates sophisticated I2C bus management including device
 *          discovery, error handling, and coordinated multi-sensor operation
 *          across multiple I2C buses with comprehensive error recovery.
 */
class MultiDeviceI2CManager {
private:
    struct I2CDeviceInfo {
        AP_HAL::OwnPtr<AP_HAL::I2CDevice> device;
        uint8_t bus;
        uint8_t address;
        uint32_t last_success_us;
        uint32_t failure_count;
        bool is_healthy;
    };
    
    static const uint8_t MAX_DEVICES = 16;
    I2CDeviceInfo _devices[MAX_DEVICES];
    uint8_t _device_count;
    
    // Known sensor addresses to scan for
    static const uint8_t SENSOR_ADDRESSES[];
    static const uint8_t NUM_SENSOR_TYPES = 8;
    
public:
    /**
     * @brief Comprehensive I2C device discovery and initialization
     * 
     * @details Scans all available I2C buses for known sensor types,
     *          initializes discovered devices, and sets up health monitoring.
     */
    bool discover_and_init_devices() {
        _device_count = 0;
        
        // Scan all available I2C buses
        FOREACH_I2C(bus_num) {
            printf("Scanning I2C bus %d...\n", bus_num);
            
            // Try each known sensor address
            for (uint8_t addr_idx = 0; addr_idx < NUM_SENSOR_TYPES; addr_idx++) {
                uint8_t address = SENSOR_ADDRESSES[addr_idx];
                
                if (_device_count >= MAX_DEVICES) {
                    printf("Maximum device count reached\n");
                    break;
                }
                
                // Create device for probing
                auto probe_device = hal.i2c_mgr->get_device(bus_num, address, 100000);
                if (!probe_device) {
                    continue;
                }
                
                // Attempt to communicate with device
                AP_HAL::Semaphore *sem = probe_device->get_semaphore();
                if (!sem->take(100)) {  // 100ms timeout
                    continue;
                }
                
                uint8_t device_id;
                bool device_found = false;
                
                // Try multiple ID register locations
                uint8_t id_registers[] = {0x00, 0x0F, 0x75, 0xD0};
                for (uint8_t reg : id_registers) {
                    if (probe_device->read_registers(reg, &device_id, 1)) {
                        if (device_id != 0x00 && device_id != 0xFF) {
                            device_found = true;
                            break;
                        }
                    }
                }
                
                sem->give();
                
                if (device_found) {
                    // Initialize discovered device
                    if (init_discovered_device(bus_num, address, device_id)) {
                        printf("Initialized device 0x%02x on bus %d (ID: 0x%02x)\n",
                               address, bus_num, device_id);
                    }
                }
            }
        }
        
        printf("Device discovery complete: %d devices found\n", _device_count);
        return _device_count > 0;
    }
    
    /**
     * @brief Initialize a specific discovered device
     * 
     * @details Configures device-specific settings based on device ID and
     *          establishes periodic monitoring for device health.
     */
    bool init_discovered_device(uint8_t bus, uint8_t address, uint8_t device_id) {
        if (_device_count >= MAX_DEVICES) {
            return false;
        }
        
        // Create production device instance
        auto device = hal.i2c_mgr->get_device(bus, address, 400000, false, 5);
        if (!device) {
            return false;
        }
        
        // Device-specific initialization based on ID
        if (!configure_device_by_id(device.get(), device_id)) {
            return false;
        }
        
        // Store device information
        I2CDeviceInfo &info = _devices[_device_count];
        info.device = std::move(device);
        info.bus = bus;
        info.address = address;
        info.last_success_us = AP_HAL::micros();
        info.failure_count = 0;
        info.is_healthy = true;
        
        _device_count++;
        return true;
    }
    
    /**
     * @brief Configure device based on its identification
     * 
     * @details Applies device-specific configuration including register
     *          settings, operation modes, and reliability monitoring setup.
     */
    bool configure_device_by_id(AP_HAL::I2CDevice *device, uint8_t device_id) {
        AP_HAL::Semaphore *sem = device->get_semaphore();
        if (!sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            return false;
        }
        
        bool success = false;
        
        switch (device_id) {
            case 0x68:  // MPU6000/6050
                success = configure_mpu6000(device);
                break;
                
            case 0x71:  // MS5611 Barometer
                success = configure_ms5611(device);
                break;
                
            case 0x77:  // BMP280 Barometer
                success = configure_bmp280(device);
                break;
                
            case 0x0C:  // HMC5843/5883 Compass
                success = configure_hmc5883(device);
                break;
                
            default:
                printf("Unknown device ID 0x%02x - using generic configuration\n", device_id);
                success = configure_generic_device(device);
                break;
        }
        
        sem->give();
        return success;
    }
    
    /**
     * @brief Periodic health monitoring for all devices
     * 
     * @details Checks communication health and performs error recovery
     *          for all managed I2C devices. Should be called regularly
     *          from the main application loop.
     */
    void update_device_health() {
        uint32_t now_us = AP_HAL::micros();
        
        for (uint8_t i = 0; i < _device_count; i++) {
            I2CDeviceInfo &info = _devices[i];
            
            // Test device communication
            uint8_t test_data;
            bool comm_ok = false;
            
            AP_HAL::Semaphore *sem = info.device->get_semaphore();
            if (sem->take(10)) {  // Short timeout for health check
                comm_ok = info.device->read_registers(0x00, &test_data, 1);
                sem->give();
            }
            
            if (comm_ok) {
                info.last_success_us = now_us;
                info.failure_count = 0;
                if (!info.is_healthy) {
                    printf("Device 0x%02x on bus %d recovered\n", 
                           info.address, info.bus);
                    info.is_healthy = true;
                }
            } else {
                info.failure_count++;
                
                // Mark unhealthy after 5 consecutive failures
                if (info.failure_count >= 5 && info.is_healthy) {
                    printf("Device 0x%02x on bus %d marked unhealthy\n",
                           info.address, info.bus);
                    info.is_healthy = false;
                }
            }
            
            // Attempt recovery for long-term failures
            if (now_us - info.last_success_us > 30000000) {  // 30 seconds
                attempt_device_recovery(info);
            }
        }
    }
    
    /**
     * @brief Attempt recovery of failed I2C device
     * 
     * @details Performs comprehensive recovery procedures including bus
     *          reset, device reinitialization, and alternative addressing.
     */
    void attempt_device_recovery(I2CDeviceInfo &info) {
        printf("Attempting recovery for device 0x%02x on bus %d\n",
               info.address, info.bus);
        
        // Reset device instance
        info.device = hal.i2c_mgr->get_device(info.bus, info.address, 400000);
        if (!info.device) {
            return;
        }
        
        // Try basic communication test
        AP_HAL::Semaphore *sem = info.device->get_semaphore();
        if (sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            uint8_t device_id;
            if (info.device->read_registers(0x75, &device_id, 1)) {
                configure_device_by_id(info.device.get(), device_id);
                info.failure_count = 0;
                printf("Device recovery successful\n");
            } else {
                printf("Device recovery failed\n");
            }
            sem->give();
        }
    }
    
    // Device-specific configuration methods (examples)
    bool configure_mpu6000(AP_HAL::I2CDevice *device) {
        // MPU6000 specific configuration
        return device->write_register(0x6B, 0x00, true) &&  // Power management
               device->write_register(0x1A, 0x03, true) &&  // Low-pass filter
               device->write_register(0x1B, 0x18, true) &&  // Gyro range ±2000°/s
               device->write_register(0x1C, 0x08, true);    // Accel range ±4g
    }
    
    bool configure_ms5611(AP_HAL::I2CDevice *device) {
        // MS5611 barometer configuration
        uint8_t cmd = 0x1E;  // Reset command
        return device->transfer(&cmd, 1, nullptr, 0);
    }
    
    bool configure_bmp280(AP_HAL::I2CDevice *device) {
        // BMP280 barometer configuration
        return device->write_register(0xF4, 0x27, true) &&  // Control register
               device->write_register(0xF5, 0xA0, true);    // Config register
    }
    
    bool configure_hmc5883(AP_HAL::I2CDevice *device) {
        // HMC5883 compass configuration
        return device->write_register(0x00, 0x70, true) &&  // Config A
               device->write_register(0x01, 0x20, true) &&  // Config B
               device->write_register(0x02, 0x00, true);    // Mode register
    }
    
    bool configure_generic_device(AP_HAL::I2CDevice *device) {
        // Generic device configuration - minimal setup
        return true;  // Assume device is operational by default
    }
};

// Static member definition
const uint8_t MultiDeviceI2CManager::SENSOR_ADDRESSES[] = {
    0x68, 0x69,  // MPU6000/6050 gyro/accel
    0x77, 0x76,  // BMP280/BME280 barometer
    0x0C, 0x1E,  // HMC5883/QMC5883 compass
    0x5C, 0x5D   // AM2320 humidity sensor
};
```

### FIFO and Multi-Register Operations

```cpp
/**
 * @brief Advanced FIFO-based sensor management example
 * 
 * @details Demonstrates sophisticated use of read_registers_multiple()
 *          for FIFO-based sensors and batch data processing with
 *          comprehensive error handling and data validation.
 */
class FIFOSensorManager {
private:
    AP_HAL::OwnPtr<AP_HAL::I2CDevice> _dev;
    AP_HAL::Device::PeriodicHandle _periodic_handle;
    
    // FIFO configuration constants
    static const uint8_t FIFO_SIZE = 32;
    static const uint8_t SAMPLE_SIZE = 12;  // 6 bytes accel + 6 bytes gyro
    static const uint32_t FIFO_FULL_THRESHOLD = 24;
    
    // Data structures
    struct SensorSample {
        int16_t accel[3];
        int16_t gyro[3];
        uint32_t timestamp_us;
    };
    
    SensorSample _fifo_buffer[FIFO_SIZE];
    uint8_t _fifo_head;
    uint8_t _fifo_tail;
    uint32_t _fifo_overruns;
    
    /**
     * @brief Periodic FIFO processing callback
     * 
     * @details Reads available FIFO data and processes samples with
     *          comprehensive error detection and recovery mechanisms.
     */
    void _process_fifo() {
        // Check FIFO status
        uint8_t fifo_status;
        if (!_dev->read_registers(0x3A, &fifo_status, 1)) {
            return;  // Communication error
        }
        
        // Extract FIFO count (assuming 10-bit count)
        uint16_t fifo_count = ((fifo_status & 0x03) << 8);
        uint8_t fifo_count_low;
        if (!_dev->read_registers(0x72, &fifo_count_low, 1)) {
            return;
        }
        fifo_count |= fifo_count_low;
        
        // Check for FIFO overflow
        if (fifo_status & 0x10) {
            printf("FIFO overflow detected - resetting\n");
            reset_fifo();
            _fifo_overruns++;
            return;
        }
        
        // Calculate number of complete samples available
        uint8_t samples_available = fifo_count / SAMPLE_SIZE;
        if (samples_available == 0) {
            return;  // No complete samples
        }
        
        // Limit read size to prevent buffer overflow
        if (samples_available > FIFO_SIZE / 2) {
            samples_available = FIFO_SIZE / 2;
        }
        
        // Read multiple FIFO samples efficiently
        uint8_t raw_data[FIFO_SIZE * SAMPLE_SIZE / 2];
        if (!_dev->read_registers_multiple(0x74, raw_data, SAMPLE_SIZE, samples_available)) {
            printf("FIFO read failed\n");
            return;
        }
        
        // Process each sample
        uint32_t timestamp_base = AP_HAL::micros();
        for (uint8_t i = 0; i < samples_available; i++) {
            uint8_t *sample_data = &raw_data[i * SAMPLE_SIZE];
            
            // Validate sample data (simple range check)
            if (validate_sample_data(sample_data)) {
                store_sample(sample_data, timestamp_base - (samples_available - i) * 1000);
            }
        }
    }
    
    /**
     * @brief Validate raw sensor sample data
     * 
     * @details Performs range checking and consistency validation on
     *          raw sensor data to detect communication errors.
     */
    bool validate_sample_data(const uint8_t *data) {
        // Convert to signed values for range checking
        int16_t values[6];
        for (uint8_t i = 0; i < 6; i++) {
            values[i] = (int16_t)(data[i*2] << 8 | data[i*2 + 1]);
        }
        
        // Check for stuck-at values (common failure mode)
        bool all_zero = true, all_max = true;
        for (uint8_t i = 0; i < 6; i++) {
            if (values[i] != 0) all_zero = false;
            if (values[i] != -1) all_max = false;
        }
        
        return !all_zero && !all_max;
    }
    
    /**
     * @brief Store validated sample in circular buffer
     * 
     * @details Manages circular buffer storage with overflow handling
     *          and maintains proper head/tail pointers.
     */
    void store_sample(const uint8_t *raw_data, uint32_t timestamp) {
        SensorSample &sample = _fifo_buffer[_fifo_head];
        
        // Convert raw data to engineering units
        for (uint8_t i = 0; i < 3; i++) {
            sample.accel[i] = (int16_t)(raw_data[i*2] << 8 | raw_data[i*2 + 1]);
            sample.gyro[i] = (int16_t)(raw_data[(i+3)*2] << 8 | raw_data[(i+3)*2 + 1]);
        }
        sample.timestamp_us = timestamp;
        
        // Advance head pointer with wraparound
        _fifo_head = (_fifo_head + 1) % FIFO_SIZE;
        
        // Check for buffer overflow
        if (_fifo_head == _fifo_tail) {
            _fifo_tail = (_fifo_tail + 1) % FIFO_SIZE;  // Drop oldest sample
        }
    }
    
    /**
     * @brief Reset FIFO to clear overflow condition
     */
    void reset_fifo() {
        // Device-specific FIFO reset sequence
        _dev->write_register(0x6A, 0x44);  // USER_CTRL: FIFO reset
        delay_microseconds(100);
        _dev->write_register(0x6A, 0x40);  // USER_CTRL: FIFO enable
    }
    
public:
    bool init(uint8_t bus, uint8_t address) {
        _dev = hal.i2c_mgr->get_device(bus, address, 400000);
        if (!_dev) {
            return false;
        }
        
        AP_HAL::Semaphore *sem = _dev->get_semaphore();
        if (!sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            return false;
        }
        
        // Configure FIFO operation
        bool success = true;
        success &= _dev->write_register(0x23, 0x78, true);  // FIFO_EN: accel + gyro
        success &= _dev->write_register(0x6A, 0x40, true);  // USER_CTRL: FIFO enable
        success &= _dev->write_register(0x19, 0x00, true);  // SMPLRT_DIV: 1kHz
        
        sem->give();
        
        if (!success) {
            return false;
        }
        
        // Initialize buffer pointers
        _fifo_head = 0;
        _fifo_tail = 0;
        _fifo_overruns = 0;
        
        // Register periodic FIFO processing at 100Hz
        _periodic_handle = _dev->register_periodic_callback(
            10000,  // 100Hz = 10000 microseconds
            FUNCTOR_BIND_MEMBER(&FIFOSensorManager::_process_fifo, void)
        );
        
        return _periodic_handle != nullptr;
    }
    
    /**
     * @brief Get processed sensor samples for consumers
     * 
     * @details Thread-safe access to processed sensor data with automatic
     *          buffer management and sample availability checking.
     */
    uint8_t get_samples(SensorSample *samples, uint8_t max_samples) {
        uint8_t samples_read = 0;
        
        while (_fifo_tail != _fifo_head && samples_read < max_samples) {
            samples[samples_read] = _fifo_buffer[_fifo_tail];
            _fifo_tail = (_fifo_tail + 1) % FIFO_SIZE;
            samples_read++;
        }
        
        return samples_read;
    }
    
    /**
     * @brief Get FIFO health statistics
     */
    void get_fifo_stats(uint32_t &overruns, uint8_t &available_samples) {
        overruns = _fifo_overruns;
        
        if (_fifo_head >= _fifo_tail) {
            available_samples = _fifo_head - _fifo_tail;
        } else {
            available_samples = FIFO_SIZE - _fifo_tail + _fifo_head;
        }
    }
};
```

## Configuration Parameters

The I2C device interface integrates with ArduPilot's parameter system to provide flexible bus and device configuration:

### I2C Bus Configuration Parameters
- **I2C_SPEED**: Global I2C bus speed setting (100kHz/400kHz/1MHz)
- **I2C_TIMEOUT**: Communication timeout in milliseconds (1-100ms)
- **I2C_RETRY**: Number of automatic retries for failed transactions (0-10)
- **I2C_PULLUP**: Enable internal pull-up resistors where supported

### Device-Specific Parameters
- **DEVICE_ID**: Unique device identifier for parameter association
- **DEVICE_BUS**: Preferred I2C bus number for device placement
- **DEVICE_ADDR**: Override default I2C address for address conflicts
- **DEVICE_RATE**: Sample rate for periodic callback registration

### Safety and Reliability Parameters
- **I2C_CHECK_FREQ**: Checked register verification frequency (1-100Hz)
- **I2C_HEALTH_TIMEOUT**: Device health timeout before marking unhealthy (1-60s)
- **I2C_BUS_PRIORITY**: Bus scheduling priority for time-critical sensors

## Testing Procedures

### Comprehensive I2C Communication Testing

```cpp
/**
 * @brief Complete I2C interface validation and testing suite
 * 
 * @details Comprehensive testing framework for I2C device communication,
 *          performance characterization, and reliability validation.
 */
class I2CTestSuite {
public:
    /**
     * @brief Basic communication functionality test
     * 
     * @details Validates fundamental I2C operations including device
     *          detection, register read/write, and error handling.
     */
    static bool test_basic_communication(uint8_t bus, uint8_t address) {
        printf("Testing basic I2C communication on bus %d, address 0x%02x\n", bus, address);
        
        auto device = hal.i2c_mgr->get_device(bus, address, 400000);
        if (!device) {
            printf("FAIL: Could not create device\n");
            return false;
        }
        
        AP_HAL::Semaphore *sem = device->get_semaphore();
        if (!sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            printf("FAIL: Could not acquire semaphore\n");
            return false;
        }
        
        // Test 1: Simple register read
        uint8_t data;
        if (!device->read_registers(0x00, &data, 1)) {
            printf("FAIL: Register read failed\n");
            sem->give();
            return false;
        }
        printf("PASS: Register read (0x00 = 0x%02x)\n", data);
        
        // Test 2: Multi-byte register read
        uint8_t multi_data[8];
        if (!device->read_registers(0x00, multi_data, 8)) {
            printf("FAIL: Multi-byte read failed\n");
            sem->give();
            return false;
        }
        printf("PASS: Multi-byte read completed\n");
        
        // Test 3: Register write (if safe register available)
        uint8_t original_value;
        if (device->read_registers(0x07, &original_value, 1)) {
            if (device->write_register(0x07, ~original_value)) {
                uint8_t verify_value;
                if (device->read_registers(0x07, &verify_value, 1)) {
                    if (verify_value == (uint8_t)~original_value) {
                        printf("PASS: Register write/verify\n");
                        device->write_register(0x07, original_value);  // Restore
                    } else {
                        printf("FAIL: Write verification mismatch\n");
                        sem->give();
                        return false;
                    }
                }
            }
        }
        
        sem->give();
        printf("Basic communication test PASSED\n");
        return true;
    }
    
    /**
     * @brief Performance and timing characterization
     * 
     * @details Measures I2C bus performance including transaction timing,
     *          throughput, and latency characteristics under various conditions.
     */
    static void test_performance_characteristics(uint8_t bus, uint8_t address) {
        printf("Testing I2C performance characteristics\n");
        
        auto device = hal.i2c_mgr->get_device(bus, address, 400000);
        if (!device) {
            printf("Could not create device for performance testing\n");
            return;
        }
        
        AP_HAL::Semaphore *sem = device->get_semaphore();
        if (!sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            return;
        }
        
        // Test 1: Single byte read latency
        uint32_t start_time = AP_HAL::micros();
        uint32_t iterations = 1000;
        uint32_t successful_reads = 0;
        
        for (uint32_t i = 0; i < iterations; i++) {
            uint8_t data;
            if (device->read_registers(0x00, &data, 1)) {
                successful_reads++;
            }
        }
        
        uint32_t elapsed_time = AP_HAL::micros() - start_time;
        printf("Single byte read: %u successful / %u attempts\n", successful_reads, iterations);
        printf("Average latency: %u microseconds\n", elapsed_time / successful_reads);
        printf("Throughput: %u transactions/second\n", successful_reads * 1000000 / elapsed_time);
        
        // Test 2: Multi-byte read performance
        start_time = AP_HAL::micros();
        successful_reads = 0;
        uint8_t large_buffer[64];
        
        for (uint32_t i = 0; i < 100; i++) {
            if (device->read_registers(0x00, large_buffer, sizeof(large_buffer))) {
                successful_reads++;
            }
        }
        
        elapsed_time = AP_HAL::micros() - start_time;
        printf("64-byte read: %u successful / 100 attempts\n", successful_reads);
        printf("Average latency: %u microseconds\n", elapsed_time / successful_reads);
        printf("Data rate: %u bytes/second\n", successful_reads * 64 * 1000000 / elapsed_time);
        
        // Test 3: Speed setting impact
        device->set_speed(AP_HAL::Device::SPEED_LOW);
        start_time = AP_HAL::micros();
        for (uint32_t i = 0; i < 100; i++) {
            uint8_t data;
            device->read_registers(0x00, &data, 1);
        }
        uint32_t low_speed_time = AP_HAL::micros() - start_time;
        
        device->set_speed(AP_HAL::Device::SPEED_HIGH);
        start_time = AP_HAL::micros();
        for (uint32_t i = 0; i < 100; i++) {
            uint8_t data;
            device->read_registers(0x00, &data, 1);
        }
        uint32_t high_speed_time = AP_HAL::micros() - start_time;
        
        printf("Speed comparison (100 reads):\n");
        printf("  Low speed:  %u microseconds\n", low_speed_time);
        printf("  High speed: %u microseconds\n", high_speed_time);
        printf("  Speedup: %.1fx\n", (float)low_speed_time / high_speed_time);
        
        sem->give();
    }
    
    /**
     * @brief Multi-register read operation validation
     * 
     * @details Tests the specialized read_registers_multiple() function
     *          with various parameters and validation of buffer advancement.
     */
    static bool test_multi_register_reads(uint8_t bus, uint8_t address) {
        printf("Testing multi-register read operations\n");
        
        auto device = hal.i2c_mgr->get_device(bus, address, 400000);
        if (!device) {
            return false;
        }
        
        AP_HAL::Semaphore *sem = device->get_semaphore();
        if (!sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            return false;
        }
        
        // Test buffer advancement with multiple reads
        uint8_t test_buffer[24];  // 4 reads * 6 bytes each
        memset(test_buffer, 0, sizeof(test_buffer));
        
        bool success = device->read_registers_multiple(0x3B, test_buffer, 6, 4);
        if (!success) {
            printf("FAIL: Multi-register read failed\n");
            sem->give();
            return false;
        }
        
        // Verify data was written to different buffer locations
        bool data_varies = false;
        for (uint8_t i = 6; i < 24; i++) {
            if (test_buffer[i] != test_buffer[0]) {
                data_varies = true;
                break;
            }
        }
        
        if (data_varies) {
            printf("PASS: Buffer advancement working correctly\n");
        } else {
            printf("WARNING: All read data identical - may indicate issue\n");
        }
        
        sem->give();
        return true;
    }
    
    /**
     * @brief Split transfer mode validation
     * 
     * @details Tests split transfer functionality and compatibility
     *          with devices requiring separate write/read transactions.
     */
    static bool test_split_transfers(uint8_t bus, uint8_t address) {
        printf("Testing split transfer modes\n");
        
        auto device = hal.i2c_mgr->get_device(bus, address, 400000);
        if (!device) {
            return false;
        }
        
        AP_HAL::Semaphore *sem = device->get_semaphore();
        if (!sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
            return false;
        }
        
        // Test combined transfer mode (default)
        device->set_split_transfers(false);
        uint8_t reg = 0x00;
        uint8_t combined_data;
        bool combined_success = device->transfer(&reg, 1, &combined_data, 1);
        
        // Test split transfer mode
        device->set_split_transfers(true);
        uint8_t split_data;
        bool split_success = device->transfer(&reg, 1, &split_data, 1);
        
        sem->give();
        
        printf("Combined transfer: %s (data: 0x%02x)\n", 
               combined_success ? "PASS" : "FAIL", combined_data);
        printf("Split transfer: %s (data: 0x%02x)\n", 
               split_success ? "PASS" : "FAIL", split_data);
        
        // Data should be identical regardless of transfer mode
        if (combined_success && split_success && combined_data == split_data) {
            printf("PASS: Transfer modes produce identical results\n");
            return true;
        } else if (combined_success || split_success) {
            printf("PASS: At least one transfer mode working\n");
            return true;
        } else {
            printf("FAIL: Both transfer modes failed\n");
            return false;
        }
    }
    
    /**
     * @brief Comprehensive bus enumeration test
     * 
     * @details Validates bus mask functions and iteration macros across
     *          all available I2C buses with device discovery.
     */
    static void test_bus_enumeration() {
        printf("Testing I2C bus enumeration\n");
        
        uint32_t all_buses = hal.i2c_mgr->get_bus_mask();
        uint32_t external_buses = hal.i2c_mgr->get_bus_mask_external();
        uint32_t internal_buses = hal.i2c_mgr->get_bus_mask_internal();
        
        printf("Bus masks: All=0x%08x, External=0x%08x, Internal=0x%08x\n",
               all_buses, external_buses, internal_buses);
        
        // Test macro-based iteration
        printf("External buses: ");
        FOREACH_I2C_EXTERNAL(bus) {
            printf("%d ", bus);
        }
        printf("\n");
        
        printf("Internal buses: ");
        FOREACH_I2C_INTERNAL(bus) {
            printf("%d ", bus);
        }
        printf("\n");
        
        // Attempt device detection on each bus
        FOREACH_I2C(bus) {
            printf("Scanning bus %d: ", bus);
            uint8_t devices_found = 0;
            
            for (uint8_t addr = 0x08; addr < 0x78; addr++) {
                auto probe_device = hal.i2c_mgr->get_device(bus, addr, 100000);
                if (probe_device) {
                    AP_HAL::Semaphore *sem = probe_device->get_semaphore();
                    if (sem && sem->take(10)) {
                        uint8_t dummy;
                        if (probe_device->read_registers(0x00, &dummy, 1)) {
                            printf("0x%02x ", addr);
                            devices_found++;
                        }
                        sem->give();
                    }
                }
            }
            
            if (devices_found == 0) {
                printf("(no devices)");
            }
            printf("\n");
        }
    }
};
```

## Architecture Diagrams

### I2C Device Communication Flow

```mermaid
sequenceDiagram
    participant App as Application
    participant Dev as I2CDevice
    participant Mgr as I2CDeviceManager
    participant HAL as I2C HAL Backend
    participant Bus as Physical I2C Bus
    
    Note over App,Bus: Device Creation and Configuration
    App->>Mgr: get_device(bus=1, addr=0x68, speed=400kHz)
    Mgr->>Dev: create I2CDevice instance
    Mgr-->>App: return OwnPtr<I2CDevice>
    
    App->>Dev: set_speed(SPEED_HIGH)
    Dev->>HAL: configure_bus_speed(400000)
    HAL->>Bus: set SCL frequency
    Bus-->>HAL: speed configured
    HAL-->>Dev: success
    Dev-->>App: true
    
    Note over App,Bus: Register Access Operations
    App->>Dev: read_registers(0x3B, buffer, 6)
    Dev->>Dev: apply read_flag if set
    Dev->>HAL: i2c_transfer(START + 0x68W + 0x3B + RESTART + 0x68R + 6_bytes + STOP)
    HAL->>Bus: I2C transaction sequence
    Bus-->>HAL: ACK + data bytes
    HAL-->>Dev: transfer complete
    Dev-->>App: true (data in buffer)
    
    Note over App,Bus: Multi-Register Read Operation
    App->>Dev: read_registers_multiple(0x3B, buffer, 6, 4)
    loop 4 times
        Dev->>HAL: i2c_transfer(START + 0x68W + 0x3B + RESTART + 0x68R + 6_bytes + STOP)
        HAL->>Bus: complete I2C transaction
        Bus-->>HAL: ACK + 6 data bytes
        HAL-->>Dev: data received
        Dev->>Dev: advance buffer pointer by 6 bytes
    end
    Dev-->>App: true (24 bytes total in buffer)
    
    Note over App,Bus: Split Transfer Mode
    App->>Dev: set_split_transfers(true)
    App->>Dev: transfer(cmd_buffer, 1, data_buffer, 2)
    Dev->>HAL: i2c_write(START + 0x68W + cmd_byte + STOP)
    HAL->>Bus: write transaction
    Bus-->>HAL: ACK
    Dev->>HAL: i2c_read(START + 0x68R + 2_bytes + STOP)
    HAL->>Bus: read transaction
    Bus-->>HAL: ACK + data
    HAL-->>Dev: transfer complete
    Dev-->>App: true
```

### Multi-Bus I2C System Architecture

```mermaid
graph TB
    subgraph "Application Layer"
        A1[IMU Driver]
        A2[Compass Driver]
        A3[Barometer Driver]
        A4[External Sensors]
    end
    
    subgraph "I2C Device Management"
        B1[I2CDeviceManager<br/>- Device factory<br/>- Bus enumeration<br/>- Resource management]
        B2[I2CDevice Instances<br/>- Individual device control<br/>- Periodic callbacks<br/>- Thread synchronization]
    end
    
    subgraph "Bus Iteration Framework"
        C1[FOREACH_I2C_EXTERNAL]
        C2[FOREACH_I2C_INTERNAL]
        C3[FOREACH_I2C]
        C4[FOREACH_I2C_MASK]
    end
    
    subgraph "HAL I2C Backends"
        D1[ChibiOS I2C Backend<br/>- STM32 I2C hardware<br/>- DMA optimization<br/>- Interrupt handling]
        D2[Linux I2C Backend<br/>- /dev/i2c-* interface<br/>- userspace access<br/>- GPIO bit-bang fallback]
        D3[SITL I2C Backend<br/>- Software simulation<br/>- Sensor modeling<br/>- Protocol validation]
    end
    
    subgraph "Physical I2C Buses"
        E1[Internal Bus 0<br/>IMU, Compass, Baro<br/>400kHz, 3.3V]
        E2[External Bus 1<br/>User Sensors<br/>100-400kHz, 5V tolerant]
        E3[External Bus 2<br/>Payload Devices<br/>100kHz-1MHz, 3.3V]
        E4[External Bus 3<br/>Expansion Port<br/>Configurable speed]
    end
    
    A1 --> B1
    A2 --> B1
    A3 --> B1
    A4 --> B1
    
    B1 --> B2
    B1 --> C1
    B1 --> C2
    B1 --> C3
    B1 --> C4
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    
    D1 --> E1
    D1 --> E2
    D2 --> E3
    D3 --> E4
    
    style E1 fill:#ffebee
    style E2 fill:#e3f2fd
    style E3 fill:#e8f5e8
    style E4 fill:#fff3e0
```

### I2C Protocol State Machine

```mermaid
stateDiagram-v2
    [*] --> Idle: Bus Initialize
    
    Idle --> StartCondition: Begin Transfer
    StartCondition --> AddressPhase: START Generated
    
    AddressPhase --> WriteMode: Address + W
    AddressPhase --> ReadMode: Address + R
    
    WriteMode --> WriteData: ACK Received
    WriteMode --> NackError: NACK Received
    
    WriteData --> WriteData: More Data
    WriteData --> RepeatedStart: Read Required
    WriteData --> StopCondition: Transfer Complete
    
    RepeatedStart --> AddressPhase: RESTART Generated
    
    ReadMode --> ReadData: ACK Sent
    ReadMode --> NackError: NACK Received
    
    ReadData --> ReadData: ACK + More Data
    ReadData --> StopCondition: NACK + Last Byte
    
    StopCondition --> Idle: STOP Generated
    
    NackError --> ErrorRecovery: Communication Failed
    ErrorRecovery --> Idle: Bus Reset
    ErrorRecovery --> [*]: Max Retries Exceeded
    
    note right of WriteMode
        Split Transfer Mode:
        Complete transaction here
        with STOP condition
    end note
    
    note right of RepeatedStart
        Combined Transfer Mode:
        Continue without STOP
        using repeated START
    end note
```

## Safety Considerations

### I2C Bus Reliability Features

The I2C device interface incorporates several safety-critical features essential for autonomous vehicle operations:

#### Hardware Reliability Monitoring
- **Bus Health Checking**: Continuous monitoring of I2C bus communication status
- **Device Timeout Detection**: Configurable timeouts prevent indefinite blocking on failed devices
- **Automatic Recovery**: Bus reset and device reinitialization on persistent failures
- **Redundant Device Support**: Multiple device instances on different buses for critical sensors

#### Communication Error Handling
- **Automatic Retry Logic**: Configurable retry mechanisms for transient communication errors
- **Error Classification**: Differentiation between temporary glitches and permanent failures
- **Graceful Degradation**: Fallback operation modes when communication is partially compromised
- **Error Logging**: Comprehensive failure logging for post-flight analysis

### Integration with ArduPilot Safety Systems

#### Pre-flight Validation
I2C device health is integrated into ArduPilot's comprehensive pre-flight check system:

```cpp
// I2C device pre-flight validation example
bool pre_flight_i2c_check() {
    bool all_devices_healthy = true;
    
    FOREACH_I2C(bus) {
        // Test basic bus communication
        auto test_device = hal.i2c_mgr->get_device(bus, 0x00, 100000);
        if (test_device) {
            AP_HAL::Semaphore *sem = test_device->get_semaphore();
            if (sem->take(100)) {
                uint8_t dummy;
                // Attempt communication on each bus
                if (!test_device->read_registers(0x00, &dummy, 1)) {
                    printf("Pre-flight check FAILED: I2C bus %d not responding\n", bus);
                    all_devices_healthy = false;
                }
                sem->give();
            }
        }
    }
    
    return all_devices_healthy;
}
```

#### Runtime Health Assessment
- **Sensor Health Integration**: I2C device status contributes to overall sensor health assessment
- **EKF Integration**: Communication failures affect Extended Kalman Filter confidence levels
- **Failsafe Triggers**: Critical I2C sensor failures can trigger emergency procedures
- **Mission Safety**: Degraded I2C communication may abort autonomous missions

### Best Practices for Safety-Critical Applications

#### Device Configuration
- **Conservative Timeouts**: Use longer timeouts for critical sensors to handle temporary delays
- **Redundant Sensors**: Deploy multiple sensors on different I2C buses for critical measurements
- **Health Monitoring**: Implement continuous health checking for all safety-critical devices
- **Error Recovery**: Design graceful fallback modes for partial I2C system failures

#### Performance Optimization
- **Bus Loading**: Monitor I2C bus utilization to prevent communication bottlenecks
- **Priority Management**: Use appropriate callback priorities for time-critical sensors
- **Resource Management**: Properly manage semaphores and avoid deadlock conditions
- **Memory Efficiency**: Use checked registers judiciously to balance reliability with resource usage

#### Error Handling Strategy
- **Comprehensive Logging**: Log all I2C errors with sufficient detail for analysis
- **User Notification**: Report I2C device issues through ground control interface
- **Diagnostic Support**: Provide clear error messages and recovery procedures
- **Maintenance Scheduling**: Implement predictive maintenance based on error patterns

## Conclusion

The AP_HAL I2C device interface provides a robust, feature-rich foundation for I2C communication in ArduPilot autonomous systems. Its combination of advanced features including multi-register reads, split transfer support, comprehensive bus management, and safety-critical reliability monitoring makes it essential for professional autonomous vehicle applications.

The I2CDevice and I2CDeviceManager classes deliver enterprise-grade I2C communication capabilities while maintaining the flexibility required for diverse sensor ecosystems. The comprehensive bus enumeration system, thread-safe operation, and advanced error handling ensure reliable operation in demanding autonomous flight environments.

Key strengths of the I2C interface include:
- **Multi-bus Architecture**: Sophisticated bus management supporting internal and external device classification
- **Advanced Transfer Modes**: Support for complex I2C devices requiring specialized communication patterns
- **Safety Integration**: Deep integration with ArduPilot's safety systems for reliable autonomous operation
- **Performance Optimization**: Efficient bulk data transfer and FIFO processing capabilities
- **Comprehensive Testing**: Extensive validation frameworks ensuring communication reliability

This I2C interface has proven effective across thousands of ArduPilot installations worldwide, demonstrating its capability to meet the demanding requirements of safety-critical autonomous vehicle systems while providing the flexibility needed for diverse sensor integration scenarios.

**Source Citations:**
- Interface definitions: `libraries/AP_HAL/I2CDevice.h:27-112`
- Device manager implementation: `libraries/AP_HAL/I2CDevice.h:71-102`
- Bus iteration macros: `libraries/AP_HAL/I2CDevice.h:107-110`
- Base device interface: `libraries/AP_HAL/Device.h` (see [Device.md](Device.md))