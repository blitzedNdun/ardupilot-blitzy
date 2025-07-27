# ArduPilot Hardware Abstraction Layer (HAL) Integration Guide

## Table of Contents

1. [Overview](#overview)
2. [HAL Architecture Understanding](#hal-architecture-understanding)
3. [Using HAL Interfaces](#using-hal-interfaces)
4. [Implementing New HAL Backends](#implementing-new-hal-backends)
5. [Extending HAL Functionality](#extending-hal-functionality)
6. [ArduPilot Ecosystem Integration](#ardupilot-ecosystem-integration)
7. [Initialization Patterns](#initialization-patterns)
8. [Best Practices and Common Pitfalls](#best-practices-and-common-pitfalls)
9. [Examples and Reference Implementation](#examples-and-reference-implementation)
10. [Debugging and Troubleshooting](#debugging-and-troubleshooting)

---

## Overview

The ArduPilot Hardware Abstraction Layer (HAL) provides a unified interface for interacting with diverse hardware platforms while maintaining consistent functionality across different embedded systems. This guide explains how to effectively use, extend, and integrate with the HAL system.

### Key Benefits of HAL Integration

- **Cross-Platform Compatibility**: Single codebase runs on ChibiOS, Linux, ESP32, and simulation environments
- **Real-Time Performance**: Deterministic behavior with control loop rates up to 8kHz
- **Modular Design**: Clean separation between hardware-specific and application code
- **Safety-Critical Support**: Designed for reliable autonomous vehicle operations

### Target Audience

- Developers implementing new hardware support
- Contributors extending existing HAL functionality
- System integrators adding custom peripherals
- Platform maintainers optimizing for specific hardware

---

## HAL Architecture Understanding

### Core Architecture Principles

The HAL follows a **layered abstraction model** with clear separation of concerns:

```mermaid
graph TB
    subgraph "Application Layer"
        A1[Vehicle Control Logic]
        A2[Sensor Drivers]
        A3[Navigation Systems]
    end
    
    subgraph "HAL Interface Layer"
        B1[UARTDriver Interface]
        B2[I2CDevice Interface]
        B3[SPIDevice Interface]
        B4[GPIO Interface]
        B5[Scheduler Interface]
    end
    
    subgraph "HAL Implementation Layer"
        C1[ChibiOS Backend]
        C2[Linux Backend]
        C3[ESP32 Backend]
        C4[SITL Backend]
    end
    
    subgraph "Hardware Layer"
        D1[STM32 MCU]
        D2[Linux Computer]
        D3[ESP32 SoC]
        D4[Simulation Host]
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    A1 --> B4
    A2 --> B5
    
    B1 --> C1
    B2 --> C2
    B3 --> C3
    B4 --> C4
    B5 --> C1
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
```

### HAL Singleton Pattern

The HAL uses a **singleton pattern** accessed through the global `hal` instance:

```cpp
extern const AP_HAL::HAL& hal;

// Example usage
hal.console->printf("HAL system initialized\n");
hal.scheduler->delay(100);
```

### Interface Abstractions

Each HAL interface provides **pure virtual methods** that must be implemented by platform-specific backends:

| Interface | Purpose | Key Methods |
|-----------|---------|-------------|
| `UARTDriver` | Serial communication | `begin()`, `write()`, `read()`, `available()` |
| `I2CDevice` | I2C bus operations | `transfer()`, `read_registers()`, `write_register()` |
| `SPIDevice` | SPI bus operations | `transfer()`, `set_speed()`, `get_semaphore()` |
| `GPIO` | Digital I/O control | `pinMode()`, `read()`, `write()`, `attach_interrupt()` |
| `Scheduler` | Task scheduling | `delay()`, `register_timer_process()` |

---

## Using HAL Interfaces

### Basic HAL Interface Usage

#### UART Communication Example

```cpp
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

void setup_uart_communication() {
    // Configure UART with 57600 baud, 8N1
    hal.serial(0)->begin(57600);
    
    // Send data
    hal.serial(0)->printf("Hello ArduPilot HAL!\n");
    
    // Read available data
    if (hal.serial(0)->available() > 0) {
        uint8_t data = hal.serial(0)->read();
        hal.console->printf("Received: %c\n", data);
    }
}
```

#### I2C Device Access

```cpp
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

void read_i2c_sensor() {
    // Get I2C device instance
    auto dev = hal.i2c_mgr->get_device(0, 0x68); // Bus 0, Address 0x68
    
    if (!dev) {
        hal.console->printf("Failed to get I2C device\n");
        return;
    }
    
    // Read sensor register
    uint8_t reg_addr = 0x3B;
    uint8_t buffer[6];
    
    if (dev->read_registers(reg_addr, buffer, sizeof(buffer))) {
        hal.console->printf("Sensor data: %02x %02x %02x %02x %02x %02x\n",
                           buffer[0], buffer[1], buffer[2], 
                           buffer[3], buffer[4], buffer[5]);
    }
}
```

#### GPIO Control

```cpp
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

void setup_gpio() {
    // Configure pin as output
    hal.gpio->pinMode(54, HAL_GPIO_OUTPUT);
    
    // Set pin high
    hal.gpio->write(54, 1);
    
    // Configure pin as input with interrupt
    hal.gpio->pinMode(53, HAL_GPIO_INPUT);
    hal.gpio->attach_interrupt(53, FUNCTOR_BIND_MEMBER(&interrupt_handler, void),
                              HAL_GPIO_INTERRUPT_RISING);
}

void interrupt_handler() {
    hal.console->printf("GPIO interrupt triggered\n");
}
```

### Thread Safety and Synchronization

The HAL provides **semaphore-based synchronization** for thread-safe operations:

```cpp
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

void thread_safe_spi_operation() {
    auto spi_dev = hal.spi->get_device("mpu6000");
    
    if (!spi_dev) {
        return;
    }
    
    // Use WITH_SEMAPHORE for automatic lock/unlock
    WITH_SEMAPHORE(spi_dev->get_semaphore()) {
        uint8_t whoami_reg = 0x75;
        uint8_t whoami_value = 0;
        
        // This operation is now thread-safe
        if (spi_dev->read_registers(whoami_reg, &whoami_value, 1)) {
            hal.console->printf("WHO_AM_I: 0x%02x\n", whoami_value);
        }
    }
}
```

### Periodic Operations and Callbacks

```cpp
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

class SensorReader {
private:
    AP_HAL::Device::PeriodicHandle _periodic_handle;
    
public:
    void start_periodic_reading() {
        auto i2c_dev = hal.i2c_mgr->get_device(0, 0x77);
        
        if (i2c_dev) {
            // Register periodic callback at 100Hz (10ms)
            _periodic_handle = i2c_dev->register_periodic_callback(
                10000,  // 10ms in microseconds
                FUNCTOR_BIND_MEMBER(&SensorReader::_timer_callback, void)
            );
        }
    }
    
private:
    void _timer_callback() {
        // This runs every 10ms in device-specific thread
        uint8_t data[3];
        // Read sensor data...
    }
};
```

---

## Implementing New HAL Backends

### Backend Architecture Overview

HAL backends implement platform-specific functionality while maintaining interface compatibility:

```mermaid
graph LR
    subgraph "HAL Backend Structure"
        A[HAL.h] --> B[Platform HAL Class]
        B --> C[UARTDriver Backend]
        B --> D[I2CDevice Backend]
        B --> E[SPIDevice Backend]
        B --> F[GPIO Backend]
        B --> G[Scheduler Backend]
    end
    
    subgraph "Platform Integration"
        H[Hardware Registers]
        I[RTOS/OS APIs]
        J[Driver Libraries]
    end
    
    C --> H
    D --> I
    E --> J
```

### Creating a New Platform Backend

#### Step 1: Define Platform HAL Class

```cpp
// libraries/AP_HAL/AP_HAL_MyPlatform/HAL_MyPlatform_Class.h
#pragma once

#include <AP_HAL/AP_HAL.h>
#include "UARTDriver.h"
#include "I2CDevice.h"
#include "SPIDevice.h"
#include "GPIO.h"
#include "Scheduler.h"

namespace MyPlatform {

class HAL_MyPlatform : public AP_HAL::HAL {
public:
    HAL_MyPlatform();
    void run(int argc, char* const argv[], AP_HAL::HAL::Callbacks* callbacks) const override;
};

} // namespace MyPlatform
```

#### Step 2: Implement Platform HAL Class

```cpp
// libraries/AP_HAL/AP_HAL_MyPlatform/HAL_MyPlatform_Class.cpp
#include "HAL_MyPlatform_Class.h"
#include <AP_HAL/AP_HAL.h>

using namespace MyPlatform;

// Static instances of platform drivers
static UARTDriver uart0Driver;
static UARTDriver uart1Driver;
static I2CDeviceManager i2c_mgr_instance;
static SPIDeviceManager spi_mgr_instance;
static GPIO gpioDriver;
static Scheduler schedulerInstance;

HAL_MyPlatform::HAL_MyPlatform() :
    AP_HAL::HAL(
        &uart0Driver,    // serial0
        &uart1Driver,    // serial1
        // ... other serial ports
        &i2c_mgr_instance,
        &spi_mgr_instance,
        nullptr,         // analogin (if not implemented)
        nullptr,         // storage
        &uart0Driver,    // console
        &gpioDriver,
        nullptr,         // rcin
        nullptr,         // rcout
        &schedulerInstance,
        nullptr,         // util
        nullptr,         // opticalflow
        nullptr,         // flash
        nullptr,         // dsp
        nullptr          // can
    )
{
}

void HAL_MyPlatform::run(int argc, char* const argv[], 
                        AP_HAL::HAL::Callbacks* callbacks) const {
    // Platform-specific initialization
    platform_init();
    
    // Call setup callback
    callbacks->setup();
    
    // Main loop
    for (;;) {
        callbacks->loop();
        
        // Platform-specific scheduling
        scheduler->delay_microseconds(100);
    }
}
```

#### Step 3: Implement Device Drivers

##### UART Driver Implementation

```cpp
// libraries/AP_HAL/AP_HAL_MyPlatform/UARTDriver.h
#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/UARTDriver.h>

namespace MyPlatform {

class UARTDriver : public AP_HAL::UARTDriver {
public:
    UARTDriver(uint8_t port_num);
    
    // Pure virtual method implementations
    void begin(uint32_t baud) override;
    void begin(uint32_t baud, uint16_t rxS, uint16_t txS) override;
    void end() override;
    void flush() override;
    bool is_initialized() override;
    void set_blocking_writes(bool blocking) override;
    bool tx_pending() override;
    
    uint32_t available() override;
    uint32_t txspace() override;
    int16_t read() override;
    void write(uint8_t c) override;
    size_t write(const uint8_t *buffer, size_t size) override;

private:
    uint8_t _port_num;
    bool _initialized;
    // Platform-specific members...
    
    void _platform_uart_init(uint32_t baud);
    void _platform_uart_write(const uint8_t *data, size_t len);
    size_t _platform_uart_read(uint8_t *buffer, size_t size);
};

} // namespace MyPlatform
```

```cpp
// libraries/AP_HAL/AP_HAL_MyPlatform/UARTDriver.cpp
#include "UARTDriver.h"
#include <AP_HAL/AP_HAL.h>

using namespace MyPlatform;

UARTDriver::UARTDriver(uint8_t port_num) :
    _port_num(port_num),
    _initialized(false)
{
}

void UARTDriver::begin(uint32_t baud) {
    begin(baud, 0, 0);
}

void UARTDriver::begin(uint32_t baud, uint16_t rxS, uint16_t txS) {
    if (_initialized) {
        return;
    }
    
    // Platform-specific UART initialization
    _platform_uart_init(baud);
    
    _initialized = true;
}

void UARTDriver::write(uint8_t c) {
    if (!_initialized) {
        return;
    }
    
    _platform_uart_write(&c, 1);
}

size_t UARTDriver::write(const uint8_t *buffer, size_t size) {
    if (!_initialized || !buffer) {
        return 0;
    }
    
    _platform_uart_write(buffer, size);
    return size;
}

int16_t UARTDriver::read() {
    if (!_initialized) {
        return -1;
    }
    
    uint8_t data;
    if (_platform_uart_read(&data, 1) > 0) {
        return data;
    }
    
    return -1;
}

// Platform-specific implementations
void UARTDriver::_platform_uart_init(uint32_t baud) {
    // Initialize platform UART hardware
    // Configure baud rate, data bits, stop bits, parity
    // Enable TX/RX
}

void UARTDriver::_platform_uart_write(const uint8_t *data, size_t len) {
    // Write data to platform UART
    // Handle blocking/non-blocking modes
    // Manage TX buffer if available
}

size_t UARTDriver::_platform_uart_read(uint8_t *buffer, size_t size) {
    // Read data from platform UART
    // Return actual bytes read
    // Handle RX buffer management
    return 0; // Placeholder
}
```

### Integration with Build System

#### Board Configuration

```python
# libraries/AP_HAL/AP_HAL_MyPlatform/boards/myboard.py
#!/usr/bin/env python

def get_board_config():
    return {
        'name': 'MyBoard',
        'mcu': 'MyPlatformMCU',
        'crystal_freq': 16000000,
        
        'uart_config': {
            'SERIAL0': {'tx_pin': 1, 'rx_pin': 2},
            'SERIAL1': {'tx_pin': 3, 'rx_pin': 4},
        },
        
        'i2c_config': {
            'I2C0': {'sda_pin': 20, 'scl_pin': 21},
        },
        
        'spi_config': {
            'SPI0': {'mosi_pin': 11, 'miso_pin': 12, 'sck_pin': 13},
        },
        
        'features': [
            'HAL_WITH_UAVCAN',
            'HAL_WITH_DSP',
        ]
    }
```

#### Build Configuration

```python
# wscript configuration for new platform
def configure_myplatform(cfg):
    cfg.env.TOOLCHAIN = 'myplatform-gcc'
    cfg.env.CFLAGS += ['-DCONFIG_HAL_BOARD=HAL_BOARD_MYPLATFORM']
    cfg.env.CXXFLAGS += ['-std=c++14']
    
    # Platform-specific compiler flags
    cfg.env.LINKFLAGS += ['-Tmyplatform.ld']
```

---

## Extending HAL Functionality

### Adding New Interface Types

#### Step 1: Define Interface

```cpp
// libraries/AP_HAL/MyNewInterface.h
#pragma once

#include <AP_HAL/AP_HAL_Namespace.h>
#include <stdint.h>

namespace AP_HAL {

class MyNewInterface {
public:
    virtual ~MyNewInterface() {}
    
    // Pure virtual methods that backends must implement
    virtual bool init() = 0;
    virtual bool configure(uint32_t param) = 0;
    virtual int32_t read_data() = 0;
    virtual bool write_data(int32_t value) = 0;
    
    // Virtual methods with default implementation
    virtual void reset() {
        // Default reset implementation
    }
    
    virtual bool self_test() {
        // Default self-test
        return true;
    }
};

} // namespace AP_HAL
```

#### Step 2: Add to HAL Class

```cpp
// libraries/AP_HAL/HAL.h (modifications)
#include "MyNewInterface.h"

class HAL {
public:
    // ... existing members ...
    AP_HAL::MyNewInterface* my_new_interface;
    
    // Constructor update
    HAL(/* ... existing params ..., */
        AP_HAL::MyNewInterface* _my_new_interface)
        : /* ... existing initialization ..., */
          my_new_interface(_my_new_interface)
    {
        // ... existing constructor code ...
    }
    
    // ... rest of class ...
};
```

#### Step 3: Implement in Backends

```cpp
// libraries/AP_HAL/AP_HAL_ChibiOS/MyNewInterface.cpp
#include "MyNewInterface.h"

using namespace ChibiOS;

bool MyNewInterface::init() {
    // ChibiOS-specific initialization
    return true;
}

bool MyNewInterface::configure(uint32_t param) {
    // ChibiOS-specific configuration
    return true;
}

int32_t MyNewInterface::read_data() {
    // ChibiOS-specific data reading
    return 0;
}

bool MyNewInterface::write_data(int32_t value) {
    // ChibiOS-specific data writing
    return true;
}
```

### Extending Existing Interfaces

#### Adding Optional Methods

```cpp
// libraries/AP_HAL/UARTDriver.h (extension)
class UARTDriver : public BetterStream {
public:
    // ... existing methods ...
    
    // New optional method with default implementation
    virtual bool supports_advanced_flow_control() {
        return false;  // Default: not supported
    }
    
    virtual bool set_advanced_flow_control(uint32_t mode) {
        return false;  // Default: not implemented
    }
    
    // New pure virtual for enhanced functionality
    virtual uint32_t get_buffer_sizes(uint16_t &tx_size, uint16_t &rx_size) = 0;
};
```

#### Backend Implementation

```cpp
// Platform-specific implementation
bool UARTDriver::supports_advanced_flow_control() {
    return true;  // This platform supports it
}

bool UARTDriver::set_advanced_flow_control(uint32_t mode) {
    // Platform-specific implementation
    return configure_flow_control_hardware(mode);
}

uint32_t UARTDriver::get_buffer_sizes(uint16_t &tx_size, uint16_t &rx_size) {
    tx_size = _tx_buffer_size;
    rx_size = _rx_buffer_size;
    return (_tx_buffer_size + _rx_buffer_size);
}
```

---

## ArduPilot Ecosystem Integration

### Vehicle Integration Pattern

```cpp
// Example: Integrating custom HAL functionality with vehicle code
#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/AP_Vehicle.h>

extern const AP_HAL::HAL& hal;

class MyVehicle : public AP_Vehicle {
public:
    void setup() override {
        // Initialize HAL-dependent systems
        hal.console->printf("Initializing vehicle systems...\n");
        
        // Setup custom HAL functionality
        setup_custom_interfaces();
        
        // Call parent setup
        AP_Vehicle::setup();
    }
    
    void loop() override {
        // HAL-based sensor reading
        read_sensors_via_hal();
        
        // Process vehicle logic
        AP_Vehicle::loop();
        
        // Custom HAL operations
        update_custom_interfaces();
    }
    
private:
    void setup_custom_interfaces() {
        // Configure custom I2C sensors
        auto sensor_dev = hal.i2c_mgr->get_device(1, 0x48);
        if (sensor_dev) {
            sensor_dev->register_periodic_callback(
                20000,  // 50Hz
                FUNCTOR_BIND_MEMBER(&MyVehicle::_sensor_timer, void)
            );
        }
        
        // Setup custom GPIO
        hal.gpio->pinMode(CUSTOM_STATUS_PIN, HAL_GPIO_OUTPUT);
    }
    
    void _sensor_timer() {
        // High-frequency sensor processing in device thread
    }
    
    void read_sensors_via_hal() {
        // Example: Read analog sensors
        if (hal.analogin) {
            float voltage = hal.analogin->channel(0)->voltage_average();
            process_voltage_reading(voltage);
        }
    }
};
```

### Parameter Integration

```cpp
// Integration with AP_Param system
#include <AP_Param/AP_Param.h>
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

class MyHALIntegratedClass {
public:
    // Parameters that control HAL behavior
    AP_Int16 _uart_baud_rate;
    AP_Int8  _i2c_bus_number;
    AP_Int8  _spi_device_id;
    
    static const struct AP_Param::GroupInfo var_info[];
    
    void init() {
        // Configure HAL based on parameters
        configure_uart_from_params();
        configure_i2c_from_params();
    }
    
private:
    void configure_uart_from_params() {
        hal.serial(1)->begin(_uart_baud_rate.get());
    }
    
    void configure_i2c_from_params() {
        _i2c_device = hal.i2c_mgr->get_device(_i2c_bus_number.get(), 0x68);
    }
    
    AP_HAL::OwnPtr<AP_HAL::I2CDevice> _i2c_device;
};

const struct AP_Param::GroupInfo MyHALIntegratedClass::var_info[] = {
    // @Param: UART_BAUD
    // @DisplayName: UART Baud Rate
    // @Description: Baud rate for custom UART communication
    // @Range: 9600 115200
    AP_GROUPINFO("UART_BAUD", 0, MyHALIntegratedClass, _uart_baud_rate, 57600),
    
    // @Param: I2C_BUS
    // @DisplayName: I2C Bus Number
    // @Description: I2C bus number for sensor communication
    // @Range: 0 3
    AP_GROUPINFO("I2C_BUS", 1, MyHALIntegratedClass, _i2c_bus_number, 0),
    
    AP_GROUPEND
};
```

### Logging Integration

```cpp
// Integration with AP_Logger system
#include <AP_Logger/AP_Logger.h>
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

// Define custom log structure
struct PACKED log_MyCustomData {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    int32_t  sensor_value;
    uint16_t hal_status;
    float    computed_result;
};

class MyHALLogger {
public:
    void log_custom_data() {
        if (!AP::logger().logging_enabled()) {
            return;
        }
        
        // Collect data from HAL
        uint16_t hal_status = collect_hal_status();
        int32_t sensor_value = read_sensor_via_hal();
        
        struct log_MyCustomData pkt = {
            LOG_PACKET_HEADER_INIT(LOG_MYCUSTOM_MSG),
            time_us        : AP_HAL::micros64(),
            sensor_value   : sensor_value,
            hal_status     : hal_status,
            computed_result: process_sensor_data(sensor_value)
        };
        
        AP::logger().WriteBlock(&pkt, sizeof(pkt));
    }
    
private:
    uint16_t collect_hal_status() {
        uint16_t status = 0;
        
        // Check HAL subsystem status
        if (hal.console && hal.console->available() > 0) {
            status |= 0x01;
        }
        
        if (hal.scheduler && hal.scheduler->is_system_initialized()) {
            status |= 0x02;
        }
        
        return status;
    }
    
    int32_t read_sensor_via_hal() {
        // Read sensor through HAL interface
        return 0; // Placeholder
    }
};
```

---

## Initialization Patterns

### HAL Lifecycle Management

The HAL follows a **structured initialization sequence** that ensures proper system startup:

```mermaid
sequenceDiagram
    participant Main as Main Thread
    participant HAL as HAL Instance
    participant Backend as Platform Backend
    participant Hardware as Hardware Layer
    
    Main->>HAL: Create HAL instance
    HAL->>Backend: Initialize all backends
    Backend->>Hardware: Configure hardware
    Hardware-->>Backend: Hardware ready
    Backend-->>HAL: Backend initialized
    HAL-->>Main: HAL ready
    
    Main->>HAL: hal.run(argc, argv, callbacks)
    HAL->>Backend: Platform-specific startup
    HAL->>Main: callbacks->setup()
    
    loop Main Loop
        HAL->>Main: callbacks->loop()
        Main->>HAL: Use HAL interfaces
        HAL->>Backend: Execute operations
        Backend->>Hardware: Hardware operations
    end
```

### Standard Initialization Pattern

```cpp
// Standard HAL initialization in main application
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

void setup() {
    // 1. Initialize console for early debug output
    hal.console->printf("System starting...\n");
    
    // 2. Initialize scheduler for timing services
    hal.scheduler->init();
    
    // 3. Initialize storage for parameter loading
    if (hal.storage) {
        hal.storage->init();
    }
    
    // 4. Load parameters early
    AP::param()->load_all();
    
    // 5. Initialize communication interfaces
    init_serial_ports();
    
    // 6. Initialize sensor interfaces
    init_sensor_buses();
    
    // 7. Initialize actuator interfaces
    init_actuator_interfaces();
    
    // 8. System-specific initialization
    init_vehicle_specific_hal();
    
    hal.console->printf("HAL initialization complete\n");
}

void init_serial_ports() {
    // Configure console (typically UART0)
    if (!hal.console->is_initialized()) {
        hal.console->begin(115200);
    }
    
    // Configure telemetry ports based on parameters
    hal.serial(1)->begin(57600);  // Telemetry 1
    hal.serial(2)->begin(57600);  // Telemetry 2
}

void init_sensor_buses() {
    // I2C bus initialization is automatic, but we can configure timing
    // SPI devices are initialized on-demand
    
    // Pre-configure critical devices
    auto imu_device = hal.spi->get_device("mpu6000");
    if (imu_device) {
        imu_device->set_speed(AP_HAL::Device::SPEED_HIGH);
    }
}

void init_actuator_interfaces() {
    // Initialize RC output for motor/servo control
    if (hal.rcout) {
        hal.rcout->init();
        hal.rcout->set_freq(0xFFFF, 50);  // 50Hz default
    }
    
    // Initialize RC input for manual control
    if (hal.rcin) {
        hal.rcin->init();
    }
}
```

### Error Handling During Initialization

```cpp
// Robust initialization with error handling
void robust_setup() {
    try {
        // Critical HAL initialization
        if (!init_critical_hal_components()) {
            hal.scheduler->panic("Critical HAL init failed");
            return;
        }
        
        // Non-critical components with graceful degradation
        init_optional_hal_components();
        
        hal.console->printf("System ready\n");
        
    } catch (const std::exception& e) {
        hal.console->printf("Setup exception: %s\n", e.what());
        hal.scheduler->panic("Setup failed");
    }
}

bool init_critical_hal_components() {
    // Scheduler is absolutely critical
    if (!hal.scheduler) {
        return false;
    }
    
    // Console for debug output
    if (!hal.console) {
        return false;
    }
    
    // Storage for parameters
    if (hal.storage && !hal.storage->healthy()) {
        hal.console->printf("Warning: Storage not healthy\n");
        // Continue anyway for some systems
    }
    
    return true;
}

void init_optional_hal_components() {
    // GPIO with error handling
    if (hal.gpio) {
        hal.gpio->init();
    } else {
        hal.console->printf("Warning: GPIO not available\n");
    }
    
    // Analog input
    if (hal.analogin) {
        hal.analogin->init();
    } else {
        hal.console->printf("Warning: Analog input not available\n");
    }
    
    // Optional DSP support
    if (hal.dsp) {
        hal.dsp->fft_init();
        hal.console->printf("DSP support enabled\n");
    }
}
```

### Platform-Specific Initialization

```cpp
// Example: ChibiOS-specific initialization
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS

void platform_specific_init() {
    // ChibiOS kernel initialization
    halInit();
    chSysInit();
    
    // Configure system clocks
    configure_system_clocks();
    
    // Initialize DMA controllers
    init_dma_controllers();
    
    // Setup memory protection
    setup_memory_protection();
    
    // Enable FPU if available
    enable_fpu();
    
    hal.console->printf("ChibiOS HAL initialized\n");
}

#elif CONFIG_HAL_BOARD == HAL_BOARD_LINUX

void platform_specific_init() {
    // Linux-specific initialization
    setup_signal_handlers();
    
    // Configure real-time scheduling if available
    setup_rt_scheduling();
    
    // Initialize hardware access (if running on embedded Linux)
    init_hardware_access();
    
    hal.console->printf("Linux HAL initialized\n");
}

#endif
```

---

## Best Practices and Common Pitfalls

### Thread Safety Best Practices

#### Always Use Semaphores for Shared Resources

```cpp
// ✅ CORRECT: Thread-safe device access
void safe_device_operation() {
    auto device = hal.spi->get_device("sensor");
    
    WITH_SEMAPHORE(device->get_semaphore()) {
        // All operations within this block are atomic
        device->write_register(0x01, 0xAB);
        uint8_t result = device->read_register(0x02);
        process_result(result);
    }
    // Semaphore automatically released here
}

// ❌ WRONG: Race condition possible
void unsafe_device_operation() {
    auto device = hal.spi->get_device("sensor");
    
    // Multiple threads could interfere with each other
    device->write_register(0x01, 0xAB);
    uint8_t result = device->read_register(0x02);
    process_result(result);
}
```

#### Periodic Callbacks vs Main Thread

```cpp
// ✅ CORRECT: Use periodic callbacks for high-frequency operations
class SensorManager {
public:
    void init() {
        auto device = hal.i2c_mgr->get_device(0, 0x68);
        
        // High-frequency sampling in device thread
        device->register_periodic_callback(
            1000,  // 1kHz sampling
            FUNCTOR_BIND_MEMBER(&SensorManager::_sample_callback, void)
        );
    }
    
    void update() {
        // Low-frequency processing in main thread
        WITH_SEMAPHORE(_data_mutex) {
            process_latest_data(_latest_sample);
        }
    }
    
private:
    void _sample_callback() {
        // Runs in device-specific thread
        SensorData sample = read_sensor_data();
        
        WITH_SEMAPHORE(_data_mutex) {
            _latest_sample = sample;
        }
    }
    
    AP_HAL::Semaphore* _data_mutex;
    SensorData _latest_sample;
};
```

### Memory Management Best Practices

#### Use OwnPtr for Device Management

```cpp
// ✅ CORRECT: Automatic memory management
class DeviceManager {
private:
    AP_HAL::OwnPtr<AP_HAL::I2CDevice> _i2c_device;
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> _spi_device;
    
public:
    bool init() {
        // OwnPtr handles lifetime automatically
        _i2c_device = hal.i2c_mgr->get_device(0, 0x77);
        _spi_device = hal.spi->get_device("mpu6000");
        
        return _i2c_device && _spi_device;
    }
    
    // Destructor automatically cleans up devices
    ~DeviceManager() = default;
};

// ❌ WRONG: Manual memory management prone to leaks
class UnsafeDeviceManager {
private:
    AP_HAL::I2CDevice* _i2c_device;
    
public:
    bool init() {
        _i2c_device = hal.i2c_mgr->get_device_ptr(0, 0x77);
        return _i2c_device != nullptr;
    }
    
    // Easy to forget cleanup
    ~UnsafeDeviceManager() {
        // Manual cleanup required and often forgotten
        delete _i2c_device;
    }
};
```

### Performance Optimization

#### Minimize Interrupt Context Work

```cpp
// ✅ CORRECT: Minimal interrupt handler
class GPIOHandler {
private:
    volatile bool _interrupt_flag;
    uint32_t _interrupt_count;
    
public:
    void init() {
        hal.gpio->attach_interrupt(
            INTERRUPT_PIN,
            FUNCTOR_BIND_MEMBER(&GPIOHandler::_interrupt_handler, void),
            HAL_GPIO_INTERRUPT_RISING
        );
    }
    
    void update() {
        // Process interrupt in main thread
        if (_interrupt_flag) {
            _interrupt_flag = false;
            process_interrupt_event(_interrupt_count);
        }
    }
    
private:
    void _interrupt_handler() {
        // Minimal work in interrupt context
        _interrupt_flag = true;
        _interrupt_count++;
        // No complex processing here!
    }
};
```

#### Efficient Sensor Reading Patterns

```cpp
// ✅ CORRECT: Batch register reads
void efficient_sensor_read() {
    auto device = hal.i2c_mgr->get_device(0, 0x68);
    
    // Read multiple registers in one transaction
    uint8_t data[6];
    if (device->read_registers(0x3B, data, sizeof(data))) {
        // Parse accelerometer data
        int16_t accel_x = (data[0] << 8) | data[1];
        int16_t accel_y = (data[2] << 8) | data[3];
        int16_t accel_z = (data[4] << 8) | data[5];
        
        process_acceleration(accel_x, accel_y, accel_z);
    }
}

// ❌ WRONG: Multiple separate transactions
void inefficient_sensor_read() {
    auto device = hal.i2c_mgr->get_device(0, 0x68);
    
    // Each read is a separate I2C transaction
    uint8_t accel_x_h, accel_x_l;
    uint8_t accel_y_h, accel_y_l;
    uint8_t accel_z_h, accel_z_l;
    
    device->read_registers(0x3B, &accel_x_h, 1);
    device->read_registers(0x3C, &accel_x_l, 1);
    // ... more transactions
    
    // Much slower and more bus overhead
}
```

### Common Pitfalls to Avoid

#### Pitfall 1: Forgetting Initialization Order

```cpp
// ❌ WRONG: Using HAL before initialization
void broken_setup() {
    // Trying to use HAL before it's ready
    hal.console->printf("Starting...\n");  // May fail
    
    // Never called HAL initialization
    // hal.console->begin(115200);
}

// ✅ CORRECT: Proper initialization order
void correct_setup() {
    // Initialize HAL interfaces first
    hal.console->begin(115200);
    
    // Now safe to use
    hal.console->printf("Starting...\n");
}
```

#### Pitfall 2: Blocking in Time-Critical Paths

```cpp
// ❌ WRONG: Blocking delays in main loop
void broken_loop() {
    read_sensors();
    
    // This blocks the entire system!
    hal.scheduler->delay(100);
    
    update_controls();
}

// ✅ CORRECT: Non-blocking timing
void correct_loop() {
    static uint32_t last_sensor_read = 0;
    uint32_t now = AP_HAL::millis();
    
    // Non-blocking periodic execution
    if (now - last_sensor_read > 100) {
        read_sensors();
        last_sensor_read = now;
    }
    
    // Always update controls
    update_controls();
}
```

#### Pitfall 3: Ignoring Platform Differences

```cpp
// ❌ WRONG: Assuming specific platform features
void platform_specific_code() {
    // Assumes Linux/high-memory platform
    uint8_t large_buffer[1024 * 1024];  // 1MB buffer
    
    // Assumes specific GPIO numbering
    hal.gpio->pinMode(54, HAL_GPIO_OUTPUT);  // May not exist
}

// ✅ CORRECT: Platform-agnostic approach
void portable_code() {
    // Check available memory
    uint32_t free_memory = hal.util->available_memory();
    size_t buffer_size = min(free_memory / 10, 1024);
    
    uint8_t* buffer = (uint8_t*)malloc(buffer_size);
    if (!buffer) {
        hal.console->printf("Memory allocation failed\n");
        return;
    }
    
    // Use parameter-defined GPIO pin
    int8_t status_pin = get_status_pin_parameter();
    if (status_pin >= 0) {
        hal.gpio->pinMode(status_pin, HAL_GPIO_OUTPUT);
    }
    
    free(buffer);
}
```

---

## Examples and Reference Implementation

### Complete Device Driver Example

Here's a complete example of implementing a custom I2C sensor driver using HAL interfaces:

```cpp
// MyCustomSensor.h
#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>
#include <AP_Param/AP_Param.h>

class MyCustomSensor {
public:
    MyCustomSensor();
    
    // Initialize sensor
    bool init();
    
    // Update sensor readings (call from main loop)
    void update();
    
    // Get latest readings
    bool get_temperature(float &temperature);
    bool get_humidity(float &humidity);
    
    // Parameter table
    static const struct AP_Param::GroupInfo var_info[];

private:
    // Parameters
    AP_Int8  _i2c_bus;
    AP_Int8  _i2c_address;
    AP_Int16 _update_rate_ms;
    
    // HAL device
    AP_HAL::OwnPtr<AP_HAL::I2CDevice> _dev;
    
    // Device state
    bool _initialized;
    uint32_t _last_update_ms;
    
    // Latest readings
    struct {
        float temperature;
        float humidity;
        uint32_t timestamp_ms;
        bool valid;
    } _data;
    
    // Device constants
    static constexpr uint8_t DEVICE_ID = 0x40;
    static constexpr uint8_t REG_TEMP = 0xE3;
    static constexpr uint8_t REG_HUMIDITY = 0xE5;
    static constexpr uint8_t REG_CONFIG = 0xE6;
    
    // Private methods
    bool _configure_device();
    bool _read_temperature();
    bool _read_humidity();
    void _timer_callback();
    
    // Thread synchronization
    HAL_Semaphore _data_sem;
};
```

```cpp
// MyCustomSensor.cpp
#include "MyCustomSensor.h"
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

// Parameter definitions
const struct AP_Param::GroupInfo MyCustomSensor::var_info[] = {
    // @Param: BUS
    // @DisplayName: I2C Bus Number
    // @Description: I2C bus number for sensor
    // @Range: 0 3
    // @User: Advanced
    AP_GROUPINFO("BUS", 0, MyCustomSensor, _i2c_bus, 0),
    
    // @Param: ADDR
    // @DisplayName: I2C Address
    // @Description: I2C address of sensor (7-bit)
    // @Range: 8 127
    // @User: Advanced
    AP_GROUPINFO("ADDR", 1, MyCustomSensor, _i2c_address, 0x40),
    
    // @Param: RATE
    // @DisplayName: Update Rate
    // @Description: Sensor update rate in milliseconds
    // @Range: 50 1000
    // @Units: ms
    // @User: Standard
    AP_GROUPINFO("RATE", 2, MyCustomSensor, _update_rate_ms, 100),
    
    AP_GROUPEND
};

MyCustomSensor::MyCustomSensor() :
    _initialized(false),
    _last_update_ms(0)
{
    memset(&_data, 0, sizeof(_data));
}

bool MyCustomSensor::init() {
    if (_initialized) {
        return true;
    }
    
    // Get I2C device
    _dev = hal.i2c_mgr->get_device(_i2c_bus, _i2c_address);
    if (!_dev) {
        hal.console->printf("MyCustomSensor: Failed to get I2C device\n");
        return false;
    }
    
    // Set I2C bus speed
    _dev->set_speed(AP_HAL::Device::SPEED_LOW);
    
    // Configure device
    if (!_configure_device()) {
        hal.console->printf("MyCustomSensor: Device configuration failed\n");
        return false;
    }
    
    // Register periodic callback for high-frequency reading
    _dev->register_periodic_callback(
        _update_rate_ms * 1000,  // Convert to microseconds
        FUNCTOR_BIND_MEMBER(&MyCustomSensor::_timer_callback, void)
    );
    
    _initialized = true;
    hal.console->printf("MyCustomSensor: Initialized on bus %d, address 0x%02x\n",
                       _i2c_bus.get(), _i2c_address.get());
    
    return true;
}

bool MyCustomSensor::_configure_device() {
    WITH_SEMAPHORE(_dev->get_semaphore()) {
        // Write configuration register
        uint8_t config_value = 0x00;  // Default configuration
        if (!_dev->write_register(REG_CONFIG, config_value)) {
            return false;
        }
        
        // Verify configuration
        uint8_t read_config;
        if (!_dev->read_registers(REG_CONFIG, &read_config, 1)) {
            return false;
        }
        
        return (read_config == config_value);
    }
}

void MyCustomSensor::_timer_callback() {
    // This runs in the device-specific thread
    bool temp_ok = _read_temperature();
    bool humid_ok = _read_humidity();
    
    WITH_SEMAPHORE(_data_sem) {
        _data.valid = temp_ok && humid_ok;
        _data.timestamp_ms = AP_HAL::millis();
    }
}

bool MyCustomSensor::_read_temperature() {
    // Device already has semaphore in timer callback context
    uint8_t temp_data[2];
    
    // Trigger temperature measurement
    if (!_dev->transfer(&REG_TEMP, 1, nullptr, 0)) {
        return false;
    }
    
    // Wait for measurement (device-specific timing)
    hal.scheduler->delay_microseconds(50000);  // 50ms
    
    // Read result
    if (!_dev->read(temp_data, sizeof(temp_data))) {
        return false;
    }
    
    // Convert raw data to temperature
    uint16_t raw_temp = (temp_data[0] << 8) | temp_data[1];
    float temperature = -46.85f + 175.72f * (raw_temp / 65536.0f);
    
    WITH_SEMAPHORE(_data_sem) {
        _data.temperature = temperature;
    }
    
    return true;
}

bool MyCustomSensor::_read_humidity() {
    // Similar implementation to temperature
    uint8_t humid_data[2];
    
    if (!_dev->transfer(&REG_HUMIDITY, 1, nullptr, 0)) {
        return false;
    }
    
    hal.scheduler->delay_microseconds(25000);  // 25ms
    
    if (!_dev->read(humid_data, sizeof(humid_data))) {
        return false;
    }
    
    uint16_t raw_humid = (humid_data[0] << 8) | humid_data[1];
    float humidity = -6.0f + 125.0f * (raw_humid / 65536.0f);
    
    WITH_SEMAPHORE(_data_sem) {
        _data.humidity = humidity;
    }
    
    return true;
}

void MyCustomSensor::update() {
    // Called from main thread - just update timing
    _last_update_ms = AP_HAL::millis();
}

bool MyCustomSensor::get_temperature(float &temperature) {
    WITH_SEMAPHORE(_data_sem) {
        if (!_data.valid) {
            return false;
        }
        
        // Check data age
        uint32_t now = AP_HAL::millis();
        if (now - _data.timestamp_ms > _update_rate_ms * 2) {
            return false;  // Data too old
        }
        
        temperature = _data.temperature;
        return true;
    }
}

bool MyCustomSensor::get_humidity(float &humidity) {
    WITH_SEMAPHORE(_data_sem) {
        if (!_data.valid) {
            return false;
        }
        
        uint32_t now = AP_HAL::millis();
        if (now - _data.timestamp_ms > _update_rate_ms * 2) {
            return false;
        }
        
        humidity = _data.humidity;
        return true;
    }
}
```

### Usage Example

```cpp
// Using the custom sensor in a vehicle
#include "MyCustomSensor.h"

// Global instance
static MyCustomSensor custom_sensor;

void setup() {
    // Initialize HAL
    hal.console->begin(115200);
    hal.scheduler->init();
    
    // Initialize custom sensor
    if (!custom_sensor.init()) {
        hal.console->printf("Failed to initialize custom sensor\n");
    }
}

void loop() {
    // Update sensor (minimal work in main thread)
    custom_sensor.update();
    
    // Read data
    float temperature, humidity;
    if (custom_sensor.get_temperature(temperature) &&
        custom_sensor.get_humidity(humidity)) {
        
        hal.console->printf("Temp: %.2f°C, Humidity: %.2f%%\n",
                           temperature, humidity);
    }
    
    // Other vehicle operations...
    hal.scheduler->delay(1000);
}
```

---

## Debugging and Troubleshooting

### Common HAL Issues and Solutions

#### Device Not Found Issues

```cpp
// Debugging device detection
void debug_device_detection() {
    hal.console->printf("=== Device Detection Debug ===\n");
    
    // Check I2C devices
    for (uint8_t bus = 0; bus < 4; bus++) {
        hal.console->printf("I2C Bus %d:\n", bus);
        
        for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
            auto dev = hal.i2c_mgr->get_device(bus, addr);
            if (dev) {
                WITH_SEMAPHORE(dev->get_semaphore()) {
                    uint8_t dummy;
                    if (dev->read(&dummy, 1)) {
                        hal.console->printf("  Device found at 0x%02x\n", addr);
                    }
                }
            }
        }
    }
    
    // Check SPI devices
    hal.console->printf("SPI Devices:\n");
    auto spi_mgr = hal.spi;
    if (spi_mgr) {
        for (uint8_t i = 0; i < spi_mgr->get_count(); i++) {
            hal.console->printf("  %s\n", spi_mgr->get_device_name(i));
        }
    }
}
```

#### Timing and Performance Issues

```cpp
// Performance monitoring utilities
class HALPerformanceMonitor {
public:
    void monitor_main_loop() {
        static uint32_t last_print = 0;
        static uint32_t loop_count = 0;
        static uint32_t max_loop_time = 0;
        
        uint32_t start_time = AP_HAL::micros();
        
        // Your main loop code here
        execute_main_loop();
        
        uint32_t loop_time = AP_HAL::micros() - start_time;
        loop_count++;
        
        if (loop_time > max_loop_time) {
            max_loop_time = loop_time;
        }
        
        // Print stats every second
        uint32_t now = AP_HAL::millis();
        if (now - last_print > 1000) {
            float avg_hz = loop_count * 1000.0f / (now - last_print);
            
            hal.console->printf("Loop: %.1fHz, Max: %uus\n",
                               avg_hz, max_loop_time);
            
            last_print = now;
            loop_count = 0;
            max_loop_time = 0;
        }
    }
    
    void monitor_device_timing() {
        auto device = hal.i2c_mgr->get_device(0, 0x68);
        if (!device) return;
        
        uint32_t start = AP_HAL::micros();
        
        WITH_SEMAPHORE(device->get_semaphore()) {
            uint8_t data[6];
            device->read_registers(0x3B, data, sizeof(data));
        }
        
        uint32_t elapsed = AP_HAL::micros() - start;
        hal.console->printf("I2C read took %u microseconds\n", elapsed);
    }
    
private:
    void execute_main_loop() {
        // Placeholder for actual main loop code
    }
};
```

#### Memory and Resource Debugging

```cpp
// Memory usage monitoring
void debug_memory_usage() {
    if (hal.util) {
        uint32_t free_memory = hal.util->available_memory();
        hal.console->printf("Free memory: %u bytes\n", free_memory);
        
        // Get detailed memory info if available
        hal.util->mem_info(hal.console);
    }
    
    // Monitor stack usage
    hal.util->thread_info(hal.console);
}

// Resource leak detection
class ResourceLeakDetector {
private:
    struct DeviceInfo {
        const char* name;
        uint32_t creation_time;
        void* device_ptr;
    };
    
    static constexpr size_t MAX_DEVICES = 32;
    DeviceInfo _devices[MAX_DEVICES];
    size_t _device_count;
    
public:
    ResourceLeakDetector() : _device_count(0) {}
    
    void register_device(const char* name, void* ptr) {
        if (_device_count < MAX_DEVICES) {
            _devices[_device_count] = {
                .name = name,
                .creation_time = AP_HAL::millis(),
                .device_ptr = ptr
            };
            _device_count++;
        }
    }
    
    void unregister_device(void* ptr) {
        for (size_t i = 0; i < _device_count; i++) {
            if (_devices[i].device_ptr == ptr) {
                // Move last element to this position
                if (i < _device_count - 1) {
                    _devices[i] = _devices[_device_count - 1];
                }
                _device_count--;
                break;
            }
        }
    }
    
    void report_leaks() {
        uint32_t now = AP_HAL::millis();
        
        hal.console->printf("=== Resource Leak Report ===\n");
        for (size_t i = 0; i < _device_count; i++) {
            uint32_t age = now - _devices[i].creation_time;
            hal.console->printf("Device %s: alive for %u ms\n",
                               _devices[i].name, age);
        }
        hal.console->printf("Total tracked devices: %u\n", _device_count);
    }
};
```

### HAL-Specific Debugging Tools

#### SITL Debugging Features

```cpp
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
// SITL-specific debugging utilities
void debug_sitl_features() {
    hal.console->printf("=== SITL Debug Info ===\n");
    
    if (hal.simstate) {
        // Access simulation state
        hal.console->printf("Simulation time: %llu us\n",
                           AP_HAL::micros64());
        
        // Print simulated sensor values
        hal.console->printf("Simulated GPS: lat=%.7f, lon=%.7f\n",
                           hal.simstate->get_latitude(),
                           hal.simstate->get_longitude());
    }
    
    // SITL allows unlimited console output
    hal.console->printf("SITL debugging active\n");
}
#endif
```

#### Hardware-Specific Debugging  

```cpp
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
// ChibiOS-specific debugging
void debug_chibios_system() {
    hal.console->printf("=== ChibiOS System Info ===\n");
    
    // Thread information
    hal.util->thread_info(hal.console);
    
    // Memory pools
    hal.util->mem_info(hal.console);
    
    // DMA usage
    hal.util->dma_info(hal.console);
    
    // Timer information
    hal.util->timer_info(hal.console);
}
#endif
```

### Best Practices for HAL Debugging

1. **Use Structured Logging**: Create consistent log formats for easier analysis
2. **Monitor Resource Usage**: Regularly check memory, CPU, and device usage
3. **Implement Health Checks**: Add periodic system health monitoring
4. **Use Assertions**: Add debug assertions to catch issues early
5. **Profile Critical Paths**: Monitor timing of critical operations

```cpp
// Example comprehensive health check
void system_health_check() {
    static uint32_t last_check = 0;
    uint32_t now = AP_HAL::millis();
    
    // Run health check every 10 seconds
    if (now - last_check < 10000) {
        return;
    }
    last_check = now;
    
    hal.console->printf("=== System Health Check ===\n");
    
    // Check memory
    uint32_t free_mem = hal.util->available_memory();
    if (free_mem < 1024) {  // Less than 1KB free
        hal.console->printf("WARNING: Low memory: %u bytes\n", free_mem);
    }
    
    // Check main loop timing
    uint32_t loop_rate = hal.scheduler->get_loop_rate_hz();
    if (loop_rate < 50) {  // Less than 50Hz
        hal.console->printf("WARNING: Low loop rate: %u Hz\n", loop_rate);
    }
    
    // Check device health
    if (!check_device_health()) {
        hal.console->printf("WARNING: Device health issues detected\n");
    }
    
    hal.console->printf("Health check complete\n");
}

bool check_device_health() {
    // Check critical devices
    auto imu_device = hal.spi->get_device("mpu6000");
    if (imu_device) {
        WITH_SEMAPHORE(imu_device->get_semaphore()) {
            uint8_t whoami;
            if (!imu_device->read_registers(0x75, &whoami, 1)) {
                return false;  // IMU communication failed
            }
        }
    }
    
    return true;
}
```

---

This comprehensive integration guide provides developers with the knowledge and tools needed to effectively work with the ArduPilot HAL system. The examples and patterns shown here represent battle-tested approaches used in the ArduPilot codebase and can be adapted for specific hardware platforms and use cases.

For additional resources, refer to:
- [HAL API Reference](api/overview.md)
- [Platform-Specific Implementation Guides](../board/)
- [ArduPilot Development Documentation](https://ardupilot.org/dev/)