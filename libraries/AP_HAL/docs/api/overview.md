# AP_HAL Hardware Abstraction Layer - API Overview

## Overview

The ArduPilot Hardware Abstraction Layer (AP_HAL) provides a unified interface for hardware interaction across diverse embedded platforms, enabling a single codebase to operate on multiple flight controllers, companion computers, and simulation environments. This abstraction layer forms the foundation of ArduPilot's cross-platform compatibility, supporting real-time autonomous vehicle control from resource-constrained embedded systems to high-performance Linux computers.

**Source: `libraries/AP_HAL/HAL.h`, `libraries/AP_HAL/AP_HAL_Namespace.h`**

The HAL architecture implements a **pure virtual interface pattern** where hardware-specific implementations provide concrete backends while maintaining consistent APIs across all platforms. This design enables ArduPilot's deployment across ChibiOS/STM32 flight controllers, Linux systems, ESP32 microcontrollers, and Software-In-The-Loop (SITL) simulation environments without modification to core vehicle control logic.

### Key Design Principles

1. **Hardware Independence**: Core vehicle algorithms remain unchanged across different flight controller hardware
2. **Real-Time Determinism**: Microsecond-level timing precision for control loops up to 8kHz execution rates
3. **Resource Efficiency**: Minimal abstraction overhead optimized for memory-constrained embedded systems
4. **Safety Isolation**: Hardware failures contained within specific backend implementations
5. **Platform Scalability**: Support from 256KB RAM microcontrollers to multi-gigabyte Linux computers

## Architecture

### Core HAL Structure

The HAL architecture centers around the `AP_HAL::HAL` class which aggregates all hardware abstraction interfaces into a single global instance accessible throughout the ArduPilot codebase.

```mermaid
classDiagram
    class HAL {
        +UARTDriver*[10] serial_array
        +I2CDeviceManager* i2c_mgr
        +SPIDeviceManager* spi
        +AnalogIn* analogin
        +Storage* storage
        +GPIO* gpio
        +RCInput* rcin
        +RCOutput* rcout
        +Scheduler* scheduler
        +Util* util
        +OpticalFlow* opticalflow
        +Flash* flash
        +DSP* dsp
        +CANIface*[4] can
        +run(argc, argv, callbacks)
        +serial(sernum) UARTDriver*
    }

    class UARTDriver {
        <<abstract>>
        +begin(baud_rate)
        +end()
        +available() int16_t
        +read() int16_t
        +write(buffer, size) size_t
        +printf(format, args)
        +set_flow_control(mode)
        +lock_port(key, timeout_ms) bool
        +unlock_port(key)
        #_begin(baud)
        #_write(buffer, size) size_t
        #_read() int16_t
    }

    class I2CDeviceManager {
        <<abstract>>
        +get_device(bus, address) I2CDevice*
        +get_device(bus, address[]) I2CDevice*
        +register_periodic_callback(freq, cb) AP_HAL::Device::PeriodicHandle*
    }

    class SPIDeviceManager {
        <<abstract>>
        +get_device(name) SPIDevice*
        +get_count() uint8_t
        +get_device_name(idx) const char*
    }

    class GPIO {
        <<abstract>>
        +pinMode(pin, output)
        +read(pin) int8_t
        +write(pin, value)
        +toggle(pin)
        +attach_interrupt(pin, proc, mode) bool
        +usb_connected() bool
    }

    class Scheduler {
        <<abstract>>
        +delay(ms)
        +delay_microseconds(us)  
        +millis() uint32_t
        +micros() uint32_t
        +millis64() uint64_t
        +micros64() uint64_t
        +register_timer_process(proc) void
        +suspend_timer_procs()
        +resume_timer_procs()
        +create_uavcan_thread()
        +thread_create(func, name, stack_size, priority, core) bool
    }

    class RCInput {
        <<abstract>>
        +init()
        +new_input() bool
        +num_channels() uint8_t
        +read(ch) uint16_t
        +read(channels[], num_channels)
        +set_overrides(overrides[], num_channels)
        +clear_overrides()
    }

    class RCOutput {
        <<abstract>>
        +init()
        +set_freq(chmask, freq)
        +get_freq(ch) uint16_t
        +enable_ch(ch)
        +disable_ch(ch)
        +write(ch, period_us)
        +read(ch) uint16_t
        +read(ch_array[], num_channels)
        +write(ch_array[], num_channels)
        +set_esc_protocol(protocol)
    }

    HAL *-- UARTDriver : contains 10
    HAL *-- I2CDeviceManager : aggregates
    HAL *-- SPIDeviceManager : aggregates  
    HAL *-- GPIO : aggregates
    HAL *-- Scheduler : aggregates
    HAL *-- RCInput : aggregates
    HAL *-- RCOutput : aggregates
```

### Component Relationships

The HAL components interact through well-defined interfaces that maintain hardware independence while enabling efficient communication between subsystems.

```mermaid
graph TB
    subgraph "Application Layer"
        A[Vehicle Control Logic<br/>ArduCopter, ArduPlane, etc.]
        B[Sensor Libraries<br/>AP_InertialSensor, AP_GPS]
        C[Control Libraries<br/>AC_AttitudeControl, AC_PosControl]
    end
    
    subgraph "AP_HAL Interface Layer"
        D[HAL Global Instance<br/>hal.scheduler, hal.gpio, etc.]
        E[Abstract Device Interfaces<br/>UARTDriver, I2CDevice, SPIDevice]
        F[Manager Classes<br/>I2CDeviceManager, SPIDeviceManager]
    end
    
    subgraph "Platform-Specific Backends"
        G[ChibiOS HAL<br/>STM32F4/F7/H7 Flight Controllers]
        H[Linux HAL<br/>Raspberry Pi, BeagleBone, x86]
        I[SITL HAL<br/>Software Simulation]
        J[ESP32 HAL<br/>ESP32-S3 Microcontrollers]
    end
    
    subgraph "Hardware Layer"
        K[Physical Devices<br/>IMU, GPS, Motors, Servos]
        L[Communication Buses<br/>I2C, SPI, UART, CAN]
        M[GPIO Pins<br/>Digital I/O, PWM, Analog]
    end
    
    A --> D
    B --> D
    C --> D
    
    D --> E
    E --> F
    F --> D
    
    D --> G
    D --> H
    D --> I
    D --> J
    
    G --> K
    H --> K
    I --> L
    J --> K
    
    K --> L
    L --> M
    
    style D fill:#e1f5fe
    style E fill:#f3e5f5
    style F fill:#e8f5e8
    style G fill:#fff3e0
    style H fill:#fff3e0
    style I fill:#fff3e0
    style J fill:#fff3e0
```

## Key Components

### UART Communications (UARTDriver)

The UARTDriver abstraction provides serial communication capabilities supporting telemetry, GPS, companion computers, and debug console interfaces.

**Source: `libraries/AP_HAL/UARTDriver.h`**

**Key Features:**
- **Multi-Port Support**: Up to 10 configurable serial ports (SERIAL0-SERIAL9)
- **Thread-Safe Locking**: Port locking mechanism for exclusive access control
- **Flow Control**: Hardware RTS/CTS and software XON/XOFF flow control
- **Buffered I/O**: Configurable transmit and receive buffer sizes
- **Real-Time Constraints**: Packet timing support for time-sensitive protocols

**Usage Pattern:**
```cpp
// Initialize GPS on SERIAL3 at 38400 baud
hal.serial(3)->begin(38400, 128, 128);  // 128-byte buffers

// Configure hardware flow control
hal.serial(3)->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_ENABLE);

// Thread-safe port access
if (hal.serial(3)->lock_port(key, 100)) {
    hal.serial(3)->printf("$PUBX,40,GLL,0,0,0,0*5C\r\n");
    hal.serial(3)->unlock_port(key);
}
```

### I2C Device Management (I2CDeviceManager)

The I2C abstraction manages sensor communication across multiple I2C buses with automatic device enumeration and periodic callback scheduling.

**Key Features:**
- **Multi-Bus Support**: Independent I2C buses with configurable clock rates
- **Device Abstraction**: Unified device interface hiding bus-specific details
- **Periodic Callbacks**: Scheduler integration for sensor polling at precise intervals
- **Error Recovery**: Automatic bus recovery and device re-enumeration

**Integration Example:**
```cpp
// Get magnetometer device on bus 1, address 0x1E
auto mag_dev = hal.i2c_mgr->get_device(1, 0x1E);

// Register periodic callback at 75Hz for sensor polling
mag_dev->register_periodic_callback(75, FUNCTOR_BIND_MEMBER(&Compass::_update, void));

// Perform I2C transaction with automatic error handling
mag_dev->read_registers(HMC5883L_DATA_REGISTER, data, 6);
```

### Real-Time Scheduler (Scheduler)

The Scheduler provides deterministic timing services essential for real-time control loop execution and system timing management.

**Source: `libraries/AP_HAL/Scheduler.h`**

**Key Features:**
- **Microsecond Precision**: Hardware timer-based timing with microsecond accuracy
- **Priority Management**: Configurable task priorities for real-time guarantees  
- **Timer Processes**: High-frequency callback registration for control loops
- **Thread Creation**: Multi-threading support with platform-appropriate scheduling
- **Performance Monitoring**: CPU load tracking and execution time analysis

**Real-Time Usage:**
```cpp
// Register 400Hz attitude control callback
hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&Copter::fast_loop, void));

// Create high-priority sensor thread
hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_InertialSensor::_update_thread, void),
                             "sensors", 8192, AP_HAL::Scheduler::PRIORITY_MAIN, 0);

// Precise microsecond delays for sensor timing
hal.scheduler->delay_microseconds(10);  // Wait 10µs for sensor settling
```

### GPIO Digital I/O (GPIO)

The GPIO abstraction provides digital pin control for peripheral device management, status indication, and hardware interface control.

**Key Features:**
- **Pin Configuration**: Dynamic pin mode setting (input/output/analog)
- **Interrupt Support**: External interrupt registration with edge detection
- **USB Detection**: USB connection status for development environments
- **Safety Interlocks**: Hardware safety switch integration

### RC Input/Output (RCInput/RCOutput)

Radio control abstractions handle pilot input capture and servo/motor output generation for vehicle control.

**RCInput Features:**
- **Multi-Protocol Support**: PPM, SBUS, CRSF, DSM protocols
- **Channel Mapping**: Flexible channel assignment and scaling
- **Failsafe Detection**: Signal loss detection with timeout handling
- **Override Capability**: Software override for autonomous control

**RCOutput Features:**
- **PWM Generation**: Configurable PWM frequencies (50Hz-8kHz)
- **ESC Protocol Support**: PWM, DShot150/300/600/1200, BDShot
- **Motor Mixing**: Multi-rotor motor mixing with thrust vectoring
- **Servo Control**: Precise servo positioning with microsecond resolution

## Platform Support

### Supported Hardware Platforms

**Source: `libraries/AP_HAL/AP_HAL_Boards.h`**

ArduPilot HAL supports diverse hardware platforms categorized by CPU capability and memory resources:

| Platform | CPU Class | Memory Class | Key Features | Use Cases |
|----------|-----------|--------------|--------------|-----------|
| **ChibiOS/STM32** | 150MHz ARM | 192KB-1MB | Real-time OS, DMA, Hardware timers | Flight controllers, autopilots |
| **Linux** | 1GHz+ ARM/x86 | 512MB+ | POSIX I/O, networking, filesystems | Companion computers, development |
| **ESP32** | 240MHz dual-core | 512KB-8MB | WiFi, Bluetooth, FreeRTOS | IoT applications, telemetry |
| **SITL** | Host CPU | Host memory | Physics simulation, debugging | Software development, testing |

### Memory and CPU Classifications

**CPU Classes (Source: `libraries/AP_HAL/AP_HAL_Boards.h:104-107`):**
```cpp
#define HAL_CPU_CLASS_150  3    // STM32F4 150MHz, hardware FPU
#define HAL_CPU_CLASS_1000 4    // GHz-class, SITL/Linux systems
```

**Memory Classes (Source: `libraries/AP_HAL/AP_HAL_Boards.h:114-119`):**
```cpp
#define HAL_MEM_CLASS_64   2    // Basic flight controllers  
#define HAL_MEM_CLASS_192  3    // Standard autopilots
#define HAL_MEM_CLASS_500  5    // High-capability systems
#define HAL_MEM_CLASS_1000 6    // Linux/companion computers
```

### Cross-Platform Compatibility Matrix

| HAL Feature | ChibiOS | Linux | ESP32 | SITL | Notes |
|-------------|---------|-------|-------|------|-------|
| **High-Rate Timers** | ✓ | ✓ | ✓ | ✓ | Hardware timers vs software simulation |
| **DMA I/O** | ✓ | ✓ | ✓ | ✗ | Direct memory access for performance |
| **Real-Time Scheduling** | ✓ | Limited | ✓ | ✗ | RT kernel required for determinism |
| **CAN Bus** | ✓ | ✓ | ✓ | ✗ | Hardware CAN controllers |
| **Filesystem** | Limited | ✓ | ✓ | ✓ | FATFS vs full POSIX |
| **Networking** | ✗ | ✓ | ✓ | ✓ | TCP/UDP socket support |
| **USB Device** | ✓ | ✓ | ✓ | ✗ | USB CDC virtual serial ports |

## Integration Guide

### Adding a New HAL Backend

Implementing a new hardware platform requires creating backend implementations for all HAL interfaces while maintaining API compatibility with existing ArduPilot code.

#### Step 1: Platform Configuration

Create board definition files following the established naming convention:

```cpp
// libraries/AP_HAL/board/newplatform.h
#pragma once

#define HAL_BOARD_NEWPLATFORM 20
#define CONFIG_HAL_BOARD HAL_BOARD_NEWPLATFORM
#define HAL_CPU_CLASS HAL_CPU_CLASS_150
#define HAL_MEM_CLASS HAL_MEM_CLASS_192

// Platform-specific feature definitions
#define HAL_OS_POSIX_IO 1
#define HAL_OS_SOCKETS 1
#define HAL_NUM_CAN_IFACES 2
#define HAL_STORAGE_SIZE 16384
```

Update the main boards header to include the new platform:

```cpp
// libraries/AP_HAL/AP_HAL_Boards.h
#define HAL_BOARD_NEWPLATFORM 20

#elif CONFIG_HAL_BOARD == HAL_BOARD_NEWPLATFORM
    #include <AP_HAL/board/newplatform.h>
```

#### Step 2: HAL Backend Implementation

Create the platform-specific HAL implementation directory:

```
libraries/AP_HAL_NewPlatform/
├── HAL_NewPlatform_Class.h        # Main HAL class definition
├── HAL_NewPlatform_Class.cpp      # HAL initialization and management
├── UARTDriver.h                   # UART interface implementation
├── UARTDriver.cpp
├── I2CDevice.h                    # I2C device abstraction
├── I2CDevice.cpp
├── SPIDevice.h                    # SPI device abstraction  
├── SPIDevice.cpp
├── Scheduler.h                    # Real-time scheduler
├── Scheduler.cpp
├── GPIO.h                         # Digital I/O control
├── GPIO.cpp
├── RCInput.h                      # RC receiver interface
├── RCInput.cpp
├── RCOutput.h                     # Motor/servo output
├── RCOutput.cpp
├── AnalogIn.h                     # ADC interface
├── AnalogIn.cpp
├── Storage.h                      # Non-volatile storage
├── Storage.cpp
└── system.cpp                     # System initialization
```

#### Step 3: Core HAL Class Implementation

Implement the main HAL class following the established pattern:

```cpp
// HAL_NewPlatform_Class.h
#pragma once

#include <AP_HAL/AP_HAL.h>
#include "AP_HAL_NewPlatform_Namespace.h"

class HAL_NewPlatform : public AP_HAL::HAL {
public:
    HAL_NewPlatform();
    void run(int argc, char* const argv[], AP_HAL::HAL::Callbacks* callbacks) const override;
    
private:
    static void _run_main_loop(AP_HAL::HAL::Callbacks* callbacks);
    static bool _check_startup();
};

// Global HAL instance declaration
extern const HAL_NewPlatform AP_HAL_NewPlatform;
```

#### Step 4: Device Interface Implementation

Each HAL interface must provide concrete implementations of all pure virtual methods:

```cpp
// UARTDriver.h example
class NewPlatform_UARTDriver : public AP_HAL::UARTDriver {
public:
    NewPlatform_UARTDriver(uint8_t port_number);
    
    // Pure virtual method implementations
    void _begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace) override;
    void _end() override;
    void _flush() override;
    bool _is_initialized() override;
    void _set_flow_control(enum flow_control flow_control_setting) override;
    
    // Buffer management
    uint32_t _available() override;
    bool _discard_input() override;
    int16_t _read() override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    
private:
    uint8_t _port_number;
    uint32_t _baudrate;
    // Platform-specific hardware handles
    void* _uart_handle;
    
    // Internal methods for hardware interaction
    void _configure_uart();
    void _enable_interrupts();
};
```

#### Step 5: Build System Integration

Integrate the new platform into the waf build system:

```python
# libraries/AP_HAL_NewPlatform/wscript
def build(bld):
    bld.ap_stlib(
        name='AP_HAL_NewPlatform',
        ap_vehicle_dirs='newplatform',
        ap_libraries=['AP_HAL'],
        source=[
            'HAL_NewPlatform_Class.cpp',
            'UARTDriver.cpp',
            'I2CDevice.cpp',
            'SPIDevice.cpp',
            'Scheduler.cpp',
            'GPIO.cpp',
            'RCInput.cpp',
            'RCOutput.cpp',
            'AnalogIn.cpp',
            'Storage.cpp',
            'system.cpp',
        ],
        use='AP_HAL',
    )
```

### Initialization Sequence and Lifecycle Management

HAL components follow a strict initialization sequence ensuring proper hardware configuration and dependency management.

```mermaid
sequenceDiagram
    participant Main as main()
    participant HAL as HAL Instance
    participant Sched as Scheduler
    participant Drivers as Device Drivers
    participant App as Application
    participant Loop as Main Loop
    
    Main->>HAL: HAL constructor
    HAL->>Sched: Initialize scheduler
    HAL->>Drivers: Initialize all device drivers
    Note over HAL,Drivers: GPIO, UART, I2C, SPI, RCInput, RCOutput
    
    Main->>HAL: hal.run(argc, argv, callbacks)
    HAL->>Sched: Start system scheduler
    HAL->>App: callbacks->setup()
    
    Note over App: Vehicle-specific initialization:<br/>- Parameter loading<br/>- Sensor initialization<br/>- Control system setup
    
    App-->>HAL: Setup complete
    HAL->>Loop: Enter main loop
    
    loop Main Loop Execution
        Loop->>Sched: scheduler->delay_microseconds(period)
        Loop->>App: callbacks->loop()
        Note over App: Vehicle control logic:<br/>- Sensor reading<br/>- Control computation<br/>- Output generation
        App-->>Loop: Loop iteration complete
    end
```

#### Initialization Phase Details

**Phase 1: HAL Construction (Source: `libraries/AP_HAL/HAL.h:88-100`)**
```cpp
HAL(UARTDriver* _serial0, ...) :
    i2c_mgr(_i2c_mgr),
    spi(_spi),
    analogin(_analogin),
    // ... initialize all component pointers
    serial_array{_serial0, _serial1, ...}
{
    AP_HAL::init();  // Global HAL initialization
}
```

**Phase 2: Platform-Specific Hardware Setup**
- Clock configuration and PLL initialization
- Memory management setup (heap, stack, DMA regions)
- Interrupt vector configuration
- Hardware peripheral clock enablement
- Pin multiplexing and alternate function configuration

**Phase 3: Device Driver Initialization**
- GPIO pin configuration and interrupt setup
- UART port configuration with baud rate and buffer allocation
- I2C bus initialization with clock speed configuration
- SPI bus setup with DMA channel assignment
- Timer configuration for PWM generation and scheduler
- ADC calibration and reference voltage setup

**Phase 4: Application Handoff**
- Transfer control to vehicle-specific setup() callback
- Parameter system initialization and EEPROM loading
- Sensor discovery, calibration, and health monitoring setup
- Control system initialization with default parameters
- Communication link establishment (telemetry, RC input)

### Performance Considerations and Constraints

#### Real-Time Timing Requirements

HAL implementations must maintain strict timing requirements for safety-critical vehicle control:

| Requirement | Target | Critical For | Implementation Notes |
|-------------|--------|--------------|---------------------|
| **Main Loop Jitter** | <100µs | Attitude control stability | Hardware timer precision required |
| **Interrupt Latency** | <10µs | Sensor data acquisition | Minimize interrupt disable periods |
| **I2C Transaction** | <1ms | Sensor polling cycles | DMA preferred over polling |
| **UART Byte Timing** | <1ms/byte | Telemetry responsiveness | Buffered I/O with flow control |
| **GPIO Response** | <1µs | Safety system activation | Direct register access |

#### Memory Management Constraints

Embedded platforms require careful memory management due to limited resources:

```cpp
// Static allocation patterns preferred over dynamic allocation
class NewPlatform_UARTDriver : public AP_HAL::UARTDriver {
private:
    // Pre-allocated buffers avoid heap fragmentation
    uint8_t _rx_buffer[UART_RX_BUFFER_SIZE];
    uint8_t _tx_buffer[UART_TX_BUFFER_SIZE];
    
    // DMA descriptors allocated at compile time
    static dma_descriptor_t _uart_dma_descriptors[MAX_UART_PORTS];
};
```

#### Cross-Platform Synchronization

Thread-safe operation requires platform-appropriate synchronization primitives:

```cpp
// Platform-specific critical section implementation
class NewPlatform_Scheduler : public AP_HAL::Scheduler {
public:
    void _begin_critical_section() override {
#if defined(PLATFORM_HAS_RTOS)
        taskENTER_CRITICAL();
#else
        // Disable interrupts for bare-metal systems
        __disable_irq();
#endif
    }
    
    void _end_critical_section() override {
#if defined(PLATFORM_HAS_RTOS)
        taskEXIT_CRITICAL();
#else
        __enable_irq();
#endif
    }
};
```

## Testing

### HAL Testing Strategy

HAL implementations require comprehensive testing across multiple levels to ensure reliability and compatibility:

#### Unit Testing Framework

```cpp
// tests/test_hal_uart.cpp
#include <gtest/gtest.h>
#include <AP_HAL/AP_HAL.h>

class HAL_UARTTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize test UART port
        test_uart = hal.serial(TEST_PORT);
        test_uart->begin(57600, 128, 128);
    }
    
    void TearDown() override {
        test_uart->end();
    }
    
    AP_HAL::UARTDriver* test_uart;
};

TEST_F(HAL_UARTTest, BasicCommunication) {
    const char* test_message = "Hello ArduPilot";
    
    // Test write operation
    size_t written = test_uart->write((const uint8_t*)test_message, strlen(test_message));
    EXPECT_EQ(written, strlen(test_message));
    
    // Test read operation with timeout
    uint32_t start_time = AP_HAL::millis();
    while (test_uart->available() < strlen(test_message) && 
           (AP_HAL::millis() - start_time) < 1000) {
        hal.scheduler->delay(1);
    }
    
    char read_buffer[64];
    size_t read_bytes = test_uart->read((uint8_t*)read_buffer, strlen(test_message));
    read_buffer[read_bytes] = '\0';
    
    EXPECT_STREQ(read_buffer, test_message);
}

TEST_F(HAL_UARTTest, FlowControlHandling) {
    // Test hardware flow control configuration
    test_uart->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_ENABLE);
    
    // Verify flow control affects transmission
    // Implementation depends on hardware capabilities
}
```

#### Integration Testing with SITL

Software-In-The-Loop testing validates HAL functionality in simulated environments:

```python
# Tools/autotest/test_hal_integration.py
def test_uart_gps_integration(self):
    """Test GPS communication through HAL UART interface"""
    self.start_SITL("ArduCopter")
    
    # Configure GPS on UART port 3
    self.set_parameter("SERIAL3_PROTOCOL", 5)  # GPS
    self.set_parameter("SERIAL3_BAUD", 38400)
    
    # Verify GPS data reception
    self.wait_gps_fix()
    
    # Validate position accuracy
    pos = self.get_sim_pos()
    gps_pos = self.get_gps_pos()
    self.assertLess(self.distance(pos, gps_pos), 5)  # Within 5 meters
```

#### Performance Benchmarking

HAL implementations must meet performance requirements across supported platforms:

```cpp
// tests/benchmark_hal_performance.cpp
TEST(HAL_Performance, SchedulerTiming) {
    const uint32_t test_iterations = 10000;
    const uint32_t target_delay_us = 100;
    
    uint32_t start_time = hal.scheduler->micros();
    
    for (uint32_t i = 0; i < test_iterations; i++) {
        hal.scheduler->delay_microseconds(target_delay_us);
    }
    
    uint32_t total_time = hal.scheduler->micros() - start_time;
    uint32_t expected_time = test_iterations * target_delay_us;
    
    // Allow 5% timing tolerance
    uint32_t max_deviation = expected_time * 0.05;
    EXPECT_NEAR(total_time, expected_time, max_deviation);
}
```

## Examples

### Complete HAL Usage Example

This example demonstrates proper HAL usage patterns for implementing a sensor driver:

```cpp
// libraries/AP_ExampleSensor/AP_ExampleSensor.cpp
#include "AP_ExampleSensor.h"
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

bool AP_ExampleSensor::init() {
    // Get I2C device for sensor communication
    _dev = hal.i2c_mgr->get_device(1, EXAMPLE_SENSOR_I2C_ADDR);
    if (!_dev) {
        return false;
    }
    
    // Configure I2C device settings
    _dev->set_address(EXAMPLE_SENSOR_I2C_ADDR);
    _dev->set_retries(3);
    _dev->set_speed(AP_HAL::Device::SPEED_HIGH);
    
    // Verify sensor connectivity
    uint8_t chip_id;
    if (!_dev->read_registers(CHIP_ID_REGISTER, &chip_id, 1)) {
        return false;
    }
    
    if (chip_id != EXPECTED_CHIP_ID) {
        return false;
    }
    
    // Configure sensor for operation
    _configure_sensor();
    
    // Register periodic callback for data acquisition
    _dev->register_periodic_callback(100000, // 100Hz = 10ms period
        FUNCTOR_BIND_MEMBER(&AP_ExampleSensor::_update, void));
    
    return true;
}

void AP_ExampleSensor::_update() {
    // Read sensor data using HAL I2C interface
    uint8_t raw_data[6];
    if (!_dev->read_registers(DATA_REGISTER, raw_data, sizeof(raw_data))) {
        return;  // Communication failure
    }
    
    // Process raw sensor data
    _process_sensor_data(raw_data);
    
    // Update timestamp using HAL scheduler
    _last_update_us = hal.scheduler->micros();
}

void AP_ExampleSensor::_configure_sensor() {
    // Example sensor configuration sequence
    struct {
        uint8_t reg;
        uint8_t value;
    } config_sequence[] = {
        {CONFIG_REG1, 0x3C},  // Enable sensor, 100Hz output
        {CONFIG_REG2, 0x00},  // Default scale setting
        {CONFIG_REG3, 0x04},  // Enable interrupt
    };
    
    for (uint8_t i = 0; i < ARRAY_SIZE(config_sequence); i++) {
        if (!_dev->write_register(config_sequence[i].reg, config_sequence[i].value)) {
            // Configuration failed - sensor may not be responsive
            return;
        }
        hal.scheduler->delay(2);  // Allow configuration to settle
    }
}
```

### Multi-Platform GPIO Example

This example shows GPIO usage that works across all supported platforms:

```cpp
// libraries/AP_ExamplePeripheral/AP_ExamplePeripheral.cpp
class AP_ExamplePeripheral {
public:
    bool init() {
        // Configure GPIO pins with HAL abstraction
        hal.gpio->pinMode(LED_PIN, HAL_GPIO_OUTPUT);
        hal.gpio->pinMode(BUTTON_PIN, HAL_GPIO_INPUT);
        hal.gpio->pinMode(ENABLE_PIN, HAL_GPIO_OUTPUT);
        
        // Set initial states
        hal.gpio->write(LED_PIN, HAL_GPIO_LOW);
        hal.gpio->write(ENABLE_PIN, HAL_GPIO_HIGH);
        
        // Register interrupt handler for button press
        return hal.gpio->attach_interrupt(BUTTON_PIN,
            FUNCTOR_BIND_MEMBER(&AP_ExamplePeripheral::_button_interrupt, void),
            HAL_GPIO_INTERRUPT_FALLING);
    }
    
    void update() {
        // Periodic status indication
        static uint32_t last_blink = 0;
        uint32_t now = hal.scheduler->millis();
        
        if (now - last_blink > 1000) {  // 1 second blink rate
            hal.gpio->toggle(LED_PIN);
            last_blink = now;
        }
        
        // Read button state (debounced)
        if (_button_pressed && (now - _button_press_time > 50)) {
            _handle_button_press();
            _button_pressed = false;
        }
    }
    
private:
    volatile bool _button_pressed = false;
    volatile uint32_t _button_press_time = 0;
    
    void _button_interrupt() {
        // Interrupt context - minimal processing
        _button_press_time = hal.scheduler->millis();
        _button_pressed = true;
    }
    
    void _handle_button_press() {
        // Main thread context - full processing allowed
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Button pressed");
        
        // Toggle peripheral enable state
        static bool enabled = true;
        enabled = !enabled;
        hal.gpio->write(ENABLE_PIN, enabled ? HAL_GPIO_HIGH : HAL_GPIO_LOW);
    }
};
```

This comprehensive HAL overview provides the foundation for understanding ArduPilot's hardware abstraction architecture, enabling developers to effectively utilize existing HAL interfaces or implement new platform support while maintaining compatibility with the broader ArduPilot ecosystem.