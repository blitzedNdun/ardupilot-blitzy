# ArduPilot Hardware Abstraction Layer Platform Guide

## Overview

The ArduPilot Hardware Abstraction Layer (HAL) provides a unified interface for autonomous vehicle control across diverse hardware platforms. This guide details the supported platforms, their specific implementations, configuration options, and integration requirements.

The HAL architecture enables a single ArduPilot codebase to run across embedded flight controllers, Linux computers, ESP32 microcontrollers, and simulation environments while maintaining real-time performance and safety-critical operation requirements.

## Supported Hardware Platforms

The ArduPilot HAL supports six primary platform categories, each optimized for different use cases and hardware constraints:

```mermaid
graph TB
    subgraph "ArduPilot HAL Platform Architecture"
        HAL[AP_HAL Core Interface]
        
        subgraph "Embedded Platforms"
            CHIBIOS[ChibiOS<br/>ARM Flight Controllers]
            ESP32[ESP32<br/>Low-Cost IoT Devices]
        end
        
        subgraph "Computer Platforms"
            LINUX[Linux<br/>Companion Computers]
            QURT[QURT<br/>Qualcomm Snapdragon]
        end
        
        subgraph "Development Platforms"
            SITL[SITL<br/>Software Simulation]
            EMPTY[Empty<br/>Testing/Template]
        end
    end
    
    HAL --> CHIBIOS
    HAL --> ESP32
    HAL --> LINUX
    HAL --> QURT
    HAL --> SITL
    HAL --> EMPTY
    
    style HAL fill:#e1f5fe
    style CHIBIOS fill:#f3e5f5
    style ESP32 fill:#e8f5e8
    style LINUX fill:#fff3e0
    style QURT fill:#fce4ec
    style SITL fill:#f1f8e9
    style EMPTY fill:#f5f5f5
```

## Platform Specifications

### 1. ChibiOS Platform (HAL_BOARD_CHIBIOS)

**Target Hardware:** ARM Cortex-M3/M4/M7 based flight controllers (Pixhawk, CubePilot, etc.)

#### Key Characteristics
- **Board Name:** "ChibiOS"
- **CPU Class:** Varies by hardware (150-480MHz ARM Cortex)
- **Memory Class:** 64KB-1MB+ RAM depending on hardware
- **Real-time OS:** ChibiOS RT v21.11
- **Maximum Control Loop:** Up to 8kHz on high-performance hardware

#### Hardware Features
- **CAN Interfaces:** Configurable via `HAL_NUM_CAN_IFACES`
- **Storage:** Flash/EEPROM for parameters, DataFlash for logging
- **Safety Systems:** Hardware safety switch, voltage monitoring
- **I/O Coprocessor:** Optional IOMCU for additional I/O
- **Sensor Support:** Full IMU, GPS, compass, barometer integration

#### Configuration Example
```cpp
// Board identification
#define HAL_BOARD_NAME "ChibiOS"

// Memory configuration based on available RAM
#if HAL_MEMORY_TOTAL_KB >= 1000
    #define HAL_MEM_CLASS HAL_MEM_CLASS_1000
#elif HAL_MEMORY_TOTAL_KB >= 500
    #define HAL_MEM_CLASS HAL_MEM_CLASS_500
// ... additional memory classes
#endif

// Program size limit calculation
#ifndef HAL_PROGRAM_SIZE_LIMIT_KB
    #define HAL_PROGRAM_SIZE_LIMIT_KB (BOARD_FLASH_SIZE + EXT_FLASH_SIZE_MB*1024)
#endif

// Hardware feature flags
#define HAL_HAVE_SAFETY_SWITCH (defined(HAL_GPIO_PIN_SAFETY_IN))
#define HAL_WITH_IO_MCU (defined(IOMCU_FW) || defined(HAL_WITH_IO_MCU_DSHOT))
```

#### Supported Subtypes
- **FMUV3:** Pixhawk 1 compatible boards
- **FMUV5:** Pixhawk 4 compatible boards
- **Generic:** Custom board configurations

#### Platform-Specific Optimizations
- **High-Speed INS:** 8kHz IMU processing on STM32H7/F7
- **DShot Protocol:** High-speed ESC communication
- **External Flash:** Support for additional program storage
- **Hardware Timers:** Precise PWM output generation

### 2. Linux Platform (HAL_BOARD_LINUX)

**Target Hardware:** Linux computers (Raspberry Pi, BeagleBone, x86 systems)

#### Key Characteristics
- **Board Name:** "Linux"
- **CPU Class:** HAL_CPU_CLASS_1000 (GigaHz class processing)
- **Memory Class:** HAL_CPU_CLASS_1000 (megabytes available)
- **Operating System:** Linux with POSIX APIs
- **Network Support:** Full socket and networking capabilities

#### System Integration
- **File System:** Standard Linux filesystem with `/var/lib/ardupilot` default
- **Hardware Access:** GPIO via sysfs, I2C/SPI via Linux drivers
- **Networking:** TCP/UDP sockets for telemetry and control
- **Storage:** 16KB parameter storage, unlimited logging to filesystem

#### Configuration Details
```cpp
// Platform identification
#define HAL_BOARD_NAME "Linux"
#define HAL_CPU_CLASS HAL_CPU_CLASS_1000
#define HAL_MEM_CLASS HAL_MEM_CLASS_1000

// OS capabilities
#define HAL_OS_SOCKETS 1
#define HAL_OS_POSIX_IO 1

// Default I2C configuration for optical flow
#ifndef HAL_OPTFLOW_ONBOARD_SENSOR_I2C_BUS
    #define HAL_OPTFLOW_ONBOARD_SENSOR_I2C_BUS 1
    #define HAL_OPTFLOW_ONBOARD_SENSOR_I2C_ADDR 0x42
#endif

// CAN interface
#ifndef HAL_CAN_INTERFACE_NAME
    #define HAL_CAN_INTERFACE_NAME "can0"
#endif

// Directory structure
#ifndef HAL_BOARD_STORAGE_DIRECTORY
    #ifdef AP_STATEDIR
        #define HAL_BOARD_STORAGE_DIRECTORY AP_STATEDIR
    #else
        #define HAL_BOARD_STORAGE_DIRECTORY "/var/lib/ardupilot"
    #endif
#endif
```

#### Supported Subtypes
- **None:** Generic Linux system
- **Navio/Navio2:** Raspberry Pi HAT boards
- **BeagleBone variants:** BBB Mini, Blue, etc.
- **Intel Edison/Aero:** x86-based flight controllers
- **Custom boards:** PXF, Erleboard, etc.

#### Linux-Specific Features
- **Multi-threading:** Full threading support with scheduler
- **Network Integration:** MAVLink over TCP/UDP
- **Companion Computer:** Integration with flight controllers
- **Development Tools:** Native compilation and debugging

### 3. ESP32 Platform (HAL_BOARD_ESP32)

**Target Hardware:** ESP32 and ESP32-S3 microcontrollers

#### Key Characteristics
- **Board Name:** "ESP32"
- **CPU Class:** HAL_CPU_CLASS_150 (dual-core 240MHz)
- **Memory Class:** HAL_MEM_CLASS_192 (limited RAM)
- **RTOS:** FreeRTOS
- **Connectivity:** WiFi and Bluetooth integrated

#### Resource Constraints
- **Limited Features:** Many autopilot features disabled for memory conservation
- **No CAN Support:** CAN interfaces disabled (`HAL_NUM_CAN_IFACES=0`)
- **Reduced Sensor Support:** Basic sensor integration only
- **Storage Limitations:** 16KB parameter storage, limited logging

#### Configuration Highlights
```cpp
// Platform identification
#define HAL_BOARD_NAME "ESP32"
#define HAL_CPU_CLASS HAL_CPU_CLASS_150
#define HAL_MEM_CLASS HAL_MEM_CLASS_192

// Disabled features for memory conservation
#define HAL_WITH_DRONECAN 0
#define HAL_WITH_UAVCAN 0  
#define HAL_NUM_CAN_IFACES 0
#define HAL_HAVE_SAFETY_SWITCH 0
#define HAL_HAVE_BOARD_VOLTAGE 0

// ESP32-specific macros
#define __RAMFUNC__ IRAM_ATTR
#define __LITTLE_ENDIAN 1234
#define __BYTE_ORDER __LITTLE_ENDIAN

// Servo limitations
#define NUM_SERVO_CHANNELS 16

// Scheduler adjustments for ESP32
#define AP_SCHEDULER_OVERTIME_MARGIN_US 50000UL
```

#### Supported Subtypes
- **DIY:** Generic ESP32 development boards
- **Buzz:** Buzzer integration boards  
- **Icarus:** Custom flight controller design
- **S3 variants:** ESP32-S3 based boards
- **Empty:** Template for custom boards

### 4. SITL Platform (HAL_BOARD_SITL)

**Target Environment:** Software-in-the-Loop simulation on development computers

#### Key Characteristics
- **Board Name:** "SITL"
- **CPU/Memory Class:** Host system dependent
- **Network Support:** Full socket support for GCS communication
- **Simulation Backends:** Multiple physics engines supported

#### Simulation Features
- **Vehicle Dynamics:** Accurate physics simulation
- **Sensor Emulation:** Complete sensor suite simulation
- **Hardware-in-Loop:** Integration with external simulators
- **Development Tools:** Debugging and testing capabilities

#### Configuration Features
```cpp
// Platform identification  
#define HAL_BOARD_NAME "SITL"
#define HAL_OS_SOCKETS 1
#define HAL_OS_POSIX_IO 1

// Flash storage emulation
#define AP_FLASHSTORAGE_TYPE 3

// Simulated hardware pins
#define AP_NOTIFY_GPIO_LED_1_PIN 25
#define AP_NOTIFY_GPIO_LED_2_PIN 26
#define AP_NOTIFY_GPIO_LED_3_PIN 27
#define RELAY1_PIN_DEFAULT 28

// Battery simulation
#define HAL_BATT_VOLT_PIN 2
#define HAL_BATT_CURR_PIN 3
#define HAL_BATT_VOLT_SCALE 10.1f
#define HAL_BATT_CURR_SCALE 17.0f

// Feature availability
#define HAL_HAVE_BOARD_VOLTAGE 1
#define HAL_HAVE_SERVO_VOLTAGE 1
#define HAL_HAVE_SAFETY_SWITCH 1
```

#### Development Integration
- **IDE Support:** Works with standard development environments
- **Unit Testing:** Enables comprehensive testing framework
- **CI/CD:** Automated testing and validation
- **Multi-vehicle:** Supports swarm simulation

### 5. QURT Platform (HAL_BOARD_QURT)

**Target Hardware:** Qualcomm Snapdragon Flight platforms

#### Key Characteristics
- **Board Name:** "QURT"
- **CPU Class:** HAL_CPU_CLASS_1000 (high-performance ARM)
- **Memory Class:** HAL_MEM_CLASS_1000 (abundant memory)
- **Microkernel:** QuRT real-time microkernel
- **DSP Integration:** Hexagon DSP coprocessor

#### Advanced Features
```cpp
// Platform identification
#define HAL_BOARD_NAME "QURT"
#define HAL_CPU_CLASS HAL_CPU_CLASS_1000
#define HAL_MEM_CLASS HAL_MEM_CLASS_1000

// High-performance features
#define HAL_HAVE_HARDWARE_DOUBLE 1
#define HAL_WITH_EKF_DOUBLE HAL_HAVE_HARDWARE_DOUBLE
#define HAL_GYROFFT_ENABLED 1
#define HAL_WITH_DSP 1

// Advanced hardware support
#define HAL_USE_QUADSPI 1
#define HAL_CANFD_SUPPORTED 8
#define AP_CRASHDUMP_ENABLED 1
#define HAL_ENABLE_DFU_BOOT 1

// Extended storage
#define HAL_STORAGE_SIZE 32768
```

### 6. Empty Platform (HAL_BOARD_EMPTY)

**Target Use:** Template and testing platform

#### Key Characteristics
- **Board Name:** "EMPTY"
- **CPU Class:** HAL_CPU_CLASS_150
- **Memory Class:** HAL_MEM_CLASS_192
- **Purpose:** Minimal implementation template
- **Usage:** New platform development starting point

## Board Configuration System

### Compile-Time Configuration

The HAL uses a sophisticated compile-time configuration system based on preprocessor macros:

```mermaid
graph TD
    subgraph "Board Selection Process"
        A[Build System] --> B{CONFIG_HAL_BOARD}
        B -->|CHIBIOS| C[chibios.h]
        B -->|LINUX| D[linux.h]
        B -->|ESP32| E[esp32.h]
        B -->|SITL| F[sitl.h]
        B -->|QURT| G[qurt.h]
        B -->|EMPTY| H[empty.h]
        
        C --> I[Platform-Specific Config]
        D --> I
        E --> I
        F --> I
        G --> I
        H --> I
        
        I --> J[HAL Backend Selection]
    end
```

### Feature Flag System

Each platform defines feature availability through standardized macros:

| Feature Category | Macro Pattern | Purpose |
|------------------|---------------|---------|
| **Hardware Capabilities** | `HAL_HAVE_*` | Enable/disable hardware features |
| **Communication** | `HAL_NUM_*_IFACES` | Configure interface counts |
| **Storage** | `HAL_STORAGE_*` | Define storage parameters |
| **Performance** | `HAL_*_CLASS` | Set performance expectations |
| **Safety** | `HAL_WITH_*` | Enable safety systems |

### CPU and Memory Classes

The HAL defines standardized performance classes:

#### CPU Classes
```cpp
// 150MHz: STM32F4 or similar with hardware floating point
#define HAL_CPU_CLASS_150  3

// GigaHz class: SITL, BeagleBone, high-performance computers  
#define HAL_CPU_CLASS_1000 4
```

#### Memory Classes
```cpp
#define HAL_MEM_CLASS_20   1  // 20KB+ available
#define HAL_MEM_CLASS_64   2  // 64KB+ available
#define HAL_MEM_CLASS_192  3  // 192KB+ available
#define HAL_MEM_CLASS_300  4  // 300KB+ available
#define HAL_MEM_CLASS_500  5  // 500KB+ available
#define HAL_MEM_CLASS_1000 6  // 1MB+ available
```

## Platform-Specific Implementation Details

### Real-Time Constraints

Different platforms have varying real-time capabilities:

| Platform | Max Control Rate | Timing Precision | Determinism |
|----------|------------------|------------------|-------------|
| **ChibiOS** | 8kHz | Microsecond | Hard real-time |
| **Linux** | 1kHz | Millisecond | Soft real-time |
| **ESP32** | 400Hz | Variable | Best effort |
| **SITL** | Host dependent | Host dependent | Simulation |
| **QURT** | 8kHz | Microsecond | Hard real-time |

### Memory Management

Each platform implements memory management differently:

#### ChibiOS
- **Static allocation:** All memory allocated at compile time
- **Stack management:** Careful stack sizing for each thread
- **Heap usage:** Minimal dynamic allocation
- **DMA considerations:** DMA-coherent memory regions

#### Linux
- **Dynamic allocation:** Full malloc/free support
- **Virtual memory:** Standard Linux memory management
- **Memory mapping:** File and device memory mapping
- **Swap support:** Can use swap space if available

#### ESP32
- **PSRAM support:** External PSRAM for large data
- **IRAM/DRAM:** Instruction and data RAM partitioning
- **Limited heap:** Careful memory management required
- **FreeRTOS:** Standard FreeRTOS heap management

### Hardware Abstraction Patterns

#### Peripheral Access
```cpp
// Generic HAL interface
class HAL {
public:
    UARTDriver* serial(uint8_t sernum) const;
    I2CDeviceManager* i2c_mgr;
    SPIDeviceManager* spi;
    GPIO* gpio;
    // ... other interfaces
};

// Platform-specific implementation
extern const HAL& hal;  // Global HAL instance
```

#### Driver Interface Pattern
```cpp
// Abstract interface
class UARTDriver : public BetterStream {
public:
    virtual void begin(uint32_t baud) = 0;
    virtual size_t write(uint8_t c) = 0;
    virtual int16_t read() = 0;
    // ... other methods
};

// Platform implementation
class ChibiOSUARTDriver : public UARTDriver {
    // ChibiOS-specific implementation
};
```

## Integration Guide

### Adding a New Platform

To add support for a new hardware platform:

1. **Create Board Header**
   ```cpp
   // libraries/AP_HAL/board/newplatform.h
   #define HAL_BOARD_NAME "NewPlatform"
   #define HAL_CPU_CLASS HAL_CPU_CLASS_150
   #define HAL_MEM_CLASS HAL_MEM_CLASS_192
   // ... other configuration
   ```

2. **Update Board Selection**
   ```cpp
   // libraries/AP_HAL/AP_HAL_Boards.h
   #define HAL_BOARD_NEWPLATFORM 14
   
   #elif CONFIG_HAL_BOARD == HAL_BOARD_NEWPLATFORM
       #include <AP_HAL/board/newplatform.h>
   ```

3. **Implement HAL Backend**
   ```cpp
   // libraries/AP_HAL_NewPlatform/
   // - Implement all abstract HAL interfaces
   // - Create platform-specific drivers
   // - Handle platform initialization
   ```

4. **Build System Integration**
   ```python
   # wscript or CMakeLists.txt updates
   # Add new platform to build targets
   # Configure toolchain and libraries
   ```

### Configuration Best Practices

#### Feature Gating
```cpp
// Use consistent patterns for feature availability
#ifndef HAL_FEATURE_ENABLED
    #define HAL_FEATURE_ENABLED 1  // Default enabled
#endif

#if HAL_FEATURE_ENABLED
    // Feature implementation
#endif
```

#### Resource Management
```cpp
// Define resource limits clearly
#ifndef HAL_MAX_CONNECTIONS
    #define HAL_MAX_CONNECTIONS 4
#endif

// Validate resource usage
static_assert(HAL_MAX_CONNECTIONS <= PLATFORM_MAX_LIMIT,
              "Too many connections for platform");
```

#### Platform Detection
```cpp
// Use standard platform detection
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    // ChibiOS-specific code
#elif CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    // Linux-specific code
#else
    #error "Unsupported platform"
#endif
```

## Development Workflow

### Platform Testing

Each platform requires comprehensive testing:

1. **Unit Tests:** Platform-specific driver testing
2. **Integration Tests:** HAL interface compliance
3. **Performance Tests:** Real-time constraint validation
4. **Hardware Tests:** Actual hardware verification

### Cross-Platform Development

#### Code Organization
```
libraries/AP_HAL/                    # Core interfaces
├── AP_HAL.h                        # Main header
├── HAL.h                           # HAL class definition  
├── board/                          # Platform configs
│   ├── chibios.h
│   ├── linux.h
│   └── ...
└── docs/                           # Documentation

libraries/AP_HAL_<Platform>/         # Platform implementation
├── HAL_<Platform>_Class.cpp        # HAL instantiation
├── UARTDriver.cpp                  # UART implementation
├── I2CDevice.cpp                   # I2C implementation
└── ...                             # Other drivers
```

#### Shared Code Patterns
- **Interface consistency:** All platforms implement same interfaces
- **Feature detection:** Runtime capability detection where needed
- **Error handling:** Consistent error reporting across platforms
- **Documentation:** Platform-specific behavior documented

## Performance Characteristics

### Benchmark Comparison

| Metric | ChibiOS | Linux | ESP32 | SITL |
|--------|---------|--------|--------|------|
| **Boot Time** | 2-5s | 10-30s | 3-8s | 1-3s |
| **Loop Jitter** | <10μs | <1ms | <100μs | Variable |
| **Memory Usage** | 200KB-1MB | 50-200MB | 100-400KB | Variable |
| **Power Draw** | 0.5-2W | 5-15W | 0.1-1W | N/A |
| **Cost** | $50-500 | $35-200 | $5-20 | Free |

### Optimization Guidelines

#### For Resource-Constrained Platforms (ESP32)
- Disable unused features with `#define FEATURE_ENABLED 0`
- Use smaller data types where possible
- Minimize dynamic memory allocation
- Optimize critical loops for cache efficiency

#### For High-Performance Platforms (Linux, QURT)
- Enable advanced features like EKF double precision
- Use multiple CPU cores where supported
- Implement efficient I/O strategies
- Leverage hardware acceleration

## Safety and Reliability Considerations

### Platform-Specific Safety Features

Each platform implements safety differently:

#### ChibiOS Safety Systems
- **Watchdog timers:** Hardware and software watchdogs
- **Brown-out detection:** Voltage monitoring and safe shutdown
- **Memory protection:** MPU configuration where available
- **Stack overflow detection:** Stack canaries and overflow handlers

#### Linux Safety Adaptations  
- **Process isolation:** Separate processes for critical functions
- **File system sync:** Ensuring data persistence
- **Signal handling:** Graceful shutdown on system signals
- **Resource monitoring:** CPU and memory usage tracking

### Fail-Safe Integration

All platforms support consistent fail-safe mechanisms:
- **Communication loss:** RTL or emergency landing
- **Sensor failure:** Automatic backup sensor selection
- **Low battery:** Progressive power management
- **GPS loss:** Dead reckoning or safe landing

## Troubleshooting Guide

### Common Platform Issues

#### ChibiOS
- **Memory exhaustion:** Check heap and stack usage
- **Timing violations:** Monitor loop timing statistics
- **I/O conflicts:** Verify pin assignments don't overlap
- **Flash corruption:** Validate firmware checksum

#### Linux
- **Permission errors:** Ensure proper user permissions for GPIO/I2C
- **Real-time issues:** Consider real-time kernel or nice values
- **Resource conflicts:** Check for conflicting processes
- **Network problems:** Verify firewall and network settings

#### ESP32
- **WiFi interference:** Monitor radio frequency usage
- **Memory leaks:** Track heap usage over time
- **Watchdog resets:** Increase task delays if needed
- **Flash wear:** Monitor filesystem health

### Diagnostic Tools

Each platform provides diagnostic capabilities:

```cpp
// Get platform information
hal.util->get_system_id();
hal.util->get_hw_rtc();

// Monitor performance
hal.scheduler->debug_scheduler();
hal.util->thread_info();

// Check resource usage  
hal.util->available_memory();
hal.util->dma_info();
```

## Future Platform Support

### Planned Platforms
- **ARM Cortex-A:** High-performance embedded Linux
- **RISC-V:** Open-source processor architecture
- **WebAssembly:** Browser-based simulation
- **GPU Compute:** Hardware-accelerated processing

### Design Evolution
- **Modular backends:** Plugin-based driver architecture
- **Runtime configuration:** Dynamic feature enabling
- **Cross-compilation:** Better multi-target support
- **Testing framework:** Automated platform validation

## References

### Source Files
- `libraries/AP_HAL/AP_HAL_Boards.h` - Board enumeration and feature flags
- `libraries/AP_HAL/HAL.h` - Core HAL class definition
- `libraries/AP_HAL/board/*.h` - Platform-specific configurations
- `libraries/AP_HAL_*/` - Platform implementation directories

### External Documentation
- [ChibiOS Documentation](http://chibios.org/dokuwiki/doku.php)
- [ESP32 Programming Guide](https://docs.espressif.com/projects/esp-idf/)
- [Linux Device Tree](https://www.kernel.org/doc/Documentation/devicetree/)
- [ArduPilot Development Wiki](https://ardupilot.org/dev/)

### Community Resources
- [ArduPilot Discourse](https://discuss.ardupilot.org/) - Community support
- [GitHub Issues](https://github.com/ArduPilot/ardupilot/issues) - Bug reports and features
- [Developer Chat](https://ardupilot.org/dev/docs/discord-server.html) - Real-time discussion

---

*This guide provides comprehensive coverage of ArduPilot HAL platform support. For specific implementation details, refer to the platform-specific source code and hardware documentation.*