# AP_Logger Documentation

**The ArduPilot High-Performance Data Logging and Telemetry System**

Welcome to the comprehensive documentation for AP_Logger, ArduPilot's advanced data acquisition, storage, and transmission subsystem. This system provides safety-critical logging capabilities supporting autonomous vehicle operations at rates up to 8kHz across diverse hardware platforms and mission profiles.

## Table of Contents

1. [System Overview](#system-overview)
2. [Quick Start Guide](#quick-start-guide)
3. [Core Capabilities](#core-capabilities)
4. [Safety-Critical Features](#safety-critical-features)
5. [Documentation Structure](#documentation-structure)
6. [Integration Examples](#integration-examples)
7. [Performance Characteristics](#performance-characteristics)
8. [Platform Support](#platform-support)
9. [Getting Help](#getting-help)

---

## System Overview

### What is AP_Logger?

AP_Logger is ArduPilot's comprehensive solution for real-time data acquisition, storage, and transmission in safety-critical autonomous vehicle applications. Deployed in over 1 million ArduPilot installations worldwide, the system provides:

- **High-frequency data logging** at rates up to 8kHz for critical sensor data
- **Multiple storage backends** with automatic failover and redundancy
- **Real-time telemetry streaming** via MAVLink and other protocols
- **Safety-critical data preservation** with power-loss resilient mechanisms
- **Cross-platform compatibility** across embedded, Linux, and simulation environments

### System Architecture at a Glance

```mermaid
graph TB
    subgraph "Data Sources"
        A[Sensor Systems<br/>IMU, GPS, Baro<br/>Up to 8kHz rates]
        B[Vehicle Control<br/>Flight modes, Commands<br/>Navigation state]
        C[System Events<br/>Errors, Failsafes<br/>Mode changes]
    end
    
    subgraph "AP_Logger Core"
        D[Message Processing<br/>Format management<br/>Rate limiting]
        E[Backend Manager<br/>Multi-backend support<br/>Failover handling]
        F[Storage Backends<br/>File, MAVLink, Block<br/>Flash memory]
    end
    
    subgraph "Output Destinations"
        G[SD Card Storage<br/>Long-term analysis<br/>Post-flight review]
        H[Real-time Streaming<br/>Ground control<br/>Live monitoring]
        I[Emergency Storage<br/>Critical data<br/>Power-loss safe]
    end
    
    A --> D
    B --> D
    C --> D
    
    D --> E
    E --> F
    
    F --> G
    F --> H
    F --> I
    
    style D fill:#e1f5fe
    style E fill:#f3e5f5
    style F fill:#e8f5e8
```

### Key Design Principles

1. **Safety First**: Critical data preservation with multiple redundancy layers
2. **Real-time Performance**: Deterministic execution with microsecond-level timing precision
3. **Platform Independence**: Unified API across diverse hardware targets
4. **Scalable Resource Management**: Adaptive performance based on system capabilities
5. **Extensible Architecture**: Pluggable backends and message formats

---

## Quick Start Guide

### Basic Integration Example

The following example demonstrates basic AP_Logger integration in a vehicle subsystem:

```cpp
#include <AP_Logger/AP_Logger.h>

// Get the logger singleton instance
AP_Logger& logger = AP::logger();

// Basic sensor data logging
void log_imu_data() {
    // High-rate IMU data logging (called at 400-8000Hz)
    logger.Write("IMU", "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ", 
                 "sEEEooo", "F------", "F------",
                 AP_HAL::micros64(),
                 gyro.x, gyro.y, gyro.z,
                 accel.x, accel.y, accel.z);
}

// System event logging
void log_mode_change(uint8_t new_mode, ModeReason reason) {
    // Log flight mode changes with reason
    logger.Write_Mode(new_mode, reason);
    
    // Log custom event
    logger.Write_Event(LogEvent::FLIGHT_MODE_CHANGED);
}

// Error condition logging
void log_sensor_failure(LogErrorSubsystem subsystem, LogErrorCode error) {
    // Log system errors for analysis
    logger.Write_Error(subsystem, error);
    
    // Log detailed diagnostic message
    logger.Write_MessageF("Sensor failure: subsys=%u error=%u", 
                         (unsigned)subsystem, (unsigned)error);
}

// Vehicle-specific data logging
void log_vehicle_state() {
    // Custom vehicle state message
    logger.Write("VHCL", "TimeUS,Mode,Armed,Alt,Spd", "sBBfn", "F----", "F----",
                 AP_HAL::micros64(),
                 vehicle.get_mode(),
                 vehicle.is_armed(),
                 vehicle.get_altitude(),
                 vehicle.get_speed());
}
```

### Configuration Setup

```cpp
// Initialize logging system during vehicle setup
void setup_logging() {
    // Enable specific log types via bitmask
    // LOG_IMU_RAW + LOG_GPS + LOG_ATTITUDE + LOG_NAV_TUNING
    logger.init(log_bitmask, vehicle_log_structures, num_log_structures);
    
    // Configure backend types (File + MAVLink)
    logger._params.backend_types.set(
        (uint8_t)AP_Logger::Backend_Type::FILESYSTEM |
        (uint8_t)AP_Logger::Backend_Type::MAVLINK
    );
    
    // Set buffer sizes based on platform capabilities
    if (hal.util->available_memory() > 100000) {
        logger._params.file_bufsize.set(200);  // 200KB for file backend
        logger._params.mav_bufsize.set(32);    // 32KB for MAVLink backend
    } else {
        logger._params.file_bufsize.set(50);   // Reduced for memory-constrained
        logger._params.mav_bufsize.set(8);
    }
}
```

### Rate Management Example

```cpp
// Implement intelligent rate limiting
void periodic_logging() {
    static uint32_t last_nav_log_ms = 0;
    static uint32_t last_power_log_ms = 0;
    
    uint32_t now_ms = AP_HAL::millis();
    
    // High-rate logging (called from main loop at 400Hz)
    if (logger.should_log(LOG_IMU_RAW)) {
        log_imu_data();
    }
    
    // Medium-rate logging (25Hz)
    if (now_ms - last_nav_log_ms >= 40) {
        if (logger.should_log(LOG_NAV_TUNING)) {
            log_navigation_data();
        }
        last_nav_log_ms = now_ms;
    }
    
    // Low-rate logging (5Hz)
    if (now_ms - last_power_log_ms >= 200) {
        if (logger.should_log(LOG_BATTERY)) {
            logger.Write_Power();
        }
        last_power_log_ms = now_ms;
    }
}
```

---

## Core Capabilities

### High-Performance Data Acquisition

- **Multi-rate Data Streams**: Simultaneous support for data sources at different update rates
  - IMU sensors: 400Hz to 8kHz
  - GPS receivers: 5Hz to 25Hz
  - Barometric sensors: 25Hz to 100Hz
  - System events: Asynchronous

- **Lock-Free Ring Buffers**: Deterministic performance under high data loads
- **Priority-Based Scheduling**: Critical messages bypass rate limiting
- **Adaptive Rate Control**: Dynamic throttling based on system performance

### Multiple Storage Backends

| Backend Type | Performance | Use Case | Platform Support |
|--------------|-------------|----------|------------------|
| **File Backend** | Up to 400Hz sustained | Long-term storage, post-flight analysis | All platforms |
| **MAVLink Backend** | Up to 50Hz streaming | Real-time monitoring, telemetry | All platforms |
| **Block Backend** | Up to 1000Hz burst | High-rate capture, emergency data | ChibiOS/STM32 |
| **Flash Backend** | Up to 800Hz sustained | Embedded storage, power-loss safe | SPI Flash equipped |

### Advanced Message System

- **Dynamic Message Registration**: Runtime message type creation
- **Schema Evolution Support**: Backward-compatible format changes
- **Type-Safe Format Strings**: Compile-time validation of message structures
- **Unit and Multiplier Support**: Standardized physical unit representation

### Real-Time Telemetry

- **MAVLink 2.0 Integration**: Industry-standard protocol support
- **Flow Control Mechanisms**: ACK/NACK protocols for reliable delivery
- **Bandwidth Optimization**: Adaptive compression and rate limiting
- **Multi-link Support**: Simultaneous connections to multiple ground stations

---

## Safety-Critical Features

### Data Integrity Protection

The AP_Logger system implements multiple layers of protection to ensure critical flight data preservation even under adverse conditions:

#### Power-Loss Resilience
- **Atomic Write Operations**: Complete message writes or rollback
- **Emergency Data Capture**: Last-resort critical state preservation
- **Power Monitoring Integration**: Proactive data sync before power loss
- **Checksum Validation**: CRC32 verification for all logged data

#### Fault Tolerance Mechanisms
- **Automatic Backend Failover**: Seamless switching between storage systems
- **Graceful Degradation**: Reduced logging rates under system stress
- **Memory Pressure Handling**: Critical message prioritization
- **Storage Health Monitoring**: Proactive error detection and recovery

#### Critical Message Prioritization
```cpp
// Emergency data capture example
void handle_critical_failure() {
    // Critical messages bypass all rate limiting
    logger.WriteCritical("EMRG", "TimeUS,FailType,State", "sBN", "F--", "F--",
                        AP_HAL::micros64(),
                        failure_type,
                        vehicle_state);
    
    // Force immediate flush to storage
    logger.WriteCriticalBlock(&emergency_data, sizeof(emergency_data));
}
```

### Regulatory Compliance Support

- **Audit Trail Logging**: Complete system state history
- **Tamper-Evident Records**: Cryptographic validation support
- **Time Synchronization**: GPS-based timestamp accuracy
- **Chain of Custody**: Source attribution for all log entries

### Safety System Integration

- **Failsafe Event Capture**: Comprehensive failure mode documentation
- **Emergency Procedure Logging**: Complete incident reconstruction capability
- **System Health Monitoring**: Proactive maintenance indicators
- **Performance Degradation Tracking**: Early warning systems

---

## Documentation Structure

### Complete Documentation Hierarchy

This documentation package provides comprehensive coverage of the AP_Logger system:

#### 📋 **Core Documentation**
- **[📖 README.md](README.md)** *(this file)* - Primary entry point and system overview
- **[🏗️ architecture.md](architecture.md)** - System architecture, design patterns, and data flow
- **[📚 api-reference.md](api-reference.md)** - Complete API documentation with Doxygen-style references
- **[⚙️ backends.md](backends.md)** - Backend implementations, performance characteristics, and configuration

#### 🔧 **Implementation Guides**
- **Configuration Guide** - Parameter setup and tuning for different platforms
- **Integration Guide** - Step-by-step vehicle subsystem integration
- **Performance Tuning** - Optimization strategies for different hardware configurations
- **Troubleshooting Guide** - Common issues and resolution procedures

#### 🧪 **Development Resources**
- **Testing Framework** - Unit tests, integration tests, and validation procedures
- **Development Setup** - Build environment and debugging tools
- **Contributing Guidelines** - Code standards and submission procedures
- **Migration Guide** - Upgrading between AP_Logger versions

#### 📊 **Reference Materials**
- **Message Format Reference** - Complete log message catalog
- **Performance Benchmarks** - Platform-specific performance data
- **Platform Compatibility Matrix** - Feature support across hardware targets
- **FAQ and Common Patterns** - Frequently asked questions and best practices

### Navigation Quick Links

| Topic | Primary Document | Related Resources |
|-------|------------------|-------------------|
| **System Architecture** | [architecture.md](architecture.md) | Design patterns, data flow diagrams |
| **API Reference** | [api-reference.md](api-reference.md) | Method documentation, usage examples |
| **Backend Systems** | [backends.md](backends.md) | Performance data, configuration guides |
| **Message Formats** | [API Reference - Format Section](api-reference.md#format-and-structure) | Unit specifications, multiplier tables |
| **Safety Features** | [Architecture - Safety Section](architecture.md#safety-critical-architecture) | Fault tolerance, data integrity |
| **Performance Tuning** | [Backends - Optimization](backends.md#performance-optimization) | Platform-specific optimizations |

---

## Integration Examples

### Vehicle Subsystem Integration

#### Sensor Driver Integration
```cpp
class AP_CustomSensor {
    AP_Logger& logger = AP::logger();
    
    void update() {
        // Read sensor data
        read_sensor_values();
        
        // Log at appropriate rate (10Hz)
        static uint32_t last_log_ms = 0;
        uint32_t now = AP_HAL::millis();
        
        if (now - last_log_ms >= 100 && logger.should_log(LOG_CUSTOM_SENSOR)) {
            logger.Write("CSNS", "TimeUS,Val1,Val2,Health", "sffs", "F---", "F---",
                        AP_HAL::micros64(),
                        sensor_value1,
                        sensor_value2,
                        is_healthy() ? 1 : 0);
            last_log_ms = now;
        }
    }
};
```

#### Control System Integration
```cpp
class FlightModeController {
    void enter_mode(FlightMode new_mode, ModeReason reason) {
        // Log mode change with detailed context
        AP::logger().Write_Mode((uint8_t)new_mode, reason);
        
        // Log mode-specific initialization data
        AP::logger().Write("MODE", "TimeUS,Mode,PrevMode,Reason,InitOK", "sBBBB", "F----", "F----",
                          AP_HAL::micros64(),
                          (uint8_t)new_mode,
                          (uint8_t)current_mode,
                          (uint8_t)reason,
                          initialization_success ? 1 : 0);
    }
    
    void update_control_output() {
        // Log high-rate control data
        if (AP::logger().should_log(LOG_ATTITUDE_CONTROL)) {
            log_attitude_control_output();
        }
    }
};
```

#### Mission System Integration
```cpp
class MissionManager {
    void execute_command(const mavlink_command_int_t& cmd) {
        // Log mission command execution
        AP::logger().Write_Command(cmd, system_id, component_id, MAV_RESULT_ACCEPTED);
        
        // Log detailed mission progress
        AP::logger().Write("MISS", "TimeUS,CmdIdx,CmdID,Param1,Param2", "sHHff", "F----", "F----",
                          AP_HAL::micros64(),
                          current_cmd_index,
                          cmd.command,
                          cmd.param1,
                          cmd.param2);
    }
};
```

### External System Integration

#### Ground Control Station Integration
```cpp
// Example GCS message handler
void handle_log_request(mavlink_message_t& msg) {
    // AP_Logger automatically handles MAVLink log transfer requests
    AP::logger().handle_mavlink_msg(gcs, msg);
}

// Custom telemetry streaming
void send_custom_telemetry() {
    if (AP::logger().should_log(LOG_TELEMETRY)) {
        // Log data is automatically streamed via MAVLink backend
        AP::logger().Write("TELEM", "TimeUS,CustomData1,CustomData2", "sff", "F--", "F--",
                          AP_HAL::micros64(),
                          custom_telemetry_data1,
                          custom_telemetry_data2);
    }
}
```

#### Companion Computer Integration
```cpp
// DDS/ROS2 integration example
void publish_log_data_to_ros() {
    // Log data simultaneously to AP_Logger and ROS2
    float vehicle_state[6] = {position.x, position.y, position.z, 
                             velocity.x, velocity.y, velocity.z};
    
    // ArduPilot logging
    AP::logger().Write("STATE", "TimeUS,PosX,PosY,PosZ,VelX,VelY,VelZ", 
                       "snnnooo", "F------", "F------",
                       AP_HAL::micros64(),
                       vehicle_state[0], vehicle_state[1], vehicle_state[2],
                       vehicle_state[3], vehicle_state[4], vehicle_state[5]);
    
    // ROS2 publishing would happen in parallel
}
```

---

## Performance Characteristics

### Logging Rate Capabilities

| Data Type | Typical Rate | Maximum Rate | Buffer Requirements |
|-----------|--------------|--------------|-------------------|
| **IMU Raw Data** | 400Hz | 8000Hz | 64KB recommended |
| **GPS Navigation** | 5-25Hz | 50Hz | 4KB sufficient |
| **Attitude Control** | 50Hz | 400Hz | 8KB recommended |
| **System Events** | Asynchronous | Burst capable | 2KB minimum |
| **Custom Messages** | User defined | Rate limited | Configurable |

### Platform Performance Matrix

| Platform | RAM Available | Max File Buffer | Max Logging Rate | Backend Support |
|----------|---------------|-----------------|------------------|-----------------|
| **STM32F4** | 256KB | 50KB | 1000Hz | File, Block, MAVLink |
| **STM32H7** | 1MB | 200KB | 4000Hz | File, Block, MAVLink |
| **Linux ARM** | 1GB+ | 1MB+ | 8000Hz | File, MAVLink |
| **Simulation** | Unlimited | Unlimited | Unlimited | All backends |

### Real-Time Performance Guarantees

- **Maximum Logging Latency**: <25μs for critical messages
- **Buffer Overflow Protection**: Graceful degradation with statistics tracking
- **Memory Allocation**: Zero dynamic allocation in real-time paths
- **Interrupt Safety**: All high-frequency operations are interrupt-safe

### Storage Performance

| Backend | Write Latency | Throughput | Reliability | Power Loss Safety |
|---------|---------------|------------|-------------|-------------------|
| **SD Card (File)** | 1-10ms | 5-50 MB/s | High | Good |
| **SPI Flash (Block)** | 0.1-1ms | 1-10 MB/s | Very High | Excellent |
| **MAVLink Stream** | <1ms | 1-100 KB/s | Good | N/A |
| **RAM Buffer** | <0.1ms | 100+ MB/s | Low | None |

---

## Platform Support

### Supported Hardware Platforms

#### Embedded Systems (ChibiOS/STM32)
- **STM32F4 Series**: Basic logging with optimized memory usage
- **STM32F7 Series**: Enhanced performance with larger buffers
- **STM32H7 Series**: Maximum performance with advanced features
- **ESP32 Platform**: WiFi-enabled logging with network streaming

#### Linux-Based Systems
- **Raspberry Pi**: Full feature set with filesystem integration
- **Companion Computers**: High-throughput logging with network capabilities
- **Desktop Development**: Complete testing and simulation environment
- **Custom Linux Boards**: Portable across ARM and x86 architectures

#### Development and Testing
- **SITL Simulation**: Complete logging simulation for development
- **Hardware-in-the-Loop**: Real hardware with simulated sensors
- **Automated Testing**: Continuous integration with log validation

### Backend Availability by Platform

```mermaid
graph TB
    subgraph "Platform Support Matrix"
        subgraph "STM32/ChibiOS"
            A1[✅ File Backend<br/>✅ Block Backend<br/>✅ MAVLink Backend<br/>❌ Network Protocols]
        end
        
        subgraph "Linux Systems"
            B1[✅ File Backend<br/>❌ Block Backend<br/>✅ MAVLink Backend<br/>✅ Network Extensions]
        end
        
        subgraph "ESP32 Platform"
            C1[⚠️ File Backend<br/>⚠️ Block Backend<br/>✅ MAVLink Backend<br/>✅ WiFi Integration]
        end
        
        subgraph "SITL Simulation"
            D1[✅ File Backend<br/>❌ Block Backend<br/>✅ MAVLink Backend<br/>✅ All Protocols]
        end
    end
    
    style A1 fill:#e8f5e8
    style B1 fill:#e1f5fe
    style C1 fill:#fff3e0
    style D1 fill:#f3e5f5
```

### Configuration Examples by Platform

#### Resource-Constrained Embedded (STM32F4)
```cpp
// Minimal configuration for memory-limited systems
logger._params.file_bufsize.set(16);      // 16KB file buffer
logger._params.mav_bufsize.set(4);        // 4KB MAVLink buffer  
logger._params.backend_types.set(
    (uint8_t)AP_Logger::Backend_Type::FILESYSTEM |
    (uint8_t)AP_Logger::Backend_Type::BLOCK
);
```

#### High-Performance Embedded (STM32H7)
```cpp
// Optimized for maximum logging performance
logger._params.file_bufsize.set(200);     // 200KB file buffer
logger._params.mav_bufsize.set(32);       // 32KB MAVLink buffer
logger._params.file_ratemax.set(400.0f);  // 400Hz maximum rate
logger._params.backend_types.set(
    (uint8_t)AP_Logger::Backend_Type::FILESYSTEM |
    (uint8_t)AP_Logger::Backend_Type::MAVLINK |
    (uint8_t)AP_Logger::Backend_Type::BLOCK
);
```

#### Linux Development Environment
```cpp
// Full-featured development configuration
logger._params.file_bufsize.set(1000);    // 1MB file buffer
logger._params.mav_bufsize.set(64);       // 64KB MAVLink buffer
logger._params.file_ratemax.set(1000.0f); // 1kHz maximum rate
logger._params.backend_types.set(
    (uint8_t)AP_Logger::Backend_Type::FILESYSTEM |
    (uint8_t)AP_Logger::Backend_Type::MAVLINK
);
```

---

## Getting Help

### Documentation Resources

- **📖 Complete API Reference**: [api-reference.md](api-reference.md)
- **🏗️ System Architecture**: [architecture.md](architecture.md)  
- **⚙️ Backend Configuration**: [backends.md](backends.md)
- **💡 Integration Examples**: See examples throughout this document

### Community Support

- **ArduPilot Discord**: Real-time chat with developers and users
- **ArduPilot Forums**: Detailed discussions and troubleshooting
- **GitHub Issues**: Bug reports and feature requests
- **Developer Wiki**: Additional technical documentation

### Professional Support

- **Commercial Partners**: Professional support and customization services
- **Training Programs**: ArduPilot development training and certification
- **Consulting Services**: System integration and optimization support

### Contributing to AP_Logger

The AP_Logger system welcomes contributions from the community:

1. **Documentation Improvements**: Help expand and clarify documentation
2. **Bug Reports**: Report issues with detailed reproduction steps
3. **Feature Requests**: Propose new capabilities and enhancements
4. **Code Contributions**: Submit pull requests following contribution guidelines
5. **Testing and Validation**: Help test new features across different platforms

### Troubleshooting Quick Reference

| Issue | Quick Check | Solution Reference |
|-------|-------------|-------------------|
| **No log files created** | Check SD card, parameters | [Backends - File Configuration](backends.md#file-backend) |
| **High logging latency** | Check buffer sizes, rates | [Performance Tuning](backends.md#performance-optimization) |
| **Missing telemetry** | Verify MAVLink backend | [Backends - MAVLink](backends.md#mavlink-backend) |
| **Memory issues** | Check buffer allocation | [Architecture - Memory Management](architecture.md#memory-management-strategy) |
| **Performance degradation** | Monitor system load | [API Reference - Performance](api-reference.md#performance-monitoring) |

---

## Next Steps

### For New Users
1. **Start with Quick Start Guide** above for basic integration
2. **Review Architecture Documentation** to understand system design
3. **Choose appropriate backends** for your platform and requirements
4. **Implement basic logging** in your vehicle subsystem

### For Advanced Users  
1. **Optimize performance** using platform-specific configurations
2. **Implement custom backends** for specialized storage requirements
3. **Develop advanced message schemas** for complex data structures
4. **Integrate with external systems** using telemetry and streaming APIs

### For System Integrators
1. **Study safety-critical features** for mission-critical applications  
2. **Plan redundancy strategies** using multiple backend configurations
3. **Implement regulatory compliance** using audit and validation features
4. **Design custom analysis tools** using the standardized log formats

---

**AP_Logger - Reliable Data Logging for Autonomous Vehicle Systems**

*Part of the ArduPilot open source autopilot suite*

**Version**: ArduPilot 4.6+ | **Last Updated**: 2024 | **License**: GPL v3.0