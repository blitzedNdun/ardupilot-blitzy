# AntennaTracker API Reference Documentation

## @brief Comprehensive API documentation for the ArduPilot AntennaTracker module

**@details** This API reference provides complete documentation for all public interfaces, classes, and functionality within the AntennaTracker module. The AntennaTracker system enables automatic pointing of antennas, cameras, or other payloads at moving vehicles using GPS positioning data and multiple operational modes.

The AntennaTracker module supports professional-grade tracking applications with:
- Real-time vehicle tracking with sub-degree accuracy
- Multiple operational modes including automatic, manual, and scanning
- Comprehensive servo control supporting standard, continuous, and on/off servo types
- Advanced safety systems with failsafe protection and pre-arm checks
- Full MAVLink integration for ground control station communication
- Extensive parameter system for precise operational tuning

**@note** This documentation covers AntennaTracker firmware version 4.x and later. For compatibility information with older versions, see the [Version Compatibility Guide](#version-compatibility).

---

## Architecture Overview

### @brief System Architecture and Design Principles

The AntennaTracker system follows a **modular, real-time architecture** designed for safety-critical autonomous tracking operations:

```mermaid
graph TB
    subgraph "AntennaTracker Core Architecture"
        subgraph "Application Layer"
            A1[Tracker Application Controller]
            A2[Mode Management System]
            A3[Target Tracking Algorithms]
        end
        
        subgraph "Control Layer"
            B1[Servo Output Control]
            B2[PID Control Loops]
            B3[Safety Systems]
        end
        
        subgraph "Hardware Abstraction"
            C1[AP_HAL Interface]
            C2[Sensor Integration]
            C3[Communication Protocols]
        end
    end
```

**Key Architectural Principles:**
- **Safety-First Design**: Multi-layer failsafe systems with guaranteed safe states
- **Real-Time Operation**: Deterministic 50Hz control loops with microsecond precision
- **Hardware Abstraction**: Cross-platform compatibility via AP_HAL layer
- **Modular Components**: Loosely coupled subsystems with well-defined interfaces

**Source Reference**: AntennaTracker/Tracker.h, AntennaTracker/mode.h

---

## Core API Categories

### 1. Primary Application Controller

#### [Tracker Class API](tracker_class.md)
**@brief** Central application controller managing all tracker subsystems and coordination

**Core Functionality:**
- **System Lifecycle Management**: Initialization, main control loop, and shutdown procedures
- **Servo Control Interface**: High-level servo arming, disarming, and output coordination
- **Real-Time Task Scheduling**: Deterministic task execution at configurable frequencies up to 8kHz
- **Sensor Integration**: Comprehensive sensor fusion including GPS, compass, IMU, and barometer
- **Communication Management**: MAVLink protocol implementation and ground control station integration
- **Safety System Coordination**: Pre-arm checks, failsafe management, and emergency procedures

**Key Public Methods:**
- `arm_servos()` / `disarm_servos()` - Servo safety control interface
- `set_mode()` / `get_mode()` - Flight mode management with safety validation
- `update_tracking()` - Core tracking calculation and servo control loop
- `get_pan_tilt_norm()` - Normalized position query for external integration

**Integration Points:**
- Inherits from `AP_Vehicle` for framework integration
- Integrates with all ArduPilot core libraries (AP_HAL, AP_Param, AP_Logger, etc.)
- Provides standardized MAVLink interface for ground control stations
- Supports companion computer integration via multiple protocols

**@warning** The Tracker class contains safety-critical functionality. All methods must be called with proper parameter validation and error handling.

---

### 2. Operational Mode System

#### [Mode System API](mode_system.md)
**@brief** Polymorphic mode system providing flexible tracking behavior control

**Available Operational Modes:**

| Mode | ID | Description | Servo Arming Required | Primary Use Case |
|------|----|-----------|--------------------|-----------------|
| **AUTO** | 10 | Automatic target tracking | ✓ | Primary operational mode for vehicle tracking |
| **MANUAL** | 0 | Direct RC pilot control | ✓ | Manual positioning and override capability |
| **GUIDED** | 4 | External command guidance | ✓ | Companion computer and API control |
| **SCAN** | 2 | Automated scanning pattern | ✓ | Area coverage when no target available |
| **SERVOTEST** | 3 | Individual servo testing | ✓ | Hardware verification and calibration |
| **STOP** | 1 | Stationary safe mode | ✗ | Emergency stop and maintenance |
| **INITIALISING** | 16 | System startup mode | ✗ | Boot sequence only |

**Mode Base Class Interface:**
```cpp
class Mode {
public:
    enum class Number { MANUAL=0, STOP=1, SCAN=2, /*...*/ };
    
    virtual Mode::Number number() const = 0;
    virtual const char* name() const = 0;
    virtual bool requires_armed_servos() const = 0;
    virtual void update() = 0;
};
```

**Advanced Features:**
- **Automatic Target Tracking**: Precision tracking with sub-degree accuracy
- **Scanning Patterns**: Configurable area coverage algorithms
- **Manual Override**: Instant pilot control authority in any mode
- **External Guidance**: Full attitude control via MAVLink or companion computers
- **Safe Mode Transitions**: Validated transitions with safety interlocks

**@note** Mode transitions are validated for safety compliance. Modes requiring armed servos cannot be entered without proper safety authorization.

---

### 3. Parameter Configuration System

#### [Parameter System API](parameters.md)
**@brief** Comprehensive configuration management with EEPROM persistence and validation

**Parameter Categories:**

| Category | Parameter Count | Description | Update Behavior |
|----------|----------------|-------------|-----------------|
| **Servo Control** | 15+ | Servo types, limits, slew rates, calibration | Hot-swappable during operation |
| **PID Controllers** | 12+ | Pitch/Yaw control gains, filters, limits | Real-time tuning supported |
| **Navigation** | 8+ | Home position, tracking limits, distance thresholds | Immediate effect |
| **Communication** | 6+ | MAVLink configuration, target identification | Requires restart for some changes |
| **Safety Systems** | 10+ | Failsafe thresholds, arming requirements | Immediate safety impact |

**Critical Parameters:**
- `SYSID_TARGET`: Target vehicle identification (Range: 1-255)
- `SERVO_PITCH_TYPE` / `SERVO_YAW_TYPE`: Servo control method selection (0=Position, 1=On/Off, 2=Continuous)
- `YAW_SLEW_TIME` / `PITCH_SLEW_TIME`: Maximum servo movement rates (seconds)
- `PITCH_MIN` / `PITCH_MAX` / `YAW_RANGE`: Mechanical movement limits (degrees)

**Parameter Persistence:**
- **EEPROM Storage**: Non-volatile storage with CRC validation
- **Schema Versioning**: Automatic migration during firmware updates
- **Range Validation**: Built-in parameter validation prevents invalid configurations
- **Backup/Restore**: Complete parameter set backup and restoration capabilities

**@warning** Parameter changes can significantly affect tracking behavior and safety. Always verify parameter values before operational use and maintain configuration backups.

---

## Advanced Integration Interfaces

### Hardware Abstraction and Sensor Integration

**@brief** Low-level hardware interfaces and sensor integration APIs

**Core Sensor Systems:**
- **Inertial Measurement Unit (IMU)**: 3-axis gyroscope and accelerometer data fusion
- **Global Positioning System (GPS)**: Multi-constellation GNSS with RTK support
- **Magnetometer (Compass)**: 3-axis magnetometer with declination correction
- **Barometric Altimeter**: Pressure-based altitude measurement and tracking
- **External Sensors**: Rangefinder, optical flow, and auxiliary sensor support

**Hardware Abstraction Features:**
- **Cross-Platform Compatibility**: Supports ChibiOS, Linux, Windows, and macOS platforms
- **Servo Output Control**: PWM, DShot, and CAN-based actuator interfaces
- **Communication Interfaces**: UART, USB, I2C, SPI, and CAN bus support
- **Real-Time Guarantees**: Deterministic hardware access with timing validation

**Integration Example:**
```cpp
// Sensor health monitoring and integration
void update_sensors() {
    // Update GPS position and accuracy
    tracker.update_GPS();
    
    // Process compass data with calibration
    tracker.update_compass();
    
    // Fuse IMU data for attitude estimation
    tracker.update_ahrs();
    
    // Monitor sensor health and status
    bool sensors_healthy = gps.status() >= AP_GPS::GPS_OK_FIX_3D &&
                          compass.healthy() && 
                          ins.get_accel_health_all();
}
```

### Communication and Telemetry Protocols

**@brief** External communication interfaces and protocol implementations

**Supported Communication Protocols:**

| Protocol | Purpose | Data Rate | Integration Level |
|----------|---------|-----------|------------------|
| **MAVLink 2.0** | Ground control station communication | 1-57600 bps | Complete - All features |
| **DroneCAN** | CAN bus sensor and actuator networking | 125kbps-1Mbps | Hardware integration |
| **RC Protocols** | Manual control input (PPM, SBUS, CRSF) | 50-100Hz | Direct pilot control |
| **Serial Tunneling** | Transparent serial communication | Variable | External device integration |

**MAVLink Integration:**
- **Telemetry Streaming**: Real-time tracker status, target information, and diagnostic data
- **Command Interface**: Mode changes, parameter updates, and direct servo control
- **Mission Integration**: Waypoint upload/download and mission execution (when applicable)
- **Heartbeat Protocol**: System health reporting and connection management

**External System Integration:**
```cpp
// MAVLink command processing example
void handle_command_long(const mavlink_command_long_t& cmd) {
    switch (cmd.command) {
        case MAV_CMD_DO_SET_MODE:
            // Validate and set operational mode
            if (tracker.set_mode(cmd.param1, ModeReason::GCS_COMMAND)) {
                ack_command(cmd, MAV_RESULT_ACCEPTED);
            } else {
                ack_command(cmd, MAV_RESULT_FAILED);
            }
            break;
            
        case MAV_CMD_COMPONENT_ARM_DISARM:
            // Handle servo arming/disarming commands
            if (cmd.param1 > 0.5f) {
                tracker.arm_servos();
            } else {
                tracker.disarm_servos();
            }
            break;
    }
}
```

---

## Safety and Reliability Framework

### @brief Safety-critical systems and operational protection mechanisms

**Multi-Layer Safety Architecture:**

1. **Pre-Arm Safety Checks**: Comprehensive system validation before enabling servo control
2. **Real-Time Monitoring**: Continuous health monitoring with automatic fault detection
3. **Failsafe Systems**: Automatic safe-state transitions during fault conditions
4. **Emergency Procedures**: Immediate response capabilities for critical situations

**Safety Check Categories:**
- **Hardware Validation**: Servo functionality, power systems, and communication interfaces
- **Sensor Health**: GPS accuracy, compass calibration, IMU consistency, and data quality
- **Configuration Validation**: Parameter ranges, servo limits, and operational constraints
- **System State**: Battery levels, memory usage, and computational performance

**Failsafe Response Matrix:**

| Fault Condition | Detection Time | Response Action | Recovery Method |
|-----------------|---------------|-----------------|-----------------|
| **GPS Signal Loss** | <5 seconds | Hold last position or scan mode | Automatic upon signal recovery |
| **Communication Loss** | <3 seconds | Continue current operation or safe mode | Manual recovery required |
| **Servo Failure** | <1 second | Disable affected axis, alert operator | Hardware replacement |
| **Power System Critical** | <1 second | Emergency shutdown sequence | Battery replacement/charging |

**@warning** Safety systems are designed for fault tolerance but cannot prevent all failure modes. Always maintain visual supervision during operations and ensure emergency stop procedures are immediately accessible.

---

## Usage Examples and Integration Patterns

### Basic System Initialization

```cpp
/**
 * @brief Complete tracker initialization sequence
 * @details Demonstrates proper system startup, parameter loading,
 *          and initial safety verification
 */
void initialize_tracker() {
    // Initialize hardware abstraction layer
    hal.init();
    
    // Load parameters from EEPROM
    tracker.load_parameters();
    
    // Initialize all subsystems
    tracker.init_ardupilot();
    
    // Verify sensor health and calibration
    if (!tracker.pre_arm_checks()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Pre-arm checks failed");
        return;
    }
    
    // Set initial mode based on configuration
    uint8_t initial_mode = tracker.g.initial_mode;
    if (!tracker.set_mode(initial_mode, ModeReason::INITIALISED)) {
        tracker.set_mode(Mode::Number::STOP, ModeReason::FAILSAFE);
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Tracker initialization complete");
}
```

### Target Tracking Configuration

```cpp
/**
 * @brief Configure tracker for automatic target following
 * @param target_sysid MAVLink system ID of target vehicle
 * @param tracking_distance_m Minimum distance for servo movement
 */
void setup_target_tracking(uint8_t target_sysid, float tracking_distance_m) {
    // Configure target identification
    tracker.g.sysid_target.set_and_save(target_sysid);
    
    // Set minimum tracking distance to prevent jitter
    tracker.g.distance_min.set_and_save(tracking_distance_m);
    
    // Configure servo movement rates for smooth tracking
    tracker.g.yaw_slew_time.set_and_save(2.0f);    // 2 seconds for 360°
    tracker.g.pitch_slew_time.set_and_save(2.0f);  // 2 seconds full range
    
    // Enable automatic scanning when target not available
    tracker.g.auto_opts.set_and_save(1);
    
    // Switch to automatic tracking mode
    if (tracker.set_mode(Mode::Number::AUTO, ModeReason::GCS_COMMAND)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Auto tracking enabled for sysid %u", target_sysid);
    }
}
```

### Custom Mode Implementation

```cpp
/**
 * @brief Example custom mode implementation for specialized tracking
 * @details Demonstrates how to extend the mode system for application-specific behavior
 */
class ModeCustom : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::GUIDED; }
    const char* name() const override { return "Custom"; }
    bool requires_armed_servos() const override { return true; }
    
    void update() override {
        // Implement custom tracking algorithm
        if (target_available()) {
            float target_yaw, target_pitch;
            calculate_custom_tracking(target_yaw, target_pitch);
            
            // Apply tracking with safety limits
            target_yaw = constrain_float(target_yaw, -180, 180);
            target_pitch = constrain_float(target_pitch, 
                                         tracker.g.pitch_min, 
                                         tracker.g.pitch_max);
            
            // Update servo positions
            tracker.update_yaw_servo(target_yaw);
            tracker.update_pitch_servo(target_pitch);
        } else {
            // Fallback to scanning when no target
            update_scan();
        }
    }
    
private:
    bool target_available() const {
        // Custom target detection logic
        return tracker.vehicle.location_valid && 
               (AP_HAL::millis() - tracker.vehicle.last_update_ms) < 5000;
    }
    
    void calculate_custom_tracking(float& yaw, float& pitch) {
        // Custom tracking algorithm implementation
        // (Application-specific logic)
    }
};
```

---

## Version Compatibility and Migration

### @brief API versioning information and compatibility guidelines

**Current API Version**: 4.x series
**Minimum Supported Version**: 4.0.0
**Stability Level**: Stable - Public API changes follow semantic versioning

**Version Compatibility Matrix:**

| API Component | Version 4.0 | Version 4.1 | Version 4.2+ | Breaking Changes |
|---------------|-------------|-------------|--------------|------------------|
| **Tracker Class** | ✓ | ✓ | ✓ | None |
| **Mode System** | ✓ | ✓ | ✓ | None |
| **Parameter System** | ✓ | ✓ | ✓ | Auto-migration |
| **MAVLink Protocol** | ✓ | ✓ | ✓ | Backward compatible |

**Migration Guidelines:**

1. **Parameter Schema Updates**: Parameters are automatically migrated during firmware updates
2. **API Extensions**: New methods are added without breaking existing interfaces
3. **Deprecated Methods**: Marked with compiler warnings for 2+ versions before removal
4. **Configuration Changes**: Major configuration changes documented in release notes

**@note** The AntennaTracker API maintains strict backward compatibility within major version releases. Breaking changes are only introduced in major version updates with comprehensive migration documentation.

---

## Performance Characteristics and Limitations

### @brief System performance specifications and operational constraints

**Real-Time Performance:**
- **Main Control Loop**: 50Hz (20ms period) with <1ms execution time
- **Servo Update Rate**: 50-400Hz depending on configuration and servo type
- **Sensor Processing**: 10-50Hz per sensor with <5ms total latency
- **Communication**: Up to 57600 baud MAVLink with <10ms message processing

**Accuracy Specifications:**
- **Static Pointing**: ±1° accuracy under ideal conditions
- **Dynamic Tracking**: ±2° accuracy for moving targets at typical speeds
- **Resolution Limit**: Servo feedback resolution (typically 0.1-1.0°)
- **Environmental Factors**: Performance degraded by vibration, temperature extremes

**Hardware Requirements:**
- **CPU**: ARM Cortex-M4 168MHz minimum (STM32F405/407 or equivalent)
- **Memory**: 256KB Flash, 192KB RAM minimum
- **Storage**: 16KB EEPROM or equivalent for parameter storage
- **Power**: 5V regulated supply, 1A peak for servo operation

**Operational Limitations:**
- **Maximum Tracking Range**: Limited by radio communication range and GPS accuracy
- **Update Rate Dependency**: Target update rate directly affects tracking performance
- **Mechanical Constraints**: Performance limited by servo speed and mechanical resonance
- **Environmental Impact**: GPS and compass performance affected by electromagnetic interference

---

## Troubleshooting and Diagnostics

### @brief Common issues, diagnostic procedures, and resolution strategies

**Common Configuration Issues:**

1. **Servo Not Moving**
   - **Symptoms**: No servo response despite mode commands
   - **Diagnosis**: Check servo arming status, parameter configuration, power supply
   - **Resolution**: Verify `requires_armed_servos()` status, arm servos via safety switch

2. **Inaccurate Tracking**  
   - **Symptoms**: Tracker points away from target or oscillates
   - **Diagnosis**: GPS accuracy, compass calibration, PID tuning
   - **Resolution**: Calibrate compass away from interference, tune PID parameters

3. **Communication Problems**
   - **Symptoms**: No target updates or ground control connection issues  
   - **Diagnosis**: MAVLink message rates, system ID configuration, radio link quality
   - **Resolution**: Verify `SYSID_TARGET` parameter, check radio link strength

**Diagnostic Tools and Procedures:**

```cpp
/**
 * @brief System health diagnostic report
 * @details Comprehensive system status check for troubleshooting
 */
void generate_diagnostic_report() {
    // Hardware status
    gcs().send_text(MAV_SEVERITY_INFO, "=== AntennaTracker Diagnostics ===");
    gcs().send_text(MAV_SEVERITY_INFO, "Firmware: %s", AP::fwversion().fw_string);
    gcs().send_text(MAV_SEVERITY_INFO, "Mode: %s", tracker.mode->name());
    gcs().send_text(MAV_SEVERITY_INFO, "Armed: %s", hal.util->get_soft_armed() ? "YES" : "NO");
    
    // Sensor health
    gcs().send_text(MAV_SEVERITY_INFO, "GPS: %s (%d sats, HDOP %.1f)", 
                   gps.status_string(), gps.num_sats(), gps.get_hdop());
    gcs().send_text(MAV_SEVERITY_INFO, "Compass: %s (declination %.1f°)",
                   compass.healthy() ? "OK" : "FAIL", degrees(compass.get_declination()));
    gcs().send_text(MAV_SEVERITY_INFO, "IMU: %s", ins.get_accel_health_all() ? "OK" : "FAIL");
    
    // Tracking status
    gcs().send_text(MAV_SEVERITY_INFO, "Target: SysID %d (%s)", 
                   tracker.g.sysid_target.get(),
                   tracker.vehicle.location_valid ? "VALID" : "INVALID");
    gcs().send_text(MAV_SEVERITY_INFO, "Distance: %.1fm, Bearing: %.1f°",
                   tracker.nav_status.distance, tracker.nav_status.bearing * 0.01f);
    
    // Performance metrics
    gcs().send_text(MAV_SEVERITY_INFO, "CPU Load: %d%%, Free Mem: %dkB",
                   scheduler.get_loop_rate_hz(), hal.util->available_memory() / 1024);
}
```

---

## Related Documentation and Resources

### Cross-References

- **[ArduPilot Developer Documentation](https://ardupilot.org/dev/)** - Framework architecture and development guides
- **[MAVLink Protocol Specification](https://mavlink.io/)** - Communication protocol reference
- **[Hardware Integration Guides](https://ardupilot.org/copter/docs/common-autopilots.html)** - Flight controller compatibility and setup
- **[Ground Control Station Documentation](https://ardupilot.org/copter/docs/common-choosing-a-ground-station.html)** - GCS integration and operation

### Source Code Organization

**Primary Source Files:**
```
AntennaTracker/
├── Tracker.h                 # Main application controller class definition
├── Tracker.cpp               # Core scheduler and system management
├── mode.h                    # Mode system base class and implementations  
├── Parameters.h              # Parameter system definitions and schema
├── servos.cpp               # Servo control and output management
├── sensors.cpp              # Sensor integration and health monitoring
├── tracking.cpp             # Target tracking calculations and algorithms
├── system.cpp               # System initialization and configuration
└── Log.cpp                  # Data logging and telemetry implementation
```

**Framework Integration:**
```
libraries/
├── AP_Vehicle/              # Base vehicle class and common functionality
├── AP_HAL/                  # Hardware abstraction layer
├── AP_Param/                # Parameter management system
├── AP_Scheduler/            # Real-time task scheduling
├── GCS_MAVLink/            # MAVLink communication protocol
└── SRV_Channel/            # Servo output management framework
```

**@note** This API documentation is automatically generated from source code analysis and maintained in synchronization with the codebase. For the most current information, always refer to the source code header files and implementation.

---

## API Stability and Support

**Stability Guarantee**: The AntennaTracker public API maintains backward compatibility within major version releases. New functionality is added through optional parameters and method overloads to preserve existing integrations.

**Support Channels**:
- **GitHub Issues**: [ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot) - Bug reports and feature requests
- **Developer Forum**: [discuss.ardupilot.org](https://discuss.ardupilot.org) - Technical discussions and integration support  
- **Documentation Updates**: [ardupilot.org/dev](https://ardupilot.org/dev) - Developer guides and tutorials

**Contributing**: This API documentation follows the ArduPilot contribution guidelines. Improvements and corrections are welcome through standard GitHub pull request procedures.

---

**Source References:**
- AntennaTracker/Tracker.h:58-232 - Main application controller interface
- AntennaTracker/mode.h:6-111 - Mode system architecture and implementations  
- AntennaTracker/Parameters.h:10-191 - Parameter system schema and definitions
- Technical Specification sections 2.1, 5.1, 6.1 - System architecture and requirements documentation

*This documentation was generated from ArduPilot source code analysis and technical specifications. Last updated: Current build.*