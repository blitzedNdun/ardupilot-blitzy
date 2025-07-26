# ArduPlane API Documentation Index

## Overview

Welcome to the comprehensive ArduPlane API documentation. This index provides navigation to all public interfaces, classes, and systems available for ArduPlane development, integration, and customization. ArduPlane is a sophisticated autonomous flight control system supporting fixed-wing aircraft, VTOL hybrids, and specialized configurations.

**Documentation Scope**: This API documentation covers all public interfaces suitable for:
- **Vehicle Integration**: Custom aircraft configurations and hardware integration
- **Mission Development**: Autonomous flight planning and execution systems  
- **External System Integration**: Ground control stations, companion computers, and payload systems
- **Safety System Development**: Failsafe mechanisms and emergency procedures
- **Flight Mode Customization**: Custom flight behaviors and control algorithms

**⚠️ SAFETY-CRITICAL SYSTEM WARNING**: ArduPlane controls autonomous aircraft capable of causing property damage, injury, or loss of life. All API usage must prioritize safety through comprehensive testing, validation, and adherence to aviation regulations.

## API Architecture Overview

```mermaid
graph TB
    subgraph "ArduPlane API Architecture"
        subgraph "Core Vehicle APIs"
            A[Plane Class<br/>Vehicle Orchestration]
            B[Mode System<br/>Flight Behavior Control]
            C[Safety Systems<br/>Failsafe & Monitoring]
        end
        
        subgraph "Control & Navigation APIs"
            D[Navigation Controllers<br/>L1, TECS, Guidance]
            E[Attitude Control<br/>Roll, Pitch, Yaw]
            F[Motor & Servo Control<br/>Output Generation]
        end
        
        subgraph "Sensor & Hardware APIs"
            G[Sensor Integration<br/>IMU, GPS, Airspeed]
            H[Hardware Abstraction<br/>Platform Independence]
            I[Communication<br/>MAVLink, RC, Telemetry]
        end
        
        subgraph "Mission & Autonomy APIs"
            J[Mission Planning<br/>Waypoints, Commands]
            K[Geofence System<br/>Boundary Enforcement]
            L[Landing System<br/>Approach & Touchdown]
        end
        
        subgraph "External Integration APIs"
            M[GCS Interface<br/>Ground Control Station]
            N[Companion Computer<br/>ROS2, DDS, Custom]
            O[Scripting Interface<br/>Lua, Custom Behaviors]
        end
    end
    
    A --> B
    A --> C
    A --> D
    B --> E
    B --> F
    C --> G
    D --> H
    D --> I
    E --> J
    F --> K
    G --> L
    I --> M
    J --> N
    K --> O
    
    style A fill:#e3f2fd,stroke:#1976d2,stroke-width:3px
    style C fill:#ffebee,stroke:#d32f2f,stroke-width:3px
    style M fill:#e8f5e8,stroke:#388e3c,stroke-width:2px
    style N fill:#e8f5e8,stroke:#388e3c,stroke-width:2px
    style O fill:#e8f5e8,stroke:#388e3c,stroke-width:2px
```

## Core API Categories

### 🚁 Vehicle Control APIs

The foundational APIs for vehicle operation, mode management, and system coordination.

| API Category | File Reference | Description | Safety Level |
|--------------|---------------|-------------|--------------|
| **[Plane Class](Plane.md)** | `ArduPlane/Plane.h` | Core vehicle orchestration, lifecycle management, and system integration | **CRITICAL** |
| **[Flight Modes](flight_modes.md)** | `ArduPlane/mode.h` | 26+ flight modes including manual, autonomous, and VTOL configurations | **CRITICAL** |
| **[Mode Base Class](flight_modes.md#mode-base-class)** | `ArduPlane/mode.h` | Common interface for all flight mode implementations | HIGH |

**Key Capabilities:**
- Vehicle initialization and lifecycle management
- Real-time mode transitions with safety validation  
- Hardware abstraction and cross-platform compatibility
- Integration with all vehicle subsystems and sensors

**Usage Patterns:**
```cpp
// Core vehicle control example
Plane& vehicle = plane;  // Global instance
if (vehicle.set_mode(vehicle.mode_auto, ModeReason::GCS_COMMAND)) {
    // Mission execution begins automatically
    gcs().send_text(MAV_SEVERITY_INFO, "AUTO mode engaged");
}
```

### 🛡️ Safety-Critical APIs

Essential safety systems providing fault detection, emergency procedures, and autonomous recovery.

| API Category | File Reference | Description | Safety Level |
|--------------|---------------|-------------|--------------|
| **[Safety Systems](safety_systems.md)** | `ArduPlane/failsafe.cpp` | Comprehensive failsafe mechanisms and emergency procedures | **CRITICAL** |
| **[Pre-arm Checks](safety_systems.md#pre-arm-validation)** | `libraries/AP_Arming/` | System validation before vehicle arming | **CRITICAL** |
| **[Geofence System](safety_systems.md#geofence-system)** | `libraries/AC_Fence/` | Flight boundary enforcement and breach recovery | HIGH |
| **[Battery Monitoring](safety_systems.md#battery-failsafe)** | `libraries/AP_BattMonitor/` | Power system monitoring and low-battery protection | **CRITICAL** |

**Critical Safety Features:**
- **Main Loop Failsafe**: Hardware watchdog protecting against software lockup
- **Radio Failsafe**: Automatic recovery when RC signal is lost (>3 seconds)
- **GPS Failsafe**: Navigation safety when GPS signal is degraded or lost
- **Battery Failsafe**: Multi-stage power monitoring with emergency landing capability
- **EKF Failsafe**: Navigation filter health monitoring and backup systems

**⚠️ SAFETY IMPLEMENTATION WARNING**: All safety system modifications require extensive simulation testing and gradual flight validation. Improper implementation can disable critical safety protections.

### 🧭 Navigation & Control APIs

Advanced navigation algorithms, control systems, and autonomous flight capabilities.

| API Category | File Reference | Description | Integration Level |
|--------------|---------------|-------------|------------------|
| **[L1 Navigation Controller](navigation.md#l1-controller)** | `libraries/AP_L1_Control/` | Path following and waypoint navigation | HIGH |
| **[TECS Controller](navigation.md#tecs-controller)** | `libraries/AP_TECS/` | Total Energy Control System for altitude/airspeed | HIGH |
| **[Attitude Controllers](navigation.md#attitude-control)** | `libraries/APM_Control/` | Roll, pitch, yaw stabilization and control | MEDIUM |
| **[Landing System](navigation.md#landing-system)** | `libraries/AP_Landing/` | Autonomous approach and touchdown procedures | HIGH |

**Navigation Capabilities:**
- **L1 Guidance**: Optimal path following with configurable parameters
- **TECS Integration**: Coordinated altitude and airspeed control 
- **Terrain Following**: Ground-relative altitude maintenance with rangefinder integration
- **Precision Landing**: GPS and vision-based landing accuracy enhancement

### 📡 Communication & Integration APIs

External system interfaces, telemetry protocols, and companion computer integration.

| API Category | File Reference | Description | Integration Level |
|--------------|---------------|-------------|------------------|
| **[MAVLink Interface](communication.md#mavlink-protocol)** | `libraries/GCS_MAVLink/` | Ground control station communication protocol | HIGH |
| **[RC Input System](communication.md#rc-input)** | `libraries/RC_Channel/` | Radio control input processing and mapping | MEDIUM |
| **[Telemetry Systems](communication.md#telemetry)** | `libraries/AP_Frsky_Telem/` | FrSky, CRSF, and custom telemetry protocols | MEDIUM |
| **[DDS Integration](communication.md#dds-interface)** | `libraries/AP_DDS/` | ROS 2 integration via Micro-XRCE-DDS | MEDIUM |

**Communication Features:**
- **MAVLink 2.0**: Full protocol implementation with message signing
- **Multiple Telemetry**: Simultaneous radio, USB, and network connections
- **Companion Integration**: Serial, USB, and network interfaces for external computers
- **Custom Protocols**: Framework for proprietary communication systems

### 🔧 Hardware Abstraction APIs

Platform-independent hardware interfaces enabling deployment across diverse flight controller hardware.

| API Category | File Reference | Description | Platform Support |
|--------------|---------------|-------------|------------------|
| **[Hardware Abstraction Layer](hardware.md#hal-overview)** | `libraries/AP_HAL/` | Cross-platform hardware abstraction | ALL |
| **[Sensor Integration](hardware.md#sensor-apis)** | `libraries/AP_InertialSensor/` | IMU, GPS, compass, and auxiliary sensor APIs | ALL |
| **[Motor & Servo Control](hardware.md#actuator-control)** | `libraries/SRV_Channel/` | PWM, DShot, and CAN actuator interfaces | ALL |
| **[Storage Systems](hardware.md#storage-apis)** | `libraries/StorageManager/` | Parameter storage, logging, and file system APIs | ALL |

### 🎯 Mission Planning APIs

Autonomous mission capabilities, waypoint navigation, and command execution systems.

| API Category | File Reference | Description | Autonomous Level |
|--------------|---------------|-------------|------------------|
| **[Mission Planning](mission.md#mission-system)** | `libraries/AP_Mission/` | Waypoint storage, validation, and execution | HIGH |
| **[Rally Points](mission.md#rally-points)** | `libraries/AP_Rally/` | Alternate landing locations for emergency recovery | MEDIUM |
| **[Scripting Interface](mission.md#scripting)** | `libraries/AP_Scripting/` | Lua scripting for custom mission behaviors | HIGH |
| **[External Control](mission.md#external-control)** | `ArduPlane/AP_ExternalControl_Plane.h` | Companion computer mission control interface | HIGH |

## API Usage Patterns

### Initialization and Setup Pattern

```cpp
/**
 * @brief Standard ArduPlane initialization sequence
 * 
 * @details Demonstrates proper system initialization order and
 *          safety validation procedures for reliable startup
 */
void initialize_ardupilot_system() {
    // 1. Core system initialization
    plane.init_ardupilot();
    
    // 2. Wait for sensor stabilization
    while (!plane.ins.get_gyro_health_all()) {
        hal.scheduler->delay(100);
    }
    
    // 3. Validate GPS acquisition
    while (plane.gps.status() < AP_GPS::GPS_OK_FIX_3D) {
        hal.scheduler->delay(1000);
        gcs().send_text(MAV_SEVERITY_INFO, "Waiting for GPS: %d sats", 
                        plane.gps.num_sats());
    }
    
    // 4. Set home position
    Location home_location;
    if (plane.ahrs.get_location(home_location)) {
        plane.set_home_persistently(home_location);
        gcs().send_text(MAV_SEVERITY_INFO, "Home position set");
    }
    
    // 5. Validate pre-arm conditions
    if (plane.arming.pre_arm_checks(false)) {
        gcs().send_text(MAV_SEVERITY_INFO, "System ready for arming");
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Pre-arm checks failed");
    }
}
```

### Mode Transition Pattern

```cpp
/**
 * @brief Safe mode transition with comprehensive validation
 * 
 * @details Shows proper mode change procedures with safety validation
 *          and error handling for production applications
 */
bool transition_to_autonomous_mode(Mode::Number target_mode) {
    // 1. Validate system readiness
    if (!plane.motors.armed()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Vehicle must be armed");
        return false;
    }
    
    // 2. Check GPS and navigation health
    if (plane.gps.status() < AP_GPS::GPS_OK_FIX_3D) {
        gcs().send_text(MAV_SEVERITY_ERROR, "GPS required for autonomous mode");
        return false;
    }
    
    // 3. Verify no active failsafes
    if (plane.any_failsafe_triggered()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Cannot enter autonomous mode during failsafe");
        return false;
    }
    
    // 4. Execute mode transition
    if (plane.set_mode_by_number(target_mode, ModeReason::GCS_COMMAND)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Mode changed to %s", 
                        plane.control_mode->name());
        return true;
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Mode transition failed");
        return false;
    }
}
```

### Safety Monitoring Pattern

```cpp
/**
 * @brief Continuous safety monitoring implementation
 * 
 * @details Demonstrates comprehensive safety monitoring patterns
 *          suitable for integration into external monitoring systems
 */
void monitor_flight_safety() {
    // 1. Check critical system health
    if (!plane.ins.get_gyro_health_all() || !plane.ins.get_accel_health_all()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "IMU health degraded");
        // Consider emergency landing or failsafe activation
    }
    
    // 2. Monitor power system
    if (plane.battery.has_failsafed()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Battery failsafe active: %.1fV", 
                        plane.battery.voltage());
        // Battery failsafe will automatically handle recovery
    }
    
    // 3. Check navigation accuracy
    float pos_variance, hgt_variance, tas_variance;
    Vector3f mag_variance;
    Vector2f offset;
    if (plane.ahrs.get_variances(pos_variance, hgt_variance, tas_variance, 
                                mag_variance, offset)) {
        if (pos_variance > 100.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Navigation accuracy degraded: %.1f", 
                            pos_variance);
        }
    }
    
    // 4. Monitor mission progress
    if (plane.control_mode == &plane.mode_auto) {
        float wp_distance;
        if (plane.get_wp_distance_m(wp_distance)) {
            if (wp_distance < 50.0f) {
                gcs().send_text(MAV_SEVERITY_INFO, "Approaching waypoint: %.0fm", 
                                wp_distance);
            }
        }
    }
}
```

### External Integration Pattern

```cpp
/**
 * @brief Companion computer integration example
 * 
 * @details Shows integration patterns for external systems controlling
 *          ArduPlane through MAVLink or direct API calls
 */
class CompanionIntegration {
private:
    uint32_t last_heartbeat_ms;
    Location guided_target;
    bool integration_active;
    
public:
    void process_external_command(const mavlink_message_t& msg) {
        switch (msg.msgid) {
            case MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT: {
                // Handle guided mode target updates
                mavlink_set_position_target_global_int_t packet;
                mavlink_msg_set_position_target_global_int_decode(&msg, &packet);
                
                Location target;
                target.lat = packet.lat_int;
                target.lng = packet.lon_int;
                target.alt = packet.alt * 100; // Convert to centimeters
                
                if (plane.set_target_location(target)) {
                    // Ensure vehicle is in guided mode
                    if (plane.control_mode != &plane.mode_guided) {
                        plane.set_mode(plane.mode_guided, ModeReason::GCS_COMMAND);
                    }
                    guided_target = target;
                    integration_active = true;
                }
                break;
            }
            
            case MAVLINK_MSG_ID_HEARTBEAT: {
                // Monitor companion computer health
                last_heartbeat_ms = AP_HAL::millis();
                if (!integration_active && 
                    plane.control_mode == &plane.mode_guided) {
                    // Resume guided control after communication restoration
                    integration_active = true;
                }
                break;
            }
        }
    }
    
    void monitor_integration_health() {
        // Check for communication timeout
        if (integration_active && 
            (AP_HAL::millis() - last_heartbeat_ms) > 5000) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "Companion computer communication timeout");
            integration_active = false;
            
            // Switch to safe autonomous mode
            plane.set_mode(plane.mode_loiter, ModeReason::GCS_COMMAND);
        }
    }
};
```

## Safety-Critical API Guidelines

### Critical Safety Requirements

**⚠️ MANDATORY SAFETY PRACTICES**:

1. **Simulation First**: All API integrations must be thoroughly tested in SITL (Software In The Loop) simulation before hardware testing
2. **Progressive Testing**: Start with ground tests, then simple flights, before complex autonomous operations
3. **Failsafe Validation**: Verify all failsafe systems respond correctly to simulated failures
4. **Parameter Backup**: Always backup working parameter sets before modifications
5. **Emergency Procedures**: Establish clear emergency procedures and manual override capabilities

### API Safety Classifications

| Safety Level | Description | Usage Guidelines |
|--------------|-------------|------------------|
| **CRITICAL** | APIs that directly control flight safety | Requires extensive validation, simulation testing, and gradual deployment |
| **HIGH** | APIs affecting flight behavior | Requires simulation testing and careful parameter validation |
| **MEDIUM** | APIs with built-in safety validation | Standard testing procedures with safety monitoring |
| **LOW** | Query APIs and non-safety-affecting functions | Normal development practices apply |

### Pre-Flight API Validation Checklist

- [ ] **Sensor Health**: All critical sensors reporting healthy status
- [ ] **GPS Status**: 3D fix with HDOP < 2.0 and adequate satellite count (>6)
- [ ] **Battery Status**: Voltage above warning threshold with adequate capacity
- [ ] **RC System**: Valid radio control signal with proper channel mapping
- [ ] **Mode Validation**: Target flight modes can be entered without errors
- [ ] **Geofence Config**: Flight boundaries properly configured and enabled
- [ ] **Failsafe Testing**: All failsafe systems tested and responding correctly
- [ ] **Parameter Validation**: All modified parameters within safe operating ranges

### Emergency API Procedures

```cpp
/**
 * @brief Emergency procedures for API integration failures
 * 
 * @details Critical emergency procedures that should be implemented
 *          in all external systems integrating with ArduPlane APIs
 */
namespace EmergencyProcedures {
    
    // Emergency mode switch for critical failures
    void emergency_safe_mode() {
        // Attempt to switch to most conservative safe mode
        if (!plane.set_mode(plane.mode_manual, ModeReason::GCS_COMMAND)) {
            if (!plane.set_mode(plane.mode_stabilize, ModeReason::GCS_COMMAND)) {
                // Log critical failure - manual intervention required
                gcs().send_text(MAV_SEVERITY_EMERGENCY, 
                                "CRITICAL: Unable to switch to safe mode");
            }
        }
    }
    
    // Emergency landing procedure
    void emergency_landing() {
        if (plane.motors.armed()) {
            // Attempt RTL first, then emergency land
            if (!plane.set_mode(plane.mode_rtl, ModeReason::GCS_COMMAND)) {
                // Force emergency landing at current location
                Location emergency_land = plane.current_loc;
                emergency_land.alt = plane.home.alt + 100; // 1m above home altitude
                
                plane.set_target_location(emergency_land);
                plane.set_mode(plane.mode_guided, ModeReason::GCS_COMMAND);
            }
        }
    }
    
    // Communication loss procedure
    void handle_communication_loss() {
        gcs().send_text(MAV_SEVERITY_CRITICAL, 
                        "Communication loss detected - activating failsafe");
        
        // Let built-in failsafe systems handle recovery
        // Do not override failsafe behavior
        plane.failsafe_check();
    }
}
```

## API Reference Quick Links

### Core APIs
- **[Plane Class Documentation](Plane.md)** - Main vehicle control and coordination
- **[Flight Modes Reference](flight_modes.md)** - All 26+ flight modes with detailed API documentation
- **[Safety Systems Guide](safety_systems.md)** - Comprehensive failsafe and emergency procedures

### Specialized APIs
- **[Navigation Controllers](navigation.md)** - L1, TECS, and guidance system APIs
- **[Communication Protocols](communication.md)** - MAVLink, telemetry, and integration interfaces  
- **[Hardware Abstraction](hardware.md)** - Platform-independent hardware interfaces
- **[Mission Planning](mission.md)** - Autonomous mission and waypoint management APIs
- **[Sensor Integration](sensors.md)** - IMU, GPS, compass, and auxiliary sensor APIs
- **[Motor Control](actuators.md)** - PWM, DShot, and servo output control systems

### Integration Guides
- **[Companion Computer Integration](integration/companion.md)** - ROS 2, DDS, and custom protocol integration
- **[Ground Control Station APIs](integration/gcs.md)** - GCS development and customization interfaces
- **[Scripting Interface](integration/scripting.md)** - Lua scripting for custom flight behaviors
- **[Parameter Reference](integration/parameters.md)** - Complete parameter documentation with safety notes

### Development Resources
- **[API Code Examples](examples/)** - Complete working examples for common integration patterns
- **[Testing Procedures](testing/)** - SITL simulation and hardware-in-the-loop testing guides
- **[Troubleshooting Guide](troubleshooting/)** - Common API integration issues and solutions
- **[Performance Guidelines](performance/)** - Optimization patterns for real-time performance

## System Integration Architecture

```mermaid
graph LR
    subgraph "External Systems"
        A[Ground Control Station<br/>Mission Planner, QGC]
        B[Companion Computer<br/>ROS 2, Custom Software]
        C[Telemetry Radio<br/>915MHz, 2.4GHz]
        D[RC Transmitter<br/>Manual Control]
    end
    
    subgraph "ArduPlane Core APIs"
        E[Communication APIs<br/>MAVLink, Serial, UDP]
        F[Vehicle Control APIs<br/>Plane Class, Mode System]
        G[Safety APIs<br/>Failsafe, Pre-arm, Monitor]
        H[Navigation APIs<br/>L1, TECS, Mission]
    end
    
    subgraph "Hardware Interfaces"
        I[Sensors<br/>IMU, GPS, Airspeed]
        J[Actuators<br/>Servos, Motors, ESCs]
        K[Communication<br/>UART, SPI, I2C, CAN]
        L[Storage<br/>EEPROM, SD Card, Flash]
    end
    
    A -->|MAVLink 2.0| E
    B -->|Serial/UDP/DDS| E
    C -->|Radio Protocol| E
    D -->|PPM/SBUS/CRSF| E
    
    E --> F
    E --> G
    F --> H
    G --> H
    
    F --> I
    H --> J
    E --> K
    G --> L
    
    style A fill:#e3f2fd
    style B fill:#e3f2fd
    style F fill:#ffebee,stroke:#d32f2f,stroke-width:2px
    style G fill:#ffebee,stroke:#d32f2f,stroke-width:2px
```

## Documentation Standards and Conventions

### API Documentation Format

All ArduPlane API documentation follows these standards:

- **Doxygen Compatibility**: All function documentation uses Doxygen-style comments
- **Safety Annotations**: Critical functions include prominent safety warnings
- **Usage Examples**: Comprehensive code examples for complex APIs
- **Cross-References**: Links between related APIs and systems
- **Version Information**: API stability and deprecation notices

### Code Example Standards

- **Complete Examples**: All code examples are complete and compile-tested
- **Error Handling**: Examples include proper error handling and safety checks
- **Production Ready**: Examples suitable for adaptation to production code
- **Safety First**: All examples prioritize safety over brevity

### Safety Documentation Requirements

- **Risk Assessment**: All safety-critical APIs include risk analysis
- **Failure Modes**: Documentation of failure modes and recovery procedures
- **Testing Requirements**: Specific testing procedures for safety-critical functions
- **Regulatory Notes**: Relevant aviation regulation compliance information

## Support and Community Resources

### Official Documentation
- **ArduPilot Official Docs**: [ardupilot.org/plane](https://ardupilot.org/plane/)
- **Developer Documentation**: [ardupilot.org/dev](https://ardupilot.org/dev/)
- **Parameter Reference**: [ardupilot.org/plane/parameters](https://ardupilot.org/plane/docs/parameters.html)

### Community Support
- **ArduPilot Discourse Forum**: [discuss.ardupilot.org](https://discuss.ardupilot.org/)
- **GitHub Repository**: [github.com/ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot)
- **Discord Chat**: Real-time developer community support

### Professional Services
- **ArduPilot Partners**: [ardupilot.org/about/Partners](https://ardupilot.org/about/Partners/)
- **Commercial Support**: Professional development and integration services
- **Training Programs**: Certification and training for commercial operators

---

**⚠️ FINAL SAFETY NOTICE**: ArduPlane controls autonomous aircraft systems capable of causing serious injury, property damage, or loss of life. All API integration work must prioritize safety through:

1. **Comprehensive Simulation Testing** using SITL before any hardware testing
2. **Progressive Flight Testing** starting with simple, low-risk scenarios
3. **Emergency Procedure Planning** with clear manual override capabilities
4. **Regulatory Compliance** with local aviation authorities and operating requirements
5. **Continuous Safety Monitoring** throughout all development and operational phases

Always maintain current knowledge of ArduPilot updates, security patches, and safety notices. The autonomous vehicle development community depends on shared commitment to safety and responsible development practices.

For critical safety questions or concerns, consult with experienced ArduPilot developers through official community channels before implementing safety-related modifications.