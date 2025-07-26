# ArduSub API Reference Documentation

## Overview

**ArduSub** is a comprehensive autonomous underwater vehicle (AUV) and remotely operated vehicle (ROV) control system providing advanced 6-DOF control algorithms optimized for submarine operations. This API documentation provides complete reference material for all public interfaces, classes, and methods within the ArduSub submarine autopilot system.

ArduSub implements sophisticated underwater navigation, depth control, and autonomous mission execution capabilities, supporting operations ranging from simple manual control to complex autonomous behaviors. The system provides real-time control at configurable rates up to 400Hz for precise underwater vehicle control and stability.

**Key Capabilities:**
- **6-DOF Control**: Complete six degrees of freedom control for complex underwater maneuvers
- **Advanced Navigation**: GPS surface navigation with underwater dead reckoning and inertial navigation
- **Depth Control**: Precise depth holding using pressure sensors and altitude control algorithms
- **Mission Autonomy**: Waypoint-based mission execution with conditional commands and looping
- **Safety Systems**: Comprehensive failsafe mechanisms including leak detection, battery monitoring, and pilot input validation
- **Multi-Mode Operation**: Support for manual, stabilized, and fully autonomous flight modes

## ArduSub System Architecture

### Class Hierarchy Overview

```mermaid
classDiagram
    class AP_Vehicle {
        <<abstract>>
        +init_ardupilot()
        +update()
        +set_mode()
        +get_mode()
    }
    
    class Sub {
        -Parameters g
        -ParametersG2 g2
        -AP_Motors6DOF motors
        -AC_AttitudeControl_Sub attitude_control
        -AC_PosControl pos_control
        -AP_InertialNav inertial_nav
        -failsafe_struct failsafe
        +Sub()
        +init_ardupilot()
        +update()
        +set_mode()
        +get_pilot_desired_climb_rate()
        +failsafe_sensors_check()
        +any_failsafe_triggered()
    }
    
    class Mode {
        <<abstract>>
        +init()
        +run()
        +requires_GPS()
        +requires_altitude()
        +allows_arming()
        +name()
    }
    
    class ModeManual {
        +run()
        +requires_GPS() false
        +allows_arming() true
    }
    
    class ModeStabilize {
        +run()
        +requires_GPS() false
        +allows_arming() true
    }
    
    class ModeAlthold {
        +run()
        +requires_GPS() false
        +requires_altitude() true
    }
    
    class ModeAuto {
        +run()
        +requires_GPS() true
        +requires_altitude() true
        +is_autopilot() true
    }
    
    class ModeGuided {
        +run()
        +requires_GPS() true
        +in_guided_mode() true
    }
    
    class GCS_Sub {
        +custom_mode()
        +update_vehicle_sensor_status_flags()
        +vehicle_initialised()
    }
    
    AP_Vehicle <|-- Sub
    Sub --> Mode : uses
    Mode <|-- ModeManual
    Mode <|-- ModeStabilize
    Mode <|-- ModeAlthold
    Mode <|-- ModeAuto
    Mode <|-- ModeGuided
    Sub --> GCS_Sub : communicates
```

*Source: ArduSub/Sub.h:103-662, ArduSub/mode.h:36-122, ArduSub/GCS_Sub.h:6-40*

### Data Flow Architecture

```mermaid
flowchart TD
    subgraph "Sensor Input Layer"
        A1[IMU Sensors<br/>Gyro/Accel]
        A2[Pressure Sensor<br/>Depth Measurement]
        A3[GPS Receiver<br/>Surface Navigation]
        A4[Compass<br/>Heading Reference]
        A5[Leak Detector<br/>Safety Monitor]
    end
    
    subgraph "State Estimation"
        B1[AP_AHRS<br/>Attitude Estimation]
        B2[AP_InertialNav<br/>Position/Velocity]
        B3[EKF Navigation<br/>Sensor Fusion]
    end
    
    subgraph "Control Algorithms"
        C1[AC_AttitudeControl_Sub<br/>Stabilization]
        C2[AC_PosControl<br/>Position Control]
        C3[AC_WPNav<br/>Waypoint Navigation]
    end
    
    subgraph "Motor Output"
        D1[AP_Motors6DOF<br/>Motor Mixing]
        D2[Thruster Control<br/>6-DOF Output]
    end
    
    subgraph "Safety Systems"
        E1[Failsafe Monitor<br/>Leak/Battery/Pilot]
        E2[Arming Checks<br/>Pre-flight Validation]
        E3[Emergency Actions<br/>Surface/Disarm]
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    A4 --> B1
    A5 --> E1
    
    B1 --> C1
    B2 --> C2
    B3 --> C3
    
    C1 --> D1
    C2 --> D1
    C3 --> D1
    
    D1 --> D2
    
    E1 --> E3
    E2 --> E3
    
    style A5 fill:#ffebee
    style E1 fill:#ffebee
    style E3 fill:#ffebee
```

*Source: ArduSub/Sub.h:154-374 (sensor integration), ArduSub/Sub.h:226-264 (failsafe systems)*

## API Documentation Categories

### Core System APIs

#### [**Core Sub Class API**](core.md)
**Primary Class**: `Sub` - Main vehicle control class  
**Key Functions**: Vehicle lifecycle, initialization, main loop execution  
**Critical Methods**: `init_ardupilot()`, `set_mode()`, `any_failsafe_triggered()`  
**Source Reference**: ArduSub/Sub.h:103-662  

The core Sub class serves as the central orchestrator for all submarine operations, inheriting from AP_Vehicle and implementing submarine-specific control algorithms, failsafe systems, and underwater navigation capabilities.

#### [**Flight Modes API**](modes.md)
**Primary Classes**: `Mode`, `ModeManual`, `ModeStabilize`, `ModeAlthold`, `ModeAuto`  
**Key Functions**: Flight mode management, pilot input processing, autonomous behaviors  
**Critical Methods**: `init()`, `run()`, `requires_GPS()`, `allows_arming()`  
**Source Reference**: ArduSub/mode.h:36-642  

Flight modes provide different levels of pilot control and automation, from direct manual control to fully autonomous mission execution with sophisticated underwater navigation algorithms.

### Control System APIs

#### [**Attitude and Position Control API**](control.md)
**Primary Classes**: `AC_AttitudeControl_Sub`, `AC_PosControl`, `AP_Motors6DOF`  
**Key Functions**: 6-DOF attitude stabilization, position control, motor mixing  
**Critical Methods**: `attitude_controller_run_quat()`, `update_pos_controller()`  
**Source Reference**: ArduSub/Sub.h:275-374  

Advanced control algorithms optimized for underwater vehicle dynamics, providing stable operation in challenging underwater environments with current disturbances and variable buoyancy.

#### [**Navigation and Waypoint API**](navigation.md)
**Primary Classes**: `AC_WPNav`, `AC_Loiter`, `AC_Circle`, `AP_InertialNav`  
**Key Functions**: Waypoint navigation, loiter control, inertial navigation  
**Critical Methods**: `set_wp_destination()`, `update_loiter()`, `get_position()`  
**Source Reference**: ArduSub/Sub.h:358-361  

Sophisticated navigation systems supporting both GPS-based surface navigation and dead-reckoning underwater navigation for mission execution and autonomous behaviors.

### Communication and Interface APIs

#### [**Ground Control Station API**](communication.md)
**Primary Classes**: `GCS_Sub`, `GCS_MAVLINK_Sub`  
**Key Functions**: MAVLink protocol, telemetry streaming, parameter management  
**Critical Methods**: `update_vehicle_sensor_status_flags()`, `custom_mode()`  
**Source Reference**: ArduSub/GCS_Sub.h:6-40  

Comprehensive communication interface supporting real-time telemetry, mission upload, and parameter configuration through industry-standard MAVLink protocol.

### Safety and Monitoring APIs

#### [**Safety Systems API**](safety.md)
**Primary Classes**: Failsafe system, `AP_Arming_Sub`, `AP_LeakDetector`  
**Key Functions**: Comprehensive failsafe monitoring, pre-arm safety checks  
**Critical Methods**: `failsafe_sensors_check()`, `any_failsafe_triggered()`  
**Source Reference**: ArduSub/Sub.h:226-264, ArduSub/Sub.h:466-477  

**⚠️ SAFETY-CRITICAL DOCUMENTATION**

ArduSub implements multiple independent failsafe systems designed to prevent vehicle loss and ensure operator safety during underwater operations:

**Primary Failsafe Systems:**
- **Leak Detection Failsafe**: Monitors internal pressure and triggers emergency surface procedures
  * **Trigger Condition**: Leak detector activation or internal pressure threshold exceeded
  * **Response**: Immediate surface command with motor control maintained for emergency ascent
  * **Implementation**: `failsafe_leak_check()` at ArduSub/Sub.h:568

- **Pilot Input Failsafe**: Monitors joystick/controller connectivity and pilot command validity
  * **Trigger Condition**: Loss of pilot input for >5 seconds or invalid command sequences
  * **Response**: Hold position or surface based on configuration
  * **Implementation**: `failsafe_pilot_input_check()` at ArduSub/Sub.h:471

- **Battery Critical Failsafe**: Multi-stage battery protection with voltage and capacity monitoring
  * **Trigger Condition**: Battery voltage below critical threshold or capacity exhausted
  * **Response**: Forced surface with reduced power consumption
  * **Implementation**: `handle_battery_failsafe()` at ArduSub/Sub.h:469

- **EKF Health Failsafe**: Monitors navigation filter health and position estimation quality
  * **Trigger Condition**: EKF variance exceeds safe thresholds or position uncertainty too high
  * **Response**: Switch to stabilize mode, disable position-dependent autonomous functions
  * **Implementation**: `failsafe_ekf_check()` at ArduSub/Sub.h:468

#### [**Sensor Integration API**](sensors.md)
**Primary Classes**: Sensor drivers, health monitoring, calibration systems  
**Key Functions**: Multi-sensor integration, health monitoring, data fusion  
**Critical Methods**: `read_barometer()`, `update_surface_and_bottom_detector()`  
**Source Reference**: ArduSub/Sub.h:266-274, ArduSub/Sub.h:521-524  

Advanced sensor integration supporting pressure sensors, inertial measurement units, GPS, compass, and submarine-specific sensors like leak detectors and internal environmental monitors.

### Extension and Customization APIs

#### [**User Extensions API**](user_extensions.md)
**Primary Features**: Custom scripting, joystick configuration, user hooks  
**Key Functions**: Lua scripting integration, button mapping, custom behaviors  
**Critical Methods**: User hook functions, script button handlers  
**Source Reference**: ArduSub/Sub.h:194-197, ArduSub/Sub.h:445-450, ArduSub/Sub.h:636-661  

Comprehensive customization framework allowing users to extend ArduSub functionality through Lua scripting, custom joystick button mappings, and user-defined hook functions for specialized applications.

## Parameter Documentation

### Core Parameter Groups

ArduSub exposes over 800 configurable parameters organized into logical groups for system configuration. Parameters use the AP_Param system with persistent EEPROM storage and version migration support.

**Parameter Categories** (*Source: ArduSub/Parameters.h:42-200*):
- **Flight Control Parameters**: Attitude control gains, rate limits, input scaling
- **Navigation Parameters**: Waypoint acceptance radius, loiter parameters, speed limits  
- **Safety Parameters**: Failsafe thresholds, arming checks, emergency procedures
- **Sensor Parameters**: Calibration data, sensor selection, health monitoring
- **Motor Parameters**: Thruster configuration, output limits, motor geometry
- **Communication Parameters**: MAVLink rates, GCS settings, telemetry configuration

### Critical Safety Parameters

**⚠️ SAFETY-CRITICAL PARAMETER DOCUMENTATION**

The following parameters directly affect vehicle safety and must be configured correctly for safe operation:

- **LEAK_DETECTOR_PIN**: Hardware pin assignment for leak detection sensor
- **BATT_CAPACITY**: Battery capacity in mAh for accurate remaining capacity calculation
- **FAILSAFE_PILOT_INPUT**: Pilot input timeout triggering failsafe action (default: 5 seconds)
- **FAILSAFE_LEAK**: Leak detection response (0=Disabled, 1=Warn, 2=Surface)
- **ARMING_CHECK**: Bitmask of pre-arm safety checks (default: all enabled)

## Mission Command Support

ArduSub supports the complete MAVLink mission command protocol with submarine-specific extensions:

### Navigation Commands
- **MAV_CMD_NAV_WAYPOINT**: 3D waypoint navigation with depth control
- **MAV_CMD_NAV_LOITER_UNLIM**: Station keeping at specified position and depth
- **MAV_CMD_NAV_RETURN_TO_LAUNCH**: Emergency surface and return to launch location

### Submarine-Specific Commands  
- **MAV_CMD_NAV_SURFACE**: Controlled ascent to surface with position hold
- **MAV_CMD_DO_SET_ROI**: Point camera/sensors at region of interest
- **MAV_CMD_DO_MOUNT_CONTROL**: Gimbal and camera control for inspection tasks

*Source: ArduSub/Sub.h:172-176 (mission system), ArduSub/Sub.h:535-567 (command implementation)*

## Integration Examples

### Basic Vehicle Control

```cpp
// Example: Basic depth control and navigation
Sub* vehicle = Sub::get_singleton();

// Check if vehicle is ready for operation
if (vehicle->ap.initialised && !vehicle->any_failsafe_triggered()) {
    // Set depth target (negative values for underwater)
    float target_depth_cm = -200.0f; // 2 meters depth
    
    // Get pilot climb rate input
    float pilot_climb_rate = vehicle->get_pilot_desired_climb_rate(
        vehicle->channel_throttle->get_control_in()
    );
    
    // Apply depth control if in altitude hold modes
    if (vehicle->control_mode == Mode::Number::ALT_HOLD) {
        vehicle->pos_control.set_desired_velocity_z(pilot_climb_rate);
    }
}
```

### Safety System Integration

```cpp
// Example: Monitoring critical safety systems
Sub* vehicle = Sub::get_singleton();

// Check comprehensive failsafe status
bool safe_to_operate = !vehicle->any_failsafe_triggered();

// Individual failsafe status checking
if (vehicle->failsafe.leak) {
    // Leak detected - immediate surface command
    vehicle->set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
}

if (vehicle->failsafe.pilot_input) {
    // Pilot input lost - hold position or surface
    if (vehicle->position_ok()) {
        vehicle->set_mode(Mode::Number::POSHOLD, ModeReason::FAILSAFE);
    } else {
        vehicle->set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
    }
}
```

## Performance Characteristics

**Real-time Control Performance:**
- **Main Loop Rate**: 400 Hz for stable underwater control
- **Attitude Control**: 400 Hz inner loop with sub-degree accuracy
- **Position Control**: 50-100 Hz outer loop with centimeter precision  
- **Sensor Update Rates**: IMU (400Hz), GPS (10Hz), Pressure (50Hz)
- **Communication Latency**: <50ms MAVLink telemetry response

**Memory Utilization:**
- **Flash Memory**: ~1.5MB firmware size (platform dependent)
- **RAM Usage**: ~200-400KB depending on enabled features
- **Parameter Storage**: ~16KB EEPROM for persistent configuration
- **Log Storage**: Configurable from 8MB DataFlash to multi-GB SD cards

## Development and Extension Guidelines  

### Adding Custom Flight Modes

Custom flight modes should inherit from the base `Mode` class and implement required virtual methods:

```cpp
class ModeCustom : public Mode {
public:
    using Mode::Mode;
    virtual void run() override;
    virtual bool requires_GPS() const override { return true; }
    virtual bool requires_altitude() const override { return true; }
    virtual bool allows_arming(bool from_gcs) const override { return true; }
    
protected:
    const char *name() const override { return "CUSTOM"; }
    const char *name4() const override { return "CUST"; }
    Mode::Number number() const override { return Mode::Number::CUSTOM; }
};
```

### Safety System Extensions

When implementing custom safety systems, follow the established failsafe pattern:

1. Add failsafe state to the `failsafe` struct
2. Implement detection function following naming convention `failsafe_*_check()`
3. Update `any_failsafe_triggered()` to include new failsafe
4. Add appropriate recovery actions in main control loop

## Cross-Reference Index

### Source File Locations
- **Core Implementation**: ArduSub/Sub.h, ArduSub/Sub.cpp
- **Flight Modes**: ArduSub/mode.h, ArduSub/mode_*.cpp
- **Communication**: ArduSub/GCS_Sub.h, ArduSub/GCS_MAVLink_Sub.h
- **Parameters**: ArduSub/Parameters.h, ArduSub/Parameters.cpp
- **Safety Systems**: Distributed across multiple files with failsafe_* prefix

### Related Documentation
- **[ArduPilot Common Libraries](../../libraries/README.md)**: Shared components used by ArduSub
- **[Hardware Integration Guide](../hardware/README.md)**: Supported hardware and setup procedures  
- **[Mission Planning Guide](../missions/README.md)**: Mission command reference and examples
- **[Parameter Reference](../parameters/README.md)**: Complete parameter documentation
- **[Safety Configuration](../safety/README.md)**: Failsafe configuration and best practices

---

**Document Version**: 1.0  
**Last Updated**: November 2024  
**ArduSub Version**: 4.5+  
**API Compatibility**: Stable public interface with backward compatibility guarantee

For technical support and contributions, visit the [ArduPilot Community Forum](https://discuss.ardupilot.org/) and [GitHub Repository](https://github.com/ArduPilot/ardupilot).