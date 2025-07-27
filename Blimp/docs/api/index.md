# Blimp Vehicle API Reference

## Overview

The **Blimp** module is ArduPilot's specialized implementation for lighter-than-air autonomous vehicles, providing comprehensive control systems for airships, blimps, and other buoyant aircraft. This module extends the core ArduPilot architecture with unique control algorithms optimized for the distinctive flight characteristics of lighter-than-air vehicles.

The Blimp system implements directional thrust control through innovative fin-flapping mechanisms, specialized position holding algorithms that account for neutral buoyancy, and flight modes designed specifically for the low-energy, precision maneuvering capabilities of airship platforms.

### Key Features

- **Specialized Control Algorithms**: Fin-flapping thrust vectoring with sinusoidal control patterns
- **Buoyancy-Aware Navigation**: Position control algorithms optimized for neutrally buoyant vehicles
- **Five Flight Modes**: Manual, Velocity, Loiter, RTL, and Land modes tailored for airship operations
- **Low-Power Operation**: Energy-efficient control systems suitable for extended flight durations
- **Precision Maneuvering**: High-accuracy position holding and waypoint navigation capabilities

---

## Architecture Overview

### System Architecture Diagram

```mermaid
graph TB
    subgraph "ArduPilot Core Framework"
        AP_Vehicle[AP_Vehicle Base Class<br/>Common vehicle functionality]
        AP_HAL[Hardware Abstraction Layer<br/>Platform independence]
        AP_Scheduler[Real-time Scheduler<br/>Task management]
        AP_Param[Parameter System<br/>Configuration storage]
    end
    
    subgraph "Blimp Vehicle Module"
        Blimp[Blimp Class<br/>Main vehicle controller]
        Parameters[Parameters/ParametersG2<br/>Configuration management]
        
        subgraph "Flight Mode System"
            Mode[Mode Base Class<br/>Abstract interface]
            ModeManual[Manual Mode<br/>Direct pilot control]
            ModeVelocity[Velocity Mode<br/>Rate-controlled flight]
            ModeLoiter[Loiter Mode<br/>Position hold with GPS]
            ModeRTL[RTL Mode<br/>Return to launch]
            ModeLand[Land Mode<br/>Autonomous descent]
        end
        
        subgraph "Control Systems"
            Fins[Fins Class<br/>Directional thrust control]
            Loiter_Ctrl[Loiter Controller<br/>Position algorithms]
            PID_Controllers[PID Controllers<br/>Position/Velocity/Attitude]
        end
        
        subgraph "Safety & Monitoring"
            AP_Arming_Blimp[Arming System<br/>Pre-flight validation]
            Failsafe[Failsafe Systems<br/>Emergency procedures]
            EKF_Monitor[EKF Monitoring<br/>Navigation health]
        end
        
        subgraph "Communication"
            GCS_Blimp[GCS Interface<br/>Ground station comm]
            MAVLink_Handler[MAVLink Protocol<br/>Telemetry & commands]
            RC_Channels[RC Input<br/>Pilot interface]
        end
        
        subgraph "Sensor Integration"
            IMU_Processing[IMU Processing<br/>Attitude estimation]
            GPS_Integration[GPS Integration<br/>Position reference]
            Sensor_Health[Sensor Monitoring<br/>Health validation]
        end
    end
    
    subgraph "External Systems"
        Ground_Station[Ground Control Station<br/>Mission Planner/QGC]
        RC_Transmitter[RC Transmitter<br/>Manual control]
        Hardware[Flight Controller<br/>Physical platform]
    end
    
    AP_Vehicle --> Blimp
    AP_HAL --> Blimp
    AP_Scheduler --> Blimp
    AP_Param --> Parameters
    
    Blimp --> Mode
    Mode --> ModeManual
    Mode --> ModeVelocity  
    Mode --> ModeLoiter
    Mode --> ModeRTL
    Mode --> ModeLand
    
    Blimp --> Fins
    Blimp --> Loiter_Ctrl
    Blimp --> PID_Controllers
    
    Blimp --> AP_Arming_Blimp
    Blimp --> Failsafe
    Blimp --> EKF_Monitor
    
    Blimp --> GCS_Blimp
    GCS_Blimp --> MAVLink_Handler
    Blimp --> RC_Channels
    
    Blimp --> IMU_Processing
    Blimp --> GPS_Integration
    Blimp --> Sensor_Health
    
    MAVLink_Handler <--> Ground_Station
    RC_Channels <--> RC_Transmitter
    Blimp --> Hardware

    style Blimp fill:#e1f5fe
    style Mode fill:#f3e5f5
    style Fins fill:#e8f5e8
    style AP_Arming_Blimp fill:#fff3e0
```

### Class Hierarchy Overview

```mermaid
classDiagram
    class AP_Vehicle {
        <<abstract>>
        +init_ardupilot()
        +load_parameters()
        +get_mode()
        +set_mode()
        +get_scheduler_tasks()
    }
    
    class Blimp {
        -Parameters g
        -ParametersG2 g2
        -Fins* motors
        -Loiter* loiter
        -Mode* flightmode
        -AP_InertialNav inertial_nav
        -RC_Channel* channel_right
        -RC_Channel* channel_front
        -RC_Channel* channel_up
        -RC_Channel* channel_yaw
        +Blimp()
        +init_ardupilot() void
        +get_scheduler_tasks() void
        +set_mode(Mode::Number, ModeReason) bool
        +update_flight_mode() void
        +failsafe_check() void
        +motors_output() void
        +position_ok() bool
        +ekf_has_absolute_position() bool
    }
    
    class Mode {
        <<abstract>>
        +init(bool ignore_checks) bool
        +run()* void
        +requires_GPS()* bool
        +has_manual_throttle()* bool
        +allows_arming(bool from_gcs)* bool
        +name()* string
        +number()* Number
        #update_navigation() void
        #get_pilot_input(Vector3f&, float&) void
    }
    
    class Fins {
        -float right_out
        -float front_out  
        -float yaw_out
        -float down_out
        -float _amp[NUM_FINS]
        -float _off[NUM_FINS]
        +Fins(uint16_t loop_rate)
        +setup_fins() void
        +output() void
        +output_min() void
        +armed(bool arm) void
        +get_throttle() float
    }
    
    class Parameters {
        +k_format_version uint16_t
        +load_defaults() void
        +check_and_fix() void
    }
    
    class AP_Arming_Blimp {
        +pre_arm_checks() bool
        +ins_checks() bool
        +gps_checks() bool
        +motor_checks() bool
    }
    
    AP_Vehicle <|-- Blimp
    Blimp --> Mode : manages
    Blimp --> Fins : controls
    Blimp --> Parameters : configures
    Blimp --> AP_Arming_Blimp : validates
    
    Mode <|-- ModeManual
    Mode <|-- ModeVelocity
    Mode <|-- ModeLoiter
    Mode <|-- ModeRTL
    Mode <|-- ModeLand
```

---

## API Documentation Sections

### 🏗️ [Core Vehicle API](core_vehicle_api.md)

**Primary Focus**: Main Blimp class implementation and vehicle lifecycle management

- **Blimp Class**: Central vehicle controller with initialization, scheduler integration, and system management
- **System Initialization**: Hardware setup, sensor calibration, and system validation procedures  
- **Vehicle State Management**: Position estimation, arming state control, and system health monitoring
- **Integration Points**: AP_Vehicle inheritance, HAL integration, and shared library interfaces

**Key APIs**: `Blimp()`, `init_ardupilot()`, `get_scheduler_tasks()`, `set_mode()`, `failsafe_check()`

---

### 🛩️ [Flight Modes API](flight_modes_api.md)

**Primary Focus**: Flight mode system architecture and mode-specific implementations

- **Mode Base Class**: Abstract interface defining common flight mode behaviors and virtual methods
- **Mode Implementations**: Manual, Velocity, Loiter, RTL, and Land modes with specialized control algorithms
- **Mode Transitions**: Safety validation, transition logic, and state machine management
- **Pilot Interface**: Input processing, control authority, and safety interlocks

**Key APIs**: `Mode::run()`, `Mode::init()`, `set_mode()`, `get_pilot_input()`, `update_navigation()`

---

### ⚙️ [Control Systems API](control_systems_api.md)

**Primary Focus**: Fins control system and directional thrust mechanisms

- **Fins Class**: Specialized motor control for directional thrust through fin-flapping algorithms
- **Sinusoidal Control**: Frequency-based thrust patterns with amplitude and offset tuning
- **PWM Output**: Servo channel mapping, scaling factors, and real-time motor command generation
- **Performance**: 400Hz update rates with deterministic execution and safety interlocks

**Key APIs**: `Fins::setup_fins()`, `Fins::output()`, `motors_output()`, `get_throttle()`

---

### 📡 [Communication API](communication_api.md)

**Primary Focus**: Ground control station integration and MAVLink protocol implementation

- **GCS_Blimp Class**: Ground control station interface with blimp-specific telemetry and status
- **MAVLink Integration**: Protocol implementation, message handling, and command processing
- **Telemetry Streaming**: Real-time status updates, sensor data, and system health reporting
- **Vehicle Identification**: Frame type detection, custom mode reporting, and GCS compatibility

**Key APIs**: `GCS_Blimp::gcs()`, `handle_command_long()`, `send_heartbeat()`, `frame_type()`

---

### 🔧 [Configuration API](configuration_api.md)

**Primary Focus**: Parameter management and persistent configuration storage

- **Parameters Class**: Primary configuration parameters with AP_Param integration
- **ParametersG2 Class**: Extended parameters for advanced features and tuning options
- **Schema Versioning**: Parameter migration, format validation, and firmware upgrade compatibility
- **EEPROM Storage**: Persistent parameter storage with wear leveling and corruption protection

**Key APIs**: `load_parameters()`, `Parameters::check_and_fix()`, parameter validation methods

---

### 🛡️ [Safety Systems API](safety_systems_api.md)

**Primary Focus**: Arming validation and comprehensive failsafe mechanisms

- **AP_Arming_Blimp**: Pre-flight safety checks with blimp-specific validation requirements
- **Failsafe Systems**: Radio, battery, GPS, and EKF failsafe detection with automated responses
- **Safety Interlocks**: Motor arming controls, emergency procedures, and pilot override mechanisms
- **Error Recovery**: Multi-stage failsafe responses, degraded mode operations, and safety prioritization

**Key APIs**: `pre_arm_checks()`, `failsafe_check()`, `handle_battery_failsafe()`, `set_failsafe_radio()`

---

### 🧭 [Navigation API](navigation_api.md)

**Primary Focus**: Position control algorithms and autonomous navigation systems

- **Loiter Controller**: Specialized position holding algorithms for neutrally buoyant vehicles
- **Waypoint Navigation**: Command processing, mission execution, and autonomous flight capabilities
- **Coordinate Systems**: Reference frame transformations, GPS integration, and dead-reckoning
- **Position Estimation**: EKF integration, sensor fusion, and navigation accuracy validation

**Key APIs**: `Loiter::init()`, `update_navigation()`, `position_ok()`, `rotate_BF_to_NE()`

---

### 📊 [Sensor Integration API](sensor_integration_api.md)

**Primary Focus**: Sensor drivers, calibration procedures, and real-time data processing

- **IMU Integration**: Inertial measurement processing, attitude estimation, and calibration procedures
- **GPS Systems**: Position reference, accuracy validation, and multi-constellation support
- **Sensor Health**: Monitoring, validation, automatic failover, and diagnostic reporting
- **Real-time Processing**: High-rate sensor fusion, filtering algorithms, and EKF integration

**Key APIs**: `read_inertia()`, `read_AHRS()`, `startup_INS_ground()`, `rangefinder_alt_ok()`

---

## Quick Reference Guide

### Essential Initialization Sequence

```cpp
// 1. Vehicle Construction (automatic during static initialization)
extern Blimp blimp;

// 2. Complete System Initialization
blimp.init_ardupilot();

// 3. Wait for Initialization Complete
while (!blimp.ap.initialised) {
    hal.scheduler->delay(100);
}

// 4. Vehicle Ready for Operation
// Pre-arm checks automatically validated before arming permitted
```

### Common API Usage Patterns

#### Flight Mode Management
```cpp
// Check current mode
Mode::Number current = static_cast<Mode::Number>(blimp.get_mode());

// Attempt mode change with validation
if (blimp.set_mode(Mode::Number::LOITER, ModeReason::RC_COMMAND)) {
    // Mode change successful
} else {
    // Mode change rejected - check requirements
}
```

#### Position Validation
```cpp
// Verify position estimate quality
if (blimp.position_ok()) {
    if (blimp.ekf_has_absolute_position()) {
        // GPS navigation available
    } else if (blimp.ekf_has_relative_position()) {
        // Relative positioning only
    }
}
```

#### Safety System Monitoring
```cpp
// Check for active failsafe conditions
if (blimp.any_failsafe_triggered()) {
    // Handle failsafe conditions
    if (blimp.failsafe.radio) { /* Radio lost */ }
    if (blimp.failsafe.gcs) { /* GCS communication lost */ }
    if (blimp.battery.has_failsafed()) { /* Battery critical */ }
}
```

### Critical Safety Considerations

⚠️ **Real-time Constraints**: Main control loop executes at 100-400Hz. All flight mode `run()` methods must complete within allocated time budgets.

⚠️ **Failsafe Priority**: Safety systems take precedence over pilot inputs. Familiarize yourself with all failsafe behaviors and triggers.

⚠️ **Parameter Validation**: Always validate parameter changes through proper channels. Direct parameter modification can cause unsafe vehicle behavior.

⚠️ **Thread Safety**: Use HAL synchronization primitives when accessing shared data from multiple execution contexts.

---

## Integration with ArduPilot Libraries

### Core Library Dependencies

| Library | Purpose | Integration Points |
|---------|---------|-------------------|
| **AP_Vehicle** | Base vehicle framework | Inheritance, virtual method implementation |
| **AP_HAL** | Hardware abstraction | Platform independence, real-time operations |
| **AP_Scheduler** | Real-time task management | Task registration, execution priorities |
| **AP_AHRS** | Attitude estimation | Sensor fusion, coordinate transformations |
| **AP_InertialNav** | Position/velocity estimation | Navigation reference, EKF integration |
| **AP_BattMonitor** | Power management | Failsafe callbacks, telemetry reporting |
| **GCS_MAVLink** | Communication protocol | Telemetry streaming, command processing |

### Blimp-Specific Extensions

| Component | Specialization | Purpose |
|-----------|---------------|---------|
| **Fins** | Motor control specialization | Directional thrust through fin-flapping |
| **Loiter** | Position controller | Buoyancy-aware position algorithms |
| **RC_Channel_Blimp** | RC input mapping | Blimp-specific channel assignments |
| **AP_Arming_Blimp** | Safety validation | Blimp-specific pre-flight checks |
| **GCS_Blimp** | Communication interface | Vehicle identification and status |

---

## Development Environment Setup

### Required Headers

```cpp
#include "Blimp.h"           // Main vehicle class
#include "mode.h"            // Flight mode system
#include "Fins.h"            // Control system
#include "Parameters.h"      // Configuration management

// ArduPilot core libraries
#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <GCS_MAVLink/GCS.h>
```

### Build Configuration

The Blimp module integrates with the standard ArduPilot build system:

```bash
# Configure for hardware platform
./waf configure --board=<target_board>

# Build Blimp firmware
./waf blimp

# Upload to flight controller
./waf blimp --upload
```

### SITL Development

```bash
# Software-in-the-loop simulation
./Tools/autotest/sim_vehicle.py -v Blimp --console --map

# Connect ground control station
# Default connection: tcp:127.0.0.1:5760
```

---

## Performance Characteristics

### Real-time Execution Requirements

| Component | Update Rate | Max Execution Time | Priority |
|-----------|-------------|-------------------|----------|
| **Motor Output** | 400Hz | 50μs | FAST_TASK |
| **Flight Mode** | 400Hz | 100μs | FAST_TASK |
| **Attitude Control** | 400Hz | 75μs | FAST_TASK |
| **Navigation Update** | 50Hz | 200μs | Normal |
| **Sensor Processing** | 50-400Hz | Variable | Normal |
| **Telemetry** | 1-50Hz | 150μs | Low |

### Memory Utilization

- **RAM Usage**: ~50-100KB depending on enabled features
- **Flash Storage**: ~200-500KB program memory
- **Parameter Storage**: ~16KB EEPROM for configuration
- **Log Storage**: Limited by available SD card or DataFlash capacity

### Platform Compatibility

- **Primary Targets**: ChibiOS/STM32-based flight controllers
- **Development**: Linux SITL simulation environment
- **Testing**: Hardware-in-the-loop (HIL) and software simulation

---

## Version Information

- **API Version**: 1.0
- **ArduPilot Compatibility**: 4.5+
- **Parameter Schema**: Version 1 (k_format_version)
- **MAVLink Protocol**: 2.0 with backward compatibility

---

## Support and Contributing

### Documentation Sources

All API documentation is generated from source code analysis with comprehensive Doxygen-style comments:

- **Source Files**: `Blimp/*.h`, `Blimp/*.cpp`
- **Parameter Definitions**: Embedded @Param tags with validation ranges
- **Safety Documentation**: Inline @warning tags for critical operations
- **Usage Examples**: Extracted from test suites and operational code

### Getting Help

- **ArduPilot Documentation**: [ardupilot.org/dev](https://ardupilot.org/dev/)
- **Community Forums**: [discuss.ardupilot.org](https://discuss.ardupilot.org/)
- **Developer Wiki**: Technical implementation details and tutorials
- **Source Code**: [github.com/ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot)

### Contributing Guidelines

When contributing to the Blimp module:

1. **Safety First**: All changes must maintain or improve safety characteristics
2. **Documentation**: Update API documentation for interface changes
3. **Testing**: Include SITL test cases for new functionality
4. **Compatibility**: Maintain backward compatibility for parameters and protocols
5. **Performance**: Validate real-time execution requirements

---

*This API reference provides comprehensive coverage of the ArduPilot Blimp vehicle module. For detailed implementation information and advanced usage examples, refer to the individual API documentation sections linked above.*