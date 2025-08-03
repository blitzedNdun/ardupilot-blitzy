# ArduPilot Rover Documentation

## Overview

ArduPilot Rover is a comprehensive ground vehicle autopilot system that provides autonomous and semi-autonomous control for diverse ground-based vehicles including traditional rovers, boats, balance bots, and sailboats. As part of the ArduPilot ecosystem, Rover shares the proven architecture and extensive feature set that has made ArduPilot the most trusted open-source autopilot platform worldwide.

**Source: `Rover/Rover.h`, `Rover/Rover.cpp`**

The Rover autopilot system delivers:

- **Multi-Vehicle Support**: Native support for rovers, boats, balance bots, and sailboats with specialized control algorithms
- **Advanced Navigation**: GPS waypoint navigation, obstacle avoidance, and precision maneuvering capabilities  
- **Comprehensive Flight Modes**: 12+ operational modes from direct control to fully autonomous mission execution
- **Safety-Critical Systems**: Multi-layer failsafe mechanisms with configurable responses for all operational scenarios
- **Real-Time Performance**: Control loops operating at frequencies up to 400Hz for precise vehicle control
- **Extensive Integration**: Compatible with ground control stations, companion computers, and diverse sensor ecosystems

## Supported Vehicle Types

ArduPilot Rover provides specialized support and control algorithms for multiple ground vehicle categories:

### Ground Rovers
**Source: `Rover/defines.h:91-96`, `Rover/mode.h`**

Traditional wheeled and tracked vehicles with:
- Differential steering and Ackermann steering support
- Skid-steer and omni-directional vehicle configurations
- Advanced traction control and wheel slip management
- Terrain-following capabilities with rangefinder integration

### Surface Boats  
**Source: `Rover/sailboat.cpp`, `Rover/Rover.cpp:402`**

Marine surface vehicles including:
- Motorized boats with rudder and throttle control
- Sailboat support with wind-aware navigation algorithms
- Automatic sail trim and tacking capabilities
- Marine-specific safety features and recovery modes

### Balance Bots
**Source: `Rover/balance_bot.cpp`, `Rover/Rover.cpp:295-296`**

Self-balancing vehicles with:
- Real-time balance control using IMU feedback
- Pitch angle stabilization with PID control loops
- Specialized tuning parameters for balance bot configurations
- Integration with standard rover navigation and mission systems

### Specialized Configurations
- **Walking robots** with gait pattern control
- **Amphibious vehicles** supporting both land and water operation
- **Multi-hull boats** with differential thrust control
- **Custom frame types** with configurable motor mixing

## Architecture Overview

The ArduPilot Rover architecture follows the proven AP_Vehicle framework, providing a solid foundation for ground vehicle control systems while maintaining the modularity and reliability standards expected from safety-critical autopilot software.

```mermaid
graph TB
    subgraph "ArduPilot Rover System Architecture"
        subgraph "Vehicle Control Layer"
            A[Rover Main Class<br/>Vehicle State Management]
            B[Mode System<br/>Flight Mode Control]
            C[Navigation System<br/>Waypoint & Path Planning]
        end
        
        subgraph "Control Systems"
            D[Motor Control<br/>AP_MotorsUGV]
            E[Steering Control<br/>Lateral Acceleration]
            F[Speed Control<br/>Throttle Management]
        end
        
        subgraph "Core Services"
            G[Safety & Failsafes<br/>Multi-Layer Protection]
            H[Sensor Integration<br/>GPS, IMU, Compass]
            I[Communication<br/>MAVLink, Telemetry]
            J[Parameter System<br/>Configuration Management]
        end
        
        subgraph "Hardware Abstraction"
            K[AP_HAL Layer<br/>Cross-Platform Support]
            L[Peripheral Drivers<br/>Sensors & Actuators]
        end
    end
    
    A --> B
    A --> C
    B --> D
    B --> E
    B --> F
    A --> G
    A --> H
    A --> I
    A --> J
    
    D --> K
    E --> K
    F --> K
    G --> K
    H --> L
    I --> K
    J --> K
```

**Key Architecture Features:**
- **Modular Design**: Independent subsystems with well-defined interfaces
- **Real-Time Scheduling**: Deterministic task execution with priority-based scheduling
- **Hardware Abstraction**: Single codebase supporting multiple hardware platforms
- **Safety Integration**: Comprehensive failsafe mechanisms integrated throughout the system
- **Extensible Framework**: Support for custom modes and specialized vehicle configurations

## Quick Start Guide

### 1. Initial Setup
- **Hardware Selection**: Choose compatible flight controller hardware (CubePilot, Pixhawk ecosystem)
- **Firmware Installation**: Flash the latest stable ArduPilot Rover firmware
- **Ground Control Station**: Install Mission Planner, QGroundControl, or compatible GCS software
- **Parameter Configuration**: Load appropriate parameter file for your vehicle type

### 2. Basic Configuration
**Source: `Rover/Parameters.cpp`, `Rover/config.h`**

Essential parameters to configure:
- `FRAME_TYPE`: Set vehicle type (1=Rover, 2=Boat, 3=BalanceBot)
- `CRUISE_SPEED`: Default operating speed in m/s
- `WP_RADIUS`: Waypoint acceptance radius in meters
- `TURN_MAX_G`: Maximum lateral acceleration during turns

### 3. Safety Setup
- Configure failsafe actions for radio loss and GPS failure
- Set geofence boundaries for operational area containment
- Enable appropriate safety checks in the arming system
- Test emergency stop and recovery procedures

### 4. Mission Planning
- Create basic waypoint missions using your ground control station
- Test autonomous navigation in a safe, controlled environment
- Verify waypoint accuracy and vehicle response to commands
- Validate failsafe behavior during mission execution

## Documentation Navigation

### 📋 Core Documentation

#### [System Architecture](architecture.md)
Comprehensive technical overview of the ArduPilot Rover system architecture, including class hierarchy, component interactions, real-time scheduling, and software design patterns.

**Key Topics:**
- Core class structure and inheritance patterns
- Real-time control loop architecture
- Hardware abstraction layer design
- Inter-component communication patterns
- Memory management and resource allocation

#### [Flight Modes](flight_modes.md)  
Complete reference for all Rover flight modes, from manual control to fully autonomous operation, including mode transitions, specialized vehicle support, and operational characteristics.

**Covered Modes:**
- Manual, Acro, Steering (Manual control modes)
- Hold, Loiter, Circle (Position control modes)  
- Guided, Auto, RTL, SmartRTL (Autonomous modes)
- Follow, Simple, Dock (Specialized modes)
- Balance bot and sailboat specific modes

#### [Safety Systems](safety_systems.md)
Detailed documentation of all safety and failsafe mechanisms, including configuration procedures, response actions, and integration with vehicle systems.

**Safety Components:**
- Multi-system failsafe framework
- Crash detection and prevention
- Geofencing and boundary enforcement
- EKF health monitoring and variance management
- Emergency recovery procedures and system lockup protection

### ⚙️ Configuration & Tuning

#### [Parameter Configuration](configuration.md)
Complete parameter reference with detailed descriptions, default values, acceptable ranges, and configuration procedures for all vehicle types.

**Parameter Categories:**
- Core system parameters and format versioning
- Vehicle-specific configuration options
- Sensor calibration and integration settings  
- Navigation and control tuning parameters
- Safety and failsafe configuration options

#### [Integration Guide](integration.md)
Comprehensive guide for integrating ArduPilot Rover with external systems, including ground control stations, companion computers, sensors, and communication systems.

**Integration Topics:**
- MAVLink communication protocol implementation
- Ground control station compatibility and configuration
- External control interfaces and API usage
- Sensor integration procedures and validation
- Radio control system integration and failsafe configuration

### 🔧 Advanced Topics

#### API Reference
**Source: `Rover/Rover.h:270-458`, `Rover/mode.h`**

Core public interfaces for:
- Vehicle control and navigation methods
- Mode transition and state management functions
- Sensor data access and integration points
- Safety system interfaces and emergency procedures
- Parameter access and configuration management

#### Performance Tuning
**Source: `Rover/Rover.cpp:69-141` (Scheduler Tasks)**

Optimization guidelines for:
- Control loop frequency tuning (up to 400Hz)
- Navigation algorithm parameter adjustment
- Sensor fusion and EKF configuration
- Real-time performance monitoring and analysis
- Resource utilization optimization

#### Custom Development
Guidelines for:
- Creating custom flight modes and behaviors
- Extending the parameter system for specialized applications
- Integrating custom sensors and actuators
- Implementing vehicle-specific control algorithms
- Contributing to the ArduPilot Rover codebase

## Key Implementation Files

Understanding the core implementation files helps developers navigate the codebase and understand system behavior:

### Core System Files
- **`Rover/Rover.h`**: Main vehicle class definition with all system components and interfaces
- **`Rover/Rover.cpp`**: Primary implementation including scheduler tasks and main loop
- **`Rover/mode.h`**: Flight mode base class and mode enumeration definitions
- **`Rover/Parameters.cpp`**: Complete parameter system with all configurable options
- **`Rover/defines.h`**: System constants, enumerations, and configuration definitions

### Specialized Implementation Files  
- **`Rover/balance_bot.cpp`**: Balance bot specific control algorithms and pitch stabilization
- **`Rover/sailboat.cpp`**: Sailboat navigation algorithms with wind awareness and sail control
- **`Rover/failsafe.cpp`**: Comprehensive failsafe system with multi-layer protection mechanisms
- **`Rover/ekf_check.cpp`**: EKF health monitoring and navigation system integrity validation
- **`Rover/crash_check.cpp`**: Real-time collision detection and crash prevention systems

### Mode Implementation Files
**Source: `Rover/mode_*.cpp`**
- Individual files for each flight mode implementation
- Specialized control algorithms for different operational requirements
- Mode-specific parameter handling and state management
- Integration with navigation and safety systems

## Community and Support

### Development Resources
- **Official Documentation**: [ardupilot.org/rover](https://ardupilot.org/rover)
- **Developer Guide**: [ardupilot.org/dev](https://ardupilot.org/dev)
- **Source Code**: [github.com/ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot)
- **Build Instructions**: [ardupilot.org/dev/docs/building-the-code.html](https://ardupilot.org/dev/docs/building-the-code.html)

### Community Support
- **Discussion Forum**: [discuss.ardupilot.org](https://discuss.ardupilot.org)
- **Discord Chat**: Real-time developer and user communication
- **GitHub Issues**: Bug reports and feature requests
- **Wiki Community**: Collaborative documentation and examples

### Commercial Support
- **ArduPilot Partners**: Professional support and custom development
- **Hardware Vendors**: Integrated solutions and technical support
- **Training Programs**: Official ArduPilot certification and education

## Contributing

ArduPilot Rover welcomes contributions from developers worldwide. Whether you're fixing bugs, adding features, improving documentation, or helping with testing, your contributions help make ArduPilot better for everyone.

### How to Contribute
1. **Code Contributions**: Submit pull requests for bug fixes and new features
2. **Documentation**: Help improve and expand documentation for all users
3. **Testing**: Test new releases and report issues on different hardware platforms
4. **Community Support**: Help other users in forums and discussion channels

### Development Guidelines
- Follow ArduPilot coding standards and style guidelines
- Include comprehensive testing for all new features
- Update documentation to reflect changes and additions
- Participate in code review process and community discussions

---

**Last Updated**: Current as of ArduPilot Rover firmware version 4.5+
**Maintainers**: ArduPilot Development Team
**License**: GNU General Public License v3.0

For the most current information, always refer to the official ArduPilot documentation and source code repository.