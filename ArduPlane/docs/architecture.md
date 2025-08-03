# ArduPlane System Architecture

## Overview

ArduPlane is a comprehensive fixed-wing autonomous vehicle control system that forms part of the ArduPilot ecosystem. This document provides detailed architectural documentation covering the system design, component relationships, data flow patterns, and integration approaches that enable safe and reliable autonomous flight operations.

The system supports diverse aircraft configurations from traditional fixed-wing planes to advanced VTOL (Vertical Take-Off and Landing) quadplanes, serving over 1 million active installations worldwide across commercial, research, and hobbyist applications.

## Architecture Principles

### Design Philosophy

ArduPlane follows a **layered, modular architecture** with the following core principles:

- **Safety-First Design**: Multi-layer failsafe systems with hierarchical error recovery
- **Real-Time Determinism**: Hard real-time constraints ensuring stable flight control
- **Hardware Abstraction**: Cross-platform compatibility through HAL (Hardware Abstraction Layer)
- **Vehicle Polymorphism**: Common interfaces supporting multiple aircraft configurations
- **Extensible Framework**: Modular design enabling feature additions without core changes

### Architectural Patterns

#### Hierarchical Control Architecture
The system implements cascaded control loops with different execution frequencies:
- **Fast Loop (400-8000Hz)**: Attitude stabilization, motor mixing
- **Medium Loop (50-400Hz)**: Navigation updates, position control  
- **Slow Loop (10Hz)**: Telemetry, parameter updates, mission processing

#### State Machine Pattern
Flight modes are implemented as discrete state objects with standardized interfaces, enabling clean transitions and mode-specific behaviors.

#### Observer Pattern
Sensor data flows through publish-subscribe mechanisms with automatic failover to backup sensors when primary sensors fail.

## Core System Components

```mermaid
graph TB
    subgraph "ArduPlane Core Architecture"
        subgraph "Application Layer"
            A1[Flight Modes<br/>MANUAL, AUTO, RTL, etc.]
            A2[Mission Planning<br/>Waypoint Navigation]
            A3[Autonomous Behaviors<br/>Thermal Soaring, Landing]
        end
        
        subgraph "Control Layer"
            B1[Attitude Controllers<br/>Roll, Pitch, Yaw]
            B2[Navigation Controller<br/>L1 Guidance]
            B3[Energy Management<br/>TECS Controller]
            B4[Servo/Motor Output<br/>PWM, DShot, CAN]
        end
        
        subgraph "Estimation Layer"
            C1[Extended Kalman Filter<br/>EKF2/EKF3]
            C2[AHRS System<br/>Attitude Reference]
            C3[Sensor Fusion<br/>IMU, GPS, Baro]
            C4[State Estimation<br/>Position, Velocity]
        end
        
        subgraph "Hardware Abstraction Layer"
            D1[ChibiOS Backend<br/>STM32 Flight Controllers]
            D2[Linux Backend<br/>Companion Computers]
            D3[SITL Backend<br/>Software Simulation]
            D4[Hardware Drivers<br/>I2C, SPI, UART, CAN]
        end
        
        subgraph "Hardware Layer"
            E1[Flight Controller<br/>Pixhawk, CubePilot]
            E2[Sensors<br/>IMU, GPS, Compass]
            E3[Actuators<br/>Servos, ESCs, Motors]
            E4[Communication<br/>Telemetry, RC]
        end
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    
    B1 --> C1
    B2 --> C2
    B3 --> C3
    B4 --> D1
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
    
    D1 --> E1
    D2 --> E2
    D3 --> E3
    D4 --> E4
```

### Primary Components

| Component | Responsibility | Key Classes | Integration Points |
|-----------|---------------|-------------|-------------------|
| **Plane Class** | Central vehicle orchestrator | `class Plane : public AP_Vehicle` | All subsystems |
| **Mode System** | Flight mode management | `class Mode` + derived classes | Control loops, pilot input |
| **Navigation** | Path following and guidance | `AP_L1_Control` | Mission system, attitude control |
| **Control System** | Flight control loops | `APM_Control` suite | Sensors, actuators |
| **VTOL System** | Quadplane functionality | `class QuadPlane` | Mode system, motors |

## Flight Control Architecture

### Cascaded Control System

ArduPlane implements a sophisticated cascaded control architecture optimized for fixed-wing flight characteristics:

```mermaid
graph TD
    subgraph "Fixed-Wing Control Cascade"
        subgraph "Outer Loop - Navigation (50Hz)"
            A1[Mission Waypoints<br/>GPS Coordinates]
            A2[L1 Navigation Controller<br/>Path Following]
            A3[Cross-track Error<br/>Correction]
        end
        
        subgraph "Middle Loop - Energy Management (50Hz)"
            B1[TECS Controller<br/>Total Energy Control]
            B2[Airspeed Control<br/>Throttle Management]
            B3[Altitude Control<br/>Elevator Management]
        end
        
        subgraph "Inner Loop - Attitude (400Hz)"
            C1[Roll Controller<br/>PID + Feed-forward]
            C2[Pitch Controller<br/>PID + Airspeed Compensation]
            C3[Yaw Controller<br/>Coordination + Damping]
        end
        
        subgraph "Actuator Level (400-8000Hz)"
            D1[Servo Mixing<br/>Control Surface Mapping]
            D2[Motor Control<br/>Throttle + Multi-rotor]
            D3[PWM/DShot Output<br/>Hardware Interface]
        end
    end
    
    A1 --> A2
    A2 --> A3
    A3 --> B1
    
    B1 --> B2
    B1 --> B3
    B2 --> C1
    B3 --> C2
    
    C1 --> D1
    C2 --> D1
    C3 --> D1
    
    D1 --> D2
    D2 --> D3
```

### Control System Components

#### L1 Navigation Controller
**Purpose**: Provides lateral guidance for precise waypoint following
**Implementation**: `AP_L1_Control L1_controller{ahrs, &TECS_controller}`
**Key Features**:
- Adaptive guidance with configurable damping
- Wind compensation through ground track following
- Integration with TECS for coordinated flight control
- Support for complex mission waypoint sequences

#### TECS (Total Energy Control System)
**Purpose**: Advanced longitudinal control managing aircraft energy state
**Implementation**: `AP_TECS TECS_controller{ahrs, aparm, landing, MASK_LOG_TECS}`
**Key Features**:
- Coordinated airspeed/altitude control with energy management
- Wind compensation and atmospheric disturbance rejection
- Optimal climb/descent profiles for fuel efficiency
- Integration with landing system for precision approaches

#### Attitude Controllers
**Roll Controller**: `AP_RollController rollController{aparm}`
- PID control with feed-forward compensation
- Servo rate limiting and actuator protection
- Load factor limiting for structural protection

**Pitch Controller**: `AP_PitchController pitchController{aparm}`
- Airspeed-compensated control gains
- Anti-stall protection with angle of attack limiting
- Integration with TECS for coordinated energy management

**Yaw Controller**: `AP_YawController yawController{aparm}`
- Coordinated turn control with slip/skid minimization
- Adverse yaw compensation during aileron inputs
- Ground steering and crosswind correction

## Flight Mode System Architecture

### Mode Base Class Design

```mermaid
classDiagram
    class Mode {
        +enum Number
        +Mode()
        +bool enter()
        +void exit()
        +virtual void run()
        +virtual Number mode_number()
        +virtual const char* name()
        +virtual const char* name4()
        +virtual void update() = 0
        +virtual bool is_vtol_mode()
        +bool pre_arm_checks()
        +void reset_controllers()
    }
    
    class ModeManual {
        +void update()
        +Number mode_number() = MANUAL
        +const char* name() = "MANUAL"
        +bool is_vtol_mode() = false
    }
    
    class ModeStabilize {
        +void update()
        +Number mode_number() = STABILIZE
        +const char* name() = "STABILIZE"
        +void run_stabilize()
    }
    
    class ModeAuto {
        +void update()
        +Number mode_number() = AUTO
        +const char* name() = "AUTO"
        +void handle_auto_mode()
        +bool verify_command()
    }
    
    class ModeRTL {
        +void update()
        +Number mode_number() = RTL
        +const char* name() = "RTL"
        +void navigate_home()
    }
    
    class ModeQStabilize {
        +void update()
        +Number mode_number() = QSTABILIZE
        +const char* name() = "QSTABILIZE"
        +bool is_vtol_mode() = true
    }
    
    Mode <|-- ModeManual
    Mode <|-- ModeStabilize
    Mode <|-- ModeAuto
    Mode <|-- ModeRTL
    Mode <|-- ModeQStabilize
```

### Flight Mode Categories

#### Manual Control Modes
- **MANUAL**: Direct pilot control, no stabilization
- **STABILIZE**: Attitude stabilization with manual throttle
- **ACRO**: Acrobatic mode for advanced maneuvers
- **TRAINING**: Training mode with safe stick movements

#### Assisted Flight Modes  
- **FLY_BY_WIRE_A**: Attitude stabilization with airspeed protection
- **FLY_BY_WIRE_B**: Altitude and speed control with pilot input
- **CRUISE**: Heading and altitude hold with throttle control

#### Autonomous Modes
- **AUTO**: Full autonomous mission execution
- **RTL**: Return to launch location with automatic landing
- **LOITER**: Circular loiter at current location
- **GUIDED**: Ground control station guided navigation

#### VTOL Modes (Quadplane)
- **QSTABILIZE**: VTOL attitude stabilization
- **QHOVER**: VTOL altitude-controlled hover
- **QLOITER**: VTOL position-controlled loiter
- **QLAND**: VTOL autonomous landing
- **QRTL**: VTOL return to launch and land

### Mode State Management

```mermaid
stateDiagram-v2
    [*] --> INITIALISING
    
    INITIALISING --> MANUAL: System Ready
    
    MANUAL --> STABILIZE: Mode Switch
    MANUAL --> FBWA: Mode Switch
    MANUAL --> AUTO: Mode Switch
    
    STABILIZE --> MANUAL: Mode Switch
    STABILIZE --> CRUISE: Mode Switch
    STABILIZE --> RTL: Failsafe
    
    FBWA --> FBWB: Mode Switch
    FBWA --> AUTO: Mode Switch
    FBWA --> RTL: Failsafe
    
    AUTO --> RTL: Mission Complete
    AUTO --> GUIDED: GCS Command
    AUTO --> RTL: Failsafe
    
    RTL --> LOITER: Home Reached
    RTL --> AUTO: Resume Mission
    
    LOITER --> GUIDED: GCS Command
    LOITER --> AUTO: Mission Resume
    
    GUIDED --> AUTO: Mission Upload
    GUIDED --> RTL: Return Home
    
    note right of AUTO
        Autonomous mission execution
        with waypoint navigation
    end note
    
    note right of RTL
        Emergency return with
        automatic landing
    end note
```

## Navigation System Architecture

### Navigation Controller Integration

```mermaid
graph TB
    subgraph "Navigation System Architecture"
        subgraph "Mission Management"
            A1[Mission Commands<br/>Waypoints, Actions]
            A2[Mission State Machine<br/>Command Sequencing]
            A3[Mission Validation<br/>Safety Checks]
        end
        
        subgraph "Path Planning"
            B1[L1 Guidance<br/>Lateral Navigation]
            B2[Loiter Management<br/>Circular Patterns]
            B3[Cross-track Correction<br/>Path Following]
        end
        
        subgraph "Speed/Altitude Control"
            C1[TECS Energy Management<br/>Total Energy Control]
            C2[Airspeed Targets<br/>Mode-specific Speeds]
            C3[Altitude Management<br/>Climb/Descent Profiles]
        end
        
        subgraph "Position Estimation"
            D1[GPS Position<br/>L1/RTK Receivers]
            D2[EKF State Estimation<br/>Sensor Fusion]
            D3[Terrain Database<br/>Ground Following]
        end
        
        subgraph "Safety Integration"
            E1[Geofence Monitoring<br/>Boundary Enforcement]
            E2[Obstacle Avoidance<br/>ADSB, Proximity]
            E3[Failsafe Navigation<br/>Emergency Procedures]
        end
    end
    
    A1 --> A2
    A2 --> A3
    A3 --> B1
    
    B1 --> B2
    B2 --> B3
    B3 --> C1
    
    C1 --> C2
    C2 --> C3
    C3 --> D1
    
    D1 --> D2
    D2 --> D3
    D3 --> E1
    
    E1 --> E2
    E2 --> E3
```

### Key Navigation Functions

#### Waypoint Following
**Implementation**: L1 navigation controller with adaptive guidance
**Features**:
- Configurable cross-track correction with wind compensation
- Smooth path following with minimal overshoot
- Support for complex mission sequences with turn optimization

#### Loiter Management
**Implementation**: `loiter_angle_update()` and `loiter_angle_reset()`
**Features**:
- Precise circular flight patterns with turn counting
- Altitude achievement monitoring for complex loiter scenarios
- Direction-aware angle accumulation (clockwise/counterclockwise)

#### Energy Management
**Implementation**: TECS (Total Energy Control System)
**Features**:
- Optimal airspeed and altitude coordination
- Energy state management for fuel efficiency
- Stall prevention through energy monitoring

## VTOL Integration Architecture

### QuadPlane System Design

The QuadPlane system provides comprehensive VTOL functionality through a hybrid architecture that seamlessly integrates multirotor and fixed-wing flight capabilities:

```mermaid
graph TB
    subgraph "QuadPlane VTOL Architecture"
        subgraph "Flight Mode Integration"
            A1[Fixed-Wing Modes<br/>MANUAL, FBWA, AUTO]
            A2[VTOL Modes<br/>QSTABILIZE, QHOVER, QLOITER]
            A3[Transition Management<br/>Forward ↔ VTOL Flight]
        end
        
        subgraph "Control System Integration"
            B1[Fixed-Wing Controllers<br/>Roll/Pitch/Yaw PIDs]
            B2[Multirotor Controllers<br/>AC_AttitudeControl_Multi]
            B3[Position Control<br/>AC_PosControl]
            B4[Transition Controllers<br/>Smooth Mode Changes]
        end
        
        subgraph "Motor Management"
            C1[Lift Motors<br/>Vertical Thrust]
            C2[Push/Pull Motors<br/>Forward Thrust]
            C3[Tilt Mechanisms<br/>Vectored Thrust]
            C4[Motor Mixing<br/>Combined Control]
        end
        
        subgraph "Configuration Support"
            D1[Traditional QuadPlane<br/>Separate Lift/Thrust]
            D2[Tailsitter<br/>Vertical Takeoff/Landing]
            D3[Tiltrotor<br/>Vectoring Motors]
            D4[Custom Configurations<br/>Hybrid Designs]
        end
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    B1 --> C1
    B2 --> C2
    B3 --> C3
    B4 --> C4
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
```

### VTOL Configuration Types

#### Traditional QuadPlane (SLT - Separate Lift and Thrust)
- **Architecture**: Independent multirotor lift motors + forward pusher/puller
- **Advantages**: Proven reliability, simple control algorithms
- **Use Cases**: Most common configuration for research and commercial applications

#### Tailsitter Configuration
- **Architecture**: Aircraft takes off/lands vertically on tail
- **Advantages**: Compact design, same motors for lift and thrust  
- **Challenges**: Complex transition control, attitude management

#### Tiltrotor Configuration
- **Architecture**: Motors tilt between vertical and horizontal positions
- **Advantages**: Efficient forward flight with vectored thrust
- **Challenges**: Complex mechanical systems, advanced control algorithms

### Transition State Management

```mermaid
stateDiagram-v2
    [*] --> VTOL_Mode
    
    VTOL_Mode --> Transition_FW: Airspeed Achieved
    Transition_FW --> Fixed_Wing: Transition Complete
    
    Fixed_Wing --> Transition_VTOL: Speed Below Threshold
    Transition_VTOL --> VTOL_Mode: Hover Established
    
    VTOL_Mode --> Emergency_FW: Motor Failure
    Fixed_Wing --> Emergency_VTOL: Fixed Wing Failure
    
    Emergency_FW --> Fixed_Wing: Emergency Transition
    Emergency_VTOL --> VTOL_Mode: Emergency Hover
    
    note right of Transition_FW
        - Lift motors reduce thrust
        - Forward motor increases
        - Control surfaces become active
        - Airspeed monitoring
    end note
    
    note left of Transition_VTOL
        - Forward motor reduces thrust
        - Lift motors increase thrust
        - Multirotor control active
        - Position hold engaged
    end note
```

## Data Flow Architecture

### Sensor Data Processing Pipeline

```mermaid
graph LR
    subgraph "Sensor Input Processing"
        A1[IMU Sensors<br/>8kHz Rate]
        A2[GPS Receivers<br/>5-10Hz Rate]
        A3[Barometer<br/>50Hz Rate]
        A4[Compass<br/>75Hz Rate]
        A5[Rangefinder<br/>20Hz Rate]
        A6[Airspeed<br/>25Hz Rate]
    end
    
    subgraph "Sensor Fusion Layer"
        B1[EKF2/EKF3<br/>Navigation Filter]
        B2[AHRS System<br/>Attitude Reference]
        B3[Sensor Health Monitor<br/>Failure Detection]
    end
    
    subgraph "State Estimation"
        C1[Position Estimate<br/>Lat/Lon/Alt]
        C2[Velocity Estimate<br/>3D Velocity Vector]
        C3[Attitude Estimate<br/>Roll/Pitch/Yaw]
        C4[Angular Rate<br/>Body Frame Rates]
    end
    
    subgraph "Control System Input"
        D1[Navigation Controller<br/>L1 Guidance]
        D2[Attitude Controllers<br/>PID Loops]
        D3[Energy Management<br/>TECS System]
        D4[Motor Mixing<br/>Actuator Commands]
    end
    
    A1 --> B1
    A2 --> B1
    A3 --> B1
    A4 --> B2
    A5 --> B3
    A6 --> B3
    
    B1 --> C1
    B1 --> C2
    B2 --> C3
    B2 --> C4
    
    C1 --> D1
    C2 --> D1
    C3 --> D2
    C4 --> D2
    
    D1 --> D3
    D2 --> D3
    D3 --> D4
```

### Control Loop Data Flow

```mermaid
sequenceDiagram
    participant Sensors as Sensor Layer
    participant EKF as State Estimation
    participant Nav as Navigation
    participant Attitude as Attitude Control
    participant Motors as Motor Output
    
    Note over Sensors,Motors: Main Control Loop (400Hz)
    
    loop Every 2.5ms
        Sensors->>EKF: Raw sensor data
        EKF->>EKF: Kalman filter update
        EKF->>Nav: Position/velocity estimate
        Nav->>Nav: Calculate desired attitude
        Nav->>Attitude: Attitude targets
        Attitude->>Attitude: PID control calculation
        Attitude->>Motors: Motor commands
        Motors->>Motors: PWM/DShot output
    end
    
    Note over Sensors,Motors: Navigation Update (50Hz)
    
    loop Every 20ms
        Nav->>Nav: Waypoint navigation
        Nav->>Nav: Cross-track correction
        Nav->>Nav: L1 guidance update
    end
    
    Note over Sensors,Motors: Telemetry/Logging (10Hz)
    
    loop Every 100ms
        EKF->>EKF: Log state data
        Nav->>Nav: Mission progress
        Attitude->>Attitude: Performance metrics
    end
```

## Integration Patterns

### Component Communication Patterns

#### Publisher-Subscriber Pattern
- **Sensor Data Distribution**: Sensors publish data consumed by multiple subsystems
- **Mode Change Notifications**: Flight mode changes published to all interested components
- **Status Updates**: System health and performance metrics distributed system-wide

#### Command Pattern
- **Mission Commands**: Encapsulated mission waypoints and actions
- **Mode Transitions**: Structured commands for safe mode changes
- **Parameter Updates**: Validated parameter modification commands

#### Observer Pattern
- **Failsafe Monitoring**: Multiple systems observe critical parameters
- **Sensor Health**: Health status changes propagated to dependent systems
- **Battery Monitoring**: Power state changes observed by multiple subsystems

### External System Integration

```mermaid
graph TB
    subgraph "ArduPlane Core"
        AP[ArduPlane Main Loop]
        MS[Mode System]
        NS[Navigation System]
        CS[Control System]
    end
    
    subgraph "Ground Control Station"
        GCS[Mission Planner/QGroundControl]
        MAV[MAVLink Protocol]
        TEL[Telemetry Radio]
    end
    
    subgraph "Companion Computer"
        CC[Linux Computer]
        ROS[ROS 2 Integration]
        DDS[DDS-XRCE Bridge]
    end
    
    subgraph "External Sensors"
        RTK[RTK GPS Base]
        WX[Weather Station]
        ADS[ADS-B Receiver]
    end
    
    subgraph "Simulation Environment"
        SITL[Software in the Loop]
        JSB[JSBSim Physics]
        GAZ[Gazebo Integration]
    end
    
    AP <-->|MAVLink 2.0| MAV
    MAV <--> GCS
    MAV <--> TEL
    
    AP <-->|Serial/MAVLink| CC
    CC <--> ROS
    CC <--> DDS
    
    AP <-->|RTCM3/Serial| RTK
    AP <-->|Serial Protocol| WX
    AP <-->|ADS-B Protocol| ADS
    
    AP <-->|UDP/TCP| SITL
    SITL <--> JSB
    SITL <--> GAZ
```

### Communication Protocols

#### MAVLink 2.0 Integration
- **Bidirectional Communication**: Commands, telemetry, and parameter synchronization
- **Message Signing**: Cryptographic authentication for secure operations
- **Multi-channel Support**: Simultaneous connections to multiple ground stations

#### DroneCAN/UAVCAN Integration
- **CAN Bus Network**: Distributed sensor and actuator communication
- **Auto-discovery**: Automatic device enumeration and configuration
- **Redundancy Support**: Multiple CAN interfaces for failover protection

#### ROS 2 Integration
- **DDS-XRCE Protocol**: Resource-constrained DDS implementation
- **Topic/Service Bridge**: Standard robotics ecosystem integration
- **Real-time Compatibility**: Deterministic communication with RT constraints

## Safety Architecture Integration

### Multi-Layer Safety Systems

```mermaid
graph TB
    subgraph "Safety Architecture Layers"
        subgraph "Hardware Safety"
            H1[Watchdog Timers<br/>Hardware Reset]
            H2[Redundant Sensors<br/>IMU, GPS, Power]
            H3[Emergency Cutoff<br/>Motor Disable]
        end
        
        subgraph "Software Safety"
            S1[Pre-arm Checks<br/>System Validation]
            S2[Runtime Monitoring<br/>Continuous Health]
            S3[Failsafe Actions<br/>Emergency Procedures]
        end
        
        subgraph "Mission Safety"
            M1[Geofence Monitoring<br/>Boundary Enforcement]
            M2[Collision Avoidance<br/>ADSB Integration]
            M3[Weather Monitoring<br/>Wind/Turbulence]
        end
        
        subgraph "Communication Safety"
            C1[RC Failsafe<br/>Transmitter Loss]
            C2[GCS Failsafe<br/>Telemetry Loss]
            C3[GPS Failsafe<br/>Navigation Loss]
        end
    end
    
    H1 --> S1
    H2 --> S2
    H3 --> S3
    
    S1 --> M1
    S2 --> M2
    S3 --> M3
    
    M1 --> C1
    M2 --> C2
    M3 --> C3
```

### Failsafe Response Hierarchy

1. **Detection Phase**: Continuous monitoring of critical systems
2. **Assessment Phase**: Evaluate failure severity and available options
3. **Action Phase**: Execute appropriate recovery procedure
4. **Recovery Phase**: Return to normal operations or safe termination

## Performance Characteristics

### Real-Time Performance Requirements

| System Component | Update Rate | Latency Requirement | Critical Path |
|-----------------|-------------|-------------------|--------------|
| Attitude Control | 400-8000Hz | <2.5ms total | IMU → Control → Actuator |
| Navigation Update | 50-400Hz | <20ms | GPS → EKF → L1 → Attitude |
| Mission Processing | 10Hz | <100ms | Mission → Navigation → Control |
| Failsafe Monitoring | 50Hz | <20ms | Sensor → Detection → Action |
| Telemetry Output | 1-50Hz | <50ms | State → MAVLink → Radio |

### Resource Utilization

- **CPU Usage**: <80% average, <95% peak for stable operation
- **Memory Allocation**: Static allocation within platform constraints
- **Flash Storage**: Modular compilation enabling deployment on resource-constrained hardware
- **Communication Bandwidth**: Adaptive rate control based on link capacity

## Development and Testing Integration

### Software-in-the-Loop (SITL) Architecture

```mermaid
graph TB
    subgraph "SITL Testing Environment"
        subgraph "ArduPlane Core"
            AP[ArduPlane Firmware<br/>Unmodified Code]
            HAL[SITL HAL Backend<br/>Simulation Adapter]
        end
        
        subgraph "Physics Simulation"
            JSB[JSBSim Flight Dynamics<br/>Aircraft Physics]
            ENV[Environment Model<br/>Wind, Terrain, Weather]
            SEN[Sensor Simulation<br/>GPS, IMU, Noise]
        end
        
        subgraph "External Interface"
            GCS[Ground Control Station<br/>Mission Planner]
            NET[Network Interface<br/>UDP/TCP]
            LOG[Data Logging<br/>Analysis Tools]
        end
    end
    
    AP <--> HAL
    HAL <--> JSB
    JSB <--> ENV
    ENV <--> SEN
    
    AP <--> NET
    NET <--> GCS
    NET <--> LOG
```

### Hardware-in-the-Loop (HIL) Integration

- **Real Hardware**: Actual flight controller with simulated sensors
- **Timing Validation**: Real-time performance verification
- **Hardware Interface Testing**: Complete I/O system validation

## Conclusion

ArduPlane's architecture represents a comprehensive approach to autonomous fixed-wing aircraft control, successfully balancing real-time performance requirements with safety-critical operation needs. The modular, layered design enables support for diverse aircraft configurations while maintaining code reusability and system reliability.

Key architectural strengths include:

- **Proven Scalability**: Supporting over 1 million active installations
- **Safety-Critical Design**: Multi-layer failsafe systems with comprehensive error recovery
- **Cross-Platform Compatibility**: Hardware abstraction enabling diverse deployment targets
- **Extensible Framework**: Modular design supporting continuous feature development
- **Integration Capability**: Comprehensive external system support through standardized protocols

The architecture continues to evolve with contributions from a global development community, ensuring ArduPlane remains at the forefront of autonomous aircraft technology while maintaining the reliability and safety standards required for commercial and research applications.

## References

### Source Code References
- **Source**: `/ArduPlane/Plane.h` - Main vehicle class definition and architecture documentation
- **Source**: `/ArduPlane/Plane.cpp` - Vehicle implementation and lifecycle management
- **Source**: `/ArduPlane/mode.h` - Flight mode system architecture and base class definitions
- **Source**: `/ArduPlane/navigation.cpp` - Navigation system implementation and L1 guidance
- **Source**: `/ArduPlane/Attitude.cpp` - Attitude control system implementation
- **Source**: `/ArduPlane/control_modes.cpp` - Mode-specific control logic implementations
- **Source**: `/ArduPlane/quadplane.h` - VTOL system architecture and integration
- **Source**: `/libraries/AP_Vehicle/` - Base vehicle functionality and common interfaces
- **Source**: `/libraries/AP_L1_Control/` - L1 navigation controller implementation
- **Source**: `/libraries/AP_TECS/` - Total Energy Control System implementation
- **Source**: `/libraries/APM_Control/` - Attitude controller suite (Roll, Pitch, Yaw)

### External Documentation
- ArduPilot Development Guide: https://ardupilot.org/dev/
- ArduPlane User Documentation: https://ardupilot.org/plane/
- MAVLink Protocol Specification: https://mavlink.io/
- ArduPilot Parameter Documentation: https://ardupilot.org/plane/docs/parameters.html

### Related Architecture Documents
- ArduPilot System Architecture Overview (Technical Specification Section 5)
- ArduPilot Integration Architecture (Technical Specification Section 6.3)
- ArduPilot Safety Architecture (Technical Specification Section 6.4)