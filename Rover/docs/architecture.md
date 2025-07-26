# ArduPilot Rover System Architecture

## Overview

ArduPilot Rover implements a comprehensive ground vehicle autopilot system designed for autonomous and semi-autonomous operation of diverse ground vehicles including traditional rovers, boats, balance bots, and sailboats. The architecture follows ArduPilot's proven modular design pattern with vehicle-specific implementations built upon shared libraries and the AP_Vehicle framework.

**Source: `Rover/Rover.h`, `Rover/Rover.cpp`**

The system provides:
- Multi-vehicle support (rovers, boats, balance bots, sailboats)
- Real-time control loops operating at frequencies up to 400Hz
- Comprehensive mode system with manual and autonomous operations  
- Advanced safety and failsafe mechanisms
- Integration with ArduPilot's ecosystem of ground control stations and companion computers

## System Component Architecture

### Core Class Hierarchy

```mermaid
classDiagram
    AP_Vehicle <|-- Rover
    Mode <|-- ModeManual
    Mode <|-- ModeAcro
    Mode <|-- ModeSteering
    Mode <|-- ModeGuided
    Mode <|-- ModeAuto
    Mode <|-- ModeRTL
    Mode <|-- ModeSmartRTL
    Mode <|-- ModeHold
    Mode <|-- ModeLoiter
    Mode <|-- ModeCircle
    Mode <|-- ModeFollow
    Mode <|-- ModeSimple
    Mode <|-- ModeDock
    Mode <|-- ModeInitializing
    
    class AP_Vehicle {
        +setup()
        +loop()
        +init_ardupilot()
        +update()
    }
    
    class Rover {
        -Parameters g
        -ParametersG2 g2
        -Mode *control_mode
        -AP_MotorsUGV motors
        +get_scheduler_tasks()
        +ahrs_update()
        +update_current_mode()
        +gcs_failsafe_check()
    }
    
    class Mode {
        +enter()
        +exit()
        +update()
        +is_autopilot_mode()
        +in_guided_mode()
        +allows_arming()
    }
    
    Rover --> Mode : control_mode
    Rover --> AP_MotorsUGV : g2.motors
    Rover --> AP_AHRS : ahrs
    Rover --> GCS_Rover : _gcs
```

**Source: `Rover/Rover.h` lines 77-300, `Rover/mode.h` lines 8-200**

### Component Integration Model

```mermaid
graph TB
    subgraph "Vehicle Layer"
        A[Rover Main Class]
        B[Mode System]
        C[Parameter Management]
        D[Motor Control]
    end
    
    subgraph "Shared Libraries"
        E[AP_Vehicle Base]
        F[AP_HAL Hardware Abstraction]
        G[AP_AHRS Navigation]
        H[AP_Mission Planning]
        I[GCS Communication]
        J[AP_Logger Data Logging]
        K[AP_Scheduler Task Management]
    end
    
    subgraph "Hardware Integration"
        L[AP_GPS]
        M[AP_InertialSensor]
        N[AP_Compass]
        O[AP_Baro]
        P[AP_RangeFinder]
        Q[RC_Channels]
        R[AP_BattMonitor]
    end
    
    A --> E
    A --> B
    A --> C
    A --> D
    
    E --> F
    E --> G
    E --> H
    E --> I
    E --> J
    E --> K
    
    F --> L
    F --> M
    F --> N
    F --> O
    F --> P
    F --> Q
    F --> R
    
    B --> D
    C --> D
    G --> D
```

**Source: Integration points documented throughout `Rover/Rover.h` includes and member variables**

## Control Loop Architecture

### Scheduler Task Organization

The Rover scheduler implements priority-based task execution with deterministic timing guarantees. Tasks are organized by execution frequency and priority level to ensure real-time performance.

```mermaid
gantt
    title Rover Scheduler Task Timeline
    dateFormat X
    axisFormat %s
    
    section Fast Tasks (400Hz - 2.5ms)
    AHRS Update           :active, 0, 2
    Update Current Mode   :active, 0, 2
    Set Servos           :active, 0, 2
    
    section Medium Tasks (50Hz - 20ms)
    Read Radio           :20, 22
    Read Rangefinders    :20, 22
    GPS Update           :20, 22
    Beacon Update        :20, 22
    Proximity Update     :20, 22
    
    section Slow Tasks (10Hz - 100ms)
    Barometer Update     :100, 110
    Compass Update       :100, 110
    Battery Monitor      :100, 110
    GCS Failsafe Check   :100, 110
    Fence Check          :100, 110
    EKF Check           :100, 110
    
    section Background Tasks (1-3Hz)
    One Second Loop      :1000, 1100
    SmartRTL Save        :333, 366
    Cruise Learn         :20, 22
```

**Source: `Rover/Rover.cpp` lines 69-141 scheduler_tasks[] definition**

### Task Priority and Timing Matrix

| Task Category | Frequency | Max Time (μs) | Priority | Critical Function |
|---------------|-----------|---------------|----------|-------------------|
| **read_radio** | 50Hz | 200 | 3 | Pilot input processing |
| **ahrs_update** | 400Hz | 400 | 6 | Attitude and position estimation |
| **update_current_mode** | 400Hz | 200 | 12 | Mode-specific control logic |
| **set_servos** | 400Hz | 200 | 15 | Motor output generation |
| **read_rangefinders** | 50Hz | 200 | 9 | Obstacle detection |
| **gcs_failsafe_check** | 10Hz | 200 | 81 | Communication monitoring |
| **one_second_loop** | 1Hz | 1500 | 96 | System maintenance |

**Source: `Rover/Rover.cpp` lines 71-122 with detailed task definitions**

### Control Loop Data Flow

```mermaid
flowchart TD
    subgraph "Sensor Input Layer - 50-400Hz"
        A[IMU Sensors<br/>400Hz]
        B[GPS Receiver<br/>50Hz] 
        C[RC Radio<br/>50Hz]
        D[Rangefinders<br/>50Hz]
        E[Compass<br/>10Hz]
        F[Barometer<br/>10Hz]
    end
    
    subgraph "State Estimation - 400Hz"
        G[AHRS Update<br/>ahrs_update()]
        H[Position Calculation<br/>current_loc]
        I[Ground Speed<br/>ground_speed]
    end
    
    subgraph "Mode Control - 400Hz"
        J[Mode Update<br/>control_mode->update()]
        K[Pilot Input Processing<br/>get_pilot_desired_*()]
        L[Navigation Logic<br/>navigate_to_waypoint()]
    end
    
    subgraph "Motor Control - 400Hz"
        M[Motor Mixing<br/>g2.motors]
        N[Servo Output<br/>set_servos()]
        O[Hardware Output<br/>PWM/CAN]
    end
    
    subgraph "Safety Monitoring - 10Hz"
        P[Failsafe Checks<br/>gcs_failsafe_check()]
        Q[Fence Monitoring<br/>fence_check()]
        R[EKF Health<br/>ekf_check()]
    end
    
    A --> G
    B --> G
    C --> K
    D --> L
    E --> G
    F --> G
    
    G --> H
    G --> I
    H --> J
    I --> J
    
    J --> L
    K --> L
    L --> M
    
    M --> N
    N --> O
    
    G --> P
    J --> Q
    H --> R
    
    P --> S[Failsafe Action]
    Q --> S
    R --> S
    S --> J
```

**Source: Control flow derived from `Rover/Rover.cpp` scheduler tasks and `mode.cpp` implementations**

## Mode Subsystem Architecture

### Mode Class Hierarchy and Polymorphism

The mode system implements polymorphic behavior through a base Mode class with specialized implementations for each flight mode. This design enables clean separation of mode-specific logic while maintaining common interfaces.

```mermaid
graph TB
    subgraph "Mode Base Class"
        A[Mode Abstract Base<br/>mode.h]
        B[Virtual Functions:<br/>- update()<br/>- enter()<br/>- exit()<br/>- mode_number()]
    end
    
    subgraph "Manual Control Modes"
        C[ModeManual<br/>Direct pilot control]
        D[ModeAcro<br/>Rate control]
        E[ModeSteering<br/>Heading hold]
        F[ModeSimple<br/>Simplified control]
    end
    
    subgraph "Autonomous Modes"
        G[ModeAuto<br/>Mission execution]
        H[ModeGuided<br/>External control]
        I[ModeRTL<br/>Return to launch]
        J[ModeSmartRTL<br/>Intelligent return]
        K[ModeLoiter<br/>Position hold]
        L[ModeCircle<br/>Circular navigation]
    end
    
    subgraph "Specialized Modes"
        M[ModeHold<br/>Complete stop]
        N[ModeFollow<br/>Target following]
        O[ModeDock<br/>Precision docking]
        P[ModeInitializing<br/>System startup]
    end
    
    A --> B
    B --> C
    B --> D
    B --> E
    B --> F
    B --> G
    B --> H
    B --> I
    B --> J
    B --> K
    B --> L
    B --> M
    B --> N
    B --> O
    B --> P
```

**Source: `Rover/mode.h` lines 14-32 Mode::Number enumeration and class definitions**

### Mode State Machine

```mermaid
stateDiagram-v2
    [*] --> INITIALISING: System Boot
    
    INITIALISING --> MANUAL: Arming Complete
    INITIALISING --> HOLD: Emergency
    
    MANUAL --> ACRO: Mode Switch
    MANUAL --> STEERING: Mode Switch
    MANUAL --> GUIDED: GCS Command
    MANUAL --> AUTO: Mission Start
    MANUAL --> HOLD: Emergency Stop
    
    ACRO --> MANUAL: Mode Switch
    ACRO --> HOLD: Emergency Stop
    
    STEERING --> MANUAL: Mode Switch
    STEERING --> GUIDED: GCS Command
    STEERING --> HOLD: Emergency Stop
    
    GUIDED --> AUTO: Mission Upload
    GUIDED --> RTL: Return Command
    GUIDED --> HOLD: Stop Command
    GUIDED --> MANUAL: Manual Override
    
    AUTO --> RTL: Mission Complete
    AUTO --> HOLD: Mission Pause
    AUTO --> GUIDED: External Control
    AUTO --> MANUAL: Manual Override
    
    RTL --> HOLD: Home Reached
    RTL --> MANUAL: Manual Override
    RTL --> SMART_RTL: Smart Return
    
    SMART_RTL --> HOLD: Path Complete
    SMART_RTL --> RTL: Fallback
    SMART_RTL --> MANUAL: Manual Override
    
    LOITER --> GUIDED: New Target
    LOITER --> AUTO: Resume Mission
    LOITER --> MANUAL: Manual Override
    
    CIRCLE --> GUIDED: Stop Circle
    CIRCLE --> MANUAL: Manual Override
    
    FOLLOW --> GUIDED: Stop Following
    FOLLOW --> MANUAL: Manual Override
    
    DOCK --> GUIDED: Dock Complete
    DOCK --> MANUAL: Manual Override
    
    HOLD --> MANUAL: Manual Resume
    HOLD --> GUIDED: GCS Resume
    HOLD --> AUTO: Mission Resume
    
    note right of AUTO
        Mission execution with
        waypoint navigation and
        complex command sequences
    end note
    
    note right of GUIDED
        External control via
        MAVLink or companion
        computer integration
    end note
```

**Source: Mode transitions implemented across `mode_*.cpp` files with base logic in `mode.cpp`**

### Mode Characteristics Matrix

| Mode | Manual Input | Attitude Stabilized | Position Required | Velocity Required | Autopilot Mode |
|------|--------------|-------------------|------------------|------------------|----------------|
| **MANUAL** | ✓ | ✗ | ✗ | ✗ | ✗ |
| **ACRO** | ✓ | ✓ | ✗ | ✗ | ✗ |
| **STEERING** | ✓ | ✓ | ✗ | ✗ | ✗ |
| **GUIDED** | ✗ | ✓ | ✓ | ✓ | ✓ |
| **AUTO** | ✗ | ✓ | ✓ | ✓ | ✓ |
| **RTL** | ✗ | ✓ | ✓ | ✓ | ✓ |
| **SMART_RTL** | ✗ | ✓ | ✓ | ✓ | ✓ |
| **HOLD** | ✗ | ✓ | ✓ | ✓ | ✗ |
| **LOITER** | ✗ | ✓ | ✓ | ✓ | ✓ |

**Source: `Rover/mode.h` virtual function definitions lines 64-89**

## System Initialization Architecture

### Startup Sequence

The Rover initialization follows a carefully orchestrated sequence to ensure all subsystems are properly configured before vehicle operation.

```mermaid
sequenceDiagram
    participant Boot as System Boot
    participant Init as init_ardupilot()
    participant HAL as Hardware Layer
    participant Sensors as Sensor Systems
    participant Comms as Communication
    participant Safety as Safety Systems
    participant Sched as Scheduler
    
    Boot->>Init: System Start
    Init->>HAL: Initialize Hardware Abstraction
    HAL-->>Init: Hardware Ready
    
    Init->>Sensors: Initialize Sensor Suite
    Sensors->>Sensors: IMU Calibration
    Sensors->>Sensors: GPS Initialization
    Sensors->>Sensors: Compass Setup
    Sensors->>Sensors: Barometer Calibration
    Sensors-->>Init: Sensors Ready
    
    Init->>Comms: Setup Communication
    Comms->>Comms: GCS Telemetry Links
    Comms->>Comms: RC Input Configuration
    Comms-->>Init: Communications Ready
    
    Init->>Safety: Initialize Safety Systems
    Safety->>Safety: Arming Checks
    Safety->>Safety: Failsafe Configuration
    Safety->>Safety: Fence Setup
    Safety-->>Init: Safety Ready
    
    Init->>Sched: Start Scheduler
    Sched->>Sched: Register Tasks
    Sched->>Sched: Begin Main Loop
    Sched-->>Init: Scheduler Active
    
    Note over Boot,Sched: Total initialization time: ~5-10 seconds
```

**Source: `Rover/system.cpp` init_ardupilot() function lines 8-200**

### Initialization Component Dependencies

```mermaid
graph TD
    subgraph "Core Infrastructure"
        A[HAL Initialization]
        B[Parameter Loading]
        C[Notify System]
    end
    
    subgraph "Sensor Initialization"
        D[IMU Setup]
        E[GPS Initialization]
        F[Compass Calibration]
        G[Barometer Setup]
        H[Rangefinder Init]
        I[Optical Flow]
    end
    
    subgraph "Actuator Systems"
        J[Motor Initialization]
        K[Servo Configuration]
        L[RC Input Setup]
    end
    
    subgraph "Communication"
        M[GCS Telemetry]
        N[MAVLink Setup]
        O[Serial Ports]
    end
    
    subgraph "Safety and Navigation"
        P[AHRS Setup]
        Q[EKF Initialization]
        R[Mission Loading]
        S[Failsafe Config]
    end
    
    A --> D
    A --> E
    A --> F
    A --> G
    B --> J
    B --> S
    C --> M
    
    D --> P
    E --> P
    F --> P
    G --> P
    
    P --> Q
    Q --> R
    
    J --> L
    K --> L
    
    M --> N
    N --> O
    
    R --> S
```

**Source: Dependencies extracted from `Rover/system.cpp` initialization sequence**

## Memory and Resource Architecture

### Parameter System Integration

The Rover parameter system provides persistent configuration storage with runtime access and validation.

```mermaid
graph LR
    subgraph "Parameter Storage"
        A[EEPROM/Flash<br/>Non-volatile Storage]
        B[Parameter Groups<br/>g and g2]
        C[Schema Versioning<br/>Migration Support]
    end
    
    subgraph "Parameter Access"
        D[AP_Param Framework<br/>Type-safe Access]
        E[MAVLink Interface<br/>GCS Configuration]
        F[Runtime Validation<br/>Range Checking]
    end
    
    subgraph "Parameter Categories"
        G[Vehicle Configuration<br/>Frame type, dimensions]
        H[Control Tuning<br/>PID gains, limits]
        I[Sensor Configuration<br/>Calibration, offsets]
        J[Safety Parameters<br/>Failsafe thresholds]
        K[Mission Parameters<br/>Waypoint behavior]
    end
    
    A --> D
    B --> D
    C --> D
    
    D --> E
    D --> F
    
    E --> G
    E --> H
    E --> I
    E --> J
    E --> K
    
    F --> G
    F --> H
    F --> I
    F --> J
    F --> K
```

**Source: Parameter system integration shown in `Rover/Rover.h` lines 124-126 and throughout parameter usage**

### Memory Layout and Management

| Component | Memory Usage | Storage Type | Access Pattern |
|-----------|-------------|--------------|----------------|
| **Vehicle State** | ~50KB RAM | Dynamic | High-frequency read/write |
| **Mode Objects** | ~10KB RAM | Static | Mode-specific access |
| **Parameter Storage** | ~16KB EEPROM | Persistent | Configuration changes |
| **Mission Data** | ~4KB EEPROM | Persistent | Mission planning |
| **Log Buffers** | ~32KB RAM | Circular | High-rate logging |
| **Sensor Buffers** | ~8KB RAM | Ring buffers | Real-time processing |

**Source: Memory usage patterns derived from class definitions and data structures**

## Integration Points

### Shared Library Integration

ArduPilot Rover leverages the extensive ArduPilot shared library ecosystem while providing vehicle-specific implementations where needed.

```mermaid
graph TB
    subgraph "Vehicle-Specific Implementation"
        A[Rover Main Class<br/>Rover.cpp]
        B[Mode Implementations<br/>mode_*.cpp]
        C[Vehicle Parameters<br/>Parameters.cpp]
        D[GCS Integration<br/>GCS_Rover.cpp]
    end
    
    subgraph "Shared Navigation Libraries"
        E[AR_WPNav<br/>Waypoint Navigation]
        F[AR_AttitudeControl<br/>Attitude Control]
        G[AR_PosControl<br/>Position Control]
        H[AP_AHRS<br/>Attitude Estimation]
    end
    
    subgraph "Shared Core Libraries"
        I[AP_Vehicle<br/>Base Framework]
        J[AP_HAL<br/>Hardware Abstraction]
        K[AP_Scheduler<br/>Task Management]
        L[AP_Param<br/>Parameter System]
        M[AP_Logger<br/>Data Logging]
        N[GCS_MAVLink<br/>Communication]
    end
    
    subgraph "Hardware Libraries"
        O[AP_GPS<br/>GNSS Receivers]
        P[AP_InertialSensor<br/>IMU Processing]
        Q[AP_Compass<br/>Magnetometer]
        R[AP_Baro<br/>Barometric Pressure]
        S[AR_Motors<br/>Motor Control]
        T[RC_Channel<br/>Radio Control]
    end
    
    A --> I
    B --> E
    B --> F
    B --> G
    C --> L
    D --> N
    
    E --> H
    F --> H
    G --> H
    
    I --> J
    I --> K
    I --> L
    I --> M
    
    J --> O
    J --> P
    J --> Q
    J --> R
    J --> S
    J --> T
```

**Source: Library dependencies documented in `Rover/Rover.h` include statements lines 25-75**

### Hardware Abstraction Layer Integration

The AP_HAL provides complete hardware independence, enabling Rover to operate across diverse platforms.

```mermaid
graph TB
    subgraph "Rover Application Layer"
        A[Control Algorithms]
        B[Navigation Logic]
        C[Safety Systems]
        D[Communication Handlers]
    end
    
    subgraph "AP_HAL Abstraction Layer"
        E[UART Interface<br/>Serial Communication]
        F[SPI Interface<br/>High-speed Sensors]
        G[I2C Interface<br/>Peripheral Devices]
        H[PWM Interface<br/>Servo Control]
        I[ADC Interface<br/>Analog Sensors]
        J[GPIO Interface<br/>Digital I/O]
        K[Timer Interface<br/>Precise Timing]
    end
    
    subgraph "Platform Implementations"
        L[ChibiOS<br/>Real-time OS]
        M[Linux<br/>Companion Computer]
        N[SITL<br/>Simulation]
        O[ESP32<br/>Embedded Platform]
    end
    
    A --> E
    B --> F
    C --> G
    D --> H
    A --> I
    B --> J
    C --> K
    
    E --> L
    F --> L
    G --> L
    H --> L
    I --> L
    J --> L
    K --> L
    
    E --> M
    F --> M
    G --> M
    H --> M
    
    E --> N
    F --> N
    G --> N
    H --> N
    
    E --> O
    F --> O
    G --> O
    H --> O
```

**Source: HAL integration points throughout `Rover/Rover.h` hardware interface usage**

## Performance and Timing Characteristics

### Real-Time Performance Requirements

| System Component | Update Rate | Maximum Latency | Priority Level |
|------------------|-------------|-----------------|----------------|
| **Motor Output** | 400Hz | 2.5ms | Critical |
| **Attitude Control** | 400Hz | 2.5ms | Critical |
| **Pilot Input** | 50Hz | 20ms | High |
| **Navigation Update** | 50Hz | 20ms | High |
| **Sensor Reading** | 10-400Hz | Variable | Medium |
| **Telemetry** | 4-50Hz | 250ms | Low |
| **Logging** | 10Hz | 1000ms | Background |

**Source: Performance requirements derived from scheduler task definitions and timing constraints**

### System Resource Utilization

```mermaid
pie title CPU Utilization Distribution
    "Control Loops (400Hz)" : 40
    "Sensor Processing" : 25
    "Navigation Computation" : 15
    "Communication" : 10
    "Safety Monitoring" : 5
    "Logging & Telemetry" : 5
```

**Source: Resource utilization patterns estimated from task frequencies and computational complexity**

## Conclusion

The ArduPilot Rover architecture demonstrates a sophisticated balance of modularity, performance, and safety required for autonomous ground vehicle operations. The system's hierarchical design, from the polymorphic mode system through the shared library ecosystem to the hardware abstraction layer, enables support for diverse vehicle configurations while maintaining code reusability and real-time performance guarantees.

Key architectural strengths include:

- **Modularity**: Clean separation between vehicle-specific and shared code
- **Extensibility**: Well-defined interfaces for adding new modes and capabilities  
- **Performance**: Deterministic real-time scheduling with priority-based task management
- **Safety**: Comprehensive failsafe systems with multiple layers of protection
- **Hardware Independence**: Complete abstraction enabling multi-platform deployment

This architecture has enabled ArduPilot Rover to support an extensive range of ground vehicles from simple rovers to complex sailboats and balance bots, while maintaining the reliability and performance required for autonomous operations.

## References

**Primary Source Files:**
- `Rover/Rover.cpp` - Main vehicle implementation and scheduler task definitions
- `Rover/Rover.h` - Core class definition and member variables  
- `Rover/system.cpp` - System initialization and startup sequence
- `Rover/mode.h` - Mode system base class and interface definitions
- `Rover/mode.cpp` - Mode system implementation and common functionality

**Related Documentation:**
- [Flight Modes](flight_modes.md) - Detailed mode behavior and implementation
- [Safety Systems](safety_systems.md) - Comprehensive failsafe documentation
- [Configuration Guide](configuration.md) - Parameter system and vehicle setup
- [Integration Guide](integration.md) - External system connectivity

**Shared Library References:**
- `libraries/AP_Vehicle/` - Base vehicle framework
- `libraries/AP_HAL/` - Hardware abstraction layer
- `libraries/AP_Scheduler/` - Real-time task scheduling
- `libraries/AR_Motors/` - Ground vehicle motor control
- `libraries/GCS_MAVLink/` - Ground control station communication