# AntennaTracker System Architecture Overview

## Overview

The ArduPilot AntennaTracker is a specialized autonomous vehicle control system designed to maintain continuous orientation of directional antennas toward moving targets. As a dedicated AP_Vehicle subclass within the ArduPilot ecosystem, it provides precise pan/tilt control for ground-based antenna tracking applications including FPV video links, telemetry relay stations, and communication range extension systems.

**Source Reference**: [AntennaTracker/Tracker.h:58-232](AntennaTracker/Tracker.h)

### Primary Functions

- **Autonomous Target Tracking**: Maintains antenna orientation toward moving vehicles using real-time position data
- **Multi-Mode Operation**: Supports manual control, autonomous tracking, scanning, and guided positioning modes
- **Servo Control**: Provides precise pan (yaw) and tilt (pitch) control with configurable mechanical limits
- **Communication Integration**: Interfaces with ground control stations and target vehicles via MAVLink protocol
- **Sensor Fusion**: Integrates GPS, compass, and IMU data for accurate position and orientation tracking

### Operational Context

The AntennaTracker operates as a stationary ground-based system that receives position updates from airborne or mobile vehicles via telemetry links. It continuously calculates bearing, distance, and elevation angles to maintain optimal antenna pointing for maximum link quality and range.

## Architecture

### System Position in ArduPilot Ecosystem

```mermaid
graph TB
    subgraph "ArduPilot Ecosystem"
        subgraph "Vehicle Types"
            AP[ArduPlane]
            AC[ArduCopter] 
            AR[ArduRover]
            AS[ArduSub]
            AT[AntennaTracker]
            AB[Blimp]
        end
        
        subgraph "Shared Infrastructure"
            APV[AP_Vehicle Base Class]
            APH[AP_HAL Hardware Abstraction]
            APS[AP_Scheduler Task Management]
            APL[AP_Logger Data Recording]
            APMAV[GCS MAVLink Communication]
        end
        
        subgraph "External Systems"
            GCS[Ground Control Station]
            TV[Target Vehicle]
            RT[RTK GPS Base]
        end
    end
    
    APV --> AP
    APV --> AC
    APV --> AR
    APV --> AS
    APV --> AT
    APV --> AB
    
    APH --> APV
    APS --> APV
    APL --> APV
    APMAV --> APV
    
    AT -.->|Tracks| TV
    AT <-->|Telemetry| GCS
    AT <-->|Corrections| RT
    
    TV -->|Position Updates| AT
    GCS -->|Commands| AT
    
    style AT fill:#e1f5fe,stroke:#01579b,stroke-width:3px
    style TV fill:#fff3e0,stroke:#e65100
    style GCS fill:#f3e5f5,stroke:#4a148c
```

**Source Reference**: [AntennaTracker/Tracker.h:58](AntennaTracker/Tracker.h)

### High-Level System Architecture

```mermaid
graph TB
    subgraph "AntennaTracker Core Architecture"
        subgraph "Application Layer"
            TM[Tracker Main Controller]
            MS[Mode System]
            TA[Tracking Algorithms]
            SC[Servo Control]
        end
        
        subgraph "Control & Navigation Layer"
            PS[Position Estimation]
            BC[Bearing Calculation]
            PC[PID Controllers]
            SM[Servo Mixers]
        end
        
        subgraph "Communication Layer"
            MAV[MAVLink Handler]
            GCS_I[GCS Interface]
            TEL[Telemetry System]
            PAR[Parameter Management]
        end
        
        subgraph "Sensor Integration Layer"
            GPS[GPS Receiver]
            COMP[Compass/Magnetometer]
            IMU[Inertial Measurement Unit]
            AHRS[Attitude & Heading Reference]
        end
        
        subgraph "Hardware Abstraction Layer"
            HAL[AP_HAL Interface]
            UART[Serial Communications]
            PWM[Servo Outputs]
            ADC[Analog Inputs]
        end
        
        subgraph "Hardware Layer"
            MCU[Flight Controller MCU]
            SERVO[Pan/Tilt Servos]
            RADIO[Telemetry Radio]
            POWER[Power Supply]
        end
    end
    
    TM --> MS
    TM --> TA
    TM --> SC
    
    MS --> PS
    TA --> BC
    SC --> PC
    SC --> SM
    
    MAV --> GCS_I
    GCS_I --> TEL
    TEL --> PAR
    
    PS --> GPS
    BC --> COMP
    PC --> IMU
    AHRS --> GPS
    AHRS --> COMP
    AHRS --> IMU
    
    HAL --> UART
    HAL --> PWM
    HAL --> ADC
    
    UART --> RADIO
    PWM --> SERVO
    HAL --> MCU
    SERVO --> MCU
    RADIO --> MCU
    POWER --> MCU
    
    style TM fill:#e8f5e8,stroke:#2e7d32,stroke-width:2px
    style MS fill:#e3f2fd,stroke:#1565c0,stroke-width:2px
    style TA fill:#fff3e0,stroke:#ef6c00,stroke-width:2px
    style SC fill:#fce4ec,stroke:#c2185b,stroke-width:2px
```

**Source References**: 
- [AntennaTracker/Tracker.cpp:50-67](AntennaTracker/Tracker.cpp) - Task scheduling
- [AntennaTracker/tracking.cpp:7-80](AntennaTracker/tracking.cpp) - Tracking algorithms
- [AntennaTracker/servos.cpp](AntennaTracker/servos.cpp) - Servo control implementation

## Key Components

### Tracker Main Controller

**Purpose**: Central orchestrator managing all AntennaTracker subsystems and lifecycle operations.

**Core Responsibilities**:
- Task scheduling at configurable rates (1Hz to 50Hz)
- System initialization and configuration management  
- Mode transition control and validation
- Sensor health monitoring and failsafe coordination
- Integration with ArduPilot shared libraries

**Key Interfaces**:
- `setup()` / `loop()`: Main lifecycle callbacks with deterministic timing
- `set_mode()` / `get_mode()`: Flight mode management with safety validation
- `update_tracking()`: 50Hz tracking computation and servo command generation
- `arm_servos()` / `disarm_servos()`: Servo safety control

**Implementation Location**: [AntennaTracker/Tracker.h:58-232](AntennaTracker/Tracker.h)

### Mode System

**Purpose**: Implements behavioral strategy pattern for different operational modes.

**Mode Hierarchy**:
```mermaid
classDiagram
    class Mode {
        <<abstract>>
        +Number number()
        +String name()
        +Boolean requires_armed_servos()
        +void update()
        #void update_auto()
        #void update_scan()
    }
    
    class ModeManual {
        +void update()
    }
    class ModeAuto {
        +void update()
    }
    class ModeScan {
        +void update()
    }
    class ModeGuided {
        -Quaternion _target_att
        +void update()
        +void set_angle()
    }
    class ModeServoTest {
        +void set_servo()
    }
    class ModeStop {
        +void update()
    }
    class ModeInitialising {
        +void update()
    }
    
    Mode <|-- ModeManual
    Mode <|-- ModeAuto
    Mode <|-- ModeScan
    Mode <|-- ModeGuided
    Mode <|-- ModeServoTest
    Mode <|-- ModeStop
    Mode <|-- ModeInitialising
```

**Mode Descriptions**:
- **MANUAL**: Direct RC control of pan/tilt servos
- **AUTO**: Autonomous tracking with scan fallback when target lost
- **SCAN**: Systematic search pattern within configured limits
- **GUIDED**: External command-driven positioning (e.g., GCS control)
- **SERVOTEST**: Direct PWM testing for calibration
- **STOP**: Maintain current position
- **INITIALISING**: System startup state

**Source Reference**: [AntennaTracker/mode.h:6-106](AntennaTracker/mode.h)

### Tracking Algorithms

**Purpose**: Core position estimation and servo command computation running at 50Hz.

**Algorithm Components**:

**Vehicle Position Estimation** (`update_vehicle_pos_estimate()`):
- Extrapolates target position during telemetry gaps using velocity vectors
- Implements 5-second timeout for target loss detection
- Provides smooth position interpolation for consistent tracking

**Bearing and Distance Calculation** (`update_bearing_and_distance()`):
- Computes great-circle bearing from tracker to target
- Calculates ground distance using GPS coordinates
- Determines elevation angle based on altitude difference

**Tracking Control Loop**:
```mermaid
sequenceDiagram
    participant TL as Tracking Loop (50Hz)
    participant PE as Position Estimator
    participant BC as Bearing Calculator
    participant SC as Servo Controller
    participant HW as Hardware
    
    loop Every 20ms
        TL->>PE: update_vehicle_pos_estimate()
        PE->>PE: Extrapolate target position
        TL->>BC: update_bearing_and_distance()
        BC->>BC: Calculate bearing/elevation
        TL->>SC: Apply current mode logic
        SC->>SC: Compute servo commands
        SC->>HW: Output PWM signals
    end
```

**Source Reference**: [AntennaTracker/tracking.cpp:7-80](AntennaTracker/tracking.cpp)

### Servo Control System

**Purpose**: Precise pan/tilt actuator control with multiple drive modes and safety limits.

**Control Modes**:
- **Position Mode**: Closed-loop PID control to target angles
- **Continuous Rotation**: Speed-controlled rotation for unlimited travel
- **On/Off Mode**: Binary positioning with deadband control

**Safety Features**:
- Mechanical limit enforcement with integrator reset
- Servo arming/disarming with configurable PWM behavior
- Low-pass filtering for smooth motion (0.1Hz cutoff)
- Emergency stop capability via mode transitions

**PID Control Architecture**:
```mermaid
graph LR
    subgraph "PID Control Loop"
        A[Target Angle] --> B[Angle Error]
        B --> C[PID Controller]
        C --> D[Servo Command]
        D --> E[Low-Pass Filter]
        E --> F[PWM Output]
        F --> G[Physical Servo]
        G --> H[Current Angle]
        H --> B
    end
    
    subgraph "Safety Limits"
        I[Min/Max Limits] --> C
        J[Integrator Reset] --> C
        K[Rate Limiting] --> E
    end
```

**Source Reference**: [AntennaTracker/servos.cpp](AntennaTracker/servos.cpp)

### MAVLink Communication Integration

**Purpose**: Bidirectional communication with ground control stations and target vehicles.

**Message Processing**:
- **Incoming**: Position updates, commands, parameter changes, mission uploads
- **Outgoing**: Status telemetry, navigation data, system health, debug information

**Key Message Types**:
- `GLOBAL_POSITION_INT`: Target vehicle position updates (primary tracking data)
- `NAV_CONTROLLER_OUTPUT`: Current pointing angles and navigation status  
- `SCALED_PRESSURE`: Barometric altitude data for elevation calculation
- `MANUAL_CONTROL`: Direct servo positioning commands
- `AVAILABLE_MODES`: Mode enumeration for ground station display

**Communication Architecture**:
```mermaid
graph TB
    subgraph "MAVLink Communication Flow"
        subgraph "Incoming Messages"
            A[Target Vehicle] -->|GLOBAL_POSITION_INT| B[Position Handler]
            C[Ground Control] -->|Commands| D[Command Handler]
            E[Base Station] -->|RTCM3| F[GPS Corrections]
        end
        
        subgraph "Message Processing"
            B --> G[Tracking Update]
            D --> H[Mode Control]
            F --> I[Position Accuracy]
        end
        
        subgraph "Outgoing Messages"
            G --> J[NAV_CONTROLLER_OUTPUT]
            H --> K[HEARTBEAT]
            I --> L[System Status]
        end
        
        subgraph "Destinations"
            J --> M[Ground Control Station]
            K --> M
            L --> M
        end
    end
```

**Source References**:
- [AntennaTracker/GCS_MAVLink_Tracker.cpp](AntennaTracker/GCS_MAVLink_Tracker.cpp)
- [AntennaTracker/GCS_Tracker.cpp](AntennaTracker/GCS_Tracker.cpp)

## System Boundaries and External Interfaces

### Input Interfaces

**MAVLink Communication**:
- **Protocol**: MAVLink 2.0 with optional message signing
- **Transport**: Serial UART, USB, UDP/TCP network links
- **Data Rate**: 1-50Hz configurable telemetry streams
- **Security**: Optional cryptographic message authentication

**RC Control Input**:
- **Protocols**: PPM, SBUS, CRSF for manual override
- **Channels**: Yaw (CH1) and Pitch (CH2) control
- **Failsafe**: Configurable timeout and recovery actions

**Sensor Inputs**:
- **GPS**: Position, velocity, timing for tracker location
- **Compass**: Magnetic heading for navigation reference
- **IMU**: Attitude estimation for coordinate transformations
- **Barometer**: Altitude reference for elevation calculations

### Output Interfaces

**Servo Control**:
- **Signals**: PWM output (1000-2000μs pulse width)
- **Channels**: Pan (yaw) and tilt (pitch) axes
- **Update Rate**: 50Hz standard, up to 400Hz configurable
- **Range**: ±180° yaw, -90° to +90° pitch (configurable)

**Telemetry Output**:
- **Status Reporting**: System health, tracking accuracy, servo positions
- **Debug Information**: Navigation calculations, error states, performance metrics
- **Parameter Access**: Real-time configuration updates and validation

**Integration Points**:
```mermaid
graph LR
    subgraph "External Systems"
        A[Target Vehicles]
        B[Ground Control Stations]
        C[RTK Base Stations]
        D[RC Transmitters]
    end
    
    subgraph "AntennaTracker"
        E[MAVLink Interface]
        F[RC Input]
        G[GPS Receiver]
        H[Servo Outputs]
    end
    
    subgraph "Physical Hardware"
        I[Pan/Tilt Mount]
        J[Directional Antenna]
        K[Power Supply]
    end
    
    A -->|Position Updates| E
    B <-->|Commands/Status| E
    C -->|RTCM Corrections| G
    D -->|Manual Control| F
    
    H --> I
    I --> J
    K --> H
```

## Operational Scenarios

### Autonomous Vehicle Tracking

**Primary Use Case**: Maintaining antenna orientation toward moving aircraft, rovers, or marine vehicles.

**Operational Flow**:
1. **Initialization**: System startup, sensor calibration, home position establishment
2. **Target Acquisition**: Receive initial position from target vehicle via MAVLink
3. **Tracking Engagement**: Switch to AUTO mode, begin continuous position updates
4. **Active Tracking**: 50Hz position estimation, bearing calculation, servo control
5. **Loss Recovery**: Automatic scanning when telemetry lost, reacquisition when restored

### Ground Control Station Setup

**Configuration Scenario**: Initial system setup and parameter tuning.

**Setup Sequence**:
1. **Hardware Connection**: USB or telemetry radio link establishment
2. **Parameter Configuration**: Mechanical limits, PID gains, tracking parameters
3. **Compass Calibration**: Magnetic declination and interference compensation
4. **Servo Calibration**: Range limits, trim positions, response testing
5. **Tracking Validation**: Test tracking with known target positions

### Emergency and Failsafe Operations

**Safety Scenarios**: System response to various failure conditions.

**Failsafe Behaviors**:
- **Communication Loss**: Maintain last known position or enter scan mode
- **GPS Loss**: Dead reckoning with IMU data, reduce tracking accuracy
- **Servo Failure**: Safe position hold, disable affected axis
- **Power Issues**: Graceful shutdown, position memory preservation

## Integration Guide

### Hardware Requirements

**Minimum Configuration**:
- ArduPilot-compatible flight controller (Pixhawk, CubeOrange, etc.)
- GPS receiver for tracker location
- Compass/magnetometer for heading reference
- Two servo outputs for pan/tilt control
- Telemetry radio or network interface

**Recommended Additions**:
- RTK GPS for centimeter-level position accuracy
- Compass with external mounting for interference reduction
- High-precision servos with metal gears for durability
- Redundant power supply with backup battery

### Software Configuration

**Essential Parameters**:
```
# Tracking behavior
SYSID_TARGET     = 1        # Target vehicle system ID
DISTANCE_MIN     = 5.0      # Minimum tracking distance (meters)  
ALT_SOURCE       = 1        # Altitude source (0=baro, 1=GPS)

# Mechanical limits  
YAW_RANGE        = 360      # Yaw travel range (degrees)
PITCH_MIN        = -90      # Minimum pitch (degrees)
PITCH_MAX        = 90       # Maximum pitch (degrees)

# Servo configuration
SERVO1_FUNCTION  = 6        # Yaw servo (k_tracker_yaw)
SERVO2_FUNCTION  = 7        # Pitch servo (k_tracker_pitch)
SERVO1_MIN       = 1000     # Servo PWM minimum
SERVO1_MAX       = 2000     # Servo PWM maximum

# PID tuning
YAW2SRV_P        = 1.0      # Yaw PID proportional gain
YAW2SRV_I        = 0.1      # Yaw PID integral gain
YAW2SRV_D        = 0.0      # Yaw PID derivative gain
PITCH2SRV_P      = 1.0      # Pitch PID proportional gain
PITCH2SRV_I      = 0.1      # Pitch PID integral gain
PITCH2SRV_D      = 0.0      # Pitch PID derivative gain
```

**Source Reference**: [AntennaTracker/Parameters.h](AntennaTracker/Parameters.h)

### Network Integration

**MAVLink Routing**:
- Configure unique system ID (default: 2 for antenna tracker)
- Set up message routing for multi-vehicle scenarios
- Enable message signing for secure communications
- Configure telemetry rates for optimal bandwidth usage

## Testing and Validation

### System Integration Testing

**Functional Verification**:
1. **Servo Response Testing**: Verify mechanical limits and response accuracy
2. **Mode Transition Testing**: Validate all mode changes and safety interlocks
3. **Communication Testing**: Confirm MAVLink message processing and responses
4. **Tracking Accuracy Testing**: Measure pointing precision under various conditions

### Performance Validation

**Tracking Performance Metrics**:
- **Pointing Accuracy**: ±2 degrees typical, ±1 degree with RTK GPS
- **Response Time**: <100ms from position update to servo command
- **Update Rate**: 50Hz continuous tracking loop execution
- **Range**: Effective tracking to 10km+ with adequate telemetry link

### Safety Testing

**Failsafe Validation**:
- Communication loss recovery within 3 seconds
- Mechanical limit enforcement under all conditions
- Emergency stop capability via mode changes
- Safe startup and shutdown procedures

### SITL Simulation Testing

**Simulation Environment**:
```bash
# Start AntennaTracker SITL with virtual vehicle
cd ArduPilot
Tools/autotest/sim_vehicle.py -v Tracker --console --map

# Connect to simulated tracker
mavproxy.py --master tcp:127.0.0.1:5770 --out udp:127.0.0.1:14550
```

**Test Scenarios**:
- Target vehicle flight patterns with various speeds and altitudes
- Communication interruption and recovery testing
- Multi-vehicle tracking scenario validation
- Parameter tuning and optimization verification

**Source Reference**: [AntennaTracker/AntennaTracker.txt](AntennaTracker/AntennaTracker.txt)

## Performance Characteristics

### Real-Time Requirements

**Control Loop Timing**:
- **Main Loop**: 50Hz (20ms) primary tracking updates
- **Sensor Updates**: 50Hz IMU, 10Hz GPS, 10Hz compass
- **Servo Output**: 50Hz PWM generation with smooth filtering
- **Telemetry**: Configurable 1-50Hz message streaming

### Resource Utilization

**Computational Load**:
- **CPU Usage**: <10% typical load on STM32H7-based controllers
- **Memory**: ~50KB RAM, ~200KB flash for complete implementation
- **I/O Bandwidth**: 57.6kbps telemetry, 50Hz servo updates
- **Power**: 100-500mA depending on servo load and radio power

### Accuracy and Range

**Performance Specifications**:
- **Tracking Accuracy**: ±2° typical, ±1° with RTK GPS and calibrated servos
- **Maximum Range**: Limited by telemetry link (typically 10-40km)
- **Minimum Range**: 5 meters default (configurable)
- **Servo Resolution**: 0.1° typical with quality digital servos

## Conclusion

The ArduPilot AntennaTracker provides a comprehensive solution for autonomous antenna pointing applications, integrating mature flight control algorithms with specialized tracking functionality. Its modular architecture, robust safety systems, and extensive configurability make it suitable for both hobbyist and professional deployments requiring reliable directional antenna control.

The system's integration with the broader ArduPilot ecosystem ensures compatibility with existing ground control software, telemetry systems, and operational procedures while providing specialized capabilities for antenna tracking applications.

## References

### Primary Implementation Files
- [AntennaTracker/Tracker.h](AntennaTracker/Tracker.h) - Main controller class definition
- [AntennaTracker/Tracker.cpp](AntennaTracker/Tracker.cpp) - Core implementation and task scheduling  
- [AntennaTracker/tracking.cpp](AntennaTracker/tracking.cpp) - Tracking algorithms and position estimation
- [AntennaTracker/mode.h](AntennaTracker/mode.h) - Mode system hierarchy and interfaces
- [AntennaTracker/servos.cpp](AntennaTracker/servos.cpp) - Servo control and PWM generation
- [AntennaTracker/Parameters.h](AntennaTracker/Parameters.h) - Configuration parameter definitions

### Communication and Integration
- [AntennaTracker/GCS_MAVLink_Tracker.cpp](AntennaTracker/GCS_MAVLink_Tracker.cpp) - MAVLink protocol implementation
- [AntennaTracker/GCS_Tracker.cpp](AntennaTracker/GCS_Tracker.cpp) - Ground control station interface
- [AntennaTracker/system.cpp](AntennaTracker/system.cpp) - System initialization and management

### Configuration and Documentation  
- [AntennaTracker/config.h](AntennaTracker/config.h) - Compile-time configuration defaults
- [AntennaTracker/defines.h](AntennaTracker/defines.h) - System constants and enumerations
- [AntennaTracker/AntennaTracker.txt](AntennaTracker/AntennaTracker.txt) - User manual and setup guide

### Shared ArduPilot Infrastructure
- AP_Vehicle base class providing common vehicle functionality
- AP_HAL hardware abstraction enabling multi-platform support  
- AP_Scheduler providing real-time task management
- AP_Logger enabling comprehensive flight data recording
- GCS_MAVLink providing standardized ground control communication