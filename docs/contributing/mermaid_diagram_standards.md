# Mermaid Diagram Standards for ArduPilot Documentation

## Overview

This document establishes consistent standards for creating Mermaid diagrams in ArduPilot documentation. These standards ensure visual consistency, clarity, and maintainability across all technical documentation, from module-level README files to comprehensive system architecture documentation.

Mermaid diagrams are essential for documenting ArduPilot's complex modular architecture, real-time control systems, state machines, and inter-component relationships. This guide provides templates, conventions, and best practices for creating professional-quality diagrams that enhance understanding of the codebase.

## Diagram Categories and Applications

### Core Diagram Types

| Diagram Type | Primary Use Cases | Code Elements Documented |
|-------------|------------------|------------------------|
| **Class Diagrams** | Library architecture, inheritance hierarchies | C++ classes, interfaces, composition relationships |
| **State Machine Diagrams** | Flight modes, failsafe systems, operational states | Mode transitions, safety systems, state-dependent behavior |
| **Data Flow Diagrams** | Sensor fusion, control loops, data processing | Data pathways, transformation processes, feedback loops |
| **Sequence Diagrams** | Protocol interactions, communication flows | MAVLink messaging, sensor communication, function call sequences |
| **Flowchart Diagrams** | Algorithms, decision processes, workflows | Control logic, initialization procedures, safety checks |
| **Architecture Diagrams** | System overview, component relationships | Subsystem integration, dependency relationships |

## 1. Class Diagram Standards

### 1.1 Class Representation Template

Use this template for documenting ArduPilot's modular library architecture:

```mermaid
classDiagram
    class AP_Vehicle {
        <<abstract>>
        +setup() void
        +loop() void
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        #init_ardupilot()* void
        #load_parameters()* void
        -control_mode_reason ModeReason
        -likely_flying bool
    }
    
    class Copter {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +fast_loop() void
        +medium_loop() void
        -flight_mode Mode*
    }
    
    class AC_AttitudeControl {
        <<service>>
        +attitude_controller_run_quat() void
        +input_euler_angle_roll_pitch_yaw_rad() void
        +rate_controller_run()* void
        #_p_angle_roll AC_P
        #_p_angle_pitch AC_P
        #_p_angle_yaw AC_P
        -_attitude_target Quaternion
    }
    
    AP_Vehicle <|-- Copter : extends
    AP_Vehicle --> AP_AHRS : uses
    AP_Vehicle --> AP_Motors : controls
    Copter --> AC_AttitudeControl : uses
    AC_AttitudeControl --> AP_Motors : outputs
```

### 1.2 Class Diagram Conventions

#### 1.2.1 Visibility Modifiers
- `+` Public methods and members (API interfaces)
- `#` Protected methods and members (inheritance interfaces)
- `-` Private methods and members (internal implementation)

#### 1.2.2 Class Stereotypes
- `<<abstract>>` - Pure virtual base classes (e.g., AP_Vehicle)
- `<<service>>` - Utility/service classes (e.g., AC_AttitudeControl)
- `<<singleton>>` - Single instance classes (e.g., AP_HAL)
- `<<interface>>` - Pure interface definitions
- `<<driver>>` - Hardware abstraction drivers

#### 1.2.3 Relationship Types
- `<|--` - Inheritance (extends relationship)
- `-->` - Dependency (uses relationship)
- `--*` - Composition (owns relationship)
- `--o` - Aggregation (has relationship)
- `..>` - Interface implementation

#### 1.2.4 Color Coding for ArduPilot Components

```mermaid
classDiagram
    class VehicleCore {
        <<abstract>>
    }
    class ControlSystem {
        <<service>>
    }
    class SensorDriver {
        <<driver>>
    }
    class HALInterface {
        <<interface>>
    }
    
    classDef vehicleCore fill:#e1f5fe,stroke:#01579b,stroke-width:2px
    classDef controlSystem fill:#f3e5f5,stroke:#4a148c,stroke-width:2px
    classDef sensorDriver fill:#e8f5e8,stroke:#1b5e20,stroke-width:2px
    classDef halInterface fill:#fff3e0,stroke:#e65100,stroke-width:2px
    
    class VehicleCore:::vehicleCore
    class ControlSystem:::controlSystem
    class SensorDriver:::sensorDriver
    class HALInterface:::halInterface
```

### 1.3 Complete Library Architecture Example

```mermaid
classDiagram
    class AP_Vehicle {
        <<abstract>>
        +setup() void
        +loop() void
        +set_mode(mode, reason) bool
        #init_ardupilot()* void
        #ahrs AP_AHRS
        #motors AP_Motors
        #scheduler AP_Scheduler
    }
    
    class AP_HAL {
        <<singleton>>
        +console UARTDriver*
        +uartA UARTDriver*
        +i2c_mgr I2CDeviceManager*
        +spi SPIDeviceManager*
    }
    
    class AP_AHRS {
        <<service>>
        +update() void
        +get_attitude() Quaternion
        +get_gyro() Vector3f
        -_EKF NavEKF2/3
        -_ekf_type uint8_t
    }
    
    class AC_AttitudeControl {
        <<service>>
        +attitude_controller_run_quat() void
        +rate_controller_run()* void
        #_p_angle_roll AC_P
        #_attitude_target Quaternion
    }
    
    class AP_Motors {
        <<abstract>>
        +output()* void
        +output_test_seq()* void
        #_roll_in float
        #_pitch_in float
        #_yaw_in float
        #_throttle_in float
    }
    
    class AP_MotorsMatrix {
        +output() void
        +output_test_seq() void
        -_motors motor[]
        -add_motor() void
    }
    
    AP_Vehicle <|-- Copter : extends
    AP_Vehicle --> AP_HAL : uses
    AP_Vehicle --* AP_AHRS : owns
    AP_Vehicle --* AC_AttitudeControl : owns
    AP_Vehicle --* AP_Motors : owns
    AC_AttitudeControl --> AP_AHRS : reads
    AC_AttitudeControl --> AP_Motors : controls
    AP_Motors <|-- AP_MotorsMatrix : implements
    
    classDef vehicleCore fill:#e1f5fe,stroke:#01579b,stroke-width:2px
    classDef controlSystem fill:#f3e5f5,stroke:#4a148c,stroke-width:2px
    classDef halInterface fill:#fff3e0,stroke:#e65100,stroke-width:2px
    
    class AP_Vehicle:::vehicleCore
    class Copter:::vehicleCore
    class AC_AttitudeControl:::controlSystem
    class AP_Motors:::controlSystem
    class AP_MotorsMatrix:::controlSystem
    class AP_HAL:::halInterface
    class AP_AHRS:::controlSystem
```

## 2. State Machine Diagram Standards

### 2.1 Flight Mode State Machine Template

Use this template for documenting vehicle operational modes:

```mermaid
stateDiagram-v2
    [*] --> Initializing : Power On
    
    state Initializing {
        [*] --> SensorInit
        SensorInit --> CalibrationCheck
        CalibrationCheck --> PreArmChecks
        PreArmChecks --> [*] : Ready
    }
    
    Initializing --> Disarmed : Initialization Complete
    
    state ArmedModes {
        state ManualModes {
            Stabilize --> AltHold : Altitude Control
            AltHold --> Loiter : Position Control
            Stabilize --> Acro : Rate Control
        }
        
        state AutoModes {
            Auto --> RTL : Return Home
            Auto --> Land : Landing Mode
            Guided --> Auto : Mission Start
        }
        
        ManualModes --> AutoModes : Mode Switch
        AutoModes --> ManualModes : Manual Override
    }
    
    Disarmed --> ArmedModes : Arm Command\n[Pre-arm checks pass]
    ArmedModes --> Disarmed : Disarm Command\n[Landing detected]
    
    state FailsafeModes {
        RadioFailsafe --> RTL : GPS Available
        RadioFailsafe --> Land : No GPS
        BatteryFailsafe --> RTL : Battery Low
        BatteryFailsafe --> Land : Battery Critical
    }
    
    ArmedModes --> FailsafeModes : Failsafe Triggered
    FailsafeModes --> ArmedModes : Normal Operation Restored
    FailsafeModes --> [*] : Emergency Landing Complete
    
    note right of ArmedModes
        All armed modes monitor for
        failsafe conditions continuously
    end note
    
    note right of FailsafeModes
        Failsafe modes have highest
        priority and cannot be overridden
        except by pilot manual control
    end note
```

### 2.2 Failsafe State Machine Template

```mermaid
stateDiagram-v2
    [*] --> Normal : System Healthy
    
    Normal --> RadioLoss : RC Signal Timeout
    Normal --> GPSLoss : GPS Signal Lost
    Normal --> BatteryLow : Battery Voltage Low
    Normal --> EKFFailure : Navigation Failure
    
    state RadioLoss {
        [*] --> EvaluateMode
        EvaluateMode --> RTL : Auto Mode Active
        EvaluateMode --> Land : Manual Mode Active
        EvaluateMode --> Continue : Mission Critical
        
        RTL --> RTLExecute
        Land --> LandExecute
        Continue --> ContinueExecute
    }
    
    state GPSLoss {
        [*] --> CheckBackup
        CheckBackup --> OpticalFlow : Flow Sensor Available
        CheckBackup --> DeadReckoning : IMU Only
        CheckBackup --> EmergencyLand : No Position Source
    }
    
    state BatteryLow {
        [*] --> Warning : Voltage < Warning Level
        Warning --> Critical : Voltage < Critical Level
        Critical --> EmergencyLand : Immediate Action Required
    }
    
    RadioLoss --> Normal : Signal Restored
    GPSLoss --> Normal : GPS Lock Restored
    BatteryLow --> RadioLoss : Multiple Failures
    
    RTLExecute --> [*] : Home Reached
    LandExecute --> [*] : Landing Complete
    EmergencyLand --> [*] : Emergency Landing Complete
```

### 2.3 State Machine Conventions

#### 2.3.1 State Naming
- **PascalCase** for state names (e.g., `RadioFailsafe`, `EmergencyLand`)
- **Descriptive names** that clearly indicate the system state
- **Hierarchical states** for complex systems with sub-states

#### 2.3.2 Transition Labels
- **Trigger Event** : **Condition** format (e.g., `Arm Command : [Pre-arm checks pass]`)
- **Action descriptions** in present tense (e.g., `GPS Lock Restored`)
- **Conditions** in square brackets when applicable

#### 2.3.3 State Annotations
- Use `note` elements to explain complex logic or safety considerations
- Place notes to the right or left of relevant states
- Include timing information where critical (e.g., timeout values)

## 3. Data Flow Diagram Standards

### 3.1 Sensor Fusion Data Flow Template

```mermaid
flowchart TD
    subgraph "Sensor Inputs"
        IMU[IMU Sensors<br/>Gyro + Accel<br/>1-8kHz]
        GPS[GPS Receiver<br/>Position + Velocity<br/>5-10Hz]
        BARO[Barometer<br/>Altitude<br/>25-100Hz]
        MAG[Magnetometer<br/>Heading<br/>10-75Hz]
        FLOW[Optical Flow<br/>Velocity<br/>20Hz]
        RANGE[Rangefinder<br/>Distance<br/>10-50Hz]
    end
    
    subgraph "Preprocessing"
        IMUF[IMU Filtering<br/>Notch + LPF]
        GPSP[GPS Processing<br/>Validation + Smoothing]
        BAROP[Baro Processing<br/>Temperature Comp]
        MAGP[Mag Processing<br/>Calibration + Correction]
    end
    
    subgraph "Extended Kalman Filter"
        PREDICT[Prediction Step<br/>State Propagation<br/>400Hz]
        UPDATE[Update Step<br/>Measurement Integration<br/>Variable Rate]
        HEALTH[Health Monitoring<br/>Innovation Checking]
    end
    
    subgraph "State Outputs"
        ATT[Attitude Estimate<br/>Quaternion + Rates]
        POS[Position Estimate<br/>Local + Global]
        VEL[Velocity Estimate<br/>NED Frame]
        BIAS[Sensor Bias Estimates<br/>Gyro + Accel Bias]
    end
    
    subgraph "Control Systems"
        ATTCON[Attitude Controller]
        POSCON[Position Controller]
        NAVCON[Navigation Controller]
    end
    
    IMU --> IMUF
    GPS --> GPSP
    BARO --> BAROP
    MAG --> MAGP
    
    IMUF --> PREDICT
    GPSP --> UPDATE
    BAROP --> UPDATE
    MAGP --> UPDATE
    FLOW --> UPDATE
    RANGE --> UPDATE
    
    PREDICT --> ATT
    UPDATE --> POS
    UPDATE --> VEL
    HEALTH --> BIAS
    
    ATT --> ATTCON
    POS --> POSCON
    VEL --> NAVCON
    
    style IMU fill:#e8f5e8,stroke:#1b5e20
    style GPS fill:#e8f5e8,stroke:#1b5e20
    style BARO fill:#e8f5e8,stroke:#1b5e20
    style MAG fill:#e8f5e8,stroke:#1b5e20
    style PREDICT fill:#f3e5f5,stroke:#4a148c
    style UPDATE fill:#f3e5f5,stroke:#4a148c
    style ATTCON fill:#e1f5fe,stroke:#01579b
    style POSCON fill:#e1f5fe,stroke:#01579b
    style NAVCON fill:#e1f5fe,stroke:#01579b
```

### 3.2 Control Loop Data Flow Template

```mermaid
flowchart TB
    subgraph "Setpoint Generation"
        PILOT[Pilot Input<br/>RC Transmitter]
        GCS[Ground Control<br/>MAVLink Commands]
        AUTO[Autonomous Mode<br/>Mission/Navigation]
    end
    
    subgraph "Outer Control Loop - Position/Velocity"
        POSSP[Position Setpoint<br/>Target Location]
        POSFB[Position Feedback<br/>EKF Estimate]
        POSCON[Position Controller<br/>P Controller]
        VELSP[Velocity Setpoint<br/>Target Velocity]
    end
    
    subgraph "Middle Control Loop - Attitude"
        VELFB[Velocity Feedback<br/>EKF Estimate]
        VELCON[Velocity Controller<br/>PID Controller]
        ATTSP[Attitude Setpoint<br/>Target Angles]
        ATTFB[Attitude Feedback<br/>AHRS Estimate]
        ATTCON[Attitude Controller<br/>P Controller]
        RATESP[Rate Setpoint<br/>Target Angular Rates]
    end
    
    subgraph "Inner Control Loop - Angular Rate"
        RATEFB[Rate Feedback<br/>Gyroscope]
        RATECON[Rate Controller<br/>PID Controller]
        MOTORSP[Motor Setpoint<br/>PWM/DShot Commands]
    end
    
    subgraph "Motor Output"
        MIX[Motor Mixing<br/>Individual Motors]
        ESC[Electronic Speed Controllers<br/>Motor Commands]
        MOTORS[Physical Motors<br/>Thrust Generation]
    end
    
    subgraph "Vehicle Dynamics"
        DYNAMICS[Vehicle Response<br/>Physics + Environment]
        SENSORS[Sensor Measurements<br/>IMU + GPS + Others]
    end
    
    PILOT --> POSSP
    GCS --> POSSP
    AUTO --> POSSP
    
    POSSP --> POSCON
    POSFB --> POSCON
    POSCON --> VELSP
    
    VELSP --> VELCON
    VELFB --> VELCON
    VELCON --> ATTSP
    
    ATTSP --> ATTCON
    ATTFB --> ATTCON
    ATTCON --> RATESP
    
    RATESP --> RATECON
    RATEFB --> RATECON
    RATECON --> MOTORSP
    
    MOTORSP --> MIX
    MIX --> ESC
    ESC --> MOTORS
    
    MOTORS --> DYNAMICS
    DYNAMICS --> SENSORS
    SENSORS --> POSFB
    SENSORS --> VELFB
    SENSORS --> ATTFB
    SENSORS --> RATEFB
    
    classDef input fill:#fff3e0,stroke:#e65100
    classDef controller fill:#f3e5f5,stroke:#4a148c
    classDef feedback fill:#e8f5e8,stroke:#1b5e20
    classDef output fill:#e1f5fe,stroke:#01579b
    
    class PILOT,GCS,AUTO input
    class POSCON,VELCON,ATTCON,RATECON controller
    class POSFB,VELFB,ATTFB,RATEFB,SENSORS feedback
    class MIX,ESC,MOTORS,DYNAMICS output
```

### 3.3 Data Flow Conventions

#### 3.3.1 Node Formatting
- **Component Name** on first line
- **Brief Description** on second line
- **Update Rate** when relevant (e.g., `400Hz`, `10Hz`)

#### 3.3.2 Arrow Conventions
- Solid arrows (`-->`) for data flow
- Dashed arrows (`-.->`) for control signals
- Thick arrows (`==>`) for high-bandwidth data

#### 3.3.3 Subgraph Organization
- Group related components in subgraphs
- Use descriptive subgraph titles
- Maintain logical flow from left-to-right or top-to-bottom

## 4. Sequence Diagram Standards

### 4.1 MAVLink Communication Template

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant MAV as MAVLink Handler
    participant CMD as Command Processor
    participant VEH as Vehicle Systems
    participant LOG as Data Logger
    
    Note over GCS,LOG: Mission Upload Sequence
    
    GCS->>MAV: MISSION_COUNT
    activate MAV
    MAV->>CMD: Validate mission count
    CMD-->>MAV: Count accepted
    MAV->>GCS: MISSION_REQUEST(0)
    deactivate MAV
    
    loop For each waypoint
        GCS->>MAV: MISSION_ITEM
        activate MAV
        MAV->>CMD: Validate waypoint
        alt Valid waypoint
            CMD-->>MAV: Waypoint accepted
            MAV->>GCS: MISSION_REQUEST(next)
        else Invalid waypoint
            CMD-->>MAV: Waypoint rejected
            MAV->>GCS: MISSION_NACK
        end
        deactivate MAV
    end
    
    GCS->>MAV: MISSION_ITEM (final)
    activate MAV
    MAV->>CMD: Store complete mission
    CMD->>VEH: Load mission parameters
    CMD->>LOG: Log mission update
    MAV->>GCS: MISSION_ACK
    deactivate MAV
    
    Note over GCS,LOG: Mission Execution
    
    GCS->>MAV: COMMAND_LONG (MAV_CMD_MISSION_START)
    MAV->>VEH: Set AUTO mode
    VEH->>LOG: Log mode change
    
    loop Mission execution
        VEH->>MAV: MISSION_CURRENT
        MAV->>GCS: Mission progress
        VEH->>LOG: Log navigation data
    end
    
    VEH->>MAV: MISSION_ITEM_REACHED
    MAV->>GCS: Waypoint reached
```

### 4.2 Sensor Communication Template

```mermaid
sequenceDiagram
    participant HAL as Hardware Abstraction
    participant DRV as Sensor Driver
    participant IMU as IMU Hardware
    participant EKF as Extended Kalman Filter
    participant CTL as Control System
    
    Note over HAL,CTL: High-Rate Sensor Loop (1-8kHz)
    
    loop Main sensor loop
        HAL->>DRV: timer_interrupt()
        activate DRV
        DRV->>IMU: read_sensors()
        IMU-->>DRV: raw_gyro, raw_accel
        DRV->>DRV: apply_calibration()
        DRV->>DRV: filter_data()
        DRV-->>HAL: calibrated_data
        deactivate DRV
        
        HAL->>EKF: update_sensors(data)
        activate EKF
        EKF->>EKF: prediction_step()
        EKF-->>HAL: state_estimate
        deactivate EKF
        
        HAL->>CTL: attitude_update()
        activate CTL
        CTL->>CTL: compute_control()
        CTL-->>HAL: motor_commands
        deactivate CTL
        
        HAL->>DRV: output_motors()
    end
    
    Note over HAL,CTL: Error Handling
    
    alt Sensor failure detected
        DRV->>HAL: sensor_error()
        HAL->>EKF: switch_to_backup()
        EKF->>CTL: degraded_mode()
        CTL->>CTL: apply_safety_limits()
    end
```

### 4.3 Sequence Diagram Conventions

#### 4.3.1 Participant Naming
- Use **descriptive names** that clearly identify system components
- **Abbreviate** long names consistently (e.g., `GCS` for Ground Control Station)
- **Group related** participants logically

#### 4.3.2 Message Formatting
- Use **UPPER_CASE** for protocol messages (e.g., MAVLink commands)
- Use **lower_case** for function calls and internal messages
- Include **parameter names** in parentheses when relevant

#### 4.3.3 Activation and Timing
- Use `activate`/`deactivate` for processing-intensive operations
- Add timing information in notes when critical
- Show parallel processing with appropriate participant spacing

## 5. Flowchart Diagram Standards

### 5.1 Algorithm Flowchart Template

```mermaid
flowchart TD
    START([Algorithm Start]) --> INIT[Initialize Variables<br/>Set Default Parameters]
    
    INIT --> INPUT{Input Available?}
    INPUT -->|No| WAIT[Wait for Data<br/>Check Timeout]
    INPUT -->|Yes| VALIDATE[Validate Input Data<br/>Range Check + Sanity]
    
    WAIT --> TIMEOUT{Timeout Exceeded?}
    TIMEOUT -->|Yes| ERROR[Handle Timeout Error<br/>Set Safe Defaults]
    TIMEOUT -->|No| INPUT
    
    VALIDATE --> VALID{Data Valid?}
    VALID -->|No| ERROR
    VALID -->|Yes| PROCESS[Process Data<br/>Apply Algorithm]
    
    ERROR --> FALLBACK[Apply Fallback Logic<br/>Use Previous Valid Data]
    FALLBACK --> OUTPUT[Generate Output<br/>Apply Safety Limits]
    
    PROCESS --> COMPUTE[Compute Result<br/>Mathematical Operations]
    COMPUTE --> BOUNDS[Check Bounds<br/>Apply Constraints]
    
    BOUNDS --> INBOUNDS{Within Limits?}
    INBOUNDS -->|No| LIMIT[Apply Limits<br/>Clamp to Range]
    INBOUNDS -->|Yes| OUTPUT
    
    LIMIT --> OUTPUT
    OUTPUT --> UPDATE[Update State Variables<br/>Store for Next Iteration]
    
    UPDATE --> END([Algorithm End])
    
    style START fill:#e8f5e8,stroke:#1b5e20
    style END fill:#e8f5e8,stroke:#1b5e20
    style ERROR fill:#ffebee,stroke:#c62828
    style FALLBACK fill:#fff3e0,stroke:#ef6c00
    style PROCESS fill:#f3e5f5,stroke:#4a148c
    style OUTPUT fill:#e1f5fe,stroke:#01579b
```

### 5.2 Safety Check Flowchart Template

```mermaid
flowchart TD
    START([Pre-Arm Checks Start]) --> HW[Hardware Checks<br/>Safety Switch, IOMCU, Motors]
    
    HW --> HWOK{Hardware OK?}
    HWOK -->|No| HWERR[Log Hardware Errors<br/>Display Error Messages]
    HWOK -->|Yes| SENS[Sensor Checks<br/>IMU, GPS, Compass, Baro]
    
    SENS --> SENSOK{Sensors OK?}
    SENSOK -->|No| SENSERR[Log Sensor Errors<br/>Display Calibration Required]
    SENSOK -->|Yes| CONFIG[Configuration Checks<br/>Parameters, Mission, RC Cal]
    
    CONFIG --> CONFIGOK{Config OK?}
    CONFIGOK -->|No| CONFERR[Log Config Errors<br/>Display Parameter Issues]
    CONFIGOK -->|Yes| SYS[System State Checks<br/>Battery, EKF, Logging]
    
    SYS --> SYSOK{System OK?}
    SYSOK -->|No| SYSERR[Log System Errors<br/>Display State Issues]
    SYSOK -->|Yes| PASS[All Checks Passed<br/>Vehicle Ready to Arm]
    
    HWERR --> FAIL[Pre-Arm Failed<br/>Display Error Summary]
    SENSERR --> FAIL
    CONFERR --> FAIL
    SYSERR --> FAIL
    
    FAIL --> WAIT[Wait for Issue Resolution<br/>Retry on User Request]
    WAIT --> START
    
    PASS --> SUCCESS([Vehicle Armed Successfully])
    
    style START fill:#e8f5e8,stroke:#1b5e20
    style SUCCESS fill:#e8f5e8,stroke:#1b5e20
    style PASS fill:#e8f5e8,stroke:#1b5e20
    style FAIL fill:#ffebee,stroke:#c62828
    style HWERR fill:#ffebee,stroke:#c62828
    style SENSERR fill:#ffebee,stroke:#c62828
    style CONFERR fill:#ffebee,stroke:#c62828
    style SYSERR fill:#ffebee,stroke:#c62828
```

### 5.3 Flowchart Conventions

#### 5.3.1 Shape Standards
- **Rounded rectangles** `([text])` for start/end points
- **Rectangles** `[text]` for process steps
- **Diamonds** `{text}` for decision points
- **Parallelograms** `[\text/]` for input/output operations

#### 5.3.2 Decision Logic
- **Yes/No** branches clearly labeled
- **Default paths** for error conditions
- **Multiple conditions** handled with appropriate branching

#### 5.3.3 Error Handling
- **Consistent error styling** with red coloring
- **Clear error recovery paths** back to main flow
- **Error logging** steps included where appropriate

## 6. Architecture Overview Diagrams

### 6.1 System Architecture Template

```mermaid
graph TB
    subgraph "External Interfaces"
        GCS[Ground Control Station<br/>Mission Planner/QGC]
        RC[RC Transmitter<br/>Manual Control]
        COMP[Companion Computer<br/>High-Level Commands]
        RTK[RTK Base Station<br/>Precision GPS]
    end
    
    subgraph "ArduPilot Core System"
        subgraph "Application Layer"
            MODES[Flight Modes<br/>Auto/Manual/Acro]
            MISSION[Mission Planning<br/>Waypoint Navigation]
            SAFETY[Safety Systems<br/>Failsafes/Geofence]
        end
        
        subgraph "Control Layer"
            ATTITUDE[Attitude Control<br/>Stabilization/Rate]
            POSITION[Position Control<br/>Navigation/Guidance]
            MOTORS[Motor Control<br/>Mixing/Output]
        end
        
        subgraph "Estimation Layer"
            EKF[Extended Kalman Filter<br/>State Estimation]
            AHRS[AHRS System<br/>Attitude/Heading]
            SENSORS[Sensor Management<br/>Data Processing]
        end
        
        subgraph "Hardware Abstraction Layer"
            HAL_CORE[AP_HAL Core<br/>Cross-Platform API]
            HAL_CHIBIOS[ChibiOS Backend<br/>STM32 Boards]
            HAL_LINUX[Linux Backend<br/>Companion Computers]
            HAL_SITL[SITL Backend<br/>Simulation]
        end
    end
    
    subgraph "Hardware Layer"
        FC[Flight Controller<br/>STM32/Linux Hardware]
        IMU[IMU Sensors<br/>Gyro/Accel/Mag]
        GPS_HW[GPS Receiver<br/>Multi-Constellation]
        ESC[Electronic Speed Controllers<br/>Motor Drive]
    end
    
    subgraph "Communication Protocols"
        MAVLINK[MAVLink 2.0<br/>Telemetry/Commands]
        DRONECAN[DroneCAN<br/>Sensor/Actuator Bus]
        SERIAL[Serial Protocols<br/>GPS/Rangefinder]
    end
    
    GCS <--> MAVLINK
    RC --> MODES
    COMP <--> MAVLINK
    RTK --> GPS_HW
    
    MAVLINK <--> MODES
    MODES --> ATTITUDE
    MISSION --> POSITION
    SAFETY --> MOTORS
    
    ATTITUDE --> MOTORS
    POSITION --> ATTITUDE
    
    EKF --> ATTITUDE
    EKF --> POSITION
    AHRS --> ATTITUDE
    SENSORS --> EKF
    
    HAL_CORE --> SENSORS
    HAL_CHIBIOS --> FC
    HAL_LINUX --> FC
    HAL_SITL --> FC
    
    FC --> IMU
    FC --> GPS_HW
    FC --> ESC
    
    DRONECAN <--> ESC
    SERIAL <--> GPS_HW
    
    classDef external fill:#fff3e0,stroke:#e65100,stroke-width:2px
    classDef application fill:#e1f5fe,stroke:#01579b,stroke-width:2px
    classDef control fill:#f3e5f5,stroke:#4a148c,stroke-width:2px
    classDef estimation fill:#e8f5e8,stroke:#1b5e20,stroke-width:2px
    classDef hal fill:#fce4ec,stroke:#880e4f,stroke-width:2px
    classDef hardware fill:#f1f8e9,stroke:#33691e,stroke-width:2px
    classDef protocol fill:#e0f2f1,stroke:#00695c,stroke-width:2px
    
    class GCS,RC,COMP,RTK external
    class MODES,MISSION,SAFETY application
    class ATTITUDE,POSITION,MOTORS control
    class EKF,AHRS,SENSORS estimation
    class HAL_CORE,HAL_CHIBIOS,HAL_LINUX,HAL_SITL hal
    class FC,IMU,GPS_HW,ESC hardware
    class MAVLINK,DRONECAN,SERIAL protocol
```

### 6.2 Communication Architecture Template

```mermaid
graph LR
    subgraph "Ground Systems"
        GCS[Ground Control Station<br/>Mission Planner]
        TABLET[Mobile GCS<br/>QGroundControl]
        BASESTATION[RTK Base Station<br/>RTCM Corrections]
    end
    
    subgraph "Vehicle Communication Hub"
        MAVLINK_ROUTER[MAVLink Router<br/>Message Distribution]
        TELEM_RADIO[Telemetry Radio<br/>Long Range Link]
        WIFI[WiFi Module<br/>Short Range/Config]
        USB[USB Connection<br/>Direct/Debug]
    end
    
    subgraph "ArduPilot System"
        GCS_MAVLINK[GCS_MAVLink<br/>Protocol Handler]
        SERIAL_MGR[Serial Manager<br/>Port Allocation]
        PARAM_SYS[Parameter System<br/>Configuration]
        MISSION_MGR[Mission Manager<br/>Waypoint Storage]
        LOG_SYS[Logging System<br/>Data Recording]
    end
    
    subgraph "Vehicle Sensors & Actuators"
        DRONECAN_NET[DroneCAN Network<br/>Distributed Sensors]
        GPS_RECV[GPS Receivers<br/>Navigation Data]
        ESC_CONTROLLERS[ESC Controllers<br/>Motor Commands]
        GIMBAL[Gimbal Controller<br/>Camera Pointing]
    end
    
    GCS <--> TELEM_RADIO
    TABLET <--> WIFI
    BASESTATION --> GPS_RECV
    
    TELEM_RADIO <--> MAVLINK_ROUTER
    WIFI <--> MAVLINK_ROUTER
    USB <--> GCS_MAVLINK
    
    MAVLINK_ROUTER <--> GCS_MAVLINK
    GCS_MAVLINK <--> SERIAL_MGR
    
    GCS_MAVLINK --> PARAM_SYS
    GCS_MAVLINK --> MISSION_MGR
    GCS_MAVLINK --> LOG_SYS
    
    SERIAL_MGR <--> DRONECAN_NET
    SERIAL_MGR <--> GPS_RECV
    
    DRONECAN_NET <--> ESC_CONTROLLERS
    DRONECAN_NET <--> GIMBAL
```

## 7. Diagram Organization and File Standards

### 7.1 File Naming Conventions

#### 7.1.1 Standard File Names
- `architecture_overview.md` - Main system architecture diagram
- `class_hierarchy_<module>.md` - Class relationships for specific modules
- `data_flow_<system>.md` - Data flow for specific subsystems
- `state_machine_<component>.md` - State machines for specific components
- `communication_<protocol>.md` - Protocol-specific communication flows

#### 7.1.2 Directory Structure
```
docs/
├── architecture/
│   ├── system_overview.md          # Main architecture diagrams
│   ├── control_architecture.md     # Control system diagrams
│   └── communication_architecture.md # Communication diagrams
├── modules/
│   ├── <module_name>/
│   │   ├── README.md               # Module overview with class diagrams
│   │   ├── class_hierarchy.md      # Detailed class relationships
│   │   └── data_flow.md           # Module data flow diagrams
libraries/<module>/
├── README.md                       # Includes relevant diagrams inline
└── docs/
    ├── architecture.md             # Module-specific architecture
    ├── state_machines.md          # Module state machines
    └── algorithms.md              # Algorithm flowcharts
```

### 7.2 Diagram Integration Guidelines

#### 7.2.1 README Integration
- **Lead with architecture diagram** showing module structure
- **Include class hierarchy** for complex modules
- **Show data flow** for processing-intensive modules
- **Reference detailed diagrams** in separate files

#### 7.2.2 Cross-References
- **Link related diagrams** using relative paths
- **Maintain consistency** in component naming across diagrams
- **Update related diagrams** when making changes
- **Version control** diagram changes with code changes

### 7.3 Maintenance Guidelines

#### 7.3.1 Diagram Updates
- **Update diagrams** when code structure changes
- **Review accuracy** during code reviews
- **Validate relationships** match actual code
- **Test mermaid rendering** before committing

#### 7.3.2 Quality Checks
- **Consistent styling** across all diagrams
- **Clear labeling** of all components and relationships
- **Appropriate level of detail** for target audience
- **Working cross-references** and links

## 8. Advanced Diagram Techniques

### 8.1 Layered Architecture Visualization

For complex systems like ArduPilot, use layered subgraphs to show architectural tiers:

```mermaid
graph TB
    subgraph "Layer 4: Application Logic"
        direction LR
        APP1[Vehicle Modes]
        APP2[Mission Planning]
        APP3[Safety Systems]
    end
    
    subgraph "Layer 3: Control Systems"
        direction LR
        CTRL1[Attitude Control]
        CTRL2[Position Control]
        CTRL3[Motor Control]
    end
    
    subgraph "Layer 2: Estimation & Navigation"
        direction LR
        EST1[EKF State Estimation]
        EST2[AHRS System]
        EST3[Sensor Processing]
    end
    
    subgraph "Layer 1: Hardware Abstraction"
        direction LR
        HAL1[Device Drivers]
        HAL2[Communication]
        HAL3[Memory Management]
    end
    
    subgraph "Layer 0: Hardware Platform"
        direction LR
        HW1[Flight Controller]
        HW2[Sensors]
        HW3[Actuators]
    end
    
    APP1 --> CTRL1
    APP2 --> CTRL2
    APP3 --> CTRL3
    
    CTRL1 --> EST1
    CTRL2 --> EST2
    CTRL3 --> EST3
    
    EST1 --> HAL1
    EST2 --> HAL2
    EST3 --> HAL3
    
    HAL1 --> HW1
    HAL2 --> HW2
    HAL3 --> HW3
```

### 8.2 Timing and Concurrency Diagrams

Show real-time constraints and thread relationships:

```mermaid
gantt
    title ArduPilot Real-Time Task Scheduling
    dateFormat X
    axisFormat %L ms
    
    section Fast Loop (8kHz - 125μs period)
    IMU Read           :active, imu, 0, 25
    Attitude Control   :active, att, 25, 75
    Motor Output       :active, mot, 75, 125
    
    section Medium Loop (400Hz - 2.5ms period)
    Position Control   :pos, 0, 500
    Navigation Update  :nav, 500, 1500
    Mode Processing    :mode, 1500, 2500
    
    section Slow Loop (50Hz - 20ms period)
    Telemetry TX      :telem, 0, 5000
    Parameter Update  :param, 5000, 10000
    Logging          :log, 10000, 20000
    
    section Background Tasks
    Sensor Calibration :cal, 0, 20000
    System Health     :health, 0, 20000
```

### 8.3 Error Propagation Diagrams

Document how errors flow through the system:

```mermaid
graph TD
    SENSOR_ERROR[Sensor Failure] --> DETECTION[Error Detection<br/>Health Monitoring]
    
    DETECTION --> CLASSIFY{Error<br/>Classification}
    
    CLASSIFY -->|Transient| RETRY[Retry Operation<br/>Short Timeout]
    CLASSIFY -->|Persistent| BACKUP[Switch to Backup<br/>Sensor/Mode]
    CLASSIFY -->|Critical| FAILSAFE[Activate Failsafe<br/>Emergency Response]
    
    RETRY --> RECOVERED{Recovery<br/>Successful?}
    RECOVERED -->|Yes| NORMAL[Resume Normal<br/>Operation]
    RECOVERED -->|No| BACKUP
    
    BACKUP --> DEGRADED[Degraded Mode<br/>Reduced Capability]
    DEGRADED --> MONITOR[Monitor for<br/>Primary Recovery]
    
    FAILSAFE --> EMERGENCY[Emergency Actions<br/>RTL/Land/Hold]
    EMERGENCY --> SAFE_STATE[Achieve Safe State<br/>Landing/Disarm]
    
    MONITOR --> RESTORED{Primary<br/>Restored?}
    RESTORED -->|Yes| NORMAL
    RESTORED -->|No| DEGRADED
    
    style SENSOR_ERROR fill:#ffebee,stroke:#c62828
    style FAILSAFE fill:#ffebee,stroke:#c62828
    style EMERGENCY fill:#ffebee,stroke:#c62828
    style SAFE_STATE fill:#e8f5e8,stroke:#1b5e20
    style NORMAL fill:#e8f5e8,stroke:#1b5e20
```

## 9. Documentation Integration Examples

### 9.1 Module README Template with Diagrams

```markdown
# AP_Motors Library

## Overview
The AP_Motors library provides unified motor control for all ArduPilot vehicle types.

## Architecture

```mermaid
classDiagram
    class AP_Motors {
        <<abstract>>
        +output()* void
        +set_yaw_headroom(headroom) void
        #_roll_in float
        #_pitch_in float
        #_yaw_in float
        #_throttle_in float
    }
    
    class AP_MotorsMatrix {
        +output() void
        +add_motor_raw() void
        -_motors motor[]
        -motor_enabled bool[]
    }
    
    class AP_MotorsHeli {
        +output() void
        +set_collective() void
        -_collective_in float
        -_swash_type uint8_t
    }
    
    AP_Motors <|-- AP_MotorsMatrix : implements
    AP_Motors <|-- AP_MotorsHeli : implements
```

See [detailed class hierarchy](docs/class_hierarchy.md) for complete relationships.

## Data Flow

```mermaid
flowchart LR
    AC[Attitude Controller] --> MIX[Motor Mixing]
    PC[Position Controller] --> MIX
    MIX --> ESC[ESC Output]
    ESC --> MOTORS[Physical Motors]
```

See [complete data flow documentation](docs/data_flow.md).
```

### 9.2 API Documentation with Sequence Diagrams

When documenting complex API interactions, include sequence diagrams:

```markdown
## MAVLink Parameter Protocol

The parameter protocol enables ground control stations to read and modify vehicle configuration.

```mermaid
sequenceDiagram
    participant GCS as Ground Station
    participant MAV as MAVLink Handler  
    participant PARAM as Parameter System
    
    Note over GCS,PARAM: Parameter Read Sequence
    
    GCS->>MAV: PARAM_REQUEST_LIST
    MAV->>PARAM: get_parameter_count()
    
    loop For each parameter
        MAV->>PARAM: get_parameter(index)
        PARAM-->>MAV: param_name, value, type
        MAV->>GCS: PARAM_VALUE
    end
    
    Note over GCS,PARAM: Parameter Write Sequence
    
    GCS->>MAV: PARAM_SET
    MAV->>PARAM: validate_parameter(name, value)
    alt Valid parameter
        PARAM->>PARAM: set_value(value)
        PARAM-->>MAV: new_value
        MAV->>GCS: PARAM_VALUE (confirmation)
    else Invalid parameter
        MAV->>GCS: PARAM_VALUE (original value)
    end
```
```

## 10. Best Practices Summary

### 10.1 Design Principles
1. **Clarity over Complexity** - Prefer simple, clear diagrams over complex ones
2. **Consistency** - Use standard conventions throughout all documentation
3. **Hierarchy** - Start with high-level overviews, then provide detailed views
4. **Maintenance** - Keep diagrams up-to-date with code changes
5. **Integration** - Embed diagrams appropriately in documentation flow

### 10.2 Common Mistakes to Avoid
1. **Too Much Detail** - Don't try to show everything in one diagram
2. **Inconsistent Naming** - Use the same names as in the actual code
3. **Missing Context** - Always provide brief explanations
4. **Outdated Information** - Regular review and updates required
5. **Poor Layout** - Consider visual flow and readability

### 10.3 Review Checklist
- [ ] Diagram renders correctly in GitHub/documentation system
- [ ] All component names match actual code identifiers
- [ ] Relationships accurately reflect code structure
- [ ] Appropriate level of detail for intended audience
- [ ] Consistent styling with other project diagrams
- [ ] Cross-references work correctly
- [ ] Explanatory text provides sufficient context

## Conclusion

These Mermaid diagram standards provide a comprehensive framework for documenting ArduPilot's complex architecture and systems. Consistent application of these standards will improve code comprehension, facilitate developer onboarding, and enhance the overall quality of ArduPilot documentation.

For questions or suggestions regarding these standards, please engage with the ArduPilot development community through the appropriate channels.

---

**Related Documentation:**
- [Module README Template Guidelines](module_readme_template.md)
- [API Documentation Standards](api_documentation_standards.md)
- [Contributing to ArduPilot Documentation](../contributing.md)