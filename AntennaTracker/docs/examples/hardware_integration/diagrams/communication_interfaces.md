# AntennaTracker Communication Interfaces

## Overview

This document provides comprehensive diagrams and documentation for the AntennaTracker communication architecture, detailing the MAVLink protocol integration, RC input processing, and telemetry data flows. The AntennaTracker system uses MAVLink protocol for ground control station communication with a default System ID of 2, distinguishing it from other vehicle types in multi-vehicle operations.

**Key Communication Components:**
- **GCS_MAVLink_Tracker**: Primary MAVLink protocol handler for ground control station communication
- **GCS_Tracker**: Ground control system management and telemetry coordination  
- **RC_Channels_Tracker**: Manual control input processing and RC signal integration
- **MAV_SYSTEM_ID=2**: Default system identifier for antenna tracker components

## MAVLink Communication Architecture

### Primary Communication Flow

The AntennaTracker implements a comprehensive MAVLink communication system enabling bidirectional data exchange with ground control stations, companion computers, and other MAVLink-enabled devices.

```mermaid
graph TD
    subgraph "Ground Control Station"
        GCS[Mission Planner<br/>QGroundControl<br/>Custom GCS]
        CMD[Command Interface]
        TEL[Telemetry Monitor]
        PARAM[Parameter Manager]
    end
    
    subgraph "AntennaTracker Communication Core"
        GMLT[GCS_MAVLink_Tracker<br/>Protocol Handler]
        GCT[GCS_Tracker<br/>System Manager]
        MSG[Message Router]
        QUEUE[Message Queue]
    end
    
    subgraph "Internal Systems"
        NAV[Navigation Controller]
        PID[PID Controllers]
        RC[RC Input System]
        SERVO[Servo Outputs]
        TRACK[Target Tracking]
    end
    
    subgraph "External Devices"
        RADIO[Telemetry Radio<br/>915MHz/433MHz]
        USB[USB Connection]
        UART[UART Interfaces]
    end
    
    %% Communication Paths
    GCS <-->|MAVLink Messages| RADIO
    GCS <-->|Direct USB| USB
    RADIO -->|Serial Protocol| UART
    USB -->|Serial Protocol| UART
    
    UART --> GMLT
    GMLT <--> GCT
    GCT <--> MSG
    MSG <--> QUEUE
    
    %% Internal Data Flow
    QUEUE <--> NAV
    QUEUE <--> PID
    QUEUE <--> RC
    QUEUE <--> SERVO
    QUEUE <--> TRACK
    
    %% Command Flow
    CMD -->|Commands| GCS
    TEL <--|Telemetry| GCS
    PARAM <-->|Parameters| GCS
    
    style GMLT fill:#e1f5fe
    style GCT fill:#f3e5f5
    style MSG fill:#e8f5e8
```

### MAVLink Message Processing Pipeline

The message processing system handles incoming commands, processes telemetry data, and manages bidirectional communication with multiple ground control stations.

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant Radio as Telemetry Radio
    participant GMLT as GCS_MAVLink_Tracker
    participant Handler as Message Handler
    participant System as AntennaTracker Core
    participant Response as Response Generator
    
    Note over GCS,Response: Command Processing Flow
    
    GCS->>Radio: MAVLink Command
    Radio->>GMLT: Serial Data Stream
    GMLT->>GMLT: Parse MAVLink Message
    GMLT->>Handler: Route Message by Type
    
    alt Component Arm/Disarm Command
        Handler->>System: handle_command_component_arm_disarm()
        System->>System: Validate Arming Conditions
        System->>Response: Generate ACK/NACK
    else Manual Control Command
        Handler->>System: handle_message_manual_control()
        System->>System: Process RC Override Data
        System->>Response: Update Control State
    else Global Position Command
        Handler->>System: handle_message_global_position_int()
        System->>System: Update Target Position
        System->>Response: Acknowledge Reception
    else Parameter Request
        Handler->>System: Handle Parameter Operation
        System->>System: Read/Write Parameter
        System->>Response: Return Parameter Value
    end
    
    Response->>GMLT: Format Response Message
    GMLT->>Radio: MAVLink Response
    Radio->>GCS: Telemetry Stream
    
    Note over GCS,Response: Telemetry Streaming Flow
    
    loop Continuous Telemetry (10-50Hz)
        System->>GMLT: System State Update
        GMLT->>GMLT: Format Telemetry Messages
        GMLT->>Radio: MAVLink Stream
        Radio->>GCS: Real-time Telemetry
    end
```

## RC Input Integration Architecture

### RC Channel Processing System

The AntennaTracker supports manual control through RC input channels, providing override capabilities and direct servo control for antenna positioning.

```mermaid
graph TB
    subgraph "RC Hardware Interface"
        RX[RC Receiver<br/>PPM/SBUS/PWM]
        CHAN[RC Input Channels]
        PWM[PWM Signal Processing]
    end
    
    subgraph "RC Processing Core"
        RCCT[RC_Channels_Tracker<br/>Channel Manager]
        RCT[RC_Channel_Tracker<br/>Individual Channels]
        PROC[Signal Processing]
        CALIB[Channel Calibration]
    end
    
    subgraph "Channel Assignment"
        YAW[CH_YAW = Channel 1<br/>Yaw Axis Control]
        PITCH[CH_PITCH = Channel 2<br/>Pitch Axis Control]
        AUX[Auxiliary Channels<br/>Mode Switch/Functions]
    end
    
    subgraph "Control Integration"
        MIX[Control Mixing]
        OVERRIDE[Manual Override]
        FAILSAFE[RC Failsafe<br/>Always Trusted]
        OUTPUT[Servo Commands]
    end
    
    %% Data Flow
    RX --> CHAN
    CHAN --> PWM
    PWM --> RCCT
    
    RCCT --> RCT
    RCT --> PROC
    PROC --> CALIB
    
    CALIB --> YAW
    CALIB --> PITCH
    CALIB --> AUX
    
    YAW --> MIX
    PITCH --> MIX
    AUX --> MIX
    
    MIX --> OVERRIDE
    OVERRIDE --> FAILSAFE
    FAILSAFE --> OUTPUT
    
    style RCCT fill:#fff3e0
    style RCT fill:#e8f5e8
    style YAW fill:#e1f5fe
    style PITCH fill:#f3e5f5
```

### RC Channel Configuration and Range Settings

```mermaid
graph LR
    subgraph "RC Channel Configuration"
        subgraph "Default Channel Assignments"
            CH1[Channel 1 - Yaw Control<br/>Range: ±360°<br/>Default: YAW_RANGE_DEFAULT]
            CH2[Channel 2 - Pitch Control<br/>Min: -90° (PITCH_MIN_DEFAULT)<br/>Max: +90° (PITCH_MAX_DEFAULT)]
        end
        
        subgraph "Signal Processing"
            CAL[Channel Calibration<br/>Min/Max/Trim Values]
            FILT[Signal Filtering<br/>SERVO_OUT_FILT_HZ = 0.1Hz]
            SCALE[Range Scaling<br/>PWM to Angle Conversion]
        end
        
        subgraph "Failsafe Behavior"
            TRUST[Always Trust RC Inputs<br/>in_rc_failsafe() = false]
            CONT[Continuous Operation<br/>No RC Timeout]
            SAFE[Safe Defaults<br/>Hold Last Position]
        end
    end
    
    CH1 --> CAL
    CH2 --> CAL
    CAL --> FILT
    FILT --> SCALE
    
    SCALE --> TRUST
    TRUST --> CONT
    CONT --> SAFE
    
    style CH1 fill:#e1f5fe
    style CH2 fill:#f3e5f5
    style TRUST fill:#e8f5e8
```

## System Identification and Component Configuration

### MAVLink System ID Configuration

The AntennaTracker uses a distinctive system identification scheme to enable proper message routing in multi-vehicle environments.

```mermaid
graph TD
    subgraph "MAVLink System Configuration"
        SysID[MAV_SYSTEM_ID = 2<br/>Default Antenna Tracker ID]
        CompID[MAV_COMP_ID_MISSIONPLANNER<br/>Component Identifier]
        Type[MAV_TYPE_ANTENNA_TRACKER<br/>Vehicle Type Classification]
    end
    
    subgraph "Message Routing Logic"
        Filter[Target Message Filter<br/>mavlink_check_target()]
        Route[Message Router<br/>handle_message()]
        Validate[Command Validation<br/>Authority Checks]
    end
    
    subgraph "Command Processing"
        ARM[Component Arm/Disarm<br/>handle_command_component_arm_disarm()]
        CALIB[Calibration Commands<br/>_handle_command_preflight_calibration_baro()]
        INT[Command Int Processing<br/>handle_command_int_packet()]
    end
    
    subgraph "Multi-Vehicle Environment"
        V1[Vehicle System ID=1<br/>Primary Aircraft]
        V2[Tracker System ID=2<br/>Antenna Tracker]
        V3[Vehicle System ID=3<br/>Secondary Aircraft]
        GCS_SYS[GCS System ID=255<br/>Ground Control Station]
    end
    
    SysID --> Filter
    CompID --> Route
    Type --> Validate
    
    Filter --> ARM
    Route --> CALIB
    Validate --> INT
    
    V1 <--> GCS_SYS
    V2 <--> GCS_SYS
    V3 <--> GCS_SYS
    
    style SysID fill:#ffebee
    style V2 fill:#e1f5fe
    style GCS_SYS fill:#f3e5f5
```

## Telemetry Streaming Architecture

### Navigation Controller Output and PID Tuning Data

The AntennaTracker provides specialized telemetry streams for monitoring tracking performance and control system tuning.

```mermaid
graph TB
    subgraph "Telemetry Data Sources"
        NAV[Navigation Controller<br/>Target Tracking State]
        PID_YAW[Yaw PID Controller<br/>Error/Output Data]
        PID_PITCH[Pitch PID Controller<br/>Error/Output Data]
        GPS_SYS[GPS System<br/>Position/Status Data]
        BARO[Barometer<br/>Altitude Information]
    end
    
    subgraph "Telemetry Processing"
        NAV_OUT[send_nav_controller_output()<br/>Navigation Status]
        PID_OUT[send_pid_tuning()<br/>Control Loop Performance]
        POS_OUT[send_global_position_int()<br/>Position Information]
        STATUS[System Status<br/>Health Monitoring]
    end
    
    subgraph "Message Streams"
        STREAM1[High Rate Stream<br/>10-50Hz Navigation Data]
        STREAM2[Medium Rate Stream<br/>1-10Hz System Status]
        STREAM3[Low Rate Stream<br/>0.1-1Hz Configuration]
        ON_DEMAND[On-Demand Messages<br/>Parameter/Mission Data]
    end
    
    subgraph "GCS Integration"
        PLOT[Real-time Plotting<br/>Mission Planner Graphs]
        TUNE[PID Tuning Interface<br/>Live Parameter Adjustment]
        MAP[Map Display<br/>Target/Tracker Position]
        ALARM[Alert System<br/>Tracking Loss/Errors]
    end
    
    %% Data Flow
    NAV --> NAV_OUT
    PID_YAW --> PID_OUT
    PID_PITCH --> PID_OUT
    GPS_SYS --> POS_OUT
    BARO --> STATUS
    
    NAV_OUT --> STREAM1
    PID_OUT --> STREAM1
    POS_OUT --> STREAM2
    STATUS --> STREAM2
    
    STREAM1 --> PLOT
    STREAM1 --> TUNE
    STREAM2 --> MAP
    STREAM3 --> ALARM
    ON_DEMAND --> TUNE
    
    style NAV_OUT fill:#e1f5fe
    style PID_OUT fill:#fff3e0
    style PLOT fill:#e8f5e8
    style TUNE fill:#f3e5f5
```

### Message Rate Configuration and Bandwidth Management

```mermaid
graph LR
    subgraph "Telemetry Rate Control"
        subgraph "Message Categories"
            CRIT[Critical Messages<br/>Heartbeat, System Status<br/>Rate: 1Hz Fixed]
            NAV[Navigation Data<br/>Position, Attitude<br/>Rate: 10-50Hz Configurable]
            CTRL[Control Data<br/>PID Tuning, Servo Output<br/>Rate: 5-25Hz Configurable]
            DIAG[Diagnostic Data<br/>IMU, Battery, GPS<br/>Rate: 1-10Hz Configurable]
        end
        
        subgraph "Rate Management"
            SCHED[Message Scheduler<br/>try_send_message()]
            QUEUE[Priority Queue<br/>Message Buffering]
            LIMIT[Bandwidth Limiter<br/>Link Capacity Monitor]
        end
        
        subgraph "Adaptive Control"
            DETECT[Link Quality Detection<br/>Packet Loss Monitoring]
            ADAPT[Adaptive Rate Control<br/>Dynamic Adjustment]
            PRIOR[Priority Enforcement<br/>Critical Message Protection]
        end
    end
    
    CRIT --> SCHED
    NAV --> SCHED
    CTRL --> SCHED
    DIAG --> SCHED
    
    SCHED --> QUEUE
    QUEUE --> LIMIT
    
    LIMIT --> DETECT
    DETECT --> ADAPT
    ADAPT --> PRIOR
    
    style CRIT fill:#ffebee
    style NAV fill:#e1f5fe
    style CTRL fill:#fff3e0
    style DIAG fill:#f3e5f5
```

## Integration Examples and Configuration

### Ground Control Station Setup Example

```mermaid
graph TD
    subgraph "Mission Planner Configuration"
        CONN[Connection Setup<br/>COM Port/IP Configuration]
        BAUD[Baud Rate: 57600/115200<br/>Data Bits: 8, Stop: 1, Parity: None]
        PROTO[Protocol: MAVLink 2.0<br/>System ID: 255 (GCS)]
        TARGET[Target System ID: 2<br/>AntennaTracker Component]
    end
    
    subgraph "Parameter Configuration"
        SYSID[SYSID_MYGCS = 255<br/>Ground Control Station ID]
        TRACKSYS[Target System = 2<br/>AntennaTracker to Monitor]
        STREAM[Stream Rate Configuration<br/>SR0_* Parameter Settings]
        LOG[Logging Parameters<br/>LOG_BITMASK Configuration]
    end
    
    subgraph "Telemetry Monitoring"
        HUD[HUD Display<br/>Real-time Tracking Status]
        GRAPH[Data Plotting<br/>PID Performance Graphs]
        MAP_VIEW[Map View<br/>Target/Tracker Positions]
        PARAM_VIEW[Parameter Tree<br/>Live Configuration]
    end
    
    subgraph "Control Operations"
        ARM_CTRL[Arm/Disarm Control<br/>Remote System Control]
        PARAM_SET[Parameter Adjustment<br/>PID Tuning Interface]
        MODE_SW[Mode Switching<br/>Tracking Mode Control]
        CALIB[Calibration Procedures<br/>Sensor Calibration]
    end
    
    CONN --> BAUD
    BAUD --> PROTO
    PROTO --> TARGET
    
    TARGET --> SYSID
    SYSID --> TRACKSYS
    TRACKSYS --> STREAM
    STREAM --> LOG
    
    LOG --> HUD
    HUD --> GRAPH
    GRAPH --> MAP_VIEW
    MAP_VIEW --> PARAM_VIEW
    
    PARAM_VIEW --> ARM_CTRL
    ARM_CTRL --> PARAM_SET
    PARAM_SET --> MODE_SW
    MODE_SW --> CALIB
    
    style CONN fill:#e1f5fe
    style TARGET fill:#ffebee
    style HUD fill:#e8f5e8
    style ARM_CTRL fill:#fff3e0
```

### Telemetry Radio Configuration

```mermaid
graph TB
    subgraph "Radio Hardware Setup"
        FREQ[Frequency: 915MHz/433MHz<br/>Regional Compliance]
        POWER[Transmit Power: 100mW-1W<br/>Range Optimization]
        ANTENNA[Antenna: Omnidirectional<br/>Ground/Air Station Pair]
    end
    
    subgraph "Radio Parameters"
        BAUD[Air Data Rate: 64-250 kbps<br/>Serial Speed Match]
        ECC[Error Correction: Enabled<br/>Forward Error Correction]
        NETID[Network ID: Unique<br/>Multiple Network Support]
        FLOW[Flow Control: CTS/RTS<br/>Hardware Handshaking]
    end
    
    subgraph "Connection Verification"
        RSSI[Signal Strength Monitor<br/>Link Quality Assessment]
        PACKET[Packet Loss Monitoring<br/><1% Target Rate]
        LATENCY[Round-trip Latency<br/><100ms Target]
        RANGE[Operating Range<br/>1-40km Typical]
    end
    
    FREQ --> BAUD
    POWER --> ECC
    ANTENNA --> NETID
    
    BAUD --> FLOW
    ECC --> RSSI
    NETID --> PACKET
    FLOW --> LATENCY
    
    RSSI --> RANGE
    PACKET --> RANGE
    LATENCY --> RANGE
    
    style FREQ fill:#e1f5fe
    style BAUD fill:#fff3e0
    style RSSI fill:#e8f5e8
```

## Troubleshooting and Diagnostics

### Common Communication Issues and Solutions

| Issue | Symptoms | Diagnostic Steps | Resolution |
|-------|----------|------------------|------------|
| **No Telemetry Data** | GCS shows "No Heartbeat" | Check baud rate, cable, radio power | Verify SERIAL parameters, hardware connections |
| **Intermittent Connection** | Frequent disconnections | Monitor RSSI, packet loss | Improve antenna placement, reduce interference |
| **Parameter Loading Fails** | Timeout on parameter read | Check message rates, bandwidth | Reduce telemetry stream rates temporarily |
| **Command Not Acknowledged** | Commands ignored/rejected | Verify system ID matching | Check SYSID_MYGCS and target system ID |

### Message Flow Verification

```mermaid
graph LR
    subgraph "Diagnostic Message Flow"
        subgraph "Outbound Verification"
            HEART[Heartbeat Message<br/>1Hz Regular]
            SYS_STAT[System Status<br/>Health Indicators]
            GPS_POS[Global Position<br/>Location Data]
            ATTITUDE[Attitude Data<br/>Servo Positions]
        end
        
        subgraph "Inbound Verification"
            CMD_ACK[Command Acknowledgment<br/>Success/Failure Response]
            PARAM_VAL[Parameter Values<br/>Configuration Data]
            MISSION_ACK[Mission Acknowledgment<br/>Upload/Download Status]
            HEARTBEAT_GCS[GCS Heartbeat<br/>Connection Monitoring]
        end
        
        subgraph "Health Monitoring"
            MSG_COUNT[Message Counters<br/>Sent/Received Statistics]
            ERROR_COUNT[Error Counters<br/>CRC/Timeout Failures]
            LINK_QUALITY[Link Quality<br/>Signal Strength/SNR]
            THROUGHPUT[Data Throughput<br/>Bytes/Second Monitoring]
        end
    end
    
    HEART --> MSG_COUNT
    SYS_STAT --> MSG_COUNT
    GPS_POS --> THROUGHPUT
    ATTITUDE --> THROUGHPUT
    
    CMD_ACK --> ERROR_COUNT
    PARAM_VAL --> ERROR_COUNT
    MISSION_ACK --> LINK_QUALITY
    HEARTBEAT_GCS --> LINK_QUALITY
    
    style HEART fill:#e8f5e8
    style CMD_ACK fill:#fff3e0
    style MSG_COUNT fill:#e1f5fe
```

## Performance Characteristics

### Communication Performance Metrics

| Metric | Typical Value | Maximum Value | Impact Factor |
|--------|---------------|---------------|---------------|
| **MAVLink Message Rate** | 10-50 Hz | 100 Hz | Radio bandwidth, CPU load |
| **Parameter Read Time** | 100-500 ms | 2 seconds | Number of parameters, link quality |
| **Command Response Time** | 50-200 ms | 1 second | Processing complexity, system load |
| **Telemetry Latency** | 20-100 ms | 500 ms | Radio range, interference level |

### Bandwidth Utilization

```mermaid
graph TB
    subgraph "Bandwidth Allocation"
        subgraph "Message Categories"
            CTRL[Control Messages<br/>40% - High Priority]
            TELEM[Telemetry Data<br/>35% - Regular Updates]
            PARAM[Parameters<br/>15% - Configuration]
            DEBUG[Debug Data<br/>10% - Diagnostics]
        end
        
        subgraph "Link Capacity"
            RADIO_9[9600 bps Link<br/>Basic Telemetry Only]
            RADIO_57[57600 bps Link<br/>Standard Operation]
            RADIO_115[115200 bps Link<br/>High-Rate Data]
            USB_FULL[USB Connection<br/>Full Bandwidth]
        end
        
        subgraph "Adaptive Management"
            MONITOR[Bandwidth Monitor<br/>Utilization Tracking]
            THROTTLE[Rate Throttling<br/>Dynamic Adjustment]
            PRIORITY[Priority Queue<br/>Critical Message Protection]
        end
    end
    
    CTRL --> RADIO_57
    TELEM --> RADIO_57
    PARAM --> RADIO_115
    DEBUG --> USB_FULL
    
    RADIO_9 --> MONITOR
    RADIO_57 --> MONITOR
    RADIO_115 --> THROTTLE
    USB_FULL --> PRIORITY
    
    style CTRL fill:#ffebee
    style RADIO_57 fill:#e1f5fe
    style MONITOR fill:#e8f5e8
```

## References

**Source Code Files:**
- `AntennaTracker/GCS_MAVLink_Tracker.h` - MAVLink protocol implementation and message handling
- `AntennaTracker/GCS_Tracker.h` - Ground control system management and telemetry coordination
- `AntennaTracker/RC_Channel_Tracker.h` - RC input processing and channel management
- `AntennaTracker/config.h` - System configuration including MAV_SYSTEM_ID=2 definition
- `AntennaTracker/defines.h` - System constants and logging configuration

**Related Documentation:**
- MAVLink Protocol Specification: https://mavlink.io/
- ArduPilot Ground Control Station Documentation
- AntennaTracker Configuration and Setup Guide
- RC Input Configuration and Calibration Procedures

**Key Configuration Parameters:**
- `MAV_SYSTEM_ID`: System identifier (default: 2)
- `SERIAL*_PROTOCOL`: Communication protocol selection
- `SR0_*`: Stream rate configuration parameters
- `LOG_BITMASK`: Logging enable/disable mask
- `YAW_RANGE_DEFAULT`: Yaw axis range (360°)
- `PITCH_MIN_DEFAULT`/`PITCH_MAX_DEFAULT`: Pitch axis limits (-90° to +90°)