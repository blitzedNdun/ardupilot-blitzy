# AntennaTracker Hardware Block Diagram

**Source:** `AntennaTracker/docs/examples/hardware_integration/diagrams/hardware_block_diagram.md`

## Overview

This document provides comprehensive hardware integration diagrams for the ArduPilot AntennaTracker system, illustrating physical component connections, signal flow, connector types, and wiring requirements for complete hardware setup.

**Source Citations:**
- Configuration: `AntennaTracker/config.h:15-20` (RC channel assignments)
- Servo Control: `AntennaTracker/servos.cpp:13-14` (channel functions)
- Sensor Integration: `AntennaTracker/sensors.cpp:6-50` (sensor update routines)
- System Architecture: `AntennaTracker/Tracker.h` (complete system interface)

## System Architecture Overview

The AntennaTracker hardware system consists of a flight controller, antenna servos, sensors, RC receiver, power system, and communication interfaces integrated through the ArduPilot HAL (Hardware Abstraction Layer).

```mermaid
graph TB
    subgraph "External Systems"
        GCS[Ground Control Station<br/>Mission Planner/QGC]
        VEHICLE[Tracked Vehicle<br/>UAV/Aircraft]
        PILOT[RC Transmitter<br/>Manual Control]
        GPS_SATS[GPS Satellites<br/>Position Reference]
    end
    
    subgraph "AntennaTracker Hardware System"
        FC[Flight Controller<br/>Pixhawk/CubePilot<br/>STM32-based]
        ANTENNA[Pan-Tilt Antenna Mount<br/>±180° Azimuth<br/>±90° Elevation]
        
        subgraph "Servos"
            YAW_SERVO[Yaw Servo<br/>Channel 1<br/>k_tracker_yaw]
            PITCH_SERVO[Pitch Servo<br/>Channel 2<br/>k_tracker_pitch]
        end
        
        subgraph "Sensors"
            GPS[GPS Receiver<br/>Position/Time]
            COMPASS[Compass<br/>Magnetic Heading]
            IMU[IMU<br/>Gyro/Accelerometer]
            BARO[Barometer<br/>Altitude Reference]
        end
        
        subgraph "Communication"
            TELEM[Telemetry Radio<br/>MAVLink Protocol]
            RC_RX[RC Receiver<br/>PPM/SBUS/CRSF]
            USB[USB Interface<br/>Configuration]
        end
        
        subgraph "Power System"
            BATTERY[Main Battery<br/>7.4-12.6V LiPo]
            BEC[5V BEC<br/>Servo Power]
            PM[Power Module<br/>Voltage/Current Monitor]
        end
    end
    
    %% External Connections
    GCS -.->|Telemetry<br/>57600-921600 baud| TELEM
    VEHICLE -.->|Position Data<br/>MAVLink Stream| TELEM
    PILOT -.->|Manual Control<br/>RC Channels 1-2| RC_RX
    GPS_SATS -.->|GNSS Signals<br/>L1/L2 Band| GPS
    
    %% Internal Connections
    FC -->|PWM/DShot<br/>1000-2000μs| YAW_SERVO
    FC -->|PWM/DShot<br/>1000-2000μs| PITCH_SERVO
    YAW_SERVO -->|Mechanical Drive| ANTENNA
    PITCH_SERVO -->|Mechanical Drive| ANTENNA
    
    GPS -->|UART/I2C<br/>Position Data| FC
    COMPASS -->|I2C/SPI<br/>Heading Data| FC
    IMU -->|SPI<br/>Motion Data| FC
    BARO -->|I2C/SPI<br/>Pressure Data| FC
    
    TELEM <-->|UART<br/>Bidirectional| FC
    RC_RX -->|PPM/SBUS<br/>RC Channels| FC
    USB <-->|USB 2.0<br/>Configuration| FC
    
    BATTERY -->|Power<br/>7.4-12.6V| PM
    PM -->|5V Regulated| FC
    PM -->|5V High Current| BEC
    BEC -->|5V/2-5A| YAW_SERVO
    BEC -->|5V/2-5A| PITCH_SERVO
    PM -->|Voltage/Current<br/>Analog| FC
    
    style FC fill:#e1f5fe
    style ANTENNA fill:#f3e5f5
    style YAW_SERVO fill:#e8f5e8
    style PITCH_SERVO fill:#e8f5e8
```

## Detailed Hardware Block Diagram

### Main Flight Controller Interface

**Source:** `AntennaTracker/servos.cpp:13-14` - Channel function assignments
**Source:** `AntennaTracker/config.h:15-20` - RC channel definitions

```mermaid
graph LR
    subgraph "Flight Controller Interfaces"
        subgraph "Servo Outputs"
            CH1[Channel 1 - Yaw<br/>k_tracker_yaw<br/>PWM: 1000-2000μs]
            CH2[Channel 2 - Pitch<br/>k_tracker_pitch<br/>PWM: 1000-2000μs]
        end
        
        subgraph "RC Inputs"
            RC1[RC Input 1<br/>CH_YAW<br/>Manual Yaw Control]
            RC2[RC Input 2<br/>CH_PITCH<br/>Manual Pitch Control]
        end
        
        subgraph "Serial Interfaces"
            UART1[UART1/SERIAL1<br/>GPS Receiver<br/>9600-115200 baud]
            UART2[UART2/SERIAL2<br/>Telemetry Radio<br/>57600-921600 baud]
            USB_PORT[USB Port<br/>Ground Station<br/>Configuration]
        end
        
        subgraph "I2C/SPI Sensors"
            I2C_BUS[I2C Bus<br/>Compass, Barometer<br/>100-400 kHz]
            SPI_BUS[SPI Bus<br/>IMU, External Compass<br/>1-10 MHz]
        end
        
        subgraph "Power/Analog"
            VIN[Power Input<br/>5-18V DC<br/>Regulated]
            ADC[ADC Inputs<br/>Battery Voltage<br/>Battery Current]
        end
    end
    
    style CH1 fill:#ffcdd2
    style CH2 fill:#ffcdd2
    style RC1 fill:#c8e6c9
    style RC2 fill:#c8e6c9
    style UART1 fill:#e1f5fe
    style UART2 fill:#e1f5fe
```

## Servo Control System

**Source:** `AntennaTracker/servos.cpp:16-26` - Servo initialization and range setting
**Source:** `AntennaTracker/defines.h` - Servo type definitions

```mermaid
graph TB
    subgraph "Servo Control Architecture"
        subgraph "Flight Controller"
            FC_CPU[ARM Cortex-M4/M7<br/>STM32 MCU]
            PWM_GEN[PWM Generator<br/>Timer-based Output]
            SRV_CH[SRV_Channels<br/>Output Manager]
        end
        
        subgraph "Servo Configuration"
            YAW_CFG[Yaw Servo Config<br/>±180° Range<br/>Channel 1]
            PITCH_CFG[Pitch Servo Config<br/>-90° to +90° Range<br/>Channel 2]
        end
        
        subgraph "Servo Types"
            POS_SERVO[Position Servo<br/>SERVO_TYPE_POSITION<br/>Standard PWM 1000-2000μs]
            ONOFF_SERVO[On/Off Servo<br/>SERVO_TYPE_ONOFF<br/>Bang-bang Control]
            CR_SERVO[Continuous Rotation<br/>SERVO_TYPE_CR<br/>Speed Control]
        end
        
        subgraph "Physical Servos"
            YAW_MOTOR[Yaw Servo Motor<br/>HS-645MG or Similar<br/>6V, 60°/s, 9.6kg-cm]
            PITCH_MOTOR[Pitch Servo Motor<br/>HS-645MG or Similar<br/>6V, 60°/s, 9.6kg-cm]
        end
        
        subgraph "Mechanical Interface"
            YAW_GEAR[Yaw Gearbox<br/>2:1 Reduction<br/>360° Total Range]
            PITCH_GEAR[Pitch Gearbox<br/>Direct Drive<br/>180° Total Range]
            ANTENNA_MOUNT[Antenna Mount<br/>Pan-Tilt Mechanism]
        end
    end
    
    FC_CPU --> PWM_GEN
    PWM_GEN --> SRV_CH
    SRV_CH --> YAW_CFG
    SRV_CH --> PITCH_CFG
    
    YAW_CFG --> POS_SERVO
    PITCH_CFG --> POS_SERVO
    YAW_CFG --> ONOFF_SERVO
    PITCH_CFG --> ONOFF_SERVO
    YAW_CFG --> CR_SERVO
    PITCH_CFG --> CR_SERVO
    
    POS_SERVO --> YAW_MOTOR
    POS_SERVO --> PITCH_MOTOR
    ONOFF_SERVO --> YAW_MOTOR
    ONOFF_SERVO --> PITCH_MOTOR
    CR_SERVO --> YAW_MOTOR
    CR_SERVO --> PITCH_MOTOR
    
    YAW_MOTOR --> YAW_GEAR
    PITCH_MOTOR --> PITCH_GEAR
    YAW_GEAR --> ANTENNA_MOUNT
    PITCH_GEAR --> ANTENNA_MOUNT
    
    style FC_CPU fill:#e3f2fd
    style YAW_MOTOR fill:#e8f5e8
    style PITCH_MOTOR fill:#e8f5e8
    style ANTENNA_MOUNT fill:#f3e5f5
```

## Sensor Integration Network

**Source:** `AntennaTracker/sensors.cpp:6-50` - Sensor update implementations
**Source:** `AntennaTracker/tracking.cpp` - Sensor data usage

```mermaid
graph TB
    subgraph "Sensor Network Architecture"
        subgraph "Position Sensors"
            GPS_MOD[GPS Module<br/>u-blox M8/M9<br/>UART/I2C Interface<br/>10Hz Update Rate]
            RTK_BASE[RTK Base Station<br/>RTCM3 Corrections<br/>cm-level Precision]
        end
        
        subgraph "Attitude Sensors"
            IMU_CHIP[IMU Sensor<br/>MPU6000/ICM-20689<br/>SPI Interface<br/>1-8kHz Sample Rate]
            COMPASS_INT[Internal Compass<br/>HMC5883L/IST8310<br/>I2C Interface<br/>75Hz Update]
            COMPASS_EXT[External Compass<br/>Mast-mounted<br/>Reduced Interference]
        end
        
        subgraph "Environmental Sensors"
            BARO_CHIP[Barometer<br/>MS5611/MS5837<br/>I2C/SPI Interface<br/>Altitude Reference]
            TEMP_SENSOR[Temperature Sensor<br/>Internal/External<br/>Calibration Reference]
        end
        
        subgraph "Flight Controller Processing"
            AHRS[AHRS System<br/>Attitude Estimation<br/>Kalman Filtering]
            EKF[Extended Kalman Filter<br/>EKF2/EKF3<br/>Sensor Fusion]
            NAV_FILTER[Navigation Filter<br/>Position Estimation<br/>Velocity Calculation]
        end
        
        subgraph "Data Outputs"
            ATT_DATA[Attitude Data<br/>Roll, Pitch, Yaw<br/>400Hz Update]
            POS_DATA[Position Data<br/>Lat, Lon, Alt<br/>10Hz Update]
            VEL_DATA[Velocity Data<br/>North, East, Down<br/>10Hz Filtered]
        end
    end
    
    %% GPS Connections
    GPS_MOD -->|NMEA/UBX<br/>UART 38400 baud| NAV_FILTER
    RTK_BASE -.->|RTCM3 Corrections<br/>Radio Link| GPS_MOD
    
    %% IMU Processing Chain
    IMU_CHIP -->|Raw Gyro/Accel<br/>SPI 1MHz| AHRS
    COMPASS_INT -->|Magnetic Field<br/>I2C 400kHz| AHRS
    COMPASS_EXT -->|Magnetic Field<br/>I2C 400kHz| AHRS
    
    %% Environmental Sensors
    BARO_CHIP -->|Pressure/Temp<br/>I2C/SPI| NAV_FILTER
    TEMP_SENSOR -->|Temperature<br/>ADC/I2C| AHRS
    
    %% Processing Chain
    AHRS --> EKF
    NAV_FILTER --> EKF
    EKF --> ATT_DATA
    EKF --> POS_DATA
    EKF --> VEL_DATA
    
    %% Data Flow to Tracking
    ATT_DATA --> TRACKING[Tracking Algorithm<br/>50Hz Update Loop]
    POS_DATA --> TRACKING
    VEL_DATA --> TRACKING
    
    style GPS_MOD fill:#e8f5e8
    style IMU_CHIP fill:#fff3e0
    style AHRS fill:#e3f2fd
    style EKF fill:#f3e5f5
    style TRACKING fill:#ffebee
```

## Communication System Interface

**Source:** `AntennaTracker/GCS_MAVLink_Tracker.cpp` - MAVLink implementation
**Source:** `AntennaTracker/radio.cpp` - RC input processing

```mermaid
graph LR
    subgraph "Communication Interfaces"
        subgraph "Ground Control Station"
            GCS_SW[Mission Planner<br/>QGroundControl<br/>APM Planner]
            MAV_ROUTER[MAVLink Router<br/>Message Distribution]
        end
        
        subgraph "Telemetry Radio"
            RADIO_GND[Ground Radio<br/>433/900/2.4 GHz<br/>1-100mW Power]
            RADIO_AIR[Air Radio<br/>Vehicle-mounted<br/>Bidirectional Link]
        end
        
        subgraph "RC Control System"
            RC_TX[RC Transmitter<br/>2.4GHz/900MHz<br/>Manual Override]
            RC_RX_MOD[RC Receiver<br/>PPM/SBUS/CRSF<br/>Multi-channel]
        end
        
        subgraph "Flight Controller Interfaces"
            MAV_HANDLER[MAVLink Handler<br/>Message Processing<br/>Protocol v2.0]
            RC_HANDLER[RC Input Handler<br/>Channel Mapping<br/>Failsafe Logic]
            USB_HANDLER[USB Serial Interface<br/>Direct Connection<br/>Configuration]
        end
        
        subgraph "Data Processing"
            CMD_PROC[Command Processor<br/>Mode Changes<br/>Parameter Updates]
            TELEM_GEN[Telemetry Generator<br/>Status Messages<br/>Real-time Data]
            LOG_SYS[Logging System<br/>Flight Data<br/>SD Card Storage]
        end
    end
    
    %% External Connections
    GCS_SW <-->|USB/Network<br/>Configuration| MAV_ROUTER
    MAV_ROUTER <-->|Serial/UDP<br/>57600-921600 baud| RADIO_GND
    RADIO_GND <-.->|RF Link<br/>Telemetry Data| RADIO_AIR
    
    RC_TX -.->|2.4GHz RF<br/>Control Channels| RC_RX_MOD
    
    %% Flight Controller Processing
    RADIO_AIR <-->|UART<br/>MAVLink Protocol| MAV_HANDLER
    RC_RX_MOD -->|PPM/SBUS<br/>RC Channels 1-2| RC_HANDLER
    GCS_SW <-->|USB<br/>Direct Connection| USB_HANDLER
    
    MAV_HANDLER --> CMD_PROC
    MAV_HANDLER --> TELEM_GEN
    RC_HANDLER --> CMD_PROC
    USB_HANDLER --> CMD_PROC
    
    CMD_PROC --> SERVO_CTRL[Servo Control<br/>Mode-based Output]
    TELEM_GEN --> MAV_HANDLER
    CMD_PROC --> LOG_SYS
    
    style GCS_SW fill:#e8f5e8
    style RC_TX fill:#fff3e0
    style MAV_HANDLER fill:#e3f2fd
    style CMD_PROC fill:#f3e5f5
```

## Power System Architecture

**Source:** Hardware integration requirements from `AntennaTracker/AntennaTracker.txt`

```mermaid
graph TB
    subgraph "Power Distribution System"
        subgraph "Primary Power Source"
            BATTERY[LiPo Battery<br/>3S-4S (11.1-14.8V)<br/>2200-5000mAh<br/>High Current Capable]
            FUSE[Main Fuse<br/>10-15A Protection<br/>Resettable]
        end
        
        subgraph "Power Management"
            PM[Power Module<br/>Voltage/Current Monitor<br/>Hall Effect Sensor]
            MAIN_BEC[Main BEC<br/>5V/3A Switching<br/>Flight Controller]
            SERVO_BEC[Servo BEC<br/>5-6V/5A Linear<br/>High Current Servos]
        end
        
        subgraph "Distribution"
            POWER_RAIL[5V Power Rail<br/>Low Noise<br/>Filtered]
            SERVO_RAIL[Servo Power Rail<br/>5-6V High Current<br/>Isolated]
        end
        
        subgraph "Load Distribution"
            FC_POWER[Flight Controller<br/>5V/500mA<br/>Logic Circuits]
            SENSOR_POWER[Sensors<br/>3.3V/5V<br/>GPS, IMU, Compass]
            RADIO_POWER[Telemetry Radio<br/>5V/100-500mA<br/>Variable TX Power]
            YS_POWER[Yaw Servo<br/>5-6V/2-5A Peak<br/>High Torque]
            PS_POWER[Pitch Servo<br/>5-6V/2-5A Peak<br/>High Torque]
        end
        
        subgraph "Protection & Monitoring"
            OVP[Overvoltage Protection<br/>18V Cutoff]
            UVP[Undervoltage Protection<br/>Battery Failsafe]
            OCP[Overcurrent Protection<br/>Circuit Breakers]
            TEMP_MON[Temperature Monitor<br/>Thermal Shutdown]
        end
    end
    
    %% Power Flow
    BATTERY --> FUSE
    FUSE --> PM
    PM --> MAIN_BEC
    PM --> SERVO_BEC
    
    MAIN_BEC --> POWER_RAIL
    SERVO_BEC --> SERVO_RAIL
    
    POWER_RAIL --> FC_POWER
    POWER_RAIL --> SENSOR_POWER
    POWER_RAIL --> RADIO_POWER
    
    SERVO_RAIL --> YS_POWER
    SERVO_RAIL --> PS_POWER
    
    %% Monitoring
    PM -->|Analog Voltage<br/>0-5V Scaled| FC_POWER
    PM -->|Analog Current<br/>0-5V Scaled| FC_POWER
    
    %% Protection
    BATTERY --> OVP
    PM --> UVP
    SERVO_BEC --> OCP
    SERVO_BEC --> TEMP_MON
    
    OVP -.->|Shutdown Signal| MAIN_BEC
    UVP -.->|Low Battery Alert| FC_POWER
    OCP -.->|Current Limit| SERVO_BEC
    TEMP_MON -.->|Thermal Alert| SERVO_BEC
    
    style BATTERY fill:#ffcdd2
    style MAIN_BEC fill:#c8e6c9
    style SERVO_BEC fill:#c8e6c9
    style YS_POWER fill:#e1f5fe
    style PS_POWER fill:#e1f5fe
```

## Wiring Harness and Connectors

### Standard Connector Pinouts

**Flight Controller Main Connectors:**

| Connector | Pins | Function | Wire Gauge | Notes |
|-----------|------|----------|------------|--------|
| **MAIN OUT 1** | 3-pin | Yaw Servo (CH1) | 22 AWG | Signal, 5V, Ground |
| **MAIN OUT 2** | 3-pin | Pitch Servo (CH2) | 22 AWG | Signal, 5V, Ground |
| **RC IN** | 3-pin | RC Receiver Input | 24 AWG | Signal, 5V, Ground |
| **GPS** | 6-pin | GPS Module | 26 AWG | UART TX/RX, I2C, 5V, Ground |
| **I2C** | 4-pin | Compass/Barometer | 26 AWG | SDA, SCL, 5V, Ground |
| **TELEM1** | 6-pin | Primary Telemetry | 26 AWG | UART TX/RX, RTS/CTS, 5V, Ground |
| **POWER** | 6-pin | Power Module | 18 AWG | VCC, GND, Voltage, Current sense |

**Servo Connector Standard (Futaba/JR):**

```
┌─────────────────┐
│  Signal (White) │ ── PWM Control (1000-2000μs)
├─────────────────┤
│  Power (Red)    │ ── +5V to +6V (2-5A capability)
├─────────────────┤
│  Ground (Black) │ ── Common Ground Reference
└─────────────────┘
```

### RC Channel Assignments

**Source:** `AntennaTracker/config.h:15-20` - RC channel definitions

| RC Channel | Function | Range | Direction | Notes |
|------------|----------|-------|-----------|--------|
| **Channel 1** | Yaw Control | ±180° | May require RC1_REV=-1 | Manual azimuth override |
| **Channel 2** | Pitch Control | -90° to +90° | May require RC2_REV=-1 | Manual elevation override |
| **Channel 3** | *Not Used* | - | - | Available for expansion |
| **Channel 4** | *Not Used* | - | - | Available for expansion |

### Servo Configuration Parameters

**Source:** `AntennaTracker/servos.cpp:57-84` - Position servo documentation

**RC Channel 1 (Yaw Servo) Configuration:**
```
RC1_MIN = 680      # Minimum PWM (μs) for -180° position
RC1_MAX = 2380     # Maximum PWM (μs) for +180° position  
RC1_REV = -1       # Reverse for correct rotation direction
RC1_TRIM = 1530    # Center position PWM value
```

**RC Channel 2 (Pitch Servo) Configuration:**
```
RC2_MIN = 640      # Minimum PWM (μs) for -90° position
RC2_MAX = 2540     # Maximum PWM (μs) for +90° position
RC2_REV = -1       # Reverse for correct elevation direction
RC2_TRIM = 1590    # Center position PWM value
```

### PID Controller Tuning

**Source:** `AntennaTracker/servos.cpp:70-74` - PID tuning recommendations

**Pitch Control PID (PITCH2SRV):**
```
PITCH2SRV_P = 0.100000      # Proportional gain
PITCH2SRV_I = 0.020000      # Integral gain  
PITCH2SRV_D = 0.000000      # Derivative gain
PITCH2SRV_IMAX = 4000.000   # Integrator limit (centidegrees)
```

**Yaw Control PID (YAW2SRV):**
```
YAW2SRV_P = 0.100000        # Similar gains to pitch
YAW2SRV_I = 0.020000        # Adjust based on servo response
YAW2SRV_D = 0.000000        # Usually zero for position control
YAW2SRV_IMAX = 4000.000     # Prevent integrator windup
```

## Installation Guidelines

### Physical Mounting Requirements

1. **Flight Controller Mounting:**
   - Vibration-damped mount
   - Arrow pointing toward antenna front
   - Protection from weather/EMI

2. **Antenna Mount Assembly:**
   - Level platform required
   - 360° yaw rotation clearance
   - ±90° pitch rotation clearance
   - Adequate servo torque for wind loading

3. **Power System Placement:**
   - External 5V BEC for servo power
   - Short, heavy gauge servo power wires
   - Battery capacity for mission duration

4. **Sensor Placement:**
   - GPS with clear sky view
   - External compass away from motors
   - Barometer protected from wind

### Safety and Testing Procedures

**Source:** `AntennaTracker/tracking.cpp` - Safety interlocks

1. **Pre-flight Checks:**
   - Safety switch armed
   - All sensors healthy
   - RC control functional
   - Servo range limits verified

2. **Calibration Sequence:**
   - Compass calibration in final location
   - RC calibration with full stick travel
   - Servo limit testing and adjustment
   - PID tuning for smooth tracking

3. **Operational Testing:**
   - Manual control verification
   - Automatic tracking accuracy
   - Failsafe response testing
   - Communication range validation

## Conclusion

This hardware block diagram provides comprehensive documentation for integrating all components of the ArduPilot AntennaTracker system. The diagrams show the complete signal flow from sensors through the flight controller to servo actuators, enabling reliable antenna pointing control for maintaining communication links with tracked vehicles.

**Key Integration Points:**
- RC channels 1 and 2 mapped to yaw and pitch control
- Servo types configurable (Position/On-Off/Continuous Rotation)
- Multiple sensor inputs fused through EKF for accurate tracking
- MAVLink communication protocol for ground station integration
- Safety interlocks and failsafe systems for reliable operation

For detailed implementation guidance, refer to the source code files referenced throughout this document and the complete system integration procedures in `AntennaTracker/AntennaTracker.txt`.