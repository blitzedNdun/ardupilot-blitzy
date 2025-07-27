# AntennaTracker System Architecture

## Overview

The AntennaTracker system is a comprehensive autonomous antenna tracking solution designed to maintain precise orientation toward moving vehicles. This document provides detailed system architecture diagrams and component descriptions using Mermaid visualization to illustrate the complex relationships between core subsystems.

The AntennaTracker follows ArduPilot's modular architecture patterns, inheriting from the AP_Vehicle base class while implementing vehicle-specific functionality for precision antenna positioning and target tracking.

**Source Code References:**
- Primary implementation: `AntennaTracker/Tracker.h`
- Mode system: `AntennaTracker/mode.h`  
- Parameter definitions: `AntennaTracker/Parameters.h`

## Core System Architecture

### High-Level Component Overview

```mermaid
graph TB
    subgraph "ArduPilot Framework"
        APV[AP_Vehicle Base Class<br/>Core vehicle infrastructure]
    end
    
    subgraph "AntennaTracker Core"
        TRK[Tracker Class<br/>Main controller inheriting from AP_Vehicle]
        
        subgraph "Mode Management System"
            MODE[Mode Base Class<br/>Abstract mode interface]
            AUTO[ModeAuto<br/>Automatic tracking]
            MANUAL[ModeManual<br/>Manual control] 
            GUIDED[ModeGuided<br/>External guidance]
            SCAN[ModeScan<br/>Search pattern]
            STOP[ModeStop<br/>Stationary position]
            SERVO[ModeServoTest<br/>Hardware testing]
            INIT[ModeInitialising<br/>Startup sequence]
        end
        
        subgraph "Control Systems"
            SERVO_SYS[Servo Control System<br/>Pitch and yaw positioning]
            NAV[Navigation Controller<br/>Target tracking algorithms]
            PID_YAW[PID Yaw Controller<br/>Yaw axis control]
            PID_PITCH[PID Pitch Controller<br/>Pitch axis control]
        end
        
        subgraph "Sensor Integration"
            AHRS[AHRS System<br/>Attitude estimation]
            GPS[GPS Receiver<br/>Position data]
            COMPASS[Compass<br/>Heading reference]
            BARO[Barometer<br/>Altitude measurement]
        end
        
        subgraph "Communication"
            GCS[GCS_Tracker<br/>Ground control interface]
            MAVLINK[MAVLink Protocol<br/>Telemetry and commands]
            RC[RC_Channels_Tracker<br/>Manual control input]
        end
        
        subgraph "System Management"
            PARAMS[Parameters<br/>Configuration storage]
            BATTERY[Battery Monitor<br/>Power management]
            LOGGING[AP_Logger<br/>Data recording]
            ARMING[AP_Arming_Tracker<br/>Safety systems]
        end
    end
    
    subgraph "Hardware Interfaces"
        SERVOS[Physical Servos<br/>Pan/tilt actuators]
        RADIO[RC Receiver<br/>Manual control]
        SENSORS[Physical Sensors<br/>IMU, GPS, etc.]
        GCS_HW[Ground Station<br/>Mission Planner/QGC]
    end
    
    %% Core inheritance and composition relationships
    APV --> TRK
    TRK --> MODE
    MODE --> AUTO
    MODE --> MANUAL
    MODE --> GUIDED
    MODE --> SCAN
    MODE --> STOP
    MODE --> SERVO
    MODE --> INIT
    
    %% Control system integration
    TRK --> SERVO_SYS
    TRK --> NAV
    TRK --> PID_YAW
    TRK --> PID_PITCH
    
    %% Sensor integration
    TRK --> AHRS
    TRK --> GPS
    TRK --> COMPASS
    TRK --> BARO
    
    %% Communication systems
    TRK --> GCS
    TRK --> MAVLINK
    TRK --> RC
    
    %% System management
    TRK --> PARAMS
    TRK --> BATTERY
    TRK --> LOGGING
    TRK --> ARMING
    
    %% Hardware interfaces
    SERVO_SYS --> SERVOS
    RC --> RADIO
    AHRS --> SENSORS
    GPS --> SENSORS
    COMPASS --> SENSORS
    BARO --> SENSORS
    GCS --> GCS_HW
    
    %% Styling for different component types
    classDef coreClass fill:#e1f5fe,stroke:#01579b,stroke-width:2px
    classDef modeClass fill:#f3e5f5,stroke:#4a148c,stroke-width:2px
    classDef controlClass fill:#e8f5e8,stroke:#1b5e20,stroke-width:2px
    classDef sensorClass fill:#fff3e0,stroke:#e65100,stroke-width:2px
    classDef commClass fill:#fce4ec,stroke:#880e4f,stroke-width:2px
    classDef hardwareClass fill:#f1f8e9,stroke:#33691e,stroke-width:2px
    
    class TRK,APV coreClass
    class AUTO,MANUAL,GUIDED,SCAN,STOP,SERVO,INIT,MODE modeClass
    class SERVO_SYS,NAV,PID_YAW,PID_PITCH controlClass
    class AHRS,GPS,COMPASS,BARO sensorClass
    class GCS,MAVLINK,RC commClass
    class SERVOS,RADIO,SENSORS,GCS_HW hardwareClass
```

### Detailed Class Hierarchy and Inheritance

```mermaid
classDiagram
    class AP_Vehicle {
        <<abstract>>
        +init_ardupilot()
        +setup()
        +loop()
        +set_mode()
        +get_scheduler_tasks()
        +load_parameters()
    }
    
    class Tracker {
        -Parameters g
        -uint32_t start_time_ms
        -RC_Channels_Tracker rc_channels
        -SRV_Channels servo_channels
        -GCS_Tracker _gcs
        -AP_BattMonitor battery
        -Location current_loc
        -Mode* mode
        -NavStatus nav_status
        -VehicleState vehicle
        
        +arm_servos()
        +disarm_servos()
        +set_mode(Mode& newmode)
        +update_tracking()
        +update_bearing_and_distance()
        +init_servos()
        +update_pitch_servo(float pitch)
        +update_yaw_servo(float yaw)
    }
    
    class Mode {
        <<abstract>>
        +number() Mode::Number
        +name() const char*
        +requires_armed_servos() bool
        +update()
        #update_scan()
        #update_auto()
        #calc_angle_error(float pitch, float yaw, bool reversed)
    }
    
    class ModeAuto {
        +number() AUTO
        +name() "Auto"
        +requires_armed_servos() true
        +update()
    }
    
    class ModeManual {
        +number() MANUAL
        +name() "Manual"
        +requires_armed_servos() true
        +update()
    }
    
    class ModeGuided {
        -Quaternion _target_att
        -bool _use_yaw_rate
        -float _yaw_rate_rads
        
        +number() GUIDED
        +name() "Guided"
        +requires_armed_servos() true
        +update()
        +set_angle(Quaternion& target_att, bool use_yaw_rate, float yaw_rate_rads)
    }
    
    class ModeScan {
        +number() SCAN
        +name() "Scan"
        +requires_armed_servos() true
        +update()
    }
    
    class ModeStop {
        +number() STOP
        +name() "Stop"
        +requires_armed_servos() false
        +update()
    }
    
    class ModeServoTest {
        +number() SERVOTEST
        +name() "ServoTest"
        +requires_armed_servos() true
        +update()
        +set_servo(uint8_t servo_num, uint16_t pwm) bool
    }
    
    class ModeInitialising {
        +number() INITIALISING
        +name() "Initialising"
        +requires_armed_servos() false
        +update()
    }
    
    class Parameters {
        +AP_Float yaw_slew_time
        +AP_Float pitch_slew_time
        +AP_Float start_latitude
        +AP_Float start_longitude
        +AP_Int16 sysid_target
        +AP_Int8 servo_pitch_type
        +AP_Int8 servo_yaw_type
        +AC_PID pidPitch2Srv
        +AC_PID pidYaw2Srv
    }
    
    %% Inheritance relationships
    AP_Vehicle <|-- Tracker
    Mode <|-- ModeAuto
    Mode <|-- ModeManual
    Mode <|-- ModeGuided
    Mode <|-- ModeScan
    Mode <|-- ModeStop
    Mode <|-- ModeServoTest
    Mode <|-- ModeInitialising
    
    %% Composition relationships
    Tracker *-- Parameters : contains
    Tracker *-- Mode : current_mode
    Tracker *-- ModeAuto : mode_auto
    Tracker *-- ModeManual : mode_manual
    Tracker *-- ModeGuided : mode_guided
    Tracker *-- ModeScan : mode_scan
    Tracker *-- ModeStop : mode_stop
    Tracker *-- ModeServoTest : mode_servotest
    Tracker *-- ModeInitialising : mode_initialising
```

## System Data Flow Architecture

### Real-Time Control Loop Data Flow

```mermaid
flowchart TD
    subgraph "Input Sources"
        TARGET[Target Vehicle<br/>Position Updates]
        RC_INPUT[RC Controller<br/>Manual Commands]
        GCS_CMD[Ground Station<br/>Mode Commands]
        MISSION[Mission Planner<br/>Waypoint Data]
    end
    
    subgraph "Sensor Data Processing"
        GPS_DATA[GPS Position<br/>Tracker Location]
        IMU_DATA[IMU Sensors<br/>Attitude Data]
        COMPASS_DATA[Compass<br/>Heading Reference]
        BARO_DATA[Barometer<br/>Altitude Data]
    end
    
    subgraph "State Estimation"
        AHRS_PROC[AHRS Processing<br/>Attitude Estimation]
        POS_EST[Position Estimation<br/>Tracker Location]
        VEH_EST[Vehicle State<br/>Target Position/Velocity]
    end
    
    subgraph "Navigation Processing"
        BEARING[Bearing Calculation<br/>Direction to Target]
        DISTANCE[Distance Calculation<br/>Range to Target]
        ANGLES[Angle Calculation<br/>Required Pitch/Yaw]
        ERROR_CALC[Error Calculation<br/>Current vs Target Angles]
    end
    
    subgraph "Control Processing"
        MODE_LOGIC[Mode Logic<br/>Auto/Manual/Guided/Scan]
        PID_YAW_CTRL[Yaw PID Controller<br/>Horizontal Control]
        PID_PITCH_CTRL[Pitch PID Controller<br/>Vertical Control]
        SERVO_MIX[Servo Mixing<br/>Command Generation]
    end
    
    subgraph "Output Systems"
        YAW_SERVO[Yaw Servo<br/>Horizontal Actuator]
        PITCH_SERVO[Pitch Servo<br/>Vertical Actuator]
        TELEMETRY[Telemetry Output<br/>Status Reporting]
        LOGGING[Data Logging<br/>System Recording]
    end
    
    %% Primary data flow paths
    TARGET --> VEH_EST
    RC_INPUT --> MODE_LOGIC
    GCS_CMD --> MODE_LOGIC
    MISSION --> MODE_LOGIC
    
    GPS_DATA --> POS_EST
    IMU_DATA --> AHRS_PROC
    COMPASS_DATA --> AHRS_PROC
    BARO_DATA --> POS_EST
    
    AHRS_PROC --> ANGLES
    POS_EST --> BEARING
    POS_EST --> DISTANCE
    VEH_EST --> BEARING
    VEH_EST --> DISTANCE
    
    BEARING --> ANGLES
    DISTANCE --> ANGLES
    ANGLES --> ERROR_CALC
    
    ERROR_CALC --> MODE_LOGIC
    MODE_LOGIC --> PID_YAW_CTRL
    MODE_LOGIC --> PID_PITCH_CTRL
    
    PID_YAW_CTRL --> SERVO_MIX
    PID_PITCH_CTRL --> SERVO_MIX
    
    SERVO_MIX --> YAW_SERVO
    SERVO_MIX --> PITCH_SERVO
    SERVO_MIX --> TELEMETRY
    SERVO_MIX --> LOGGING
    
    %% Feedback loops
    YAW_SERVO -.-> ERROR_CALC
    PITCH_SERVO -.-> ERROR_CALC
    
    %% Styling
    classDef inputClass fill:#e3f2fd,stroke:#0277bd,stroke-width:2px
    classDef sensorClass fill:#fff3e0,stroke:#e65100,stroke-width:2px
    classDef processClass fill:#e8f5e8,stroke:#2e7d32,stroke-width:2px
    classDef controlClass fill:#f3e5f5,stroke:#7b1fa2,stroke-width:2px
    classDef outputClass fill:#fce4ec,stroke:#c2185b,stroke-width:2px
    
    class TARGET,RC_INPUT,GCS_CMD,MISSION inputClass
    class GPS_DATA,IMU_DATA,COMPASS_DATA,BARO_DATA sensorClass
    class AHRS_PROC,POS_EST,VEH_EST,BEARING,DISTANCE,ANGLES,ERROR_CALC processClass
    class MODE_LOGIC,PID_YAW_CTRL,PID_PITCH_CTRL,SERVO_MIX controlClass
    class YAW_SERVO,PITCH_SERVO,TELEMETRY,LOGGING outputClass
```

### Mode Transition State Machine

```mermaid
stateDiagram-v2
    [*] --> INITIALISING: Power On
    
    INITIALISING --> MANUAL: Initialization Complete
    INITIALISING --> STOP: Initialization Failure
    
    MANUAL --> AUTO: Auto Mode Selected
    MANUAL --> GUIDED: Guided Mode Selected
    MANUAL --> SCAN: Scan Mode Selected
    MANUAL --> STOP: Stop Command
    MANUAL --> SERVOTEST: Test Mode Selected
    
    AUTO --> MANUAL: Manual Override
    AUTO --> GUIDED: Guided Command
    AUTO --> SCAN: Scan Command
    AUTO --> STOP: Stop Command
    AUTO --> STOP: Target Lost
    
    GUIDED --> MANUAL: Manual Override
    GUIDED --> AUTO: Auto Command
    GUIDED --> SCAN: Scan Command
    GUIDED --> STOP: Stop Command
    
    SCAN --> MANUAL: Manual Override
    SCAN --> AUTO: Target Acquired
    SCAN --> GUIDED: Guided Command
    SCAN --> STOP: Stop Command
    
    SERVOTEST --> MANUAL: Test Complete
    SERVOTEST --> STOP: Emergency Stop
    
    STOP --> MANUAL: Manual Restart
    STOP --> AUTO: Auto Restart
    STOP --> SCAN: Scan Restart
    
    note right of INITIALISING
        System startup, sensor 
        calibration, parameter 
        loading
    end note
    
    note right of AUTO
        Autonomous tracking of
        target vehicle using
        position updates
    end note
    
    note right of MANUAL
        Direct pilot control
        via RC transmitter
        input
    end note
    
    note right of GUIDED
        External computer
        control via MAVLink
        commands
    end note
    
    note right of SCAN
        Search pattern when
        target is lost or
        unknown
    end note
```

## Component Integration Details

### Servo Control System Architecture

```mermaid
graph LR
    subgraph "Control Input Processing"
        ANGLE_CMD[Angle Commands<br/>from Navigation]
        RC_OVERRIDE[RC Override<br/>Manual Control]
        MODE_SEL[Mode Selection<br/>Control Source]
    end
    
    subgraph "PID Control Processing"
        PID_YAW[Yaw PID Controller<br/>pidYaw2Srv]
        PID_PITCH[Pitch PID Controller<br/>pidPitch2Srv]
        
        subgraph "PID Parameters"
            YAW_P[Yaw P Gain<br/>Proportional Response]
            YAW_I[Yaw I Gain<br/>Integral Response]
            YAW_D[Yaw D Gain<br/>Derivative Response]
            PITCH_P[Pitch P Gain<br/>Proportional Response]
            PITCH_I[Pitch I Gain<br/>Integral Response]
            PITCH_D[Pitch D Gain<br/>Derivative Response]
        end
    end
    
    subgraph "Servo Type Processing"
        SERVO_TYPE[Servo Type Selection<br/>Position/OnOff/CR]
        
        subgraph "Position Servo"
            POS_YAW[Position Yaw<br/>Direct angle control]
            POS_PITCH[Position Pitch<br/>Direct angle control]
        end
        
        subgraph "OnOff Servo"
            ONOFF_YAW[OnOff Yaw<br/>Binary direction control]
            ONOFF_PITCH[OnOff Pitch<br/>Binary direction control]
        end
        
        subgraph "Continuous Rotation"
            CR_YAW[CR Yaw<br/>Rate-based control]
            CR_PITCH[CR Pitch<br/>Rate-based control]
        end
    end
    
    subgraph "Output Processing"
        PWM_YAW[Yaw PWM Output<br/>1000-2000 microseconds]
        PWM_PITCH[Pitch PWM Output<br/>1000-2000 microseconds]
        SLEW_LIMIT[Slew Rate Limiting<br/>Smooth movement]
        FILTER[Low Pass Filter<br/>Noise reduction]
    end
    
    subgraph "Hardware Interface"
        YAW_SERVO_HW[Yaw Servo Hardware<br/>Physical actuator]
        PITCH_SERVO_HW[Pitch Servo Hardware<br/>Physical actuator]
    end
    
    %% Control flow
    ANGLE_CMD --> MODE_SEL
    RC_OVERRIDE --> MODE_SEL
    MODE_SEL --> PID_YAW
    MODE_SEL --> PID_PITCH
    
    %% PID parameter connections
    YAW_P --> PID_YAW
    YAW_I --> PID_YAW
    YAW_D --> PID_YAW
    PITCH_P --> PID_PITCH
    PITCH_I --> PID_PITCH
    PITCH_D --> PID_PITCH
    
    %% Servo type processing
    PID_YAW --> SERVO_TYPE
    PID_PITCH --> SERVO_TYPE
    SERVO_TYPE --> POS_YAW
    SERVO_TYPE --> POS_PITCH
    SERVO_TYPE --> ONOFF_YAW
    SERVO_TYPE --> ONOFF_PITCH
    SERVO_TYPE --> CR_YAW
    SERVO_TYPE --> CR_PITCH
    
    %% Output processing
    POS_YAW --> PWM_YAW
    POS_PITCH --> PWM_PITCH
    ONOFF_YAW --> PWM_YAW
    ONOFF_PITCH --> PWM_PITCH
    CR_YAW --> PWM_YAW
    CR_PITCH --> PWM_PITCH
    
    PWM_YAW --> SLEW_LIMIT
    PWM_PITCH --> SLEW_LIMIT
    SLEW_LIMIT --> FILTER
    
    %% Hardware output
    FILTER --> YAW_SERVO_HW
    FILTER --> PITCH_SERVO_HW
```

### Communication System Integration

```mermaid
graph TB
    subgraph "External Communication Interfaces"
        GCS_EXT[Ground Control Station<br/>Mission Planner/QGC]
        RC_TX[RC Transmitter<br/>Manual control input]
        TARGET_VEH[Target Vehicle<br/>Tracked aircraft/vehicle]
        COMPANION[Companion Computer<br/>High-level control]
    end
    
    subgraph "Communication Protocol Layer"
        MAVLINK_PROT[MAVLink Protocol<br/>Primary communication]
        RC_PROT[RC Protocol<br/>PPM/SBUS/PWM]
        SERIAL_PROT[Serial Protocols<br/>UART/USB interfaces]
    end
    
    subgraph "AntennaTracker Communication Core"
        GCS_TRACKER[GCS_Tracker<br/>MAVLink interface]
        RC_CHANNELS[RC_Channels_Tracker<br/>Input processing]
        MAVLINK_HANDLER[MAVLink Handler<br/>Message routing]
        
        subgraph "Communication Functions"
            PARAM_MGT[Parameter Management<br/>Configuration sync]
            TELEM_STREAM[Telemetry Streaming<br/>Status reporting]
            CMD_PROC[Command Processing<br/>Mode changes/waypoints]
            MISSION_MGT[Mission Management<br/>Upload/download]
        end
    end
    
    subgraph "Internal System Integration"
        TRACKER_CORE[Tracker Core<br/>Main controller]
        MODE_SYSTEM[Mode System<br/>Behavior control]
        NAV_SYSTEM[Navigation System<br/>Target tracking]
        SERVO_SYSTEM[Servo System<br/>Actuator control]
    end
    
    %% External connections
    GCS_EXT <==> MAVLINK_PROT
    RC_TX <==> RC_PROT
    TARGET_VEH <==> MAVLINK_PROT
    COMPANION <==> SERIAL_PROT
    
    %% Protocol processing
    MAVLINK_PROT <==> GCS_TRACKER
    RC_PROT <==> RC_CHANNELS
    SERIAL_PROT <==> MAVLINK_HANDLER
    
    %% Communication functions
    GCS_TRACKER <--> PARAM_MGT
    GCS_TRACKER <--> TELEM_STREAM
    GCS_TRACKER <--> CMD_PROC
    GCS_TRACKER <--> MISSION_MGT
    MAVLINK_HANDLER <--> PARAM_MGT
    MAVLINK_HANDLER <--> CMD_PROC
    
    %% System integration
    PARAM_MGT --> TRACKER_CORE
    TELEM_STREAM <-- TRACKER_CORE
    CMD_PROC --> MODE_SYSTEM
    RC_CHANNELS --> MODE_SYSTEM
    
    TRACKER_CORE <--> NAV_SYSTEM
    TRACKER_CORE <--> SERVO_SYSTEM
    MODE_SYSTEM --> NAV_SYSTEM
    NAV_SYSTEM --> SERVO_SYSTEM
    
    %% Message flow indicators
    GCS_EXT -.->|Commands/Parameters| GCS_TRACKER
    GCS_TRACKER -.->|Telemetry/Status| GCS_EXT
    TARGET_VEH -.->|Position Updates| MAVLINK_HANDLER
    RC_TX -.->|Manual Control| RC_CHANNELS
```

## Parameter System Architecture

### Parameter Categories and Relationships

```mermaid
graph TB
    subgraph "Parameter Storage System"
        PARAM_CORE[Parameters Class<br/>Configuration management]
        EEPROM[EEPROM Storage<br/>Persistent memory]
        VAR_INFO[var_info Table<br/>Metadata definitions]
    end
    
    subgraph "Control Parameters"
        subgraph "Servo Configuration"
            SERVO_YAW_TYPE[servo_yaw_type<br/>Position/OnOff/CR servo type]
            SERVO_PITCH_TYPE[servo_pitch_type<br/>Position/OnOff/CR servo type]
            YAW_TRIM[yaw_trim<br/>Servo center position offset]
            PITCH_TRIM[pitch_trim<br/>Servo center position offset]
            YAW_RANGE[yaw_range<br/>Total yaw movement range]
            PITCH_MIN[pitch_min<br/>Minimum pitch angle limit]
            PITCH_MAX[pitch_max<br/>Maximum pitch angle limit]
        end
        
        subgraph "Movement Parameters"
            YAW_SLEW[yaw_slew_time<br/>Maximum yaw movement rate]
            PITCH_SLEW[pitch_slew_time<br/>Maximum pitch movement rate]
            MIN_REVERSE[min_reverse_time<br/>Minimum time between direction changes]
        end
        
        subgraph "OnOff Servo Settings"
            ONOFF_YAW_RATE[onoff_yaw_rate<br/>Pulse rate for OnOff yaw]
            ONOFF_PITCH_RATE[onoff_pitch_rate<br/>Pulse rate for OnOff pitch]
            ONOFF_YAW_MIN[onoff_yaw_mintime<br/>Minimum pulse duration yaw]
            ONOFF_PITCH_MIN[onoff_pitch_mintime<br/>Minimum pulse duration pitch]
        end
    end
    
    subgraph "Tracking Parameters"
        subgraph "Target Configuration"
            SYSID_TARGET[sysid_target<br/>MAVLink system ID to track]
            DISTANCE_MIN[distance_min<br/>Minimum tracking distance]
            ALT_SOURCE[alt_source<br/>Altitude data source selection]
        end
        
        subgraph "Position Settings"
            START_LAT[start_latitude<br/>Tracker home latitude]
            START_LON[start_longitude<br/>Tracker home longitude]
            STARTUP_DELAY[startup_delay<br/>Delay before tracking starts]
        end
        
        subgraph "Scan Mode Settings"
            SCAN_SPEED_YAW[scan_speed_yaw<br/>Yaw axis scan rate]
            SCAN_SPEED_PITCH[scan_speed_pitch<br/>Pitch axis scan rate]
        end
    end
    
    subgraph "System Parameters"
        subgraph "PID Controllers"
            PID_YAW[pidYaw2Srv<br/>Yaw axis PID gains]
            PID_PITCH[pidPitch2Srv<br/>Pitch axis PID gains]
        end
        
        subgraph "Operation Settings"  
            INITIAL_MODE[initial_mode<br/>Startup mode selection]
            AUTO_OPTS[auto_opts<br/>Auto mode option flags]
            DISARM_PWM[disarm_pwm<br/>Servo position when disarmed]
        end
        
        subgraph "Communication Settings"
            MAVLINK_RATE[mavlink_update_rate<br/>Telemetry transmission rate]
            GCS_PID_MASK[gcs_pid_mask<br/>PID tuning message mask]
        end
        
        subgraph "Logging Configuration"
            LOG_BITMASK[log_bitmask<br/>Data logging selection mask]
        end
    end
    
    %% Parameter system relationships
    PARAM_CORE --> EEPROM
    VAR_INFO --> PARAM_CORE
    
    %% Control parameter connections
    PARAM_CORE --> SERVO_YAW_TYPE
    PARAM_CORE --> SERVO_PITCH_TYPE
    PARAM_CORE --> YAW_TRIM
    PARAM_CORE --> PITCH_TRIM
    PARAM_CORE --> YAW_RANGE
    PARAM_CORE --> PITCH_MIN
    PARAM_CORE --> PITCH_MAX
    PARAM_CORE --> YAW_SLEW
    PARAM_CORE --> PITCH_SLEW
    PARAM_CORE --> MIN_REVERSE
    PARAM_CORE --> ONOFF_YAW_RATE
    PARAM_CORE --> ONOFF_PITCH_RATE
    PARAM_CORE --> ONOFF_YAW_MIN
    PARAM_CORE --> ONOFF_PITCH_MIN
    
    %% Tracking parameter connections
    PARAM_CORE --> SYSID_TARGET
    PARAM_CORE --> DISTANCE_MIN
    PARAM_CORE --> ALT_SOURCE
    PARAM_CORE --> START_LAT
    PARAM_CORE --> START_LON
    PARAM_CORE --> STARTUP_DELAY
    PARAM_CORE --> SCAN_SPEED_YAW
    PARAM_CORE --> SCAN_SPEED_PITCH
    
    %% System parameter connections
    PARAM_CORE --> PID_YAW
    PARAM_CORE --> PID_PITCH
    PARAM_CORE --> INITIAL_MODE
    PARAM_CORE --> AUTO_OPTS
    PARAM_CORE --> DISARM_PWM
    PARAM_CORE --> MAVLINK_RATE
    PARAM_CORE --> GCS_PID_MASK
    PARAM_CORE --> LOG_BITMASK
```

## Integration Guides

### Adding New Tracking Modes

To implement a new tracking mode in the AntennaTracker system:

#### 1. Mode Class Definition

Create a new mode class inheriting from the base `Mode` class:

```cpp
// In mode.h
class ModeCustom : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::CUSTOM; }
    const char* name() const override { return "Custom"; }
    bool requires_armed_servos() const override { return true; }
    void update() override;
    
private:
    // Custom mode-specific variables
    float custom_parameter;
    bool custom_state;
};
```

#### 2. Mode Registration

Add the new mode to the Tracker class:

```cpp
// In Tracker.h
class Tracker : public AP_Vehicle {
    // ... existing code ...
    ModeCustom mode_custom;  // Add new mode instance
    
    // Update mode_from_mode_num function to include new mode
    Mode *mode_from_mode_num(enum Mode::Number num);
};
```

#### 3. Mode Implementation

Implement the mode logic in a separate .cpp file:

```cpp
// In mode_custom.cpp
void ModeCustom::update() {
    // Implement custom tracking behavior
    // Access tracker instance via global 'tracker' object
    // Use tracker.nav_status for navigation data
    // Call calc_angle_error() for servo positioning
}
```

### Hardware Integration Framework

#### Servo Type Configuration

The AntennaTracker supports three servo control types configurable via parameters:

| Servo Type | Parameter Value | Use Case | Configuration Notes |
|------------|----------------|----------|-------------------|
| **Position** | 0 | Standard hobby servos | Direct angle control with trim and range limits |
| **OnOff** | 1 | Binary control relays | Pulse-based directional control with minimum times |
| **Continuous Rotation** | 2 | CR servos/motors | Rate-based control for unlimited rotation |

**Parameter Configuration Examples:**

```cpp
// Position servo configuration (recommended)
SERVO_YAW_TYPE = 0      // Position control
SERVO_PITCH_TYPE = 0    // Position control
YAW_TRIM = 1500         // Center position (microseconds)
PITCH_TRIM = 1500       // Center position (microseconds)
YAW_RANGE = 180         // ±90 degree range
PITCH_MIN = -90         // Minimum elevation angle
PITCH_MAX = 90          // Maximum elevation angle

// OnOff servo configuration (for relay-based systems)
SERVO_YAW_TYPE = 1      // OnOff control
ONOFF_YAW_RATE = 1.0    // 1 Hz pulse rate
ONOFF_YAW_MINTIME = 1.0 // 1 second minimum pulse
```

#### Sensor Integration Points

The AntennaTracker integrates with ArduPilot's sensor ecosystem through standard interfaces:

```mermaid
graph LR
    subgraph "Core Sensor Systems"
        AHRS_SYS[AHRS System<br/>libraries/AP_AHRS]
        GPS_SYS[GPS System<br/>libraries/AP_GPS]
        COMPASS_SYS[Compass System<br/>libraries/AP_Compass]
        BARO_SYS[Barometer System<br/>libraries/AP_Baro]
    end
    
    subgraph "Tracker Integration"
        NAV_CTRL[Navigation Controller<br/>Target tracking logic]
        POS_EST[Position Estimation<br/>Tracker location]
        TRACK_UPDATE[Tracking Update<br/>Target vehicle position]
    end
    
    subgraph "Configuration Parameters"
        ALT_SRC[ALT_SOURCE parameter<br/>Altitude data selection]
        HOME_POS[Start position parameters<br/>Latitude/longitude reference]
    end
    
    %% Sensor data flow
    GPS_SYS --> POS_EST
    BARO_SYS --> POS_EST
    AHRS_SYS --> NAV_CTRL
    COMPASS_SYS --> NAV_CTRL
    
    %% Integration points
    POS_EST --> TRACK_UPDATE
    NAV_CTRL --> TRACK_UPDATE
    
    %% Configuration influence
    ALT_SRC --> POS_EST
    HOME_POS --> POS_EST
```

### Mission Integration and Waypoint Support

While the AntennaTracker primarily operates in tracking modes, it includes mission system integration for advanced applications:

#### Mission Command Integration

```cpp
// Mission callback implementations in Tracker class
bool start_command_callback(const AP_Mission::Mission_Command& cmd) {
    // Process mission start commands
    // Currently returns false (no mission commands implemented)
    return false;
}

bool verify_command_callback(const AP_Mission::Mission_Command& cmd) {
    // Verify mission command completion
    // Currently returns false (no mission commands implemented)
    return false;
}

void exit_mission_callback() {
    // Clean up after mission completion
    // Currently empty implementation
    return;
}
```

### Safety and Arming System Integration

The AntennaTracker includes comprehensive safety systems through the AP_Arming framework:

#### Arming Check Integration

```mermaid
flowchart TD
    ARM_REQ[Arming Request]
    
    ARM_REQ --> PRE_ARM[Pre-arm Checks<br/>AP_Arming_Tracker]
    
    PRE_ARM --> SERVO_CHECK[Servo Functionality<br/>Range and response test]
    PRE_ARM --> SENSOR_CHECK[Sensor Health<br/>GPS, compass, AHRS]
    PRE_ARM --> CONFIG_CHECK[Configuration Validation<br/>Parameter consistency]
    PRE_ARM --> SAFETY_CHECK[Safety Systems<br/>Battery, communication]
    
    SERVO_CHECK --> ARM_STATUS{All Checks Pass?}
    SENSOR_CHECK --> ARM_STATUS
    CONFIG_CHECK --> ARM_STATUS
    SAFETY_CHECK --> ARM_STATUS
    
    ARM_STATUS -->|Yes| ARM_SUCCESS[Servos Armed<br/>Tracking enabled]
    ARM_STATUS -->|No| ARM_FAILURE[Arming Denied<br/>Error reporting]
    
    ARM_SUCCESS --> TRACK_READY[Ready for Tracking<br/>Awaiting mode selection]
    ARM_FAILURE --> ERROR_MSG[Display Error Messages<br/>GCS notification]
```

## Conclusion

The AntennaTracker system represents a sophisticated implementation of autonomous tracking technology within the ArduPilot ecosystem. Its modular architecture, comprehensive parameter system, and flexible mode framework enable precise antenna positioning for diverse tracking applications.

**Key Architectural Strengths:**

1. **Polymorphic Mode System**: Clean separation of tracking behaviors through inheritance-based mode implementation
2. **Flexible Servo Control**: Support for multiple servo types (position, OnOff, continuous rotation) via configurable parameters
3. **Robust Navigation**: Integration with ArduPilot's proven navigation and sensor fusion systems
4. **Comprehensive Communication**: Full MAVLink integration enabling ground station control and telemetry
5. **Safety Integration**: Built-in arming checks and failsafe systems ensuring safe operation

This architecture documentation provides the foundation for understanding, modifying, and extending the AntennaTracker system for specialized tracking applications while maintaining compatibility with the broader ArduPilot ecosystem.

**Related Documentation:**
- ArduPilot Developer Guide: https://ardupilot.org/dev/
- AntennaTracker User Manual: https://ardupilot.org/antennatracker/
- MAVLink Protocol Documentation: https://mavlink.io/