# AC_AttitudeControl Architecture Documentation

## Overview

The AC_AttitudeControl library provides comprehensive attitude and position control for ArduPilot autonomous vehicles. This documentation illustrates the system architecture using Mermaid diagrams to show control flow, class hierarchies, state machines, and component interactions within the attitude control system.

The attitude control system implements a hierarchical control architecture that cascades from high-level position commands down to individual motor outputs, with multiple control loops operating at different frequencies to ensure stable and responsive vehicle control.

## System Architecture Overview

### Complete Control System Architecture

```mermaid
graph TB
    subgraph "Mission/Flight Mode Layer"
        A[Mission Planning] --> B[Flight Mode Controller]
        A1[Auto Mode] --> B
        A2[Guided Mode] --> B
        A3[Loiter Mode] --> B
    end
    
    subgraph "Position Control Layer"
        B --> C[AC_PosControl]
        C --> C1[3D Position Shaper]
        C --> C2[NE Position Controller] 
        C --> C3[U Position Controller]
        C1 --> C4[Velocity Commands]
        C2 --> C4
        C3 --> C4
    end
    
    subgraph "Attitude Control Layer"
        C4 --> D[AC_AttitudeControl]
        D --> D1[Attitude Target Generation]
        D --> D2[Angular Velocity Computation]
        D --> D3[Rate Controller Coordination]
    end
    
    subgraph "Rate Control Layer"
        D3 --> E[Rate Controller]
        E --> E1[Roll Rate PID]
        E --> E2[Pitch Rate PID]
        E --> E3[Yaw Rate PID]
    end
    
    subgraph "Motor Control Layer"
        E1 --> F[AP_Motors]
        E2 --> F
        E3 --> F
        F --> F1[Motor Mixing]
        F --> F2[ESC Commands]
        F1 --> F3[Individual Motors]
        F2 --> F3
    end
    
    subgraph "Sensor Integration"
        G[AP_AHRS] --> D
        G1[IMU Data] --> G
        G2[GPS Data] --> G
        G3[Compass Data] --> G
        G4[Barometer Data] --> G
        G --> C
    end
    
    subgraph "External Interfaces"
        H[RC Input] --> B
        I[GCS Commands] --> B
        J[Companion Computer] --> B
    end
    
    style A fill:#e1f5fe
    style C fill:#f3e5f5
    style D fill:#e8f5e8
    style E fill:#fff3e0
    style F fill:#fce4ec
```

## Class Hierarchy and Relationships

### Attitude Control Class Hierarchy

```mermaid
classDiagram
    class AC_AttitudeControl {
        <<abstract>>
        +AP_AHRS_View& _ahrs
        +AP_Motors& _motors
        +Vector3f _euler_angle_target_rad
        +Vector3f _ang_vel_body_rads
        +Quaternion _attitude_target
        +AC_P _p_angle_roll
        +AC_P _p_angle_pitch
        +AC_P _p_angle_yaw
        +attitude_controller_run_quat()
        +input_euler_angle_roll_pitch_yaw_rad()
        +input_rate_bf_roll_pitch_yaw_rads()
        +rate_controller_run()* 
        +update_attitude_target()
        +thrust_vector_rotation_angles()
    }
    
    class AC_AttitudeControl_Multi {
        +AP_MotorsMulticopter& _motors_multi
        +AC_PID _pid_rate_roll
        +AC_PID _pid_rate_pitch  
        +AC_PID _pid_rate_yaw
        +float _thr_mix_man
        +float _thr_mix_min
        +float _thr_mix_max
        +rate_controller_run()
        +set_throttle_out()
        +update_althold_lean_angle_max()
        +update_throttle_gain_boost()
        +update_throttle_rpy_mix()
    }
    
    class AC_PosControl {
        +AC_AttitudeControl& _attitude_control
        +Vector3p _pos_target_neu_m
        +Vector3f _vel_target_neu_ms
        +Vector3f _accel_target_neu_mss
        +AC_P_2D _p_pos_ne_m
        +AC_PID_2D _pid_vel_ne_ms
        +AC_P_1D _p_pos_u_m
        +AC_PID_Basic _pid_vel_u_ms
        +update_NE_controller()
        +update_U_controller()
        +input_pos_NEU_m()
        +set_max_speed_accel_NE_m()
    }
    
    class AP_AHRS_View {
        +get_quaternion()
        +get_gyro()
        +get_accel()
        +get_position()
        +get_velocity()
    }
    
    class AP_Motors {
        <<abstract>>
        +set_roll()
        +set_pitch()
        +set_yaw()
        +set_throttle()
        +output()
    }
    
    class AP_MotorsMulticopter {
        +output_armed_stabilizing()
        +output_motor_mask()
        +thrust_compensation()
        +get_throttle_hover()
    }
    
    AC_AttitudeControl <|-- AC_AttitudeControl_Multi
    AC_AttitudeControl --> AP_AHRS_View : uses
    AC_AttitudeControl --> AP_Motors : controls
    AC_AttitudeControl_Multi --> AP_MotorsMulticopter : controls
    AC_PosControl --> AC_AttitudeControl : uses
    AP_Motors <|-- AP_MotorsMulticopter
```

### PID Controller Structure

```mermaid
classDiagram
    class AC_P {
        +float _kp
        +float _error_max
        +float get_p()
        +void set_target()
        +float kP()
    }
    
    class AC_PID {
        +float _kp, _ki, _kd, _kff
        +float _integrator
        +float _derivative
        +float _filt_target_hz
        +float update_all()
        +void reset_I()
        +void set_target()
    }
    
    class AC_P_2D {
        +Vector2f get_p()
        +void set_target()
    }
    
    class AC_PID_2D {
        +Vector2f _integrator
        +Vector2f update_all()
        +void reset_I()
    }
    
    class AC_P_1D {
        +float get_p()
        +void set_target()
    }
    
    class AC_PID_Basic {
        +float _integrator
        +float update_all()
        +void reset_I()
    }
    
    AC_AttitudeControl --> AC_P : "3x angle controllers"
    AC_AttitudeControl_Multi --> AC_PID : "3x rate controllers"
    AC_PosControl --> AC_P_2D : "NE position"
    AC_PosControl --> AC_PID_2D : "NE velocity"
    AC_PosControl --> AC_P_1D : "U position"
    AC_PosControl --> AC_PID_Basic : "U velocity"
```

## Control Flow Architecture

### Hierarchical Control Loop Flow

```mermaid
flowchart TD
    subgraph "Control Hierarchy - 400Hz Main Loop"
        A[Position Error] --> B[Position P Controller]
        B --> C[Velocity Target + Velocity Error]
        C --> D[Velocity PID Controller]
        D --> E[Acceleration Target + Attitude Calculation]
        E --> F[Attitude Error]
        F --> G[Attitude P Controller]
        G --> H[Angular Rate Target + Rate Error]
        H --> I[Rate PID Controller]
        I --> J[Motor Commands]
        J --> K[Motor Mixing]
        K --> L[ESC Outputs]
    end
    
    subgraph "Feedforward Paths"
        M[Velocity Feedforward] --> D
        N[Acceleration Feedforward] --> E
        O[Angular Velocity Feedforward] --> I
    end
    
    subgraph "Input Shaping"
        P[Raw Commands] --> Q[Acceleration Limiting]
        Q --> R[Jerk Limiting]
        R --> S[Slew Rate Limiting]
        S --> T[Shaped Commands]
        T --> A
    end
    
    subgraph "Control Limits"
        U[Max Velocity Limits] --> C
        V[Max Acceleration Limits] --> E
        W[Max Angular Rate Limits] --> H
        X[Motor Output Limits] --> K
    end
    
    style A fill:#e1f5fe
    style E fill:#f3e5f5
    style I fill:#e8f5e8
    style K fill:#fff3e0
```

### Control Loop Execution Flow

```mermaid
sequenceDiagram
    participant MC as Main Controller
    participant PC as AC_PosControl
    participant AC as AC_AttitudeControl
    participant RC as Rate Controller
    participant M as AP_Motors
    
    Note over MC,M: 400Hz Main Control Loop
    
    MC->>PC: update_estimates()
    MC->>PC: input_pos_NEU_m()
    PC->>PC: update_NE_controller()
    PC->>PC: update_U_controller()
    
    PC->>AC: input_thrust_vector_heading_rad()
    AC->>AC: attitude_controller_run_quat()
    AC->>AC: update_attitude_target()
    
    AC->>RC: rate_controller_run()
    RC->>RC: update_all() for roll/pitch/yaw PIDs
    RC->>M: set_roll/pitch/yaw()
    
    M->>M: output_armed_stabilizing()
    M->>M: Motor mixing and output
    
    Note over MC,M: Sensor Updates (up to 8kHz)
    MC->>AC: Latest gyro/attitude data
    AC->>RC: Updated rate feedback
```

## State Machine Architecture

### Attitude Control Mode State Machine

```mermaid
stateDiagram-v2
    [*] --> Disarmed
    
    Disarmed --> PreArm : arm_request
    PreArm --> Armed : safety_checks_pass
    PreArm --> Disarmed : safety_checks_fail
    
    Armed --> Stabilize : mode_stabilize
    Armed --> AltHold : mode_althold
    Armed --> Loiter : mode_loiter
    Armed --> Auto : mode_auto
    Armed --> RTL : mode_rtl
    Armed --> Land : mode_land
    
    Stabilize --> AltHold : pilot_input
    Stabilize --> Loiter : pilot_input
    Stabilize --> RTL : failsafe_trigger
    Stabilize --> Land : low_battery
    
    AltHold --> Stabilize : pilot_input
    AltHold --> Loiter : pilot_input
    AltHold --> RTL : failsafe_trigger
    AltHold --> Land : low_battery
    
    Loiter --> Stabilize : pilot_input
    Loiter --> AltHold : pilot_input
    Loiter --> Auto : mission_start
    Loiter --> RTL : failsafe_trigger
    Loiter --> Land : low_battery
    
    Auto --> Loiter : mission_pause
    Auto --> RTL : mission_complete
    Auto --> Land : mission_land
    Auto --> RTL : failsafe_trigger
    
    RTL --> Land : home_reached
    RTL --> Loiter : pilot_override
    
    Land --> Disarmed : landing_complete
    
    note right of PreArm
        Comprehensive safety checks:
        - IMU calibration
        - GPS lock
        - Battery voltage
        - Motor/ESC health
        - Parameter validation
    end note
    
    note right of RTL
        Return to Launch sequence:
        - Climb to safe altitude
        - Navigate to home
        - Descend and land
    end note
```

### Control Authority State Machine

```mermaid
stateDiagram-v2
    [*] --> Manual_Control
    
    Manual_Control --> Attitude_Stabilized : enable_stabilization
    Manual_Control --> Rate_Control : acro_mode
    
    Attitude_Stabilized --> Position_Hold : enable_position_control
    Attitude_Stabilized --> Manual_Control : disable_stabilization
    
    Position_Hold --> Autonomous_Navigation : enable_autonomous
    Position_Hold --> Attitude_Stabilized : disable_position_control
    
    Autonomous_Navigation --> Position_Hold : pilot_override
    Autonomous_Navigation --> Emergency_Control : failsafe_active
    
    Rate_Control --> Attitude_Stabilized : exit_acro
    Rate_Control --> Emergency_Control : failsafe_active
    
    Emergency_Control --> Manual_Control : failsafe_cleared
    Emergency_Control --> [*] : emergency_land_complete
    
    note right of Manual_Control
        Direct pilot control of:
        - Throttle
        - Roll/Pitch stick angles
        - Yaw rate
    end note
    
    note right of Attitude_Stabilized
        Pilot controls desired:
        - Attitude angles
        - Yaw rate
        - Climb rate
    end note
    
    note right of Position_Hold
        Pilot controls desired:
        - Velocity vectors
        - Climb rate
        - Yaw rate
    end note
    
    note right of Autonomous_Navigation
        System controls:
        - 3D position targets
        - Velocity profiles
        - Heading commands
    end note
```

### Failsafe State Machine

```mermaid
stateDiagram-v2
    [*] --> Normal_Operation
    
    Normal_Operation --> RC_Failsafe : rc_signal_lost
    Normal_Operation --> GCS_Failsafe : gcs_heartbeat_lost
    Normal_Operation --> Battery_Failsafe : battery_critical
    Normal_Operation --> GPS_Failsafe : gps_signal_lost
    Normal_Operation --> EKF_Failsafe : ekf_variance_high
    
    RC_Failsafe --> RTL_Mode : auto_mode_active
    RC_Failsafe --> Land_Mode : manual_mode_active
    RC_Failsafe --> Normal_Operation : signal_recovered
    
    GCS_Failsafe --> Continue_Mission : mission_active
    GCS_Failsafe --> RTL_Mode : loiter_mode
    GCS_Failsafe --> Normal_Operation : heartbeat_recovered
    
    Battery_Failsafe --> RTL_Mode : battery_low
    Battery_Failsafe --> Emergency_Land : battery_critical
    Battery_Failsafe --> Normal_Operation : battery_recovered
    
    GPS_Failsafe --> Position_Hold : optical_flow_available
    GPS_Failsafe --> Altitude_Hold : no_horizontal_position
    GPS_Failsafe --> Emergency_Land : no_position_source
    GPS_Failsafe --> Normal_Operation : gps_recovered
    
    EKF_Failsafe --> Emergency_Land : high_innovation
    EKF_Failsafe --> Normal_Operation : ekf_recovered
    
    RTL_Mode --> Emergency_Land : rtl_failed
    RTL_Mode --> Normal_Operation : failsafe_cleared
    
    Continue_Mission --> RTL_Mode : mission_timeout
    Position_Hold --> Emergency_Land : timeout
    Altitude_Hold --> Emergency_Land : timeout
    
    Land_Mode --> [*] : landing_complete
    Emergency_Land --> [*] : landing_complete
    
    note right of RC_Failsafe
        RC signal timeout
        default: 3 seconds
        Actions: RTL or Land
    end note
    
    note right of Battery_Failsafe
        Two-stage failsafe:
        Low: RTL action
        Critical: Emergency land
    end note
    
    note right of EKF_Failsafe
        Navigation filter health
        High innovation variance
        Position accuracy degraded
    end note
```

## Component Interaction Architecture

### Sensor Integration and Control Flow

```mermaid
graph TB
    subgraph "Sensor Layer"
        S1[IMU - 8kHz] --> S1a[Gyroscopes]
        S1 --> S1b[Accelerometers]
        S2[GPS - 10Hz] --> S2a[Position]
        S2 --> S2b[Velocity]
        S3[Barometer - 50Hz] --> S3a[Altitude]
        S4[Compass - 75Hz] --> S4a[Heading]
        S5[Optical Flow - 20Hz] --> S5a[Velocity]
        S6[Rangefinder - 20Hz] --> S6a[Distance]
    end
    
    subgraph "State Estimation Layer"
        SE[AP_AHRS/EKF] --> SE1[Attitude Estimate]
        SE --> SE2[Position Estimate]
        SE --> SE3[Velocity Estimate]
        SE --> SE4[Angular Rate]
        
        S1a --> SE
        S1b --> SE
        S2a --> SE
        S2b --> SE
        S3a --> SE
        S4a --> SE
        S5a --> SE
        S6a --> SE
    end
    
    subgraph "Control Layer"
        SE1 --> C1[Attitude Controller]
        SE2 --> C2[Position Controller]
        SE3 --> C2
        SE4 --> C3[Rate Controller]
        
        C2 --> C2a[NE Position PID]
        C2 --> C2b[U Position PID]
        C2a --> C1
        C2b --> C1
        
        C1 --> C1a[Roll Angle P]
        C1 --> C1b[Pitch Angle P]
        C1 --> C1c[Yaw Angle P]
        
        C1a --> C3
        C1b --> C3
        C1c --> C3
        
        C3 --> C3a[Roll Rate PID]
        C3 --> C3b[Pitch Rate PID]
        C3 --> C3c[Yaw Rate PID]
    end
    
    subgraph "Actuator Layer"
        C3a --> A1[Motor Mixing]
        C3b --> A1
        C3c --> A1
        A1 --> A2[ESC Commands]
        A2 --> A3[Individual Motors]
    end
    
    subgraph "External Command Sources"
        E1[RC Input] --> C1
        E2[GCS Commands] --> C2
        E3[Mission Planner] --> C2
        E4[Companion Computer] --> C2
    end
    
    style SE fill:#e1f5fe
    style C1 fill:#f3e5f5
    style C2 fill:#e8f5e8
    style C3 fill:#fff3e0
    style A1 fill:#fce4ec
```

### Data Flow Between Components

```mermaid
flowchart LR
    subgraph "Input Processing"
        A[Pilot RC Input] --> B[Input Shaping]
        A1[GCS Commands] --> B
        A2[Mission Commands] --> B
        B --> C[Command Limits]
        C --> D[Shaped Commands]
    end
    
    subgraph "Position Control Loop"
        D --> E[Position Error]
        E --> F[Position P Controller]
        F --> G[Velocity Target]
        
        H[Velocity Estimate] --> I[Velocity Error]
        G --> I
        I --> J[Velocity PID]
        J --> K[Acceleration Target]
    end
    
    subgraph "Attitude Control Loop"
        K --> L[Thrust Vector Calculation]
        L --> M[Attitude Target]
        
        N[Attitude Estimate] --> O[Attitude Error]
        M --> O
        O --> P[Attitude P Controller]
        P --> Q[Angular Rate Target]
    end
    
    subgraph "Rate Control Loop"
        R[Gyro Measurement] --> S[Rate Error]
        Q --> S
        S --> T[Rate PID Controller]
        T --> U[Motor Commands]
    end
    
    subgraph "Motor Output"
        U --> V[Motor Mixing]
        V --> W[Individual Motor Outputs]
        W --> X[ESC Commands]
    end
    
    subgraph "Feedback Loops"
        Y[Position Feedback] --> H
        Z[Attitude Feedback] --> N
        AA[Rate Feedback] --> R
    end
    
    style E fill:#e1f5fe
    style I fill:#f3e5f5
    style O fill:#e8f5e8
    style S fill:#fff3e0
    style V fill:#fce4ec
```

## Advanced Control Features

### Throttle and Attitude Mixing

```mermaid
graph TB
    subgraph "Throttle Control Authority"
        A[Pilot Throttle Input] --> B[Throttle Mix Calculator]
        A1[Hover Throttle Estimate] --> B
        A2[Battery Compensation] --> B
        A3[Angle Boost Factor] --> B
        
        B --> C[Mix Ratio Decision]
        C --> C1[Min Mix - Landing]
        C --> C2[Manual Mix - Normal]
        C --> C3[Max Mix - Aggressive]
    end
    
    subgraph "Attitude Authority vs Throttle"
        C1 --> D1[Prioritize Throttle<br/>Minimal Attitude Correction]
        C2 --> D2[Balanced Control<br/>Moderate Attitude Authority]
        C3 --> D3[Prioritize Attitude<br/>Maximum Stability]
    end
    
    subgraph "Dynamic Mixing"
        E[Thrust Demand] --> F{Throttle Available?}
        F -->|Yes| G[Normal Attitude Control]
        F -->|No| H[Reduced Attitude Authority]
        
        G --> I[Full PID Output]
        H --> J[Scaled PID Output]
        
        I --> K[Motor Commands]
        J --> K
    end
    
    subgraph "Angle Boost Calculation"
        L[Current Tilt Angle] --> M[Thrust Vector Math]
        M --> N[Required Boost = 1/cos(tilt)]
        N --> O[Boost Limiting]
        O --> P[Applied Angle Boost]
        P --> B
    end
    
    style C1 fill:#ffebee
    style C2 fill:#fff3e0
    style C3 fill:#e8f5e8
```

### Input Shaping and Filtering

```mermaid
flowchart TD
    subgraph "Raw Input Processing"
        A[Raw Pilot Input] --> B[Dead Zone Removal]
        B --> C[Expo Curve Application]
        C --> D[Rate Scaling]
        D --> E[Unit Conversion]
    end
    
    subgraph "Kinematic Shaping"
        E --> F[Acceleration Limiting]
        F --> G[Jerk Limiting]
        G --> H[Velocity Limiting]
        H --> I[Shaped Commands]
    end
    
    subgraph "Time Constant Filtering"
        I --> J[Input Time Constant]
        J --> K[First Order Filter]
        K --> L[Smoothed Commands]
    end
    
    subgraph "Feed Forward Generation"
        L --> M[Velocity Feedforward]
        L --> N[Acceleration Feedforward]
        M --> O[Combined FF + Feedback]
        N --> O
    end
    
    subgraph "Adaptive Filtering"
        P[System Load Monitor] --> Q{High CPU Load?}
        Q -->|Yes| R[Reduce Filter Order]
        Q -->|No| S[Maintain Filter Quality]
        
        R --> K
        S --> K
    end
    
    subgraph "Emergency Bypass"
        T[Emergency Condition] --> U{Bypass Shaping?}
        U -->|Yes| V[Direct Command Path]
        U -->|No| L
        
        V --> W[Emergency Motor Commands]
    end
    
    style F fill:#e1f5fe
    style G fill:#f3e5f5
    style K fill:#e8f5e8
    style O fill:#fff3e0
```

## System Integration Points

### External Interface Architecture

```mermaid
graph TB
    subgraph "Ground Control Station Interface"
        G1[Mission Planner] --> G2[MAVLink Protocol]
        G3[QGroundControl] --> G2
        G4[Custom GCS] --> G2
        G2 --> G5[Parameter Management]
        G2 --> G6[Mission Upload]
        G2 --> G7[Real-time Commands]
    end
    
    subgraph "RC Transmitter Interface"
        R1[RC Transmitter] --> R2[PPM/SBUS/CRSF]
        R2 --> R3[Channel Mapping]
        R3 --> R4[Flight Mode Switch]
        R3 --> R5[Manual Control Inputs]
        R3 --> R6[Auxiliary Functions]
    end
    
    subgraph "Companion Computer Interface"
        C1[ROS2 Node] --> C2[DDS/MAVLink Bridge]
        C3[Custom Application] --> C2
        C2 --> C4[High-level Commands]
        C2 --> C5[Sensor Data Sharing]
        C2 --> C6[Offboard Control]
    end
    
    subgraph "ArduPilot Core Integration"
        AC1[AC_AttitudeControl] --> AC2[Command Processing]
        AC1 --> AC3[State Management]
        AC1 --> AC4[Safety Monitoring]
        
        G5 --> AC2
        G6 --> AC2
        G7 --> AC2
        R4 --> AC3
        R5 --> AC2
        R6 --> AC4
        C4 --> AC2
        C5 --> AC3
        C6 --> AC2
    end
    
    subgraph "Safety Integration"
        S1[Pre-arm Checks] --> S2[System Health]
        S2 --> S3[Failsafe Monitoring]
        S3 --> S4[Emergency Actions]
        
        AC4 --> S1
        AC3 --> S2
        AC2 --> S3
        S4 --> AC1
    end
    
    style AC1 fill:#e8f5e8
    style AC2 fill:#f3e5f5
    style AC3 fill:#e1f5fe
    style AC4 fill:#fff3e0
```

### Hardware Abstraction Integration

```mermaid
graph TB
    subgraph "Hardware Abstraction Layer"
        H1[AP_HAL] --> H2[Platform Backends]
        H2 --> H3[ChibiOS Backend]
        H2 --> H4[Linux Backend]
        H2 --> H5[SITL Backend]
    end
    
    subgraph "Sensor Hardware Interface"
        H3 --> S1[SPI IMU Drivers]
        H3 --> S2[I2C Peripheral Drivers]
        H3 --> S3[UART GPS Drivers]
        H4 --> S4[Network Interfaces]
        H5 --> S5[Simulated Sensors]
    end
    
    subgraph "Motor Hardware Interface"
        H3 --> M1[PWM Outputs]
        H3 --> M2[DShot Protocol]
        H3 --> M3[CAN Bus ESCs]
        H4 --> M4[Linux PWM]
        H5 --> M5[Simulated Motors]
    end
    
    subgraph "Attitude Control Integration"
        AC[AC_AttitudeControl] --> AC1[Sensor Data Request]
        AC --> AC2[Motor Command Output]
        AC --> AC3[Timing Requirements]
        
        AC1 --> AH[AP_AHRS]
        AH --> S1
        AH --> S2
        AH --> S3
        
        AC2 --> AM[AP_Motors]
        AM --> M1
        AM --> M2
        AM --> M3
        
        AC3 --> AS[AP_Scheduler]
        AS --> H1
    end
    
    subgraph "Real-time Constraints"
        RT1[400Hz Main Loop] --> RT2[Attitude Update]
        RT1 --> RT3[Rate Controller]
        RT1 --> RT4[Motor Output]
        
        RT2 --> AC
        RT3 --> AC
        RT4 --> AM
    end
    
    style AC fill:#e8f5e8
    style AH fill:#f3e5f5
    style AM fill:#e1f5fe
    style AS fill:#fff3e0
```

## Performance and Timing Architecture

### Control Loop Timing Hierarchy

```mermaid
gantt
    title Control Loop Execution Timeline
    dateFormat X
    axisFormat %L ms
    
    section Main Loop 400Hz (2.5ms)
    IMU Data Read          :0, 200
    State Estimation       :200, 500
    Position Control       :500, 800
    Attitude Control       :800, 1200
    Rate Control          :1200, 1800
    Motor Output          :1800, 2200
    Telemetry/Logging     :2200, 2500
    
    section Fast Loop 8kHz (125μs)
    Gyro Reading          :0, 25
    Rate Controller       :25, 75
    Motor Update          :75, 125
    
    section Medium Loop 50Hz (20ms)
    GPS Processing        :0, 2000
    Navigation Update     :2000, 5000
    Mission Processing    :5000, 8000
    Parameter Updates     :8000, 12000
    GCS Communication     :12000, 18000
    Health Monitoring     :18000, 20000
    
    section Slow Loop 10Hz (100ms)
    Log File Management   :0, 10000
    System Diagnostics    :10000, 30000
    Battery Monitoring    :30000, 50000
    Failsafe Checks      :50000, 80000
    Performance Stats    :80000, 100000
```

### Control System Frequencies

```mermaid
graph TB
    subgraph "Control Frequency Hierarchy"
        F1[8000 Hz - Gyro Sampling] --> F2[400-8000 Hz - Rate Control]
        F2 --> F3[400 Hz - Attitude Control]
        F3 --> F4[50-400 Hz - Position Control]
        F4 --> F5[10-50 Hz - Navigation]
        F5 --> F6[1-10 Hz - Mission Planning]
    end
    
    subgraph "Timing Constraints"
        T1[Rate Control: <125μs] --> T2[Low Jitter Required]
        T3[Attitude Control: <2.5ms] --> T4[Deterministic Timing]
        T5[Position Control: <10ms] --> T6[Consistent Updates]
        T7[Navigation: <50ms] --> T8[GPS Update Rate]
    end
    
    subgraph "Performance Monitoring"
        P1[Loop Time Measurement] --> P2[Overrun Detection]
        P2 --> P3[Load Balancing]
        P3 --> P4[Adaptive Scheduling]
        P4 --> P5[Performance Logging]
    end
    
    subgraph "Real-time Guarantees"
        R1[Interrupt Priority] --> R2[Critical Tasks First]
        R2 --> R3[Preemptive Scheduling]
        R3 --> R4[Resource Protection]
        R4 --> R5[Deadline Monitoring]
    end
    
    style F2 fill:#ffebee
    style F3 fill:#fff3e0
    style F4 fill:#e8f5e8
    style T1 fill:#e1f5fe
```

## Summary

The AC_AttitudeControl architecture implements a comprehensive hierarchical control system that provides stable and responsive control for autonomous vehicles. Key architectural features include:

### Core Design Principles
- **Hierarchical Control**: Position → Attitude → Rate → Motor control cascade
- **Multiple Input Methods**: Flexible command interfaces for different flight modes  
- **Robust State Management**: Comprehensive state tracking and error handling
- **Real-time Performance**: Deterministic timing with configurable loop rates
- **Safety Integration**: Multi-layer failsafe systems and emergency procedures

### Key Components
- **AC_AttitudeControl**: Base class providing common attitude control functionality
- **AC_AttitudeControl_Multi**: Multicopter-specific implementation with throttle mixing
- **AC_PosControl**: Position control layer providing 3D navigation capabilities
- **PID Controllers**: Hierarchical PID structure for precise control authority
- **Input Shaping**: Advanced filtering and limiting for smooth command response

### Integration Features
- **Sensor Fusion**: Deep integration with AP_AHRS for state estimation
- **Motor Control**: Direct interface with AP_Motors for actuator commands  
- **External Interfaces**: Support for RC, GCS, and companion computer control
- **Hardware Abstraction**: Platform-independent operation through AP_HAL
- **Performance Monitoring**: Comprehensive timing and performance measurement

This architecture enables ArduPilot to provide precise, stable, and safe autonomous vehicle control across a wide range of applications and platforms, from hobbyist drones to commercial UAV systems.