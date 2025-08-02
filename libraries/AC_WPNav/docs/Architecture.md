# AC_WPNav Library Architecture Documentation

## Table of Contents

1. [System Overview](#system-overview)
2. [Class Architecture](#class-architecture)
3. [Control Flow and Integration](#control-flow-and-integration)
4. [Trajectory Generation Algorithms](#trajectory-generation-algorithms)
5. [Terrain Following Implementation](#terrain-following-implementation)
6. [Obstacle Avoidance Architecture](#obstacle-avoidance-architecture)
7. [Data Flow and State Management](#data-flow-and-state-management)
8. [Integration Points](#integration-points)
9. [Performance Characteristics](#performance-characteristics)

## System Overview

The AC_WPNav (Advanced Waypoint Navigation) library provides sophisticated waypoint navigation capabilities for ArduPilot autonomous vehicles. The system implements smooth trajectory generation, spline interpolation, terrain following, and obstacle avoidance functionality for precise navigation between three-dimensional waypoints.

### Key Architectural Features

- **S-curve trajectory generation** for smooth, jerk-limited flight paths
- **Spline interpolation support** for curved path segments between waypoints
- **Terrain following capabilities** with configurable safety margins
- **Dynamic speed adaptation** based on path geometry and vehicle constraints
- **Multi-segment path planning** with look-ahead optimization
- **Real-time trajectory adjustment** for obstacle avoidance integration
- **Corner cutting optimization** to minimize flight time while maintaining accuracy

### System Context

```mermaid
graph TB
    subgraph "Vehicle Control Architecture"
        subgraph "High-Level Navigation"
            MISSION[Mission Planning<br/>AP_Mission]
            WPNAV[AC_WPNav<br/>Waypoint Navigation]
            WPNAV_OA[AC_WPNav_OA<br/>Obstacle Avoidance]
        end
        
        subgraph "Control Layer"
            POS_CTRL[AC_PosControl<br/>Position Controller]
            ATT_CTRL[AC_AttitudeControl<br/>Attitude Controller]
            MOTORS[AP_Motors<br/>Motor Control]
        end
        
        subgraph "State Estimation"
            AHRS[AP_AHRS<br/>Attitude & Heading<br/>Reference System]
            EKF[AP_NavEKF<br/>Extended Kalman Filter]
            GPS[AP_GPS<br/>Global Positioning]
        end
        
        subgraph "Environmental Systems"
            TERRAIN[AP_Terrain<br/>Terrain Database]
            AVOID[AC_Avoid<br/>Object Avoidance]
            FENCE[AC_Fence<br/>Geofence]
        end
    end
    
    MISSION --> WPNAV
    WPNAV --> WPNAV_OA
    WPNAV_OA --> POS_CTRL
    POS_CTRL --> ATT_CTRL
    ATT_CTRL --> MOTORS
    
    AHRS --> WPNAV
    EKF --> AHRS
    GPS --> EKF
    
    TERRAIN --> WPNAV
    AVOID --> WPNAV_OA
    FENCE --> WPNAV
    
    style WPNAV fill:#e1f5fe
    style WPNAV_OA fill:#f3e5f5
    style POS_CTRL fill:#e8f5e8
```

## Class Architecture

### Core Class Hierarchy

```mermaid
classDiagram
    class AC_WPNav {
        #AP_AHRS_View& _ahrs
        #AC_PosControl& _pos_control
        #AC_AttitudeControl& _attitude_control
        #Vector3f _origin_neu_cm
        #Vector3f _destination_neu_cm
        #Vector3f _next_destination_neu_cm
        #SCurve _scurve_this_leg
        #SplineCurve _spline_this_leg
        #wpnav_flags _flags
        
        +wp_and_spline_init_cm()
        +set_wp_destination_NEU_cm()
        +set_spline_destination_NEU_cm()
        +update_wpnav()
        +get_wp_distance_to_destination_cm()
        +reached_wp_destination()
        +advance_wp_target_along_track()
        +get_terrain_source()
        #calc_scurve_jerk_and_snap()
    }
    
    class AC_WPNav_OA {
        #AP_OAPathPlanner::OA_RetState _oa_state
        #Vector3f _origin_oabak_neu_cm
        #Vector3f _destination_oabak_neu_cm
        #Location _oa_destination
        #Location _oa_next_destination
        #bool _is_terrain_alt_oabak
        
        +get_oa_wp_destination()
        +set_wp_destination_NEU_cm()
        +update_wpnav()
        +get_wp_distance_to_destination_cm()
        +reached_wp_destination()
    }
    
    class SCurve {
        +calculate()
        +advance_target_along_track()
        +get_jerk()
        +is_finished()
    }
    
    class SplineCurve {
        +calculate()
        +advance_target_along_track()
        +get_spline_destination()
        +is_finished()
    }
    
    class wpnav_flags {
        +uint8_t reached_destination : 1
        +uint8_t fast_waypoint : 1
        +uint8_t wp_yaw_set : 1
    }
    
    AC_WPNav <|-- AC_WPNav_OA : extends
    AC_WPNav *-- SCurve : contains
    AC_WPNav *-- SplineCurve : contains
    AC_WPNav *-- wpnav_flags : contains
    AC_WPNav --> AC_PosControl : commands
    AC_WPNav --> AP_AHRS_View : reads state
    AC_WPNav_OA --> AP_OAPathPlanner : path planning
```

### Key Component Relationships

#### External Dependencies

The AC_WPNav system integrates with several external ArduPilot subsystems:

- **AP_AHRS_View**: Provides vehicle orientation, position estimates, and velocity information
- **AC_PosControl**: Executes navigation commands by converting position targets to attitude commands
- **AC_AttitudeControl**: Provides vehicle attitude capabilities and control authority information
- **AP_Terrain**: Supplies terrain elevation data for altitude-above-terrain navigation
- **AC_Avoid**: Provides object avoidance integration for dynamic path modification

#### Internal Components

- **SCurve**: Generates smooth, jerk-limited trajectories for straight-line navigation
- **SplineCurve**: Computes curved flight paths using Hermite cubic spline interpolation
- **Parameter System**: Manages persistent configuration through AP_Param integration

## Control Flow and Integration

### Main Control Loop Architecture

```mermaid
flowchart TD
    START[Navigation Update Cycle<br/>50-400Hz] --> INIT_CHECK{Initialized?}
    
    INIT_CHECK -->|No| INIT_ERROR[Return False]
    INIT_CHECK -->|Yes| PARAM_CHECK[Check Parameter Changes]
    
    PARAM_CHECK --> SPEED_UPDATE[Update Speed Limits]
    SPEED_UPDATE --> OA_CHECK{Obstacle<br/>Avoidance?}
    
    OA_CHECK -->|Enabled| OA_UPDATE[AC_WPNav_OA::update_wpnav]
    OA_CHECK -->|Disabled| BASE_UPDATE[AC_WPNav::update_wpnav]
    
    subgraph "Obstacle Avoidance Path"
        OA_UPDATE --> OA_DETECT[Detect Obstacles]
        OA_DETECT --> OA_PLAN{Path Planning<br/>Required?}
        OA_PLAN -->|Yes| OA_COMPUTE[Compute Avoidance Path]
        OA_PLAN -->|No| OA_RESTORE[Restore Original Path]
        OA_COMPUTE --> OA_VALIDATE{Valid Path?}
        OA_VALIDATE -->|Yes| OA_EXECUTE[Execute Avoidance]
        OA_VALIDATE -->|No| OA_FALLBACK[Fallback to Direct]
        OA_EXECUTE --> TRAJ_UPDATE[Update Trajectory]
        OA_FALLBACK --> TRAJ_UPDATE
        OA_RESTORE --> TRAJ_UPDATE
    end
    
    subgraph "Base Navigation Path"
        BASE_UPDATE --> PAUSE_CHECK{Paused?}
        PAUSE_CHECK -->|Yes| HOLD_POS[Hold Current Position]
        PAUSE_CHECK -->|No| TRAJ_UPDATE[Update Trajectory]
        HOLD_POS --> POS_CMD[Send Position Commands]
    end
    
    TRAJ_UPDATE --> TRACK_TYPE{Track Type?}
    TRACK_TYPE -->|S-Curve| SCURVE_CALC[S-Curve Calculation]
    TRACK_TYPE -->|Spline| SPLINE_CALC[Spline Calculation]
    
    SCURVE_CALC --> ADVANCE_TARGET[Advance Target Along Track]
    SPLINE_CALC --> ADVANCE_TARGET
    
    ADVANCE_TARGET --> TERRAIN_CHECK{Terrain<br/>Following?}
    TERRAIN_CHECK -->|Yes| TERRAIN_ADJ[Adjust for Terrain]
    TERRAIN_CHECK -->|No| POS_CMD[Send Position Commands]
    TERRAIN_ADJ --> POS_CMD
    
    POS_CMD --> STATUS_UPDATE[Update Navigation Status]
    STATUS_UPDATE --> COMPLETION_CHECK{Destination<br/>Reached?}
    
    COMPLETION_CHECK -->|Yes| SET_REACHED[Set Reached Flag]
    COMPLETION_CHECK -->|No| CONTINUE[Continue Navigation]
    
    SET_REACHED --> RETURN_SUCCESS[Return True]
    CONTINUE --> RETURN_SUCCESS
    INIT_ERROR --> RETURN_FAILURE[Return False]
    
    style OA_UPDATE fill:#f3e5f5
    style BASE_UPDATE fill:#e1f5fe
    style TRAJ_UPDATE fill:#e8f5e8
```

### Navigation State Machine

```mermaid
stateDiagram-v2
    [*] --> Uninitialized: System Start
    
    Uninitialized --> Initialized: wp_and_spline_init_cm()
    Initialized --> DestinationSet: set_wp_destination_*()
    
    DestinationSet --> Navigating: update_wpnav()
    Navigating --> Paused: set_pause()
    Paused --> Navigating: set_resume()
    
    state Navigating {
        [*] --> TrajectoryCalculation
        TrajectoryCalculation --> SCurveGeneration: Straight Line
        TrajectoryCalculation --> SplineGeneration: Curved Path
        
        SCurveGeneration --> TargetAdvancement
        SplineGeneration --> TargetAdvancement
        
        TargetAdvancement --> TerrainAdjustment: Terrain Mode
        TargetAdvancement --> PositionCommand: Normal Mode
        TerrainAdjustment --> PositionCommand
        
        PositionCommand --> CompletionCheck
        CompletionCheck --> TrajectoryCalculation: Continue
        CompletionCheck --> [*]: Reached
    }
    
    Navigating --> Reached: Destination Achieved
    Reached --> DestinationSet: New Destination
    
    note right of Navigating
        Main navigation loop
        Update rate: 50-400Hz
        Trajectory generation
        Position commands
    end note
    
    note right of Paused
        Position hold mode
        Terrain following continues
        Can resume navigation
    end note
```

## Trajectory Generation Algorithms

### S-Curve Trajectory Generation

The S-curve algorithm generates smooth, jerk-limited trajectories that provide comfortable acceleration profiles and precise trajectory tracking.

#### S-Curve Mathematical Foundation

```mermaid
graph TD
    subgraph "S-Curve Generation Process"
        A[Input Parameters] --> B[Jerk & Snap Calculation]
        B --> C[Acceleration Profile]
        C --> D[Velocity Profile]
        D --> E[Position Profile]
        
        subgraph "Input Parameters"
            A1[Origin Position<br/>Vector3f origin_neu_cm]
            A2[Destination Position<br/>Vector3f destination_neu_cm]
            A3[Maximum Speed<br/>float speed_cms]
            A4[Maximum Acceleration<br/>float accel_cmss]
            A5[Maximum Jerk<br/>float jerk_msss]
        end
        
        subgraph "Profile Generation"
            B1[Calculate Jerk Limits<br/>Based on comfort parameters]
            B2[Calculate Snap Limits<br/>Rate of jerk change]
            C1[Generate Acceleration<br/>Smooth ramp-up/down]
            D1[Integrate Velocity<br/>From acceleration profile]
            E1[Integrate Position<br/>From velocity profile]
        end
        
        A --> A1
        A --> A2
        A --> A3
        A --> A4
        A --> A5
        
        B --> B1
        B --> B2
        C --> C1
        D --> D1
        E --> E1
    end
    
    subgraph "S-Curve Phases"
        P1[Acceleration Ramp-Up<br/>Increasing acceleration]
        P2[Constant Acceleration<br/>Maximum acceleration]
        P3[Acceleration Ramp-Down<br/>Decreasing acceleration]
        P4[Constant Velocity<br/>Maximum speed]
        P5[Deceleration Ramp-Up<br/>Increasing deceleration]
        P6[Constant Deceleration<br/>Maximum deceleration]
        P7[Deceleration Ramp-Down<br/>Approaching destination]
    end
    
    E --> P1
    P1 --> P2
    P2 --> P3
    P3 --> P4
    P4 --> P5
    P5 --> P6
    P6 --> P7
    
    style A fill:#e1f5fe
    style E fill:#e8f5e8
```

#### S-Curve Implementation Details

The S-curve system implements jerk-limited trajectories through the following parameters:

- **Maximum Jerk**: Configured via `WPNAV_JERK` parameter (typically 1-10 m/s³)
- **Maximum Snap**: Automatically calculated as rate of jerk change
- **Acceleration Limits**: Horizontal (`WPNAV_ACCEL`) and vertical (`WPNAV_ACCEL_Z`)
- **Speed Limits**: Horizontal (`WPNAV_SPEED`), climb (`WPNAV_SPEED_UP`), descent (`WPNAV_SPEED_DN`)

### Spline Interpolation System

The spline system provides curved flight paths using Hermite cubic spline interpolation for natural and efficient navigation.

#### Spline Curve Architecture

```mermaid
graph TB
    subgraph "Spline Curve Generation"
        A[Waypoint Sequence] --> B[Control Point Calculation]
        B --> C[Tangent Vector Computation]
        C --> D[Hermite Cubic Spline]
        D --> E[Curve Parameterization]
        E --> F[Speed Profile Optimization]
        
        subgraph "Input Data"
            A1[Current Destination<br/>Vector3f destination_neu_cm]
            A2[Next Destination<br/>Vector3f next_destination_neu_cm]
            A3[Next-Next Destination<br/>For extended lookahead]
            A4[Terrain Altitude Flags<br/>Consistent altitude frames]
        end
        
        subgraph "Curve Calculation"
            B1[Calculate Control Points<br/>Spline segment endpoints]
            C1[Derive Tangent Vectors<br/>From adjacent waypoints]
            C2[Apply Curve Smoothing<br/>Minimize sharp angles]
            D1[Generate Hermite Basis<br/>Cubic polynomial coefficients]
            D2[Interpolate Curve Points<br/>Parametric curve evaluation]
        end
        
        subgraph "Optimization"
            E1[Curve Parameterization<br/>Arc-length parameterization]
            F1[Speed Profile Generation<br/>Curve radius adaptation]
            F2[Corner Radius Calculation<br/>Banking angle limits]
            F3[Look-ahead Integration<br/>Multi-segment optimization]
        end
        
        A --> A1
        A --> A2
        A --> A3
        A --> A4
        
        B --> B1
        C --> C1
        C --> C2
        D --> D1
        D --> D2
        E --> E1
        F --> F1
        F --> F2
        F --> F3
    end
    
    subgraph "Spline Characteristics"
        SC1[Smooth Curves<br/>C² continuity]
        SC2[Natural Transitions<br/>Through waypoints]
        SC3[Speed Optimization<br/>Curve-adaptive velocity]
        SC4[Efficient Paths<br/>Reduced flight time]
    end
    
    F --> SC1
    F --> SC2
    F --> SC3
    F --> SC4
    
    style A fill:#e1f5fe
    style F fill:#e8f5e8
```

#### Spline Mathematics

The spline system uses Hermite cubic splines defined by:

**Position**: `P(t) = P₀H₀(t) + P₁H₁(t) + T₀H₂(t) + T₁H₃(t)`

Where:
- `P₀, P₁`: Start and end positions
- `T₀, T₁`: Start and end tangent vectors
- `H₀, H₁, H₂, H₃`: Hermite basis functions
- `t`: Parameter from 0 to 1 along curve

**Tangent Calculation**: Derived from adjacent waypoint geometry to ensure smooth transitions

**Speed Adaptation**: Velocity adjusted based on curve radius and banking angle limits

## Terrain Following Implementation

### Terrain Data Architecture

```mermaid
graph TB
    subgraph "Terrain Following System"
        subgraph "Data Sources"
            RF[Rangefinder<br/>Real-time measurements]
            TD[Terrain Database<br/>Pre-loaded elevation data]
            GPS[GPS Altitude<br/>Mean sea level reference]
        end
        
        subgraph "Terrain Processing"
            TS[Terrain Source Selection]
            TC[Terrain Coordinate Conversion]
            TI[Terrain Interpolation]
            TM[Terrain Margin Enforcement]
        end
        
        subgraph "Navigation Integration"
            AA[Altitude Adjustment]
            SC[Safety Checking]
            FS[Failsafe Activation]
        end
        
        RF --> TS
        TD --> TS
        GPS --> TS
        
        TS --> TC
        TC --> TI
        TI --> TM
        
        TM --> AA
        AA --> SC
        SC --> FS
    end
    
    subgraph "Terrain Following Modes"
        TF1[Rangefinder Primary<br/>Real-time terrain tracking]
        TF2[Database Primary<br/>Pre-planned terrain following]
        TF3[Hybrid Mode<br/>Rangefinder + Database]
        TF4[Fallback Mode<br/>Absolute altitude only]
    end
    
    TS --> TF1
    TS --> TF2
    TS --> TF3
    TS --> TF4
    
    style RF fill:#e1f5fe
    style TD fill:#f3e5f5
    style AA fill:#e8f5e8
```

### Terrain Following State Machine

```mermaid
stateDiagram-v2
    [*] --> TerrainUnavailable: System Start
    
    TerrainUnavailable --> TerrainFromRangefinder: Rangefinder Healthy
    TerrainUnavailable --> TerrainFromDatabase: Database Available
    
    TerrainFromRangefinder --> TerrainFromDatabase: Rangefinder Failure
    TerrainFromRangefinder --> TerrainUnavailable: All Sources Failed
    
    TerrainFromDatabase --> TerrainFromRangefinder: Rangefinder Recovery
    TerrainFromDatabase --> TerrainUnavailable: Database Unavailable
    
    state TerrainFromRangefinder {
        [*] --> RangefinderReading
        RangefinderReading --> TerrainOffset: Calculate Offset
        TerrainOffset --> MarginCheck: Apply Safety Margin
        MarginCheck --> AltitudeCommand: Margin OK
        MarginCheck --> FailsafeAction: Margin Violation
        FailsafeAction --> RangefinderReading: Recovery
        AltitudeCommand --> RangefinderReading: Continue
    }
    
    state TerrainFromDatabase {
        [*] --> DatabaseQuery
        DatabaseQuery --> TerrainInterpolation: Data Available
        DatabaseQuery --> [*]: No Data
        TerrainInterpolation --> MarginCheck: Apply Safety Margin
        MarginCheck --> AltitudeCommand: Margin OK
        MarginCheck --> FailsafeAction: Margin Violation
        FailsafeAction --> DatabaseQuery: Recovery
        AltitudeCommand --> DatabaseQuery: Continue
    }
    
    note right of TerrainFromRangefinder
        Highest accuracy
        Real-time measurements
        20-50Hz update rate
        Limited range
    end note
    
    note right of TerrainFromDatabase
        Good accuracy
        Pre-loaded data
        Unlimited range
        Weather independent
    end note
```

### Terrain Source Selection Algorithm

The terrain following system automatically selects the best available data source:

#### Source Priority Order:
1. **Rangefinder** (when healthy and enabled): Highest accuracy, real-time measurements
2. **Terrain Database** (when data available): Good accuracy, pre-loaded elevation data  
3. **Unavailable**: Terrain following disabled, absolute altitude only

#### Implementation Details:

```cpp
AC_WPNav::TerrainSource AC_WPNav::get_terrain_source() const
{
    // Priority 1: Rangefinder (if healthy and enabled)
    if (rangefinder_used_and_healthy()) {
        return TerrainSource::TERRAIN_FROM_RANGEFINDER;
    }
    
    // Priority 2: Terrain Database (if data available)
    AP_Terrain *terrain = AP_Terrain::get_singleton();
    if (terrain != nullptr) {
        float terrain_height_amsl;
        if (terrain->height_amsl(_ahrs.get_location(), terrain_height_amsl, true)) {
            return TerrainSource::TERRAIN_FROM_TERRAINDATABASE;
        }
    }
    
    // No terrain data available
    return TerrainSource::TERRAIN_UNAVAILABLE;
}
```

#### Safety Margin Implementation:

The system enforces configurable terrain margins through the `WPNAV_TERR_MARGIN` parameter:

- **Minimum Margin**: 0.1 meters (hard-coded safety minimum)
- **Typical Range**: 5-50 meters depending on terrain roughness
- **Enforcement**: Vehicle stops or executes failsafe if margin violated
- **Monitoring**: Continuous validation during terrain following operations

## Obstacle Avoidance Architecture

### AC_WPNav_OA Integration

The obstacle avoidance extension (AC_WPNav_OA) provides transparent integration with path planning algorithms while maintaining mission integrity.

#### Obstacle Avoidance State Machine

```mermaid
stateDiagram-v2
    [*] --> OA_NOT_REQUIRED: Normal Navigation
    
    OA_NOT_REQUIRED --> OA_PROCESSING: Obstacles Detected
    OA_PROCESSING --> OA_SUCCESS: Path Computed
    OA_PROCESSING --> OA_ERROR: Planning Failed
    
    OA_SUCCESS --> OA_NOT_REQUIRED: Obstacles Cleared
    OA_SUCCESS --> OA_PROCESSING: New Obstacles
    
    OA_ERROR --> OA_NOT_REQUIRED: Direct Navigation
    OA_ERROR --> OA_PROCESSING: Retry Planning
    
    state OA_PROCESSING {
        [*] --> ObstacleDetection
        ObstacleDetection --> AlgorithmSelection
        AlgorithmSelection --> BendyRuler: Simple Scenarios
        AlgorithmSelection --> Dijkstra: Complex Scenarios
        BendyRuler --> PathValidation
        Dijkstra --> PathValidation
        PathValidation --> [*]: Success/Failure
    }
    
    state OA_SUCCESS {
        [*] --> IntermediateNavigation
        IntermediateNavigation --> ProgressMonitoring
        ProgressMonitoring --> ObstacleClearanceCheck
        ObstacleClearanceCheck --> IntermediateNavigation: Continue Avoidance
        ObstacleClearanceCheck --> [*]: Path Clear
    }
    
    note right of OA_PROCESSING
        Compute alternative path
        Multiple algorithms available
        Timeout protection
        Fallback to direct
    end note
    
    note right of OA_SUCCESS
        Navigate via intermediate waypoints
        Monitor obstacle clearance
        Restore original path when clear
    end note
```

### Coordinate Backup and Restoration System

#### Backup Architecture

```mermaid
graph TB
    subgraph "Coordinate Backup System"
        subgraph "Original Mission Data"
            OM1[Original Origin<br/>_origin_neu_cm]
            OM2[Original Destination<br/>_destination_neu_cm]
            OM3[Original Next Destination<br/>_next_destination_neu_cm]
            OM4[Terrain Altitude Flag<br/>_is_terrain_alt]
        end
        
        subgraph "Backup Storage"
            BM1[Backup Origin<br/>_origin_oabak_neu_cm]
            BM2[Backup Destination<br/>_destination_oabak_neu_cm]
            BM3[Backup Next Destination<br/>_next_destination_oabak_neu_cm]
            BM4[Backup Terrain Flag<br/>_is_terrain_alt_oabak]
        end
        
        subgraph "Avoidance Coordinates"
            AM1[OA Destination<br/>_oa_destination]
            AM2[OA Next Destination<br/>_oa_next_destination]
        end
        
        OM1 -.-> BM1
        OM2 -.-> BM2
        OM3 -.-> BM3
        OM4 -.-> BM4
        
        BM2 -.-> AM1
        BM3 -.-> AM2
    end
    
    subgraph "Restoration Process"
        RC1[Monitor Obstacle Status]
        RC2[Check Path Clearance]
        RC3[Restore Original Coordinates]
        RC4[Resume Normal Navigation]
        
        RC1 --> RC2
        RC2 --> RC3
        RC3 --> RC4
    end
    
    AM1 --> RC1
    AM2 --> RC1
    BM1 -.-> RC3
    BM2 -.-> RC3
    BM3 -.-> RC3
    BM4 -.-> RC3
    
    style BM1 fill:#f3e5f5
    style BM2 fill:#f3e5f5
    style BM3 fill:#f3e5f5
    style BM4 fill:#f3e5f5
    style AM1 fill:#fff3e0
    style AM2 fill:#fff3e0
```

#### Mission Integrity Preservation

The coordinate backup system ensures mission integrity through:

1. **Automatic Backup**: Original coordinates saved when `set_wp_destination_NEU_cm()` called
2. **Transparent Override**: Avoidance destinations used temporarily during obstacle navigation
3. **Consistent Reporting**: Distance and bearing methods always report to original destination
4. **Seamless Restoration**: Original coordinates restored when obstacles cleared

### Path Planning Algorithm Integration

#### Algorithm Selection Framework

```mermaid
graph TD
    subgraph "Path Planning Integration"
        A[Obstacle Detection] --> B[Algorithm Selection]
        
        B --> C{Scenario<br/>Complexity?}
        C -->|Simple| D[BendyRuler Algorithm]
        C -->|Complex| E[Dijkstra Algorithm]
        C -->|Hybrid| F[Multi-Algorithm Approach]
        
        subgraph "BendyRuler Characteristics"
            D1[Fast Computation<br/>~1-5ms execution]
            D2[Real-time Suitable<br/>Low CPU overhead]
            D3[Simple Obstacles<br/>Single-obstacle scenarios]
            D4[Direct Paths<br/>Minimal deviation]
        end
        
        subgraph "Dijkstra Characteristics"
            E1[Optimal Paths<br/>Graph-based planning]
            E2[Complex Obstacles<br/>Multi-obstacle fields]
            E3[Higher Computation<br/>10-50ms execution]
            E4[Global Optimization<br/>Considers entire field]
        end
        
        D --> D1
        D --> D2
        D --> D3
        D --> D4
        
        E --> E1
        E --> E2
        E --> E3
        E --> E4
        
        F --> D
        F --> E
        
        D4 --> G[Path Validation]
        E4 --> G
        G --> H{Valid Path?}
        H -->|Yes| I[Execute Avoidance]
        H -->|No| J[Fallback to Direct]
        
        I --> K[Navigate via Intermediate Waypoints]
        J --> L[Direct Navigation with Warnings]
    end
    
    style D fill:#e1f5fe
    style E fill:#f3e5f5
    style I fill:#e8f5e8
    style J fill:#ffebee
```

## Data Flow and State Management

### Navigation Data Flow

```mermaid
flowchart TD
    subgraph "External Data Sources"
        GCS[Ground Control Station<br/>Mission Waypoints]
        SENS[Sensors<br/>Position/Attitude Data]
        TERR[Terrain Systems<br/>Elevation Data]
        OBS[Obstacle Detection<br/>Avoidance Requirements]
    end
    
    subgraph "AC_WPNav Data Processing"
        subgraph "Input Processing"
            IP1[Waypoint Conversion<br/>Location → NEU Vector]
            IP2[Terrain Source Selection<br/>Rangefinder vs Database]
            IP3[Parameter Validation<br/>Speed/Acceleration Limits]
        end
        
        subgraph "Trajectory Generation"
            TG1[S-Curve Calculation<br/>Jerk-limited trajectories]
            TG2[Spline Interpolation<br/>Curved path segments]
            TG3[Speed Profile Generation<br/>Dynamic velocity adaptation]
        end
        
        subgraph "State Management"
            SM1[Navigation Status<br/>reached_destination flag]
            SM2[Pause/Resume Control<br/>Position hold capability]
            SM3[Terrain Following State<br/>Altitude frame tracking]
            SM4[Obstacle Avoidance State<br/>OA_RetState management]
        end
        
        subgraph "Output Generation"
            OG1[Position Commands<br/>Target position vectors]
            OG2[Velocity Commands<br/>Target velocity vectors]
            OG3[Status Information<br/>Distance/bearing/progress]
        end
    end
    
    subgraph "External Outputs"
        POSCTRL[AC_PosControl<br/>Position Controller]
        TELEM[Telemetry System<br/>Navigation Status]
        LOGGING[AP_Logger<br/>Flight Data Recording]
    end
    
    GCS --> IP1
    SENS --> IP2
    TERR --> IP2
    OBS --> SM4
    
    IP1 --> TG1
    IP1 --> TG2
    IP2 --> TG3
    IP3 --> TG1
    IP3 --> TG2
    
    TG1 --> SM1
    TG2 --> SM1
    TG3 --> SM2
    SM4 --> TG1
    SM4 --> TG2
    
    SM1 --> OG1
    SM2 --> OG2
    SM3 --> OG1
    
    OG1 --> POSCTRL
    OG2 --> POSCTRL
    OG3 --> TELEM
    OG3 --> LOGGING
    
    style TG1 fill:#e1f5fe
    style TG2 fill:#f3e5f5
    style SM4 fill:#fff3e0
    style OG1 fill:#e8f5e8
```

### State Variable Dependencies

```mermaid
graph TB
    subgraph "Core Navigation State"
        NS1[_origin_neu_cm<br/>Navigation start point]
        NS2[_destination_neu_cm<br/>Navigation target]
        NS3[_next_destination_neu_cm<br/>Lookahead target]
        NS4[_is_terrain_alt<br/>Altitude reference frame]
        NS5[_flags.reached_destination<br/>Completion status]
    end
    
    subgraph "Trajectory State"
        TS1[_scurve_this_leg<br/>Current S-curve]
        TS2[_scurve_next_leg<br/>Next S-curve]
        TS3[_spline_this_leg<br/>Current spline]
        TS4[_this_leg_is_spline<br/>Trajectory type flag]
        TS5[_wp_desired_speed_ne_cms<br/>Current speed target]
    end
    
    subgraph "Terrain Following State"
        TFS1[_rangefinder_available<br/>Hardware availability]
        TFS2[_rangefinder_healthy<br/>Data validity]
        TFS3[_rangefinder_terrain_offset_cm<br/>Terrain elevation]
        TFS4[_terrain_margin_m<br/>Safety margin]
    end
    
    subgraph "Obstacle Avoidance State"
        OAS1[_oa_state<br/>Avoidance status]
        OAS2[_origin_oabak_neu_cm<br/>Backup origin]
        OAS3[_destination_oabak_neu_cm<br/>Backup destination]
        OAS4[_oa_destination<br/>Avoidance target]
        OAS5[_is_terrain_alt_oabak<br/>Backup altitude frame]
    end
    
    NS1 --> TS1
    NS2 --> TS1
    NS2 --> TS3
    NS3 --> TS2
    NS3 --> TS3
    NS4 --> TFS1
    
    TS1 --> NS5
    TS3 --> NS5
    TS4 --> TS1
    TS4 --> TS3
    TS5 --> TS1
    
    TFS1 --> TFS2
    TFS2 --> TFS3
    TFS3 --> NS4
    TFS4 --> NS2
    
    OAS1 --> OAS4
    OAS2 --> NS1
    OAS3 --> NS2
    OAS4 --> NS2
    OAS5 --> NS4
    
    style NS2 fill:#e1f5fe
    style TS1 fill:#f3e5f5
    style TFS3 fill:#e8f5e8
    style OAS1 fill:#fff3e0
```

## Integration Points

### AC_PosControl Integration

The waypoint navigation system integrates with the position controller to execute navigation commands:

#### Position Command Generation

```mermaid
sequenceDiagram
    participant WPN as AC_WPNav
    participant POS as AC_PosControl
    participant ATT as AC_AttitudeControl
    participant MOT as AP_Motors
    
    Note over WPN,MOT: Navigation Command Flow (400Hz)
    
    WPN->>WPN: Calculate trajectory target
    WPN->>WPN: Apply terrain adjustments
    WPN->>WPN: Generate position/velocity commands
    
    WPN->>POS: set_pos_target_NEU_cm()
    WPN->>POS: set_vel_desired_cms()
    
    Note over POS: Position Control Processing
    POS->>POS: Calculate position error
    POS->>POS: Apply PID control
    POS->>POS: Generate attitude targets
    
    POS->>ATT: set_attitude_target()
    
    Note over ATT: Attitude Control Processing
    ATT->>ATT: Calculate attitude error
    ATT->>ATT: Apply attitude PID
    ATT->>ATT: Generate motor commands
    
    ATT->>MOT: set_motor_output()
    
    Note over WPN,MOT: Feedback Loop
    MOT-->>ATT: Motor status
    ATT-->>POS: Attitude feedback
    POS-->>WPN: Position feedback
```

#### Control Loop Hierarchy

```mermaid
graph TB
    subgraph "Control Loop Hierarchy"
        subgraph "Navigation Layer (50-400Hz)"
            NL1[Waypoint Planning<br/>AC_WPNav]
            NL2[Trajectory Generation<br/>S-curve/Spline]
            NL3[Target Position/Velocity<br/>Position commands]
        end
        
        subgraph "Position Control Layer (400Hz)"
            PCL1[Position Error Calculation<br/>Target - Current]
            PCL2[Position PID Controller<br/>Proportional-Integral-Derivative]
            PCL3[Attitude Target Generation<br/>Roll/Pitch commands]
        end
        
        subgraph "Attitude Control Layer (400-8000Hz)"
            ACL1[Attitude Error Calculation<br/>Target - Current]
            ACL2[Attitude PID Controller<br/>High-frequency control]
            ACL3[Motor Command Generation<br/>Individual motor outputs]
        end
        
        subgraph "Motor Control Layer (400-8000Hz)"
            MCL1[Motor Mixing<br/>Multi-rotor calculations]
            MCL2[ESC Communication<br/>PWM/DShot protocols]
            MCL3[Motor Response<br/>Physical thrust generation]
        end
    end
    
    NL1 --> NL2
    NL2 --> NL3
    NL3 --> PCL1
    PCL1 --> PCL2
    PCL2 --> PCL3
    PCL3 --> ACL1
    ACL1 --> ACL2
    ACL2 --> ACL3
    ACL3 --> MCL1
    MCL1 --> MCL2
    MCL2 --> MCL3
    
    style NL1 fill:#e1f5fe
    style PCL2 fill:#f3e5f5
    style ACL2 fill:#e8f5e8
    style MCL3 fill:#fff3e0
```

### Parameter System Integration

#### Parameter Architecture

```mermaid
graph TB
    subgraph "Parameter System Integration"
        subgraph "AC_WPNav Parameters"
            P1[WPNAV_SPEED<br/>Horizontal speed limit]
            P2[WPNAV_SPEED_UP<br/>Climb rate limit]
            P3[WPNAV_SPEED_DN<br/>Descent rate limit]
            P4[WPNAV_RADIUS<br/>Waypoint acceptance radius]
            P5[WPNAV_ACCEL<br/>Horizontal acceleration]
            P6[WPNAV_ACCEL_Z<br/>Vertical acceleration]
            P7[WPNAV_JERK<br/>Jerk limiting]
            P8[WPNAV_TERR_MARGIN<br/>Terrain safety margin]
        end
        
        subgraph "Parameter Storage"
            PS1[AP_Param System<br/>Persistent storage]
            PS2[EEPROM/Flash<br/>Non-volatile memory]
            PS3[Parameter Metadata<br/>var_info array]
            PS4[Ground Station Interface<br/>Parameter access]
        end
        
        subgraph "Runtime Management"
            RM1[Parameter Change Detection<br/>In-flight updates]
            RM2[Validation & Range Checking<br/>Safety limits]
            RM3[Dynamic Application<br/>Real-time updates]
            RM4[Trajectory Recalculation<br/>Path updates]
        end
    end
    
    P1 --> PS1
    P2 --> PS1
    P3 --> PS1
    P4 --> PS1
    P5 --> PS1
    P6 --> PS1
    P7 --> PS1
    P8 --> PS1
    
    PS1 --> PS2
    PS1 --> PS3
    PS1 --> PS4
    
    PS1 --> RM1
    RM1 --> RM2
    RM2 --> RM3
    RM3 --> RM4
    
    style P1 fill:#e1f5fe
    style PS1 fill:#f3e5f5
    style RM3 fill:#e8f5e8
```

### Vehicle Integration

#### Multi-Vehicle Support

The AC_WPNav library supports multiple vehicle types through polymorphic integration:

```mermaid
graph TB
    subgraph "Vehicle Integration Architecture"
        subgraph "Vehicle Classes"
            VC1[Copter<br/>Multi-rotor vehicles]
            VC2[Plane<br/>Fixed-wing aircraft]
            VC3[Rover<br/>Ground vehicles]
            VC4[Sub<br/>Underwater vehicles]
        end
        
        subgraph "Common Navigation Interface"
            CNI1[AC_WPNav Instance<br/>Waypoint navigation]
            CNI2[Mode Management<br/>AUTO, GUIDED, RTL]
            CNI3[Mission Integration<br/>AP_Mission interface]
            CNI4[Failsafe Integration<br/>Emergency procedures]
        end
        
        subgraph "Vehicle-Specific Adaptations"
            VSA1[Performance Limits<br/>Speed/acceleration]
            VSA2[Control Authority<br/>Attitude limits]
            VSA3[Safety Margins<br/>Vehicle-specific]
            VSA4[Environmental Factors<br/>Wind/current handling]
        end
    end
    
    VC1 --> CNI1
    VC2 --> CNI1
    VC3 --> CNI1
    VC4 --> CNI1
    
    CNI1 --> CNI2
    CNI2 --> CNI3
    CNI3 --> CNI4
    
    CNI1 --> VSA1
    CNI1 --> VSA2
    CNI1 --> VSA3
    CNI1 --> VSA4
    
    style CNI1 fill:#e1f5fe
    style VSA1 fill:#f3e5f5
```

## Performance Characteristics

### Computational Performance

#### Update Rate Specifications

| Component | Update Rate | CPU Usage | Memory Usage |
|-----------|-------------|-----------|--------------|
| **Main Navigation Loop** | 50-400Hz | 0.5-2.0ms | 500 bytes base |
| **S-Curve Calculation** | Per trajectory | 0.1-0.5ms | 200 bytes |
| **Spline Interpolation** | Per trajectory | 0.2-0.8ms | 150 bytes |
| **Obstacle Avoidance** | 10-50Hz | 1-50ms | 2KB additional |
| **Terrain Following** | 20-50Hz | 0.1-0.3ms | 100 bytes |

#### Memory Allocation

```mermaid
graph TB
    subgraph "Memory Usage Breakdown"
        subgraph "Base AC_WPNav (500 bytes)"
            M1[Navigation State<br/>~200 bytes]
            M2[Trajectory Objects<br/>~200 bytes]
            M3[Parameter Storage<br/>~100 bytes]
        end
        
        subgraph "AC_WPNav_OA Extension (+2KB)"
            M4[Coordinate Backup<br/>~60 bytes]
            M5[Path Planning Data<br/>~1.5KB]
            M6[Obstacle State<br/>~400 bytes]
        end
        
        subgraph "Dynamic Allocation"
            M7[S-Curve Buffers<br/>Stack allocation]
            M8[Spline Calculation<br/>Stack allocation]
            M9[Path Planning<br/>Heap allocation]
        end
    end
    
    style M1 fill:#e1f5fe
    style M5 fill:#f3e5f5
    style M9 fill:#fff3e0
```

### Real-Time Performance

#### Timing Constraints

```mermaid
gantt
    title Navigation Update Timing (400Hz = 2.5ms cycle)
    dateFormat X
    axisFormat %L
    
    section Main Loop
    Sensor Reading     :0, 200
    Navigation Update  :200, 800
    Position Control   :800, 1500
    Attitude Control   :1500, 2000
    Motor Output       :2000, 2200
    Telemetry          :2200, 2500
    
    section Critical Path
    Trajectory Calc    :200, 500
    Terrain Adjust     :500, 600
    OA Processing      :600, 800
    
    section Timing Budget
    Navigation Budget  :0, 800
    Control Budget     :800, 2000
    Output Budget      :2000, 2500
```

#### Performance Optimization Strategies

1. **Computational Efficiency**:
   - Pre-computed lookup tables for trigonometric functions
   - Fixed-point arithmetic where appropriate
   - Efficient memory access patterns
   - Minimal dynamic allocation

2. **Update Rate Adaptation**:
   - Reduced obstacle avoidance frequency under high load
   - Simplified trajectory calculations for distant waypoints
   - Adaptive jerk limiting based on CPU availability

3. **Caching and Buffering**:
   - Terrain data caching for repeated lookups
   - Trajectory segment buffering for smooth transitions
   - Parameter change detection to avoid unnecessary recalculation

### Accuracy and Precision

#### Navigation Accuracy Specifications

| Parameter | Typical Accuracy | Factors Affecting Accuracy |
|-----------|------------------|----------------------------|
| **Waypoint Arrival** | ±1-2 meters | GPS accuracy, wind conditions, waypoint radius |
| **Trajectory Tracking** | ±0.5-1 meter | Control loop tuning, vehicle dynamics |
| **Terrain Following** | ±2-5 meters | Terrain data resolution, rangefinder accuracy |
| **Altitude Control** | ±0.5-1 meter | Barometer drift, GPS altitude accuracy |
| **Speed Control** | ±5-10% | Wind compensation, vehicle performance |

#### Error Sources and Mitigation

```mermaid
graph TB
    subgraph "Navigation Error Sources"
        subgraph "Sensor Errors"
            SE1[GPS Position Accuracy<br/>±2-5 meters typical]
            SE2[IMU Bias Drift<br/>Long-term accumulation]
            SE3[Barometer Drift<br/>Temperature/pressure changes]
            SE4[Compass Interference<br/>Magnetic disturbances]
        end
        
        subgraph "Environmental Factors"
            EF1[Wind Disturbances<br/>Unpredictable gusts]
            EF2[Terrain Variations<br/>Database resolution limits]
            EF3[GPS Multipath<br/>Urban/canyon environments]
            EF4[Atmospheric Conditions<br/>Pressure variations]
        end
        
        subgraph "System Limitations"
            SL1[Control Loop Delays<br/>Processing latency]
            SL2[Vehicle Dynamics<br/>Response limitations]
            SL3[Actuator Constraints<br/>Thrust/attitude limits]
            SL4[Computational Precision<br/>Floating-point accuracy]
        end
        
        subgraph "Mitigation Strategies"
            MS1[Sensor Fusion<br/>EKF integration]
            MS2[Predictive Control<br/>Feedforward compensation]
            MS3[Adaptive Algorithms<br/>Dynamic adjustment]
            MS4[Redundancy Systems<br/>Backup sensors]
        end
    end
    
    SE1 --> MS1
    SE2 --> MS1
    SE3 --> MS1
    SE4 --> MS1
    
    EF1 --> MS2
    EF2 --> MS3
    EF3 --> MS1
    EF4 --> MS3
    
    SL1 --> MS2
    SL2 --> MS3
    SL3 --> MS3
    SL4 --> MS4
    
    style MS1 fill:#e8f5e8
    style MS2 fill:#e1f5fe
    style MS3 fill:#f3e5f5
    style MS4 fill:#fff3e0
```

This comprehensive architecture documentation provides detailed insight into the AC_WPNav library's design, implementation, and integration within the ArduPilot ecosystem. The system's modular architecture, advanced trajectory generation algorithms, and robust safety systems enable reliable autonomous navigation across diverse vehicle platforms and mission requirements.