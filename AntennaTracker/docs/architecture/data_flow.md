# AntennaTracker Data Flow Architecture

## Overview

The AntennaTracker system implements a sophisticated data flow architecture that processes input from multiple sources, performs real-time tracking calculations, and generates precise servo commands to point the antenna at a target vehicle. The system operates at 50Hz for critical tracking functions with deterministic data flow paths ensuring reliable antenna positioning.

**Source: AntennaTracker/Tracker.cpp:50-67**

## System Architecture

The AntennaTracker data flow follows a hierarchical architecture with sensor inputs feeding into estimation algorithms, which drive navigation calculations that ultimately control servo outputs.

```mermaid
graph TB
    subgraph "Input Data Sources"
        A[Target Vehicle MAVLink<br/>Position/Velocity/Pressure]
        B[Local GPS<br/>Tracker Position]
        C[Local Sensors<br/>IMU/Compass/Barometer]
        D[RC Transmitter<br/>Manual Control]
        E[Ground Control Station<br/>Commands/Parameters]
    end
    
    subgraph "Data Processing Core"
        F[Vehicle Position Estimation<br/>50Hz]
        G[Tracker Position Update<br/>50Hz]
        H[Navigation Calculations<br/>Bearing/Distance/Pitch]
        I[AHRS State Estimation<br/>50Hz]
        J[Mode Logic Processing<br/>AUTO/MANUAL/SCAN]
    end
    
    subgraph "Control Output"
        K[Servo Command Generation<br/>Yaw/Pitch PWM]
        L[MAVLink Telemetry<br/>Status/Navigation Data]
        M[System Logging<br/>Vehicle/Attitude/Status]
        N[LED Status Indicators<br/>Armed/Tracking State]
    end
    
    A --> F
    B --> G
    C --> I
    D --> J
    E --> J
    
    F --> H
    G --> H
    I --> H
    J --> H
    
    H --> K
    H --> L
    H --> M
    H --> N
    
    style F fill:#e1f5fe
    style G fill:#e8f5e8
    style H fill:#fff3e0
    style I fill:#f3e5f5
```

**Source: AntennaTracker/Tracker.cpp - Scheduler task definitions show data flow rates and processing hierarchy**

## Data Structures and Interfaces

### Core Vehicle Data Structure

The system maintains comprehensive state information about the tracked vehicle through the `vehicle` structure:

```cpp
struct {
    bool location_valid;           // Validation flag for position data
    Location location;             // Current vehicle position (lat/lon/alt)
    Location location_estimate;    // Projected vehicle position with velocity
    uint32_t last_update_us;      // Microsecond timestamp of last update
    uint32_t last_update_ms;      // Millisecond timestamp for timeout detection
    Vector3f vel;                 // Vehicle velocity in m/s (North/East/Down)
    int32_t relative_alt;         // Vehicle altitude relative to home (cm)
} vehicle;
```

**Source: AntennaTracker/Tracker.h:109-117**

### Navigation Status Data Structure

The `nav_status` structure contains all calculated navigation parameters:

```cpp
struct NavStatus {
    float bearing;                 // Bearing to vehicle (degrees)
    float distance;               // Distance to vehicle (meters)
    float pitch;                  // Pitch angle to vehicle (degrees)
    float angle_error_pitch;      // Pitch angle error (centi-degrees)
    float angle_error_yaw;        // Yaw angle error (centi-degrees)
    float alt_difference_baro;    // Altitude difference via barometer (meters)
    float alt_difference_gps;     // Altitude difference via GPS (meters)
    float altitude_offset;        // Calibration offset (meters)
    bool manual_control_yaw:1;    // Manual yaw control flag
    bool manual_control_pitch:1;  // Manual pitch control flag
    bool need_altitude_calibration:1; // Calibration required flag
    bool scan_reverse_pitch:1;    // Scan mode pitch direction
    bool scan_reverse_yaw:1;      // Scan mode yaw direction
} nav_status;
```

**Source: AntennaTracker/Tracker.h:120-134**

## Input Data Processing Flow

### Target Vehicle Data Reception

Vehicle position and telemetry data flows through MAVLink message handlers with different update rates and processing requirements:

```mermaid
sequenceDiagram
    participant Vehicle as Target Vehicle
    participant MAVLink as MAVLink Handler
    participant Tracker as Tracking System
    participant Logger as Data Logger
    
    Note over Vehicle,Logger: Vehicle Position Update (10-50Hz)
    
    Vehicle->>MAVLink: GLOBAL_POSITION_INT
    MAVLink->>MAVLink: Validate Coordinates (!=0,0)
    MAVLink->>Tracker: tracking_update_position()
    Tracker->>Tracker: Update vehicle.location
    Tracker->>Tracker: Update vehicle.velocity
    Tracker->>Tracker: Set last_update_us timestamp
    Tracker->>Logger: Log_Write_Vehicle_Pos()
    
    Note over Vehicle,Logger: Pressure Data Update (1-10Hz)
    
    Vehicle->>MAVLink: SCALED_PRESSURE
    MAVLink->>Tracker: tracking_update_pressure()
    Tracker->>Tracker: Calculate barometric altitude difference
    Tracker->>Tracker: Apply altitude calibration offset
    Tracker->>Logger: Log_Write_Vehicle_Baro()
    
    Note over Vehicle,Logger: Manual Control (50Hz when active)
    
    Vehicle->>MAVLink: MANUAL_CONTROL
    MAVLink->>Tracker: tracking_manual_control()
    Tracker->>Tracker: Set manual bearing/pitch commands
    Tracker->>Tracker: Update manual control flags
```

**Source: AntennaTracker/tracking.cpp:132-152, 158-181, 186-194**

### Local Sensor Data Integration

Local sensors provide tracker position and orientation data through the Hardware Abstraction Layer (HAL):

| Sensor Type | Update Rate | Data Processing | Integration Point |
|-------------|-------------|-----------------|-------------------|
| **GPS** | 10Hz | Position updates → current_loc | update_GPS() |
| **IMU** | 50Hz | Attitude estimation → AHRS | update_ahrs() |
| **Compass** | 10Hz | Heading reference → AHRS | update_compass() |
| **Barometer** | 10Hz | Local pressure → altitude reference | AP_Baro::update() |
| **Battery** | 10Hz | Voltage/current monitoring → failsafe | AP_BattMonitor::read() |

**Source: AntennaTracker/Tracker.cpp:51-56 - Scheduler task definitions**

## Real-Time Processing Pipeline

### Main Tracking Update Cycle (50Hz)

The core tracking algorithm processes all sensor inputs and generates control outputs in a deterministic 20ms cycle:

```mermaid
flowchart TD
    A[Main Loop Entry<br/>20ms Period] --> B[Update Vehicle Position Estimate]
    B --> C[Update Tracker Position from GPS]
    C --> D[Calculate Bearing and Distance]
    D --> E{Safety Checks}
    
    E -->|Startup Delay| F[Skip Servo Updates]
    E -->|Safety Switch Disarmed| F
    E -->|System Not Armed| G[Set Disarmed PWM Values]
    E -->|All Checks Pass| H[Execute Current Mode]
    
    H --> I{Current Mode}
    I -->|AUTO| J[Autonomous Tracking]
    I -->|MANUAL| K[Manual Control]
    I -->|SCAN| L[Scanning Pattern]
    I -->|GUIDED| M[GCS Commands]
    I -->|STOP| N[Hold Position]
    
    J --> O[Generate Servo Commands]
    K --> O
    L --> O
    M --> O
    N --> O
    
    O --> P[Convert to PWM Values]
    P --> Q[Output to Servos]
    Q --> R[SRV_Channels::output_ch_all()]
    
    F --> S[Return to Scheduler]
    G --> S
    R --> S
    
    style B fill:#e1f5fe
    style C fill:#e8f5e8
    style D fill:#fff3e0
    style H fill:#f3e5f5
```

**Source: AntennaTracker/tracking.cpp:85-127 - Main update_tracking() function**

### Position Estimation Algorithm

The system implements predictive position estimation to account for communication latency and maintain tracking accuracy:

```cpp
// Vehicle position estimation with velocity projection
void Tracker::update_vehicle_pos_estimate()
{
    float dt = (AP_HAL::micros() - vehicle.last_update_us) * 1.0e-6f;
    
    if (dt < TRACKING_TIMEOUT_SEC) {
        // Project vehicle position using velocity
        vehicle.location_estimate = vehicle.location;
        float north_offset = vehicle.vel.x * dt;
        float east_offset = vehicle.vel.y * dt;
        vehicle.location_estimate.offset(north_offset, east_offset);
        vehicle.location_estimate.alt += vehicle.vel.z * 100.0f * dt;
        vehicle.location_valid = true;
    } else {
        // Vehicle position timeout - mark as invalid
        vehicle.location_valid = false;
    }
}
```

**Source: AntennaTracker/tracking.cpp:7-26**

### Navigation Calculations

The system calculates precise bearing, distance, and pitch angles using spherical geometry:

```cpp
void Tracker::update_bearing_and_distance()
{
    if (!vehicle.location_valid) return;
    
    // Calculate bearing to vehicle (spherical geometry)
    nav_status.bearing = current_loc.get_bearing_to(vehicle.location_estimate) * 0.01f;
    
    // Calculate horizontal distance
    nav_status.distance = current_loc.get_distance(vehicle.location_estimate);
    
    // Calculate altitude difference and pitch angle
    if (g.alt_source == ALT_SOURCE_GPS) {
        nav_status.alt_difference_gps = 
            (vehicle.location_estimate.alt - current_loc.alt) * 0.01f;
        nav_status.pitch = degrees(atan2f(nav_status.alt_difference_gps, 
                                         nav_status.distance));
    } else {
        nav_status.pitch = degrees(atan2f(nav_status.alt_difference_baro, 
                                         nav_status.distance));
    }
}
```

**Source: AntennaTracker/tracking.cpp:47-80**

## Output Data Generation

### Servo Control Output

The system generates precise PWM commands for antenna positioning servos through a multi-stage process:

```mermaid
graph LR
    subgraph "Control Chain"
        A[Nav Status<br/>bearing/pitch] --> B[Mode Logic<br/>AUTO/MANUAL/SCAN]
        B --> C[Servo Algorithms<br/>Position/Rate/OnOff]
        C --> D[PWM Generation<br/>SRV_Channels]
        D --> E[Hardware Output<br/>Servo PWM Signals]
    end
    
    subgraph "Control Parameters"
        F[YAW_RANGE<br/>Azimuth limits]
        G[PITCH_MIN/MAX<br/>Elevation limits]
        H[YAW_TRIM<br/>Mechanical offset]
        I[PITCH_TRIM<br/>Mechanical offset]
    end
    
    F --> C
    G --> C
    H --> C
    I --> C
    
    style A fill:#e1f5fe
    style B fill:#e8f5e8
    style C fill:#fff3e0
    style D fill:#f3e5f5
```

### Telemetry Data Output

The system streams comprehensive telemetry data via MAVLink protocol for ground control station monitoring:

| Telemetry Message | Rate | Data Content | Purpose |
|------------------|------|--------------|---------|
| **HEARTBEAT** | 1Hz | System status, mode, armed state | System health monitoring |
| **NAV_CONTROLLER_OUTPUT** | 10Hz | Bearing, distance, pitch commands | Navigation status |
| **GLOBAL_POSITION_INT** | 10Hz | Tracker GPS position | Position reference |
| **ATTITUDE** | 50Hz | Tracker orientation (roll/pitch/yaw) | Attitude monitoring |
| **SYS_STATUS** | 1Hz | Battery, sensors, errors | System diagnostics |

**Source: GCS_MAVLink integration provides telemetry streaming**

## Logging and Data Persistence

### High-Rate Data Logging

The system implements structured binary logging for comprehensive flight data analysis:

```mermaid
graph TB
    subgraph "Data Sources"
        A[Vehicle Position<br/>VPOS Messages]
        B[Vehicle Barometer<br/>VBAR Messages]
        C[Tracker Attitude<br/>ATT Messages]
        D[IMU Data<br/>IMU Messages]
        E[RC Input/Output<br/>RCIN/RCOUT Messages]
    end
    
    subgraph "Logging System"
        F[AP_Logger Frontend<br/>Message Queuing]
        G[Log Rate Control<br/>10Hz Logging Loop]
        H[Binary Formatting<br/>Structured Messages]
        I[Storage Backend<br/>SD Card/DataFlash]
    end
    
    subgraph "Log Analysis"
        J[Mission Planner<br/>Log Review]
        K[MAVExplorer<br/>Python Analysis]
        L[Flight Review<br/>Web Analysis]
    end
    
    A --> F
    B --> F
    C --> F
    D --> F
    E --> F
    
    F --> G
    G --> H
    H --> I
    
    I --> J
    I --> K
    I --> L
    
    style F fill:#e1f5fe
    style G fill:#e8f5e8
    style H fill:#fff3e0
```

### Log Message Structures

The system defines specialized log messages for antenna tracking data:

```cpp
// Vehicle position log message
struct log_Vehicle_Pos {
    LOG_PACKET_HEADER;
    uint64_t time_us;      // Microsecond timestamp
    int32_t vehicle_lat;   // Vehicle latitude (degrees * 1e7)
    int32_t vehicle_lng;   // Vehicle longitude (degrees * 1e7) 
    int32_t vehicle_alt;   // Vehicle altitude (cm)
    float vehicle_vel_x;   // Velocity North (m/s)
    float vehicle_vel_y;   // Velocity East (m/s)
    float vehicle_vel_z;   // Velocity Down (m/s)
};

// Vehicle barometer log message
struct log_Vehicle_Baro {
    LOG_PACKET_HEADER;
    uint64_t time_us;      // Microsecond timestamp
    float press;           // Vehicle barometric pressure (Pa)
    float alt_diff;        // Altitude difference (m)
};
```

**Source: AntennaTracker/Log.cpp:15-32, 34-59**

## Data Timing and Synchronization

### Task Scheduling Architecture

The system implements priority-based task scheduling with deterministic timing requirements:

```mermaid
gantt
    title AntennaTracker Task Scheduling (50Hz Base Rate)
    dateFormat X
    axisFormat %s ms

    section Critical Tasks (20ms period)
    update_ahrs         :20, 40
    read_radio          :20, 40
    update_tracking     :20, 40

    section Medium Tasks (100ms period)
    update_GPS          :100, 200
    update_compass      :100, 200
    battery_read        :100, 200
    barometer_update    :100, 200

    section Communication (20ms period)
    GCS_receive         :20, 40
    GCS_send            :20, 40

    section Low Priority (100ms-1000ms)
    logging_loop        :100, 200
    one_second_loop     :1000, 2000
    stats_update        :1000, 2000
```

### Timing Requirements and Constraints

| Process | Rate | Max Execution Time | Priority | Timing Criticality |
|---------|------|-------------------|----------|-------------------|
| **update_tracking** | 50Hz | 1000μs | 15 | Critical - servo control |
| **update_ahrs** | 50Hz | 1000μs | 5 | Critical - attitude reference |
| **read_radio** | 50Hz | 200μs | 10 | High - manual control |
| **update_GPS** | 10Hz | 4000μs | 20 | Medium - position reference |
| **GCS communication** | 50Hz | 1700-3000μs | 45-50 | Medium - telemetry |

**Source: AntennaTracker/Tracker.cpp:50-67 - Scheduler task definitions with timing constraints**

## Integration with ArduPilot Ecosystem

### Shared Library Integration

The AntennaTracker integrates with the ArduPilot ecosystem through standardized library interfaces:

```mermaid
graph TB
    subgraph "AntennaTracker Core"
        A[Tracker Vehicle Class]
    end
    
    subgraph "ArduPilot Shared Libraries"
        B[AP_HAL<br/>Hardware Abstraction]
        C[AP_AHRS<br/>Attitude Reference]
        D[AP_GPS<br/>Position System]
        E[AP_Compass<br/>Heading Reference]
        F[AP_Param<br/>Parameter System]
        G[AP_Logger<br/>Data Logging]
        H[SRV_Channels<br/>Servo Control]
        I[GCS_MAVLink<br/>Communication]
    end
    
    subgraph "Hardware Interfaces"
        J[Flight Controller<br/>STM32/Linux]
        K[GPS Receiver<br/>UART/I2C]
        L[Compass Sensor<br/>I2C/SPI]
        M[Servo Motors<br/>PWM Output]
        N[Telemetry Radio<br/>UART/USB]
    end
    
    A --> B
    A --> C
    A --> D
    A --> E
    A --> F
    A --> G
    A --> H
    A --> I
    
    B --> J
    D --> K
    E --> L
    H --> M
    I --> N
    
    style A fill:#e1f5fe
    style B fill:#e8f5e8
    style C fill:#fff3e0
    style D fill:#f3e5f5
```

### Parameter System Integration

The tracker integrates with the ArduPilot parameter system for configuration management:

| Parameter Category | Examples | Data Flow Impact |
|-------------------|----------|------------------|
| **Mechanical Setup** | YAW_RANGE, PITCH_MIN/MAX, TRIM values | Servo output limits and offsets |
| **Tracking Behavior** | ALT_SOURCE, STARTUP_DELAY | Navigation calculation methods |
| **Communication** | SYSID_THISMAV, BAUD rates | MAVLink routing and rates |
| **Logging Control** | LOG_BITMASK | Data logging content selection |

### Common Service Integration

The system leverages ArduPilot's common services for standardized functionality:

- **AP_Scheduler**: Real-time task management with priority handling
- **AP_Param**: Persistent parameter storage with EEPROM/Flash backends
- **AP_Logger**: High-rate binary logging with multiple storage backends
- **AP_Notify**: LED and buzzer status indication
- **AP_Stats**: System performance monitoring and statistics

**Source: Integration throughout AntennaTracker codebase using ArduPilot shared libraries**

## Error Handling and Data Validation

### Data Validation Pipeline

The system implements comprehensive data validation to ensure tracking accuracy and safety:

```mermaid
flowchart TD
    A[Raw Input Data] --> B{Data Source Validation}
    
    B -->|MAVLink Vehicle Data| C[Coordinate Validation<br/>Reject (0,0) positions]
    B -->|GPS Position| D[GPS Lock Quality<br/>HDOP/Satellite count]
    B -->|Sensor Data| E[Range/Sanity Checks<br/>Physical limits]
    
    C --> F{Timeout Check}
    D --> F
    E --> F
    
    F -->|Data Fresh| G[Update System State]
    F -->|Data Stale| H[Set Invalid Flags]
    
    G --> I[Navigation Calculations]
    H --> J[Fallback/Safe Mode]
    
    I --> K[Servo Command Output]
    J --> L[Hold Last Position]
    
    style C fill:#e1f5fe
    style D fill:#e8f5e8
    style E fill:#fff3e0
    style F fill:#f3e5f5
```

### Failsafe Data Handling

The system implements multiple failsafe mechanisms for data integrity:

- **Vehicle Position Timeout**: 5-second timeout sets location_valid = false
- **GPS Loss Handling**: Maintains last known tracker position when GPS lost
- **Communication Loss**: Continues operation with last known vehicle position
- **Sensor Failure Recovery**: Graceful degradation with reduced functionality

**Source: AntennaTracker/tracking.cpp:10-25 - Position timeout handling and validation**

## Performance Monitoring and Optimization

### Data Flow Performance Metrics

The system monitors key performance indicators to ensure optimal operation:

| Metric Category | Measurement | Target Value | Impact |
|----------------|-------------|--------------|--------|
| **Loop Timing** | Main loop execution time | <20ms (50Hz) | Servo update rate |
| **Communication Latency** | MAVLink message processing | <10ms | Tracking responsiveness |
| **Position Accuracy** | Bearing/distance calculations | ±0.1° / ±1m | Pointing precision |
| **Data Currency** | Time since last vehicle update | <200ms | Tracking validity |

### Memory and Resource Usage

The system optimizes memory usage for embedded hardware constraints:

- **Static Memory Allocation**: No dynamic memory allocation in flight-critical paths
- **Circular Buffer Management**: Efficient data history storage for filtering
- **Selective Logging**: Configurable log message selection to manage storage
- **Interrupt-Safe Operations**: Atomic data structures for thread safety

## Summary

The AntennaTracker data flow architecture provides a robust, real-time system for autonomous antenna pointing with the following key characteristics:

- **Deterministic Operation**: 50Hz main control loop with predictable timing
- **Multi-Source Integration**: Vehicle telemetry, local sensors, and manual control
- **Comprehensive Validation**: Data integrity checks and failsafe mechanisms  
- **Flexible Output Control**: Multiple servo control modes and manual override
- **Extensive Monitoring**: Real-time telemetry and comprehensive data logging
- **Ecosystem Integration**: Full compatibility with ArduPilot ground stations and tools

This architecture enables precise, reliable antenna tracking for a wide range of applications from amateur radio to professional communications systems, with robust error handling and comprehensive monitoring capabilities.

**Sources:**
- AntennaTracker/Tracker.cpp - Main scheduler and system initialization
- AntennaTracker/tracking.cpp - Core tracking algorithms and calculations  
- AntennaTracker/Log.cpp - Data logging implementation and message structures
- AntennaTracker/Tracker.h - System data structures and interfaces
- Integration with ArduPilot shared libraries for common services