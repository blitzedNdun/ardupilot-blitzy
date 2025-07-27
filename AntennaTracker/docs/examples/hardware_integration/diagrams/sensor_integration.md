# AntennaTracker Sensor Integration Architecture

## Overview

This document provides comprehensive documentation for the AntennaTracker's sensor integration system, covering GPS, compass, and AHRS sensor fusion for precise positioning and attitude estimation. The integration architecture supports real-time tracking of target vehicles with high accuracy and robust health monitoring.

**Source Implementation**: 
- Primary sensor processing implemented in `AntennaTracker/sensors.cpp`
- Class definitions and structures in `AntennaTracker/Tracker.h`

## Sensor Integration Architecture

### Core Sensor Fusion System

The AntennaTracker integrates multiple sensor systems through a layered architecture that provides redundant positioning and attitude information for accurate target tracking.

```mermaid
graph TB
    subgraph "Physical Sensors"
        GPS[GPS Receiver<br/>Position & Velocity]
        IMU[Inertial Measurement Unit<br/>Accelerometer & Gyroscope]
        MAG[Magnetometer<br/>Compass Heading]
        BARO[Barometer<br/>Altitude Reference]
    end
    
    subgraph "Sensor Processing Layer"
        GPS_PROC[GPS Processing<br/>Ground Start Logic<br/>Position Validation]
        COMPASS_PROC[Compass Processing<br/>Heading Calculation<br/>Declination Correction]
        AHRS_PROC[AHRS Processing<br/>Attitude Estimation<br/>Sensor Fusion]
        ALT_PROC[Altitude Processing<br/>Barometric Altitude<br/>GPS Altitude Fusion]
    end
    
    subgraph "State Estimation"
        POS_EST[Position Estimation<br/>Lat/Lon/Alt Fusion]
        ATT_EST[Attitude Estimation<br/>Roll/Pitch/Yaw]
        VEL_EST[Velocity Estimation<br/>Ground Speed Vector]
        HEALTH[Health Monitoring<br/>Sensor Validation]
    end
    
    subgraph "Navigation Output"
        BEARING[Target Bearing<br/>Azimuth Calculation]
        DISTANCE[Target Distance<br/>Range Calculation]
        ELEVATION[Target Elevation<br/>Pitch Angle]
        TRACKING[Tracking Control<br/>Servo Commands]
    end
    
    GPS --> GPS_PROC
    IMU --> AHRS_PROC
    MAG --> COMPASS_PROC
    BARO --> ALT_PROC
    
    GPS_PROC --> POS_EST
    COMPASS_PROC --> ATT_EST
    AHRS_PROC --> ATT_EST
    ALT_PROC --> POS_EST
    
    POS_EST --> HEALTH
    ATT_EST --> HEALTH
    VEL_EST --> HEALTH
    
    POS_EST --> BEARING
    POS_EST --> DISTANCE
    ATT_EST --> ELEVATION
    HEALTH --> TRACKING
    
    BEARING --> TRACKING
    DISTANCE --> TRACKING
    ELEVATION --> TRACKING
```

### GPS Integration and Ground Start Logic

The GPS system implements sophisticated initialization logic to ensure accurate position determination before enabling tracking operations.

```mermaid
sequenceDiagram
    participant SYS as System Startup
    participant GPS as GPS Module
    participant PROC as GPS Processor
    participant HOME as Home Position
    participant TRACK as Tracking System
    
    Note over SYS,TRACK: GPS Ground Start Sequence
    
    SYS->>GPS: Initialize GPS receiver
    SYS->>PROC: Set ground_start_count = 5
    
    loop GPS Fix Acquisition
        GPS->>PROC: GPS update()
        PROC->>PROC: Check GPS status
        
        alt GPS_OK_FIX_3D Available
            PROC->>PROC: ground_start_count--
            
            alt Count > 1
                Note over PROC: Waiting for GPS stabilization
            else Count == 1
                alt current_loc invalid (0,0)
                    PROC->>PROC: Reset count = 5
                    Note over PROC: Position still invalid, restart
                else GPS Position Valid
                    PROC->>HOME: Set home position
                    PROC->>PROC: ground_start_count = 0
                    Note over PROC: GPS initialization complete
                    PROC->>TRACK: Enable tracking system
                end
            end
        else GPS Fix Not Available
            Note over PROC: Waiting for GPS fix
        end
    end
```

## Sensor Update Rates and Timing

### Update Frequency Specifications

The sensor system operates at multiple update rates optimized for tracking performance and computational efficiency:

| Sensor System | Update Rate | Implementation | Purpose |
|---------------|-------------|----------------|---------|
| **GPS Receiver** | 5-10Hz | `update_GPS()` called in main loop | Position and velocity updates |
| **Compass/Magnetometer** | 50Hz | `update_compass()` @ 50Hz scheduler | Heading reference for tracking |
| **AHRS System** | 50Hz | `update_ahrs()` @ 50Hz scheduler | Attitude estimation and fusion |
| **Position Estimation** | 50Hz | Triggered by sensor updates | Target bearing and distance |
| **Servo Control** | 50Hz | Tracking update loop | Antenna positioning commands |

### Timing Requirements and Constraints

```mermaid
gantt
    title Sensor Update Timing (20ms Cycle @ 50Hz)
    dateFormat X
    axisFormat %L ms
    
    section Main Loop
    GPS Update          :0, 2
    Compass Update      :2, 4
    AHRS Update         :4, 8
    Position Calc       :8, 12
    Tracking Update     :12, 16
    Servo Output        :16, 18
    Loop Overhead       :18, 20
```

## Sensor Health Monitoring and Validation

### GPS Health Monitoring

The GPS system implements comprehensive health checks and validation logic:

**GPS Status Validation:**
```cpp
/**
 * @brief GPS status validation for tracking operations
 * 
 * @details Monitors GPS receiver health and position accuracy
 *          ensuring reliable position data for antenna tracking.
 *          Implements GPS_OK_FIX_3D threshold for navigation.
 * 
 * @return GPS_OK_FIX_3D or higher for valid tracking operation
 * 
 * @note Ground start requires 5 consecutive good fixes
 * @warning Invalid GPS prevents accurate target tracking
 */
```

| GPS Status Level | Numeric Value | Tracking Capability | Health Status |
|-----------------|---------------|-------------------|---------------|
| **NO_GPS** | 0 | Disabled | Critical - No receiver |
| **NO_FIX** | 1 | Disabled | Error - No satellite lock |
| **GPS_OK_FIX_2D** | 2 | Limited | Warning - Altitude invalid |
| **GPS_OK_FIX_3D** | 3 | Enabled | Good - Full navigation |
| **GPS_OK_FIX_3D_DGPS** | 4 | Optimal | Excellent - DGPS correction |

### Sensor Health State Machine

```mermaid
stateDiagram-v2
    [*] --> Initializing: System Startup
    
    Initializing --> GPS_Init: Begin GPS Ground Start
    GPS_Init --> Waiting_Fix: Monitor GPS Status
    
    Waiting_Fix --> Counting_Fixes: GPS_OK_FIX_3D Acquired
    Waiting_Fix --> GPS_Failed: No Fix Timeout
    
    Counting_Fixes --> Position_Valid: 5 Good Fixes Complete
    Counting_Fixes --> Waiting_Fix: Fix Lost
    Counting_Fixes --> Reset_Count: Invalid Position (0,0)
    
    Reset_Count --> Counting_Fixes: Continue Validation
    
    Position_Valid --> Healthy: All Sensors Valid
    Position_Valid --> Degraded: Partial Sensor Loss
    
    Healthy --> Degraded: Sensor Quality Drop
    Healthy --> GPS_Failed: GPS Signal Loss
    
    Degraded --> Healthy: Sensors Recovered
    Degraded --> GPS_Failed: Critical Sensor Loss
    
    GPS_Failed --> Waiting_Fix: GPS Recovery
    
    note right of Position_Valid
        Home position set
        Tracking enabled
        5-fix validation complete
    end note
    
    note right of Healthy
        All sensors operational
        Full tracking accuracy
        Normal operation mode
    end note
```

## Sensor Calibration Procedures

### Compass Calibration Workflow

The magnetometer requires calibration to account for local magnetic declination and hard/soft iron effects:

```mermaid
flowchart TD
    A[Start Compass Calibration] --> B[Clear Existing Offsets]
    B --> C[Begin Sample Collection]
    C --> D[Rotate Tracker 360° Slowly]
    D --> E[Collect Magnetometer Data]
    E --> F{Sufficient Samples?}
    F -->|No| D
    F -->|Yes| G[Calculate Hard Iron Offsets]
    G --> H[Calculate Soft Iron Matrix]
    H --> I[Validate Calibration Quality]
    I --> J{Calibration Acceptable?}
    J -->|No| K[Display Error Message]
    J -->|Yes| L[Store Calibration Parameters]
    K --> C
    L --> M[Calibration Complete]
    
    subgraph "Calibration Parameters"
        N[@Param COMPASS_OFS_X<br/>Hard iron X offset]
        O[@Param COMPASS_OFS_Y<br/>Hard iron Y offset] 
        P[@Param COMPASS_OFS_Z<br/>Hard iron Z offset]
        Q[@Param COMPASS_DIA_X<br/>Soft iron X diagonal]
        R[@Param COMPASS_DIA_Y<br/>Soft iron Y diagonal]
        S[@Param COMPASS_DIA_Z<br/>Soft iron Z diagonal]
    end
    
    L --> N
    L --> O
    L --> P
    L --> Q
    L --> R
    L --> S
    
    style A fill:#e1f5fe
    style M fill:#e8f5e8
    style K fill:#ffebee
```

### AHRS Calibration and Sensor Fusion

The Attitude and Heading Reference System combines multiple sensors for accurate attitude estimation:

**AHRS Sensor Fusion Algorithm:**
```cpp
/**
 * @brief AHRS sensor fusion for attitude estimation
 * 
 * @details Combines accelerometer, gyroscope, and magnetometer data
 *          to provide accurate roll, pitch, and yaw estimation for
 *          antenna tracker positioning and target tracking.
 * 
 * @param[in] accel_data    Accelerometer measurements (m/s²)
 * @param[in] gyro_data     Gyroscope measurements (rad/s)
 * @param[in] mag_data      Magnetometer measurements (Gauss)
 * 
 * @return Attitude quaternion with roll/pitch/yaw estimates
 * 
 * @note Update rate: 50Hz for optimal tracking performance
 * @warning Sensor calibration required for accurate results
 */
```

## Sensor Configuration Parameters

### GPS Configuration Parameters

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **GPS_TYPE** | INT8 | 1 | 0-20 | GPS receiver type selection |
| **GPS_GNSS_MODE** | INT8 | 0 | 0-7 | GNSS constellation configuration |
| **GPS_MIN_DGPS** | INT8 | 100 | 0-255 | Minimum differential GPS accuracy |
| **GPS_SBAS_MODE** | INT8 | 2 | 0-6 | SBAS satellite selection mode |
| **GPS_MIN_ELEV** | INT8 | -100 | -90-90 | Minimum satellite elevation angle |

### Compass Configuration Parameters

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **COMPASS_ORIENT** | INT8 | 0 | 0-47 | Compass orientation matrix |
| **COMPASS_AUTODEC** | INT8 | 1 | 0-1 | Automatic declination calculation |
| **COMPASS_DEC** | FLOAT | 0.0 | ±180° | Manual magnetic declination |
| **COMPASS_LEARN** | INT8 | 1 | 0-3 | Compass offset learning mode |
| **COMPASS_USE** | INT8 | 1 | 0-1 | Enable/disable compass usage |

### AHRS Configuration Parameters

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **AHRS_ORIENTATION** | INT8 | 0 | 0-47 | AHRS reference frame orientation |
| **AHRS_GPS_GAIN** | FLOAT | 1.0 | 0.0-1.0 | GPS velocity influence on AHRS |
| **AHRS_GPS_USE** | INT8 | 1 | 0-1 | Enable GPS aiding for AHRS |
| **AHRS_WIND_MAX** | INT8 | 0 | 0-127 | Maximum wind estimate (m/s) |
| **AHRS_TRIM_X** | FLOAT | 0.0 | ±0.4 rad | AHRS roll trim adjustment |
| **AHRS_TRIM_Y** | FLOAT | 0.0 | ±0.4 rad | AHRS pitch trim adjustment |

## Data Validation and Error Handling

### Position Validation Logic

The system implements multi-layer validation to ensure position data integrity:

```mermaid
flowchart TD
    A[GPS Position Update] --> B{GPS Status Check}
    B -->|< GPS_OK_FIX_3D| C[Reject Position Data]
    B -->|≥ GPS_OK_FIX_3D| D[Validate Coordinates]
    
    D --> E{Position Sanity Check}
    E -->|Invalid (0,0)| F[Reset Ground Start Count]
    E -->|Valid Coordinates| G[Check Position Change]
    
    G --> H{Reasonable Movement?}
    H -->|Excessive Jump| I[Position Jump Warning]
    H -->|Normal Movement| J[Accept Position Update]
    
    I --> K[Log Error Event]
    K --> L[Use Previous Position]
    
    J --> M[Update Current Location]
    M --> N[Calculate Tracking Vectors]
    
    C --> O[Maintain Previous State]
    F --> P[Continue GPS Initialization]
    L --> Q[Tracking with Degraded Accuracy]
    
    style C fill:#ffebee
    style I fill:#fff3e0
    style J fill:#e8f5e8
    style M fill:#e8f5e8
```

### Sensor Error Recovery

| Error Condition | Detection Method | Recovery Action | Monitoring |
|----------------|------------------|----------------|------------|
| **GPS Signal Loss** | Message timeout | Maintain last position | GPS status flags |
| **Compass Interference** | Magnetic field anomaly | Switch to GPS heading | Compass health monitor |
| **AHRS Divergence** | Attitude estimate error | Reset AHRS filter | EKF health indicators |
| **Position Jump** | Coordinate validation | Ignore erratic reading | Position change limits |

## Integration Examples

### Basic Sensor Integration

```cpp
/**
 * @brief Example sensor integration initialization
 * 
 * @details Demonstrates proper initialization sequence for GPS,
 *          compass, and AHRS systems in AntennaTracker application.
 */
void Tracker::init_sensors(void)
{
    // Initialize GPS receiver
    gps.init(hal.console);
    
    // Initialize compass with auto-declination
    compass.init();
    compass.set_declination(radians(g.compass_dec));
    
    // Initialize AHRS with sensor references
    ahrs.set_compass(&compass);
    ahrs.set_gps(&gps);
    ahrs.set_barometer(&barometer);
    
    // Set initial sensor health monitoring
    ground_start_count = 5;  // GPS stabilization counter
    
    gcs().send_text(MAV_SEVERITY_INFO, "Sensors initialized");
}
```

### Sensor Update Loop Integration  

```cpp
/**
 * @brief Main sensor update loop for tracking operations
 * 
 * @details Coordinates sensor updates at 50Hz for optimal tracking
 *          performance with proper error handling and validation.
 */
void Tracker::update_sensors_50hz(void)
{
    // Update GPS with ground start validation
    update_GPS();
    
    // Update compass for heading reference
    update_compass();
    
    // Update AHRS for attitude estimation
    update_ahrs();
    
    // Calculate tracking vectors if GPS valid
    if (gps.status() >= AP_GPS::GPS_OK_FIX_3D && ground_start_count == 0) {
        update_tracking();
    }
    
    // Log sensor health status
    if (should_log(MASK_LOG_GPS)) {
        Log_Write_GPS();
    }
}
```

## Performance Characteristics

### Sensor Accuracy Specifications

| Sensor Type | Typical Accuracy | Update Rate | Resolution | Range |
|-------------|------------------|-------------|------------|-------|
| **GPS Position** | ±2.5m CEP | 5-10Hz | 0.01° | Global |
| **GPS Velocity** | ±0.1m/s | 5-10Hz | 0.01m/s | ±500m/s |
| **Compass Heading** | ±2° RMS | 50Hz | 0.1° | 0-360° |
| **AHRS Attitude** | ±1° RMS | 50Hz | 0.01° | ±180° |
| **Barometric Altitude** | ±1m RMS | 25Hz | 0.1m | 0-40km |

### System Integration Performance

```mermaid
graph LR
    subgraph "Performance Metrics"
        A[Sensor Latency<br/>≤20ms end-to-end]
        B[Update Jitter<br/>≤2ms variation]
        C[Tracking Accuracy<br/>±0.5° pointing]
        D[Power Consumption<br/>≤2W total sensors]
    end
    
    subgraph "Optimization Strategies"
        E[Interrupt-Driven Updates<br/>Minimize polling overhead]
        F[Sensor Fusion Filter<br/>Kalman filter implementation]
        G[Error State Monitoring<br/>Proactive fault detection]
        H[Dynamic Rate Control<br/>Adaptive update frequencies]
    end
    
    A --> E
    B --> F
    C --> G
    D --> H
    
    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style C fill:#e8f5e8
    style D fill:#fff3e0
```

## Troubleshooting and Diagnostics

### Common Integration Issues

| Issue | Symptoms | Diagnosis | Resolution |
|-------|----------|-----------|------------|
| **GPS Not Acquiring Fix** | ground_start_count remains >0 | Check antenna, sky view | Relocate antenna, check connections |
| **Compass Calibration Poor** | Erratic heading readings | High compass offsets | Recalibrate compass, check interference |
| **AHRS Drift** | Attitude estimates diverge | EKF health warnings | Check sensor mounting, recalibrate |
| **Tracking Inaccuracy** | Target pointing errors | Position/attitude mismatch | Validate sensor alignment and calibration |

### Diagnostic Tools and Monitoring

**Real-time Monitoring:**
- MAVLink telemetry streams for sensor health
- Mission Planner sensor status displays
- On-board LED status indicators
- Serial console diagnostic messages

**Log Analysis:**
- GPS fix quality and HDOP trends
- Compass field strength and consistency
- AHRS filter innovation monitoring
- Position accuracy and tracking errors

This comprehensive sensor integration documentation provides the foundation for understanding, implementing, and maintaining the AntennaTracker's sensor systems. The architecture ensures reliable target tracking through robust sensor fusion, comprehensive health monitoring, and systematic calibration procedures.

---

**References:**
- Source: `AntennaTracker/sensors.cpp` - Core sensor processing implementation
- Source: `AntennaTracker/Tracker.h` - System architecture and data structures
- ArduPilot GPS Library Documentation - GPS receiver integration standards
- ArduPilot Compass Library Documentation - Magnetometer calibration procedures
- ArduPilot AHRS Documentation - Attitude estimation and sensor fusion algorithms