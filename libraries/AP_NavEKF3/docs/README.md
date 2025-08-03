# AP_NavEKF3 Library

## Overview

The AP_NavEKF3 library provides ArduPilot's most advanced Extended Kalman Filter (EKF) for navigation state estimation, implementing a sophisticated 24-state filter that fuses data from multiple sensors to provide accurate position, velocity, and attitude estimates for autonomous vehicle control. Based on the mathematical derivation from the PX4 project and converted from MATLAB to C++ by Paul Riseborough, this filter represents the state-of-the-art in open-source autonomous vehicle navigation.

**Key Capabilities:**
- **24-State EKF Architecture**: Comprehensive state estimation including quaternion attitude, velocity, position, IMU biases, wind velocity, and magnetic field states
- **Multi-Sensor Fusion**: Integrates IMU, GPS, magnetometer, barometer, airspeed, optical flow, rangefinder, and visual odometry sensors
- **Multi-Core Operation**: Supports multiple simultaneous EKF instances with automatic lane switching for enhanced reliability
- **Advanced Features**: Includes GPS-denied operation, terrain following, visual odometry integration, and emergency yaw estimation (EKF-GSF)
- **Safety-Critical Design**: Implements comprehensive fault detection, innovation monitoring, and automatic failover mechanisms essential for preventing flyaways and maintaining vehicle stability

The EKF3 serves as ArduPilot's primary navigation filter, providing the fundamental position, velocity, and attitude estimates that enable autonomous flight across all supported vehicle types including multirotors, fixed-wing aircraft, helicopters, ground rovers, boats, and submarines.

## Architecture

The AP_NavEKF3 system implements a hierarchical frontend-backend architecture with multi-instance capability for enhanced reliability:

```mermaid
classDiagram
    class NavEKF3 {
        +uint8_t num_cores
        +uint8_t primary
        +NavEKF3_core* core
        +InitialiseFilter() bool
        +UpdateFilter() void
        +healthy() bool
        +getPosNE(Vector2p&) bool
        +getVelNED(Vector3f&) void
        +switchLane(uint8_t) void
    }
    
    class NavEKF3_core {
        +state_elements stateStruct
        +Matrix24 P
        +uint8_t core_index
        +uint8_t imu_index
        +setup_core() bool
        +UpdateFilter(bool) void
        +healthy() bool
        +FuseVelPosNED() void
        +FuseMagnetometer() void
        +controlFilterModes() void
    }
    
    class state_elements {
        +QuaternionF quat [0-3]
        +Vector3F velocity [4-6]
        +Vector3F position [7-9]
        +Vector3F gyro_bias [10-12]
        +Vector3F accel_bias [13-15]
        +Vector3F earth_magfield [16-18]
        +Vector3F body_magfield [19-21]
        +Vector2F wind_vel [22-23]
    }
    
    class EKFGSF_yaw {
        +Update() void
        +getYawData() bool
        +getYaw() float
        +getYawVariance() float
    }
    
    class AP_NavEKF_Source {
        +SourceXY posxy_source
        +SourceZ posz_source
        +SourceYaw yaw_source
        +configuredToUseGPSForPosXY() bool
    }
    
    NavEKF3 ||--o{ NavEKF3_core : manages
    NavEKF3_core ||--|| state_elements : contains
    NavEKF3_core ||--o| EKFGSF_yaw : uses
    NavEKF3 ||--|| AP_NavEKF_Source : controls
    
    note for state_elements "24-State Vector:\n• Quaternion (4 states)\n• Velocity NED (3 states)\n• Position NED (3 states)\n• Gyro bias (3 states)\n• Accel bias (3 states)\n• Earth magnetic field (3 states)\n• Body magnetic field (3 states)\n• Wind velocity NE (2 states)\n• Total: 24 states"
```

### Data Flow Architecture

```mermaid
graph TB
    subgraph "Sensor Inputs"
        IMU[IMU Sensors<br/>8kHz]
        GPS[GPS Receiver<br/>5-10Hz]
        MAG[Magnetometer<br/>75Hz]
        BARO[Barometer<br/>50Hz]
        FLOW[Optical Flow<br/>20Hz]
        RF[Rangefinder<br/>20Hz]
        ARSP[Airspeed<br/>50Hz]
    end
    
    subgraph "AP_NavEKF3 Frontend"
        FRONT[NavEKF3 Manager]
        SOURCE[Source Selection]
        SWITCH[Lane Switching]
    end
    
    subgraph "Multi-Core Backend"
        CORE1[NavEKF3_core #1<br/>Primary IMU]
        CORE2[NavEKF3_core #2<br/>Secondary IMU]
        CORE3[NavEKF3_core #3<br/>Tertiary IMU]
        GSF[EKFGSF Yaw Estimator]
    end
    
    subgraph "State Estimation Process"
        PRED[Prediction Step<br/>Quaternion Integration<br/>Covariance Propagation]
        FUSE[Sensor Fusion<br/>Innovation Calculation<br/>Kalman Update]
        CHECK[Health Monitoring<br/>Innovation Testing<br/>Fault Detection]
    end
    
    subgraph "Navigation Outputs"
        ATT[Attitude Quaternion]
        VEL[Velocity NED]
        POS[Position NED]
        BIAS[IMU Biases]
        WIND[Wind Estimate]
        MAG_EST[Magnetic Field]
    end
    
    IMU --> FRONT
    GPS --> FRONT
    MAG --> FRONT
    BARO --> FRONT
    FLOW --> FRONT
    RF --> FRONT
    ARSP --> FRONT
    
    FRONT --> SOURCE
    SOURCE --> CORE1
    SOURCE --> CORE2
    SOURCE --> CORE3
    FRONT --> SWITCH
    
    CORE1 --> PRED
    CORE2 --> PRED
    CORE3 --> PRED
    CORE1 --> GSF
    
    PRED --> FUSE
    FUSE --> CHECK
    CHECK --> SWITCH
    
    FUSE --> ATT
    FUSE --> VEL
    FUSE --> POS
    FUSE --> BIAS
    FUSE --> WIND
    FUSE --> MAG_EST
    
    SWITCH --> FRONT
```

## Key Components

### Frontend Management (NavEKF3)
- **Multi-Core Orchestration**: Manages up to 3 simultaneous EKF cores running on different IMU sensors for redundancy
- **Primary Core Selection**: Automatically selects the healthiest core based on innovation consistency and error metrics
- **Lane Switching**: Provides seamless switching between cores when the primary core becomes unhealthy
- **Source Management**: Controls sensor source selection and configuration across all cores
- **Parameter Management**: Handles the extensive set of tuning parameters (50+ parameters) for filter configuration

### Core Filter Implementation (NavEKF3_core)
- **24-State Extended Kalman Filter**: Implements the complete prediction and update cycle for all 24 states
- **Sensor Fusion Engine**: Handles measurement updates from all supported sensor types with proper delay compensation
- **Innovation Monitoring**: Continuously monitors measurement innovations for fault detection and health assessment
- **Covariance Management**: Maintains and updates the 24x24 state covariance matrix with numerical stability controls
- **Buffer Management**: Implements sophisticated buffering systems for handling sensor delays and time alignment

### Emergency Yaw Estimation (EKFGSF_yaw)
- **GPS-based Yaw Recovery**: Provides backup yaw estimation using GPS velocity when magnetometer fails
- **Multiple Model Approach**: Runs multiple yaw hypotheses and selects the most consistent estimate
- **Emergency Reset Capability**: Enables automatic yaw reset during magnetometer failures or GPS-denied recovery
- **Innovation-based Selection**: Uses velocity innovation consistency to validate yaw estimates

### Sensor Integration Framework
- **Multi-Protocol Support**: Handles diverse sensor interfaces and data formats with standardized internal representation
- **Delay Compensation**: Implements comprehensive buffering to handle varying sensor delays (up to 250ms)
- **Quality Assessment**: Continuously evaluates sensor quality and automatically switches to backup sensors
- **Calibration Integration**: Incorporates sensor calibration data and bias estimation for improved accuracy

## Integration Guide

### Basic EKF3 Initialization

```cpp
// Enable EKF3 in your vehicle setup
void setup() {
    // EKF3 is typically enabled through parameters:
    // EK3_ENABLE = 1 (Enable EKF3)
    // AHRS_EKF_TYPE = 3 (Use EKF3 for AHRS)
    
    // Initialize the navigation system
    if (!NavEKF3.InitialiseFilter()) {
        // Handle initialization failure
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF3 initialization failed");
    }
}
```

### Core Update Integration

```cpp
// Main flight control loop integration
void main_loop() {
    // Update IMU data first
    ins.update();
    
    // Update EKF3 with new IMU data
    NavEKF3.UpdateFilter();
    
    // Check EKF health before using estimates
    if (NavEKF3.healthy()) {
        // Get navigation estimates for flight control
        Vector3f velocity_ned;
        NavEKF3.getVelNED(velocity_ned);
        
        Vector2p position_ne;
        if (NavEKF3.getPosNE(position_ne)) {
            // Use position estimate for navigation
        }
        
        // Get attitude quaternion for control
        Quaternion attitude_quat;
        NavEKF3.getQuaternion(attitude_quat);
    } else {
        // Implement fallback navigation or failsafe
        handle_ekf_failure();
    }
}
```

### Multi-Sensor Integration

```cpp
// Example of integrating optical flow sensor
void update_optical_flow() {
    if (optflow.healthy()) {
        Vector2f flow_rate;
        Vector2f body_rate;
        uint32_t timestamp_ms;
        
        if (optflow.get_reading(flow_rate, body_rate, timestamp_ms)) {
            // Write optical flow data to EKF3
            NavEKF3.writeOptFlowMeas(
                optflow.quality(),    // Flow quality (0-255)
                flow_rate,           // Flow rates in rad/sec
                body_rate,           // Body rotation rates
                timestamp_ms,        // Measurement timestamp
                optflow_offset,      // Sensor position offset
                0.0f                // Height override for rovers
            );
        }
    }
}
```

### Adding Custom Sensor Integration

To integrate a new sensor type with EKF3:

1. **Create Measurement Structure**: Define a new `xxx_elements` structure in the core header
2. **Add Buffer Management**: Initialize measurement buffers in `setup_core()`
3. **Implement Write Function**: Add a `writeXxxData()` function to queue measurements
4. **Create Fusion Function**: Implement `FuseXxx()` function for Kalman update
5. **Add Selection Logic**: Implement `SelectXxxFusion()` for timing control
6. **Update Filter Loop**: Integrate fusion calls in the main update cycle

## Configuration Parameters

### Essential Parameters

| Parameter | Description | Default | Range | Vehicle-Specific |
|-----------|-------------|---------|-------|------------------|
| **EK3_ENABLE** | Enable EKF3 filter | 1 | 0-1 | All |
| **EK3_IMU_MASK** | Bitmask of IMUs to use | 3 | 1-7 | All |
| **EK3_PRIMARY** | Primary EKF instance | 0 | 0-2 | All |
| **EK3_GPS_TYPE** | GPS source selection | 0 | 0-3 | All |
| **EK3_ALT_SOURCE** | Altitude data source | 0 | 0-3 | All |

### Measurement Noise Tuning

| Parameter | Description | Copter | Plane | Rover | Units |
|-----------|-------------|--------|-------|-------|-------|
| **EK3_VELNE_M_NSE** | GPS horizontal velocity noise | 0.3 | 0.5 | 0.5 | m/s |
| **EK3_VELD_M_NSE** | GPS vertical velocity noise | 0.5 | 0.7 | 0.7 | m/s |
| **EK3_POSNE_M_NSE** | GPS horizontal position noise | 0.5 | 0.5 | 0.5 | m |
| **EK3_ALT_M_NSE** | Barometer altitude noise | 2.0 | 3.0 | 2.0 | m |
| **EK3_MAG_M_NSE** | Magnetometer measurement noise | 0.05 | 0.05 | 0.05 | Gauss |

### Process Noise Tuning

| Parameter | Description | Default | Purpose |
|-----------|-------------|---------|---------|
| **EK3_GYRO_P_NSE** | Gyro process noise | 1.5E-02 | Controls gyro bias learning rate |
| **EK3_ACC_P_NSE** | Accelerometer process noise | 3.5E-01 | Controls accel bias learning rate |
| **EK3_GBIAS_P_NSE** | Gyro bias process noise | 1.0E-03 | Rate of gyro bias change |
| **EK3_WIND_P_NSE** | Wind process noise | 0.1-0.2 | Wind state learning aggressiveness |
| **EK3_MAGB_P_NSE** | Mag body field process noise | 1.0E-04 | Body magnetic field learning |
| **EK3_MAGE_P_NSE** | Mag earth field process noise | 1.0E-03 | Earth magnetic field learning |

### Innovation Gate Settings

| Parameter | Description | Default | Effect |
|-----------|-------------|---------|--------|
| **EK3_VEL_I_GATE** | GPS velocity innovation gate | 500 | Velocity measurement acceptance threshold |
| **EK3_POS_I_GATE** | GPS position innovation gate | 500 | Position measurement acceptance threshold |
| **EK3_HGT_I_GATE** | Height innovation gate | 500 | Altitude measurement acceptance threshold |
| **EK3_MAG_I_GATE** | Magnetometer innovation gate | 300 | Compass measurement acceptance threshold |
| **EK3_TAS_I_GATE** | Airspeed innovation gate | 400 | Airspeed measurement acceptance threshold |

### Advanced Configuration Options

| Parameter | Description | Purpose |
|-----------|-------------|---------|
| **EK3_AFFINITY** | Sensor affinity mask | Forces specific sensors to specific cores |
| **EK3_ERR_THRESH** | Lane switch error threshold | Controls sensitivity of lane switching |
| **EK3_MAG_CAL** | Magnetometer calibration mode | Controls in-flight compass calibration |
| **EK3_GLITCH_RAD** | GPS glitch radius | Maximum GPS position jump acceptance |
| **EK3_GSF_RUN_MASK** | EKF-GSF yaw estimator mask | Enables emergency yaw estimation |
| **EK3_OPTIONS** | Bitmask of advanced options | Enables special operating modes |

## Safety-Critical Documentation

### Critical Warning: Navigation System Integrity

**⚠️ SAFETY WARNING**: The AP_NavEKF3 system is a safety-critical component that directly affects vehicle navigation and autonomous flight capability. Improper configuration or failure of this system can result in loss of navigation accuracy, unexpected vehicle behavior, flyaways, crashes, and potential injury or property damage.

### Essential Safety Considerations

1. **Pre-Flight Validation**: Always verify EKF health status using the `healthy()` function before enabling autonomous modes
2. **Innovation Monitoring**: Monitor innovation test ratios through telemetry - values consistently above 1.0 indicate measurement problems
3. **Multi-Core Redundancy**: Configure multiple IMU sources (EK3_IMU_MASK) for critical applications to enable automatic failover
4. **Failsafe Integration**: Ensure EKF unhealthy conditions trigger appropriate vehicle failsafe responses
5. **Parameter Validation**: Improper noise or gate settings can cause filter divergence - always test parameter changes thoroughly

### Fault Detection and Recovery

The EKF3 implements multiple layers of fault detection:

```cpp
// Check comprehensive EKF health
if (!NavEKF3.healthy()) {
    // Check specific fault conditions
    uint16_t faults;
    NavEKF3.getFilterFaults(faults);
    
    if (faults & (1<<0)) { // Quaternion NaN
        // Critical attitude failure - immediate action required
        trigger_emergency_failsafe();
    }
    
    if (faults & (1<<7)) { // Filter not initialized
        // Attempt re-initialization or switch to backup navigation
        attempt_ekf_recovery();
    }
}
```

### Critical Parameter Ranges

**⚠️ DO NOT** modify these parameters without thorough understanding and testing:

- **Innovation Gates (xxx_I_GATE)**: Values below 100 may cause valid measurements to be rejected
- **Process Noise (xxx_P_NSE)**: Values too low prevent adaptation, too high cause instability  
- **Measurement Noise (xxx_M_NSE)**: Must match actual sensor performance to prevent filter divergence

### Emergency Procedures

1. **EKF Failure Detection**: Monitor `filterStatus` flags for divergence indicators
2. **Automatic Lane Switching**: EKF3 will automatically switch between cores when available
3. **Manual Lane Switch**: Use `switchLane()` function for forced core changes during troubleshooting
4. **EKF-GSF Recovery**: Emergency yaw estimation activates automatically during magnetometer failures
5. **Reset Capabilities**: Various reset functions available for recovery from temporary failures

## Testing and Validation

### Hardware-in-the-Loop (HIL) Testing

```bash
# SITL testing with sensor failures
sim_vehicle.py -v ArduCopter --console --map --aircraft test_ekf3
param set EK3_ENABLE 1
param set AHRS_EKF_TYPE 3

# Test sensor failure scenarios
param set SIM_GPS_DISABLE 1    # GPS failure test
param set SIM_MAG_DISABLE 1    # Magnetometer failure test
param set SIM_BARO_DISABLE 1   # Barometer failure test
```

### Innovation Monitoring

Monitor EKF performance through MAVLink telemetry:

- **EKF_STATUS_REPORT**: Comprehensive health and status information
- **VIBRATION**: IMU vibration levels affecting EKF performance  
- **GPS_RAW_INT**: GPS quality metrics for EKF input validation
- **SCALED_IMU**: IMU data quality and calibration status

### Parameter Tuning Validation

1. **Flight Test Protocol**: Always conduct controlled flight tests when changing parameters
2. **Log Analysis**: Use Mission Planner or MAVExplorer to analyze EKF performance logs
3. **Innovation Analysis**: Monitor innovation test ratios in post-flight analysis
4. **Performance Metrics**: Validate position accuracy and attitude stability

### Common Configuration Issues

| Symptom | Likely Cause | Solution |
|---------|--------------|----------|
| Frequent lane switching | Poor IMU quality or mounting | Check vibration, balance, mounting |
| GPS position glitches accepted | EK3_GLITCH_RAD too high | Reduce glitch radius parameter |
| Slow convergence | Noise parameters too conservative | Increase process noise carefully |
| Filter divergence | Noise parameters too aggressive | Reduce process noise, increase measurement noise |
| Poor altitude performance | Wrong altitude source | Check EK3_ALT_SOURCE configuration |

## Advanced Features

### External Navigation Integration

EKF3 supports advanced navigation sensors for GPS-denied operation:

```cpp
// Visual odometry integration
void update_visual_odometry() {
    if (visual_odometry.healthy()) {
        Vector3f delta_pos, delta_angle;
        float delta_time;
        uint32_t timestamp_ms;
        
        if (visual_odometry.get_delta_pose(delta_pos, delta_angle, delta_time, timestamp_ms)) {
            NavEKF3.writeBodyFrameOdom(
                visual_odometry.quality(),  // Quality metric 0-100
                delta_pos,                  // Position change in body frame
                delta_angle,               // Angular change in body frame  
                delta_time,                // Time interval
                timestamp_ms,              // Measurement timestamp
                visual_odometry.delay_ms(), // Average delay
                vo_sensor_offset           // Sensor position offset
            );
        }
    }
}
```

### Wind Estimation

The EKF3 provides comprehensive wind estimation capabilities:

```cpp
// Retrieve wind estimate for flight control
Vector3f wind_ned;
if (NavEKF3.getWind(wind_ned)) {
    // wind_ned contains North, East, Down wind velocity
    float wind_speed = wind_ned.xy().length();
    float wind_direction = degrees(atan2f(wind_ned.y, wind_ned.x));
    
    // Use wind estimate for navigation and control
    apply_wind_compensation(wind_ned);
}
```

### Magnetic Field Learning

EKF3 continuously learns and adapts magnetic field parameters:

```cpp
// Monitor magnetic field learning status
Vector3f mag_earth, mag_body;
NavEKF3.getMagNED(mag_earth);  // Earth magnetic field estimate
NavEKF3.getMagXYZ(mag_body);   // Body magnetic field estimate

// Check for magnetic interference
bool using_compass = NavEKF3.use_compass();
if (!using_compass) {
    // EKF has detected magnetic interference
    // Consider switching to GPS yaw or other backup
    handle_compass_failure();
}
```

## Performance Optimization

### Computational Load Management

The EKF3 is designed for efficient operation on resource-constrained flight controllers:

- **Selective State Updates**: Only active states are processed to minimize computational load
- **Optimized Matrix Operations**: Uses efficient algorithms for covariance updates
- **Configurable Update Rates**: Allows tuning of computational load vs. performance
- **Memory Management**: Careful buffer sizing to balance capability with memory usage

### Multi-Threading Considerations

While EKF3 runs in the main flight control thread, several considerations apply:

- **Interrupt Priority**: IMU data collection has highest priority
- **Sensor Reading**: GPS and other sensors read in separate threads
- **Buffer Management**: Thread-safe queuing of sensor measurements
- **Output Consistency**: Atomic updates of navigation estimates

This comprehensive documentation provides the foundation for understanding, integrating, and maintaining the AP_NavEKF3 navigation system within the ArduPilot autopilot framework. The filter's sophisticated 24-state architecture and multi-sensor fusion capabilities make it one of the most advanced open-source navigation systems available for autonomous vehicles.

---

**Source Code References:**
- Header Interface: `libraries/AP_NavEKF3/AP_NavEKF3.h`
- Core Implementation: `libraries/AP_NavEKF3/AP_NavEKF3_core.h`
- Frontend Logic: `libraries/AP_NavEKF3/AP_NavEKF3.cpp`
- Core Algorithm: `libraries/AP_NavEKF3/AP_NavEKF3_core.cpp`

**Mathematical Foundation:**
- Based on 24-state EKF derivation from PX4 project
- Converted from MATLAB implementation by Paul Riseborough
- Implements industry-standard Extended Kalman Filter algorithms
- Optimized for real-time embedded execution on flight controllers