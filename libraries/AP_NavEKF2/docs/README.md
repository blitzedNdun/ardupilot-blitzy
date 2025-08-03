# AP_NavEKF2 Library

## Overview

The AP_NavEKF2 library provides ArduPilot's second-generation 24-state Extended Kalman Filter for inertial navigation and state estimation. As a core component of the ArduPilot navigation system, EKF2 fuses data from multiple sensors including IMU (gyroscopes and accelerometers), GPS, compass, barometer, optical flow, rangefinder, and external navigation systems to provide accurate estimates of vehicle position, velocity, attitude, and sensor biases.

EKF2 implements a sophisticated sensor fusion algorithm based on the mathematical derivation available at [InertialNav repository](https://github.com/priseborough/InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/GenerateNavFilterEquations.m), originally developed in MATLAB by Paul Riseborough and converted to C++ for real-time embedded implementation.

### Key Features

- **24-state Extended Kalman Filter** providing comprehensive state estimation
- **Multi-core architecture** with redundant EKF instances for enhanced reliability
- **Adaptive sensor fusion** supporting GPS, IMU, compass, barometer, optical flow, rangefinder, and external navigation
- **Vehicle-specific tuning** optimized for copters, planes, rovers, and other platform types
- **Real-time performance** with configurable update rates and CPU load management
- **Health monitoring and failsafe systems** with automatic core switching capabilities
- **EKF-GSF yaw estimator** providing backup yaw estimation independent of magnetometer data

### Business Value

AP_NavEKF2 enables precise autonomous navigation essential for commercial UAV operations, providing:
- **Navigation accuracy** within 1-2 meters for GPS-based positioning and centimeter-level precision with RTK
- **Sensor fault tolerance** through multi-sensor fusion and automatic sensor switching
- **Operational reliability** supporting 99.9% uptime requirements for commercial applications
- **Regulatory compliance** meeting navigation accuracy requirements for autonomous vehicle operations

## Architecture

The AP_NavEKF2 system employs a **frontend-backend architecture** where the NavEKF2 class serves as the public interface managing multiple NavEKF2_core instances that perform the actual sensor fusion computations.

### System Architecture

```mermaid
graph TB
    subgraph "ArduPilot Navigation System"
        AHRS[AP_AHRS<br/>Navigation Interface]
        EKF2[NavEKF2<br/>Frontend Manager]
        
        subgraph "EKF Core Instances"
            CORE0[NavEKF2_core 0<br/>Primary IMU 0]
            CORE1[NavEKF2_core 1<br/>Primary IMU 1]
            CORE2[NavEKF2_core 2<br/>Primary IMU 2]
        end
        
        subgraph "Sensor Inputs"
            IMU[IMU Data<br/>Gyro/Accel]
            GPS[GPS Position<br/>Velocity]
            MAG[Magnetometer<br/>Compass Data]
            BARO[Barometer<br/>Altitude]
            FLOW[Optical Flow<br/>Velocity]
            RNG[Rangefinder<br/>Height AGL]
            EXT[External Nav<br/>Vision/MOCAP]
        end
        
        subgraph "State Outputs"
            POS[Position Estimate<br/>NED Coordinates]
            VEL[Velocity Estimate<br/>Body/NED Frame]
            ATT[Attitude Estimate<br/>Quaternion/Euler]
            BIAS[Sensor Biases<br/>Gyro/Accel/Mag]
        end
    end
    
    AHRS <--> EKF2
    EKF2 --> CORE0
    EKF2 --> CORE1
    EKF2 --> CORE2
    
    IMU --> CORE0
    IMU --> CORE1
    IMU --> CORE2
    
    GPS --> EKF2
    MAG --> EKF2
    BARO --> EKF2
    FLOW --> EKF2
    RNG --> EKF2
    EXT --> EKF2
    
    CORE0 --> POS
    CORE1 --> VEL
    CORE2 --> ATT
    EKF2 --> BIAS
    
    style EKF2 fill:#e1f5fe
    style CORE0 fill:#f3e5f5
    style CORE1 fill:#f3e5f5
    style CORE2 fill:#f3e5f5
```

### Sensor Fusion Data Flow

```mermaid
flowchart TD
    subgraph "Sensor Acquisition"
        IMU_IN[IMU Data<br/>400-8000Hz]
        GPS_IN[GPS Data<br/>5-25Hz]
        MAG_IN[Compass Data<br/>75Hz]
        BARO_IN[Barometer<br/>50Hz]
        FLOW_IN[Optical Flow<br/>20Hz]
        RNG_IN[Rangefinder<br/>20Hz]
    end
    
    subgraph "EKF Prediction Step"
        PREDICT[State Prediction<br/>Using IMU Data]
        COV_PRED[Covariance<br/>Prediction]
        BIAS_PRED[Bias State<br/>Propagation]
    end
    
    subgraph "EKF Update Step"
        GPS_UPDATE[GPS Position<br/>Velocity Update]
        MAG_UPDATE[Magnetometer<br/>Heading Update]
        BARO_UPDATE[Barometer<br/>Altitude Update]
        FLOW_UPDATE[Optical Flow<br/>Velocity Update]
        RNG_UPDATE[Rangefinder<br/>Height Update]
    end
    
    subgraph "State Estimation"
        KALMAN[Kalman Gain<br/>Calculation]
        STATE_CORR[State Vector<br/>Correction]
        COV_UPDATE[Covariance<br/>Update]
    end
    
    subgraph "Output Processing"
        HEALTH[Health Monitoring<br/>Innovation Tests]
        PRIMARY[Primary Core<br/>Selection]
        OUTPUT[Navigation<br/>State Output]
    end
    
    IMU_IN --> PREDICT
    PREDICT --> COV_PRED
    COV_PRED --> BIAS_PRED
    
    GPS_IN --> GPS_UPDATE
    MAG_IN --> MAG_UPDATE
    BARO_IN --> BARO_UPDATE
    FLOW_IN --> FLOW_UPDATE
    RNG_IN --> RNG_UPDATE
    
    GPS_UPDATE --> KALMAN
    MAG_UPDATE --> KALMAN
    BARO_UPDATE --> KALMAN
    FLOW_UPDATE --> KALMAN
    RNG_UPDATE --> KALMAN
    
    KALMAN --> STATE_CORR
    STATE_CORR --> COV_UPDATE
    COV_UPDATE --> HEALTH
    
    HEALTH --> PRIMARY
    PRIMARY --> OUTPUT
    
    BIAS_PRED --> STATE_CORR
    
    style PREDICT fill:#e8f5e8
    style KALMAN fill:#fff3e0
    style HEALTH fill:#ffebee
```

### Multi-Core Redundancy Architecture

```mermaid
graph LR
    subgraph "Core Management System"
        subgraph "Health Monitoring"
            ERROR[Error Scoring<br/>Innovation Analysis]
            ALIGN[Alignment Status<br/>Tilt/Yaw Check]
            INNOV[Innovation Tests<br/>Consistency Check]
        end
        
        subgraph "Core Selection Logic"
            SCORE[Score Comparison<br/>0.67x Threshold]
            SWITCH[Core Switching<br/>Decision Logic]
            PRIMARY[Primary Core<br/>Selection]
        end
        
        subgraph "Redundant Cores"
            CORE_A[Core 0<br/>IMU 0]
            CORE_B[Core 1<br/>IMU 1] 
            CORE_C[Core 2<br/>IMU 2]
        end
    end
    
    CORE_A --> ERROR
    CORE_B --> ERROR
    CORE_C --> ERROR
    
    ERROR --> SCORE
    ALIGN --> SCORE
    INNOV --> SCORE
    
    SCORE --> SWITCH
    SWITCH --> PRIMARY
    
    PRIMARY --> OUTPUT[Navigation Output<br/>to AHRS System]
    
    style CORE_A fill:#e8f5e8
    style CORE_B fill:#e8f5e8
    style CORE_C fill:#e8f5e8
    style PRIMARY fill:#ffb74d
```

## Key Components

### NavEKF2 Frontend Class

**Purpose**: Public interface and multi-core management
**Location**: `libraries/AP_NavEKF2/AP_NavEKF2.h`, `libraries/AP_NavEKF2/AP_NavEKF2.cpp`

The NavEKF2 frontend provides the primary interface used by the AHRS system and manages multiple EKF core instances. Key responsibilities include:

- **Core Instance Management**: Dynamically allocates and initializes EKF cores based on available IMUs
- **Sensor Data Distribution**: Routes sensor measurements to appropriate core instances
- **Primary Core Selection**: Monitors core health and automatically switches between cores
- **Parameter Management**: Handles configuration parameters and tuning settings
- **External Interface**: Provides unified API for navigation state queries

**Key Methods**:
- `InitialiseFilter()`: Initializes multiple EKF cores based on IMU mask configuration
- `UpdateFilter()`: Orchestrates prediction and update cycles across all cores
- `getPosNE()`, `getPosD()`: Returns position estimates from primary core
- `getVelNED()`: Returns velocity estimates in North-East-Down frame
- `getEulerAngles()`: Returns attitude estimates as Euler angles

### NavEKF2_core Backend Class

**Purpose**: Core EKF implementation performing sensor fusion computations
**Location**: `libraries/AP_NavEKF2/AP_NavEKF2_core.h`, `libraries/AP_NavEKF2/AP_NavEKF2_core.cpp`

Each NavEKF2_core instance implements a complete 24-state Extended Kalman Filter bound to a specific IMU. Core responsibilities include:

- **State Prediction**: Propagates vehicle state using IMU measurements
- **Measurement Updates**: Incorporates GPS, compass, barometer, and other sensor data
- **Covariance Management**: Maintains state uncertainty estimates
- **Health Monitoring**: Performs innovation consistency tests and fault detection
- **Bias Estimation**: Estimates and corrects for sensor biases and scale factors

**State Vector Components** (24 states):
- **Quaternion** (4 states): Vehicle attitude representation
- **Velocity** (3 states): North, East, Down velocity components
- **Position** (3 states): North, East, Down position coordinates
- **Gyro Bias** (3 states): Gyroscope bias corrections
- **Accel Bias** (3 states): Accelerometer bias corrections
- **Earth Magnetic Field** (3 states): Local magnetic field vector
- **Body Magnetic Field** (3 states): Vehicle magnetic field biases
- **Wind Velocity** (2 states): North, East wind components

### EKF-GSF Yaw Estimator

**Purpose**: Independent yaw estimation providing backup heading information
**Location**: `libraries/AP_NavEKF/EKFGSF_yaw.h`

The EKF-GSF (EKF Gaussian Sum Filter) yaw estimator provides an independent source of heading information that doesn't rely on magnetometer data. This system runs multiple parallel filters with different yaw hypotheses and uses GPS velocity data to determine the most likely heading.

**Key Features**:
- **Magnetometer-Independent**: Provides yaw estimates using only IMU and GPS data
- **Gaussian Sum Filtering**: Runs multiple parallel filters with different yaw hypotheses
- **Automatic Reset Capability**: Can reset main EKF yaw when magnetic interference detected
- **Configurable Operation**: Controlled by `EK2_GSF_RUN_MASK`, `EK2_GSF_USE_MASK`, and `EK2_GSF_RST_MAX` parameters

### Sensor Fusion Framework

**GPS Integration**: Supports multiple GPS receiver types with configurable fusion modes:
- **3D Velocity + 2D Position**: Full GPS data fusion (default mode)
- **2D Velocity + 2D Position**: Excludes GPS vertical velocity
- **2D Position Only**: Position-only GPS fusion
- **No GPS**: Complete GPS inhibition for optical flow-only navigation

**Optical Flow Processing**: Integrates optical flow sensors for velocity estimation:
- **Flow Rate Processing**: Converts optical flow rates to body-frame velocities
- **Height Scaling**: Applies height-above-ground scaling to flow measurements
- **Quality Assessment**: Monitors flow sensor quality and applies appropriate gating
- **Terrain Integration**: Optional integration with terrain height estimation

**External Navigation Support**: Interfaces with external positioning systems:
- **Vision/Motion Capture**: Processes external position and attitude data
- **ROS Integration**: Supports ROS-based navigation systems via DDS
- **Custom Navigation**: Accommodates proprietary navigation solutions

## Integration Guide

### Basic Integration Steps

1. **System Configuration**
   ```cpp
   // Enable EKF2 in vehicle setup
   NavEKF2 ekf2;
   ekf2.set_enable(true);
   
   // Configure IMU mask for multi-core operation
   // Bit 0 = IMU 0, Bit 1 = IMU 1, etc.
   // Default: 3 (uses IMU 0 and IMU 1)
   ```

2. **AHRS Integration**
   ```cpp
   // EKF2 integrates with AHRS system
   // Set AHRS_EKF_TYPE = 2 to use EKF2 as primary estimator
   // EKF2 will be automatically used for navigation state
   ```

3. **Sensor Configuration**
   ```cpp
   // Configure GPS fusion mode
   // 0: 3D velocity + 2D position (default)
   // 1: 2D velocity + 2D position  
   // 2: 2D position only
   // 3: No GPS (optical flow navigation)
   EK2_GPS_TYPE.set(0);
   
   // Configure optical flow usage
   // 0: None, 1: Navigation, 2: Terrain
   EK2_FLOW_USE.set(1);
   ```

### Vehicle-Specific Integration

#### Multirotor Configuration
```cpp
// Optimized parameters for multirotor vehicles
// Lower GPS noise for precision hover
EK2_VELNE_M_NSE.set(0.3f);  // GPS horizontal velocity noise
EK2_POSNE_M_NSE.set(1.0f);  // GPS horizontal position noise
EK2_ALT_M_NSE.set(3.0f);    // Barometer altitude noise
EK2_MAG_CAL.set(3);         // In-flight magnetometer calibration
```

#### Fixed-Wing Configuration  
```cpp
// Optimized parameters for fixed-wing vehicles
// Higher GPS noise tolerance for dynamic flight
EK2_VELNE_M_NSE.set(0.5f);  // GPS horizontal velocity noise
EK2_POSNE_M_NSE.set(1.0f);  // GPS horizontal position noise
EK2_MAG_CAL.set(0);         // Disable in-flight mag calibration
EK2_FLOW_M_NSE.set(0.15f);  // Lower optical flow noise
```

#### Ground Vehicle Configuration
```cpp
// Optimized parameters for rovers and ground vehicles
// Account for wheel slip and terrain variations
EK2_VELNE_M_NSE.set(0.5f);  // Higher GPS velocity noise
EK2_VELD_M_NSE.set(0.7f);   // Higher vertical velocity noise
EK2_MAG_CAL.set(2);         // Limited magnetometer calibration
```

### Advanced Integration Features

#### External Navigation Integration
```cpp
// Configure external navigation system
void setup_external_nav() {
    // Write external position and attitude data
    Vector3f ext_pos(1.0f, 2.0f, -3.0f);  // NED position (m)
    Quaternion ext_quat;                   // Body to NED quaternion
    float pos_err = 0.1f;                  // Position error (m)
    float ang_err = 0.05f;                 // Angle error (rad)
    uint32_t timestamp_ms = AP_HAL::millis();
    uint16_t delay_ms = 50;                // System delay
    
    ekf2.writeExtNavData(ext_pos, ext_quat, pos_err, ang_err, 
                         timestamp_ms, delay_ms, 0);
}
```

#### Optical Flow Integration
```cpp
// Configure optical flow sensor
void setup_optical_flow() {
    uint8_t quality = 200;                 // Flow quality (0-255)
    Vector2f flow_rates(0.1f, -0.05f);    // Flow rates (rad/s)
    Vector2f gyro_rates(0.02f, 0.01f);    // Internal gyro rates
    uint32_t timestamp_ms = AP_HAL::millis();
    Vector3f pos_offset(0.0f, 0.0f, 0.05f); // Sensor position offset
    float height_override = 0.0f;          // Fixed height (rovers)
    
    ekf2.writeOptFlowMeas(quality, flow_rates, gyro_rates,
                          timestamp_ms, pos_offset, height_override);
}
```

### Health Monitoring Integration

```cpp
// Monitor EKF health status
void check_ekf_health() {
    if (!ekf2.healthy()) {
        // EKF primary core unhealthy - check specific faults
        uint16_t faults;
        ekf2.getFilterFaults(faults);
        
        if (faults & (1<<0)) {
            // Quaternions are NaN
            gcs().send_text(MAV_SEVERITY_WARNING, "EKF: Attitude NaN");
        }
        if (faults & (1<<1)) {
            // Velocities are NaN  
            gcs().send_text(MAV_SEVERITY_WARNING, "EKF: Velocity NaN");
        }
        if (faults & (1<<7)) {
            // Filter not initialized
            gcs().send_text(MAV_SEVERITY_WARNING, "EKF: Not initialized");
        }
    }
    
    // Check GPS status
    nav_gps_status gps_status;
    ekf2.getFilterGpsStatus(gps_status);
    
    // Check filter status
    nav_filter_status filter_status; 
    ekf2.getFilterStatus(filter_status);
    
    // Monitor innovation test results
    Vector3f vel_innov, pos_innov, mag_innov;
    float tas_innov, yaw_innov;
    if (ekf2.getInnovations(vel_innov, pos_innov, mag_innov, tas_innov, yaw_innov)) {
        // Check innovation magnitudes against thresholds
        if (vel_innov.length() > 2.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, "EKF: High velocity innovation");
        }
    }
}
```

## Configuration Parameters

### Core EKF Parameters

| Parameter | Description | Range | Default | Notes |
|-----------|-------------|-------|---------|-------|
| `EK2_ENABLE` | Enable EKF2 | 0-1 | 0 | Requires reboot to take effect |
| `EK2_GPS_TYPE` | GPS fusion mode | 0-3 | 0 | 0=3D vel+2D pos, 3=No GPS |
| `EK2_IMU_MASK` | IMU selection bitmask | 1-127 | 3 | Determines number of EKF cores |
| `EK2_CHECK_SCALE` | GPS accuracy threshold scaler | 50-200 | 100 | Percentage increase for GPS checks |

### Sensor Noise Parameters

| Parameter | Description | Units | Copter | Plane | Rover |
|-----------|-------------|-------|--------|-------|-------|
| `EK2_VELNE_M_NSE` | GPS horizontal velocity noise | m/s | 0.3 | 0.5 | 0.5 |
| `EK2_VELD_M_NSE` | GPS vertical velocity noise | m/s | 0.5 | 0.7 | 0.7 |
| `EK2_POSNE_M_NSE` | GPS horizontal position noise | m | 1.0 | 1.0 | 1.0 |
| `EK2_ALT_M_NSE` | Barometer altitude noise | m | 3.0 | 3.0 | 3.0 |
| `EK2_MAG_M_NSE` | Magnetometer noise | gauss | 0.05 | 0.05 | 0.05 |
| `EK2_GYRO_P_NSE` | Gyro process noise | rad/s | 0.03 | 0.03 | 0.03 |
| `EK2_ACC_P_NSE` | Accelerometer process noise | m/s² | 0.6 | 0.6 | 0.6 |

### Innovation Gate Parameters

| Parameter | Description | Range | Default | Purpose |
|-----------|-------------|-------|---------|---------|
| `EK2_VEL_I_GATE` | GPS velocity innovation gate | 100-1000 | 500 | Velocity consistency check |
| `EK2_POS_I_GATE` | GPS position innovation gate | 100-1000 | 500 | Position consistency check |
| `EK2_HGT_I_GATE` | Height innovation gate | 100-1000 | 500 | Altitude consistency check |
| `EK2_MAG_I_GATE` | Magnetometer innovation gate | 100-1000 | 300 | Compass consistency check |
| `EK2_TAS_I_GATE` | Airspeed innovation gate | 100-1000 | 500 | Airspeed consistency check |

### Advanced Configuration

#### EKF-GSF Yaw Estimator Configuration
```cpp
// Configure EKF-GSF yaw estimator
EK2_GSF_RUN_MASK.set(3);    // Run GSF on cores 0 and 1
EK2_GSF_USE_MASK.set(3);    // Use GSF for yaw resets on cores 0 and 1  
EK2_GSF_RST_MAX.set(2);     // Maximum 2 yaw resets per flight
```

#### Optical Flow Configuration  
```cpp
// Configure optical flow parameters
EK2_FLOW_M_NSE.set(0.25f);  // Flow measurement noise
EK2_FLOW_I_GATE.set(300);   // Flow innovation gate
EK2_FLOW_DELAY.set(10);     // Flow measurement delay (ms)
EK2_MAX_FLOW.set(2.5f);     // Maximum flow rate (rad/s)
EK2_FLOW_USE.set(1);        // Use flow for navigation
```

#### Rangefinder Integration
```cpp
// Configure rangefinder parameters  
EK2_RNG_M_NSE.set(0.5f);    // Range measurement noise (m)
EK2_RNG_I_GATE.set(500);    // Range innovation gate
EK2_ALT_SOURCE.set(1);      // Use rangefinder as primary altitude source
EK2_RNG_USE_HGT.set(70);    // Use rangefinder up to 70% of max range
EK2_RNG_USE_SPD.set(2.0f);  // Use rangefinder below 2 m/s ground speed
```

## Safety Considerations

### Navigation Accuracy and Reliability

**GPS Dependency Management**: EKF2 provides multiple mechanisms to handle GPS signal loss or degradation:

- **GPS Innovation Testing**: Continuous monitoring of GPS measurement consistency with threshold-based rejection
- **GPS Glitch Detection**: Automatic detection of GPS position jumps exceeding configured radius limits
- **Multi-GPS Support**: Automatic switching between multiple GPS receivers based on accuracy and health
- **GPS-Denied Navigation**: Support for optical flow and external navigation systems when GPS unavailable

**Critical Safety Thresholds**:
- GPS horizontal accuracy must be better than 5 meters for navigation use
- GPS velocity innovation must be within 5x standard deviation for acceptance  
- Position drift rate monitoring with automatic fallback to safe modes
- Mandatory GPS satellite count minimums (typically 6+ satellites required)

### Sensor Fusion Reliability

**Multi-Sensor Validation**: EKF2 implements comprehensive cross-validation between sensor types:

```mermaid
graph TD
    subgraph "Sensor Health Monitoring"
        GPS_HEALTH[GPS Health Check<br/>Accuracy/Innovation Tests]
        IMU_HEALTH[IMU Health Check<br/>Bias/Noise Analysis]
        MAG_HEALTH[Magnetometer Health<br/>Consistency/Interference]
        BARO_HEALTH[Barometer Health<br/>Innovation/Consistency]
    end
    
    subgraph "Cross-Validation"
        CROSS_CHECK[Cross-Sensor<br/>Validation]
        CONSISTENCY[Measurement<br/>Consistency Check]
        OUTLIER[Outlier<br/>Detection]
    end
    
    subgraph "Fault Response"
        SENSOR_SWITCH[Sensor<br/>Switching]
        DEGRADED_MODE[Degraded<br/>Navigation Mode]
        SAFE_MODE[Safe<br/>Landing Mode]
    end
    
    GPS_HEALTH --> CROSS_CHECK
    IMU_HEALTH --> CROSS_CHECK
    MAG_HEALTH --> CROSS_CHECK
    BARO_HEALTH --> CROSS_CHECK
    
    CROSS_CHECK --> CONSISTENCY
    CONSISTENCY --> OUTLIER
    
    OUTLIER --> SENSOR_SWITCH
    OUTLIER --> DEGRADED_MODE
    OUTLIER --> SAFE_MODE
    
    style GPS_HEALTH fill:#e8f5e8
    style SAFE_MODE fill:#ffebee
```

**Innovation Monitoring**: Each sensor measurement undergoes innovation consistency testing:
- **Velocity Innovation Limits**: GPS velocity changes must be within 5σ of predicted values
- **Position Innovation Limits**: GPS position updates must be within 5σ of estimated position
- **Magnetometer Innovation Limits**: Compass measurements must be within 3σ of predicted heading
- **Barometer Innovation Limits**: Altitude measurements must be within 5σ of estimated altitude

### Failsafe Integration

**EKF Health Monitoring**: Integration with ArduPilot's failsafe system provides automatic safety responses:

```cpp
// EKF failsafe integration example
void check_ekf_failsafe() {
    nav_filter_status status;
    ekf2.getFilterStatus(status);
    
    // Check critical navigation failures
    if (!status.flags.attitude ||           // Attitude estimate failed
        !status.flags.horiz_vel ||          // Horizontal velocity failed  
        !status.flags.vert_vel ||           // Vertical velocity failed
        !status.flags.horiz_pos_rel ||      // Relative position failed
        !status.flags.pred_horiz_pos_rel) { // Position prediction failed
        
        // Trigger EKF failsafe response
        // - Switch to backup navigation system
        // - Enter LAND or RTL mode
        // - Reduce control authority
        trigger_ekf_failsafe();
    }
}
```

**Core Switching Safety**: Multi-core architecture provides redundancy with safety interlocks:
- **Health Score Monitoring**: Continuous assessment of each EKF core's performance
- **Alignment Verification**: New cores must achieve tilt and yaw alignment before primary selection
- **Switching Hysteresis**: 0.67x error score threshold prevents oscillation between cores
- **Gradual Transition**: State estimates transition smoothly during core switches to prevent control jumps

### Critical Safety Parameters

⚠️ **WARNING**: Modifying these parameters incorrectly can result in navigation failures and potential vehicle loss.

| Parameter | Safety Impact | Recommended Range | Critical Notes |
|-----------|---------------|-------------------|----------------|
| `EK2_VEL_I_GATE` | Navigation accuracy | 300-500 | Too low: valid GPS rejected, Too high: bad GPS accepted |
| `EK2_POS_I_GATE` | Position accuracy | 300-500 | Affects waypoint navigation precision |
| `EK2_MAG_I_GATE` | Heading accuracy | 200-400 | Critical for compass-based navigation |
| `EK2_GLITCH_RAD` | GPS fault detection | 15-50m | Must match expected GPS accuracy |
| `EK2_GPS_CHECK` | Pre-flight validation | 127-255 | Bitmask - never disable all checks |

### Pre-Flight Safety Checks

**Mandatory Validation Sequence**:
1. **EKF Initialization Check**: All enabled cores must initialize successfully
2. **Sensor Health Validation**: GPS, IMU, compass, and barometer must pass health checks  
3. **Innovation Test Verification**: All sensor innovations must be within acceptable limits
4. **Position Accuracy Check**: GPS horizontal accuracy must be better than configured threshold
5. **Compass Calibration Check**: Magnetometer calibration must be current and valid
6. **Tilt and Yaw Alignment**: EKF must achieve proper attitude alignment before arming

## Testing

### Unit Testing Framework

AP_NavEKF2 includes comprehensive unit tests covering core mathematical functions and sensor fusion algorithms:

**Test Structure**:
```
tests/
├── test_ekf2_math.cpp          # Mathematical function validation
├── test_ekf2_sensor_fusion.cpp # Sensor fusion algorithm tests  
├── test_ekf2_health.cpp        # Health monitoring system tests
├── test_ekf2_core_selection.cpp # Multi-core selection logic tests
└── test_ekf2_parameters.cpp    # Parameter validation tests
```

**Key Test Categories**:
- **Mathematical Operations**: Quaternion math, matrix operations, coordinate transformations
- **Sensor Integration**: GPS, IMU, compass, barometer, optical flow processing
- **Health Monitoring**: Innovation tests, fault detection, recovery mechanisms
- **Core Management**: Primary core selection, switching logic, error scoring

### SITL Integration Testing

**Comprehensive Simulation Testing**:
```bash
# Run EKF2-specific SITL tests
cd ArduPilot/Tools/autotest  
./autotest.py --vehicle=copter --frame=quad --test=test_ekf2_navigation
./autotest.py --vehicle=plane --frame=plane --test=test_ekf2_navigation  
./autotest.py --vehicle=rover --frame=rover --test=test_ekf2_navigation
```

**Test Scenarios**:
- **GPS Loss Recovery**: Validate navigation during GPS signal loss and recovery
- **Sensor Failure Simulation**: Test response to IMU, compass, and barometer failures
- **Multi-Core Validation**: Verify proper core switching during simulated sensor faults
- **Innovation Testing**: Validate sensor rejection and acceptance thresholds
- **Optical Flow Navigation**: Test GPS-denied navigation using optical flow sensors

### Hardware-in-the-Loop (HIL) Testing

**Real-Time Validation**:
- **Timing Verification**: Validate real-time performance on actual flight controller hardware
- **Sensor Integration**: Test with real GPS, IMU, compass, and barometer sensors
- **Core Switching**: Verify multi-core operation under actual timing constraints
- **Memory Usage**: Validate memory allocation and usage patterns
- **CPU Load**: Monitor computational load and optimize performance

### Performance Benchmarking

**Computational Performance Metrics**:
```cpp
// Example performance monitoring
void monitor_ekf_performance() {
    uint32_t start_time = AP_HAL::micros();
    
    // Run EKF update cycle
    ekf2.UpdateFilter();
    
    uint32_t execution_time = AP_HAL::micros() - start_time;
    
    // Log performance metrics
    if (execution_time > 2500) {  // 2.5ms threshold for 400Hz operation
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "EKF2: Update time %uus exceeds target", 
                       execution_time);
    }
}
```

**Performance Targets**:
- **Prediction Step**: <1ms execution time for real-time operation
- **GPS Update**: <0.5ms execution time for measurement incorporation  
- **Core Selection**: <0.1ms execution time for primary core evaluation
- **Total Update Cycle**: <2.5ms for 400Hz operation capability
- **Memory Footprint**: <64KB per core for embedded system compatibility

## Cross-References

### Related Documentation
- **[Algorithm Overview](algorithm_overview.md)**: Detailed mathematical foundation and derivation
- **[Sensor Fusion Guide](sensor_fusion_guide.md)**: Comprehensive sensor integration documentation
- **[Parameter Reference](parameter_reference.md)**: Complete parameter definitions and tuning guide
- **[Integration Guide](integration_guide.md)**: Vehicle-specific integration procedures
- **[API Reference](api_reference.md)**: Complete API documentation and usage examples

### Related ArduPilot Libraries
- **[AP_NavEKF3](../AP_NavEKF3/docs/README.md)**: Third-generation EKF with enhanced capabilities
- **[AP_NavEKF](../AP_NavEKF/docs/README.md)**: Original EKF implementation and common interfaces
- **[AP_AHRS](../AP_AHRS/docs/README.md)**: Attitude and Heading Reference System integration
- **[AP_InertialSensor](../AP_InertialSensor/docs/README.md)**: IMU sensor management and calibration
- **[AP_GPS](../AP_GPS/docs/README.md)**: GPS receiver drivers and data processing

### External Resources
- **[InertialNav Mathematical Derivation](https://github.com/priseborough/InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/GenerateNavFilterEquations.m)**: Original MATLAB derivation
- **[ArduPilot EKF Documentation](https://ardupilot.org/copter/docs/common-apm-navigation-extended-kalman-filter-overview.html)**: User documentation and tuning guides
- **[Extended Kalman Filter Theory](https://en.wikipedia.org/wiki/Extended_Kalman_filter)**: Mathematical background and theory
- **[Sensor Fusion Fundamentals](https://www.mathworks.com/help/fusion/gs/multisensor-data-fusion.html)**: Multi-sensor fusion concepts and applications

---

**Source References**: `libraries/AP_NavEKF2/AP_NavEKF2.h`, `libraries/AP_NavEKF2/AP_NavEKF2.cpp`, `libraries/AP_NavEKF2/AP_NavEKF2_core.h`, `libraries/AP_NavEKF2/AP_NavEKF2_core.cpp`

**Version**: ArduPilot master branch  
**Last Updated**: 2024  
**Maintainer**: ArduPilot Development Team