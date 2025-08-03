# AP_NavEKF2 Library

## Overview

The AP_NavEKF2 library implements ArduPilot's second-generation Extended Kalman Filter (EKF2) for autonomous vehicle navigation and state estimation. This comprehensive navigation system provides accurate real-time estimation of vehicle position, velocity, and attitude through optimal fusion of multiple sensor inputs including IMU, GPS, barometer, magnetometer, optical flow, rangefinder, and auxiliary sensors.

## Architecture

### Multi-Core Design

```mermaid
classDiagram
    NavEKF2 <|-- NavEKF2_core
    NavEKF2 --> EKFGSF_yaw
    NavEKF2 --> AP_Param
    NavEKF2_core --> EKF_Buffer
    NavEKF2_core --> stateStruct
    NavEKF2_core --> Matrix24
    
    class NavEKF2 {
        +NavEKF2_core[] cores
        +uint8_t num_cores
        +bool InitialiseFilter()
        +void UpdateFilter()
        +bool healthy()
        +void getPosNED(Vector3f& pos)
        +void getVelNED(Vector3f& vel)
    }
    
    class NavEKF2_core {
        +stateStruct stateStruct
        +Matrix24 P
        +void UpdateStrapdownEquationsNED()
        +void CovariancePrediction()
        +void FuseMagnetometer()
        +void SelectVelPosFusion()
    }
```

The EKF2 system employs a multi-core architecture supporting up to 3 independent EKF instances operating in parallel. Each core processes the same sensor inputs but may have different initialization states or sensor weights, providing redundancy and improved reliability through automatic core selection based on innovation consistency and health scoring.

### Key Components

- **NavEKF2**: Front-end class managing parameter registration, core allocation, health monitoring, and external interface
- **NavEKF2_core**: Backend implementing the 24-state EKF mathematical framework, sensor fusion, and state estimation
- **EKFGSF_yaw**: Gaussian Sum Filter for robust yaw estimation and emergency heading recovery
- **EKF_Buffer**: Templated circular buffers for sensor delay compensation and time-aligned fusion

## Mathematical Foundation

### 24-State Vector

The EKF2 implements a comprehensive 24-state vector providing complete navigation solution:

| States | Indices | Description | Units |
|--------|---------|-------------|-------|
| **Position** | 0-2 | North, East, Down position | meters |
| **Velocity** | 3-5 | North, East, Down velocity | m/s |
| **Attitude Error** | 6-8 | Roll, pitch, yaw angle errors | radians |
| **Quaternion** | 9-12 | Attitude quaternion (q0, q1, q2, q3) | - |
| **Gyro Bias** | 13-15 | X, Y, Z axis gyroscope biases | rad/s |
| **Earth Magnetic Field** | 16-18 | North, East, Down magnetic field | gauss |
| **Body Magnetic Field** | 19-21 | X, Y, Z body-fixed magnetic biases | gauss |
| **Wind Velocity** | 22-23 | North, East wind velocity | m/s |

### Mathematical Derivation

The EKF2 mathematical framework is based on Paul Riseborough's comprehensive derivation available at:
https://github.com/priseborough/InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/GenerateNavFilterEquations.m

#### Prediction Step

The state prediction follows standard EKF equations with nonlinear state transition function f(x):

```
x̂(k|k-1) = f(x̂(k-1|k-1), u(k))
P(k|k-1) = F(k)P(k-1|k-1)F(k)ᵀ + Q(k)
```

Where:
- **x̂(k|k-1)**: Predicted state estimate
- **F(k)**: State transition Jacobian matrix
- **P(k|k-1)**: Predicted covariance matrix
- **Q(k)**: Process noise covariance matrix

#### Update Step

Sensor measurements are processed through sequential updates using the Kalman gain:

```
K(k) = P(k|k-1)H(k)ᵀ[H(k)P(k|k-1)H(k)ᵀ + R(k)]⁻¹
x̂(k|k) = x̂(k|k-1) + K(k)[z(k) - h(x̂(k|k-1))]
P(k|k) = [I - K(k)H(k)]P(k|k-1)
```

Where:
- **H(k)**: Observation model Jacobian matrix
- **R(k)**: Measurement noise covariance matrix
- **z(k)**: Sensor measurement vector
- **h(x)**: Nonlinear observation model

## Sensor Fusion Methodology

### IMU Processing

The Inertial Measurement Unit provides high-rate angular velocity and linear acceleration measurements that drive the prediction step:

- **Update Rate**: 400Hz - 8kHz depending on hardware capability
- **Processing**: Delta angle and delta velocity integration using coning and sculling compensation
- **Bias Estimation**: Real-time gyroscope and accelerometer bias estimation with temperature compensation
- **Vibration Filtering**: Built-in filtering for propeller and motor-induced vibrations

**Source**: `libraries/AP_NavEKF2/AP_NavEKF2_Measurements.cpp:readIMUData()`

### GPS Integration

Global Positioning System measurements provide absolute position and velocity reference:

- **Position Accuracy**: 2-5 meters (standard GPS), <10cm (RTK)
- **Velocity Accuracy**: 0.1 m/s typical
- **Update Rate**: 5-20Hz depending on receiver
- **Health Monitoring**: Horizontal/vertical dilution of precision (HDOP/VDOP), satellite count, speed accuracy

**Innovation Gating**: GPS measurements are validated against predicted values with configurable innovation gates to reject outliers and multipath errors.

**Source**: `libraries/AP_NavEKF2/AP_NavEKF2_PosVelFusion.cpp:FuseVelPosNED()`

### Magnetometer Fusion

Three-axis magnetometer measurements provide heading reference through earth's magnetic field:

- **Heading Accuracy**: 2-5 degrees typical
- **Update Rate**: 75Hz maximum
- **Declination Correction**: Automatic magnetic declination compensation using world magnetic model
- **Interference Detection**: Real-time magnetic interference detection and compensation

**Magnetic Field Learning**: The filter learns and tracks both earth magnetic field vector and vehicle-fixed magnetic biases to maintain heading accuracy across different geographic locations.

**Source**: `libraries/AP_NavEKF2/AP_NavEKF2_MagFusion.cpp:SelectMagFusion()`

### Barometric Altitude

Pressure altitude provides stable height reference independent of GPS:

- **Accuracy**: 10-50cm typical in stable conditions
- **Update Rate**: 25-100Hz depending on sensor
- **Temperature Compensation**: Automatic temperature correction for pressure sensors
- **Ground Effect**: Adaptive ground effect compensation during takeoff and landing

**Source**: `libraries/AP_NavEKF2/AP_NavEKF2_PosVelFusion.cpp:selectHeightForFusion()`

### Auxiliary Sensors

#### Optical Flow
- **Horizontal Velocity**: Visual odometry for GPS-denied environments
- **Range Requirements**: Requires downward-facing rangefinder for scale
- **Update Rate**: 10-30Hz typical
- **Quality Assessment**: Automatic flow quality assessment and gating

#### Rangefinder
- **Terrain Following**: Accurate height-above-ground measurement
- **Range**: 0.2m - 100m+ depending on sensor type
- **Integration**: Supports multiple downward-facing rangefinders with redundancy

#### External Navigation
- **Vision Systems**: Integration with visual-inertial odometry systems
- **Motion Capture**: Support for motion capture and indoor positioning systems
- **Protocol**: MAVLink or DDS-XRCE interface for external navigation data

**Source**: `libraries/AP_NavEKF2/AP_NavEKF2_OptFlowFusion.cpp`, `AP_NavEKF2_Measurements.cpp`

## Configuration Parameters

### Core Parameters

#### EK2_ENABLE (Enable Filter)
- **Type**: Boolean (0/1)
- **Default**: 1
- **Description**: Master enable/disable for EKF2 navigation filter
- **Safety**: Setting to 0 disables all EKF2 functionality - ensure backup navigation available

#### EK2_GPS_TYPE (GPS Fusion Mode)
- **Type**: Integer (0-3)
- **Default**: 0 (Automatic)
- **Options**:
  - 0: Automatic GPS use based on quality
  - 1: Always use GPS when available
  - 2: Never use GPS
  - 3: GPS for position only, not velocity

#### EK2_IMU_MASK (IMU Selection)
- **Type**: Bitmask
- **Default**: 3 (First two IMUs)
- **Description**: Selects which IMU sensors to use for EKF cores
- **Range**: 1-7 (binary: 001-111)
- **Safety**: Ensure at least one IMU is selected; multiple IMUs provide redundancy

### Noise Parameters

#### EK2_GYRO_P_NSE (Gyroscope Process Noise)
- **Type**: Float
- **Default**: 1.5E-02 rad/s
- **Range**: 1.0E-03 to 5.0E-02
- **Description**: Expected gyroscope measurement noise
- **Tuning**: Increase if gyroscope is noisy; decrease for high-quality IMUs

#### EK2_ACC_P_NSE (Accelerometer Process Noise)
- **Type**: Float  
- **Default**: 3.5E-01 m/s²
- **Range**: 1.0E-01 to 1.0E+00
- **Description**: Expected accelerometer measurement noise
- **Tuning**: Increase for vibration-prone vehicles; decrease for stable platforms

#### EK2_GBIAS_P_NSE (Gyro Bias Process Noise)
- **Type**: Float
- **Default**: 1.0E-05 rad/s
- **Range**: 1.0E-07 to 1.0E-04
- **Description**: Expected rate of gyroscope bias change
- **Tuning**: Increase if gyro bias drifts rapidly with temperature

### Innovation Gate Parameters

#### EK2_POSNE_M_NSE (GPS Horizontal Position Measurement Noise)
- **Type**: Float
- **Default**: 0.5 meters
- **Range**: 0.1 to 10.0
- **Description**: Expected GPS horizontal position accuracy
- **Safety**: Match to actual GPS accuracy; too low causes GPS rejection

#### EK2_VELD_M_NSE (GPS Vertical Velocity Measurement Noise)  
- **Type**: Float
- **Default**: 0.7 m/s
- **Range**: 0.05 to 5.0
- **Description**: Expected GPS vertical velocity accuracy
- **Tuning**: Increase if GPS vertical velocity is noisy

#### EK2_MAG_M_NSE (Magnetometer Measurement Noise)
- **Type**: Float
- **Default**: 5.0E-02 gauss
- **Range**: 1.0E-02 to 5.0E-01
- **Description**: Expected magnetometer measurement noise
- **Environment**: Increase in magnetically noisy environments

### Timing Parameters

#### EK2_MAG_DELAY (Magnetometer Delay)
- **Type**: Integer
- **Default**: 10 ms
- **Range**: 0 to 250
- **Description**: Magnetometer measurement delay compensation
- **Hardware**: Adjust based on magnetometer sensor and filter delays

#### EK2_GPS_DELAY (GPS Delay)
- **Type**: Integer
- **Default**: 220 ms  
- **Range**: 0 to 500
- **Description**: GPS measurement delay compensation
- **Hardware**: Match to GPS receiver processing delay and communication latency

## Performance Characteristics

### Computational Requirements

| Platform | CPU Usage | Memory Usage | Update Rate |
|----------|-----------|--------------|-------------|
| **STM32F4 (168MHz)** | 15-25% | 32KB RAM | 400Hz |
| **STM32H7 (480MHz)** | 8-15% | 64KB RAM | 800Hz |
| **Linux Companion** | 5-10% | 128KB RAM | 1kHz+ |

### Accuracy Specifications

| Parameter | Typical Accuracy | Best Case | Conditions |
|-----------|------------------|-----------|------------|
| **Position (GPS)** | 2-5m | 0.1m | RTK GPS, open sky |
| **Velocity** | 0.1-0.5 m/s | 0.02 m/s | Good GPS, stable flight |
| **Attitude** | 1-3° | 0.5° | Calibrated sensors, level flight |
| **Heading** | 2-5° | 1° | Away from magnetic interference |
| **Altitude** | 0.5-2m | 0.1m | Stable barometric conditions |

### Memory Usage Breakdown

```
Per EKF Core Memory Allocation:
├── State Vector (24 × 4 bytes)           =     96 bytes
├── Covariance Matrix (24 × 24 × 4 bytes) =  2,304 bytes  
├── IMU Buffer (50 samples × 32 bytes)    =  1,600 bytes
├── GPS Buffer (50 samples × 64 bytes)    =  3,200 bytes
├── Sensor Buffers (various)              =  2,048 bytes
└── Working Variables                      =  1,024 bytes
                                Total:    ≈ 10,272 bytes per core
```

## Health Monitoring and Diagnostics

### Innovation Monitoring

The EKF continuously monitors measurement innovations (differences between predicted and measured values) to assess sensor health and filter performance:

```cpp
// Innovation consistency checking
if (fabsf(innovation) > gate_threshold * sqrtf(innovation_variance)) {
    // Reject measurement - potential sensor fault or model error
    sensor_health_degraded = true;
}
```

### Critical Health Indicators

#### GPS Health Monitoring
- **Position Innovation**: |pos_innovation| < 5m
- **Velocity Innovation**: |vel_innovation| < 2 m/s  
- **Innovation Consistency**: Sequential test over 10-second window
- **HDOP Threshold**: HDOP < 2.5 for navigation use

#### IMU Health Assessment
- **Vibration Levels**: Accelerometer clipping detection
- **Bias Stability**: Gyroscope bias drift rate monitoring
- **Consistency Check**: Cross-IMU comparison when multiple sensors available
- **Temperature Compensation**: Bias correction validation

#### Magnetometer Health
- **Innovation Gates**: |mag_innovation| < 0.5 gauss per axis
- **Magnetic Interference**: Detection of external magnetic fields
- **Declination Consistency**: Verification against world magnetic model
- **Compass Calibration**: Real-time calibration quality assessment

### Failsafe Mechanisms

#### Automatic Sensor Switching
```mermaid
stateDiagram-v2
    [*] --> GPS_Primary
    GPS_Primary --> GPS_Backup: GPS_Health_Degraded
    GPS_Backup --> Optical_Flow: GPS_Unavailable
    Optical_Flow --> Dead_Reckoning: Flow_Quality_Poor
    Dead_Reckoning --> GPS_Primary: GPS_Recovered
    
    GPS_Primary: Using GPS Navigation
    GPS_Backup: Using Backup GPS
    Optical_Flow: Using Visual Odometry
    Dead_Reckoning: IMU-Only Navigation
```

#### Core Switching Logic
- **Performance Scoring**: Continuous evaluation of each EKF core performance
- **Automatic Failover**: Switch to best-performing core when primary fails
- **Seamless Transition**: State synchronization to prevent navigation discontinuities
- **Recovery Monitoring**: Automatic return to preferred core when health improves

**Source**: `libraries/AP_NavEKF2/AP_NavEKF2.cpp:checkLaneSwitch()`

### Diagnostic Interfaces

#### MAVLink Status Reporting
The EKF reports comprehensive health information via MAVLink EKF_STATUS message:

- **Filter Status Flags**: Attitude, velocity, position, height solution validity
- **Innovation Ratios**: Real-time innovation test ratios for all sensors  
- **Compass Status**: Magnetic health and interference levels
- **Solution Quality**: Overall navigation solution confidence

#### Data Logging
High-resolution diagnostic data logged for post-flight analysis:

- **NKF1-5**: Core state estimates, innovations, and variances
- **NKQ**: Quaternion attitude data
- **NKT**: Timing and performance metrics
- **Beacon Data**: Range beacon diagnostic information (if enabled)

**Source**: `libraries/AP_NavEKF2/AP_NavEKF2_Logging.cpp`

## Integration Guide

### Vehicle-Specific Configuration

#### Multirotor Configuration
```cpp
// Recommended parameters for multirotor vehicles
EK2_ABIAS_P_NSE = 5.0E-03;      // Lower for stable hover capability
EK2_GBIAS_P_NSE = 1.0E-05;      // Standard gyro bias noise
EK2_GPS_TYPE = 0;               // Automatic GPS fusion
EK2_GLITCH_RAD = 25;           // GPS glitch detection radius
EK2_FLOW_DELAY = 10;           // Optical flow delay compensation
```

#### Fixed-Wing Configuration  
```cpp
// Recommended parameters for fixed-wing aircraft
EK2_ABIAS_P_NSE = 1.0E-02;      // Higher for dynamic flight
EK2_WIND_P_NSE = 1.0E-01;       // Enable wind estimation
EK2_GPS_TYPE = 0;               // Automatic GPS fusion
EK2_TAU_OUTPUT = 25;           // Output complementary filter time constant
```

#### Ground Vehicle Configuration
```cpp
// Recommended parameters for ground vehicles
EK2_ABIAS_P_NSE = 3.0E-02;      // Higher for ground vibrations
EK2_GPS_TYPE = 0;               // Rely primarily on GPS
EK2_GLITCH_RAD = 20;           // Tighter GPS glitch detection
EK2_FLOW_USE = 0;              // Disable optical flow
```

### Sensor Calibration Procedures

#### Accelerometer Calibration
1. **Level Calibration**: Place vehicle on level surface, execute level calibration
2. **Six-Point Calibration**: Orient vehicle in 6 orientations (+/-X, +/-Y, +/-Z)
3. **Verification**: Check accelerometer bias values are reasonable (<0.5 m/s²)
4. **Temperature Compensation**: Perform calibration across operating temperature range

#### Compass Calibration
1. **Large Motions**: Rotate vehicle through full 3D orientation space
2. **Motor Compensation**: Calibrate with motors running at various throttle levels
3. **Interference Check**: Verify compass readings away from metallic objects
4. **Multi-Compass**: Calibrate all available compass sensors

#### IMU Temperature Calibration (Optional)
1. **Cold Soak**: Allow vehicle to reach minimum operating temperature
2. **Warm-Up**: Monitor gyro bias drift during temperature rise
3. **Data Collection**: Record bias vs. temperature relationship
4. **Coefficient Calculation**: Compute temperature compensation coefficients

### Integration Examples

#### Basic Integration
```cpp
#include <AP_NavEKF2/AP_NavEKF2.h>

// Global EKF2 instance
NavEKF2 ekf2;

void setup() {
    // Initialize EKF2 system
    if (!ekf2.InitialiseFilter()) {
        // Handle initialization failure
        hal.console->printf("EKF2 initialization failed\n");
        return;
    }
}

void loop() {
    // Main navigation update (call at 400Hz)
    ekf2.UpdateFilter();
    
    // Check filter health before using data
    if (ekf2.healthy()) {
        // Get navigation state
        Vector3f position, velocity;
        Vector3f euler_angles;
        
        ekf2.getPosNED(position);
        ekf2.getVelNED(velocity);
        ekf2.getEulerAngles(euler_angles);
        
        // Use navigation data for control
        // ...
    } else {
        // Implement fallback navigation
        hal.console->printf("EKF2 unhealthy - using fallback\n");
    }
}
```

#### Advanced Integration with Health Monitoring
```cpp
// Monitor EKF health and implement appropriate responses
void monitor_ekf_health() {
    // Check overall health
    if (!ekf2.healthy()) {
        // Get specific fault information
        nav_filter_status status;
        ekf2.getFilterStatus(status);
        
        if (!status.flags.attitude) {
            // Attitude solution invalid - critical failure
            trigger_attitude_failsafe();
        }
        
        if (!status.flags.horiz_pos_abs) {
            // Position solution invalid - switch to position hold
            set_flight_mode(POSHOLD);
        }
    }
    
    // Monitor innovation ratios
    Vector3f innovations;
    Vector3f variances;
    ekf2.getInnovations(innovations);
    ekf2.getVariances(variances);
    
    // Check for GPS health
    if (innovations.length() / sqrtf(variances.length()) > 1.0f) {
        // High innovation ratio - potential GPS issue
        log_event(LOG_GPS_INNOVATION_HIGH);
    }
}
```

## Troubleshooting

### Common Issues and Solutions

#### Issue: "EKF2 initialization failed"
**Symptoms**: 
- EKF2 fails to initialize during startup
- No navigation data available
- Vehicle cannot arm

**Diagnostic Steps**:
1. Check EK2_ENABLE parameter is set to 1
2. Verify at least one IMU is available and healthy
3. Check available memory with `show memory` command
4. Review parameter values for valid ranges

**Solutions**:
- Enable EKF2: Set EK2_ENABLE = 1
- Fix IMU issues: Check EK2_IMU_MASK parameter matches available IMUs
- Free memory: Disable unused features to increase available RAM
- Reset parameters: Load default parameter set if corruption suspected

#### Issue: "Pre-arm check failed - EKF attitude not aligned"
**Symptoms**:
- Vehicle fails pre-arm checks
- EKF reports attitude not aligned
- Excessive attitude estimation errors

**Diagnostic Steps**:
1. Check accelerometer and gyroscope calibration status
2. Verify vehicle is level during initialization
3. Monitor IMU vibration levels
4. Check for proper warm-up time

**Solutions**:
- Calibrate IMUs: Perform complete accelerometer/gyroscope calibration
- Level aircraft: Ensure vehicle is level during startup alignment
- Reduce vibrations: Improve IMU mounting and vibration damping
- Allow warm-up: Wait 30+ seconds after power-on before arming

#### Issue: "GPS glitch - bad position"
**Symptoms**:
- Frequent GPS rejection messages
- Poor position hold performance
- Large position innovations in logs

**Diagnostic Steps**:
1. Check GPS signal quality (satellite count, HDOP)
2. Review GPS hardware installation and cable connections
3. Monitor for electromagnetic interference sources
4. Analyze GPS innovation data in logs

**Solutions**:
- Improve GPS reception: Relocate GPS antenna away from interference sources
- Check connections: Verify all GPS cable connections are secure
- Adjust parameters: Increase EK2_POSNE_M_NSE if GPS naturally noisy
- Shield interference: Add ferrite cores or shielding to reduce EMI

#### Issue: "Compass variance high - bad compass health"
**Symptoms**:
- Poor heading accuracy
- Compass health warnings
- Magnetic interference alerts

**Diagnostic Steps**:
1. Check compass calibration quality
2. Monitor for magnetic interference sources
3. Verify compass orientation parameters
4. Test compass away from vehicle

**Solutions**:
- Recalibrate compass: Perform thorough compass calibration procedure
- Remove interference: Move compass away from power cables and metal objects
- Enable compass learning: Set EK2_MAG_CAL = 1 for adaptive calibration
- Use GPS heading: Consider EK2_GPS_TYPE settings for GPS-based heading

#### Issue: "EKF lane switch"
**Symptoms**:
- Frequent lane switching messages
- Inconsistent navigation performance
- Multiple EKF cores showing different behaviors

**Diagnostic Steps**:
1. Check IMU consistency across multiple sensors
2. Monitor sensor health for each EKF core
3. Review innovation consistency between cores
4. Analyze core scoring and switching logic

**Solutions**:
- Fix sensor issues: Address any failing IMU or sensor problems
- Balance core loading: Ensure consistent sensor inputs to all cores
- Adjust switching thresholds: Modify core switching sensitivity if needed
- Single core operation: Consider using only one EKF core if issues persist

### Diagnostic Log Analysis

#### Key Log Messages for Analysis

**NKF1 Message Fields**:
- `TimeUS`: Timestamp in microseconds
- `Roll`, `Pitch`, `Yaw`: Attitude estimates (degrees)
- `VN`, `VE`, `VD`: North, East, Down velocity (m/s)
- `PN`, `PE`, `PD`: North, East, Down position (m)

**NKF2 Message Fields**:
- `AZbias`: Accelerometer Z-axis bias (m/s²)
- `GSX`, `GSY`, `GSZ`: Gyroscope scale factors
- `VWN`, `VWE`: North, East wind velocity (m/s)
- `MN`, `ME`, `MD`: Magnetic field North, East, Down (gauss)

**NKF3 Message Fields**:
- `IVN`, `IVE`, `IVD`: North, East, Down velocity innovations (m/s)
- `IPN`, `IPE`, `IPD`: North, East, Down position innovations (m)
- `IMX`, `IMY`, `IMZ`: Magnetometer X, Y, Z innovations (gauss)

#### Analysis Techniques

**Innovation Analysis**:
```python
# Python code for log analysis
import numpy as np

# Check GPS innovation consistency
gps_innov = np.sqrt(df['IPN']**2 + df['IPE']**2)
gps_gate = 5.0  # 5 meter innovation gate

# Identify GPS rejection events
gps_rejected = gps_innov > gps_gate
print(f"GPS rejection rate: {np.mean(gps_rejected)*100:.1f}%")

# Monitor compass health
mag_innov = np.sqrt(df['IMX']**2 + df['IMY']**2 + df['IMZ']**2)
mag_gate = 0.5  # 0.5 gauss innovation gate

mag_rejected = mag_innov > mag_gate
print(f"Magnetometer rejection rate: {np.mean(mag_rejected)*100:.1f}%")
```

## EKF2 vs EKF3 Comparison

### When to Use EKF2

**Recommended for**:
- **Resource-constrained platforms**: STM32F4 and older processors with limited RAM
- **Stable platforms**: Applications where computational efficiency is prioritized
- **Proven reliability**: Systems requiring maximum flight-tested stability
- **Simple sensor configurations**: Basic GPS + IMU + compass setups

**Performance characteristics**:
- Lower memory usage (10KB per core vs 15KB for EKF3)
- Reduced CPU load (15-25% vs 20-30% for EKF3)
- Faster initialization and convergence
- Well-established parameter tuning procedures

### When to Use EKF3

**Recommended for**:
- **Advanced sensor fusion**: Visual-inertial odometry, multiple GPS receivers
- **High-performance platforms**: Linux companion computers, STM32H7 processors
- **Research applications**: Advanced algorithm development and testing
- **Complex environments**: Indoor flight, GPS-denied operations

**Advanced features in EKF3**:
- Visual odometry integration with camera-based navigation
- Multiple GPS receiver support with fault tolerance
- Enhanced sensor error modeling and compensation
- Improved magnetic interference handling
- Advanced terrain estimation algorithms

### Migration Considerations

**From EKF2 to EKF3**:
- Review memory and CPU requirements for target platform
- Validate parameter mappings and update configuration
- Test thoroughly in simulation before flight trials
- Monitor performance metrics during transition period

**Parameter Migration**:
Most EKF2 parameters have direct EKF3 equivalents with EK3_ prefix:
- EK2_ENABLE → EK3_ENABLE  
- EK2_GPS_TYPE → EK3_GPS_TYPE
- EK2_GYRO_P_NSE → EK3_GYRO_P_NSE

**Testing Procedure**:
1. Configure both EKF2 and EKF3 simultaneously in SITL
2. Compare navigation outputs under identical conditions
3. Analyze innovation consistency and health metrics
4. Validate failsafe behavior and recovery procedures
5. Conduct flight testing with comprehensive monitoring

---

## References

### Technical Papers and Documentation
- **Original Mathematical Derivation**: https://github.com/priseborough/InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/GenerateNavFilterEquations.m
- **ArduPilot EKF Documentation**: https://ardupilot.org/dev/docs/extended-kalman-filter.html
- **Navigation Filter Theory**: Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems, Paul D. Groves

### Source Code References
- **Primary Implementation**: `libraries/AP_NavEKF2/AP_NavEKF2_core.cpp`
- **Sensor Fusion**: `libraries/AP_NavEKF2/AP_NavEKF2_*Fusion.cpp`
- **Parameter Definitions**: `libraries/AP_NavEKF2/AP_NavEKF2.h`
- **Buffer Management**: `libraries/AP_NavEKF/EKF_Buffer.h`

### Related ArduPilot Libraries
- **AP_AHRS**: High-level attitude and heading reference system interface
- **AP_InertialSensor**: IMU data acquisition and preprocessing
- **AP_GPS**: GPS receiver interface and data processing
- **AP_Compass**: Magnetometer sensor interface and calibration
- **AP_Baro**: Barometric pressure sensor interface

### Community Resources
- **ArduPilot Forum**: https://discuss.ardupilot.org/c/copter/navekf
- **Parameter Documentation**: https://ardupilot.org/copter/docs/parameters.html#navekf2-parameters
- **Tuning Guides**: https://ardupilot.org/copter/docs/tuning.html

**Authors**: Paul Riseborough (original mathematical derivation), Tom Cauchois (parameter refactoring), ArduPilot Development Team  
**Version**: EKF2 v2.0  
**Last Updated**: 2024  
**License**: GNU GPL v3.0