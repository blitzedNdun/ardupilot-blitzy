# AP_AHRS Library

## Overview

The AP_AHRS (Attitude and Heading Reference System) library is the central navigation subsystem in ArduPilot that provides accurate attitude, heading, position, and velocity estimates for autonomous vehicle control. Operating as a multi-backend architecture, it seamlessly integrates data from inertial measurement units (IMUs), GPS receivers, magnetometers, barometers, and airspeed sensors to deliver robust state estimation across all vehicle types including fixed-wing aircraft, multirotors, helicopters, rovers, boats, and submarines.

**Key Capabilities:**
- **Multi-Backend Architecture**: Supports DCM, NavEKF2/3, External AHRS, and simulation backends
- **Sensor Fusion**: Advanced Extended Kalman Filter algorithms combining IMU, GPS, compass, and auxiliary sensors
- **Real-Time Performance**: Deterministic attitude updates at rates up to 400Hz with microsecond-level precision
- **Vehicle Agnostic**: Single codebase supporting all ArduPilot vehicle configurations
- **Safety Critical**: Comprehensive health monitoring, failsafe mechanisms, and error recovery procedures
- **High Accuracy**: RTK GPS integration providing centimeter-level position accuracy when available

## Architecture

### System Architecture Diagram

```mermaid
graph TB
    subgraph "AP_AHRS Frontend"
        AHRS[AP_AHRS Main Interface]
        API[Public API Layer]
        STATE[State Management]
    end
    
    subgraph "Backend Implementations"
        DCM[AP_AHRS_DCM<br/>Direction Cosine Matrix]
        EKF2[NavEKF2<br/>Extended Kalman Filter v2]
        EKF3[NavEKF3<br/>Extended Kalman Filter v3]
        EXT[AP_AHRS_External<br/>External Navigation]
        SIM[AP_AHRS_SIM<br/>Simulation Backend]
    end
    
    subgraph "Sensor Inputs"
        IMU[Inertial Measurement Unit<br/>Gyros + Accelerometers]
        GPS[Global Positioning System<br/>Position + Velocity]
        MAG[Magnetometer<br/>Heading Reference]
        BARO[Barometer<br/>Altitude Reference]
        FLOW[Optical Flow<br/>Visual Odometry]
        RANGE[Rangefinder<br/>Height Above Ground]
        AIR[Airspeed Sensor<br/>True Air Speed]
    end
    
    subgraph "Vehicle Applications"
        CONTROL[Flight Control Systems]
        NAV[Navigation & Mission]
        TELEM[Telemetry & Logging]
        FAIL[Failsafe Systems]
    end
    
    AHRS --> API
    API --> STATE
    
    STATE --> DCM
    STATE --> EKF2  
    STATE --> EKF3
    STATE --> EXT
    STATE --> SIM
    
    IMU --> DCM
    IMU --> EKF2
    IMU --> EKF3
    GPS --> EKF2
    GPS --> EKF3
    MAG --> DCM
    MAG --> EKF2
    BARO --> EKF2
    BARO --> EKF3
    FLOW --> EKF3
    RANGE --> EKF3
    AIR --> DCM
    AIR --> EKF2
    
    API --> CONTROL
    API --> NAV
    API --> TELEM
    API --> FAIL
```

### Backend Selection Strategy

The AHRS system automatically selects the most appropriate backend based on system configuration, sensor availability, and performance requirements:

| Backend | Primary Use Case | Sensors Required | Accuracy | CPU Usage |
|---------|------------------|------------------|----------|-----------|
| **NavEKF3** | Primary navigation with full sensor suite | IMU + GPS + Compass | Highest | High |
| **NavEKF2** | Legacy EKF support (deprecated) | IMU + GPS + Compass | High | Medium |
| **DCM** | Fallback when EKF unavailable | IMU + Compass | Medium | Low |
| **External** | External navigation systems | External nav device | Variable | Low |
| **Simulation** | SITL testing environment | Simulated sensors | Perfect | Low |

### Data Flow Architecture

```mermaid
flowchart LR
    subgraph "Sensor Processing Pipeline"
        A[Raw Sensor Data<br/>8kHz IMU, 10Hz GPS] --> B[Sensor Validation<br/>Range & Consistency Checks]
        B --> C[Backend Processing<br/>EKF/DCM Algorithms]
        C --> D[State Estimation<br/>Attitude, Position, Velocity]
        D --> E[Output Integration<br/>Unified State Vector]
    end
    
    subgraph "Health Monitoring"
        F[Sensor Health Checks] --> G[Backend Performance]
        G --> H[Automatic Failover]
        H --> I[Error Recovery]
    end
    
    subgraph "External Interfaces"
        J[Vehicle Control Systems] --> K[Navigation Algorithms]
        K --> L[Telemetry Systems]
        L --> M[Ground Control Station]
    end
    
    E --> J
    F --> B
    I --> C
```

## Key Components

### AP_AHRS Main Class

The `AP_AHRS` class serves as the primary interface providing a unified API for all navigation-related functionality:

**Core Responsibilities:**
- **Backend Management**: Automatic selection and switching between estimation backends
- **Sensor Integration**: Coordinating input from multiple sensor sources with health monitoring
- **State Publication**: Providing consistent attitude, position, and velocity estimates
- **Configuration Management**: Parameter-based system configuration and calibration
- **Safety Oversight**: Monitoring system health and triggering failsafe actions when necessary

**Key Methods:**

```cpp
/**
 * @brief Update the AHRS system with latest sensor data
 * @details This method should be called at the main loop rate (typically 400Hz)
 *          to maintain accurate state estimates. It processes new sensor data,
 *          runs the active backend algorithm, and updates all derived values.
 * 
 * @param skip_ins_update Set to true to skip inertial sensor updates (for testing)
 * 
 * @note This is called at main loop rate and must complete within 2.5ms
 * @warning Critical for vehicle stability - any blocking operations can cause crashes
 */
void update(bool skip_ins_update = false);

/**
 * @brief Get current vehicle attitude as Euler angles in radians
 * @details Returns the current roll, pitch, and yaw angles estimated by the
 *          active backend. Values are in body frame relative to NED earth frame.
 * 
 * @return float Roll angle in radians (-π to π)
 * @return float Pitch angle in radians (-π/2 to π/2)  
 * @return float Yaw angle in radians (0 to 2π)
 * 
 * @note Angles are in aerospace convention: roll right positive, pitch up positive
 * @warning Do not call faster than backend update rate to avoid stale data
 */
float get_roll_rad() const { return roll; }
float get_pitch_rad() const { return pitch; }
float get_yaw_rad() const { return yaw; }

/**
 * @brief Get current vehicle position estimate
 * @details Retrieves the latest position estimate from the active navigation backend.
 *          Position accuracy depends on available sensors and backend capabilities.
 * 
 * @param[out] loc Location structure populated with current position estimate
 * @return true if position estimate is valid and accurate enough for navigation
 * @return false if position estimate is unavailable or unreliable
 * 
 * @note GPS-based positions have ~2-5m accuracy, RTK can provide cm-level accuracy
 * @warning Always check return value before using position data for navigation
 */
bool get_location(Location &loc) const;

/**
 * @brief Get current velocity estimate in NED frame
 * @details Returns velocity estimate in North-East-Down coordinate system.
 *          Velocity estimates require inertial navigation backend (EKF2/3).
 * 
 * @param[out] vec Velocity vector in m/s [North, East, Down]
 * @return true if velocity estimate is available and valid
 * @return false if no inertial navigation available
 * 
 * @note Positive Down means descending, negative means climbing
 * @warning Velocity estimates may lag position by one update cycle
 */
bool get_velocity_NED(Vector3f &vec) const WARN_IF_UNUSED;
```

### Backend Architecture

#### NavEKF3 Backend (Primary)

The NavEKF3 backend represents the most advanced state estimation algorithm, implementing a comprehensive Extended Kalman Filter with the following capabilities:

**Features:**
- **24-State EKF**: Position, velocity, attitude, IMU biases, wind, and magnetic field states
- **Multi-Sensor Fusion**: GPS, IMU, compass, barometer, rangefinder, optical flow integration
- **Sensor Health Monitoring**: Automatic outlier detection and sensor failover
- **Innovation Monitoring**: Statistical consistency checks for all sensor measurements
- **Lane Switching**: Multiple parallel EKF instances with automatic best-lane selection

**Algorithm Overview:**
- **Prediction Step**: Uses IMU data to predict state evolution at 400Hz
- **Correction Step**: Updates state estimates when sensor measurements are available
- **Covariance Tracking**: Maintains uncertainty estimates for all state variables
- **Innovation Analysis**: Monitors measurement residuals for sensor fault detection

#### DCM Backend (Fallback)

The Direction Cosine Matrix backend provides a lightweight fallback estimation method:

**Features:**
- **Complementary Filtering**: Combines gyro integration with accelerometer and compass corrections
- **Low Computational Cost**: Suitable for resource-constrained hardware platforms
- **Proven Reliability**: Mature algorithm with extensive flight testing
- **Wind Estimation**: Basic wind speed and direction estimation for fixed-wing aircraft

**Use Cases:**
- EKF failsafe fallback mode
- Systems with limited computational resources
- Scenarios with poor GPS coverage

### Sensor Integration Framework

#### IMU Integration

The AHRS system interfaces with the inertial measurement unit through the AP_InertialSensor library:

```cpp
/**
 * @brief Process IMU sensor data for attitude estimation
 * @details Retrieves calibrated gyroscope and accelerometer data from the IMU,
 *          applies temperature compensation and bias correction, then feeds the
 *          processed data to the active estimation backend.
 * 
 * Data Processing Pipeline:
 * 1. Raw sensor readout at up to 8kHz
 * 2. Temperature compensation and bias correction
 * 3. Vibration monitoring and filtering
 * 4. Multi-IMU consistency checking
 * 5. Backend-specific processing (EKF prediction, DCM integration)
 * 
 * @note IMU data quality directly affects attitude estimation accuracy
 * @warning High vibration levels can degrade estimation performance
 */
```

**IMU Health Monitoring:**
- **Vibration Detection**: Monitors accelerometer data for excessive vibration
- **Consistency Checking**: Compares multiple IMU outputs for fault detection
- **Temperature Monitoring**: Tracks sensor temperature for stability assessment
- **Bias Estimation**: Continuously estimates and corrects for sensor biases

#### GPS Integration

GPS integration provides position and velocity references for inertial navigation:

```cpp
/**
 * @brief Integrate GPS measurements into navigation solution
 * @details Processes GPS position, velocity, and accuracy data from multiple
 *          GPS receivers, applies quality filtering, and incorporates measurements
 *          into the navigation filter with appropriate weighting.
 * 
 * Quality Metrics:
 * - Number of satellites in view (minimum 6 for velocity corrections)
 * - Horizontal Dilution of Precision (HDOP < 2.0 for navigation use)
 * - Ground speed consistency with inertial estimates
 * - Position accuracy reporting from receiver
 * 
 * @note RTK GPS can provide centimeter-level accuracy when available
 * @warning GPS outages trigger automatic fallback to dead reckoning
 */
```

**GPS Quality Assessment:**
- **Satellite Count**: Minimum threshold enforcement for reliable measurements
- **HDOP Monitoring**: Dilution of precision tracking for accuracy assessment
- **Innovation Analysis**: Comparison with inertial predictions for fault detection
- **Multi-GPS Blending**: Optimal combination of multiple GPS receivers when available

### Calibration Procedures

#### IMU Calibration

Inertial sensor calibration is critical for accurate attitude estimation:

**Accelerometer Calibration:**
1. **Six-Point Calibration**: Orient vehicle in each cardinal direction
2. **Bias Estimation**: Calculate zero-g offset for each axis
3. **Scale Factor Correction**: Determine sensitivity scaling factors
4. **Temperature Compensation**: Characterize bias drift with temperature

**Gyroscope Calibration:**
1. **Static Bias Estimation**: Measure rotation rate while stationary
2. **Temperature Characterization**: Map bias drift across operating temperature range
3. **Dynamic Validation**: Verify calibration during controlled rotation tests

#### Compass Calibration

Magnetometer calibration compensates for hard and soft iron distortions:

**Calibration Procedures:**
1. **Motor Calibration**: Map magnetic interference from motors and ESCs
2. **Onboard Calibration**: Compensate for vehicle magnetic field distortions
3. **Large Vehicle Calibration**: Extended procedure for vehicles with significant magnetic disturbance
4. **Compass-Motor Calibration**: Dynamic compensation based on motor current

```cpp
/**
 * @brief Perform compass calibration procedure
 * @details Guides user through magnetometer calibration to compensate for
 *          hard iron (bias) and soft iron (scale/rotation) distortions.
 * 
 * Calibration Steps:
 * 1. Collect magnetometer samples while rotating vehicle in all axes
 * 2. Fit ellipsoid to sample data to determine distortion parameters
 * 3. Calculate bias offsets and transformation matrix
 * 4. Validate calibration quality with consistency checks
 * 
 * @note Quality calibration requires smooth rotation in all orientations
 * @warning Poor calibration can cause navigation errors and instability
 */
```

## Integration Guide

### Basic Integration

To use the AHRS system in vehicle code:

```cpp
#include <AP_AHRS/AP_AHRS.h>

// Get singleton instance
AP_AHRS &ahrs = AP::ahrs();

// In setup() function
void setup() {
    // Initialize AHRS system
    ahrs.init();
    
    // Set vehicle class for algorithm optimization
    ahrs.set_vehicle_class(AP_AHRS::VehicleClass::COPTER);
    
    // Enable wind estimation for fixed-wing
    ahrs.set_wind_estimation_enabled(true);
}

// In main loop (400Hz typical)
void loop() {
    // Update AHRS with latest sensor data
    ahrs.update();
    
    // Get current attitude
    float roll = ahrs.get_roll_rad();
    float pitch = ahrs.get_pitch_rad();
    float yaw = ahrs.get_yaw_rad();
    
    // Get position if available
    Location current_pos;
    if (ahrs.get_location(current_pos)) {
        // Use position for navigation
        navigate_to_waypoint(current_pos);
    }
    
    // Check system health
    if (!ahrs.healthy()) {
        // Handle AHRS failure
        trigger_failsafe();
    }
}
```

### Advanced Integration

For advanced applications requiring detailed state information:

```cpp
// Get detailed navigation state
Vector3f velocity_ned;
if (ahrs.get_velocity_NED(velocity_ned)) {
    float ground_speed = velocity_ned.xy().length();
    float climb_rate = -velocity_ned.z;  // NED convention: down is positive
}

// Get wind estimate for flight planning
Vector3f wind_vector;
if (ahrs.wind_estimate(wind_vector)) {
    float wind_speed = wind_vector.xy().length();
    float wind_direction = degrees(atan2f(-wind_vector.y, -wind_vector.x));
}

// Monitor estimation quality
float roll_pitch_error = ahrs.get_error_rp();
float yaw_error = ahrs.get_error_yaw();

// Get filter status for diagnostics
nav_filter_status filter_status;
if (ahrs.get_filter_status(filter_status)) {
    bool using_gps = filter_status.flags.using_gps;
    bool attitude_valid = filter_status.flags.attitude;
    bool position_valid = filter_status.flags.horiz_pos_abs;
}
```

### Parameter Configuration

Key parameters for AHRS system configuration:

| Parameter | Default | Description | Range | Usage |
|-----------|---------|-------------|-------|-------|
| **AHRS_EKF_TYPE** | 3 | Backend selection | 0-11 | 3=EKF3 (recommended) |
| **AHRS_GPS_GAIN** | 1.0 | GPS weighting in DCM | 0.0-1.0 | Higher = more GPS influence |
| **AHRS_YAW_P** | 0.2 | Yaw correction gain | 0.1-0.4 | Higher = faster yaw tracking |
| **AHRS_RP_P** | 0.2 | Roll/pitch correction gain | 0.1-0.4 | Higher = faster attitude correction |
| **AHRS_WIND_MAX** | 0 | Maximum wind speed | 0-127 m/s | Airspeed sensor validation |
| **AHRS_TRIM_X** | 0 | Roll trim offset | ±0.1745 rad | Compensates for mounting errors |
| **AHRS_TRIM_Y** | 0 | Pitch trim offset | ±0.1745 rad | Compensates for mounting errors |

## Safety and Failsafe Systems

### Health Monitoring

The AHRS system implements comprehensive health monitoring to detect and respond to sensor failures:

**Sensor Health Checks:**
- **IMU Monitoring**: Vibration levels, temperature stability, consistency between multiple units
- **GPS Health**: Satellite count, HDOP values, velocity consistency, position jumps
- **Compass Monitoring**: Magnetic field strength, consistency between multiple compasses
- **Innovation Analysis**: Statistical validation of sensor measurements against predictions

**Automatic Failover Mechanisms:**

```mermaid
stateDiagram-v2
    [*] --> EKF3_Primary: System Start
    EKF3_Primary --> EKF3_Backup: Primary EKF Failure
    EKF3_Primary --> EKF2_Fallback: EKF3 Unavailable
    EKF3_Primary --> DCM_Fallback: All EKF Failed
    
    EKF3_Backup --> EKF3_Primary: Primary Recovered
    EKF3_Backup --> DCM_Fallback: All EKF Failed
    
    EKF2_Fallback --> EKF3_Primary: EKF3 Recovered
    EKF2_Fallback --> DCM_Fallback: EKF2 Failed
    
    DCM_Fallback --> EKF3_Primary: EKF Recovered
    DCM_Fallback --> Emergency_Mode: DCM Failed
    
    Emergency_Mode --> [*]: System Restart Required
    
    note right of EKF3_Primary
        Primary navigation mode
        Full sensor fusion
        Highest accuracy
    end note
    
    note right of DCM_Fallback
        Basic attitude estimation
        Reduced accuracy
        Safety fallback
    end note
```

### Pre-Arm Safety Checks

Before vehicle arming, the AHRS performs comprehensive safety validation:

```cpp
/**
 * @brief Perform pre-arm safety checks
 * @details Validates all critical AHRS components before allowing vehicle operation.
 *          Checks sensor health, calibration status, and estimation quality.
 * 
 * @param requires_position True if horizontal position estimate required for mission
 * @param[out] failure_msg Buffer for error message if checks fail
 * @param failure_msg_len Size of failure message buffer
 * @return true if all checks pass and vehicle is safe to arm
 * @return false if critical issues detected
 * 
 * Checks Performed:
 * - IMU calibration and health status
 * - Compass calibration and magnetic field strength
 * - GPS accuracy and satellite count (if position required)
 * - Backend consistency and initialization status
 * - Attitude estimation accuracy within acceptable limits
 * 
 * @note Vehicle will not arm until all critical checks pass
 * @warning Bypassing these checks can result in vehicle loss or injury
 */
bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const;
```

**Pre-Arm Check Categories:**

1. **IMU Validation:**
   - Calibration completeness and quality
   - Sensor temperature stability
   - Vibration levels within acceptable range
   - Multi-IMU consistency (if available)

2. **Compass Validation:**
   - Calibration quality and completeness
   - Magnetic field strength in expected range
   - Consistency between multiple compasses
   - Interference detection from motors/electronics

3. **GPS Validation:**
   - Minimum satellite count for navigation
   - Horizontal accuracy within requirements
   - 3D fix availability for altitude reference
   - Velocity consistency with inertial estimates

4. **Backend Validation:**
   - Active backend initialization complete
   - Attitude estimates stable and consistent
   - Position estimates within accuracy requirements
   - No critical sensor failures detected

### Error Recovery Procedures

When sensor failures or estimation problems are detected, the AHRS implements hierarchical recovery:

**Level 1 - Sensor Switching:**
- Switch to backup IMU if primary fails
- Use secondary GPS receiver if available
- Activate backup compass for heading reference

**Level 2 - Backend Switching:**
- Switch from EKF3 to EKF2 if performance degrades
- Fall back to DCM if all EKF instances fail
- Maintain basic attitude estimation for vehicle control

**Level 3 - Emergency Procedures:**
- Trigger vehicle failsafe if attitude estimation fails
- Initiate emergency landing or return-to-launch
- Log critical failure information for analysis

## Performance Characteristics

### Accuracy Specifications

The AHRS system provides the following typical accuracy under normal operating conditions:

| Measurement Type | Accuracy (1σ) | Conditions | Backend |
|------------------|---------------|------------|---------|
| **Attitude (Roll/Pitch)** | ±2° | Low vibration, calibrated IMU | EKF3 |
| **Heading (Yaw)** | ±5° | Calibrated compass, no interference | EKF3 |
| **Position (Horizontal)** | ±2-5m | Good GPS conditions (HDOP < 2) | EKF3 |
| **Position (RTK)** | ±0.1m | RTK base station available | EKF3 |
| **Velocity (Horizontal)** | ±0.5m/s | GPS velocity available | EKF3 |
| **Altitude (GPS)** | ±3-5m | GPS altitude reference | EKF3 |
| **Altitude (Barometric)** | ±1m | Stable atmospheric conditions | EKF3 |

### Update Rates and Timing

The AHRS system operates with deterministic timing requirements:

| Function | Update Rate | Latency | CPU Usage |
|----------|-------------|---------|-----------|
| **IMU Processing** | 400-8000Hz | <1ms | Medium |
| **Attitude Estimation** | 400Hz | <2ms | High |
| **Position Estimation** | 50Hz | <5ms | Medium |
| **GPS Integration** | 5-25Hz | <10ms | Low |
| **Compass Integration** | 75Hz | <5ms | Low |
| **Health Monitoring** | 10Hz | <1ms | Low |

### Memory Usage

Typical memory footprint on ARM Cortex-M4 processor:

- **Static RAM**: ~8KB for state variables and buffers
- **Dynamic RAM**: ~12KB for EKF covariance matrices and history buffers
- **Flash Memory**: ~45KB for all backends and algorithms
- **Parameter Storage**: ~1KB in EEPROM for configuration

## Troubleshooting Guide

### Common Issues and Solutions

#### Poor Attitude Estimation

**Symptoms:**
- Unstable flight behavior
- Oscillations in stabilized modes
- Poor performance in autonomous flight

**Diagnosis:**
- Check IMU vibration levels in flight logs
- Verify IMU calibration quality
- Monitor attitude estimation errors
- Check for interference sources

**Solutions:**
- Improve vibration isolation of flight controller
- Recalibrate IMUs on stable surface
- Check propeller balance and motor alignment
- Relocate sources of magnetic or electrical interference

#### GPS Navigation Problems

**Symptoms:**
- Poor position hold performance
- Waypoint navigation errors  
- "GPS Glitch" messages

**Diagnosis:**
- Monitor GPS satellite count and HDOP
- Check GPS antenna placement and shielding
- Analyze GPS velocity consistency
- Review EKF innovation messages

**Solutions:**
- Relocate GPS antenna away from interference sources
- Upgrade to multi-constellation GPS receiver
- Implement RTK corrections for precision applications
- Add secondary GPS receiver for redundancy

#### Compass Calibration Issues

**Symptoms:**
- Poor heading accuracy
- Toilet bowling in position hold
- Navigation errors in GPS modes

**Diagnosis:**
- Check compass calibration quality
- Monitor compass health messages
- Test for magnetic interference
- Verify compass-motor calibration

**Solutions:**
- Perform comprehensive compass calibration
- Relocate compass away from interference sources
- Complete compass-motor calibration procedure
- Consider using external compass module

### Diagnostic Tools

#### Log Analysis

The AHRS system provides extensive logging for post-flight analysis:

**Key Log Messages:**
- **AHRS**: Primary attitude and position estimates
- **AHRS2**: Secondary estimator outputs for comparison
- **EKF1-5**: Detailed EKF performance metrics
- **GPS**: GPS receiver status and measurements
- **IMU**: Inertial sensor data and health

**Analysis Procedures:**
1. **Load flight log in Mission Planner or MAVExplorer**
2. **Check AHRS health indicators throughout flight**
3. **Compare primary and secondary estimates for consistency**
4. **Monitor sensor health and innovation residuals**
5. **Identify correlation between sensor issues and flight problems**

#### Real-Time Monitoring

**Mission Planner HUD:**
- Attitude indicators for roll, pitch, yaw
- GPS status including satellite count and HDOP
- EKF status flags and health indicators
- Compass heading and magnetic field strength

**MAVLink Messages:**
- `ATTITUDE`: Current attitude estimates
- `GLOBAL_POSITION_INT`: Position and altitude
- `GPS_RAW_INT`: Raw GPS measurements
- `VIBRATION`: IMU vibration levels
- `EKF_STATUS_REPORT`: Detailed EKF health

### Parameter Tuning Guidelines

#### EKF Tuning Parameters

For advanced users requiring custom tuning:

| Parameter Group | Purpose | Tuning Guidelines |
|----------------|---------|-------------------|
| **EKF3_GYRO_P_NSE** | Gyro process noise | Increase if attitude drifts, decrease if noisy |
| **EKF3_ACC_P_NSE** | Accelerometer noise | Increase for high vibration environments |
| **EKF3_GPS_P_NSE** | GPS position noise | Match to actual GPS accuracy |
| **EKF3_VEL_I_GATE** | Velocity innovation gate | Tighten for better outlier rejection |
| **EKF3_POS_I_GATE** | Position innovation gate | Adjust based on GPS quality |

#### DCM Tuning Parameters

For systems using DCM backend:

| Parameter | Default | Tuning Notes |
|-----------|---------|--------------|
| **AHRS_RP_P** | 0.2 | Increase for faster attitude correction |
| **AHRS_YAW_P** | 0.2 | Increase for faster heading tracking |
| **AHRS_GPS_GAIN** | 1.0 | Reduce if GPS causes attitude instability |

## API Reference

### Core Public Methods

#### State Estimation

```cpp
/**
 * @brief Get rotation matrix from body to NED frame
 * @return 3x3 rotation matrix for coordinate transformations
 * @note Matrix represents current vehicle attitude
 * @warning Do not modify returned matrix - it is read-only
 */
const Matrix3f &get_rotation_body_to_ned(void) const;

/**
 * @brief Get current quaternion representing vehicle attitude  
 * @param[out] quat Quaternion from NED to body frame
 * @return true if quaternion is valid
 * @note Quaternion normalized and represents current attitude
 * @warning Check return value before using quaternion
 */
bool get_quaternion(Quaternion &quat) const WARN_IF_UNUSED;

/**
 * @brief Get relative position from home location
 * @param[out] vec Position vector in meters [North, East, Down]
 * @return true if position estimate available
 * @note Home location set during arming process
 * @warning Requires GPS or external position source
 */
bool get_relative_position_NED_home(Vector3f &vec) const WARN_IF_UNUSED;
```

#### Wind Estimation

```cpp
/**
 * @brief Get current wind estimate vector
 * @param[out] wind Wind vector in m/s [North, East, Up]
 * @return true if wind estimate is available and valid
 * @note Wind estimation requires airspeed sensor or synthetic airspeed
 * @warning Wind estimates may take time to converge after takeoff
 */
bool wind_estimate(Vector3f &wind) const;

/**
 * @brief Calculate alignment of heading with wind direction
 * @param heading_deg Heading in degrees
 * @return 1.0 for head-wind, -1.0 for tail-wind, 0.0 for cross-wind
 * @note Useful for optimizing flight paths and energy management
 */
float wind_alignment(const float heading_deg) const;
```

#### System Health

```cpp
/**
 * @brief Check overall AHRS system health
 * @return true if all critical components functioning normally
 * @note Health check includes sensor status and estimation quality
 * @warning Vehicle should not be operated if health check fails
 */
bool healthy() const;

/**
 * @brief Check if system has completed initialization
 * @return true if AHRS is fully initialized and ready for operation
 * @note Initialization includes sensor calibration and backend startup
 * @warning Do not use estimates until initialization complete
 */
bool initialised() const;

/**
 * @brief Get detailed filter status information
 * @param[out] status Structure containing detailed status flags
 * @return true if status information is available
 * @note Provides detailed diagnostics for troubleshooting
 */
bool get_filter_status(nav_filter_status &status) const;
```

### Configuration Methods

```cpp
/**
 * @brief Set vehicle class for algorithm optimization
 * @param vclass Vehicle type (COPTER, FIXED_WING, GROUND, etc.)
 * @note Optimizes algorithms for specific vehicle characteristics
 * @warning Must be set before initialization for proper optimization
 */
void set_vehicle_class(VehicleClass vclass);

/**
 * @brief Enable or disable wind estimation
 * @param b True to enable wind estimation
 * @note Wind estimation improves navigation accuracy for fixed-wing
 * @warning May increase CPU usage on resource-constrained systems
 */
void set_wind_estimation_enabled(bool b);

/**
 * @brief Set home location for relative navigation
 * @param loc Location structure with home position
 * @return true if home location set successfully
 * @note Home location used as reference for relative positioning
 * @warning Should only be set when vehicle is stationary at desired home location
 */
bool set_home(const Location &loc) WARN_IF_UNUSED;
```

## Examples

### Basic Vehicle Integration

```cpp
// File: BasicAHRSExample.cpp
#include <AP_AHRS/AP_AHRS.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Compass/AP_Compass.h>

class BasicVehicle {
private:
    AP_AHRS &ahrs = AP::ahrs();
    
public:
    void setup() {
        // Initialize AHRS subsystem
        ahrs.init();
        
        // Configure for multirotor operation
        ahrs.set_vehicle_class(AP_AHRS::VehicleClass::COPTER);
        
        // Enable wind estimation for better navigation
        ahrs.set_wind_estimation_enabled(true);
        
        // Wait for initialization to complete
        while (!ahrs.initialised()) {
            hal.scheduler->delay(100);
        }
        
        printf("AHRS initialization complete\n");
    }
    
    void main_loop() {
        // Update AHRS with latest sensor data
        ahrs.update();
        
        // Get current attitude for stabilization
        float roll = ahrs.get_roll_rad();
        float pitch = ahrs.get_pitch_rad();
        float yaw = ahrs.get_yaw_rad();
        
        // Use attitude for flight control
        update_attitude_control(roll, pitch, yaw);
        
        // Get position for navigation (if available)
        Location current_pos;
        if (ahrs.get_location(current_pos)) {
            update_position_control(current_pos);
        }
        
        // Monitor system health
        if (!ahrs.healthy()) {
            printf("AHRS health warning!\n");
            handle_ahrs_failure();
        }
    }
    
private:
    void update_attitude_control(float roll, float pitch, float yaw) {
        // Implement attitude control using AHRS estimates
        // This would interface with motor control systems
    }
    
    void update_position_control(const Location &pos) {
        // Implement position control using AHRS position
        // This would interface with navigation systems
    }
    
    void handle_ahrs_failure() {
        // Implement failsafe procedures for AHRS failure
        // Could trigger emergency landing or return-to-launch
    }
};
```

### Advanced Navigation Integration

```cpp
// File: AdvancedNavigationExample.cpp
#include <AP_AHRS/AP_AHRS.h>

class AdvancedNavigator {
private:
    AP_AHRS &ahrs = AP::ahrs();
    Location home_location;
    
public:
    void setup() {
        ahrs.init();
        ahrs.set_vehicle_class(AP_AHRS::VehicleClass::FIXED_WING);
        
        // Wait for GPS lock before setting home
        while (!wait_for_gps_lock()) {
            hal.scheduler->delay(1000);
        }
        
        // Set home location for relative navigation
        Location current_loc;
        if (ahrs.get_location(current_loc)) {
            if (ahrs.set_home(current_loc)) {
                home_location = current_loc;
                printf("Home location set\n");
            }
        }
    }
    
    void navigation_update() {
        ahrs.update();
        
        // Get comprehensive navigation state
        Vector3f position_ned;
        Vector3f velocity_ned;
        Vector3f wind_vector;
        
        if (ahrs.get_relative_position_NED_home(position_ned) &&
            ahrs.get_velocity_NED(velocity_ned) &&
            ahrs.wind_estimate(wind_vector)) {
            
            // Calculate navigation parameters
            float distance_home = position_ned.xy().length();
            float bearing_home = degrees(atan2f(position_ned.y, position_ned.x));
            float ground_speed = velocity_ned.xy().length();
            float wind_speed = wind_vector.xy().length();
            
            // Optimize flight path based on wind
            float heading = ahrs.get_yaw_deg();
            float wind_alignment = ahrs.wind_alignment(heading);
            
            printf("Nav State: Dist=%.1fm, Bear=%.0f°, GS=%.1fm/s, Wind=%.1fm/s, Align=%.2f\n",
                   distance_home, bearing_home, ground_speed, wind_speed, wind_alignment);
                   
            // Use navigation data for path planning
            plan_optimal_route(position_ned, velocity_ned, wind_vector);
        }
        
        // Monitor estimation quality
        float rp_error = ahrs.get_error_rp();
        float yaw_error = ahrs.get_error_yaw();
        
        if (rp_error > radians(10) || yaw_error > radians(20)) {
            printf("Navigation accuracy degraded - errors: RP=%.1f°, Yaw=%.1f°\n",
                   degrees(rp_error), degrees(yaw_error));
        }
    }
    
private:
    bool wait_for_gps_lock() {
        Location loc;
        return ahrs.get_location(loc);
    }
    
    void plan_optimal_route(const Vector3f &pos, const Vector3f &vel, const Vector3f &wind) {
        // Implement advanced route planning using wind information
        // This could optimize for minimum time, energy, or other criteria
    }
};
```

## Testing

### Unit Test Framework

The AP_AHRS library includes comprehensive unit tests to validate functionality:

```cpp
// File: test_ap_ahrs.cpp
#include <AP_gtest.h>
#include <AP_AHRS/AP_AHRS.h>

class TestAHRS : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize test environment
        ahrs = AP::ahrs();
        ahrs->init();
    }
    
    AP_AHRS *ahrs;
};

TEST_F(TestAHRS, AttitudeEstimation) {
    // Test attitude estimation accuracy
    float roll = ahrs->get_roll_rad();
    float pitch = ahrs->get_pitch_rad();
    float yaw = ahrs->get_yaw_rad();
    
    // Verify angles are within valid range
    EXPECT_GE(roll, -M_PI);
    EXPECT_LE(roll, M_PI);
    EXPECT_GE(pitch, -M_PI_2);
    EXPECT_LE(pitch, M_PI_2);
    EXPECT_GE(yaw, 0);
    EXPECT_LE(yaw, 2*M_PI);
}

TEST_F(TestAHRS, PositionEstimation) {
    Location pos;
    bool pos_valid = ahrs->get_location(pos);
    
    if (pos_valid) {
        // Verify position is reasonable
        EXPECT_GE(pos.lat, -90*1e7);
        EXPECT_LE(pos.lat, 90*1e7);
        EXPECT_GE(pos.lng, -180*1e7);
        EXPECT_LE(pos.lng, 180*1e7);
    }
}

TEST_F(TestAHRS, HealthMonitoring) {
    // System should start in healthy state
    EXPECT_TRUE(ahrs->initialised());
    
    // Health should be reported correctly
    bool healthy = ahrs->healthy();
    EXPECT_TRUE(healthy);
}
```

### SITL Testing

The Software-In-The-Loop simulator provides comprehensive testing capabilities:

```bash
# Start SITL with specific vehicle type
sim_vehicle.py -v ArduCopter --console --map

# Test AHRS functionality
param set AHRS_EKF_TYPE 3
param set SIM_GPS_DISABLE 0
arm throttle
takeoff 10

# Monitor AHRS performance
status ahrs
watch AHRS.Roll AHRS.Pitch AHRS.Yaw
watch GPS.Status GPS.NSats GPS.HDop
```

## Integration with Extended Kalman Filters

### EKF2/EKF3 Integration Architecture

The AP_AHRS system serves as the primary interface to ArduPilot's Advanced Extended Kalman Filter implementations:

```mermaid
graph TB
    subgraph "AHRS Frontend"
        AHRS[AP_AHRS Interface]
        BACKEND[Backend Selection Logic]
        STATE[State Management]
    end
    
    subgraph "EKF Backends"
        EKF2[NavEKF2<br/>Legacy EKF Implementation]
        EKF3[NavEKF3<br/>Advanced EKF Implementation]
    end
    
    subgraph "EKF Core Functions"
        PRED[Prediction Step<br/>IMU Integration]
        CORR[Correction Step<br/>Sensor Updates]
        COV[Covariance Update<br/>Uncertainty Tracking]
        HEALTH[Health Monitoring<br/>Innovation Analysis]
    end
    
    subgraph "Sensor Fusion Pipeline"
        IMU_PROC[IMU Processing<br/>400-8000Hz]
        GPS_PROC[GPS Processing<br/>5-25Hz]
        MAG_PROC[Magnetometer<br/>75Hz]
        BARO_PROC[Barometer<br/>25Hz]
        AUX_PROC[Auxiliary Sensors<br/>Variable Rates]
    end
    
    AHRS --> BACKEND
    BACKEND --> EKF2
    BACKEND --> EKF3
    
    EKF2 --> PRED
    EKF3 --> PRED
    EKF2 --> CORR
    EKF3 --> CORR
    
    PRED --> COV
    CORR --> COV
    COV --> HEALTH
    
    IMU_PROC --> PRED
    GPS_PROC --> CORR
    MAG_PROC --> CORR
    BARO_PROC --> CORR
    AUX_PROC --> CORR
```

### EKF State Vector

The Extended Kalman Filter maintains a comprehensive 24-state vector:

| State Index | Variable | Description | Units |
|-------------|----------|-------------|-------|
| 0-2 | Position NED | North, East, Down position | meters |
| 3-5 | Velocity NED | North, East, Down velocity | m/s |
| 6-9 | Quaternion | Attitude quaternion (w,x,y,z) | dimensionless |
| 10-12 | Gyro Bias | Gyroscope bias offsets | rad/s |
| 13-15 | Velocity Scale | Velocity measurement scale factors | dimensionless |
| 16-18 | Wind Velocity | North, East, Down wind velocity | m/s |
| 19-21 | Earth Mag Field | Magnetic field in NED frame | gauss |
| 22-24 | Body Mag Field | Magnetic field in body frame | gauss |

**State Prediction Equations:**
```cpp
/**
 * @brief EKF prediction step using IMU measurements
 * @details Propagates state estimates forward in time using gyroscope and
 *          accelerometer measurements. Updates position, velocity, and attitude
 *          while tracking estimation uncertainty through covariance propagation.
 * 
 * Process Model:
 * - Position: p_k+1 = p_k + v_k * dt + 0.5 * a_k * dt²
 * - Velocity: v_k+1 = v_k + a_k * dt  
 * - Attitude: q_k+1 = q_k ⊗ exp(0.5 * ω_k * dt)
 * - Biases: Modeled as random walk processes
 * 
 * @param imu_sample Latest IMU measurement data
 * @param dt Time step since last prediction
 * 
 * @note Called at IMU sample rate (typically 400Hz)
 * @warning Prediction accuracy depends on IMU calibration quality
 */
void predict_state(const imu_sample_s &imu_sample, float dt);
```

### Sensor Fusion Implementation

#### GPS Measurement Update

```cpp
/**
 * @brief Integrate GPS position and velocity measurements
 * @details Updates EKF state estimates using GPS position and velocity data.
 *          Applies measurement noise models and performs innovation consistency checks.
 * 
 * Measurement Model:
 * - GPS Position: h_pos = R_ned_to_ecef * (p_ned + p_origin)
 * - GPS Velocity: h_vel = R_ned_to_ecef * v_ned
 * 
 * @param gps_sample GPS measurement data including position, velocity, accuracy
 * 
 * Innovation Analysis:
 * - Calculates residual between predicted and measured values
 * - Normalizes by innovation covariance for consistency checking
 * - Rejects measurements with excessive innovation values
 * 
 * @note GPS measurements typically available at 5-25Hz
 * @warning Poor GPS accuracy can degrade navigation performance
 */
void fuse_gps_measurements(const gps_sample_s &gps_sample);
```

#### Magnetometer Heading Correction

```cpp
/**
 * @brief Fuse magnetometer measurements for heading reference
 * @details Uses earth's magnetic field measurements to constrain heading drift.
 *          Implements declination correction and bias estimation.
 * 
 * Measurement Model:
 * - Expected magnetic field: h_mag = R_body_to_ned^T * B_earth + B_bias
 * - Innovation: y = B_measured - h_mag
 * 
 * @param mag_sample Magnetometer measurement in body frame
 * 
 * Bias Estimation:
 * - Continuously estimates hard-iron and soft-iron effects
 * - Adapts to changing magnetic environment
 * - Provides magnetic declination correction
 * 
 * @note Magnetometer updates at ~75Hz typical rate
 * @warning Magnetic interference can cause heading errors
 */
void fuse_magnetometer(const mag_sample_s &mag_sample);
```

#### Innovation Monitoring and Fault Detection

The EKF implements sophisticated fault detection through innovation analysis:

```cpp
/**
 * @brief Monitor sensor innovations for fault detection
 * @details Analyzes measurement residuals to detect sensor faults, GPS glitches,
 *          and estimation degradation. Implements statistical tests for consistency.
 * 
 * Innovation Tests:
 * - Chi-squared test for measurement consistency
 * - Successive innovation magnitude checks
 * - Cross-sensor consistency validation
 * - Temporal innovation sequence analysis
 * 
 * @return Sensor health status flags indicating detected faults
 * 
 * Fault Response:
 * - Automatic sensor rejection for failed consistency tests
 * - Backup sensor activation when available
 * - EKF reset triggers for severe divergence
 * - Vehicle failsafe activation for critical failures
 * 
 * @note Innovation monitoring runs at each measurement update
 * @warning Conservative tuning may reject valid measurements in challenging conditions
 */
uint32_t check_sensor_innovations();
```

### EKF Performance Optimization

#### Computational Efficiency

The EKF implementation optimizes computational performance through several techniques:

**Matrix Operations:**
- **Sparse Matrix Utilization**: Exploits sparsity in state transition and measurement matrices
- **Cholesky Decomposition**: Efficient covariance matrix updates using square-root filtering
- **Sequential Processing**: Processes scalar measurements to minimize matrix inversions
- **Numerical Conditioning**: Maintains numerical stability through careful matrix operations

**Memory Management:**
- **Fixed-Size Buffers**: Pre-allocated memory for all EKF data structures
- **Circular Buffers**: Efficient storage of measurement history for delayed processing
- **Compressed Storage**: Optimized storage formats for covariance matrices
- **Stack Optimization**: Minimizes stack usage for embedded system compatibility

#### Real-Time Performance

```cpp
/**
 * @brief EKF real-time performance monitoring
 * @details Tracks computational load and timing to ensure real-time operation.
 *          Monitors prediction and correction step execution times.
 * 
 * Performance Metrics:
 * - Prediction step timing (target <1ms at 400Hz)
 * - Correction step timing (target <5ms worst case)
 * - Total CPU utilization for EKF processing
 * - Memory allocation and usage patterns
 * 
 * @note Performance monitoring has minimal overhead (<0.1% CPU)
 * @warning Performance degradation may indicate tuning issues or hardware limitations
 */
struct ekf_perf_s {
    uint32_t prediction_time_us;    // Microseconds for prediction step
    uint32_t correction_time_us;    // Microseconds for correction step  
    uint32_t total_time_us;         // Total EKF processing time
    float cpu_utilization;          // Percentage of available CPU time
    uint16_t memory_usage_kb;       // Memory usage in kilobytes
};
```

## Contributors and Acknowledgments

The AP_AHRS library represents the collaborative effort of the ArduPilot development community over more than a decade of continuous development and refinement.

**Core Contributors:**
- **Andrew Tridgell**: Original DCM implementation and AHRS architecture design
- **Paul Riseborough**: NavEKF2 and NavEKF3 development, advanced sensor fusion algorithms
- **Leonard Hall**: Flight control integration and vehicle-specific optimizations
- **Peter Barker**: Testing framework, continuous integration, and quality assurance
- **Michael du Breuil**: Modern C++ refactoring and performance optimizations

**Community Contributors:**
The AP_AHRS system has benefited from contributions by hundreds of developers worldwide, including hardware manufacturers, research institutions, and individual enthusiasts who have provided testing, bug reports, documentation, and feature enhancements.

**Research Foundations:**
The algorithms implemented in AP_AHRS build upon decades of research in optimal filtering, sensor fusion, and inertial navigation systems from academic institutions and industry research laboratories worldwide.

---

**Source Code Location**: `libraries/AP_AHRS/`  
**Documentation Version**: 4.5.0  
**Last Updated**: 2024  
**License**: GPLv3

For the latest documentation and updates, visit: https://ardupilot.org/dev/docs/ahrs-navekf.html