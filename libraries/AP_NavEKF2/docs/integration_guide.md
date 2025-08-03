# AP_NavEKF2 Integration Guide

## Table of Contents
1. [Introduction](#introduction)
2. [Architecture Overview](#architecture-overview)
3. [Frontend-Backend Architecture](#frontend-backend-architecture)
4. [Initialization Procedures](#initialization-procedures)
5. [Real-Time Update Cycle Integration](#real-time-update-cycle-integration)
6. [Sensor Data Acquisition](#sensor-data-acquisition)
7. [Output Interfaces](#output-interfaces)
8. [Health Monitoring and Pre-Arm Checks](#health-monitoring-and-pre-arm-checks)
9. [Vehicle-Specific Integration](#vehicle-specific-integration)
10. [Integration Patterns](#integration-patterns)
11. [Troubleshooting](#troubleshooting)

## Introduction

The AP_NavEKF2 (Navigation Extended Kalman Filter 2) is a critical component of the ArduPilot autopilot system that provides real-time state estimation for autonomous vehicle navigation. This guide details how EKF2 integrates with other ArduPilot subsystems to deliver accurate position, velocity, and attitude estimates essential for flight control, mission execution, and safety systems.

### Purpose and Scope

This integration guide covers:
- **System Architecture**: Frontend-backend design pattern and multi-core EKF management
- **Integration Procedures**: Initialization sequences and real-time operation cycles
- **Interface Design**: Sensor input processing and control output generation
- **Cross-Module Patterns**: Communication with flight control, telemetry, and logging systems
- **Vehicle Adaptation**: Platform-specific configuration and operation modes

### Key Integration Points

EKF2 integrates with these core ArduPilot subsystems:

| Subsystem | Integration Type | Data Flow | Critical Dependency |
|-----------|------------------|-----------|-------------------|
| **AP_AHRS** | State Provider | EKF2 → AHRS | Primary attitude/position source |
| **AP_DAL** | Sensor Interface | DAL → EKF2 | All sensor data acquisition |
| **AP_Scheduler** | Real-Time Tasks | Scheduler → EKF2 | Deterministic update timing |
| **Flight Control** | Navigation Data | EKF2 → Controllers | Position/velocity feedback |
| **GCS_MAVLink** | Telemetry | EKF2 → MAVLink | Status and diagnostics |
| **AP_Logger** | Data Recording | EKF2 → Logger | Performance monitoring |

## Architecture Overview

### System Design Philosophy

AP_NavEKF2 implements a **24-state Extended Kalman Filter** based on quaternion attitude parameterization, providing robust state estimation for autonomous navigation across diverse vehicle platforms. The architecture emphasizes:

- **Deterministic Performance**: Real-time operation with predictable timing characteristics
- **Multi-Platform Support**: Unified codebase supporting copters, planes, rovers, and marine vehicles
- **Fault Tolerance**: Multiple EKF core instances with automatic failover capability
- **Sensor Fusion**: Integration of GPS, IMU, compass, barometer, and auxiliary sensors

### Core Components

```mermaid
graph TB
    subgraph "AP_NavEKF2 Architecture"
        Frontend[NavEKF2 Frontend<br/>Parameter Management<br/>Core Coordination]
        
        subgraph "EKF Core Instances"
            Core0[NavEKF2_core #0<br/>Primary Navigation]
            Core1[NavEKF2_core #1<br/>Backup Navigation]
            Core2[NavEKF2_core #2<br/>Tertiary Navigation]
        end
        
        subgraph "Data Interfaces"
            DAL[AP_DAL<br/>Sensor Abstraction]
            AHRS[AP_AHRS<br/>Attitude Interface]
            Vehicle[Vehicle Control<br/>Systems]
        end
    end
    
    DAL --> Frontend
    Frontend --> Core0
    Frontend --> Core1
    Frontend --> Core2
    
    Core0 --> AHRS
    Core1 --> AHRS
    Core2 --> AHRS
    
    AHRS --> Vehicle
    
    style Frontend fill:#e1f5fe
    style Core0 fill:#f3e5f5
    style Core1 fill:#fff3e0
    style Core2 fill:#e8f5e8
```

### State Vector Composition

The EKF2 maintains a 24-state vector encompassing complete vehicle navigation state:

| State Index | Description | Units | Critical for |
|-------------|-------------|-------|-------------|
| **0-3** | Attitude quaternion (w,x,y,z) | Dimensionless | Flight control stability |
| **4-6** | Velocity North-East-Down | m/s | Navigation and guidance |
| **7-9** | Position North-East-Down | m | Waypoint navigation |
| **10-12** | IMU delta angle bias | rad | Sensor calibration |
| **13-15** | IMU delta velocity bias | m/s | Acceleration estimation |
| **16-18** | Earth magnetic field NED | gauss | Compass calibration |
| **19-21** | Body magnetic field XYZ | gauss | Magnetic interference |
| **22-23** | Wind velocity North-East | m/s | Airspeed estimation |

## Frontend-Backend Architecture

### Design Pattern Implementation

EKF2 employs a **frontend-backend pattern** that separates parameter management and coordination (frontend) from core filtering algorithms (backend instances):

#### Frontend Responsibilities (`NavEKF2`)

```cpp
/**
 * @brief Frontend coordinates multiple EKF core instances
 * 
 * The NavEKF2 frontend manages:
 * - Parameter storage and validation
 * - Core instance lifecycle management
 * - Primary core selection algorithms
 * - Health monitoring and fault detection
 * - Interface standardization for external systems
 */
class NavEKF2 {
    // Core instance management
    uint8_t num_cores;                    // Number of active cores
    NavEKF2_core *core;                   // Array of core instances
    int8_t primary_core;                  // Index of primary core
    
    // Parameter management
    AP_Param parameters[NUM_PARAMS];      // Persistent configuration
    
    // Health monitoring
    bool healthy() const;                 // Consolidated health status
    bool pre_arm_check() const;           // Pre-flight validation
};
```

#### Backend Responsibilities (`NavEKF2_core`)

```cpp
/**
 * @brief Core instance implements EKF algorithms
 * 
 * Each NavEKF2_core provides:
 * - 24-state Extended Kalman Filter implementation
 * - Sensor data processing and validation
 * - Innovation sequence monitoring
 * - State prediction and correction cycles
 * - Vehicle-specific tuning adaptation
 */
class NavEKF2_core {
    // Core identification
    uint8_t core_index;                   // Instance identifier
    uint8_t imu_index;                    // Associated IMU index
    
    // Filter state
    state_elements stateStruct;           // 24-state vector
    float P[24][24];                      // Covariance matrix
    
    // Sensor buffers
    imu_ring_buffer_t storedIMU;          // IMU measurement history
    obs_ring_buffer_t storedGPS;          // GPS observation buffer
    obs_ring_buffer_t storedMag;          // Magnetometer buffer
};
```

### Multi-Core Management Strategy

#### Core Instance Allocation

```cpp
// Core instance setup in InitialiseFilter()
bool NavEKF2::InitialiseFilter(void)
{
    // Determine number of cores based on available IMUs
    const auto &ins = dal.ins();
    num_cores = MIN(ins.get_accel_count(), MAX_EKF_CORES);
    
    // Allocate core instances with IMU assignment
    for (uint8_t i = 0; i < num_cores; i++) {
        if (!core[i].setup_core(i, i)) {
            // Core setup failed - reduce active cores
            num_cores = i;
            break;
        }
    }
    
    return num_cores > 0;
}
```

#### Primary Core Selection Algorithm

The frontend continuously evaluates core health and performance to select the optimal primary core:

```cpp
/**
 * @brief Primary core selection based on innovation consistency
 * 
 * Selection criteria prioritized by:
 * 1. Health status (fault-free operation)
 * 2. Innovation test ratios (measurement consistency)
 * 3. Attitude error magnitude
 * 4. Core startup time (prefer established cores)
 */
int8_t NavEKF2::getPrimaryCoreIndex(void) const
{
    float best_score = 1e6f;
    int8_t best_index = -1;
    
    for (uint8_t i = 0; i < num_cores; i++) {
        if (core[i].healthy()) {
            float score = core[i].errorScore();
            if (score < best_score) {
                best_score = score;
                best_index = i;
            }
        }
    }
    
    return best_index;
}
```

## Initialization Procedures

### Bootstrap Alignment Requirements

EKF2 initialization follows a structured bootstrap sequence ensuring proper sensor alignment and filter convergence before navigation use:

#### Phase 1: System Readiness Validation

```cpp
/**
 * @brief Pre-initialization system checks
 * 
 * @details Validates hardware and sensor availability before
 *          attempting EKF initialization. Critical sensors must
 *          be present and functioning for successful startup.
 * 
 * @return true if system ready for EKF initialization
 */
bool NavEKF2_core::readyToStart(void)
{
    // Verify essential sensors are available
    bool imu_available = dal.ins().healthy();
    bool compass_available = dal.compass().healthy();
    bool gps_available = dal.gps().status() >= AP_GPS::GPS_OK_FIX_3D;
    
    // Check minimum sensor requirements
    if (!imu_available) {
        return false;  // IMU absolutely required
    }
    
    // Vehicle-specific sensor requirements
    switch (dal.get_vehicle_class()) {
        case VEHICLE_CLASS_PLANE:
            return imu_available && (compass_available || gps_available);
        case VEHICLE_CLASS_COPTER:
            return imu_available && compass_available;
        default:
            return imu_available;
    }
}
```

#### Phase 2: Initial Alignment Procedure

```cpp
/**
 * @brief Initial attitude alignment using accelerometer and compass
 * 
 * @details Establishes initial attitude estimate through static alignment
 *          using gravity vector (accelerometer) and magnetic field
 *          (compass) measurements. Vehicle must be stationary.
 * 
 * @note Alignment typically requires 5-10 seconds of stationary data
 */
void NavEKF2_core::initialiseFilterBootstrap(void)
{
    // Initialize state vector with default values
    stateStruct.quat = Quaternion(1.0f, 0.0f, 0.0f, 0.0f);  // Level attitude
    stateStruct.velocity.zero();                              // Stationary
    stateStruct.position.zero();                              // Origin reference
    
    // Set initial covariance matrix
    initializeCovariances();
    
    // Begin static alignment phase
    static_alignment_start_ms = imuSampleTime_ms;
    tiltAlignComplete = false;
    yawAlignComplete = false;
    
    // Monitor for sufficient alignment time
    if ((imuSampleTime_ms - static_alignment_start_ms) > 5000) {
        checkAttitudeAlignmentStatus();
    }
}
```

#### Phase 3: Dynamic Initialization

```cpp
/**
 * @brief Transition to dynamic navigation mode
 * 
 * @details After successful static alignment, enables dynamic state
 *          estimation with full sensor fusion. GPS position becomes
 *          the reference origin for local navigation frame.
 */
void NavEKF2_core::initiateStartup(void)
{
    if (tiltAlignComplete && yawAlignComplete) {
        // Set navigation origin from GPS
        const auto &gps = dal.gps();
        if (gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
            Location origin;
            if (gps.location(origin)) {
                ekfGpsRefHgt = origin.alt * 0.01f;  // Convert cm to m
                ekfOriginHgt = ekfGpsRefHgt;
                
                // Mark EKF as ready for navigation
                startup_complete = true;
                ekfStartTime_ms = imuSampleTime_ms;
            }
        }
    }
}
```

### Vehicle-Specific Initialization Parameters

Different vehicle types require tailored initialization parameters for optimal performance:

```cpp
// Vehicle-specific parameter initialization
void NavEKF2::setVehicleDefaults(void)
{
    switch (dal.get_vehicle_class()) {
        case VEHICLE_CLASS_COPTER:
            // Multicopter configuration
            _gpsHorizVelNoise.set_default(0.3f);      // Higher GPS noise
            _gpsVertVelNoise.set_default(0.5f);       // Vertical velocity noise
            _magCal.set_default(3);                   // Inflight mag calibration
            break;
            
        case VEHICLE_CLASS_PLANE:
            // Fixed-wing configuration  
            _gpsHorizVelNoise.set_default(0.5f);      // Moderate GPS noise
            _gpsVertVelNoise.set_default(0.7f);       // Higher vertical noise
            _magCal.set_default(0);                   // Limited mag calibration
            break;
            
        case VEHICLE_CLASS_ROVER:
            // Ground vehicle configuration
            _gpsHorizVelNoise.set_default(0.5f);      // Ground GPS conditions
            _gpsVertVelNoise.set_default(0.7f);       // Limited vertical motion
            _magCal.set_default(2);                   // Simple mag heading
            break;
    }
}
```

## Real-Time Update Cycle Integration

### AP_Scheduler Integration

EKF2 integrates with the ArduPilot scheduler system to ensure deterministic real-time operation with precise timing guarantees:

#### Task Registration and Scheduling

```cpp
/**
 * @brief EKF2 scheduler task registration
 * 
 * @details Registers EKF update task with AP_Scheduler for deterministic
 *          execution at the configured main loop rate (typically 400Hz).
 *          Task priority ensures EKF runs before control loops.
 */
void NavEKF2::register_scheduler_tasks(void)
{
    // Register main EKF update task
    SCHEDULE_TASK_CLASS(AP_NavEKF2, &NavEKF2::UpdateFilter,
                       "EKF2_Update",               // Task name
                       2500,                        // Max execution time (us)
                       TASK_PRIORITY_HIGH,          // High priority
                       400);                        // Update rate (Hz)
}
```

#### Real-Time Update Sequence

```cpp
/**
 * @brief Main EKF update function called by scheduler
 * 
 * @details Coordinates IMU data processing, sensor fusion, and state
 *          estimation across all active core instances. Maintains
 *          deterministic timing critical for flight control stability.
 */
void NavEKF2::UpdateFilter(void)
{
    // Verify DAL buffer consistency
    if (!dal.using_EKF()) {
        return;
    }
    
    // Process each active core instance
    for (uint8_t i = 0; i < num_cores; i++) {
        // Update core with latest sensor data
        if (core[i].startup_complete) {
            core[i].UpdateFilter();
        } else {
            // Continue initialization sequence
            core[i].initialiseFilterBootstrap();
        }
    }
    
    // Update primary core selection
    update_primary_core_selection();
    
    // Publish updated navigation state
    publish_navigation_state();
}
```

#### Core Update Processing Pipeline

```cpp
/**
 * @brief Individual core instance update processing
 * 
 * @details Implements the complete EKF prediction-correction cycle
 *          with sensor data validation and innovation monitoring.
 */
void NavEKF2_core::UpdateFilter(void)
{
    // Step 1: IMU data processing and state prediction
    readIMUData();
    if (runUpdates) {
        // Predict state forward using IMU measurements
        UpdateStrapdownEquationsNED();
        
        // Predict covariance matrix
        CovariancePrediction();
        
        // Step 2: Sensor data fusion and correction
        // GPS measurement update
        if (fuseGPS) {
            FuseVelPosNED();
        }
        
        // Magnetometer measurement update  
        if (fuseMag) {
            FuseMagnetometer();
        }
        
        // Barometric altitude update
        if (fuseHeight) {
            FuseBaroData();
        }
        
        // Optical flow update (if available)
        if (fuseOptFlow) {
            FuseOptFlow();
        }
        
        // Step 3: State and covariance updates
        UpdateStateVariances();
        
        // Step 4: Output preparation
        StoreOutputReset();
    }
}
```

### Timing Performance Requirements

| Update Component | Target Frequency | Max Execution Time | Priority Level |
|------------------|------------------|-------------------|----------------|
| **IMU Processing** | 400-1000Hz | 500 μs | Critical |
| **GPS Fusion** | 5-10Hz | 100 μs | High |
| **Magnetometer Fusion** | 10-50Hz | 75 μs | High |
| **Barometer Fusion** | 25-50Hz | 50 μs | Medium |
| **Output Generation** | 400Hz | 50 μs | High |

## Sensor Data Acquisition

### AP_DAL Abstraction Layer

EKF2 accesses all sensor data through the AP_DAL (Data Abstraction Layer), which provides a consistent interface across different sensor types and hardware platforms:

#### Sensor Data Interface Design

```cpp
/**
 * @brief Sensor data acquisition through AP_DAL
 * 
 * @details AP_DAL provides abstracted access to all vehicle sensors
 *          with automatic data logging and replay capability for
 *          algorithm development and testing.
 */
class NavEKF2_core {
private:
    const AP_DAL& dal;                    // Data abstraction layer
    
    // Sensor data retrieval methods
    void readIMUData(void);               // IMU delta angles/velocities
    void readGpsData(void);               // GPS position/velocity
    void readMagData(void);               // Magnetometer measurements
    void readBaroData(void);              // Barometric pressure
    void readAirspeedData(void);          // Airspeed measurements
    void readRangefinderData(void);       // Range sensor data
};
```

#### IMU Data Processing

```cpp
/**
 * @brief High-rate IMU data processing with buffering
 * 
 * @details Processes IMU delta angles and velocities at rates up to
 *          1000Hz, maintaining historical buffers for delayed sensor
 *          fusion and algorithm testing.
 */
void NavEKF2_core::readIMUData(void)
{
    // Retrieve latest IMU measurements
    Vector3f delta_angle, delta_velocity;
    float delta_time;
    
    if (dal.ins().get_delta_angle(imu_index, delta_angle) &&
        dal.ins().get_delta_velocity(accel_index_active, delta_velocity) &&
        dal.ins().get_delta_time(delta_time)) {
        
        // Validate measurement timing
        if (delta_time > 0.001f && delta_time < 0.02f) {
            // Store in ring buffer for delayed processing
            imu_elements imu_data;
            imu_data.delta_ang = delta_angle;
            imu_data.delta_vel = delta_velocity;
            imu_data.delta_time = delta_time;
            imu_data.time_ms = imuSampleTime_ms;
            
            storedIMU.push_newest_element(imu_data);
            
            // Update sample timing
            dtIMUavg = 0.8f * dtIMUavg + 0.2f * delta_time;
        }
    }
}
```

#### GPS Data Integration

```cpp
/**
 * @brief GPS measurement processing with quality validation
 * 
 * @details Processes GPS position and velocity measurements with
 *          comprehensive quality checks and glitch detection.
 */
void NavEKF2_core::readGpsData(void)
{
    const auto &gps = dal.gps();
    
    // Check for new GPS data
    if (gps.last_message_time_ms() != lastTimeGpsReceived_ms) {
        lastTimeGpsReceived_ms = gps.last_message_time_ms();
        
        // Validate GPS fix quality
        if (gps.status() >= AP_GPS::GPS_OK_FIX_3D && 
            gps.horizontal_accuracy() < frontend->_gpsGlitchRadiusMax &&
            gps.speed_accuracy() < frontend->_gpsHorizVelNoise * 3.0f) {
            
            // Extract GPS measurements
            gps_elements gps_data;
            const Location &loc = gps.location();
            
            // Convert to local NED frame
            location_diff(EKF_origin, loc, gps_data.pos);
            gps_data.vel = gps.velocity();
            gps_data.hgt = loc.alt * 0.01f;  // Convert cm to m
            gps_data.time_ms = lastTimeGpsReceived_ms;
            
            // Store for delayed fusion
            storedGPS.push_newest_element(gps_data);
            
            // Update GPS health indicators
            gpsGoodToAlign = true;
            lastGpsVelTime_ms = imuSampleTime_ms;
        }
    }
}
```

#### Magnetometer Data Processing

```cpp
/**
 * @brief Magnetometer measurement processing with interference detection
 * 
 * @details Processes compass measurements with automatic interference
 *          detection and multi-compass blending support.
 */
void NavEKF2_core::readMagData(void)
{
    const Compass &compass = dal.compass();
    
    // Check for healthy compass data
    if (compass.healthy() && compass.consistent()) {
        // Get compass measurement
        mag_elements mag_data;
        mag_data.mag = compass.get_field();
        mag_data.time_ms = imuSampleTime_ms;
        
        // Apply declination correction if configured
        if (compass.auto_declination_enabled()) {
            mag_data.mag.rotate_xy(radians(compass.get_declination()));
        }
        
        // Detect magnetic interference
        Vector3f mag_body = mag_data.mag;
        float mag_length = mag_body.length();
        
        if (mag_length < frontend->_magNoise * 5.0f ||
            mag_length > 1.2f * expected_mag_strength) {
            // Magnetic interference detected
            magInterferenceDetected = true;
        } else {
            magInterferenceDetected = false;
            storedMag.push_newest_element(mag_data);
        }
    }
}
```

### Sensor Fusion Strategy

#### Innovation Sequence Monitoring

```cpp
/**
 * @brief Innovation sequence validation for sensor health monitoring
 * 
 * @details Monitors innovation sequences (measurement residuals) to
 *          detect sensor failures, measurement inconsistencies, and
 *          filter divergence conditions.
 */
void NavEKF2_core::checkInnovations(void)
{
    // GPS innovation monitoring
    Vector2f gps_pos_innovation = {innovVelPos[3], innovVelPos[4]};
    float gps_pos_test_ratio = gps_pos_innovation.length_squared() / 
                              (frontend->_gpsPosInnovGate * frontend->_gpsPosInnovGate);
    
    // Magnetometer innovation monitoring  
    Vector3f mag_innovation = {innovMag[0], innovMag[1], innovMag[2]};
    float mag_test_ratio = mag_innovation.length_squared() /
                          (frontend->_magInnovGate * frontend->_magInnovGate);
    
    // Update test ratios for health assessment
    posTestRatio = 0.9f * posTestRatio + 0.1f * gps_pos_test_ratio;
    magTestRatio = 0.9f * magTestRatio + 0.1f * mag_test_ratio;
    
    // Trigger fault detection if ratios exceed thresholds
    if (posTestRatio > 1.0f) {
        gpsFailTime_ms = imuSampleTime_ms;
    }
    if (magTestRatio > 1.0f) {
        magFailTime_ms = imuSampleTime_ms;
    }
}
```

## Output Interfaces

### Flight Control Integration

EKF2 provides navigation state information to flight control systems through standardized interfaces that ensure consistent data formatting and timing:

#### Primary Navigation Outputs

```cpp
/**
 * @brief Primary navigation state outputs for flight control
 * 
 * @details Provides position, velocity, and attitude estimates with
 *          validity flags and uncertainty quantification for safe
 *          integration with flight control algorithms.
 */

// Position output interface
bool NavEKF2::getPosNE(Vector2p &posNE) const
{
    int8_t primary_idx = getPrimaryCoreIndex();
    if (primary_idx < 0) {
        return false;  // No healthy core available
    }
    
    // Retrieve position from primary core
    const NavEKF2_core &primary_core = core[primary_idx];
    posNE.x = primary_core.outputDataNew.position.x;
    posNE.y = primary_core.outputDataNew.position.y;
    
    // Validate position estimate quality
    return primary_core.healthy() && 
           primary_core.posTestRatio < 1.0f &&
           (AP_HAL::millis() - primary_core.lastGpsVelTime_ms) < 10000;
}

// Velocity output interface  
void NavEKF2::getVelNED(Vector3f &vel) const
{
    int8_t primary_idx = getPrimaryCoreIndex();
    if (primary_idx >= 0 && core[primary_idx].healthy()) {
        vel = core[primary_idx].outputDataNew.velocity;
    } else {
        vel.zero();  // Return zero velocity if no healthy estimate
    }
}

// Attitude output interface
void NavEKF2::getEulerAngles(Vector3f &euler) const
{
    int8_t primary_idx = getPrimaryCoreIndex();
    if (primary_idx >= 0) {
        core[primary_idx].getEulerAngles(euler);
    } else {
        euler.zero();
    }
}
```

#### Advanced Navigation Outputs

```cpp
/**
 * @brief Advanced outputs for sophisticated control algorithms
 * 
 * @details Provides wind estimates, bias corrections, and uncertainty
 *          measures for advanced flight control and navigation systems.
 */

// Wind estimation for airspeed control
void NavEKF2::getWind(Vector3f &wind) const
{
    int8_t primary_idx = getPrimaryCoreIndex();
    if (primary_idx >= 0 && core[primary_idx].inhibitWindStates == false) {
        wind.x = core[primary_idx].stateStruct.wind_vel.x;
        wind.y = core[primary_idx].stateStruct.wind_vel.y;
        wind.z = 0.0f;  // EKF2 doesn't estimate vertical wind
    } else {
        wind.zero();
    }
}

// IMU bias estimates for sensor calibration
void NavEKF2::getGyroBias(Vector3f &gyroBias) const
{
    int8_t primary_idx = getPrimaryCoreIndex();
    if (primary_idx >= 0) {
        core[primary_idx].getGyroBias(gyroBias);
    } else {
        gyroBias.zero();
    }
}

// Height control limits for optical flow navigation
bool NavEKF2::getHeightControlLimit(float &height) const
{
    int8_t primary_idx = getPrimaryCoreIndex();
    if (primary_idx >= 0) {
        return core[primary_idx].getHeightControlLimit(height);
    }
    return false;
}
```

### Telemetry System Integration

#### MAVLink Status Reporting

```cpp
/**
 * @brief EKF status reporting via MAVLink telemetry
 * 
 * @details Provides comprehensive EKF health and performance data
 *          for ground control stations and mission planning systems.
 */
void NavEKF2::send_status_report(GCS_MAVLINK &link) const
{
    // Prepare EKF status message
    mavlink_ekf_status_report_t status = {};
    
    int8_t primary_idx = getPrimaryCoreIndex();
    if (primary_idx >= 0) {
        const NavEKF2_core &primary = core[primary_idx];
        
        // Navigation validity flags
        status.flags = 0;
        if (primary.healthy()) {
            status.flags |= EKF_ATTITUDE | EKF_VELOCITY_HORIZ | EKF_VELOCITY_VERT;
        }
        if (primary.getPosTestRatio() < 1.0f) {
            status.flags |= EKF_POS_HORIZ_REL | EKF_POS_HORIZ_ABS;
        }
        if (primary.getHgtTestRatio() < 1.0f) {
            status.flags |= EKF_POS_VERT_ABS | EKF_POS_VERT_AGL;
        }
        
        // Innovation test ratios
        status.velocity_variance = primary.velTestRatio;
        status.pos_horiz_variance = primary.posTestRatio;
        status.pos_vert_variance = primary.hgtTestRatio;
        status.compass_variance = primary.magTestRatio;
        status.terrain_alt_variance = primary.terrainTestRatio;
        
        // Timing information
        status.airspeed_variance = primary.tasTestRatio;
    }
    
    // Transmit status message
    mavlink_msg_ekf_status_report_send_struct(link.get_chan(), &status);
}
```

#### Performance Monitoring Data

```cpp
/**
 * @brief EKF performance metrics for system monitoring
 * 
 * @details Provides detailed performance data for analysis of
 *          filter convergence, sensor health, and navigation accuracy.
 */
void NavEKF2::log_performance_data(void) const
{
    for (uint8_t i = 0; i < num_cores; i++) {
        if (core[i].startup_complete) {
            // Log core-specific performance data
            AP::logger().WriteBlock("EK2", {
                TimeUS : AP_HAL::micros64(),
                Core   : i,
                Ratio  : core[i].errorScore(),
                VelVar : core[i].velTestRatio,
                PosVar : core[i].posTestRatio,
                HgtVar : core[i].hgtTestRatio,
                MagVar : core[i].magTestRatio,
                TasVar : core[i].tasTestRatio,
                FltSts : core[i].filterStatus().value
            });
        }
    }
}
```

### Data Logging Integration

#### High-Rate Data Logging

```cpp
/**
 * @brief High-rate EKF data logging for algorithm analysis
 * 
 * @details Logs detailed filter states, innovations, and covariances
 *          for post-flight analysis and algorithm development.
 */
void NavEKF2_core::Log_Write(void) const
{
    // Log main navigation states
    AP::logger().WriteBlock("NKF1", {
        TimeUS : imuSampleTime_ms * 1000ULL,
        Core   : core_index,
        Roll   : degrees(outputDataNew.euler.x),
        Pitch  : degrees(outputDataNew.euler.y),
        Yaw    : degrees(outputDataNew.euler.z),
        VN     : outputDataNew.velocity.x,
        VE     : outputDataNew.velocity.y,
        VD     : outputDataNew.velocity.z,
        dPD    : outputDataNew.position.z,
        PN     : outputDataNew.position.x,
        PE     : outputDataNew.position.y,
        PD     : outputDataNew.position.z
    });
    
    // Log innovation sequences
    AP::logger().WriteBlock("NKF2", {
        TimeUS : imuSampleTime_ms * 1000ULL,
        Core   : core_index,
        AZbias : degrees(stateStruct.gyro_bias.z / dtEkfAvg),
        GSX    : stateStruct.gyro_scale.x,
        GSY    : stateStruct.gyro_scale.y,
        GSZ    : stateStruct.gyro_scale.z,
        VWN    : stateStruct.wind_vel.x,
        VWE    : stateStruct.wind_vel.y,
        MN     : stateStruct.earth_magfield.x,
        ME     : stateStruct.earth_magfield.y,
        MD     : stateStruct.earth_magfield.z,
        MX     : stateStruct.body_magfield.x,
        MY     : stateStruct.body_magfield.y,
        MZ     : stateStruct.body_magfield.z
    });
}
```

## Health Monitoring and Pre-Arm Checks

### Comprehensive Health Assessment

EKF2 implements multi-layered health monitoring that integrates with ArduPilot's pre-arm check system to ensure navigation system integrity before flight:

#### Core Health Validation

```cpp
/**
 * @brief Comprehensive EKF health assessment
 * 
 * @details Evaluates multiple health indicators including innovation
 *          test ratios, filter convergence, and sensor consistency
 *          to provide a consolidated health status.
 */
bool NavEKF2_core::healthy(void) const
{
    // Check for active faults
    uint16_t faultInt;
    getFilterFaults(faultInt);
    if (faultInt > 0) {
        return false;
    }
    
    // Innovation test ratio validation
    if (velTestRatio > 1.0f && posTestRatio > 1.0f && hgtTestRatio > 1.0f) {
        // All three metrics above threshold indicates severe problems
        return false;
    }
    
    // Minimum settling time requirement
    if ((imuSampleTime_ms - ekfStartTime_ms) < 1000) {
        return false;  // Allow 1 second for filter settling
    }
    
    // Static mode validation (on-ground checks)
    if (onGround && (PV_AidingMode == AID_NONE)) {
        float horizErrSq = sq(innovVelPos[3]) + sq(innovVelPos[4]);
        if ((horizErrSq > 1.0f) || (fabsF(hgtInnovFiltState) > 1.0f)) {
            return false;  // Excessive static position drift
        }
    }
    
    return true;  // All health checks passed
}
```

#### Pre-Arm Integration

```cpp
/**
 * @brief Pre-arm safety checks for flight authorization
 * 
 * @details Implements comprehensive pre-flight validation checks
 *          integrated with ArduPilot's arming system to prevent
 *          flight with degraded navigation capability.
 */
bool NavEKF2::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    // Verify at least one healthy core is available
    int8_t primary_idx = getPrimaryCoreIndex();
    if (primary_idx < 0) {
        hal.util->snprintf(failure_msg, failure_msg_len, 
                          "EKF2: No healthy cores");
        return false;
    }
    
    const NavEKF2_core &primary = core[primary_idx];
    
    // Check filter initialization completion
    if (!primary.startup_complete) {
        hal.util->snprintf(failure_msg, failure_msg_len,
                          "EKF2: Not initialized");
        return false;
    }
    
    // Validate attitude alignment
    if (!primary.tiltAlignComplete) {
        hal.util->snprintf(failure_msg, failure_msg_len,
                          "EKF2: Attitude alignment incomplete");
        return false;
    }
    
    // Check GPS dependency for outdoor flight
    if (primary.PV_AidingMode == AID_ABSOLUTE) {
        if (!primary.gpsGoodToAlign) {
            hal.util->snprintf(failure_msg, failure_msg_len,
                              "EKF2: GPS quality insufficient");
            return false;
        }
        
        // Verify GPS innovation consistency
        if (primary.posTestRatio > 1.0f) {
            hal.util->snprintf(failure_msg, failure_msg_len,
                              "EKF2: GPS innovation failure");
            return false;
        }
    }
    
    // Check compass health for vehicles requiring magnetic heading
    if (primary.use_compass() && primary.magTestRatio > 1.0f) {
        hal.util->snprintf(failure_msg, failure_msg_len,
                          "EKF2: Compass innovation failure");
        return false;
    }
    
    // Verify IMU consistency across cores
    if (num_cores > 1) {
        float max_angle_diff = 0.0f;
        for (uint8_t i = 1; i < num_cores; i++) {
            Vector3f euler_diff;
            Vector3f euler_primary, euler_secondary;
            primary.getEulerAngles(euler_primary);
            core[i].getEulerAngles(euler_secondary);
            
            euler_diff = euler_primary - euler_secondary;
            float angle_diff = euler_diff.length();
            max_angle_diff = MAX(max_angle_diff, angle_diff);
        }
        
        if (max_angle_diff > radians(10.0f)) {  // 10 degree threshold
            hal.util->snprintf(failure_msg, failure_msg_len,
                              "EKF2: Core inconsistency");
            return false;
        }
    }
    
    return true;  // All pre-arm checks passed
}
```

### Fault Detection and Isolation

#### Filter Fault Monitoring

```cpp
/**
 * @brief Comprehensive fault detection for EKF subsystems
 * 
 * @details Monitors multiple fault conditions including sensor
 *          failures, mathematical errors, and consistency violations
 *          for robust fault isolation and recovery.
 */
void NavEKF2_core::getFilterFaults(uint16_t &faults) const
{
    faults = 0;
    
    // IMU fault detection
    if ((imuSampleTime_ms - lastImuTime_ms) > 50) {
        faults |= FAULT_IMU;  // IMU data timeout
    }
    
    // GPS fault detection
    if (PV_AidingMode == AID_ABSOLUTE) {
        if ((imuSampleTime_ms - lastGpsVelTime_ms) > 10000) {
            faults |= FAULT_GPS;  // GPS timeout
        }
        if (gpsGlitchDetected) {
            faults |= FAULT_GPS_GLITCH;  // GPS position jump
        }
    }
    
    // Compass fault detection
    if (use_compass()) {
        if ((imuSampleTime_ms - lastMagTime_ms) > 500) {
            faults |= FAULT_COMPASS;  // Compass timeout
        }
        if (magInterferenceDetected) {
            faults |= FAULT_MAG_INTERFERENCE;  // Magnetic interference
        }
    }
    
    // Mathematical fault detection
    if (isnan(stateStruct.quat.length()) || 
        isinf(stateStruct.velocity.length())) {
        faults |= FAULT_MATH_ERROR;  // NaN/Inf in state vector
    }
    
    // Covariance matrix health
    for (uint8_t i = 0; i < 24; i++) {
        if (P[i][i] < 0.0f || isnan(P[i][i])) {
            faults |= FAULT_COVARIANCE;  // Negative/NaN diagonal terms
            break;
        }
    }
    
    // Innovation consistency check
    if (velTestRatio > 10.0f || posTestRatio > 10.0f) {
        faults |= FAULT_INNOVATION;  // Excessive innovation magnitude
    }
}
```

#### Automatic Recovery Mechanisms

```cpp
/**
 * @brief Automatic fault recovery and graceful degradation
 * 
 * @details Implements automatic recovery procedures for common
 *          fault conditions to maintain navigation capability
 *          during sensor failures or measurement corruption.
 */
void NavEKF2_core::handleFilterFaults(uint16_t faults)
{
    // GPS fault recovery
    if (faults & (FAULT_GPS | FAULT_GPS_GLITCH)) {
        // Switch to non-GPS navigation mode
        if (PV_AidingMode == AID_ABSOLUTE) {
            // Check for alternative position sources
            if (optFlowDataValid && rangeDataValid) {
                // Switch to optical flow navigation
                PV_AidingMode = AID_RELATIVE;
                resetPosition();
            } else {
                // Dead reckoning mode
                PV_AidingMode = AID_NONE;
                resetPositionSource();
            }
        }
    }
    
    // Compass fault recovery
    if (faults & (FAULT_COMPASS | FAULT_MAG_INTERFERENCE)) {
        // Switch to GPS course for heading
        if (gpsGoodToAlign && !inhibitGpsVertVelUse) {
            magFusePerformed = false;
            yawAlignGpsValidTime_ms = imuSampleTime_ms;
        }
    }
    
    // Mathematical error recovery
    if (faults & FAULT_MATH_ERROR) {
        // Force filter reset
        InitialiseVariables();
        tiltAlignComplete = false;
        yawAlignComplete = false;
        startup_complete = false;
    }
    
    // Covariance matrix recovery
    if (faults & FAULT_COVARIANCE) {
        // Reset covariance matrix diagonal terms
        CovarianceInit();
        firstMagYawInit = false;
    }
}
```

## Vehicle-Specific Integration

### Multi-Platform Adaptation

EKF2 supports diverse vehicle platforms through configurable parameters and adaptive algorithms that account for different flight dynamics and sensor configurations:

#### Platform-Specific Configuration

```cpp
/**
 * @brief Vehicle-specific EKF configuration adaptation
 * 
 * @details Configures EKF parameters and algorithms based on vehicle
 *          type to optimize performance for different flight dynamics,
 *          sensor configurations, and operational requirements.
 */

// Copter/Multirotor Configuration
class CopterEKFIntegration {
public:
    static void configure_ekf_parameters(NavEKF2 *ekf) {
        // High maneuverability requires tighter GPS validation
        ekf->_gpsHorizVelNoise.set(0.3f);     // Low GPS velocity noise
        ekf->_gpsVertVelNoise.set(0.5f);      // Moderate vertical noise
        ekf->_gpsGlitchRadiusMax.set(25.0f);  // Tight glitch detection
        
        // Enable in-flight compass calibration
        ekf->_magCal.set(3);                  // Calibrate when airborne
        
        // Optical flow parameters for indoor flight
        ekf->_flowDelay_ms.set(10);           // 10ms optical flow delay
        ekf->_flowUse.set(1);                 // Enable optical flow
        ekf->_terrainGradMax.set(0.1f);       // 10% terrain gradient limit
        
        // Enable all sensor types for multirotor
        ekf->_gpsType.set(1);                 // GPS primary navigation
        ekf->_altSource.set(0);               // Barometer altitude
        ekf->_rngUseHgt.set(70);              // Rangefinder below 70m
    }
    
    static void configure_runtime_behavior(NavEKF2_core *core) {
        // Fast attitude alignment for quick arming
        core->_tiltAlignTime_ms = 3000;       // 3 second tilt alignment
        
        // Aggressive wind estimation for precise control
        core->inhibitWindStates = false;      // Always estimate wind
        
        // Height source switching for landing detection
        core->_rngSwitchHeight = 5.0f;        // Switch to rangefinder at 5m
    }
};

// Fixed-Wing Configuration  
class PlaneEKFIntegration {
public:
    static void configure_ekf_parameters(NavEKF2 *ekf) {
        // Higher GPS velocity noise for aerodynamic flight
        ekf->_gpsHorizVelNoise.set(0.5f);     // Moderate GPS velocity noise
        ekf->_gpsVertVelNoise.set(0.7f);      // Higher vertical noise
        ekf->_gpsGlitchRadiusMax.set(25.0f);  // Standard glitch detection
        
        // Limited compass calibration for fixed-wing
        ekf->_magCal.set(0);                  // Only when flying
        
        // Airspeed integration for wind estimation
        ekf->_easNoise.set(1.4f);             // Airspeed measurement noise
        ekf->_betaNoise.set(0.1f);            // Sideslip noise
        
        // GPS-centric navigation
        ekf->_gpsType.set(1);                 // GPS primary
        ekf->_altSource.set(0);               // GPS/Baro blended altitude
        ekf->_flowUse.set(2);                 // Optical flow quality checks
    }
    
    static void configure_runtime_behavior(NavEKF2_core *core) {
        // Extended alignment time for stable attitude
        core->_tiltAlignTime_ms = 10000;      // 10 second alignment
        
        // Conservative wind estimation
        core->_windVelProcessNoise = 0.1f;    // Low wind process noise
        
        // Terrain following capabilities
        core->_terrainHgtStable = 8.0f;       // 8m terrain height stability
    }
};

// Rover/Ground Vehicle Configuration
class RoverEKFIntegration {
public:
    static void configure_ekf_parameters(NavEKF2 *ekf) {
        // Ground vehicle GPS characteristics
        ekf->_gpsHorizVelNoise.set(0.5f);     // Moderate GPS noise
        ekf->_gpsVertVelNoise.set(0.7f);      // Limited vertical motion
        ekf->_gpsGlitchRadiusMax.set(25.0f);  // Standard glitch detection
        
        // Simple magnetometer usage
        ekf->_magCal.set(2);                  // Simple compass heading
        
        // Disable altitude-dependent features
        ekf->_altSource.set(0);               // Barometer for consistency
        ekf->_flowUse.set(0);                 // Disable optical flow
        ekf->_rngUseHgt.set(-1);              // Disable rangefinder height
    }
    
    static void configure_runtime_behavior(NavEKF2_core *core) {
        // Ground-optimized alignment
        core->_tiltAlignTime_ms = 5000;       // 5 second alignment
        
        // No wind estimation for ground vehicles
        core->inhibitWindStates = true;       // Disable wind states
        
        // 2D navigation focus
        core->_ineNavGainScaler = 1.0f;       // Standard navigation gains
    }
};
```

#### Dynamic Algorithm Adaptation

```cpp
/**
 * @brief Runtime algorithm adaptation based on flight conditions
 * 
 * @details Dynamically adjusts EKF algorithms and parameters based
 *          on current flight conditions, sensor availability, and
 *          vehicle operational mode for optimal performance.
 */
void NavEKF2_core::adaptAlgorithmForConditions(void)
{
    // Flight phase detection
    detectFlightPhase();
    
    switch (current_flight_phase) {
        case FLIGHT_PHASE_GROUND:
            adaptForGroundOperations();
            break;
            
        case FLIGHT_PHASE_TAKEOFF:
            adaptForTakeoffPhase();
            break;
            
        case FLIGHT_PHASE_CRUISE:
            adaptForCruiseFlight();
            break;
            
        case FLIGHT_PHASE_LANDING:
            adaptForLandingPhase();
            break;
            
        case FLIGHT_PHASE_HOVER:
            adaptForHoverFlight();
            break;
    }
}

void NavEKF2_core::adaptForGroundOperations(void)
{
    // Tighten innovation gates for static operation
    frontend->_gpsVelInnovGate = VEL_I_GATE_DEFAULT * 0.5f;
    frontend->_gpsPosInnovGate = POS_I_GATE_DEFAULT * 0.5f;
    
    // Disable wind state estimation
    inhibitWindStates = true;
    
    // Use tighter process noise for stationary vehicle
    processNoiseScaler = 0.5f;
}

void NavEKF2_core::adaptForTakeoffPhase(void)
{
    // Relaxed innovation gates during dynamic transition
    frontend->_gpsVelInnovGate = VEL_I_GATE_DEFAULT * 1.5f;
    frontend->_gpsPosInnovGate = POS_I_GATE_DEFAULT * 1.5f;
    
    // Enable aggressive bias learning
    accelBiasProcessNoise *= 2.0f;
    gyroBiasProcessNoise *= 2.0f;
    
    // Switch altitude source if rangefinder available
    if (rangeDataValid && rangeDataNew.rng < frontend->_rngUseHgt) {
        activeHgtSource = HGT_SOURCE_RNG;
    }
}

void NavEKF2_core::adaptForCruiseFlight(void)
{
    // Standard parameters for cruise flight
    frontend->_gpsVelInnovGate = VEL_I_GATE_DEFAULT;
    frontend->_gpsPosInnovGate = POS_I_GATE_DEFAULT;
    
    // Enable wind state estimation for fixed-wing
    if (assume_zero_sideslip() || useAirspeed()) {
        inhibitWindStates = false;
    }
    
    // Normal process noise levels
    processNoiseScaler = 1.0f;
}
```

### Sensor Configuration Matrix

| Vehicle Type | GPS Priority | Compass Usage | Optical Flow | Rangefinder | Airspeed |
|-------------|-------------|---------------|--------------|-------------|----------|
| **Multirotor** | High | Required | Enabled | Landing only | Optional |
| **Fixed-Wing** | High | Moderate | Quality only | Disabled | Recommended |
| **Rover** | High | Simple heading | Disabled | Disabled | Disabled |
| **Submarine** | Low | Optional | Disabled | Sonar depth | Disabled |
| **VTOL** | High | Required | Transition only | Landing only | Flight mode dependent |

## Integration Patterns

### Common Integration Workflows

#### Standard Vehicle Integration Sequence

```cpp
/**
 * @brief Standard EKF2 integration workflow for vehicle setup
 * 
 * @details Provides step-by-step integration pattern that vehicle
 *          developers can follow to properly integrate EKF2 with
 *          their vehicle control systems.
 */

// Step 1: Vehicle Class Integration
class MyVehicle : public AP_Vehicle {
private:
    AP_NavEKF2 ekf2;                      // EKF2 instance
    
public:
    void setup() override {
        // Initialize EKF2 with vehicle-specific parameters
        setup_ekf2_integration();
        
        // Register with AHRS system
        ahrs.set_ekf_type(AP_AHRS_NavEKF::EKF_TYPE2);
        
        // Configure scheduler tasks
        register_ekf2_tasks();
    }
    
private:
    void setup_ekf2_integration() {
        // Vehicle-specific parameter configuration
        set_vehicle_specific_ekf_params();
        
        // Initialize filter cores
        if (!ekf2.InitialiseFilter()) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "EKF2 init failed");
        }
    }
    
    void register_ekf2_tasks() {
        // Register EKF update task with scheduler
        SCHEDULE_TASK_CLASS(AP_NavEKF2, &AP_NavEKF2::UpdateFilter,
                           "EKF2Update", 2500, 400);
    }
};
```

#### Advanced Integration Patterns

```cpp
/**
 * @brief Advanced integration patterns for complex vehicle systems
 * 
 * @details Demonstrates advanced integration techniques including
 *          custom sensor processing, multi-EKF coordination, and
 *          specialized navigation modes.
 */

class AdvancedVehicleIntegration {
public:
    // Multi-EKF coordination pattern
    void coordinate_multiple_ekf_systems() {
        // Run EKF2 as primary with EKF3 backup
        ekf2.UpdateFilter();
        ekf3.UpdateFilter();
        
        // Compare health and switch if necessary
        if (!ekf2.healthy() && ekf3.healthy()) {
            switch_to_backup_ekf();
        }
        
        // Log comparison data for analysis
        log_ekf_comparison_data();
    }
    
    // Custom sensor integration pattern
    void integrate_custom_sensors() {
        // Process custom navigation sensors
        process_external_position_source();
        process_visual_odometry();
        process_imu_array();
        
        // Inject custom measurements into EKF
        inject_external_measurements();
    }
    
    // Specialized navigation mode pattern
    void implement_precision_landing() {
        // Switch to high-precision mode near landing
        if (get_altitude_above_ground() < 5.0f) {
            enable_precision_navigation_mode();
            
            // Increase rangefinder weight
            ekf2.set_rangefinder_primary();
            
            // Enable optical flow for lateral precision
            ekf2.enable_optical_flow_fusion();
            
            // Tighten innovation gates
            ekf2.set_tight_innovation_gates();
        }
    }
};
```

### Error Handling and Recovery Patterns

```cpp
/**
 * @brief Error handling and recovery integration patterns
 * 
 * @details Provides robust error handling patterns for graceful
 *          degradation and automatic recovery during sensor failures
 *          or navigation system malfunctions.
 */

class NavigationFailsafeManager {
private:
    NavEKF2 &ekf2;
    uint32_t last_healthy_time_ms;
    bool backup_navigation_active;
    
public:
    NavigationFailsafeManager(NavEKF2 &_ekf2) : ekf2(_ekf2) {}
    
    void monitor_navigation_health() {
        if (ekf2.healthy()) {
            last_healthy_time_ms = AP_HAL::millis();
            backup_navigation_active = false;
        } else {
            // Check how long EKF has been unhealthy
            uint32_t unhealthy_duration = AP_HAL::millis() - last_healthy_time_ms;
            
            if (unhealthy_duration > 5000) {  // 5 second threshold
                activate_backup_navigation();
            } else if (unhealthy_duration > 1000) {  // 1 second warning
                issue_navigation_warning();
            }
        }
    }
    
    void activate_backup_navigation() {
        if (!backup_navigation_active) {
            backup_navigation_active = true;
            
            // Switch to alternative navigation source
            if (gps_available() && compass_available()) {
                // Use simple GPS/compass navigation
                activate_gps_compass_backup();
            } else if (inertial_navigation_possible()) {
                // Use dead reckoning
                activate_dead_reckoning_mode();
            } else {
                // Emergency stop/land immediately
                trigger_emergency_landing();
            }
            
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, 
                         "EKF2 failed - backup navigation active");
        }
    }
    
    void handle_sensor_failures() {
        uint16_t ekf_faults;
        ekf2.getFilterFaults(ekf_faults);
        
        if (ekf_faults & FAULT_GPS) {
            // GPS failure handling
            if (optical_flow_available() && rangefinder_available()) {
                switch_to_optical_flow_navigation();
            } else {
                switch_to_attitude_mode();
            }
        }
        
        if (ekf_faults & FAULT_COMPASS) {
            // Compass failure handling
            if (gps_available() && speed_sufficient()) {
                use_gps_heading();
            } else {
                warn_heading_degraded();
            }
        }
        
        if (ekf_faults & FAULT_IMU) {
            // IMU failure - critical fault
            trigger_immediate_landing();
        }
    }
};
```

## Troubleshooting

### Common Integration Issues

#### Issue 1: EKF Initialization Failure

**Symptoms:**
- `EKF2 init failed` error messages
- Pre-arm check failures
- No navigation data available

**Diagnostic Steps:**
```cpp
void diagnose_initialization_failure() {
    // Check sensor availability
    if (!dal.ins().healthy()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "IMU not healthy");
    }
    
    if (!dal.compass().healthy()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Compass not healthy");
    }
    
    // Check buffer allocation
    if (!ekf2.core_available()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "EKF2 core allocation failed");
    }
    
    // Verify parameter validity
    if (!ekf2.parameters_valid()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "EKF2 parameter validation failed");
    }
}
```

**Solutions:**
1. Verify all required sensors are connected and functional
2. Check parameter values are within valid ranges
3. Ensure sufficient memory available for EKF core allocation
4. Validate vehicle type configuration matches hardware setup

#### Issue 2: Poor Navigation Performance

**Symptoms:**
- High innovation test ratios
- Position drift during flight
- Frequent failsafe activations

**Diagnostic Approach:**
```cpp
void diagnose_navigation_performance() {
    // Check innovation test ratios
    float vel_ratio = ekf2.getPrimaryCore().velTestRatio;
    float pos_ratio = ekf2.getPrimaryCore().posTestRatio;
    float hgt_ratio = ekf2.getPrimaryCore().hgtTestRatio;
    
    if (vel_ratio > 1.0f) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Velocity innovation high: %.2f", vel_ratio);
    }
    
    if (pos_ratio > 1.0f) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                     "Position innovation high: %.2f", pos_ratio);
    }
    
    // Check sensor data quality
    analyze_gps_quality();
    analyze_compass_interference();
    analyze_vibration_levels();
}
```

**Solutions:**
1. Tune measurement noise parameters for actual sensor performance
2. Check for magnetic interference affecting compass readings
3. Verify GPS antenna placement and ground plane effectiveness
4. Reduce mechanical vibration affecting IMU measurements

#### Issue 3: Multi-Core Inconsistency

**Symptoms:**
- Frequent primary core switching
- "Core inconsistency" pre-arm failures
- Erratic navigation behavior

**Resolution Strategy:**
```cpp
void resolve_core_inconsistency() {
    // Analyze core performance differences
    for (uint8_t i = 0; i < ekf2.activeCores(); i++) {
        float core_score = ekf2.core[i].errorScore();
        bool core_healthy = ekf2.core[i].healthy();
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                     "Core %d: Score=%.3f Healthy=%d", 
                     i, core_score, core_healthy);
    }
    
    // Check for IMU calibration differences
    validate_imu_calibration_consistency();
    
    // Verify parameter synchronization
    check_parameter_consistency_across_cores();
}
```

### Performance Monitoring Tools

#### Real-Time Monitoring Dashboard

```cpp
class EKF2MonitoringDashboard {
public:
    void display_real_time_status() {
        // Primary navigation metrics
        int8_t primary_idx = ekf2.getPrimaryCoreIndex();
        if (primary_idx >= 0) {
            const auto &core = ekf2.core[primary_idx];
            
            // Display health indicators
            printf("EKF2 Status Dashboard:\n");
            printf("Primary Core: %d\n", primary_idx);
            printf("Health: %s\n", core.healthy() ? "GOOD" : "FAIL");
            printf("Innovation Ratios - Vel:%.2f Pos:%.2f Hgt:%.2f\n",
                   core.velTestRatio, core.posTestRatio, core.hgtTestRatio);
            
            // Position and velocity data
            Vector3f pos, vel;
            ekf2.getPosNED(pos);
            ekf2.getVelNED(vel);
            printf("Position NED: %.2f, %.2f, %.2f\n", pos.x, pos.y, pos.z);
            printf("Velocity NED: %.2f, %.2f, %.2f\n", vel.x, vel.y, vel.z);
            
            // Sensor status
            display_sensor_status();
        }
    }
    
    void display_sensor_status() {
        printf("Sensor Status:\n");
        printf("GPS: %s (Sats: %d)\n", 
               dal.gps().healthy() ? "OK" : "FAIL",
               dal.gps().num_sats());
        printf("Compass: %s (Int: %s)\n",
               dal.compass().healthy() ? "OK" : "FAIL",
               dal.compass().interference() ? "YES" : "NO");
        printf("IMU: %s (Vib: %.2f)\n",
               dal.ins().healthy() ? "OK" : "FAIL",
               dal.ins().get_vibration_level());
    }
};
```

#### Log Analysis Utilities

```cpp
class EKF2LogAnalyzer {
public:
    void analyze_flight_log(const char* log_path) {
        // Parse EKF2 log messages
        parse_ekf2_log_data(log_path);
        
        // Generate performance report
        generate_performance_report();
        
        // Identify potential issues
        identify_navigation_anomalies();
        
        // Provide tuning recommendations
        suggest_parameter_adjustments();
    }
    
private:
    void identify_navigation_anomalies() {
        // Check for frequent core switches
        if (core_switch_count > 10) {
            printf("WARNING: Frequent core switching detected\n");
            printf("Consider reviewing sensor calibration\n");
        }
        
        // Analyze innovation spikes
        if (max_innovation_ratio > 5.0f) {
            printf("WARNING: High innovation ratios detected\n");
            printf("Review measurement noise parameters\n");
        }
        
        // Check alignment time
        if (alignment_duration > 30000) {  // 30 seconds
            printf("WARNING: Slow initial alignment\n");
            printf("Check static conditions during startup\n");
        }
    }
};
```

This comprehensive integration guide provides vehicle developers with the detailed knowledge needed to successfully integrate AP_NavEKF2 into their ArduPilot-based systems. The guide covers all essential aspects from basic initialization through advanced troubleshooting, ensuring robust and reliable navigation system integration.

For additional resources, refer to:
- [AP_NavEKF2 API Reference](api_reference.md)
- [Parameter Reference](parameter_reference.md)
- [ArduPilot Integration Documentation](../../../docs/)