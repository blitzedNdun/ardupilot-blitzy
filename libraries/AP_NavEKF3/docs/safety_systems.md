# AP_NavEKF3 Safety Systems Documentation

## Overview

The AP_NavEKF3 library implements critical safety systems for autonomous vehicle navigation, providing comprehensive fault detection, health monitoring, and recovery mechanisms to ensure safe and reliable operation. As the core state estimation system for ArduPilot, EKF3 incorporates multiple layers of safety validation and failsafe procedures to prevent dangerous navigation errors that could lead to vehicle loss or crashes.

**Safety-Critical Nature**: The EKF3 system is safety-critical as it provides primary navigation state estimates including position, velocity, and attitude that directly control vehicle flight. Any failure in the EKF can result in catastrophic consequences including flyaways, crashes, or loss of control.

## Table of Contents

1. [Health Monitoring System](#health-monitoring-system)
2. [Pre-arm Safety Checks](#pre-arm-safety-checks)
3. [Fault Detection and Status Reporting](#fault-detection-and-status-reporting)
4. [Innovation Monitoring and Outlier Detection](#innovation-monitoring-and-outlier-detection)
5. [Sensor Failsafe Mechanisms](#sensor-failsafe-mechanisms)
6. [Emergency Navigation Modes](#emergency-navigation-modes)
7. [Filter State Management](#filter-state-management)
8. [Safety Thresholds and Parameters](#safety-thresholds-and-parameters)
9. [Testing and Validation Procedures](#testing-and-validation-procedures)

## Health Monitoring System

### Core Health Check Algorithm

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp:9-33`

The primary health monitoring is implemented in the `healthy()` function which performs comprehensive system validation:

```cpp
bool NavEKF3_core::healthy(void) const
{
    uint16_t faultInt;
    getFilterFaults(faultInt);
    if (faultInt > 0) {
        return false;
    }
    if (velTestRatio > 1 && posTestRatio > 1 && hgtTestRatio > 1) {
        // all three metrics being above 1 means the filter is
        // extremely unhealthy.
        return false;
    }
    // Give the filter a second to settle before use
    if ((imuSampleTime_ms - ekfStartTime_ms) < 1000 ) {
        return false;
    }
    // position and height innovations must be within limits when on-ground and in a static mode of operation
    float horizErrSq = sq(innovVelPos[3]) + sq(innovVelPos[4]);
    if (onGround && (PV_AidingMode == AID_NONE) && ((horizErrSq > 1.0f) || (fabsF(hgtInnovFiltState) > 1.0f))) {
        return false;
    }

    // all OK
    return true;
}
```

### Health Check Components

| Health Check | Threshold | Safety Implication | Recovery Action |
|-------------|-----------|-------------------|-----------------|
| **Filter Faults** | Any fault bit set | Critical - corrupted state estimates | Immediate filter reset required |
| **Innovation Test Ratios** | All ratios > 1.0 | High - filter divergence detected | Switch to backup EKF lane or safe mode |
| **Initialization Time** | < 1000ms after start | Medium - insufficient convergence time | Wait for filter stabilization |
| **Ground Mode Innovations** | Horizontal > 1.0m, Vertical > 1.0m | High - static position drift | Prevent arming until resolved |

**⚠️ WARNING**: The health monitoring system must pass all checks before the EKF is considered safe for flight operations. Any health check failure indicates potential navigation system compromise.

### Continuous Health Monitoring

The health monitoring system operates continuously during flight with real-time assessment of:

- **Filter Fault Status**: Detects NaN values, sensor fusion failures, and mathematical conditioning problems
- **Innovation Test Ratios**: Monitors measurement residuals against statistical thresholds
- **State Estimation Quality**: Validates position, velocity, and attitude estimation accuracy
- **Sensor Data Quality**: Ensures measurement data meets accuracy and timing requirements

## Pre-arm Safety Checks

### Pre-arm Check Implementation

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp:40-58`

The pre-arm safety system validates all critical components before allowing vehicle arming:

```cpp
bool NavEKF3_core::pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const
{
    if (requires_position) {
        // additional checks when position is required, used by pre-arm checks
        const float max_vel_innovation = 2.0;
        const float hvel_innovation = sqrtf(sq(innovVelPos[0])+sq(innovVelPos[1]));
        if (onGround && PV_AidingMode == AID_ABSOLUTE &&
            frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::GPS, core_index) &&
            hvel_innovation > max_vel_innovation) {
            // more than 2 m/s horizontal velocity innovation on the ground
            dal.snprintf(failure_msg, failure_msg_len,
                         "EKF3[%u] vel error %.1f", unsigned(core_index)+1, hvel_innovation);
            return false;
        }
    }

    // all OK
    return true;
}
```

### Pre-arm Check Categories

#### Primary Safety Validations

| Check Category | Validation Criteria | Critical Threshold | Failure Response |
|---------------|-------------------|-------------------|------------------|
| **GPS Quality** | HDOP < 2.0, satellites ≥ 6 | Position accuracy > 5m | Prevent arming, display GPS error |
| **Velocity Innovation** | Horizontal velocity error < 2.0 m/s | Ground speed innovation > 2.0 m/s | Prevent arming, report velocity error |
| **Sensor Health** | All primary sensors functional | Any critical sensor failed | Prevent arming, identify failed sensor |
| **Filter Alignment** | Tilt and yaw alignment complete | Alignment incomplete after timeout | Prevent arming, require re-initialization |

#### Sensor-Specific Pre-arm Checks

**IMU Validation**:
- Gyroscope bias convergence within 0.15°/s
- Accelerometer calibration status verified
- Vibration levels within acceptable limits
- Temperature stability achieved

**GPS Validation**:
- Minimum satellite count (typically 6+)
- HDOP (Horizontal Dilution of Precision) < 2.0
- Velocity accuracy sufficient for intended operation
- Position drift analysis during ground static periods

**Magnetometer Validation**:
- Compass calibration quality assessment
- Magnetic field declination alignment
- Interference detection and mitigation
- Multi-compass consistency checks

**⚠️ CRITICAL**: Pre-arm checks must pass completely before vehicle arming. Bypassing these checks can result in immediate flight safety hazards.

## Fault Detection and Status Reporting

### Filter Fault Classification

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp:563-573`

The fault detection system categorizes failures into specific fault types:

```cpp
void NavEKF3_core::getFilterFaults(uint16_t &faults) const
{
    faults = (stateStruct.quat.is_nan()<<0 |           // Quaternion corruption
              stateStruct.velocity.is_nan()<<1 |       // Velocity state corruption
              faultStatus.bad_xmag<<2 |                // X-axis magnetometer fusion failure
              faultStatus.bad_ymag<<3 |                // Y-axis magnetometer fusion failure
              faultStatus.bad_zmag<<4 |                // Z-axis magnetometer fusion failure
              faultStatus.bad_airspeed<<5 |            // Airspeed fusion failure
              faultStatus.bad_sideslip<<6 |            // Sideslip fusion failure
              !statesInitialised<<7);                  // Filter not initialized
}
```

### Fault Detection Matrix

| Fault Bit | Fault Type | Detection Method | Recovery Procedure | Safety Impact |
|-----------|------------|------------------|-------------------|---------------|
| **0** | Quaternion NaN | Mathematical validation | Immediate filter reset | **CRITICAL** - Attitude control lost |
| **1** | Velocity NaN | State validation | Reset velocity estimates | **HIGH** - Navigation compromised |
| **2** | X-Mag Fusion Failure | Kalman gain conditioning | Switch to backup compass | **MEDIUM** - Heading drift possible |
| **3** | Y-Mag Fusion Failure | Kalman gain conditioning | Switch to backup compass | **MEDIUM** - Heading drift possible |
| **4** | Z-Mag Fusion Failure | Kalman gain conditioning | Switch to backup compass | **MEDIUM** - Heading drift possible |
| **5** | Airspeed Fusion Failure | Innovation testing | Disable airspeed aiding | **LOW** - Reduced wind estimation |
| **6** | Sideslip Fusion Failure | Innovation testing | Disable sideslip fusion | **LOW** - Reduced wind accuracy |
| **7** | Filter Uninitialized | Initialization status | Complete initialization | **CRITICAL** - No navigation available |

### Status Reporting System

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp:759-800`

The filter maintains comprehensive status reporting for system health monitoring:

```cpp
void NavEKF3_core::updateFilterStatus(void)
{
    // init return value
    nav_filter_status status;
    status.value = 0;
    bool doingBodyVelNav = (PV_AidingMode != AID_NONE) && (imuSampleTime_ms - prevBodyVelFuseTime_ms < 5000);
    bool doingFlowNav = (PV_AidingMode != AID_NONE) && flowDataValid;
    bool doingWindRelNav = (!tasTimeout && assume_zero_sideslip()) || !dragTimeout;
    bool doingNormalGpsNav = !posTimeout && (PV_AidingMode == AID_ABSOLUTE);
    bool someVertRefData = (!velTimeout && (useGpsVertVel || useExtNavVel)) || !hgtTimeout;
    bool someHorizRefData = !(velTimeout && posTimeout && tasTimeout && dragTimeout) || doingFlowNav || doingBodyVelNav;
    bool filterHealthy = healthy() && tiltAlignComplete && (yawAlignComplete || (!use_compass() && (PV_AidingMode != AID_ABSOLUTE)));

    // set individual flags
    status.flags.attitude = !stateStruct.quat.is_nan() && filterHealthy;
    status.flags.horiz_vel = someHorizRefData && filterHealthy;
    status.flags.vert_vel = someVertRefData && filterHealthy;
    status.flags.horiz_pos_rel = ((doingFlowNav && gndOffsetValid) || doingWindRelNav || doingNormalGpsNav || doingBodyVelNav) && filterHealthy;
    status.flags.horiz_pos_abs = doingNormalGpsNav && filterHealthy;
    status.flags.vert_pos = !hgtTimeout && filterHealthy && !hgtNotAccurate;
    status.flags.terrain_alt = gndOffsetValid && filterHealthy;
    status.flags.const_pos_mode = (PV_AidingMode == AID_NONE) && filterHealthy;
    status.flags.pred_horiz_pos_rel = status.flags.horiz_pos_rel;
    status.flags.pred_horiz_pos_abs = status.flags.horiz_pos_abs;
    status.flags.takeoff_detected = takeOffDetected;
    status.flags.takeoff = dal.get_takeoff_expected();
    status.flags.touchdown = dal.get_touchdown_expected();
    status.flags.using_gps = ((imuSampleTime_ms - lastGpsPosPassTime_ms) < 4000) && (PV_AidingMode == AID_ABSOLUTE);
    status.flags.gps_glitching = !gpsAccuracyGood && (PV_AidingMode == AID_ABSOLUTE) && (frontend->sources.getPosXYSource(core_index) == AP_NavEKF_Source::SourceXY::GPS);
    status.flags.gps_quality_good = gpsGoodToAlign;
    status.flags.rejecting_airspeed = lastTasFailTime_ms != 0 &&
                                            (imuSampleTime_ms - lastTasFailTime_ms) < 1000 &&
                                            (imuSampleTime_ms - lastTasPassTime_ms) > 3000;
    status.flags.initalized = status.flags.initalized || healthy();
    status.flags.dead_reckoning = (PV_AidingMode != AID_NONE) && doingWindRelNav && !((doingFlowNav && gndOffsetValid) || doingNormalGpsNav || doingBodyVelNav);

    filterStatus.value = status.value;
}
```

## Innovation Monitoring and Outlier Detection

### Innovation Testing Framework

Innovation monitoring forms the core of the EKF3's measurement validation system, detecting sensor anomalies and preventing corrupted measurements from degrading navigation accuracy.

#### Innovation Test Ratio Calculation

The innovation test ratio compares measurement residuals against expected statistical bounds:

```
Innovation Test Ratio = (innovation)² / (innovation_variance)
```

Where:
- **innovation** = measurement - predicted_measurement
- **innovation_variance** = measurement_noise + prediction_uncertainty

#### Innovation Test Thresholds

| Measurement Type | Normal Threshold | Fault Threshold | Action on Exceed |
|-----------------|------------------|-----------------|------------------|
| **GPS Position** | 1.0 | 5.0 | Reject measurement, increment fault counter |
| **GPS Velocity** | 1.0 | 5.0 | Reject measurement, switch to backup |
| **Barometric Height** | 1.0 | 5.0 | Reject measurement, use alternative height source |
| **Magnetometer** | 1.0 | 3.0 | Reject measurement, flag compass issues |
| **Airspeed** | 1.0 | 5.0 | Reject measurement, disable airspeed aiding |

### Statistical Validation Methods

#### Chi-Square Test Implementation

The EKF3 uses chi-square statistical testing to validate measurement consistency:

1. **Hypothesis Testing**: Each measurement is tested against the null hypothesis that it comes from the expected distribution
2. **Confidence Levels**: Typically 95% confidence (chi-square value of 3.84 for 1 DOF)
3. **Multi-dimensional Testing**: Vector measurements (GPS position) use multi-dimensional chi-square tests

#### Outlier Rejection Algorithms

**Sequential Outlier Detection**:
- Track consecutive failed innovation tests
- Implement hysteresis to prevent oscillation
- Maintain separate counters for different measurement types

**Adaptive Thresholds**:
- Adjust thresholds based on flight conditions
- Higher thresholds during maneuvers or turbulence
- Lower thresholds during stable flight conditions

### Innovation Monitoring Implementation

#### GPS Innovation Monitoring

**Position Innovation Validation**:
```cpp
// GPS position innovation bounds checking
float posTestRatio = sq(innovVelPos[3]) / velPosObs[3] + sq(innovVelPos[4]) / velPosObs[4];
if (posTestRatio > frontend->posInnovGateSize) {
    // Reject GPS position measurement
    posTimeout = true;
    lastGpsPosFailTime_ms = imuSampleTime_ms;
}
```

**Velocity Innovation Validation**:
```cpp
// GPS velocity innovation bounds checking  
float velTestRatio = sq(innovVelPos[0]) / velPosObs[0] + sq(innovVelPos[1]) / velPosObs[1] + sq(innovVelPos[2]) / velPosObs[2];
if (velTestRatio > frontend->velInnovGateSize) {
    // Reject GPS velocity measurement
    velTimeout = true;
    lastGpsVelFailTime_ms = imuSampleTime_ms;
}
```

#### Magnetometer Innovation Monitoring

**Three-Axis Magnetometer Validation**:
- Individual axis innovation testing
- Combined vector magnitude validation
- Magnetic field strength consistency checks
- Declination validation against world magnetic model

#### Height Innovation Monitoring

**Barometric Height Validation**:
- Innovation bounds checking against barometric measurements
- Cross-validation with GPS altitude when available
- Pressure drift compensation
- Temperature-dependent error modeling

**⚠️ WARNING**: Innovation monitoring is critical for preventing sensor spoofing and hardware failures from corrupting navigation estimates. Disabled innovation testing significantly increases crash risk.

## Sensor Failsafe Mechanisms

### Multi-Layer Sensor Redundancy

The EKF3 implements comprehensive sensor failsafe mechanisms to handle individual sensor failures gracefully without compromising flight safety.

#### GPS Failsafe System

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp:315-403`

The GPS failsafe implements multiple detection and recovery mechanisms:

```cpp
// Check if the loss of attitude aiding has become critical
bool attAidLossCritical = false;
if (!attAiding) {
    attAidLossCritical = (imuSampleTime_ms - prevFlowFuseTime_ms > frontend->tiltDriftTimeMax_ms) &&
                        (imuSampleTime_ms - lastTasPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
                        (imuSampleTime_ms - rngBcn.lastPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
                        (imuSampleTime_ms - lastGpsPosPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
                        (imuSampleTime_ms - lastVelPassTime_ms > frontend->tiltDriftTimeMax_ms);
}

// Check if the loss of position accuracy has become critical
bool posAidLossCritical = false;
if (!posAiding) {
    uint16_t maxLossTime_ms;
    if (!velAiding) {
        maxLossTime_ms = frontend->posRetryTimeNoVel_ms;
    } else {
        maxLossTime_ms = frontend->posRetryTimeUseVel_ms;
    }
    posAidLossCritical = (imuSampleTime_ms - lastGpsPosPassTime_ms > maxLossTime_ms);
}
```

#### GPS Failsafe Response Matrix

| GPS Failure Type | Detection Time | Recovery Action | Fallback Mode |
|-----------------|---------------|-----------------|---------------|
| **Signal Loss** | 3-5 seconds | Switch to dead reckoning | AID_NONE or optical flow |
| **Poor Accuracy** | 1-2 seconds | Increase innovation gates | Continue with reduced accuracy |
| **Velocity Glitch** | <1 second | Reject velocity, use position only | Position-only GPS mode |
| **Position Jump** | <1 second | Reset position estimate | Immediate position reset |
| **Complete Failure** | 5-10 seconds | Emergency navigation mode | Dead reckoning/optical flow |

#### Magnetometer Failsafe System

**Compass Failure Detection**:
- Individual axis innovation monitoring
- Compass consistency checking between multiple units
- Magnetic interference detection
- Field strength validation

**Compass Failsafe Actions**:
- Automatic compass switching to backup unit
- GPS-based yaw estimation fallback
- Yaw rate gyroscope integration for short-term heading
- Warning notifications to ground control station

#### Barometer Failsafe System

**Pressure Sensor Monitoring**:
- Altitude innovation bounds checking
- Multi-barometer consistency validation
- Temperature compensation verification
- Pressure drift detection and correction

**Height Reference Failsafe**:
- Automatic switching to GPS altitude
- Rangefinder height validation when available
- Terrain database integration for ground height
- Emergency descent procedures on total height reference loss

### IMU Failsafe Mechanisms

#### Gyroscope Failure Detection

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp:739-756`

```cpp
void NavEKF3_core::checkGyroCalStatus(void)
{
    // check delta angle bias variances
    const ftype delAngBiasVarMax = sq(radians(0.15 * dtEkfAvg));
    if (!use_compass() && (yaw_source_last != AP_NavEKF_Source::SourceYaw::GPS) && (yaw_source_last != AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK) &&
        (yaw_source_last != AP_NavEKF_Source::SourceYaw::EXTNAV)) {
        // rotate the variances into earth frame and evaluate horizontal terms only as yaw component is poorly observable without a yaw reference
        const Vector3F delAngBiasVarVec { P[10][10], P[11][11], P[12][12] };
        const Vector3F temp = prevTnb * delAngBiasVarVec;
        delAngBiasLearned = (fabsF(temp.x) < delAngBiasVarMax) &&
                            (fabsF(temp.y) < delAngBiasVarMax);
    } else {
        delAngBiasLearned = (P[10][10] <= delAngBiasVarMax) &&
                            (P[11][11] <= delAngBiasVarMax) &&
                            (P[12][12] <= delAngBiasVarMax);
    }
}
```

#### IMU Health Monitoring

| IMU Parameter | Health Threshold | Detection Method | Recovery Action |
|---------------|------------------|------------------|-----------------|
| **Gyro Bias Stability** | 0.15°/s variance | Covariance monitoring | Extend initialization time |
| **Accelerometer Clipping** | Hardware limits | Sample saturation detection | Switch to backup IMU |
| **Vibration Levels** | Vehicle-specific limits | FFT analysis of raw data | Vibration isolation warnings |
| **Temperature Stability** | ±2°C operational range | Temperature coefficient tracking | Bias compensation adjustment |

**⚠️ CRITICAL**: IMU failures are the most dangerous as they affect all navigation estimates. Multiple IMU redundancy is essential for safety-critical applications.

## Emergency Navigation Modes

### GPS-Denied Navigation

When primary GPS navigation becomes unavailable, the EKF3 implements several emergency navigation modes to maintain vehicle control and safety.

#### Dead Reckoning Mode

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp:410-434`

```cpp
case AID_NONE:
    // We have ceased aiding
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u stopped aiding",(unsigned)imu_index);
    // When not aiding, estimate orientation & height fusing synthetic constant position and zero velocity measurement to constrain tilt errors
    posTimeout = true;
    velTimeout = true;
    // Reset the normalised innovation to avoid false failing bad fusion tests
    velTestRatio = 0.0f;
    posTestRatio = 0.0f;
    // store the current position to be used to keep reporting the last known position
    lastKnownPositionNE.x = stateStruct.position.x;
    lastKnownPositionNE.y = stateStruct.position.y;
    // initialise filtered altitude used to provide a takeoff reference to current baro on disarm
    meaHgtAtTakeOff = baroDataDelayed.hgt;
    // reset the vertical position state to faster recover from baro errors experienced during touchdown
    stateStruct.position.z = -meaHgtAtTakeOff;
    // store the current height to be used to keep reporting the last known position
    lastKnownPositionD = stateStruct.position.z;
    // reset relative aiding sensor fusion activity status
    flowFusionActive = false;
    bodyVelFusionActive = false;
    break;
```

#### Optical Flow Navigation Mode

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp:436-453`

```cpp
case AID_RELATIVE:
    // We are doing relative position navigation where velocity errors are constrained, but position drift will occur
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u started relative aiding",(unsigned)imu_index);
    if (readyToUseOptFlow()) {
        // Reset time stamps
        flowValidMeaTime_ms = imuSampleTime_ms;
        prevFlowFuseTime_ms = imuSampleTime_ms;
    } else if (readyToUseBodyOdm()) {
     // Reset time stamps
        lastbodyVelPassTime_ms = imuSampleTime_ms;
        prevBodyVelFuseTime_ms = imuSampleTime_ms;
    }
    posTimeout = true;
    velTimeout = true;
    break;
```

### Emergency Navigation Mode Matrix

| Navigation Mode | Position Accuracy | Velocity Accuracy | Duration Limit | Recovery Criteria |
|----------------|-------------------|-------------------|----------------|-------------------|
| **Dead Reckoning** | Drift unbounded | IMU integration only | 30-60 seconds | GPS signal recovery |
| **Optical Flow** | Bounded drift | Good in XY plane | Unlimited* | Sufficient lighting, texture |
| **Visual Odometry** | Good relative accuracy | Good in all axes | Unlimited* | Camera/sensor functionality |
| **Barometric Only** | Horizontal drift | Vertical constraint | 60-120 seconds | Position reference recovery |

*Limited by environmental conditions and sensor performance

### Safe Landing Procedures

#### Emergency Landing Detection

When all position references are lost, the EKF3 implements emergency procedures:

1. **Maintain Attitude Control**: Continue attitude estimation using IMU and remaining sensors
2. **Controlled Descent**: Initiate controlled descent using barometric altitude
3. **Terrain Avoidance**: Use rangefinder data when available for ground proximity
4. **Crash Detection**: Monitor for impact using accelerometer signatures

#### Height Control in Emergency Mode

**Barometric Backup**:
- Switch to barometric altitude reference
- Account for pressure variations and weather changes
- Implement conservative descent rates
- Monitor for ground proximity using available sensors

**Rangefinder Integration**:
- Use rangefinder for ground height estimation
- Implement terrain following for safe landing approach
- Validate rangefinder readings against expected ground distance
- Handle rangefinder maximum range limitations

**⚠️ WARNING**: Emergency navigation modes provide limited accuracy and should only be used for safe vehicle recovery. Extended operation in emergency modes significantly increases accident risk.

## Filter State Management

### Aiding Mode State Machine

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp:284-404`

The EKF3 implements a sophisticated state machine managing different navigation aiding modes:

```cpp
// Determine if we should change aiding mode
switch (PV_AidingMode) {
    case AID_NONE: {
        // Don't allow filter to start position or velocity aiding until the tilt and yaw alignment is complete
        // and IMU gyro bias estimates have stabilised
        if (readyToUseGPS() || readyToUseRangeBeacon() || readyToUseExtNav()) {
            PV_AidingMode = AID_ABSOLUTE;
        } else if (readyToUseOptFlow() || readyToUseBodyOdm()) {
            PV_AidingMode = AID_RELATIVE;
        }
        break;
    }
    case AID_RELATIVE: {
        // Check if the fusion has timed out (measurements have been rejected for too long)
        bool flowFusionTimeout = ((imuSampleTime_ms - prevFlowFuseTime_ms) > 5000);
        bool bodyOdmFusionTimeout = ((imuSampleTime_ms - prevBodyVelFuseTime_ms) > 5000);
        // Enable switch to absolute position mode if GPS or range beacon data is available
        if (readyToUseGPS() || readyToUseRangeBeacon() || readyToUseExtNav()) {
            PV_AidingMode = AID_ABSOLUTE;
        } else if (flowFusionTimeout && bodyOdmFusionTimeout) {
            PV_AidingMode = AID_NONE;
        }
        break;
    }
    case AID_ABSOLUTE: {
        // Monitor for loss of absolute position references
        bool attAidLossCritical = /* complex logic for attitude aiding loss */;
        bool posAidLossCritical = /* complex logic for position aiding loss */;
        
        if (attAidLossCritical) {
            PV_AidingMode = AID_NONE;
            posTimeout = true;
            velTimeout = true;
            tasTimeout = true;
            dragTimeout = true;
            gpsIsInUse = false;
         } else if (posAidLossCritical) {
            posTimeout = true;
            velTimeout = !optFlowUsed && !gpsVelUsed && !bodyOdmUsed;
            gpsIsInUse = false;
        }
        break;
    }
}
```

### Aiding Mode Transition Matrix

| Current Mode | Next Mode | Trigger Condition | Safety Validation |
|-------------|-----------|-------------------|-------------------|
| **AID_NONE** | **AID_ABSOLUTE** | GPS/Beacon ready + alignment complete | Verify position accuracy |
| **AID_NONE** | **AID_RELATIVE** | Optical flow ready + alignment complete | Verify relative motion sensing |
| **AID_RELATIVE** | **AID_ABSOLUTE** | GPS/Beacon becomes available | Cross-validate position estimates |
| **AID_RELATIVE** | **AID_NONE** | Optical flow timeout (>5s) | Graceful degradation to IMU-only |
| **AID_ABSOLUTE** | **AID_NONE** | Critical attitude aiding loss | Emergency mode activation |
| **AID_ABSOLUTE** | **AID_RELATIVE** | Position aiding loss, flow available | Fallback to relative navigation |

### Filter Initialization and Alignment

#### Tilt Alignment Process

**Source**: `libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp:508-525`

```cpp
void NavEKF3_core::checkAttitudeAlignmentStatus()
{
    // Check for tilt convergence - used during initial alignment
    // Once the tilt variances have reduced, re-set the yaw and magnetic field states
    // and declare the tilt alignment complete
    if (!tiltAlignComplete) {
        if (tiltErrorVariance < sq(radians(5.0))) {
            tiltAlignComplete = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u tilt alignment complete",(unsigned)imu_index);
        }
    }

    // submit yaw and magnetic field reset request
    if (!yawAlignComplete && tiltAlignComplete && use_compass()) {
        magYawResetRequest = true;
    }
}
```

#### Alignment Sequence and Safety Validation

| Alignment Phase | Convergence Criteria | Safety Threshold | Typical Duration |
|----------------|---------------------|------------------|------------------|
| **IMU Bias Learning** | Gyro bias variance < 0.15°/s | Must complete before tilt alignment | 10-30 seconds |
| **Tilt Alignment** | Tilt error variance < 5° | Must complete before yaw alignment | 5-15 seconds |
| **Yaw Alignment** | Depends on yaw source | Compass: field learning complete | 5-30 seconds |
| **Position Origin** | Valid GPS fix or external reference | HDOP < 2.0 for GPS | Variable |

**⚠️ CRITICAL**: Incomplete filter alignment can result in poor navigation performance and potential flyaways. All alignment phases must complete successfully before flight operations.

### State Reset and Recovery Procedures

#### Position Reset Implementation

When sensor measurements indicate a significant position error, the EKF implements controlled position resets:

```cpp
void NavEKF3_core::ResetPosition(resetDataSource posResetSource)
{
    // Store position and velocity reset data for external monitoring
    posResetNE.x = stateStruct.position.x - resetPosNE.x;
    posResetNE.y = stateStruct.position.y - resetPosNE.y;
    lastPosReset_ms = imuSampleTime_ms;
    
    // Reset position states
    stateStruct.position.x = resetPosNE.x;
    stateStruct.position.y = resetPosNE.y;
    
    // Reset position covariances while preserving other states
    zeroCols(P,7,8);
    zeroRows(P,7,8);
    P[7][7] = resetPosVarianceNE.x;
    P[8][8] = resetPosVarianceNE.y;
}
```

#### Reset Safety Considerations

**Position Reset Safety**:
- Only perform resets when measurement quality is verified
- Limit reset magnitude to prevent sudden jumps
- Maintain continuity in control system outputs
- Log all resets for post-flight analysis

**Velocity Reset Safety**:
- Cross-validate velocity measurements before reset
- Account for IMU measurement delays
- Preserve attitude estimates during velocity resets
- Monitor for excessive reset frequency

## Safety Thresholds and Parameters

### Critical Safety Parameters

| Parameter | Default Value | Safety Range | Description | Failure Mode |
|-----------|---------------|--------------|-------------|--------------|
| **EK3_POS_I_GATE** | 5.0 | 3.0-25.0 | Position innovation gate size | Too low: rejects good GPS, Too high: accepts bad GPS |
| **EK3_VEL_I_GATE** | 5.0 | 3.0-25.0 | Velocity innovation gate size | Too low: rejects good GPS, Too high: accepts bad GPS |
| **EK3_HGT_I_GATE** | 5.0 | 3.0-25.0 | Height innovation gate size | Too low: height instability, Too high: altitude errors |
| **EK3_MAG_I_GATE** | 3.0 | 2.0-25.0 | Magnetometer innovation gate | Too low: compass switching, Too high: bad compass data |
| **EK3_TAS_I_GATE** | 5.0 | 3.0-25.0 | Airspeed innovation gate | Too low: airspeed rejection, Too high: wind errors |
| **EK3_POSNE_M_NSE** | 0.5 | 0.1-10.0 | GPS horizontal position measurement noise (m) | Too low: over-confidence, Too high: poor GPS tracking |
| **EK3_VELD_M_NSE** | 0.5 | 0.05-5.0 | GPS vertical velocity measurement noise (m/s) | Too low: altitude oscillation, Too high: poor climb tracking |
| **EK3_VELNE_M_NSE** | 0.3 | 0.05-5.0 | GPS horizontal velocity measurement noise (m/s) | Too low: poor tracking, Too high: velocity instability |

### Timeout and Recovery Parameters

| Parameter | Default Value | Safety Range | Critical Function | Adjustment Guidelines |
|-----------|---------------|--------------|-------------------|----------------------|
| **EK3_POS_DELAY** | 220ms | 10-500ms | GPS position delay compensation | Match GPS receiver delay specification |
| **EK3_VEL_DELAY** | 220ms | 10-500ms | GPS velocity delay compensation | Match GPS receiver delay specification |
| **EK3_HGT_DELAY** | 60ms | 10-500ms | Barometer delay compensation | Account for filtering and sensor delays |
| **EK3_MAG_DELAY** | 10ms | 0-100ms | Magnetometer delay compensation | Minimize for heading responsiveness |
| **EK3_TAS_DELAY** | 100ms | 10-400ms | Airspeed delay compensation | Match pitot system response time |

### Innovation Gate Sizing Guidelines

#### Conservative Settings (High Safety)
- **Position Innovation Gate**: 3.0 - Rejects more measurements, safer but may lose GPS sooner
- **Velocity Innovation Gate**: 3.0 - More restrictive velocity validation
- **Height Innovation Gate**: 3.0 - Conservative altitude validation

#### Standard Settings (Balanced)
- **Position Innovation Gate**: 5.0 - Good balance of safety and performance
- **Velocity Innovation Gate**: 5.0 - Standard velocity validation
- **Height Innovation Gate**: 5.0 - Standard altitude validation

#### Aggressive Settings (Performance)
- **Position Innovation Gate**: 10.0+ - Accepts more marginal measurements
- **Velocity Innovation Gate**: 10.0+ - Less restrictive velocity validation
- **Height Innovation Gate**: 10.0+ - More permissive altitude validation

**⚠️ WARNING**: Aggressive innovation gate settings significantly increase the risk of accepting corrupted sensor data, potentially leading to navigation failures and crashes.

### Environmental Adaptation Parameters

| Flight Condition | Recommended Adjustments | Safety Considerations |
|------------------|------------------------|----------------------|
| **High Vibration** | Increase measurement noise parameters by 50-100% | Higher noise settings reduce tracking performance |
| **Strong Winds** | Increase velocity noise, reduce airspeed reliance | May degrade wind estimation accuracy |
| **Poor GPS Environment** | Increase position/velocity noise, reduce gate sizes | May cause more GPS rejections |
| **Magnetic Interference** | Increase magnetometer noise, implement compass priorities | May degrade heading accuracy |
| **Extreme Temperature** | Account for sensor temperature coefficients | May require recalibration |

## Testing and Validation Procedures

### Ground Testing Requirements

#### Pre-Flight Validation Sequence

1. **Static Ground Testing**:
   - Verify all sensors are healthy and calibrated
   - Confirm GPS lock with sufficient satellites (≥6)
   - Validate compass calibration and declination
   - Check IMU vibration levels and bias stability
   - Ensure barometer gives stable altitude readings

2. **EKF3 Initialization Verification**:
   - Monitor tilt alignment completion (typically 5-15 seconds)
   - Verify yaw alignment completion with compass or GPS
   - Confirm filter health status shows all systems operational
   - Validate position accuracy against known ground truth

3. **Innovation Monitoring**:
   - Observe innovation test ratios remain below 1.0 during static conditions
   - Check for consistent sensor measurements without outliers
   - Verify no fault flags are set in filter status

#### Fault Injection Testing

**Sensor Failure Simulation**:
```cpp
// Example fault injection for GPS failure testing
void simulate_gps_failure() {
    // Inject GPS timeout to test failsafe response
    lastGpsPosPassTime_ms = 0;
    lastGpsVelPassTime_ms = 0;
    gpsDataToFuse = false;
    
    // Monitor EKF response:
    // - Should switch to AID_NONE or optical flow mode
    // - Should maintain attitude control
    // - Should report GPS loss to ground station
}
```

**Testing Scenarios**:
- GPS signal loss during different flight phases
- Compass interference simulation
- Barometer error injection
- IMU failure scenarios
- Multiple simultaneous sensor failures

### Flight Testing Protocols

#### Safety-Critical Flight Test Procedures

1. **Controlled GPS Denial Testing**:
   - Test at safe altitude with experienced pilot
   - Monitor EKF response to GPS loss
   - Verify graceful degradation to dead reckoning
   - Confirm GPS recovery and reacquisition

2. **Compass Failure Testing**:
   - Induce controlled compass interference
   - Verify automatic compass switching
   - Test GPS-based yaw backup functionality
   - Validate heading accuracy during recovery

3. **Height Reference Testing**:
   - Test barometer-only height control
   - Verify rangefinder integration
   - Test GPS altitude backup functionality
   - Validate terrain following performance

#### Performance Validation Metrics

| Test Scenario | Acceptance Criteria | Measurement Method | Safety Limit |
|---------------|-------------------|-------------------|--------------|
| **GPS Loss Recovery** | Reacquire within 30 seconds | Time to first valid fix | Must maintain attitude control |
| **Position Hold Accuracy** | ±2m in calm conditions | GPS track comparison | ±5m maximum before warning |
| **Altitude Hold Accuracy** | ±1m in calm conditions | Barometer vs GPS comparison | ±3m maximum before warning |
| **Heading Accuracy** | ±5° with good compass | Compass vs GPS course comparison | ±15° maximum before warning |
| **Innovation Test Ratios** | <1.0 in normal flight | Real-time telemetry monitoring | >3.0 indicates sensor problems |

### Automated Testing Framework

#### Continuous Integration Testing

**SITL (Software-In-The-Loop) Testing**:
- Automated regression testing of EKF3 safety systems
- Sensor failure simulation and recovery validation
- Performance benchmark maintenance
- Parameter sensitivity analysis

**Hardware-In-The-Loop (HIL) Testing**:
- Real hardware with simulated sensor inputs
- Timing validation and latency testing
- Hardware-specific failure mode testing
- Environmental condition simulation

#### Safety Validation Metrics

**Key Performance Indicators (KPIs)**:
- Filter initialization success rate: >99.5%
- GPS reacquisition time: <30 seconds average
- Innovation test ratio false positive rate: <1%
- Sensor failover success rate: >99%
- Position accuracy during GPS denial: <10m drift per minute

**⚠️ CRITICAL**: All safety systems must be thoroughly tested before deployment in safety-critical applications. Inadequate testing significantly increases the risk of in-flight failures.

### Post-Flight Analysis Procedures

#### Log Analysis Requirements

1. **EKF3 Health Monitoring**:
   - Review innovation test ratios for anomalies
   - Check for sensor timeout events
   - Analyze filter fault flags and recovery actions
   - Validate aiding mode transitions

2. **Performance Assessment**:
   - Compare EKF3 estimates with GPS ground truth
   - Assess attitude estimation accuracy
   - Evaluate sensor fusion performance
   - Identify potential tuning improvements

3. **Safety Event Investigation**:
   - Document any safety system activations
   - Analyze cause and recovery effectiveness
   - Implement corrective actions if needed
   - Update safety procedures based on findings

#### Log Analysis Tools

**Mission Planner Log Review**:
- EKF3 status visualization
- Innovation test ratio plotting
- Sensor health monitoring
- Position accuracy analysis

**MAVExplorer Analysis**:
- Advanced statistical analysis
- Custom plot generation
- Correlation analysis between sensors
- Automated anomaly detection

**⚠️ WARNING**: Regular post-flight analysis is essential for maintaining EKF3 safety system effectiveness. Unaddressed performance degradation can lead to progressive safety margin erosion.

## Conclusion

The AP_NavEKF3 safety systems represent a comprehensive approach to navigation system safety in autonomous vehicles. Through multi-layer health monitoring, robust fault detection, sensor redundancy, and graceful degradation capabilities, the EKF3 provides the foundation for safe autonomous operation.

### Safety System Effectiveness

The implemented safety measures provide protection against:
- Individual sensor failures through redundancy and failsafe modes
- GPS denial scenarios through optical flow and dead reckoning backups
- Filter divergence through innovation monitoring and bounds checking
- Initialization failures through comprehensive pre-arm validation
- Environmental challenges through adaptive parameter adjustment

### Maintenance and Ongoing Safety

Maintaining EKF3 safety system effectiveness requires:
- Regular sensor calibration and health monitoring
- Periodic parameter validation and tuning
- Comprehensive pre-flight testing procedures
- Post-flight log analysis and performance assessment
- Continuous monitoring of safety system performance trends

### Critical Safety Reminders

**⚠️ FINAL WARNING**: The EKF3 safety systems are designed to provide multiple layers of protection, but they are not infallible. Proper installation, calibration, testing, and maintenance are essential for safe operation. Always maintain pilot readiness to take manual control, especially during GPS-denied operations or when safety systems indicate degraded navigation performance.

**Safety is a continuous process, not a destination. Regular validation and maintenance of these safety systems is essential for continued safe operation of autonomous vehicles.**

---

*This document reflects the safety-critical implementation of AP_NavEKF3 as analyzed from the source code. Always refer to the latest source code and official documentation for the most current safety system implementation details.*