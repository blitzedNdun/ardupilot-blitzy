# AP_NavEKF2 Sensor Fusion Implementation Guide

## Overview

The AP_NavEKF2 Extended Kalman Filter implements comprehensive sensor fusion algorithms to provide robust state estimation for autonomous vehicle navigation. This guide documents the sensor fusion implementation across multiple measurement types, including safety mechanisms, health monitoring, and failure recovery procedures.

**Source Files:** `AP_NavEKF2_MagFusion.cpp`, `AP_NavEKF2_PosVelFusion.cpp`, `AP_NavEKF2_OptFlowFusion.cpp`, `AP_NavEKF2_AirDataFusion.cpp`, `AP_NavEKF2_RngBcnFusion.cpp`, `AP_NavEKF2_Measurements.cpp`

## Sensor Fusion Architecture

### State Vector and Measurement Processing

The EKF2 maintains a 24-state vector including:
- Quaternion attitude representation (4 states)
- Velocity in NED frame (3 states) 
- Position in NED frame (3 states)
- IMU delta angle bias (3 states)
- IMU delta velocity bias (3 states)
- Wind velocity in NED frame (3 states)
- Earth magnetic field in NED frame (3 states)
- Body magnetic field bias (3 states)

All sensor measurements undergo delayed fusion to account for processing delays and ensure temporal alignment with the IMU-based state predictions.

### Sequential Fusion Architecture

The EKF2 implements sequential sensor fusion where each measurement type is processed independently using dedicated observation models and innovation checks:

```cpp
// Main fusion sequence called each IMU update cycle
void NavEKF2_core::UpdateFilter(bool predict)
{
    // 1. State prediction using IMU measurements
    UpdateStrapdownEquationsNED();
    CovariancePrediction();
    
    // 2. Sequential sensor fusion
    SelectMagFusion();        // Magnetometer fusion
    SelectVelPosFusion();     // GPS/External navigation fusion  
    SelectFlowFusion();       // Optical flow fusion
    SelectTasFusion();        // True airspeed fusion
    SelectBetaFusion();       // Synthetic sideslip fusion
    SelectRngBcnFusion();     // Range beacon fusion
    
    // 3. State and covariance constraining
    ConstrainVariances();
    ConstrainStates();
    ForceSymmetry();
}
```

**Safety Considerations:**
- Fusion order maintains system stability with magnetometer first to establish heading reference
- Innovation gates prevent outlier measurements from corrupting state estimates
- Sensor health monitoring ensures only valid measurements are fused

## Magnetometer Fusion

### Yaw Alignment and Magnetic Field Estimation

**Source:** `AP_NavEKF2_MagFusion.cpp`

The magnetometer fusion subsystem provides heading reference and estimates both Earth magnetic field and sensor bias states.

#### Multi-Stage Yaw Reset Strategy

The system implements a sophisticated yaw reset strategy to handle various flight phases and magnetic environments:

```cpp
void NavEKF2_core::controlMagYawReset()
{
    // 1. Initial yaw alignment during startup
    bool initialResetRequest = initialResetAllowed && !yawAlignComplete;
    
    // 2. Interim resets to recover from ground magnetic anomalies
    bool interimResetRequest = !finalInflightYawInit && 
                              hgtIncreasing && 
                              yawInnovIncreasing && 
                              !largeAngleChange;
    
    // 3. Final reset at sufficient altitude for stable magnetic field
    bool finalResetRequest = (stateStruct.position.z - posDownAtTakeoff) < -EKF2_MAG_FINAL_RESET_ALT;
}
```

**Safety Mechanisms:**
- **Spin Rate Validation:** Yaw resets only occur when vehicle rotation rates are below 0.1745 rad/s (10°/s)
- **Altitude-Based Gating:** Final yaw alignment requires minimum altitude above takeoff to escape ground magnetic interference
- **Anomaly Limiting:** Maximum magnetic anomaly resets (MAG_ANOMALY_RESET_MAX) prevent excessive resets

#### GPS Yaw Alignment for Zero-Sideslip Vehicles

For fixed-wing aircraft, GPS velocity can provide yaw alignment when magnetometer fails:

```cpp
void NavEKF2_core::realignYawGPS()
{
    if (assume_zero_sideslip() && badMagYaw) {
        // Use GPS ground track as yaw reference
        float gpsYaw = wrap_PI(atan2f(gpsDataDelayed.vel.y, gpsDataDelayed.vel.x));
        stateStruct.quat.from_euler(eulerAngles.x, eulerAngles.y, gpsYaw);
        
        // Reset velocity and position states due to yaw change
        ResetVelocity();
        ResetPosition();
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u yaw aligned to GPS velocity", (unsigned)imu_index);
    }
}
```

**Warning:** GPS yaw alignment requires horizontal ground speed exceeding threshold and is only suitable for vehicles with zero-sideslip assumption.

#### Sequential Three-Axis Magnetometer Fusion

```cpp
void NavEKF2_core::FuseMagnetometer()
{
    // Fuse magnetometer measurements sequentially (X, Y, Z axes)
    for (uint8_t obsIndex = 0; obsIndex <= 2; obsIndex++) {
        // Calculate predicted measurement using DCM and magnetic field states
        magPred[obsIndex] = Tbn.row(obsIndex) * (stateStruct.earth_magfield + stateStruct.body_magfield);
        
        // Innovation and variance calculation
        innovMag[obsIndex] = magPred[obsIndex] - magDataDelayed.mag[obsIndex];
        varInnovMag[obsIndex] = P[16+obsIndex][16+obsIndex] + R_MAG;
        
        // Innovation consistency check
        magTestRatio[obsIndex] = sq(innovMag[obsIndex]) / varInnovMag[obsIndex];
        
        if (magTestRatio[obsIndex] < frontend->magInnovGate) {
            // Compute Kalman gain and update states
            // Apply covariance update with symmetry forcing
        }
    }
}
```

**Health Monitoring:**
- Innovation consistency checks with configurable gates
- Magnetic field magnitude validation against expected values
- Timeout detection for magnetometer health assessment

#### Declination Fusion for Drift Constraint

When GPS aiding is unavailable, declination fusion constrains Earth magnetic field drift:

```cpp
void NavEKF2_core::FuseDeclination(ftype declErr)
{
    // Synthetic measurement to maintain published magnetic declination
    ftype predicted_decl = atan2f(stateStruct.earth_magfield.y, stateStruct.earth_magfield.x);
    ftype measured_decl = wrap_PI(predicted_decl + declErr);
    
    // Innovation and Kalman update for magnetic field NE components
    ftype innovation = wrap_PI(predicted_decl - measured_decl);
    
    // Update earth magnetic field states (indices 16-17 in P matrix)
    // Maintain declination consistency when absolute position reference unavailable
}
```

## GPS and External Navigation Fusion

### Position and Velocity State Updates

**Source:** `AP_NavEKF2_PosVelFusion.cpp`

The position and velocity fusion subsystem handles GPS, external navigation sources, and barometric altitude measurements.

#### Multi-Source Position Fusion Priority

```cpp
void NavEKF2_core::SelectVelPosFusion()
{
    // Priority order for position/velocity sources:
    // 1. GPS measurements (when available and healthy)
    // 2. External navigation data (vision/mocap systems)  
    // 3. Velocity-only updates for relative positioning
    
    if (newDataGps && gpsGoodToAlign) {
        // Correct for antenna offset before fusion
        CorrectGPSForAntennaOffset(gpsDataDelayed);
        fuseVelData = true;
        fusePosData = true;
    } else if (newDataExtNav && useExtNavPos) {
        // External navigation with sensor offset correction
        CorrectExtNavForSensorOffset(extNavDataDelayed);
        fuseVelData = useExtNavVel;
        fusePosData = true;
    }
}
```

#### Antenna and Sensor Offset Compensation

**Critical Safety Feature:** Proper sensor offset compensation prevents navigation errors from sensor mounting positions:

```cpp
void NavEKF2_core::CorrectGPSForAntennaOffset(gps_elements &gps_data)
{
    // Compensate for antenna position relative to IMU
    Vector3f posOffsetBody = dal.gps().get_antenna_offset(gps_data.sensor_idx);
    Vector3f posOffsetEarth = prevTnb.mul_transpose(posOffsetBody);
    
    // Apply lever arm correction
    gps_data.pos.x -= posOffsetEarth.x;
    gps_data.pos.y -= posOffsetEarth.y;
    gps_data.pos.z -= posOffsetEarth.z;
    
    // Velocity correction for rotating antenna
    Vector3f velOffsetEarth = prevTnb.mul_transpose(posOffsetBody % correctedDelAng);
    gps_data.vel.x -= velOffsetEarth.x;
    gps_data.vel.y -= velOffsetEarth.y;
    gps_data.vel.z -= velOffsetEarth.z;
}
```

#### State Reset Mechanisms

Position and velocity states require periodic resets to maintain bounded uncertainty:

```cpp
void NavEKF2_core::ResetPosition(void)
{
    // Store reset delta for external consumers
    posResetNE.x = stateStruct.position.x;
    posResetNE.y = stateStruct.position.y;

    // Zero position covariances before reset
    zeroRows(P, 6, 7);
    zeroCols(P, 6, 7);
    
    if (PV_AidingMode == AID_ABSOLUTE) {
        // Use GPS or external nav for absolute position reset
        if (imuSampleTime_ms - lastTimeGpsReceived_ms < 250) {
            // GPS-based reset with velocity compensation for time offset
            stateStruct.position.x = gps_corrected.pos.x + 
                0.001f * gps_corrected.vel.x * (imuDataDelayed.time_ms - gps_corrected.time_ms);
            stateStruct.position.y = gps_corrected.pos.y + 
                0.001f * gps_corrected.vel.y * (imuDataDelayed.time_ms - gps_corrected.time_ms);
        }
    } else {
        // Relative positioning mode
        stateStruct.position = lastKnownPositionNE;
    }
    
    // Calculate and store reset delta
    posResetNE.x = stateStruct.position.x - posResetNE.x;
    posResetNE.y = stateStruct.position.y - posResetNE.y;
}
```

**Warning:** Position resets invalidate previous trajectory data and require notification to external navigation consumers.

#### Height Source Selection and Fusion

Multiple altitude sources are supported with automatic selection based on flight phase and sensor health:

```cpp
void NavEKF2_core::selectHeightForFusion()
{
    // Height source priority (configurable):
    // 1. Barometer - primary for most flight phases
    // 2. Range finder - ground following and landing
    // 3. GPS altitude - backup when baro fails
    // 4. External navigation - vision/mocap systems
    // 5. Range beacon - indoor navigation
    
    switch (frontend->_altSource) {
        case 0: // Barometer
            if (baroDataToFuse && baroHealthy) {
                activeHgtSource = HGT_SOURCE_BARO;
                hgtMea = baroDataDelayed.hgt;
            }
            break;
            
        case 1: // Range finder
            if (rangeDataToFuse && rngValidMeaTime_ms != 0) {
                activeHgtSource = HGT_SOURCE_RNG;
                hgtMea = terrainState - rangeDataDelayed.rng;
            }
            break;
    }
}
```

**Safety Mechanisms:**
- Smooth transitions between height sources prevent discontinuities
- Innovation gates reject outlier altitude measurements
- Terrain collision protection when using range finder height

## Optical Flow Fusion

### Visual-Inertial Navigation Implementation

**Source:** `AP_NavEKF2_OptFlowFusion.cpp`

Optical flow fusion enables velocity estimation using downward-facing cameras, particularly useful for GPS-denied environments.

#### Terrain Height Estimation

A separate single-state EKF estimates terrain height to enable optical flow fusion:

```cpp
void NavEKF2_core::EstimateTerrainOffset()
{
    // Single-state terrain EKF for optical flow navigation
    if (rangeDataToFuse) {
        // Rangefinder-based terrain update
        ftype predicted_range = terrainState - stateStruct.position.z;
        ftype innovation = predicted_range - rangeDataDelayed.rng;
        
        // Kalman gain calculation
        ftype variance = Popt + frontend->_rngNoise;
        ftype gain = Popt / variance;
        
        // Innovation gate checking
        if (sq(innovation) < sq(frontend->_rngInnovGate) * variance) {
            terrainState -= gain * innovation;
            Popt *= (1.0f - gain);
        }
    }
    
    if (flowDataToFuse && !cantFuseFlowData) {
        // Optical flow terrain estimation
        // Calculate predicted LOS rates from current terrain estimate
        // Update terrain state using flow innovations
    }
}
```

#### Motion-Compensated Optical Flow Fusion

```cpp
void NavEKF2_core::FuseOptFlow()
{
    // Calculate sensor offset compensation
    Vector3f bodyOffset = dal.opticalflow().get_pos_offset();
    Vector3f losRateOffset = stateStruct.angErr % bodyOffset;
    
    // Sequential fusion of X and Y optical flow measurements
    for (uint8_t obsIndex = 0; obsIndex <= 1; obsIndex++) {
        // Predicted line-of-sight rate using terrain estimate
        ftype range = terrainState - stateStruct.position.z;
        ftype predicted_los_rate = (stateStruct.velocity[obsIndex] + losRateOffset[obsIndex]) / range;
        
        // Innovation calculation
        ftype innovation = predicted_los_rate - ofDataDelayed.flowRadXYcomp[obsIndex];
        ftype variance = varInnovOptFlow[obsIndex];
        
        // Innovation gate check
        flowTestRatio[obsIndex] = sq(innovation) / variance;
        if (flowTestRatio[obsIndex] < frontend->_flowInnovGate) {
            // Kalman update for velocity and attitude states
            // Apply reduced covariance update (I-KH)P
        }
    }
}
```

**Safety Mechanisms:**
- **Tilt Angle Limiting:** Flow fusion disabled when vehicle tilt exceeds DCM33FlowMin
- **Takeoff Detection:** Flow measurements zeroed during ground handling to prevent drift
- **Velocity Thresholds:** Minimum horizontal velocity required for observable flow measurements
- **Range Validation:** Flow rates gated by maximum allowable LOS rate

#### Optical Flow Quality Assessment

```cpp
void NavEKF2_core::SelectFlowFusion()
{
    // Quality checks before fusion
    flowDataValid = ((imuSampleTime_ms - flowValidMeaTime_ms) < 1000);
    gndOffsetValid = ((imuSampleTime_ms - gndHgtValidTime_ms) < 5000);
    bool tiltOK = (prevTnb.c.z > frontend->DCM33FlowMin);
    
    // Prevent fusion during pickup/handling
    if (!takeOffDetected && ((terrainState - stateStruct.position.z) < 0.5f)) {
        ofDataDelayed.flowRadXYcomp.zero();
        ofDataDelayed.flowRadXY.zero();
        flowDataValid = true;
    }
}
```

**Warning:** Optical flow requires adequate lighting, textured surfaces, and proper height estimation for reliable operation.

## Airspeed and Synthetic Sideslip Fusion

### Wind State Estimation

**Source:** `AP_NavEKF2_AirDataFusion.cpp`

Airspeed fusion enables wind state estimation critical for fixed-wing aircraft energy management and navigation accuracy.

#### True Airspeed Fusion

```cpp
void NavEKF2_core::FuseAirspeed()
{
    // Calculate predicted true airspeed from velocity and wind states
    ftype vn = stateStruct.velocity.x;
    ftype ve = stateStruct.velocity.y; 
    ftype vd = stateStruct.velocity.z;
    ftype vwn = stateStruct.wind_vel.x;
    ftype vwe = stateStruct.wind_vel.y;
    
    ftype VtasPred = norm((ve - vwe), (vn - vwn), vd);
    
    // Only fuse if predicted airspeed is reasonable
    if (VtasPred > 1.0f) {
        // EAS to TAS conversion with atmospheric correction
        ftype EAS2TAS = dal.get_EAS2TAS();
        const ftype R_TAS = sq(constrain_ftype(frontend->_easNoise, 0.5f, 5.0f) * 
                               constrain_ftype(EAS2TAS, 0.9f, 10.0f));
        
        // Calculate observation Jacobians for velocity and wind states
        // Apply Kalman update with conditioning check
        if (temp >= R_TAS) {
            // Compute Kalman gains and update states
            faultStatus.bad_airspeed = false;
        } else {
            // Ill-conditioned update - reset covariance
            CovarianceInit();
            faultStatus.bad_airspeed = true;
        }
    }
}
```

#### Synthetic Sideslip Fusion

For vehicles with zero-sideslip assumption, synthetic sideslip provides additional wind observability:

```cpp
void NavEKF2_core::FuseSideslip()
{
    // Calculate wind-relative velocity in body frame
    Vector3f rel_wind_body = Tbn * Vector3f(stateStruct.velocity.x - stateStruct.wind_vel.x,
                                            stateStruct.velocity.y - stateStruct.wind_vel.y,
                                            stateStruct.velocity.z);
    
    // Only proceed if airspeed is sufficient for observation
    ftype airspeed = rel_wind_body.length();
    if (airspeed > 5.0f) {
        // Zero sideslip assumption: lateral velocity component should be zero
        ftype innovation = rel_wind_body.y / airspeed;  // Normalized sideslip
        
        // Calculate observation Jacobians and apply Kalman update
        // Focus on wind state and attitude corrections
    }
}
```

**Performance Considerations:**
- Airspeed fusion requires wind states to be enabled in EKF configuration
- Minimum airspeed thresholds prevent division by zero and improve observability
- EAS to TAS conversion accounts for altitude and atmospheric conditions

## Range Beacon Fusion

### Indoor and Precision Navigation

**Source:** `AP_NavEKF2_RngBcnFusion.cpp`

Range beacon fusion enables centimeter-level positioning accuracy for indoor navigation and precision applications.

#### Dynamic vs Static Beacon Fusion

```cpp
void NavEKF2_core::SelectRngBcnFusion()
{
    if (rngBcnDataToFuse) {
        if (PV_AidingMode == AID_ABSOLUTE) {
            // Full EKF fusion for dynamic positioning
            FuseRngBcn();
        } else {
            // Simplified 3-state position estimator
            FuseRngBcnStatic();
        }
    }
}
```

#### Full EKF Range Beacon Fusion

```cpp
void NavEKF2_core::FuseRngBcn()
{
    // Calculate predicted range to beacon
    Vector3F deltaPosNED = stateStruct.position - rngBcnDataDelayed.beacon_posNED;
    ftype rngPred = deltaPosNED.length();
    
    // Innovation calculation
    innovRngBcn = rngPred - rngBcnDataDelayed.rng;
    
    if (rngPred > 0.1f) {
        // Calculate observation Jacobians (position states only)
        ftype H_BCN[24] = {};
        H_BCN[6] = -deltaPosNED.x / rngPred;  // North position
        H_BCN[7] = -deltaPosNED.y / rngPred;  // East position  
        H_BCN[8] = -deltaPosNED.z / rngPred;  // Down position
        
        // Innovation variance and Kalman gain calculation
        // Apply position state updates with height source gating
    }
}
```

#### Beacon Constellation Offset Estimation

```cpp
void NavEKF2_core::CalcRangeBeaconPosDownOffset(ftype obsVar, Vector3F &vehiclePos, bool aligning)
{
    // Dual-hypothesis filter for vertical datum alignment
    for (uint8_t hypothesis = 0; hypothesis <= 1; hypothesis++) {
        // Test high and low offset hypotheses
        ftype testOffset = (hypothesis == 0) ? bcnPosOffsetHigh : bcnPosOffsetLow;
        
        // Calculate innovation for each hypothesis
        ftype innovation = (vehiclePos.z + testOffset) - rngBcnDataDelayed.beacon_posNED.z;
        
        // Update hypothesis variances and select best estimate
        // Choose offset with smallest innovation variance
    }
}
```

**Safety Mechanisms:**
- **Geometric Validation:** Beacon positions checked for reasonable geometry
- **Innovation Gating:** Range measurements validated against expected geometry
- **Vertical Datum Management:** Automatic alignment between beacon and EKF reference frames
- **Ambiguity Resolution:** Dual-hypothesis filter handles vertical offset uncertainty

## Sensor Health Monitoring and Failure Recovery

### Innovation Consistency Monitoring

All sensor fusion implementations include innovation consistency checks to detect sensor failures and maintain navigation integrity:

```cpp
// Generic innovation test ratio calculation
ftype testRatio = sq(innovation) / innovationVariance;

if (testRatio < innovationGate) {
    // Measurement passes consistency check - proceed with fusion
    // Update measurement health indicators
    lastPassTime_ms = imuSampleTime_ms;
    consecutiveFailCount = 0;
} else {
    // Measurement fails consistency check
    consecutiveFailCount++;
    if (consecutiveFailCount > maxConsecutiveFails) {
        // Declare sensor unhealthy
        sensorHealthy = false;
        
        // Trigger failsafe actions
        if (isPrimarySensor) {
            // Switch to backup sensor if available
            // Increase measurement noise
            // Notify ground control station
        }
    }
}
```

### Timeout and Degraded Performance Handling

```cpp
void NavEKF2_core::checkSensorTimeouts()
{
    // GPS timeout monitoring
    if ((imuSampleTime_ms - lastTimeGpsReceived_ms) > gpsTimeout_ms) {
        gpsNotAvailable = true;
        
        // Graceful degradation to relative positioning
        if (PV_AidingMode == AID_ABSOLUTE) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF2 IMU%u GPS timeout - switching to relative nav", 
                          (unsigned)imu_index);
            PV_AidingMode = AID_RELATIVE;
        }
    }
    
    // Magnetometer timeout monitoring  
    if ((imuSampleTime_ms - lastHealthyMagTime_ms) > frontend->magFailTimeLimit_ms) {
        magTimeout = true;
        
        // Use GSF yaw estimator as backup
        if (frontend->_gsfUseMask & (1U << imu_index)) {
            useEKFGSF = true;
        }
    }
}
```

### Sensor Switching and Backup Systems

The EKF2 supports automatic switching between redundant sensors:

```cpp
void NavEKF2_core::checkSensorSwitch()
{
    // GPS receiver switching
    if (gpsDataDelayed.sensor_idx != last_gps_idx) {
        // Reset position states when switching GPS receivers
        if (PV_AidingMode == AID_ABSOLUTE) {
            ResetPosition();
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u GPS receiver switch", 
                          (unsigned)imu_index);
        }
        last_gps_idx = gpsDataDelayed.sensor_idx;
    }
    
    // Magnetometer switching  
    if (magSelectIndex != frontend->_magCal) {
        // Request magnetic field state reset on compass change
        magStateResetRequest = true;
        magSelectIndex = frontend->_magCal;
    }
}
```

## Safety-Critical Operational Considerations

### Pre-Flight Validation Requirements

Before enabling autonomous navigation, all sensor fusion subsystems must pass comprehensive health checks:

1. **Magnetometer Validation:**
   - Compass calibration quality check
   - Magnetic field magnitude within expected range
   - Innovation consistency below threshold

2. **GPS Quality Assessment:**
   - Minimum satellite count (typically 6+)
   - HDOP below threshold (typically 2.5)
   - Position accuracy estimates reasonable
   - Velocity accuracy validation

3. **IMU Validation:**
   - Gyroscope bias within limits
   - Accelerometer calibration verified
   - Temperature stability achieved

### Emergency Procedures and Failsafe Integration

The sensor fusion system integrates with ArduPilot's failsafe framework:

```cpp
void NavEKF2_core::checkEmergencyConditions()
{
    // Total navigation failure detection
    if (posHealth < 0.1f && velHealth < 0.1f && hgtHealth < 0.1f) {
        // All navigation estimates unhealthy
        faultStatus.bad_pos_horiz = true;
        faultStatus.bad_pos_vert = true;
        faultStatus.bad_vel_horiz = true;
        faultStatus.bad_vel_vert = true;
        
        // Trigger navigation failsafe
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF2 IMU%u navigation failure - land immediately", 
                      (unsigned)imu_index);
    }
    
    // Innovation threshold monitoring for each sensor type
    if (magTestRatio.max() > frontend->magInnovGate * 2.0f) {
        faultStatus.bad_yaw = true;
    }
    
    if (posTestRatio > frontend->posInnovGate * 2.0f) {
        faultStatus.bad_pos_horiz = true;
    }
}
```

### Performance Monitoring and Optimization

Continuous performance monitoring ensures real-time operation:

- **Computational Load:** Fusion operations must complete within IMU sample intervals
- **Memory Usage:** Buffer management for delayed measurements
- **Numerical Stability:** Covariance matrix conditioning and symmetry enforcement
- **Innovation Statistics:** Tracking measurement consistency over time

## Troubleshooting Common Issues

### Magnetometer Fusion Problems

**Symptoms:** Poor heading accuracy, constant yaw drift, EKF yaw reset messages

**Solutions:**
- Verify compass calibration quality
- Check for magnetic interference sources
- Ensure adequate separation from power systems
- Consider GPS yaw alignment for fixed-wing aircraft

### GPS Navigation Degradation  

**Symptoms:** Position drift, GPS timeout messages, switching to relative navigation

**Solutions:**
- Verify GPS antenna placement and ground plane
- Check for RF interference sources  
- Validate GPS configuration and update rates
- Consider RTK or external navigation backup

### Optical Flow Issues

**Symptoms:** Flow fusion timeout, terrain estimation failures, velocity drift in GPS-denied flight

**Solutions:**
- Ensure adequate lighting and surface texture
- Verify flow sensor orientation and mounting
- Check rangefinder operation for terrain estimation
- Validate takeoff detection sensitivity

## Conclusion

The AP_NavEKF2 sensor fusion implementation provides robust multi-sensor navigation through sophisticated algorithms, comprehensive health monitoring, and graceful degradation capabilities. Understanding the fusion mechanisms, safety features, and failure recovery procedures is essential for safe autonomous vehicle operation.

For detailed parameter configuration and advanced troubleshooting, refer to the [parameter reference guide](parameter_reference.md) and [algorithm overview](algorithm_overview.md).

---

**Document Version:** 1.0  
**Last Updated:** Based on source analysis of AP_NavEKF2 implementation  
**Source Files:** Multiple fusion implementation files in libraries/AP_NavEKF2/  
**Related Documentation:** algorithm_overview.md, parameter_reference.md