# AP_AHRS Troubleshooting Guide

## Table of Contents

- [Overview](#overview)
- [Diagnostic Tools and Data Sources](#diagnostic-tools-and-data-sources)
- [Common AHRS Issues](#common-ahrs-issues)
- [Log Analysis Procedures](#log-analysis-procedures)
- [Sensor Problem Identification](#sensor-problem-identification)
- [Performance Debugging](#performance-debugging)
- [Attitude Estimation Problems](#attitude-estimation-problems)
- [Integration Issues](#integration-issues)
- [Safety-Critical Troubleshooting](#safety-critical-troubleshooting)
- [FAQ - Common Questions](#faq---common-questions)

## Overview

The AP_AHRS (Attitude and Heading Reference System) is a safety-critical subsystem responsible for providing accurate attitude, heading, and navigation data to ArduPilot's flight control systems. This troubleshooting guide provides systematic approaches to diagnosing and resolving AHRS operational issues.

**⚠️ SAFETY WARNING**: AHRS failures can lead to loss of vehicle control. Always perform thorough ground testing after resolving any AHRS issues and ensure all pre-arm checks pass before flight.

### Key AHRS Components

- **Sensor Fusion Backends**: DCM, NavEKF2, NavEKF3, External AHRS, SITL
- **Primary Sensors**: IMU (gyroscope, accelerometer), GPS, compass, barometer
- **Secondary Sensors**: Airspeed, rangefinder, optical flow
- **Data Logging**: High-rate logging at 400-1000Hz for comprehensive analysis

## Diagnostic Tools and Data Sources

### Available Log Messages

The AHRS system provides several log message types for diagnostic analysis:

| Log Type | Rate | Key Fields | Diagnostic Use |
|----------|------|------------|----------------|
| **ATT** | 10Hz | Roll, Pitch, Yaw, DesRoll, DesPitch, DesYaw, AEKF | Primary attitude analysis |
| **AHR2** | 10Hz | Roll, Pitch, Yaw, Alt, Lat, Lng, Q1-Q4 | Backup AHRS comparison |
| **POS** | 10Hz | Lat, Lng, Alt, RelHomeAlt, RelOriginAlt | Position estimation accuracy |
| **ORGN** | Event | Type, Lat, Lng, Alt | Origin initialization tracking |
| **AOA** | 10Hz | AOA, SSA | Angle of attack analysis (Plane only) |
| **ATSC** | 10Hz | AngPScX/Y/Z, PDScX/Y/Z | Attitude controller scaling |

### Real-Time Telemetry Parameters

Key MAVLink messages for real-time AHRS monitoring:

- **ATTITUDE**: Current attitude estimates and targets
- **EKF_STATUS_REPORT**: Extended Kalman Filter health and status
- **VIBRATION**: IMU vibration levels affecting attitude estimation
- **GPS_RAW_INT**: GPS signal quality and accuracy metrics
- **RAW_IMU**: Raw inertial sensor data for hardware validation

### Ground Control Station Tools

- **Mission Planner**: Log Review, Real-time Flight Data, Parameter Analysis
- **MAVExplorer**: Python-based advanced log analysis and plotting
- **QGroundControl**: Basic telemetry monitoring and parameter configuration
- **Flight Review**: Web-based automated log analysis and issue detection

## Common AHRS Issues

### Issue Categories

1. **Attitude Estimation Errors**
   - Incorrect roll/pitch readings
   - Yaw drift or instability
   - Attitude lag or oscillation

2. **Position Accuracy Problems**
   - GPS/EKF position drift
   - Altitude estimation errors
   - Home position initialization failures

3. **Sensor Integration Failures**
   - IMU calibration issues
   - Compass interference
   - GPS signal quality problems

4. **Performance Degradation**
   - High CPU usage
   - Loop time overruns
   - Memory constraints

## Log Analysis Procedures

### Basic Log Analysis Workflow

1. **Download and Open Log Files**
   ```
   Use Mission Planner Log Review or MAVExplorer:
   - Identify flight segments with issues
   - Check for ERROR messages in log
   - Review AHRS-related message types
   ```

2. **Initial Health Assessment**
   ```
   Key checks:
   - Pre-arm check results
   - EKF status flags
   - Sensor health indicators
   - Vibration levels
   ```

3. **Attitude Analysis**
   ```python
   # MAVExplorer example for attitude analysis
   graph ATT.Roll ATT.Pitch ATT.Yaw
   graph ATT.DesRoll ATT.DesPitch ATT.DesYaw
   
   # Check for attitude tracking errors
   graph ATT.Roll-ATT.DesRoll ATT.Pitch-ATT.DesPitch
   ```

### Advanced Log Analysis Techniques

#### Attitude Estimation Accuracy

```python
# Compare primary and backup AHRS data
graph ATT.Roll AHR2.Roll
graph ATT.Pitch AHR2.Pitch
graph ATT.Yaw AHR2.Yaw

# Check quaternion consistency
graph AHR2.Q1 AHR2.Q2 AHR2.Q3 AHR2.Q4
```

#### Position Estimation Validation

```python
# Position accuracy analysis
graph POS.Lat POS.Lng
graph POS.Alt POS.RelHomeAlt POS.RelOriginAlt

# GPS vs AHRS position comparison  
graph GPS.Lat POS.Lat
graph GPS.Lng POS.Lng
graph GPS.Alt POS.Alt
```

#### EKF Performance Analysis

```python
# EKF innovation and variance analysis
graph NKF1.IVN NKF1.IVE NKF1.IVD
graph NKF1.IPN NKF1.IPE NKF1.IPD

# EKF health status monitoring
graph NKF5.normInnov NKF5.FIX NKF5.FS
```

### Identifying Critical Events

#### Pre-Arm Check Failures

```
Event Types to Monitor:
- "PreArm: AHRS: not using configured AHRS type"
- "PreArm: AHRS: EKF attitude is bad"
- "PreArm: AHRS: GPS Speed inconsistent with inertial nav"
- "PreArm: AHRS: Compass not calibrated"
```

#### Runtime AHRS Errors

```
Error Patterns:
- "AHRS: DCM matrix reset"
- "AHRS: EKF lane switch"
- "AHRS: GPS glitch"
- "AHRS: High accel bias"
```

## Sensor Problem Identification

### IMU Sensor Issues

#### Vibration Problems

**Symptoms:**
- Erratic attitude readings
- Poor attitude control performance
- High innovation values in EKF logs

**Diagnostic Procedure:**
1. Check VIBE message in logs:
   ```python
   graph VIBE.VibeX VIBE.VibeY VIBE.VibeZ
   ```
2. Target vibration levels: <30 for good performance, <60 acceptable
3. Check accelerometer clipping in IMU messages

**Solutions:**
- Improve vibration isolation mounting
- Balance propellers and motors
- Check for loose components
- Consider IMU filtering parameter adjustments

#### IMU Calibration Issues

**Symptoms:**
- Attitude drift during flight
- Poor stabilization performance
- EKF innovation errors

**Diagnostic Procedure:**
1. Review IMU calibration status:
   ```
   Parameters to check:
   - INS_ACCSCAL_X/Y/Z
   - INS_ACCOFFS_X/Y/Z
   - INS_GYROFFS_X/Y/Z
   ```
2. Check for temperature-dependent drift
3. Validate accelerometer scaling factors

**Solutions:**
- Perform IMU calibration procedure
- Check for temperature effects
- Verify mounting orientation
- Consider hardware replacement if persistent

### GPS Integration Problems

#### GPS Signal Quality Issues

**Symptoms:**
- Position drift or jumps
- EKF GPS innovations high
- Intermittent GPS fix loss

**Diagnostic Procedure:**
1. Analyze GPS message data:
   ```python
   graph GPS.NSats GPS.HDop GPS.Fix
   graph GPS.Spd GPS.GCrs GPS.VZ
   ```
2. Check GPS position accuracy metrics
3. Review satellite constellation visibility

**Solutions:**
- Improve GPS antenna placement
- Check for RF interference sources
- Configure GPS for specific constellation
- Consider RTK GPS for precision applications

#### GPS/EKF Integration Issues

**Symptoms:**
- Large GPS innovations in EKF
- Position estimation errors
- EKF resets or lane switches

**Diagnostic Procedure:**
1. Check EKF GPS fusion health:
   ```python
   graph NKF1.IPN NKF1.IPE NKF1.IPD
   graph NKF5.hasPosHoriz NKF5.hasPosVert
   ```
2. Analyze GPS delay compensation
3. Review GPS noise parameter settings

**Solutions:**
- Tune GPS noise parameters (EK3_GPS_*_NOISE)
- Adjust GPS delay settings
- Consider GPS switching logic parameters
- Validate GPS antenna phase center

### Compass Integration Problems

#### Compass Calibration Issues

**Symptoms:**
- Yaw drift during flight
- Poor heading accuracy
- Compass inconsistency errors

**Diagnostic Procedure:**
1. Check compass calibration parameters:
   ```
   COMPASS_OFS_X/Y/Z
   COMPASS_DIA_X/Y/Z
   COMPASS_ODI_X/Y/Z
   ```
2. Review compass health indicators
3. Analyze magnetic field strength variations

**Solutions:**
- Perform compass calibration in magnetically clean environment
- Check for magnetic interference sources
- Verify compass orientation parameters
- Consider external compass installation

#### Magnetic Interference

**Symptoms:**
- Compass readings vary with throttle
- Yaw control instability
- Navigation errors in heading-dependent modes

**Diagnostic Procedure:**
1. Analyze compass vs motor output correlation:
   ```python
   graph MAG.MagX MAG.MagY MAG.MagZ
   graph RCOU.C1 RCOU.C2 RCOU.C3 RCOU.C4
   ```
2. Check for consistent magnetic field strength
3. Review compass interference compensation

**Solutions:**
- Relocate compass away from power systems
- Implement compass motor interference compensation
- Use external compass on GPS/compass module
- Consider multiple compass redundancy

## Performance Debugging

### CPU Performance Issues

#### High Loop Times

**Symptoms:**
- PM.NLoop values >1
- Slow attitude response
- Telemetry delays

**Diagnostic Procedure:**
1. Analyze scheduler performance:
   ```python
   graph PM.NLoop PM.NLong PM.MaxT
   graph PM.Mem PM.Load
   ```
2. Check for specific task overruns
3. Review memory usage patterns

**Solutions:**
- Reduce logging rates
- Disable non-essential features
- Optimize sensor update rates
- Consider hardware upgrade

#### Memory Constraints

**Symptoms:**
- System resets
- Feature limitations
- Degraded performance

**Diagnostic Procedure:**
1. Monitor memory usage:
   ```python
   graph PM.Mem
   ```
2. Check for memory leaks
3. Review enabled features

**Solutions:**
- Disable unused features via parameters
- Reduce log message rates
- Consider firmware variants
- Monitor heap fragmentation

### EKF Performance Tuning

#### Innovation Sequence Analysis

**Diagnostic Procedure:**
1. Plot EKF innovations:
   ```python
   graph NKF1.IVN NKF1.IVE NKF1.IVD
   graph NKF1.IVX NKF1.IVY NKF1.IVZ
   ```
2. Check innovation consistency
3. Analyze innovation statistics

**Solutions:**
- Adjust sensor noise parameters
- Tune process noise settings
- Review sensor timing parameters
- Consider multi-EKF configuration

#### Filter Convergence Issues

**Symptoms:**
- Slow filter convergence after startup
- Poor position accuracy
- Frequent EKF resets

**Diagnostic Procedure:**
1. Review EKF status flags:
   ```python
   graph NKF5.normInnov NKF5.FIX NKF5.FS
   ```
2. Check filter initialization conditions
3. Analyze sensor fusion health

**Solutions:**
- Adjust EKF timing parameters
- Improve initial conditions
- Review sensor availability
- Consider EKF variant selection

## Attitude Estimation Problems

### Roll and Pitch Estimation Errors

#### Accelerometer-Based Attitude Errors

**Symptoms:**
- Attitude errors during acceleration
- Bank angle limitations
- False horizon detection

**Diagnostic Procedures:**
1. Compare attitude sources:
   ```python
   graph ATT.Roll AHR2.Roll
   graph IMU.AccX IMU.AccY IMU.AccZ
   ```
2. Check accelerometer bias and scaling
3. Analyze dynamic acceleration effects

**Solutions:**
- Improve accelerometer calibration
- Consider complementary filtering
- Adjust attitude estimation parameters
- Implement acceleration compensation

#### Gyroscope Integration Errors

**Symptoms:**
- Attitude drift over time
- Poor rate control performance
- Gyroscope bias variations

**Diagnostic Procedures:**
1. Monitor gyroscope bias:
   ```python
   graph IMU.GyrX IMU.GyrY IMU.GyrZ
   graph NKF1.GX NKF1.GY NKF1.GZ
   ```
2. Check temperature effects on bias
3. Validate gyroscope scaling

**Solutions:**
- Perform gyroscope calibration
- Implement temperature compensation
- Check for mechanical stress
- Consider hardware replacement

### Yaw Estimation Problems

#### Compass-Based Yaw Errors

**Symptoms:**
- Yaw drift in GPS-denied environments
- Poor heading hold performance
- Navigation errors

**Diagnostic Procedures:**
1. Analyze compass data quality:
   ```python
   graph MAG.MagX MAG.MagY MAG.MagZ
   graph MAG.Health
   ```
2. Check declination settings
3. Review compass/GPS heading comparison

**Solutions:**
- Verify compass calibration
- Check magnetic declination parameter
- Implement heading initialization procedures
- Consider GPS heading backup

#### GPS-Based Yaw Estimation

**Symptoms:**
- Yaw errors at low speeds
- Poor heading accuracy during hover
- GPS course vs compass disagreement

**Diagnostic Procedures:**
1. Compare GPS course and compass heading:
   ```python
   graph GPS.GCrs ATT.Yaw
   graph GPS.Spd GPS.VZ
   ```
2. Check GPS velocity accuracy
3. Analyze heading estimation during motion

**Solutions:**
- Tune GPS/compass fusion parameters
- Implement speed-dependent heading logic
- Consider dual GPS heading systems
- Use compass for low-speed operations

## Integration Issues

### Multi-Backend AHRS Issues

#### EKF vs DCM Consistency

**Symptoms:**
- Attitude differences between backends
- Inconsistent navigation performance
- Backend switching events

**Diagnostic Procedures:**
1. Compare backend outputs:
   ```python
   graph ATT.Roll AHR2.Roll
   graph ATT.AEKF  # Active EKF indicator
   ```
2. Check backend health metrics
3. Review switching conditions

**Solutions:**
- Align backend configurations
- Tune switching thresholds
- Implement backend validation
- Consider single backend operation

#### External AHRS Integration

**Symptoms:**
- Data latency issues
- Protocol communication errors
- Attitude reference misalignment

**Diagnostic Procedures:**
1. Check external AHRS status:
   ```python
   graph EAHR.Roll EAHR.Pitch EAHR.Yaw
   graph EAHR.Health
   ```
2. Validate communication timing
3. Review coordinate frame alignment

**Solutions:**
- Verify communication parameters
- Check timing synchronization
- Align coordinate frames
- Implement data validation

### Vehicle-Specific Integration Issues

#### Multirotor-Specific Problems

**Common Issues:**
- Attitude lag during aggressive maneuvers
- Position drift in GPS-denied flight
- Vibration-induced estimation errors

**Solutions:**
- Tune attitude controller parameters
- Implement optical flow integration
- Improve vibration isolation
- Consider higher-rate sensors

#### Fixed-Wing-Specific Problems

**Common Issues:**
- Airspeed integration errors
- Bank angle limitations
- Wind estimation inaccuracies

**Solutions:**
- Calibrate airspeed sensors
- Tune wind estimation parameters
- Implement sideslip compensation
- Consider GPS-aided navigation

#### Ground Vehicle Issues

**Common Issues:**
- Attitude errors on slopes
- GPS heading at low speeds
- Wheel slip detection

**Solutions:**
- Implement terrain compensation
- Use compass for heading at low speeds
- Integrate wheel odometry
- Consider ground-specific filters

## Safety-Critical Troubleshooting

### Pre-Arm Check Failures

#### AHRS Pre-Arm Diagnostics

**Critical Pre-Arm Checks:**
1. **AHRS Type Configuration**
   ```
   Error: "PreArm: AHRS: not using configured AHRS type"
   Resolution: Verify AHRS_EKF_TYPE parameter matches available backends
   ```

2. **EKF Attitude Health**
   ```
   Error: "PreArm: AHRS: EKF attitude is bad"
   Resolution: Check sensor calibration and EKF convergence
   ```

3. **GPS Consistency**
   ```
   Error: "PreArm: AHRS: GPS Speed inconsistent with inertial nav"
   Resolution: Verify GPS accuracy and EKF GPS fusion
   ```

4. **Compass Calibration**
   ```
   Error: "PreArm: AHRS: Compass not calibrated"
   Resolution: Perform compass calibration procedure
   ```

### In-Flight Safety Monitoring

#### Failsafe Condition Detection

**Attitude Estimation Failsafe:**
- Monitor attitude estimation accuracy
- Implement backup estimation methods
- Configure safe recovery modes

**GPS Failsafe Integration:**
- Monitor GPS quality metrics
- Implement GPS-denied operation
- Configure RTL behavior

**EKF Health Monitoring:**
- Monitor innovation sequences
- Detect filter divergence
- Implement EKF reset procedures

### Emergency Recovery Procedures

#### AHRS Failure Recovery

**Immediate Actions:**
1. Switch to manual flight mode
2. Verify sensor readings
3. Attempt system reset
4. Land as soon as safely possible

**Post-Flight Analysis:**
1. Download and analyze logs
2. Check sensor hardware
3. Verify configuration parameters
4. Test system on ground

## FAQ - Common Questions

### General AHRS Questions

**Q: What is the difference between DCM and EKF backends?**

A: DCM (Direction Cosine Matrix) is a simpler, more computationally efficient attitude estimation algorithm that fuses gyroscope, accelerometer, and compass data. EKF (Extended Kalman Filter) is more sophisticated, providing position and velocity estimation in addition to attitude, with better handling of sensor noise and failures.

**Q: Which AHRS backend should I use?**

A: For most applications, EKF3 is recommended as it provides the most comprehensive navigation solution. Use DCM for resource-constrained systems or when only attitude estimation is needed. The selection depends on your hardware capabilities and requirements.

**Q: How often should I calibrate AHRS sensors?**

A: IMU calibration should be performed after any hardware changes or if drift is observed. Compass calibration should be done regularly, especially after electromagnetic environment changes. GPS typically doesn't require user calibration.

### Troubleshooting-Specific Questions

**Q: My vehicle has attitude drift during flight. What should I check?**

A: Common causes include:
1. Poor IMU calibration - recalibrate accelerometers and gyroscopes
2. Vibration issues - check mounting and vibration levels
3. Temperature effects - monitor sensor temperature variation
4. Compass interference - check for magnetic field disturbances

**Q: The EKF keeps resetting. What's wrong?**

A: EKF resets typically indicate:
1. Poor sensor data quality - check GPS, compass, and IMU health
2. Innovation sequence failures - tune sensor noise parameters
3. Large position jumps - verify GPS accuracy and consistency
4. Timing issues - check sensor update rates and delays

**Q: How do I interpret EKF innovation values?**

A: Innovation values represent the difference between predicted and measured sensor values:
- Values should be within ±3 standard deviations normally
- Consistent high values indicate sensor issues or tuning problems
- Spiky patterns suggest intermittent sensor problems
- Gradual increases may indicate sensor drift

**Q: My compass readings seem incorrect. How do I diagnose this?**

A: Compass troubleshooting steps:
1. Check calibration quality - ensure good figure-8 patterns during calibration
2. Monitor magnetic field strength - should be consistent with local field
3. Check for interference - correlate readings with motor output
4. Verify declination setting - ensure correct for your location
5. Consider external compass - reduce electromagnetic interference

**Q: What vibration levels are acceptable?**

A: Vibration guidelines:
- **Excellent**: <15 for all axes
- **Good**: 15-30 for all axes  
- **Acceptable**: 30-60 for all axes
- **Poor**: >60 for any axis

Higher levels can cause attitude estimation errors and should be addressed through mechanical improvements.

**Q: How do I optimize AHRS performance for my specific vehicle?**

A: Vehicle-specific optimization:
1. **Multirotors**: Focus on vibration reduction, fast attitude response
2. **Fixed-wing**: Emphasize airspeed integration, wind estimation
3. **Ground vehicles**: Consider terrain following, low-speed heading
4. **Boats**: Account for wave motion, compass deviation

**Q: What should I do if I get pre-arm failures?**

A: Pre-arm failure resolution:
1. Read the specific error message carefully
2. Check sensor health and calibration status
3. Verify parameter configuration
4. Allow adequate time for filter convergence
5. Check environmental conditions (GPS satellites, magnetic interference)

**Q: Can I fly with AHRS warnings?**

A: **NO** - Never fly with AHRS-related pre-arm failures or warnings. AHRS is safety-critical and failures can lead to loss of control. Always resolve all AHRS issues before flight.

### Performance Questions

**Q: My AHRS seems slow to respond. What can I do?**

A: Performance improvement strategies:
1. Check CPU load and reduce if necessary
2. Increase sensor update rates if hardware supports
3. Tune filter parameters for faster convergence
4. Reduce computational load by disabling unused features
5. Consider hardware upgrade for better performance

**Q: How do I know if my AHRS is working correctly?**

A: Health indicators:
1. All pre-arm checks pass consistently
2. Attitude tracking matches control inputs
3. Position hold maintains position accurately
4. No EKF innovations exceed normal ranges
5. Sensor health flags remain good throughout flight

---

**For additional support:**
- ArduPilot Discussion Forum: https://discuss.ardupilot.org/
- ArduPilot Documentation: https://ardupilot.org/dev/
- GitHub Issues: https://github.com/ArduPilot/ardupilot/issues

**⚠️ FINAL SAFETY REMINDER**: Always perform thorough ground testing after any AHRS modifications. Never compromise on AHRS reliability as it directly affects flight safety.