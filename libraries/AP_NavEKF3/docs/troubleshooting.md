# NavEKF3 Troubleshooting Guide

## Overview

The Navigation Extended Kalman Filter version 3 (NavEKF3) is ArduPilot's primary state estimation system, responsible for fusing multiple sensor inputs to provide accurate position, velocity, and attitude estimates. This guide provides comprehensive troubleshooting procedures for diagnosing and resolving common EKF3 issues that can affect navigation accuracy, sensor integration, and overall flight performance.

## Table of Contents

1. [Understanding EKF3 Basics](#understanding-ekf3-basics)
2. [Common Symptoms and Quick Diagnosis](#common-symptoms-and-quick-diagnosis)
3. [Log Analysis and Diagnostic Tools](#log-analysis-and-diagnostic-tools)
4. [Navigation Accuracy Problems](#navigation-accuracy-problems)
5. [Sensor Integration Issues](#sensor-integration-issues)
6. [Performance and Resource Problems](#performance-and-resource-problems)
7. [Parameter Configuration Issues](#parameter-configuration-issues)
8. [Step-by-Step Troubleshooting Procedures](#step-by-step-troubleshooting-procedures)
9. [Advanced Debugging Techniques](#advanced-debugging-techniques)
10. [Preventive Measures and Best Practices](#preventive-measures-and-best-practices)

## Understanding EKF3 Basics

### What is NavEKF3?

NavEKF3 is a sensor fusion algorithm that combines data from multiple sensors (IMU, GPS, compass, barometer, optical flow, rangefinder) to estimate the vehicle's position, velocity, and attitude. It uses statistical methods to weigh each sensor's contribution based on its accuracy and reliability.

### Key Concepts

- **State Estimation**: EKF3 maintains 24 state variables including position, velocity, attitude, sensor biases, and wind estimates
- **Innovation**: The difference between predicted and measured sensor values
- **Variance**: A measure of uncertainty in state estimates
- **Test Ratios**: Normalized innovation values used to assess measurement validity
- **Core Selection**: EKF3 can run multiple instances (cores) simultaneously for redundancy

### EKF3 Architecture

```
Sensors → Prediction → Update → State Estimates → Navigation Outputs
   ↓         ↓         ↓            ↓               ↓
  IMU    Dead       Sensor      Position/       Control
  GPS   Reckoning   Fusion      Velocity/       Systems
 Compass            Process     Attitude
 Baro                           Biases
```

## Common Symptoms and Quick Diagnosis

### Navigation Drift Issues

**Symptoms:**
- Vehicle drifts away from intended position
- Poor loiter performance
- Waypoint navigation errors
- GPS coordinates don't match actual position

**Quick Checks:**
1. Verify GPS lock quality (>6 satellites, HDOP <2.0)
2. Check compass calibration and interference
3. Review EKF3 health status in ground control station
4. Examine innovation values in real-time telemetry

### Attitude Estimation Problems

**Symptoms:**
- Artificial horizon shows incorrect attitude
- Vehicle exhibits unstable flight characteristics
- Attitude jumps or oscillations
- Poor attitude hold performance

**Quick Checks:**
1. Verify IMU calibration status
2. Check for vibration issues (accelerometer clipping)
3. Review gyroscope bias estimates
4. Examine attitude innovation values

### Filter Convergence Issues

**Symptoms:**
- EKF status shows "Not Initialized"
- Pre-arm checks fail with EKF errors
- Frequent lane switching between EKF cores
- Poor GPS/compass health indicators

**Quick Checks:**
1. Allow sufficient warm-up time (minimum 30 seconds)
2. Verify sensor health indicators
3. Check parameter configuration
4. Review startup sequence in logs

## Log Analysis and Diagnostic Tools

### Essential Log Messages

The EKF3 system generates comprehensive diagnostic logs that are crucial for troubleshooting:

#### XKF1 - Primary State Estimates
Contains roll, pitch, yaw, velocity (VN, VE, VD), position (PN, PE, PD), and gyro biases.

**Key Fields to Monitor:**
- **Roll/Pitch/Yaw**: Attitude estimates in degrees
- **VN/VE/VD**: North/East/Down velocity in m/s
- **PN/PE/PD**: North/East/Down position in meters
- **GX/GY/GZ**: Gyro bias estimates in degrees/sec

#### XKF2 - Secondary Estimates
Includes accelerometer biases, wind estimates, and magnetic field data.

**Key Fields to Monitor:**
- **AX/AY/AZ**: Accelerometer bias in m/s²
- **VWN/VWE**: Wind velocity estimates in m/s
- **MN/ME/MD**: Earth frame magnetic field in Gauss
- **MX/MY/MZ**: Body frame magnetic field in Gauss

#### XKF3 - Innovation Analysis
Critical for diagnosing sensor fusion problems.

**Key Fields to Monitor:**
- **IVN/IVE/IVD**: Velocity innovations (predicted vs measured)
- **IPN/IPE/IPD**: Position innovations
- **IMX/IMY/IMZ**: Magnetometer innovations
- **IYAW**: Yaw innovation
- **ErSc**: Error score (higher = less healthy)

#### XKF4 - Variance and Status
Provides filter health metrics and status flags.

**Key Fields to Monitor:**
- **SV/SP/SH**: Square root of velocity/position/height variance
- **SM**: Magnetic field variance
- **FS**: Filter fault status bitmask
- **TS**: Timeout status bitmask
- **SS**: Solution status flags

#### XKF5 - Terrain and Flow Data
Contains optical flow and terrain estimation data.

**Key Fields to Monitor:**
- **FIX/FIY**: Optical flow innovations
- **HAGL**: Height above ground level
- **RI**: Rangefinder innovation
- **eAng/eVel/ePos**: Error magnitudes for angle/velocity/position

### Log Analysis Tools

#### Mission Planner
1. Load log file using Ctrl+F → Log Analysis
2. Navigate to "Log Browser" tab
3. Filter messages by type (XKF1, XKF3, etc.)
4. Use graphing tools to plot innovations and variances
5. Look for patterns, spikes, or unusual values

#### MAVExplorer (Python-based)
```python
# Load log and plot EKF innovations
from pymavlink import mavutil
mlog = mavutil.mavlink_connection('flight.bin')

# Plot velocity innovations
import matplotlib.pyplot as plt
plt.plot(mlog.recv_match(type='XKF3').IVN, label='North Velocity Innovation')
plt.plot(mlog.recv_match(type='XKF3').IVE, label='East Velocity Innovation')
plt.legend()
plt.show()
```

#### Web-based Log Viewers
- UAV Log Viewer (online tool)
- Plotjuggler (offline analysis)
- Custom Python scripts using pymavlink

### Real-time Telemetry Monitoring

#### MAVLink Messages for Real-time Diagnosis

**EKF_STATUS_REPORT (MAVLink message ID 193):**
- Provides real-time filter health status
- Includes velocity/position/height variances
- Shows primary core selection

**VIBRATION (MAVLink message ID 241):**
- Critical for diagnosing IMU issues
- Monitor accelerometer clipping frequency
- Typical values: <30 Hz for good performance

**GPS_RAW_INT and GPS2_RAW_INT:**
- Monitor satellite count and HDOP values
- Check fix type (2D/3D/RTK)
- Compare multiple GPS receivers if available

## Navigation Accuracy Problems

### GPS Integration Issues

#### Poor GPS Signal Quality

**Symptoms:**
- High HDOP values (>2.0)
- Low satellite count (<6)
- Frequent loss of GPS lock
- Large position innovations

**Diagnostic Procedure:**
1. **Check GPS Status Logs:**
   ```
   Log Message: GPS
   Fields to examine:
   - NSats: Number of satellites (should be >6)
   - HDop: Horizontal dilution of precision (<2.0 preferred)
   - Fix: Fix type (3=3D fix, 4=DGPS, 5=RTK Float, 6=RTK Fixed)
   ```

2. **Analyze GPS Health:**
   - Plot GPS velocity vs EKF velocity estimates
   - Look for discrepancies indicating GPS issues
   - Check for GPS jamming or interference

3. **Resolution Steps:**
   - Relocate GPS antenna away from interference sources
   - Use GPS with better multipath rejection
   - Consider upgrading to RTK-capable GPS
   - Adjust EKF3_GPS_CHECK parameter for harsh environments

#### GPS/EKF Velocity Mismatch

**Symptoms:**
- Pre-arm check fails with "EKF3 vel error"
- Large IVN/IVE values in XKF3 logs
- Vehicle drifts during GPS-guided flight

**Diagnostic Steps:**
1. **Compare GPS and EKF velocities:**
   ```
   XKF1 message: VN, VE, VD (EKF estimates)
   GPS message: Spd, GCrs (GPS ground speed and course)
   ```

2. **Check Innovation Values:**
   ```
   XKF3 message: IVN, IVE, IVD
   Acceptable range: ±2 m/s during normal flight
   Values >5 m/s indicate serious mismatch
   ```

3. **Resolution Actions:**
   - Perform compass calibration
   - Check for GPS antenna location issues
   - Verify correct GPS baud rate and protocol
   - Consider GPS type parameter (EK3_GPS_TYPE)

### Compass Integration Problems

#### Compass Calibration Issues

**Symptoms:**
- Poor heading accuracy
- Yaw innovation values consistently high
- Vehicle points wrong direction during missions
- Compass health warnings

**Diagnostic Procedure:**
1. **Examine Compass Health:**
   ```
   COMPASS message:
   - Health: Compass health flag
   - OfsX/OfsY/OfsZ: Compass offsets
   - MotX/MotY/MotZ: Motor compensation values
   ```

2. **Analyze Magnetic Field Data:**
   ```
   XKF2 message:
   - MN/ME/MD: Earth frame magnetic field
   - MX/MY/MZ: Body frame magnetic field
   
   XKF3 message:
   - IMX/IMY/IMZ: Magnetometer innovations
   ```

3. **Check for Interference:**
   - Plot magnetic field strength during motor tests
   - Look for correlation between throttle and compass readings
   - Examine compass consistency between multiple units

**Resolution Steps:**
1. **Perform Comprehensive Compass Calibration:**
   - Use motor calibration for multicopters
   - Calibrate away from magnetic interference
   - Verify calibration quality scores

2. **Adjust Compass Parameters:**
   ```
   EK3_MAG_I_GATE: Innovation gate size (default 3.0)
   EK3_MAG_CAL: Compass calibration mode
   COMPASS_DIA_X/Y/Z: Compass diagonals for advanced calibration
   ```

3. **Consider Hardware Changes:**
   - Relocate compass away from power systems
   - Use external compass on GPS/compass module
   - Shield compass from electromagnetic interference

### Barometer/Height Estimation Issues

#### Altitude Hold Problems

**Symptoms:**
- Vehicle climbs or descends unexpectedly
- Poor altitude hold performance
- Altitude readings inconsistent with GPS
- Height innovations consistently large

**Diagnostic Analysis:**
1. **Check Barometer Data:**
   ```
   BARO message:
   - Alt: Barometric altitude
   - Press: Atmospheric pressure
   - Temp: Temperature readings
   ```

2. **Examine Height Innovations:**
   ```
   XKF3 message: IPD (height innovation)
   XKF4 message: SH (height variance)
   Acceptable IPD range: ±2 meters
   ```

3. **Compare Altitude Sources:**
   - GPS altitude vs barometric altitude
   - Look for consistent offsets or drift
   - Check for pressure changes due to weather

**Resolution Procedures:**
1. **Barometer Calibration:**
   - Perform ground-level pressure calibration
   - Set correct home altitude reference
   - Consider temperature compensation

2. **Parameter Adjustments:**
   ```
   EK3_HGT_I_GATE: Height innovation gate (default 5.0)
   EK3_HGT_DELAY: Height measurement delay compensation
   EK3_ALT_SOURCE: Primary altitude source selection
   ```

3. **Environmental Considerations:**
   - Shield barometer from prop wash
   - Account for weather-related pressure changes
   - Use foam covering to reduce noise

## Sensor Integration Issues

### IMU Problems

#### Accelerometer Issues

**Symptoms:**
- High vibration levels in logs
- Accelerometer clipping events
- Poor attitude estimation
- Noisy acceleration readings

**Diagnostic Steps:**
1. **Analyze Vibration Data:**
   ```
   VIBRATION message:
   - VibeX/Y/Z: RMS accelerometer vibration levels
   - Clip0/1/2: Accelerometer clipping counts
   Target: <30 Hz vibration, minimal clipping
   ```

2. **Check IMU Health:**
   ```
   XKF1 message: GX/GY/GZ (gyro biases)
   XKF2 message: AX/AY/AZ (accel biases)
   Large bias values indicate calibration issues
   ```

3. **Examine Innovation Patterns:**
   - Look for spikes correlating with motor activity
   - Check for consistent bias in specific axes
   - Monitor temperature-related drift

**Resolution Actions:**
1. **Reduce Vibration Sources:**
   - Balance propellers and motors
   - Use vibration damping mounts
   - Check for loose components
   - Ensure proper frame rigidity

2. **IMU Calibration:**
   - Perform accelerometer calibration
   - Use gyroscope calibration procedures
   - Consider temperature calibration

3. **Parameter Optimization:**
   ```
   INS_ACCEL_FILTER: Accelerometer filter frequency
   INS_GYRO_FILTER: Gyroscope filter frequency
   EK3_IMU_MASK: Select specific IMU for EKF3
   ```

#### Gyroscope Drift Issues

**Symptoms:**
- Attitude drift over time
- Large gyro bias estimates
- Poor stability in hover
- Attitude errors accumulating

**Diagnostic Procedure:**
1. **Monitor Gyro Bias Trends:**
   ```
   XKF1 message: GX/GY/GZ
   Plot bias estimates over time
   Look for temperature correlation
   ```

2. **Check Gyro Consistency:**
   ```
   IMU message:
   - GyrX/Y/Z: Raw gyroscope readings
   Compare between multiple IMUs if available
   ```

**Resolution Steps:**
1. **Temperature Compensation:**
   - Allow longer warm-up time
   - Use temperature-calibrated IMUs
   - Monitor environmental conditions

2. **Calibration Procedures:**
   - Perform stationary gyro calibration
   - Use factory calibration reset if available
   - Consider IMU replacement if drift excessive

### Rangefinder Integration

#### Terrain Following Issues

**Symptoms:**
- Poor terrain following performance
- HAGL (Height Above Ground Level) readings inconsistent
- Optical flow navigation problems
- Surface tracking failures

**Diagnostic Analysis:**
1. **Check Rangefinder Data:**
   ```
   XKF5 message:
   - HAGL: Height above ground level
   - RI: Rangefinder innovation
   - meaRng: Measured range
   ```

2. **Analyze Innovation Patterns:**
   - Look for spikes in rangefinder innovations
   - Check for correlation with terrain changes
   - Monitor for consistent offsets

**Resolution Procedures:**
1. **Rangefinder Calibration:**
   - Verify mounting angle and orientation
   - Check for beam width considerations
   - Calibrate offset parameters

2. **Parameter Configuration:**
   ```
   RNGFND_TYPE: Rangefinder type selection
   RNGFND_SCALING: Distance scaling factor
   EK3_RNG_I_GATE: Rangefinder innovation gate
   ```

### Optical Flow Integration

#### Visual Navigation Problems

**Symptoms:**
- Poor performance in GPS-denied environments
- Optical flow innovation spikes
- Drift during position hold
- Flow sensor health warnings

**Diagnostic Steps:**
1. **Monitor Flow Data:**
   ```
   XKF5 message:
   - FIX/FIY: Optical flow innovations in X/Y
   - AFI: Terrain estimator flow innovation
   ```

2. **Check Flow Quality:**
   ```
   OPTICAL_FLOW message:
   - Qual: Flow quality metric
   - FlowX/Y: Raw flow measurements
   ```

**Resolution Actions:**
1. **Sensor Positioning:**
   - Ensure unobstructed downward view
   - Maintain appropriate height above ground
   - Avoid highly reflective or uniform surfaces

2. **Parameter Tuning:**
   ```
   FLOW_TYPE: Flow sensor type
   EK3_FLOW_I_GATE: Flow innovation gate size
   EK3_FLOW_DELAY: Flow measurement delay
   ```

## Performance and Resource Problems

### CPU Overload Detection

#### Timing Constraint Violations

**Symptoms:**
- EKF timing messages show excessive delays
- Main loop timing issues
- Poor control response
- Scheduler overruns

**Diagnostic Tools:**
1. **Examine Timing Data:**
   ```
   XKT message:
   - IMUMin/Max: IMU sample intervals
   - EKFMin/Max: EKF update intervals
   - AngMin/Max: Delta angle timing
   - VMin/Max: Delta velocity timing
   ```

2. **Check System Performance:**
   ```
   PM message:
   - NLon: Number of long running loops
   - NLoop: Total loop count
   - MaxT: Maximum loop time
   ```

**Resolution Strategies:**
1. **Reduce Computation Load:**
   - Disable unnecessary EKF3 cores
   - Reduce logging rates for non-critical messages
   - Optimize parameter update frequencies

2. **System Configuration:**
   ```
   EK3_ENABLE: Enable/disable EKF3 instances
   LOG_BITMASK: Reduce logging overhead
   SCHED_LOOP_RATE: Adjust main loop frequency
   ```

### Memory Exhaustion Issues

#### Resource Allocation Problems

**Symptoms:**
- EKF initialization failures
- Memory allocation errors
- System stability issues
- Performance degradation

**Diagnostic Approach:**
1. **Monitor Memory Usage:**
   - Check available heap memory
   - Monitor buffer allocation status
   - Review memory fragmentation

2. **System Resource Analysis:**
   - Identify memory-intensive features
   - Review buffer sizing parameters
   - Check for memory leaks

**Resolution Methods:**
1. **Optimize Memory Usage:**
   - Reduce buffer sizes where appropriate
   - Disable unused features
   - Consider hardware upgrade

2. **Configuration Adjustments:**
   ```
   EK3_LOG_MASK: Limit logged messages
   LOG_BITMASK: Reduce overall logging
   Various buffer size parameters
   ```

## Parameter Configuration Issues

### Common Configuration Mistakes

#### Innovation Gate Settings

**Problem:** Incorrect innovation gate parameters causing sensor rejection or acceptance of bad data.

**Symptoms:**
- Frequent sensor switching
- Poor sensor fusion performance
- Innovation test ratio values consistently at limits

**Common Mistakes:**
```
EK3_GPS_I_GATE: Default 5.0 (too restrictive: <3.0, too loose: >10.0)
EK3_MAG_I_GATE: Default 3.0 (too restrictive: <2.0, too loose: >5.0)
EK3_HGT_I_GATE: Default 5.0 (too restrictive: <3.0, too loose: >10.0)
EK3_VEL_I_GATE: Default 5.0 (GPS velocity gate)
EK3_POS_I_GATE: Default 5.0 (GPS position gate)
```

**Resolution:**
1. **Analyze Innovation Statistics:**
   - Plot innovation values over time
   - Calculate 95th percentile values
   - Adjust gates to 2-3x typical innovation magnitude

2. **Systematic Tuning:**
   - Start with default values
   - Increase gates if sensors frequently rejected
   - Decrease gates if accepting poor quality data

#### Source Selection Errors

**Problem:** Incorrect sensor source prioritization causing poor navigation performance.

**Common Issues:**
```
EK3_SRC1_POSXY: GPS position source selection
EK3_SRC1_VELXY: GPS velocity source selection  
EK3_SRC1_POSZ: Height source selection
EK3_SRC1_YAW: Yaw source selection
```

**Resolution Steps:**
1. **Review Sensor Availability:**
   - Confirm all configured sensors are present
   - Verify sensor health and quality
   - Check for sensor redundancy

2. **Match Configuration to Application:**
   - GPS-based navigation: Use GPS for position/velocity
   - Indoor/GPS-denied: Use optical flow for velocity
   - Precision applications: Consider RTK GPS

#### Filter Tuning Parameters

**Problem:** Inappropriate process noise settings affecting filter performance.

**Critical Parameters:**
```
EK3_GYRO_P_NSE: Gyroscope process noise (rad/sec)
EK3_ACC_P_NSE: Accelerometer process noise (m/s²)
EK3_GBIAS_P_NSE: Gyro bias process noise
EK3_ABIAS_P_NSE: Accelerometer bias process noise
EK3_MAGE_P_NSE: Earth magnetic field process noise
EK3_MAGB_P_NSE: Body magnetic field process noise
EK3_WIND_P_NSE: Wind velocity process noise
```

**Tuning Guidelines:**
1. **Conservative Starting Values:**
   - Use default parameters as baseline
   - Increase noise values for high-vibration platforms
   - Decrease for very stable platforms

2. **Performance-Based Adjustment:**
   - Higher noise → Faster adaptation but less stability
   - Lower noise → More stability but slower adaptation

## Step-by-Step Troubleshooting Procedures

### Procedure 1: Complete EKF3 Health Check

**When to Use:** General troubleshooting or pre-flight diagnosis

**Steps:**
1. **Pre-flight Preparation:**
   ```
   a. Power on vehicle and wait 60 seconds for warm-up
   b. Connect ground control station
   c. Check GPS lock status (>6 satellites, HDOP <2.0)
   d. Verify compass calibration date and quality
   ```

2. **Real-time Status Check:**
   ```
   a. Monitor EKF status in GCS (should show "Good")
   b. Check attitude display for correct orientation
   c. Verify GPS coordinates match actual location
   d. Confirm altitude reading is reasonable
   ```

3. **Pre-arm Validation:**
   ```
   a. Attempt to arm vehicle
   b. If pre-arm fails, note specific error messages
   c. Address any calibration or health issues
   d. Re-attempt arming after corrections
   ```

4. **Log Analysis Preparation:**
   ```
   a. Enable comprehensive logging
   b. Set LOG_BITMASK to include EKF messages
   c. Ensure sufficient storage space
   d. Plan test flight profile for diagnosis
   ```

### Procedure 2: GPS Integration Troubleshooting

**When to Use:** GPS-related navigation issues or poor position accuracy

**Steps:**
1. **GPS Hardware Verification:**
   ```
   a. Check GPS antenna mounting and connections
   b. Verify GPS module power supply stability
   c. Ensure clear sky view with minimal obstructions
   d. Test GPS performance with dedicated GPS tool
   ```

2. **ArduPilot GPS Configuration:**
   ```
   a. Verify GPS_TYPE parameter matches hardware
   b. Check serial port configuration and baud rate
   c. Confirm GPS protocol settings (UBLOX, NMEA, etc.)
   d. Review GPS health parameters and limits
   ```

3. **EKF3 GPS Integration:**
   ```
   a. Check EK3_SRC1_POSXY and EK3_SRC1_VELXY settings
   b. Review GPS innovation gate parameters
   c. Analyze GPS vs EKF position/velocity differences
   d. Monitor GPS health indicators in real-time
   ```

4. **Flight Test Validation:**
   ```
   a. Perform stationary test with GPS monitoring
   b. Conduct slow-speed GPS guided flight
   c. Test waypoint navigation accuracy
   d. Validate return-to-launch performance
   ```

### Procedure 3: Compass Calibration and Integration

**When to Use:** Heading accuracy issues or magnetic interference problems

**Steps:**
1. **Pre-calibration Assessment:**
   ```
   a. Check current compass offsets and health
   b. Identify potential interference sources
   c. Plan calibration location away from metal/electronics
   d. Verify multiple compass availability if equipped
   ```

2. **Comprehensive Compass Calibration:**
   ```
   a. Use ground control station calibration wizard
   b. Perform both large and small vehicle movements
   c. Include motor calibration for multicopters
   d. Verify calibration completion and quality scores
   ```

3. **Post-calibration Validation:**
   ```
   a. Check compass health indicators
   b. Compare compass readings with known headings
   c. Test for consistency during motor operation
   d. Verify compass selection and priority settings
   ```

4. **EKF3 Magnetometer Integration:**
   ```
   a. Review magnetometer innovation values
   b. Check magnetic field strength consistency
   c. Monitor compass timeout and health status
   d. Validate heading accuracy during flight test
   ```

### Procedure 4: Vibration and IMU Diagnosis

**When to Use:** Attitude estimation problems or high vibration levels

**Steps:**
1. **Vibration Assessment:**
   ```
   a. Review VIBRATION log messages
   b. Check accelerometer clipping frequency
   c. Identify vibration sources (propellers, motors, frame)
   d. Measure vibration levels during motor tests
   ```

2. **Mechanical Improvements:**
   ```
   a. Balance all propellers and motors
   b. Check for loose screws or components
   c. Verify proper motor mounting
   d. Consider vibration damping solutions
   ```

3. **IMU Analysis:**
   ```
   a. Check IMU health and calibration status
   b. Compare readings between multiple IMUs
   c. Monitor gyro and accelerometer bias estimates
   d. Analyze temperature-related drift patterns
   ```

4. **Filter Performance Validation:**
   ```
   a. Review attitude innovation values
   b. Check IMU contribution to EKF3 health score
   c. Monitor attitude accuracy during flight
   d. Validate stability improvements post-modification
   ```

## Advanced Debugging Techniques

### Innovation Analysis Methods

#### Statistical Innovation Analysis

**Purpose:** Quantitative assessment of sensor fusion performance

**Methodology:**
1. **Data Collection:**
   ```python
   # Extract innovation data from logs
   innovations = {
       'velocity_north': log_data['XKF3']['IVN'],
       'velocity_east': log_data['XKF3']['IVE'],
       'position_north': log_data['XKF3']['IPN'],
       'position_east': log_data['XKF3']['IPE'],
       'magnetometer_x': log_data['XKF3']['IMX']
   }
   ```

2. **Statistical Analysis:**
   ```python
   import numpy as np
   
   # Calculate innovation statistics
   for sensor, data in innovations.items():
       mean_innov = np.mean(data)
       std_innov = np.std(data)
       p95_innov = np.percentile(np.abs(data), 95)
       
       print(f"{sensor}: Mean={mean_innov:.2f}, Std={std_innov:.2f}, 95%={p95_innov:.2f}")
   ```

3. **Trend Analysis:**
   - Plot innovations over time
   - Identify periodic patterns
   - Correlate with flight phases or environmental conditions

#### Variance Trending Analysis

**Purpose:** Monitor filter confidence and stability over time

**Key Metrics:**
```python
# Extract variance data
variances = {
    'velocity': log_data['XKF4']['SV'],
    'position': log_data['XKF4']['SP'], 
    'height': log_data['XKF4']['SH'],
    'magnetic': log_data['XKF4']['SM']
}

# Analyze trends
for metric, data in variances.items():
    trend_slope = np.polyfit(range(len(data)), data, 1)[0]
    if trend_slope > threshold:
        print(f"Warning: {metric} variance increasing over time")
```

### Multi-Core EKF Analysis

#### Core Selection Logic

**Understanding Core Switching:**
1. **Monitor Core Health:**
   ```
   XKF4 message: PI (Primary Index)
   XKF3 message: ErSc (Error Score)
   ```

2. **Analyze Switching Patterns:**
   - Frequent switching indicates unstable conditions
   - Consistent core preference suggests good performance
   - Emergency switching reveals sensor failures

3. **Core Performance Comparison:**
   ```python
   # Compare error scores across cores
   for core in [0, 1, 2]:
       core_data = log_data[log_data['XKF3']['C'] == core]
       avg_error = np.mean(core_data['ErSc'])
       print(f"Core {core} average error score: {avg_error:.3f}")
   ```

#### Redundancy Analysis

**Evaluating EKF3 Redundancy:**
1. **Cross-core Consistency:**
   - Compare state estimates between cores
   - Identify divergent behavior
   - Validate sensor assignment logic

2. **Failure Mode Testing:**
   - Simulate sensor failures in logs
   - Analyze automatic failover behavior
   - Verify graceful degradation

### Environmental Factor Analysis

#### Temperature Correlation

**Purpose:** Identify temperature-related sensor drift or bias changes

**Analysis Method:**
```python
# Correlate temperature with sensor biases
temperature = log_data['BARO']['Temp']
gyro_bias_x = log_data['XKF1']['GX']

correlation = np.corrcoef(temperature, gyro_bias_x)[0,1]
if abs(correlation) > 0.7:
    print(f"Strong temperature correlation detected: {correlation:.3f}")
```

#### Vibration Impact Assessment

**Quantifying Vibration Effects:**
1. **Vibration Frequency Analysis:**
   ```python
   from scipy import signal
   
   # Perform FFT on accelerometer data
   accel_x = log_data['IMU']['AccX']
   frequencies, power = signal.welch(accel_x, fs=sample_rate)
   
   # Identify dominant frequencies
   peak_freq = frequencies[np.argmax(power)]
   print(f"Dominant vibration frequency: {peak_freq:.1f} Hz")
   ```

2. **Innovation Correlation:**
   - Correlate vibration levels with innovation spikes
   - Identify specific flight phases affected
   - Quantify performance degradation

## Preventive Measures and Best Practices

### Pre-flight Checks

#### Automated Health Monitoring

**Implement Systematic Checks:**
1. **EKF3 Status Verification:**
   ```
   - GPS lock quality (satellites >6, HDOP <2.0)
   - Compass health and calibration status
   - IMU temperature and calibration
   - Barometer functionality and zero offset
   ```

2. **Innovation Baseline:**
   ```
   - Record typical innovation values for known good conditions
   - Set alerts for values exceeding normal ranges
   - Monitor innovation trends during warm-up period
   ```

3. **Parameter Validation:**
   ```
   - Verify critical EKF3 parameters haven't changed
   - Check sensor source assignments
   - Confirm innovation gate settings
   ```

#### Environmental Assessment

**Pre-flight Environmental Factors:**
1. **Magnetic Environment:**
   - Check for new metal structures or electronics
   - Verify compass readings match expected headings
   - Test for interference during motor operation

2. **GPS Conditions:**
   - Monitor satellite constellation and geometry
   - Check for jamming or interference sources
   - Verify adequate sky visibility

3. **Weather Factors:**
   - Account for pressure changes affecting altitude
   - Consider wind effects on position estimation
   - Plan for turbulence impact on sensors

### Hardware Maintenance

#### Regular Inspection Schedule

**Monthly Checks:**
1. **Vibration Sources:**
   - Inspect propeller balance and condition
   - Check motor mounting tightness
   - Verify frame rigidity and joint integrity

2. **Sensor Mounting:**
   - Confirm flight controller secure mounting
   - Check GPS antenna position and connections
   - Verify compass mounting away from interference

3. **Cable Integrity:**
   - Inspect all sensor cables for damage
   - Verify secure connections
   - Check for electromagnetic interference routing

#### Performance Monitoring

**Trend Analysis:**
1. **Log Review Process:**
   - Regular analysis of flight logs
   - Track innovation value trends over time
   - Monitor sensor health degradation

2. **Performance Metrics:**
   - Establish baseline performance standards
   - Track deviations from normal behavior
   - Implement automated alerting for anomalies

3. **Preventive Replacement:**
   - Replace components showing degradation
   - Update firmware regularly
   - Maintain spare sensors for critical systems

### Configuration Management

#### Parameter Documentation

**Best Practices:**
1. **Configuration Control:**
   - Document all parameter changes with rationale
   - Maintain version control for configurations
   - Test parameter changes systematically

2. **Backup Procedures:**
   - Regular parameter file backups
   - Test restoration procedures
   - Maintain multiple configuration variants

3. **Change Management:**
   - Implement staged parameter updates
   - Document testing procedures for changes
   - Maintain rollback capability

#### Validation Procedures

**Systematic Testing:**
1. **Ground Testing:**
   - Comprehensive sensor validation
   - Parameter change impact assessment
   - Failure mode testing

2. **Flight Testing:**
   - Progressive flight envelope expansion
   - Performance validation at operational limits
   - Emergency procedure verification

3. **Documentation:**
   - Maintain detailed test records
   - Document lessons learned
   - Share best practices with community

## Conclusion

This troubleshooting guide provides comprehensive procedures for diagnosing and resolving NavEKF3 issues. Successful troubleshooting requires systematic analysis of log data, understanding of sensor fusion principles, and methodical application of corrective measures.

### Key Takeaways

1. **Prevention is Better Than Cure:** Regular maintenance and monitoring prevent most EKF3 issues
2. **Log Analysis is Critical:** Comprehensive log analysis provides definitive diagnosis of problems
3. **Systematic Approach:** Follow structured troubleshooting procedures for consistent results
4. **Environmental Awareness:** Consider environmental factors in all troubleshooting efforts
5. **Continuous Monitoring:** Implement ongoing health monitoring for early problem detection

### Additional Resources

- ArduPilot EKF3 Parameter Documentation
- Community Forums and Support Groups
- Professional Training Courses
- Hardware Vendor Support Resources
- Open Source Log Analysis Tools

For complex issues or when standard troubleshooting procedures don't resolve problems, consider consulting with ArduPilot community experts or professional support services.