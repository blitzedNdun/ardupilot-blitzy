# AntennaTracker Calibration Procedures

This document provides comprehensive step-by-step calibration procedures for the ArduPilot AntennaTracker system. Proper calibration is essential for accurate target tracking and safe operation.

## Table of Contents

1. [Safety Guidelines](#safety-guidelines)
2. [Prerequisites](#prerequisites)
3. [Compass Calibration](#compass-calibration)
4. [Accelerometer Leveling](#accelerometer-leveling)
5. [Servo Range Calibration](#servo-range-calibration)
6. [PID Controller Tuning](#pid-controller-tuning)
7. [System Validation](#system-validation)
8. [Troubleshooting](#troubleshooting)

## Safety Guidelines

⚠️ **CRITICAL SAFETY WARNINGS** ⚠️

- **NEVER** perform calibration with the antenna tracker powered by inadequate power supply
- **ALWAYS** ensure all mechanical connections are secure before calibration
- **STOP IMMEDIATELY** if the tracker exhibits oscillation or erratic movement
- Keep hands and objects clear of moving parts during servo calibration
- Perform compass calibration outdoors, away from metal structures and electromagnetic interference
- Have emergency stop procedures ready during all calibration phases

## Prerequisites

### Required Equipment
- AntennaTracker flight controller (Flymaple, Pixhawk, etc.)
- Calibrated antenna tracker hardware assembly
- Power supply adequate for servos and electronics
- Computer with Mission Planner or MAVProxy installed
- USB cable or telemetry radio for communication
- Non-magnetic screwdriver for adjustments

### Environmental Requirements
- **Compass Calibration**: Outdoor location, >50m from large metal objects, vehicles, or power lines
- **Other Calibrations**: Indoor or outdoor, level surface, minimal vibration
- Temperature: Within operating range of all components
- Wind conditions: <10 mph for accurate calibration

### Pre-Calibration Checklist
- [ ] Antenna tracker mechanically assembled and secure
- [ ] All electrical connections verified
- [ ] Servos moving freely without binding
- [ ] Flight controller mounted rigidly on moving platform
- [ ] Power supply provides stable voltage
- [ ] Communication link established with ground station

## Compass Calibration

**Purpose**: Calibrate the magnetometer to compensate for local magnetic disturbances and ensure accurate bearing calculations.

**⚠️ CRITICAL**: The compass is the only source of absolute bearing for AntennaTracker. Failure to calibrate correctly will result in pointing in the wrong direction or drift over time.

### Procedure

1. **Prepare the System**
   ```
   - Assemble the complete tracker, ready to operate
   - Install all equipment (radios, cameras, etc.) that will be used during operation
   - Power up the tracker and wait for initialization
   - Connect to tracker with Mission Planner
   ```

2. **Access Compass Calibration**
   ```
   - Open Mission Planner
   - Navigate to INITIAL SETUP → Compass
   - Click "Live Calibration"
   - Click "OK" to begin calibration
   ```

3. **Perform Calibration Movements**
   ```
   - You have 60 seconds to complete all movements
   - Rotate the COMPLETE antenna tracker assembly in all three dimensions
   - DO NOT just move the yaw and pitch servos
   - Pick up and rotate the entire tracker if necessary
   - Ensure rotation covers ALL possible orientations:
     * Full 360° rotation about vertical axis
     * Flip upside down and rotate again
     * Tilt to maximum pitch angles while rotating
   ```

4. **Complete Calibration**
   ```
   - Mission Planner will automatically update compass offsets
   - Verify calibration success message
   - Record compass offset values for backup
   ```

### Validation
- **Compass Health**: Check AHRS health status shows "Good"
- **Heading Accuracy**: Compare displayed heading with known magnetic bearing
- **Drift Test**: Observe heading stability over 5-minute period

## Accelerometer Leveling

**Purpose**: Calibrate accelerometers to establish accurate pitch reference for elevation tracking.

**Importance**: Failure to level properly will result in antenna constantly pointing high or low relative to the target.

### Procedure

1. **Connect via MAVProxy**
   ```bash
   # Connect to tracker
   mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600
   # or for network connection
   mavproxy.py --master=tcp:127.0.0.1:5760
   ```

2. **Prepare for Leveling**
   ```
   disarm
   ```
   
3. **Position Antenna**
   ```
   - Manually move antenna to point at horizon (0° elevation)
   - Ensure antenna is level using external reference
   - Verify yaw pointing to true north (magnetic north + declination)
   - Hold position steady for leveling procedure
   ```

4. **Execute Leveling Command**
   ```
   level
   ```
   
5. **Wait for Completion**
   ```
   - Wait 60 seconds without disturbing antenna position
   - Observe "Leveling complete" message
   - Do not move tracker during this period
   ```

6. **Re-arm System**
   ```
   arm throttle
   ```

### Validation
- **Pitch Reading**: Verify pitch shows 0° when antenna points at horizon
- **Stability Test**: Check pitch reading remains stable
- **Movement Test**: Verify pitch changes correctly when antenna moves

## Servo Range Calibration

**Purpose**: Configure servo output limits to match mechanical range of motion and prevent binding.

### Yaw Servo Calibration (RC1)

1. **Determine Mechanical Limits**
   ```
   - Manually rotate antenna to maximum clockwise position
   - Note any mechanical stops or binding
   - Rotate to maximum counter-clockwise position
   - Identify full range of motion in degrees
   ```

2. **Set Initial Values**
   ```
   Parameter: RC1_MIN = 1000 (start conservative)
   Parameter: RC1_MAX = 2000 (start conservative)
   Parameter: RC1_TRIM = 1500
   ```

3. **Test Range of Motion**
   ```
   - Use Mission Planner servo output test
   - Set RC1 output to minimum value
   - Verify servo moves to one extreme without binding
   - Set RC1 output to maximum value
   - Verify servo moves to other extreme without binding
   ```

4. **Fine-tune Limits**
   ```
   - Adjust RC1_MIN lower if more range needed (minimum 800)
   - Adjust RC1_MAX higher if more range needed (maximum 2200)
   - Ensure mechanical stops are not exceeded
   - Verify smooth movement across full range
   ```

5. **Set Reverse if Needed**
   ```
   Parameter: RC1_REV = 1 (if direction needs reversing)
   Parameter: RC1_REV = -1 (normal direction)
   ```

### Pitch Servo Calibration (RC2)

1. **Determine Mechanical Limits**
   ```
   - Manually move antenna to maximum elevation (+90°)
   - Check for mechanical binding or limits
   - Move to maximum depression (-90° or minimum allowed)
   - Note actual mechanical range
   ```

2. **Set Initial Values**
   ```
   Parameter: RC2_MIN = 1000
   Parameter: RC2_MAX = 2000
   Parameter: RC2_TRIM = 1500
   ```

3. **Test and Adjust**
   ```
   - Follow same procedure as yaw servo
   - Verify elevation angles match servo positions
   - Check that 0° elevation corresponds to RC2_TRIM
   ```

### Advanced Servo Parameters

**Slew Rate Configuration** (prevent rapid movements):
```
Parameter: YAW_SLEW_TIME = 2.0    # seconds for full yaw rotation
Parameter: PITCH_SLEW_TIME = 2.0  # seconds for full pitch range
```

**Movement Limits** (set mechanical constraints):
```
Parameter: PITCH_MIN = -10        # minimum pitch angle (degrees)
Parameter: PITCH_MAX = 90         # maximum pitch angle (degrees)
Parameter: YAW_RANGE = 360        # total yaw range (degrees)
```

## PID Controller Tuning

**Purpose**: Configure proportional-integral-derivative controllers for stable and responsive antenna positioning.

**⚠️ WARNING**: Incorrect PID tuning can cause oscillation, overshoot, or damage to mechanical components.

### Pitch Controller Tuning (PITCH2SRV)

1. **Set Conservative Initial Values**
   ```
   Parameter: PITCH2SRV_P = 0.2
   Parameter: PITCH2SRV_I = 0.0
   Parameter: PITCH2SRV_D = 0.0
   Parameter: PITCH2SRV_IMAX = 4000
   ```

2. **Test P-Term Response**
   ```
   - Command tracker to point at different elevations
   - Observe response time and stability
   - If response is too slow: increase PITCH2SRV_P by 0.1
   - If oscillation occurs: decrease PITCH2SRV_P by 0.05
   - Repeat until stable, responsive movement achieved
   ```

3. **Add I-Term (if needed)**
   ```
   - If steady-state error exists: increase PITCH2SRV_I to 0.05
   - Monitor for oscillation or overshoot
   - Adjust PITCH2SRV_IMAX if integral windup occurs
   ```

4. **Add D-Term (if needed)**
   ```
   - For faster response: increase PITCH2SRV_D to 0.02
   - Monitor for high-frequency oscillation
   - Reduce if system becomes unstable
   ```

### Yaw Controller Tuning (YAW2SRV)

1. **Set Conservative Initial Values**
   ```
   Parameter: YAW2SRV_P = 0.2
   Parameter: YAW2SRV_I = 0.0
   Parameter: YAW2SRV_D = 0.0
   Parameter: YAW2SRV_IMAX = 4000
   ```

2. **Follow Same Tuning Process**
   ```
   - Test P-term response across yaw range
   - Check for oscillation near mechanical limits
   - Add I-term for steady-state accuracy
   - Add D-term if faster response needed
   ```

### Typical Tuned Values

**For Standard Position Servos**:
```
PITCH2SRV_P: 0.8 - 1.5
PITCH2SRV_I: 0.0 - 0.1
PITCH2SRV_D: 0.0 - 0.05

YAW2SRV_P: 0.8 - 1.5
YAW2SRV_I: 0.0 - 0.1
YAW2SRV_D: 0.0 - 0.05
```

**For High-Torque Digital Servos**:
```
PITCH2SRV_P: 1.2 - 2.0
PITCH2SRV_I: 0.05 - 0.15
PITCH2SRV_D: 0.02 - 0.08

YAW2SRV_P: 1.2 - 2.0
YAW2SRV_I: 0.05 - 0.15
YAW2SRV_D: 0.02 - 0.08
```

## System Validation

### Complete System Test

1. **Static Accuracy Test**
   ```
   - Place target at known bearing and elevation
   - Command tracker to point at target
   - Measure actual vs. commanded pointing accuracy
   - Accuracy should be within ±2° for both axes
   ```

2. **Dynamic Tracking Test**
   ```
   - Connect to actual target vehicle
   - Verify smooth tracking during vehicle movement
   - Check for lag or overshoot in tracking response
   - Monitor for loss of lock or erratic behavior
   ```

3. **Range of Motion Test**
   ```
   - Command tracker to all corners of operational envelope
   - Verify no mechanical binding or servo saturation
   - Check tracking across full pitch and yaw ranges
   - Test wraparound behavior at yaw limits
   ```

4. **Failsafe Test**
   ```
   - Simulate loss of target signal
   - Verify tracker moves to safe position
   - Test recovery behavior when signal restored
   - Check emergency stop functionality
   ```

### Performance Criteria

**Accuracy Requirements**:
- Static pointing accuracy: ±2°
- Dynamic tracking lag: <2 seconds
- Steady-state error: <1°

**Stability Requirements**:
- No oscillation during tracking
- Smooth movement without jerking
- Consistent behavior across temperature range

## Troubleshooting

### Common Issues and Solutions

**Compass Issues**:
```
Problem: Tracker points in wrong direction
Solution: 
- Recalibrate compass outdoors
- Check for magnetic interference
- Verify AHRS_ORIENTATION parameter
```

**Servo Issues**:
```
Problem: Servo binding or limited range
Solution:
- Check mechanical assembly
- Adjust RC1_MIN/MAX, RC2_MIN/MAX
- Verify adequate power supply
```

**Oscillation Problems**:
```
Problem: Antenna oscillates or shakes
Solution:
- Reduce P-term values by 20%
- Check for mechanical play
- Verify rigid mounting of flight controller
```

**Tracking Lag**:
```
Problem: Slow response to target movement
Solution:
- Increase P-term values gradually
- Check YAW_SLEW_TIME, PITCH_SLEW_TIME
- Verify adequate servo speed
```

**Elevation Errors**:
```
Problem: Antenna points too high or low
Solution:
- Repeat accelerometer leveling procedure
- Adjust PITCH_TRIM parameter
- Check barometer calibration if using ALT_SOURCE = 0
```

### Diagnostic Tools

**Real-time Monitoring**:
- Mission Planner HUD display
- MAVLink message inspection
- Parameter monitoring during operation

**Log Analysis**:
- Post-flight log review for tracking accuracy
- Servo output analysis for proper range
- Error code review for system faults

## Maintenance Schedule

### Regular Calibration Schedule

**Monthly** (or after 50 hours operation):
- Visual inspection of mechanical components
- Verification of compass heading accuracy
- Check servo center positions

**Quarterly** (or after 200 hours operation):
- Complete compass recalibration
- PID parameter verification
- Servo range validation

**Annually** (or after major mechanical changes):
- Complete system recalibration
- All procedures in this document
- Performance validation testing

---

**Document Version**: 1.0  
**Last Updated**: January 2024  
**Applicable Firmware**: ArduPilot AntennaTracker 4.5+

For additional support, consult the ArduPilot documentation at https://ardupilot.org/antennatracker/ or visit the community forum at https://discuss.ardupilot.org/