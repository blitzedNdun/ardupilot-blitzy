# AntennaTracker Troubleshooting Guide

## Overview

This comprehensive troubleshooting guide addresses common operational issues with the ArduPilot AntennaTracker system. The AntennaTracker provides high-gain antenna tracking for mavlink-equipped vehicles, improving radio link quality over longer distances.

**⚠️ SAFETY WARNING**: Always follow proper safety procedures when troubleshooting. Incorrect configuration can cause servo oscillation, equipment damage, or erratic antenna movement. Always test in a controlled environment away from people and property.

## Quick Diagnostics Checklist

Before diving into specific troubleshooting procedures, run through this basic checklist:

1. **Power and Connections**
   - [ ] Adequate power supply (5V regulated for servos recommended)
   - [ ] Secure connections to servos, radio, and processor
   - [ ] LED indicators showing normal operation

2. **Basic Configuration**
   - [ ] Compass calibrated outdoors with all equipment installed
   - [ ] System leveled properly (antenna pointing at horizon = 0° elevation)
   - [ ] Correct AHRS_ORIENTATION set for mounting arrangement
   - [ ] Servo min/max/reverse parameters configured

3. **Communication**
   - [ ] MAVLink connection established with target vehicle
   - [ ] SYSID_TARGET parameter set correctly (0 for auto-detect or vehicle's MAV_SYSID)
   - [ ] Position data being received from tracked vehicle

## Common Issues and Solutions

### 1. Pointing Accuracy Problems

#### Symptom: Antenna Not Pointing at Target Vehicle

**Most Common Causes:**
- Uncalibrated or poorly calibrated compass
- Incorrect AHRS_ORIENTATION setting
- System not properly leveled
- Incorrect home position

**Diagnostic Steps:**

1. **Verify Compass Calibration**
   ```
   Connect with Mission Planner → Initial Setup → Compass
   Check compass offsets are non-zero and reasonable
   Declination should match your geographic location
   ```

2. **Check AHRS Orientation**
   - Verify processor mounting orientation matches AHRS_ORIENTATION parameter
   - Common values: 0 (default), 1 (Yaw45), 2 (Yaw90), etc.
   - Antenna should point in processor's "forward" direction

3. **Verify System Leveling**
   ```
   Connect with MAVProxy:
   disarm
   Manually position antenna level, pointing at horizon
   level
   Wait 1 minute without disturbing
   arm throttle
   ```

**Solutions:**

**Compass Recalibration (Critical)**
```
Using Mission Planner:
1. Assemble complete tracker with all equipment installed
2. Power up outdoors away from metal objects
3. Connect with Mission Planner
4. Initial Setup → Compass → Live Calibration
5. Rotate entire tracker assembly in all 3 dimensions for 1 minute
6. Don't just move servos - physically rotate the whole unit
7. Save calibration when complete
```

**AHRS Orientation Correction**
| Mounting Arrangement | AHRS_ORIENTATION Value |
|---------------------|------------------------|
| Default forward direction | 0 |
| 45° clockwise from forward | 1 |
| 90° clockwise from forward | 2 |
| 135° clockwise from forward | 3 |
| 180° from forward | 4 |

**Home Position Setup (No GPS)**
```
Using MAVProxy:
module load map
[Zoom and drag map to tracker location]
[Click on tracker position on map]
wp sethome
```

#### Symptom: Antenna Points in Wrong Direction Consistently

**Cause:** Usually compass declination or magnetic interference

**Solutions:**

1. **Check Magnetic Declination**
   - Verify COMPASS_DEC parameter matches local magnetic declination
   - Find correct value at: https://www.magnetic-declination.com/

2. **Reduce Magnetic Interference**
   - Move compass away from servos, power wires, metal objects
   - Use external compass if possible
   - Recalibrate compass after any hardware changes

3. **Apply Trim Corrections**
   ```
   Parameters to adjust:
   YAW_TRIM: ±10° correction for compass errors
   PITCH_TRIM: ±10° correction for barometer/leveling errors
   ```

### 2. Servo Control Issues

#### Symptom: Servo Oscillation or "Flapping"

**⚠️ DANGER**: Stop operation immediately to prevent equipment damage!

**Common Causes:**
- PID gains too high
- Mechanical backlash or binding
- Inadequate power supply
- Servo response too slow for update rate

**Immediate Actions:**
```
1. Disarm tracker: disarm
2. Set conservative PID values:
   PITCH2SRV_P = 0.1
   PITCH2SRV_I = 0.0
   PITCH2SRV_D = 0.0
   YAW2SRV_P = 0.1
   YAW2SRV_I = 0.0
   YAW2SRV_D = 0.0
3. Test with low gains before increasing
```

**PID Tuning Procedure:**

1. **Start with P-only Control**
   ```
   Set I and D gains to 0
   Start with P = 0.1
   Gradually increase P until smooth tracking without oscillation
   Typical range: 0.2 - 2.0
   ```

2. **Add Integral Control**
   ```
   Add small I gain to eliminate steady-state error
   Start with I = 0.01
   Increase slowly until tracking error eliminated
   Set IMAX to prevent windup (typically 1000-4000)
   ```

3. **Add Derivative Control (Optional)**
   ```
   Add small D gain to improve response
   Start with D = 0.001
   Increase carefully - too much causes oscillation
   ```

**Servo-Specific Parameters:**

| Parameter | Purpose | Typical Range | Notes |
|-----------|---------|---------------|-------|
| RC1_MIN/RC2_MIN | Servo minimum PWM | 1000-1100 | Match servo specifications |
| RC1_MAX/RC2_MAX | Servo maximum PWM | 1900-2000 | Match servo specifications |
| RC1_REV/RC2_REV | Servo direction | 0 or 1 | Reverse if movement wrong direction |
| YAW_SLEW_TIME | Yaw movement rate limit | 0-20 seconds | Slow down fast movements |
| PITCH_SLEW_TIME | Pitch movement rate limit | 0-20 seconds | Prevent rapid elevation changes |

#### Symptom: Servo Movement Too Slow or Erratic

**Causes:**
- Insufficient power supply
- Servo overload or binding
- Electrical noise
- Incorrect servo parameters

**Power Supply Checks:**
```
1. Measure servo supply voltage under load
2. Should maintain 4.8-6.0V during movement
3. If voltage drops >0.5V, upgrade power supply
4. Use separate 5V regulator for servos if needed
```

**Servo Parameter Optimization:**
```
For faster response:
- Reduce YAW_SLEW_TIME and PITCH_SLEW_TIME
- Increase PID filter frequencies (FLTT, FLTE, FLTD)
- Set SERVO_PITCH_TYPE and SERVO_YAW_TYPE correctly

For on/off servos (SERVO_TYPE = 1):
- ONOFF_YAW_RATE: degrees/second rate
- ONOFF_PITCH_RATE: degrees/second rate  
- ONOFF_YAW_MINT: minimum movement time
- ONOFF_PITCH_MINT: minimum movement time
```

### 3. Communication and Connectivity Issues

#### Symptom: No Position Data from Target Vehicle

**Diagnostic Steps:**

1. **Check MAVLink Connection**
   ```
   Using MAVProxy:
   list
   [Should show GLOBAL_POSITION_INT messages]
   
   Check parameters:
   SYSID_TARGET (0 for auto-detect or vehicle's system ID)
   MAV_UPDATE_RATE (1-10 Hz)
   ```

2. **Verify Target Vehicle Configuration**
   - Vehicle must be sending GLOBAL_POSITION_INT messages
   - Check vehicle's GPS status and fix type
   - Verify vehicle's MAV_SYSID parameter if using specific targeting

3. **Test Communication Link**
   ```
   Using MAVProxy with target vehicle:
   module load tracker
   tracker set port /dev/ttyUSB0  (or appropriate port)
   tracker set baudrate 57600
   tracker start
   ```

**Common Solutions:**

**Radio Link Issues:**
- Check antenna connections on both ends
- Verify matching radio frequencies and settings
- Test with shorter distance first
- Check for interference from other devices

**Serial Connection Problems:**
- Verify correct port selection (/dev/ttyUSB0, COM1, etc.)
- Match baud rates (57600 common, also try 115200)
- Check hardware flow control settings
- Test with direct USB connection first

#### Symptom: Intermittent Tracking or Position Loss

**Causes:**
- Poor GPS signal on target vehicle
- Radio link quality issues  
- Incorrect distance filtering

**Solutions:**

1. **Distance Filtering**
   ```
   DISTANCE_MIN: Minimum tracking distance (meters)
   Set to 5-10m to avoid tracking when too close
   ```

2. **GPS Signal Quality**
   - Monitor target vehicle's GPS status
   - Ensure target has 3D fix with adequate satellites
   - Check GPS dilution of precision (DOP) values

3. **Radio Link Optimization**
   - Use error correction if available
   - Reduce update rate if bandwidth limited
   - Consider higher gain antennas

### 4. System Setup and Configuration Issues

#### Symptom: System Won't Arm or Initialize

**Pre-arm Check Failures:**

1. **Compass Issues**
   ```
   Error: "Compass not calibrated"
   Solution: Perform outdoor compass calibration
   
   Error: "Compass inconsistent"  
   Solution: Check for magnetic interference, recalibrate
   ```

2. **GPS Issues**
   ```
   Error: "GPS not detected" or "No GPS position"
   Solution: 
   - Check GPS wiring and power
   - Set START_LATITUDE/START_LONGITUDE if no GPS
   ```

3. **Accelerometer Issues**
   ```
   Error: "Accelerometer not calibrated"
   Solution: Perform leveling procedure with antenna horizontal
   ```

**Manual Override for Testing:**
```
# Emergency manual operation
INITIAL_MODE = 0  (Manual mode)
# Or use MAVProxy: mode MANUAL
```

#### Symptom: Poor Tracking Performance

**Performance Optimization Parameters:**

| Parameter | Optimization | Effect |
|-----------|-------------|---------|
| MAV_UPDATE_RATE | 5-10 Hz | Higher rate = smoother tracking |
| YAW_SLEW_TIME | 0.5-2.0 sec | Lower = faster response |
| PITCH_SLEW_TIME | 0.5-2.0 sec | Lower = faster elevation tracking |
| YAW_RANGE | 360° typical | Match mechanical range |
| PITCH_MIN/PITCH_MAX | ±90° typical | Match mechanical limits |

**Advanced Tuning:**
```
Filter Settings (Hz):
PITCH2SRV_FLTT = 20  (Target filter)
PITCH2SRV_FLTE = 20  (Error filter)  
PITCH2SRV_FLTD = 10  (Derivative filter)

YAW2SRV_FLTT = 20
YAW2SRV_FLTE = 20
YAW2SRV_FLTD = 10

Slew Rate Limiting:
PITCH2SRV_SMAX = 50  (deg/sec limit)
YAW2SRV_SMAX = 100   (deg/sec limit)
```

### 5. Environmental and Operational Issues

#### Symptom: Tracking Accuracy Varies with Weather

**Wind Effects:**
- Mechanical stability critical in high winds
- Consider vibration dampening
- Check servo holding torque adequate

**Temperature Effects:**
- Electronics may drift with temperature
- Recalibrate compass if moving between climates
- Check battery capacity in cold weather

**Electromagnetic Interference:**
- Move away from power lines, radio transmitters
- Use shielded cables where possible
- Ground antenna structure properly

## Maintenance and Prevention

### Regular Maintenance Schedule

**Weekly (Heavy Use):**
- [ ] Check all mechanical connections
- [ ] Verify servo center positions
- [ ] Test emergency stop procedures

**Monthly:**
- [ ] Download and review tracking logs
- [ ] Check battery/power supply condition
- [ ] Verify compass calibration accuracy

**Seasonally:**
- [ ] Full system calibration (compass, level)
- [ ] Clean and lubricate mechanical parts
- [ ] Update firmware if available

### Performance Monitoring

**Key Parameters to Monitor:**
```
Mission Planner → Flight Data:
- Compass heading vs target bearing
- Servo positions and commands
- System current draw
- GPS status and position accuracy
- Radio signal strength (RSSI)
```

**Data Logging:**
```
LOG_BITMASK parameter controls logging:
Bit 0: ATTITUDE (recommended)
Bit 1: GPS (recommended)  
Bit 2: RCIN (servo inputs)
Bit 3: IMU (sensors)
Bit 4: RCOUT (servo outputs)
Bit 5: COMPASS (recommended)
```

## Advanced Troubleshooting

### Using SITL for Testing

Test configurations safely using Software In The Loop simulation:

```bash
cd ArduPlane
../Tools/autotest/sim_arduplane.sh -T --aircraft test

# In MAVProxy window:
tracker start

# Connect to tracker:
mavproxy.py --master tcp:127.0.0.1:5770
```

### Custom Parameter Sets

**Conservative Setup (Large/Slow Servos):**
```
YAW_SLEW_TIME = 4.0
PITCH_SLEW_TIME = 4.0
PITCH2SRV_P = 0.5
YAW2SRV_P = 0.5
STARTUP_DELAY = 2.0
```

**High-Performance Setup (Fast Servos):**
```
YAW_SLEW_TIME = 0.5
PITCH_SLEW_TIME = 0.5  
PITCH2SRV_P = 1.5
YAW2SRV_P = 1.5
MAV_UPDATE_RATE = 10
```

### Emergency Procedures

**If Tracker Oscillates or Moves Erratically:**
1. Immediately disconnect power or execute emergency stop
2. Check all connections for looseness
3. Reset PID gains to conservative values
4. Test manually before re-enabling automatic mode

**Communication Loss Recovery:**
1. Tracker will maintain last known position
2. Use scan mode to search for target: `mode SCAN`
3. Manual override always available: `mode MANUAL`

## Getting Help

**Documentation Sources:**
- AntennaTracker parameter reference
- ArduPilot community forums
- Mission Planner/MAVProxy documentation

**Log Analysis:**
- Use Mission Planner log review
- Share logs when requesting help
- Include parameter file with problem reports

**Common Support Information Needed:**
- Hardware configuration (flight controller, servos, radio)
- Parameter file (.param)
- Flight logs (.bin or .log files)
- Description of specific symptoms
- Steps already attempted

---

**Document Version:** 1.0  
**Last Updated:** 2024  
**Compatibility:** ArduPilot AntennaTracker 4.0+

This troubleshooting guide covers the most common operational issues. For hardware-specific problems or advanced configurations, consult the ArduPilot community forums and documentation.