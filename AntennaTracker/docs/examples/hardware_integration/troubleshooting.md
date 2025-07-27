# AntennaTracker Hardware Troubleshooting Guide

## Overview

This comprehensive troubleshooting guide provides systematic diagnostic procedures for resolving common hardware issues with ArduPilot AntennaTracker systems. The AntennaTracker is a ground-based autonomous tracking system that uses servo-controlled antenna gimbals to maintain pointing accuracy toward moving targets.

**Critical Safety Notice**: Before performing any troubleshooting procedures, ensure the antenna tracking area is clear of personnel and obstacles. Some diagnostic procedures may cause rapid servo movements that could result in injury or equipment damage.

## Table of Contents

1. [Quick Diagnostic Checklist](#quick-diagnostic-checklist)
2. [Servo Control Issues](#servo-control-issues)
3. [Sensor System Problems](#sensor-system-problems)
4. [Communication Failures](#communication-failures)
5. [Power System Issues](#power-system-issues)
6. [Mechanical Problems](#mechanical-problems)
7. [Log Analysis Procedures](#log-analysis-procedures)
8. [Repair and Replacement Procedures](#repair-and-replacement-procedures)
9. [Preventive Maintenance](#preventive-maintenance)

---

## Quick Diagnostic Checklist

### Immediate Status Verification

Before detailed troubleshooting, perform these quick status checks:

**Power and Basic Systems:**
- [ ] **Power Supply**: Verify proper voltage (5V ±0.25V for servos, board-specific for flight controller)
- [ ] **LED Status**: Check autopilot status LEDs for normal boot sequence
- [ ] **USB Connection**: Verify computer can connect via USB for parameter access
- [ ] **GCS Connection**: Confirm ground control station can establish communication

**Servo System Quick Check:**
- [ ] **Servo Power**: Verify servo power LED indicators (if equipped)
- [ ] **Movement Range**: Check both yaw and pitch servos move through full range
- [ ] **Control Response**: Verify servos respond to manual RC input (if configured)
- [ ] **Oscillation**: Observe for rapid oscillation or hunting behavior

**Sensor Systems:**
- [ ] **GPS Status**: Check GPS lock status (minimum 6 satellites, HDOP < 2.0)
- [ ] **Compass Health**: Verify compass is calibrated and providing stable readings
- [ ] **IMU Status**: Check accelerometer and gyroscope initialization
- [ ] **Barometer**: Verify barometric pressure sensor is functional

**Navigation Status:**
- [ ] **Home Location**: Confirm valid home position is set
- [ ] **Target Data**: Verify antenna is receiving target position updates
- [ ] **Tracking Mode**: Check system is in appropriate tracking mode (AUTO/MANUAL)
- [ ] **Error Indicators**: Look for any system error messages or alarms

---

## Servo Control Issues

### Servo Oscillation Problems

**Symptoms**: Rapid back-and-forth servo movement, audible buzzing, erratic pointing

**Systematic Diagnosis:**

#### Step 1: PID Parameter Analysis
```bash
# Connect via MAVProxy or Mission Planner and check PID values
param show YAW2SRV_P    # Should be 0.1-2.0 for most systems
param show YAW2SRV_I    # Should be 0.01-0.2
param show YAW2SRV_D    # Usually 0.0, max 0.05
param show PITCH2SRV_P  # Should be 0.1-2.0 for most systems
param show PITCH2SRV_I  # Should be 0.01-0.2
param show PITCH2SRV_D  # Usually 0.0, max 0.05
```

**Common PID Issues:**
- **Excessive P gain**: Reduces responsiveness but eliminates oscillation
  ```bash
  param set YAW2SRV_P 0.1    # Start conservative
  param set PITCH2SRV_P 0.1  # Increase gradually if needed
  ```
- **High I gain**: Can cause sustained oscillation
  ```bash
  param set YAW2SRV_I 0.02   # Reduce if oscillating
  param set PITCH2SRV_I 0.02
  ```
- **Excessive D gain**: Amplifies sensor noise, causes high-frequency oscillation
  ```bash
  param set YAW2SRV_D 0.0    # Usually best to leave at zero
  param set PITCH2SRV_D 0.0
  ```

#### Step 2: Servo Configuration Validation
```bash
# Check servo direction configuration
param show RC1_REV    # Yaw servo direction (-1 or 1)
param show RC2_REV    # Pitch servo direction (-1 or 1)

# Verify PWM limits are appropriate
param show RC1_MIN    # Should allow full mechanical range
param show RC1_MAX    # Typically 600-2400 microseconds  
param show RC2_MIN    # Must not exceed physical limits
param show RC2_MAX    # Check against servo specifications
```

**Servo Direction Test Procedure:**
1. Set system to MANUAL mode
2. Apply RC input in yaw direction
3. Verify antenna moves in correct direction
4. If wrong direction: `param set RC1_REV -1` (toggle sign)
5. Repeat for pitch axis with RC2_REV

#### Step 3: Mechanical Inspection
**Physical System Checks:**
- **Backlash**: Check gear train for excessive play (>2° unacceptable)
- **Binding**: Verify smooth movement through full range
- **Linkage**: Inspect servo linkages for looseness or damage
- **Mounting**: Ensure servos are securely mounted without flex
- **Lubrication**: Check gear mechanisms are properly lubricated

**Resolution Actions:**
- Replace worn gears or bushings
- Tighten loose mechanical connections
- Adjust servo linkages to eliminate binding
- Add mechanical damping if flutter occurs

### Servo Pointing Errors

**Symptoms**: Antenna points in wrong direction, constant offset from target, poor tracking accuracy

#### Step 1: Compass System Validation

**Compass Calibration Verification:**
```bash
# Check compass calibration status
param show COMPASS_CAL_FIT  # Should be < 4.0 for good calibration
param show COMPASS_OFS_X    # Offset values indicate calibration quality
param show COMPASS_OFS_Y    # Large values (>1000) suggest poor calibration
param show COMPASS_OFS_Z
```

**Field Compass Calibration Procedure:**
1. Connect to antenna tracker via ground control station
2. Navigate to: Initial Setup → Compass Calibration
3. Click "Live Calibration" → OK
4. **Critical**: Physically lift and rotate entire antenna assembly
5. Rotate through all possible orientations for 60 seconds
6. **Do not** just move servos - the whole assembly must rotate
7. Verify calibration completion and offset values

**Compass Health Monitoring:**
```bash
# Real-time compass monitoring
param show COMPASS_PRIMARY  # Should be 0 for internal compass
# Monitor compass heading while rotating antenna manually
# Heading should change smoothly without jumps or reversals
```

#### Step 2: IMU and AHRS Validation

**IMU Calibration Check:**
1. Power system and allow 2-minute warm-up
2. Place antenna on level surface
3. Connect via MAVProxy: `accelcal`
4. Follow calibration prompts for all six orientations
5. Verify successful completion

**AHRS Orientation Check:**
```bash
# Verify processor orientation matches antenna mounting
param show AHRS_ORIENTATION  # Must match physical installation
# Common values:
# 0 = Default (forward direction aligns with antenna)
# 1 = Yaw45 (45-degree rotation)
# 2 = Yaw90 (90-degree rotation)
```

#### Step 3: Servo Range and Limits

**Range Configuration Validation:**
```bash
# Check servo angle limits
param show YAW_RANGE     # Total yaw travel (typically 180-360°)
param show PITCH_MIN     # Minimum pitch angle (typically -90 to 0°)
param show PITCH_MAX     # Maximum pitch angle (typically 0 to +90°)

# Verify limits don't exceed mechanical range
# Test by manually commanding servos to limits
```

**Manual Servo Range Test:**
1. Set mode to SERVOTEST
2. Use RC transmitter or GCS to command full servo travel
3. Verify servos stop at configured limits
4. Check for mechanical binding or over-travel
5. Adjust RC_MIN/MAX parameters if needed

### Servo Power and Control Issues

**Symptoms**: Servos don't move, intermittent operation, insufficient torque

#### Power System Diagnosis

**Voltage Monitoring:**
```bash
# Check servo power supply voltage under load
# Use multimeter across servo power connections
# Should maintain 4.8-6.0V under maximum load
# Voltage drops >0.5V indicate power supply issues
```

**Current Draw Analysis:**
- **Normal operation**: 200-500mA per servo
- **Stall current**: 1-3A per servo (indicates mechanical binding)
- **Total system**: Should not exceed power supply capacity

**Power Supply Troubleshooting:**
1. **External 5V Supply**: Required for high-torque servos
2. **Linear Regulators**: May overheat under high current loads
3. **Switching Supplies**: Check for adequate current rating
4. **Wiring**: Verify adequate wire gauge (18 AWG minimum for high-current)

#### Control Signal Issues

**PWM Signal Validation:**
- Use oscilloscope to verify PWM signals at servo connectors
- **Frequency**: Should be 50Hz (20ms period)
- **Pulse Width**: 1000-2000μs range with 1500μs neutral
- **Signal Quality**: Clean square wave without noise or distortion

**Common Signal Problems:**
- **Noise**: Add ferrite cores to servo leads
- **Voltage Levels**: Ensure 3.3V/5V compatibility
- **Grounding**: Verify common ground between autopilot and servos
- **Cable Length**: Limit servo cables to <2 meters to prevent signal degradation

---

## Sensor System Problems

### GPS Issues

**Symptoms**: No GPS lock, poor position accuracy, intermittent signal loss

#### GPS Hardware Validation

**Signal Quality Assessment:**
```bash
# Monitor GPS status in real-time
# Connect via MAVProxy or Mission Planner
# Check GPS tab for:
param show GPS_TYPE      # Should be configured for your GPS model
# Monitor satellite count (minimum 6 required)
# Monitor HDOP (should be < 2.0 for good accuracy)
# Check fix type (3D fix required for operation)
```

**Physical Installation Check:**
- **Antenna Placement**: Clear sky view, >6 inches from metal objects
- **Cable Length**: <5 meters for active antennas, check specifications
- **Interference**: Distance from switching power supplies, transmitters
- **Connectors**: Inspect for corrosion, proper seating, weather sealing

**GPS Performance Testing:**
1. **Static Test**: Monitor position accuracy for 10 minutes
2. **Constellation Test**: Check reception of multiple satellite systems (GPS, GLONASS, Galileo)
3. **Dynamic Test**: Verify position updates at expected rate (typically 5-10Hz)

#### RTK GPS Troubleshooting

**For High-Precision Applications:**
```bash
# RTK GPS Configuration Check
param show GPS_TYPE      # Should be 25 for RTK GPS
param show GPS_TYPE2     # Check secondary GPS if configured
# Monitor RTK status: FLOAT/FIXED solution types
# FIXED provides centimeter accuracy, FLOAT provides sub-meter
```

**RTK Base Station Issues:**
- **Communication Link**: Verify radio or network connection to base station
- **Base Position**: Ensure base station has accurate surveyed position
- **Correction Age**: RTK corrections should be <30 seconds old
- **Baseline Distance**: Keep rover <10km from base for optimal performance

### Compass and Magnetometer Issues

**Symptoms**: Heading errors, compass calibration failures, heading drift

#### Magnetic Interference Assessment

**Field Strength Analysis:**
```bash
# Monitor raw magnetometer values
# Connect via MAVProxy: mag
# Values should be stable within ±50 units during static operation
# Large variations indicate magnetic interference
```

**Interference Source Identification:**
- **Power Wiring**: Keep DC power cables >10cm from compass
- **Metal Structures**: Steel reinforcement, metal panels affect readings
- **Electrical Devices**: Motors, solenoids, switching power supplies
- **Environmental**: Power lines, metal buildings, vehicles

**Mitigation Strategies:**
1. **Physical Separation**: Mount compass away from interference sources
2. **Compass Relocation**: Use external compass on extension cable
3. **Multiple Compass**: Enable compass redundancy with priority selection
4. **Calibration Optimization**: Perform calibration in operational environment

#### Compass Calibration Validation

**Calibration Quality Metrics:**
```bash
# Check calibration fitness parameters
param show COMPASS_CAL_FIT   # <4.0 excellent, <8.0 acceptable, >8.0 poor
param show COMPASS_MOTOT     # Motor compensation factors
param show COMPASS_MOTOT_X   # Should be near zero if no motor interference
param show COMPASS_MOTOT_Y
param show COMPASS_MOTOT_Z
```

**Re-calibration Procedure:**
1. **Site Selection**: Open area away from metal objects and power lines
2. **Full Assembly**: Calibrate with complete antenna system assembled
3. **Complete Rotation**: Rotate through all possible orientations
4. **Verification**: Check heading accuracy against known references

### IMU and Accelerometer Issues

**Symptoms**: Attitude errors, vibration alarms, orientation problems

#### Vibration Analysis

**Accelerometer Noise Assessment:**
```bash
# Monitor IMU performance
# Check vibration levels in flight logs
# Look for VIBE messages showing:
# - Clip counts (should be <1% of samples)
# - Vibration levels (should be <30 m/s²)
```

**Vibration Sources:**
- **Mechanical**: Loose mountings, worn bearings, unbalanced rotating parts
- **Electrical**: Switching power supplies, PWM noise
- **Environmental**: Wind-induced structural vibration

**Vibration Mitigation:**
1. **Isolation Mounting**: Use vibration-damping materials
2. **Structural Reinforcement**: Eliminate mechanical flex
3. **Balancing**: Ensure rotating components are balanced
4. **Filtering**: Adjust IMU filter parameters if needed

#### Temperature Compensation

**Thermal Stability Issues:**
- **IMU Bias Drift**: Monitor bias changes with temperature
- **Calibration Validity**: Perform calibration at operational temperature
- **Thermal Protection**: Shield IMU from direct sunlight and heat sources

**Temperature Monitoring:**
```bash
# Monitor IMU temperature in logs
# Look for correlation between temperature and bias drift
# Normal operating range: -20°C to +85°C for most IMUs
```

---

## Communication Failures

### Ground Control Station Connection Issues

**Symptoms**: Cannot connect to tracker, intermittent communication, parameter access failures

#### Serial Communication Diagnosis

**Physical Connection Verification:**
1. **Cable Testing**: Verify USB cable with known-good device
2. **Port Recognition**: Check device manager for COM port assignment
3. **Driver Installation**: Ensure proper USB-to-serial drivers installed
4. **Baud Rate**: Verify matching baud rates (typically 57600 or 115200)

**Communication Protocol Testing:**
```bash
# Test basic MAVLink communication
# Use MAVProxy for low-level diagnostics:
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600
# Should show heartbeat messages and system status
```

**Advanced Diagnostics:**
```bash
# Monitor message flow and errors
# In MAVProxy console:
module load messagereceiver  # Monitor all received messages
set heartbeat 1             # Enable heartbeat monitoring
status                      # Show connection status and packet counts
```

#### Radio Telemetry Issues

**For Wireless Communication Systems:**

**Radio Link Quality Assessment:**
- **Signal Strength**: Monitor RSSI values (should be >-90dBm)
- **Packet Loss**: Check for missing telemetry messages
- **Range Testing**: Verify performance at operational distances
- **Interference**: Check for other radio systems on same frequency

**Radio Configuration Validation:**
```bash
# Check radio parameters match on both ends
param show SR0_*    # Serial port 0 stream rates
param show SR1_*    # Serial port 1 stream rates (if used)
# Verify baud rates match radio capabilities
# Check radio-specific parameters (varies by radio type)
```

### Target Data Reception Issues

**Symptoms**: No target updates, stale position data, tracking errors

#### MAVLink Target Message Analysis

**Target Message Monitoring:**
```bash
# Monitor GLOBAL_POSITION_INT messages from target vehicle
# In MAVProxy:
set shownoise 0
set streamrate 1
# Look for regular position updates (typically 1-10Hz)
# Check message age - should be <1 second for good tracking
```

**Message Source Validation:**
- **System ID**: Verify target vehicle has unique system ID
- **Component ID**: Check component ID matches expected values
- **Message Rate**: Confirm adequate update rate for tracking needs
- **Data Quality**: Validate GPS accuracy of target vehicle

#### Communication Path Troubleshooting

**Multi-Link Communication:**
1. **Primary Link**: Verify direct connection to target vehicle
2. **Relay Systems**: Check MAVLink routers and proxy systems
3. **Network Links**: Validate TCP/UDP connections for network-based links
4. **Bandwidth**: Ensure adequate bandwidth for position updates

**Latency Analysis:**
```bash
# Measure communication latency
# Use timestamp analysis in logs
# Target position age should be <500ms for good tracking
# Total system latency should be <1 second
```

---

## Power System Issues

### Power Supply Problems

**Symptoms**: System resets, servo glitches, undervoltage alarms

#### Voltage Monitoring and Analysis

**System-Wide Voltage Check:**
```bash
# Monitor battery/power supply voltage
param show BATT_MONITOR    # Should be configured for your setup
# Check voltage readings in telemetry
# Normal ranges:
# - 12V systems: 11.5-13.8V
# - 5V servo supplies: 4.8-5.2V
# - 3.3V logic: 3.2-3.4V
```

**Load Testing Procedure:**
1. **Static Load**: Measure voltage with system idle
2. **Dynamic Load**: Monitor voltage during servo movement
3. **Peak Load**: Check voltage during maximum servo activity
4. **Recovery**: Verify voltage recovers quickly after load removal

**Power Supply Capacity Assessment:**
- **Current Monitoring**: Measure actual current draw vs. supply rating
- **Efficiency**: Account for regulator losses (linear: 30-50%, switching: 10-20%)
- **Margin**: Maintain 20% power capacity margin for reliability

#### Power Distribution Issues

**Wiring and Connection Inspection:**
- **Wire Gauge**: Verify adequate wire size for current levels
  - 12V main power: 14 AWG minimum for <3A, 12 AWG for 3-8A
  - 5V servo power: 16 AWG minimum for <2A per wire
- **Connection Quality**: Check for corrosion, loose connections, oxidation
- **Voltage Drops**: Measure voltage at consumption points vs. source

**Ground System Validation:**
- **Ground Loops**: Verify single-point grounding architecture
- **Ground Resistance**: Check for low-resistance ground paths
- **Isolation**: Ensure proper isolation between different voltage domains

### Battery System Troubleshooting

**For Battery-Powered Systems:**

#### Battery Health Assessment

**Capacity Testing:**
1. **Full Charge**: Charge battery to manufacturer specifications
2. **Load Test**: Apply normal operating load and monitor voltage
3. **Discharge Curve**: Record voltage vs. time during operation
4. **Cutoff Voltage**: Verify low-voltage protection operates correctly

**Battery Chemistry Considerations:**
- **Lead Acid**: 12.6V full charge, 10.5V minimum safe discharge
- **LiPo**: 4.2V/cell full charge, 3.0V/cell minimum safe discharge
- **NiMH**: 1.4V/cell full charge, 1.0V/cell minimum safe discharge

**Environmental Effects:**
- **Temperature**: Monitor performance at operational temperatures
- **Age**: Track capacity degradation over time
- **Cycling**: Consider cycle count and depth of discharge effects

### Power Management Configuration

#### Battery Monitoring Setup

```bash
# Configure battery monitoring
param set BATT_MONITOR 4        # Voltage and current monitoring
param set BATT_VOLT_PIN 2       # Analog input pin for voltage
param set BATT_CURR_PIN 3       # Analog input pin for current
param set BATT_VOLT_MULT 11.0   # Voltage multiplier (depends on resistor divider)
param set BATT_AMP_PERVOT 17.0  # Current sensor calibration
```

**Failsafe Configuration:**
```bash
# Set battery failsafe thresholds
param set BATT_LOW_VOLT 11.0    # Low battery warning (adjust for chemistry)
param set BATT_CRT_VOLT 10.5    # Critical battery voltage
param set BATT_LOW_MAH 1000     # Low capacity warning (mAh)
param set BATT_CRT_MAH 500      # Critical capacity threshold
```

---

## Mechanical Problems

### Servo and Actuator Issues

**Symptoms**: Binding, excessive play, mechanical damage, insufficient torque

#### Servo Performance Assessment

**Torque and Speed Testing:**
1. **No-Load Speed**: Measure servo transit time across full range
2. **Loaded Speed**: Test with antenna attached under normal wind conditions
3. **Stall Torque**: Determine maximum load servo can overcome
4. **Torque Curve**: Characterize torque vs. position (some servos vary)

**Servo Selection Validation:**
- **Torque Requirements**: Calculate wind loads and mechanical advantage
- **Speed Requirements**: Determine maximum slew rate needed for target tracking
- **Precision Requirements**: Match servo resolution to pointing accuracy needs
- **Environmental**: Verify temperature and humidity ratings

#### Gear Train and Linkage Inspection

**Backlash Measurement:**
1. **Direct Measurement**: Use protractor or encoder to measure play
2. **Acceptable Limits**: <1° for high-precision tracking, <2° for general use
3. **Source Identification**: Determine if play is in gears, linkages, or mountings
4. **Progressive Wear**: Monitor backlash increase over time

**Gear Condition Assessment:**
- **Tooth Wear**: Inspect for chipped, worn, or damaged gear teeth
- **Lubrication**: Check for proper lubrication and contamination
- **Alignment**: Verify proper gear mesh and shaft alignment
- **Material Compatibility**: Ensure appropriate materials for load and environment

#### Bearing and Bushing Maintenance

**Bearing Health Indicators:**
- **Smoothness**: Rotation should be smooth without binding or notchy feel
- **Noise**: Listen for grinding, clicking, or irregular sounds
- **Play**: Check for excessive radial or axial play
- **Temperature**: Bearings should not run hot during operation

**Replacement Criteria:**
- **Wear Limits**: Replace when play exceeds 0.5mm radially
- **Contamination**: Replace if seals are compromised and contamination is present
- **Fatigue**: Replace based on operating hours and load history
- **Preventive**: Consider replacement during major maintenance intervals

### Structural and Mounting Issues

**Symptoms**: Vibration, mechanical resonance, pointing instability

#### Structural Integrity Assessment

**Foundation and Mounting:**
- **Levelness**: Verify mounting surface is level and stable
- **Bolt Torque**: Check all mounting bolts to specification
- **Material**: Ensure mounting structure adequate for wind and dynamic loads
- **Corrosion**: Inspect for rust, corrosion, or material degradation

**Dynamic Response Testing:**
1. **Resonance Check**: Identify structural resonant frequencies
2. **Damping Assessment**: Evaluate system damping characteristics
3. **Wind Load**: Test performance under various wind conditions
4. **Thermal Cycling**: Check for expansion/contraction effects

#### Alignment and Calibration

**Mechanical Alignment Procedure:**
1. **Level Reference**: Establish accurate level and north references
2. **Servo Zeroing**: Set servos to mechanical center positions
3. **Antenna Alignment**: Align antenna to known reference (GPS coordinates)
4. **Software Calibration**: Update software with mechanical offsets
5. **Verification**: Test pointing accuracy against multiple known targets

**Precision Measurement Tools:**
- **Digital Level**: ±0.1° accuracy for structural alignment
- **Magnetic Compass**: Backup reference for approximate heading
- **GPS Survey**: High-accuracy positioning for absolute reference
- **Optical Transit**: Professional surveying equipment for precision work

---

## Log Analysis Procedures

### Data Collection and Setup

#### Logging Configuration

**Essential Log Messages for Hardware Troubleshooting:**
```bash
# Configure comprehensive logging for hardware diagnostics
param set LOG_BITMASK 65535    # Enable all log messages
# Key messages for hardware issues:
# - IMU: Gyroscope and accelerometer data
# - GPS: Position, velocity, and signal quality
# - MAG: Compass readings and calibration status
# - RCIN/RCOU: Radio control inputs and servo outputs
# - VIBE: Vibration monitoring data
# - BARO: Barometric pressure and altitude
# - BAT: Battery voltage and current
```

**High-Rate Logging for Servo Issues:**
```bash
# Increase logging rate for servo troubleshooting
param set LOG_FILE_DSRMROT 1   # Disable log rotation during testing
param set INS_LOG_BAT_MASK 1   # Log IMU data at higher rates
# Note: High-rate logging fills storage quickly - monitor space
```

#### Log File Management

**Log Collection Procedure:**
1. **Pre-Test Setup**: Configure logging parameters and verify storage space
2. **Baseline Recording**: Record 5 minutes of normal operation
3. **Problem Reproduction**: Operate system to reproduce the issue
4. **Post-Test**: Continue recording for 2 minutes after issue occurs
5. **Download**: Transfer log files immediately to prevent overwrite

**Log File Organization:**
```
troubleshooting_logs/
├── baseline/
│   ├── 2024-01-15_normal_operation.bin
│   └── parameters_good_config.param
├── servo_oscillation/
│   ├── 2024-01-15_yaw_oscillation.bin
│   └── video_oscillation_behavior.mp4
├── compass_issues/
│   ├── 2024-01-15_heading_drift.bin
│   └── calibration_attempt.bin
└── communication/
    ├── 2024-01-15_target_loss.bin
    └── radio_signal_test.bin
```

### Servo Performance Analysis

#### PID Controller Performance

**Servo Response Analysis Using Mission Planner:**
1. **Load Log File**: Open .bin file in Mission Planner log analyzer
2. **Plot Servo Commands**: Graph RCOU (servo outputs) vs. time
3. **Plot Actual Position**: Graph ATT (attitude) data for actual servo position
4. **Compare Target vs. Actual**: Look for tracking errors and response time

**Key Metrics to Evaluate:**
- **Response Time**: Time from command change to 90% of final position
- **Overshoot**: Maximum deviation beyond target position
- **Settling Time**: Time to reach and stay within ±2% of target
- **Steady-State Error**: Persistent difference between target and actual
- **Oscillation Frequency**: Frequency of any oscillatory behavior

**PID Tuning Analysis:**
```python
# Example analysis using MAVExplorer (Python tool)
from pymavlink import mavutil
import matplotlib.pyplot as plt

# Load log file
mlog = mavutil.mavlink_connection('servo_test.bin')

# Extract servo command and position data
servo_cmd = []
servo_pos = []
timestamps = []

while True:
    msg = mlog.recv_match()
    if msg is None:
        break
    if msg.get_type() == 'RCOU':
        servo_cmd.append(msg.C1)  # Yaw servo command
        timestamps.append(msg.TimeMS)
    if msg.get_type() == 'ATT':
        servo_pos.append(msg.Yaw)  # Actual yaw position

# Plot command vs. position
plt.plot(timestamps, servo_cmd, label='Command')
plt.plot(timestamps, servo_pos, label='Actual Position')
plt.xlabel('Time (ms)')
plt.ylabel('Position')
plt.legend()
plt.show()
```

#### Vibration and Mechanical Analysis

**VIBE Message Analysis:**
```bash
# Extract vibration data from logs
# Look for VIBE messages containing:
# - VibeX, VibeY, VibeZ: RMS vibration levels (should be <30)
# - Clip0, Clip1, Clip2: Accelerometer clipping (should be <1% of samples)
```

**Frequency Domain Analysis:**
1. **FFT Analysis**: Convert vibration data to frequency domain
2. **Peak Identification**: Identify dominant vibration frequencies
3. **Source Correlation**: Match frequencies to mechanical components
   - Servo fundamental: 50-400 Hz depending on servo type
   - Gear mesh: Varies with gear ratios and speeds
   - Structural: Typically <50 Hz for antenna structures

### Sensor Health Monitoring

#### GPS Performance Analysis

**GPS Quality Metrics:**
```bash
# Extract GPS health data from logs
# Key GPS message fields:
# - NSat: Number of satellites (should be ≥6)
# - HDop: Horizontal dilution of precision (should be <2.0)
# - Fix: Fix type (3=3D fix required)
# - EPH/EPV: Position accuracy estimates
```

**Position Accuracy Assessment:**
1. **Static Test Analysis**: Calculate position scatter during stationary operation
2. **Dynamic Performance**: Evaluate position updates during movement
3. **Signal Quality**: Monitor satellite signal strength (SNR values)
4. **Multipath Detection**: Look for position jumps indicating multipath interference

#### Compass and Magnetometer Analysis

**Compass Health Indicators:**
```bash
# Analyze MAG messages for:
# - MagX, MagY, MagZ: Raw magnetometer readings
# - OfsX, OfsY, OfsZ: Calibration offsets
# - Motor compensation values
# - Heading consistency between multiple compass units
```

**Magnetic Interference Detection:**
1. **Static Baseline**: Establish magnetic field readings in clean environment
2. **Interference Mapping**: Map magnetic field around antenna system
3. **Dynamic Testing**: Monitor compass during servo operation
4. **Correlation Analysis**: Check correlation between servo commands and compass errors

### Communication Performance Analysis

#### MAVLink Message Analysis

**Message Flow Monitoring:**
```python
# Analyze MAVLink communication health
# Key metrics:
# - Message rates: Should match configured stream rates
# - Message gaps: Indicate communication dropouts
# - Sequence numbers: Check for missing messages
# - Round-trip time: Measure command acknowledgment delays
```

**Target Tracking Data Analysis:**
```bash
# Monitor GLOBAL_POSITION_INT messages from target
# Check message age and update rates
# Validate position data quality and GPS accuracy
# Look for position jumps or unrealistic velocities
```

---

## Repair and Replacement Procedures

### Servo Replacement and Calibration

#### Servo Replacement Procedure

**Pre-Replacement Preparation:**
1. **Parameter Backup**: Save all current parameters to file
2. **Position Recording**: Note current antenna position and servo angles
3. **Mechanical Documentation**: Photograph linkage arrangements and settings
4. **Parts Identification**: Verify replacement servo specifications match original

**Physical Replacement Steps:**
1. **Power Isolation**: Disconnect all power to prevent accidental movement
2. **Position Securing**: Mechanically lock antenna in safe position
3. **Electrical Disconnection**: Remove servo control and power connections
4. **Mechanical Removal**: Remove servo from mounting brackets
5. **Installation**: Install new servo with identical mechanical configuration
6. **Connection**: Restore electrical connections with proper polarity

**Post-Replacement Calibration:**
```bash
# Servo calibration procedure after replacement
param set RC1_MIN 1100        # Start with conservative PWM limits
param set RC1_MAX 1900        # Will adjust based on actual servo range
param set RC1_TRIM 1500       # Set neutral position
param set RC1_REV 1           # May need adjustment based on direction

# Test servo movement in SERVOTEST mode
# Gradually adjust MIN/MAX values to achieve full mechanical range
# Verify direction is correct, adjust REV parameter if needed
```

#### Servo Calibration and Tuning

**Range Calibration Procedure:**
1. **Mechanical Limits**: Manually determine full range of antenna movement
2. **Software Limits**: Set conservative PWM limits initially
3. **Progressive Testing**: Gradually expand limits while monitoring for binding
4. **Final Verification**: Test full range movement under normal loads

**PID Controller Tuning After Replacement:**
```bash
# Conservative starting values for new servo
param set YAW2SRV_P 0.1       # Start low to prevent oscillation
param set YAW2SRV_I 0.02      # Minimal integral gain initially
param set YAW2SRV_D 0.0       # Usually best left at zero
param set YAW2SRV_IMAX 4000   # Integrator anti-windup limit

# Tuning procedure:
# 1. Increase P gain until slight oscillation occurs
# 2. Reduce P gain by 25% from oscillation point
# 3. Add I gain gradually to eliminate steady-state error
# 4. Add D gain only if needed for damping (rare)
```

### Sensor Replacement and Configuration

#### GPS Module Replacement

**GPS Hardware Replacement:**
1. **Antenna Disconnection**: Carefully remove GPS antenna connector
2. **Module Removal**: Remove GPS module from protective housing
3. **Installation**: Install new module with proper orientation
4. **Antenna Connection**: Reconnect antenna with proper seating
5. **Cable Management**: Ensure cables are routed away from interference sources

**GPS Configuration Update:**
```bash
# Configure new GPS module
param set GPS_TYPE 1          # Auto-detect (most common)
# Alternative specific types:
# param set GPS_TYPE 5        # NMEA GPS
# param set GPS_TYPE 25       # RTK GPS
param set GPS_AUTO_SWITCH 1   # Enable automatic GPS switching
param set GPS_BLEND_MASK 5    # Enable GPS blending if multiple units
```

**GPS Performance Validation:**
1. **Signal Acquisition**: Monitor time to first fix (should be <60 seconds)
2. **Accuracy Testing**: Compare position with known survey points
3. **Dynamic Testing**: Verify position updates during antenna movement
4. **Long-Term Stability**: Monitor position drift over extended periods

#### Compass Replacement and Calibration

**External Compass Installation:**
1. **Location Selection**: Choose position away from magnetic interference
2. **Mounting**: Secure mounting with proper orientation marking
3. **Cable Routing**: Route extension cable away from power wiring
4. **Connection**: Connect to autopilot compass port with correct pinout

**Compass Configuration:**
```bash
# Configure external compass
param set COMPASS_EXTERNAL 1     # Enable external compass
param set COMPASS_USE 1          # Enable compass use
param set COMPASS_USE2 1         # Enable secondary compass if present
param set COMPASS_USE3 1         # Enable tertiary compass if present
param set COMPASS_PRIMARY 0      # Set primary compass (0=first)
param set COMPASS_ORIENT 0       # Compass orientation (0=default)
```

**Field Calibration After Installation:**
1. **Site Preparation**: Select open area away from metal objects
2. **Complete System**: Calibrate with full antenna system assembled
3. **Comprehensive Rotation**: Rotate through all possible orientations
4. **Quality Verification**: Check calibration fitness values
5. **Operational Testing**: Verify heading accuracy in operational environment

### Circuit Board and Electronic Component Replacement

#### Autopilot Board Replacement

**Pre-Replacement Data Backup:**
```bash
# Backup critical data before board replacement
param save /path/to/backup.param     # Save all parameters
# Backup mission waypoints if stored
# Document any custom configurations or modifications
```

**Hardware Transfer Procedure:**
1. **Power Isolation**: Disconnect all power sources
2. **Documentation**: Photograph all connections before removal
3. **Connector Removal**: Carefully remove all connectors with proper technique
4. **Board Removal**: Remove mounting screws and extract board
5. **Installation**: Install new board with identical mounting
6. **Connection Restoration**: Reconnect all cables in original configuration

**Post-Replacement Configuration:**
```bash
# Restore system configuration
param load /path/to/backup.param    # Restore saved parameters
# Verify critical parameters loaded correctly
param show RC1_MIN                  # Check servo limits
param show COMPASS_CAL_FIT          # Check calibration status
param show GPS_TYPE                 # Verify GPS configuration
```

#### Power System Component Replacement

**Power Supply Replacement:**
1. **Load Analysis**: Verify new supply meets or exceeds power requirements
2. **Voltage Verification**: Confirm output voltage matches system requirements
3. **Connector Compatibility**: Ensure proper connector types and polarity
4. **Installation**: Mount with adequate cooling and protection
5. **Testing**: Verify stable output under full load conditions

**Battery Replacement (For Battery-Powered Systems):**
1. **Capacity Selection**: Choose battery with adequate capacity for mission duration
2. **Chemistry Compatibility**: Ensure charging system matches battery chemistry
3. **Physical Fit**: Verify battery fits in allocated space with proper securing
4. **Connector Compatibility**: Ensure proper high-current connectors
5. **Protection**: Install appropriate fusing and disconnect systems

---

## Preventive Maintenance

### Regular Inspection Schedule

#### Daily Pre-Operation Checks

**Visual Inspection (5 minutes):**
- [ ] **Structural**: Check for loose bolts, cracks, or damage
- [ ] **Servo Movement**: Verify smooth operation through partial range
- [ ] **Connections**: Inspect electrical connections for corrosion or looseness
- [ ] **Environmental**: Check for debris, ice, or obstructions
- [ ] **Indicators**: Verify status LEDs and displays show normal operation

**Functional Verification (10 minutes):**
- [ ] **GPS Lock**: Confirm adequate satellite count and accuracy
- [ ] **Compass**: Verify heading accuracy against known reference
- [ ] **Communication**: Test GCS connection and target data reception
- [ ] **Servo Response**: Check immediate response to manual commands
- [ ] **Mode Changes**: Verify proper mode transitions and servo arming

#### Weekly Detailed Inspection

**Mechanical System (30 minutes):**
- [ ] **Backlash Check**: Measure gear train play with reference tool
- [ ] **Lubrication**: Check and replenish lubrication as needed
- [ ] **Bearing Inspection**: Check for smooth operation and excessive play
- [ ] **Servo Health**: Monitor servo current draw and temperature
- [ ] **Structural Integrity**: Inspect welds, joints, and mounting points

**Electrical System (20 minutes):**
- [ ] **Voltage Monitoring**: Measure system voltages under load
- [ ] **Connection Inspection**: Check for signs of arcing or overheating
- [ ] **Cable Condition**: Inspect cables for damage, chafing, or degradation
- [ ] **Ground System**: Verify low-resistance ground connections
- [ ] **Interference**: Check for new sources of electromagnetic interference

#### Monthly Comprehensive Maintenance

**Performance Validation (2 hours):**
- [ ] **Accuracy Testing**: Verify pointing accuracy against surveyed targets
- [ ] **Tracking Performance**: Test dynamic tracking with moving targets
- [ ] **Range Testing**: Verify communication range and signal quality
- [ ] **Environmental Testing**: Operate under various weather conditions
- [ ] **Failsafe Testing**: Verify proper failsafe operation and recovery

**System Calibration (1 hour):**
- [ ] **Compass Calibration**: Perform full compass calibration if drift noted
- [ ] **Servo Calibration**: Verify servo limits and trim positions
- [ ] **Level Calibration**: Check and correct system level reference
- [ ] **Position Calibration**: Verify home location accuracy
- [ ] **Clock Synchronization**: Ensure accurate time reference

### Long-Term Maintenance Planning

#### Component Replacement Schedule

**Servo Systems:**
- **High-Use Systems**: Replace servo gears every 2-3 years
- **Normal Use**: Replace complete servos every 5-7 years
- **Environmental Factors**: Reduce intervals in harsh conditions
- **Performance Monitoring**: Replace when backlash exceeds 2°

**Electronic Components:**
- **Capacitors**: Electrolytic capacitors in power supplies: 3-5 years
- **Batteries**: Replace based on capacity testing or manufacturer recommendations
- **Cables**: Replace outdoor cables every 5-10 years depending on environment
- **Connectors**: Replace when corrosion or contact resistance increases

**Mechanical Components:**
- **Bearings**: Replace sealed bearings every 5-10 years or per manufacturer schedule
- **Hardware**: Replace stainless steel hardware every 10 years in marine environments
- **Seals**: Replace weatherproof seals every 2-3 years
- **Structural**: Inspect and maintain protective coatings every 2-3 years

#### Performance Monitoring and Trending

**Key Performance Indicators:**
```bash
# Monitor these parameters over time
# Servo backlash: Measure quarterly, replace when >2°
# PID performance: Monitor tracking error trends
# Power consumption: Track increase indicating component wear
# Communication quality: Monitor packet loss and signal strength
# Mechanical vibration: Track increase indicating bearing wear
```

**Data Collection for Trending:**
```python
# Example performance monitoring log
maintenance_log = {
    'date': '2024-01-15',
    'servo_backlash_yaw': 1.2,      # degrees
    'servo_backlash_pitch': 0.8,    # degrees
    'power_consumption': 2.3,        # amperes average
    'tracking_rms_error': 0.15,     # degrees RMS
    'compass_cal_fitness': 3.2,     # calibration quality
    'gps_hdop_average': 1.1,        # position accuracy
    'vibration_level': 12.3,        # m/s² RMS
    'communication_packet_loss': 0.02 # percentage
}
```

#### Environmental Protection

**Weatherproofing Maintenance:**
- **Seal Inspection**: Check all seals for cracking or compression set
- **Drain Systems**: Verify drainage holes are clear and functional
- **Ventilation**: Check that ventilation systems prevent condensation
- **Corrosion Protection**: Inspect and maintain protective coatings
- **UV Protection**: Check for UV degradation of plastic components

**Seasonal Maintenance:**
- **Winter Preparation**: Winterize systems for freezing conditions
- **Spring Startup**: Comprehensive system check after winter storage
- **Summer Cooling**: Verify cooling systems and temperature limits
- **Fall Preparation**: Clean and protect systems before harsh weather

### Documentation and Record Keeping

#### Maintenance Records

**Required Documentation:**
```
Maintenance Log Template:
Date: ___________
Technician: ___________
System ID: ___________

Pre-Maintenance Status:
- Operational hours: _____
- Current issues: _________
- Performance notes: _____

Work Performed:
- [ ] Visual inspection
- [ ] Functional testing
- [ ] Component replacement
- [ ] Calibration update
- [ ] Software update

Parts Used:
- Part number: ___________
- Serial number: __________
- Supplier: _____________

Post-Maintenance Status:
- Test results: __________
- Performance improvement: ____
- Next maintenance due: _______
- Notes: _______________

Technician Signature: ___________
```

**Performance History Tracking:**
- **Trend Analysis**: Plot key parameters over time to identify degradation
- **Failure Prediction**: Use trending data to predict component failures
- **Maintenance Optimization**: Adjust maintenance intervals based on actual performance
- **Cost Analysis**: Track maintenance costs vs. system availability

---

## Emergency Procedures

### Immediate Safety Actions

#### System Runaway or Loss of Control

**Immediate Actions (Within 30 seconds):**
1. **Emergency Stop**: Activate emergency stop button or power disconnect
2. **Personnel Safety**: Ensure all personnel are clear of antenna movement area
3. **Power Isolation**: Disconnect main power to servo systems
4. **Communication**: Notify relevant personnel of emergency condition
5. **Documentation**: Note time, conditions, and observed behavior

**Assessment Phase (1-5 minutes):**
1. **Damage Assessment**: Inspect for mechanical damage or safety hazards
2. **Cause Identification**: Determine if electrical, mechanical, or software related
3. **Isolation**: Identify and isolate the failed component or system
4. **Recovery Planning**: Determine safe recovery procedures
5. **Resource Requirements**: Identify personnel and equipment needed for recovery

#### Structural Failure or Damage

**Immediate Response:**
1. **Area Evacuation**: Establish safety perimeter around damaged equipment
2. **Power Shutdown**: De-energize all electrical systems
3. **Stabilization**: Secure any unstable structures to prevent further damage
4. **Assessment**: Evaluate structural integrity and safety risks
5. **Professional Consultation**: Contact structural engineer if significant damage

**Recovery Procedures:**
1. **Professional Inspection**: Have qualified personnel assess structural integrity
2. **Repair Planning**: Develop comprehensive repair plan with proper engineering
3. **Temporary Measures**: Implement temporary stabilization if needed
4. **Parts Procurement**: Source replacement components from qualified suppliers
5. **Testing Protocol**: Develop comprehensive testing plan before returning to service

### Troubleshooting Quick Reference

#### Common Symptoms and Immediate Actions

| Symptom | Immediate Check | Quick Fix | Detailed Procedure Reference |
|---------|----------------|-----------|------------------------------|
| **Servo Oscillation** | Check PID parameters | Reduce P gain by 50% | [Servo Control Issues](#servo-control-issues) |
| **No GPS Lock** | Check antenna connections | Move to clear sky view | [GPS Issues](#gps-issues) |
| **Compass Errors** | Check for metal objects | Perform field calibration | [Compass and Magnetometer Issues](#compass-and-magnetometer-issues) |
| **Communication Loss** | Check cable connections | Restart GCS software | [Communication Failures](#communication-failures) |
| **Power Issues** | Check voltage at source | Verify power supply capacity | [Power System Issues](#power-system-issues) |
| **Mechanical Binding** | Check for obstructions | Lubricate if safe to do so | [Mechanical Problems](#mechanical-problems) |

#### Emergency Contact Information

**Technical Support Resources:**
```
Primary Support:
- ArduPilot Community Forum: discuss.ardupilot.org
- ArduPilot Discord: discord.gg/ardupilot
- Documentation: ardupilot.org/antennatracker

Emergency Contacts:
- Local Technician: ___________
- System Integrator: __________
- Emergency Services: 911 (or local equivalent)

Vendor Support:
- Servo Manufacturer: _________
- GPS Supplier: _____________
- Radio System: ____________
```

**Escalation Procedures:**
1. **Level 1**: Local technician or operator
2. **Level 2**: System integrator or vendor support
3. **Level 3**: ArduPilot community or professional support
4. **Emergency**: Local emergency services if safety risk exists

---

## Conclusion

This comprehensive troubleshooting guide provides systematic procedures for diagnosing and resolving hardware issues in ArduPilot AntennaTracker systems. The key to effective troubleshooting is methodical diagnosis, proper documentation, and adherence to safety procedures.

### Key Success Factors

1. **Systematic Approach**: Follow diagnostic procedures in sequence
2. **Documentation**: Record all observations, changes, and results
3. **Safety First**: Always prioritize personnel and equipment safety
4. **Professional Support**: Know when to engage professional assistance
5. **Preventive Maintenance**: Regular maintenance prevents most issues

### Final Safety Reminders

- **Never work on powered systems** unless specifically required for diagnostics
- **Always secure antenna movement** before working on mechanical systems
- **Use proper test equipment** and follow manufacturer safety procedures
- **Maintain clear work areas** free from personnel during testing
- **Document all work** for future reference and troubleshooting

For additional support, consult the ArduPilot community forums, documentation, and professional support services. Remember that safety is paramount in all troubleshooting and maintenance activities.

---

*This document is part of the ArduPilot AntennaTracker documentation suite. For the most current version and additional resources, visit [ardupilot.org/antennatracker](https://ardupilot.org/antennatracker).*

**Document Version**: 1.0  
**Last Updated**: 2024  
**Authors**: ArduPilot Development Team  
**Review Status**: Technical Review Complete