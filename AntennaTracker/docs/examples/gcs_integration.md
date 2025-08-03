# AntennaTracker Ground Control Station Integration Guide

## Overview

This guide provides comprehensive examples and procedures for integrating ArduPilot AntennaTracker with various Ground Control Station (GCS) applications. The AntennaTracker uses MAVLink 2.0 protocol for communication and supports multiple GCS platforms for configuration, monitoring, and control.

## Table of Contents

1. [MAVLink Protocol Configuration](#mavlink-protocol-configuration)
2. [Mission Planner Integration](#mission-planner-integration)
3. [MAVProxy Integration](#mavproxy-integration)
4. [Parameter Management](#parameter-management)
5. [Real-time Monitoring and Telemetry](#real-time-monitoring-and-telemetry)
6. [Advanced Configuration](#advanced-configuration)
7. [Troubleshooting](#troubleshooting)

## MAVLink Protocol Configuration

### Basic MAVLink Setup

The AntennaTracker communicates using MAVLink 2.0 protocol with the following key characteristics:

- **Frame Type**: `MAV_TYPE_ANTENNA_TRACKER`
- **System ID**: Configurable (default: 2)
- **Component ID**: 1
- **Supported Modes**: MANUAL, STOP, SCAN, GUIDED, SERVOTEST, AUTO, INITIALISING

### Connection Parameters

```
Serial Port Configuration:
- Baud Rate: 57600 (default), 115200, 921600
- Data Bits: 8
- Stop Bits: 1
- Parity: None
- Flow Control: None
```

### MAVLink Message Handling

The AntennaTracker processes the following critical MAVLink messages:

#### Incoming Messages
- `GLOBAL_POSITION_INT`: Target vehicle position updates
- `SCALED_PRESSURE`: Barometric altitude data from target
- `HEARTBEAT`: Target vehicle detection and lock-on
- `SET_ATTITUDE_TARGET`: Guided mode attitude commands
- `MANUAL_CONTROL`: Manual control inputs
- `MISSION_ITEM`: Home position setting via mission upload

#### Outgoing Messages
- `HEARTBEAT`: Tracker status and mode information
- `SYS_STATUS`: System health and sensor status
- `GLOBAL_POSITION_INT`: Tracker position (if equipped with GPS)
- `NAV_CONTROLLER_OUTPUT`: Pointing accuracy and navigation data
- `PID_TUNING`: Real-time PID controller performance

## Mission Planner Integration

### Initial Setup

1. **Connect to AntennaTracker**:
   ```
   - Select appropriate COM port
   - Set baud rate to 57600 or 115200
   - Click "Connect"
   - Verify connection shows "AntennaTracker" as vehicle type
   ```

2. **Verify System Status**:
   ```
   HUD Display Elements:
   - Mode: Current operational mode (MANUAL, AUTO, etc.)
   - Pitch: Current elevation angle
   - Yaw: Current bearing/azimuth
   - Battery: Power system status
   - GPS: Position lock status (if equipped)
   ```

### Configuration Through Mission Planner

#### 1. Basic Configuration Parameters

Navigate to **Config/Tuning → Standard Params** and configure:

```
Core Parameters:
SYSID_THISMAV    = 2              # Tracker system ID
SERIAL0_BAUD     = 57600          # Telemetry baud rate
SERIAL0_PROTOCOL = 2              # MAVLink 2 protocol

Servo Configuration:
RC1_MIN          = 1000           # Yaw servo minimum PWM
RC1_MAX          = 2000           # Yaw servo maximum PWM
RC1_REV          = 0              # Yaw servo reverse (0=normal, 1=reverse)
RC2_MIN          = 1000           # Pitch servo minimum PWM
RC2_MAX          = 2000           # Pitch servo maximum PWM
RC2_REV          = 0              # Pitch servo reverse (0=normal, 1=reverse)

Control Tuning:
YAW2SRV_P        = 1.0            # Yaw PID proportional gain
YAW2SRV_I        = 0.5            # Yaw PID integral gain
YAW2SRV_D        = 0.1            # Yaw PID derivative gain
PITCH2SRV_P      = 1.0            # Pitch PID proportional gain
PITCH2SRV_I      = 0.5            # Pitch PID integral gain
PITCH2SRV_D      = 0.1            # Pitch PID derivative gain
```

#### 2. Hardware Configuration

```
Hardware Settings:
AHRS_ORIENTATION = 0              # Board orientation (see orientation matrix)
COMPASS_ENABLE   = 1              # Enable compass (required for bearing)
GPS_TYPE         = 1              # GPS type (if equipped)
BATT_MONITOR     = 4              # Battery monitoring type

Target Settings:
SYSID_TARGET     = 0              # Target system ID (0=any, >0=specific)
ALT_SOURCE       = 1              # Altitude source (0=GPS, 1=Baro)
```

### Compass Calibration via Mission Planner

Critical for accurate pointing:

1. **Navigate to Setup → Compass**
2. **Click "Live Calibration"**
3. **Rotate the complete tracker assembly** in all axes for 60 seconds
4. **Important**: Rotate the entire tracker, not just the servos
5. **Complete setup outdoors** with all equipment installed
6. **Verify offsets are saved** to EEPROM

### Home Position Setting

#### Method 1: GPS Automatic
If equipped with GPS, the tracker will automatically use GPS position.

#### Method 2: Manual via Mission Planner
1. **Navigate to Flight Plan tab**
2. **Right-click on map** at tracker location
3. **Select "Set Home Here"**
4. **Verify coordinates** are correctly set

## MAVProxy Integration

### Basic MAVProxy Connection

MAVProxy provides powerful command-line integration with AntennaTracker:

```bash
# Connect to AntennaTracker
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600

# Alternative network connection
mavproxy.py --master=tcp:127.0.0.1:5770
```

### Tracker Module Usage

The tracker module in MAVProxy enables automated target tracking:

```bash
# Load the tracker module
module load tracker

# Configure tracker connection
tracker set port /dev/ttyUSB0
tracker set baudrate 57600

# Connect to external tracker hardware
tracker start

# Monitor tracker status
tracker status
```

### Advanced MAVProxy Commands

```bash
# Parameter management
param show SYSID_TARGET          # Show specific parameter
param set YAW2SRV_P 1.5         # Set PID gains
param save                       # Save parameters to file
param load filename.param        # Load parameter file

# Mode control
mode MANUAL                      # Switch to manual mode
mode AUTO                        # Switch to auto tracking
mode GUIDED                      # Switch to guided mode

# Servo testing
long DO_SET_SERVO 1 1500        # Test yaw servo (channel 1)
long DO_SET_SERVO 2 1500        # Test pitch servo (channel 2)

# Home position setting with map
module load map                  # Load map module
wp sethome                       # Set home at map click location
```

### Target Vehicle Integration

To track a vehicle using MAVProxy:

```bash
# Terminal 1: Connect to target vehicle
mavproxy.py --master=/dev/ttyACM0 --out=127.0.0.1:14550

# Terminal 2: Connect to AntennaTracker
mavproxy.py --master=/dev/ttyUSB0 --out=127.0.0.1:14551

# Terminal 3: Bridge communications
mavproxy.py --master=127.0.0.1:14550 --master=127.0.0.1:14551
module load tracker
tracker start
```

## Parameter Management

### Essential Parameters

#### Servo Configuration
```
# Yaw (Azimuth) Servo - Channel 1
RC1_MIN = 1000        # Minimum PWM value (-180°)
RC1_MAX = 2000        # Maximum PWM value (+180°)
RC1_TRIM = 1500       # Center position (0°)
RC1_REV = 0           # Reverse direction if needed

# Pitch (Elevation) Servo - Channel 2  
RC2_MIN = 1000        # Minimum PWM value (-90°)
RC2_MAX = 2000        # Maximum PWM value (+90°)
RC2_TRIM = 1500       # Center position (0°)
RC2_REV = 0           # Reverse direction if needed
```

#### PID Controller Tuning
```
# Yaw (Bearing) Control
YAW2SRV_P = 1.0       # Proportional gain (start with 1.0)
YAW2SRV_I = 0.5       # Integral gain (for steady-state accuracy)  
YAW2SRV_D = 0.1       # Derivative gain (for damping)
YAW2SRV_IMAX = 100    # Maximum integrator value

# Pitch (Elevation) Control
PITCH2SRV_P = 1.0     # Proportional gain
PITCH2SRV_I = 0.5     # Integral gain
PITCH2SRV_D = 0.1     # Derivative gain
PITCH2SRV_IMAX = 100  # Maximum integrator value
```

#### Communication Settings
```
# MAVLink Configuration
SERIAL0_PROTOCOL = 2     # MAVLink 2.0
SERIAL0_BAUD = 57600     # Baud rate
SYSID_THISMAV = 2        # Tracker system ID
SYSID_TARGET = 0         # Target system ID (0=any)

# Update Rates
MAVLINK_UPDATE_RATE = 1  # Position update rate (Hz)
SR0_POSITION = 1         # Position stream rate
SR0_RAW_SENSORS = 1      # Sensor stream rate
```

### Parameter Loading Examples

#### Complete Configuration File
```ini
# AntennaTracker Parameter File
# Generated by Mission Planner

AHRS_ORIENTATION,0
ALT_SOURCE,1
BATT_MONITOR,4
COMPASS_ENABLE,1
MAVLINK_UPDATE_RATE,1
PITCH2SRV_D,0.100000
PITCH2SRV_I,0.500000
PITCH2SRV_IMAX,100.000000
PITCH2SRV_P,1.000000
RC1_MAX,2000.000000
RC1_MIN,1000.000000
RC1_REV,0.000000
RC1_TRIM,1500.000000
RC2_MAX,2000.000000
RC2_MIN,1000.000000
RC2_REV,0.000000
RC2_TRIM,1500.000000
SERIAL0_BAUD,57600.000000
SERIAL0_PROTOCOL,2.000000
SYSID_TARGET,0.000000
SYSID_THISMAV,2.000000
YAW2SRV_D,0.100000
YAW2SRV_I,0.500000
YAW2SRV_IMAX,100.000000
YAW2SRV_P,1.000000
```

## Real-time Monitoring and Telemetry

### Telemetry Stream Configuration

Configure telemetry streams for optimal monitoring:

```bash
# Via MAVProxy
param set SR0_POSITION 2        # Position updates at 2Hz
param set SR0_RAW_SENSORS 2     # Sensor data at 2Hz  
param set SR0_RC_CHANNELS 2     # Servo outputs at 2Hz
param set SR0_SYSTEM_TIME 1     # System time at 1Hz
```

### Key Monitoring Parameters

#### Navigation Status
```
# Monitor via MAVLink NAV_CONTROLLER_OUTPUT message
- Current Bearing: Calculated bearing to target
- Target Bearing: Desired pointing direction  
- Bearing Error: Difference between current and target
- Distance: Distance to target vehicle
- Altitude Difference: Vertical separation
```

#### Servo Performance
```
# Monitor via SERVO_OUTPUT_RAW message
- Channel 1 (Yaw): Current PWM output
- Channel 2 (Pitch): Current PWM output
- Servo update rate: Typically 50Hz
```

#### System Health
```
# Monitor via SYS_STATUS message
- Battery voltage and current
- CPU load percentage  
- Communication link quality
- Sensor health status
```

### Custom Telemetry Dashboard

Example Python script for custom monitoring:

```python
#!/usr/bin/env python3
"""
AntennaTracker Telemetry Monitor
Displays real-time tracking performance
"""

from pymavlink import mavutil
import time

# Connect to tracker
master = mavutil.mavlink_connection('/dev/ttyUSB0', baud=57600)

print("AntennaTracker Telemetry Monitor")
print("=================================")

while True:
    msg = master.recv_match(blocking=True)
    
    if msg.get_msgId() == mavutil.mavlink.MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT:
        print(f"Bearing: {msg.nav_bearing:6.1f}° | "
              f"Pitch: {msg.nav_pitch:5.1f}° | "
              f"Distance: {msg.wp_dist:6.0f}m | "
              f"Alt Diff: {msg.alt_error:5.1f}m")
              
    elif msg.get_msgId() == mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW:
        print(f"Yaw PWM: {msg.servo1_raw:4d} | "
              f"Pitch PWM: {msg.servo2_raw:4d}")
              
    elif msg.get_msgId() == mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS:
        print(f"Battery: {msg.voltage_battery/1000:.1f}V | "
              f"Current: {msg.current_battery/100:.1f}A | "
              f"CPU: {msg.load/10:.1f}%")
    
    time.sleep(0.1)
```

## Advanced Configuration

### PID Tuning via GCS

For optimal tracking performance, tune PID controllers:

1. **Enable PID Tuning Messages**:
   ```
   param set GCS_PID_MASK 3   # Enable pitch and yaw PID telemetry
   ```

2. **Monitor PID Performance**:
   - Use Mission Planner PID tuning screen
   - Observe target vs actual values
   - Adjust P, I, D gains iteratively

3. **Tuning Procedure**:
   ```
   Step 1: Set I and D to zero
   Step 2: Increase P until oscillation occurs
   Step 3: Reduce P by 20-30%
   Step 4: Add I gain to eliminate steady-state error
   Step 5: Add D gain to reduce overshoot
   ```

### Multi-Vehicle Targeting

Configure tracker to follow specific vehicle:

```bash
# Target specific system ID
param set SYSID_TARGET 1    # Follow vehicle with SYSID=1

# Target any vehicle (automatic lock-on)
param set SYSID_TARGET 0    # Follow first detected vehicle
```

### Simulation Integration

Test configurations in SITL (Software In The Loop):

```bash
# Start AntennaTracker simulation
cd ArduPilot/AntennaTracker
../Tools/autotest/sim_tracker.py

# Connect with Mission Planner
# Host: 127.0.0.1, Port: 5760
```

## Troubleshooting

### Common Issues and Solutions

#### 1. Tracker Not Pointing Correctly

**Symptoms**: Tracker points in wrong direction or drifts

**Solutions**:
```bash
# Check compass calibration
param show COMPASS_*

# Verify AHRS orientation
param show AHRS_ORIENTATION

# Re-calibrate compass outdoors
# Via Mission Planner: Setup → Compass → Live Calibration
```

#### 2. No Target Lock

**Symptoms**: Tracker doesn't follow vehicle

**Solutions**:
```bash
# Check target system ID
param show SYSID_TARGET

# Verify vehicle is sending position
# Monitor GLOBAL_POSITION_INT messages

# Check communication link
# Verify baud rates match
```

#### 3. Servo Movement Issues

**Symptoms**: Jerky movement or no movement

**Solutions**:
```bash
# Check servo endpoints
param show RC1_MIN RC1_MAX RC2_MIN RC2_MAX

# Test servos manually
long DO_SET_SERVO 1 1500  # Center yaw
long DO_SET_SERVO 2 1500  # Center pitch

# Verify power supply (5V regulated, adequate current)
```

#### 4. Poor Tracking Accuracy

**Symptoms**: Tracker oscillates or overshoots

**Solutions**:
```bash
# Reduce PID gains
param set YAW2SRV_P 0.5
param set PITCH2SRV_P 0.5

# Check for mechanical binding
# Verify smooth servo operation

# Monitor PID tuning messages
param set GCS_PID_MASK 3
```

### Diagnostic Commands

```bash
# System status
status

# Parameter verification
param show SYSID_*
param show RC*_*
param show *2SRV_*

# Communication diagnostics
link
module load signing    # For signed communications

# Servo testing
arm throttle          # Enable servos
long DO_SET_SERVO 1 1000  # Test limits
long DO_SET_SERVO 1 2000
long DO_SET_SERVO 2 1000
long DO_SET_SERVO 2 2000
```

### Log Analysis

Enable logging for detailed analysis:

```bash
# Enable comprehensive logging
param set LOG_BITMASK 65535

# Key log messages for tracking analysis:
# - AHRS: Attitude and heading data
# - GPS: Position information  
# - RCOU: Servo output commands
# - NAV: Navigation controller output
# - PID: Controller performance
```

## Conclusion

This guide provides comprehensive examples for integrating AntennaTracker with various Ground Control Station applications. The key to successful operation is proper configuration of servo endpoints, PID controllers, and compass calibration. Regular monitoring of tracking performance through telemetry helps ensure optimal operation.

For additional support, refer to the ArduPilot documentation at [ardupilot.org](https://ardupilot.org/antennatracker/) or the community forums.

## References

- [ArduPilot AntennaTracker Documentation](https://ardupilot.org/antennatracker/)
- [MAVLink Protocol Documentation](https://mavlink.io/)
- [Mission Planner User Guide](https://ardupilot.org/planner/)
- [MAVProxy Documentation](https://ardupilot.org/mavproxy/)