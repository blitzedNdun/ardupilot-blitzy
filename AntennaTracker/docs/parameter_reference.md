# AntennaTracker Parameter Reference

## Overview

This document provides comprehensive documentation for all AntennaTracker configuration parameters. The AntennaTracker is designed to automatically point a directional antenna or camera gimbal at a moving target vehicle, providing improved communication range and video reception quality.

The parameter system uses EEPROM-based persistent storage with schema versioning and automatic migration support. All parameters can be configured via ground control station (GCS) software or MAVLink commands.

## Parameter System Architecture

### EEPROM Format Versioning

The AntennaTracker parameter system implements schema versioning to ensure compatibility across firmware updates:

- **Current Version**: k_format_version = 1
- **Migration Support**: Automatic parameter conversion during firmware updates
- **Backup Strategy**: Parameters are validated with checksums and have factory reset capability
- **Storage Location**: Non-volatile EEPROM with wear leveling protection

**⚠️ Safety Note**: Changing k_format_version requires all users to reload their parameters. This should only be done when parameter meanings change or enum values are modified.

### Parameter Storage Organization

Parameters are organized into logical groups:
- **System Configuration**: Basic tracker setup and identification
- **Motion Control**: Servo movement and positioning parameters  
- **Geographic Setup**: Location and coordinate system parameters
- **Hardware Configuration**: Servo types and hardware-specific settings
- **PID Controllers**: Advanced motion control tuning
- **Safety Parameters**: Operational limits and failsafe behavior
- **Telemetry Settings**: Communication and logging configuration

## Core System Parameters

### FORMAT_VERSION
- **Type**: AP_Int16
- **Default**: 0
- **Range**: Read-only
- **User Level**: Advanced
- **Description**: EEPROM format version number that determines parameter schema compatibility
- **Usage**: This value is automatically incremented when parameter meanings change. Do not modify manually.
- **Safety**: Critical for parameter system integrity - corruption will trigger factory reset

### SYSID_TARGET
- **Type**: AP_Int16  
- **Default**: 0
- **Range**: 1-255
- **User Level**: Advanced
- **Description**: MAVLink system ID of the target vehicle being tracked
- **Usage**: Set to 0 for automatic detection, or specify the exact system ID of the vehicle. Must match the target vehicle's MAV_SYSID parameter.
- **Safety**: Incorrect system ID will prevent tracking of the intended vehicle
- **Troubleshooting**: If tracking fails, verify this matches the target vehicle's system ID

## Motion Control Parameters

### YAW_SLEW_TIME
- **Type**: AP_Float
- **Default**: 2.0 seconds
- **Range**: 0-20 seconds
- **Increment**: 0.1 seconds
- **User Level**: Standard
- **Description**: Time for yaw axis to slew through its full range of motion
- **Usage**: Controls maximum yaw movement speed. Set to 0 for unlimited movement speed.
- **Safety**: Slower movement reduces mechanical stress on tracking hardware
- **Tuning Guide**:
  - **Fast tracking**: 0.5-1.0 seconds (for lightweight gimbals)
  - **Standard tracking**: 1.5-3.0 seconds (balanced performance)
  - **Heavy/precise systems**: 3.0-5.0 seconds (reduces oscillation)

### PITCH_SLEW_TIME  
- **Type**: AP_Float
- **Default**: 2.0 seconds
- **Range**: 0-20 seconds
- **Increment**: 0.1 seconds
- **User Level**: Standard
- **Description**: Time for pitch axis to slew through its full range of motion
- **Usage**: Controls maximum pitch movement speed. Set to 0 for unlimited movement speed.
- **Safety**: Prevents rapid pitch changes that could damage elevation mechanisms
- **Tuning Guide**:
  - **Lightweight systems**: 0.5-1.5 seconds
  - **Standard gimbals**: 1.5-2.5 seconds  
  - **Heavy antennas**: 2.5-4.0 seconds

### MIN_REVERSE_TIME
- **Type**: AP_Float
- **Default**: 1.0 seconds
- **Range**: 0-20 seconds
- **Increment**: 1.0 seconds
- **User Level**: Standard
- **Description**: Minimum time to apply when yaw axis reverses direction at mechanical limits
- **Usage**: Ensures complete reversal when tracker reaches yaw range limits
- **Safety**: Prevents incomplete reversals that could cause tracking loss
- **Hardware Dependency**: Increase for systems with significant mechanical lag

## Geographic Configuration Parameters

### START_LATITUDE
- **Type**: AP_Float
- **Default**: 0.0 degrees
- **Range**: -90 to 90 degrees
- **Increment**: 0.000001 degrees
- **User Level**: Standard
- **Description**: Initial tracker latitude position before GPS lock acquisition
- **Usage**: Set to tracker's actual location for faster GPS lock and GPS-free operation
- **Safety**: Accurate positioning is critical for proper target bearing calculations
- **Configuration**: Enter coordinates in decimal degrees format (e.g., 37.123456)

### START_LONGITUDE
- **Type**: AP_Float
- **Default**: 0.0 degrees
- **Range**: -180 to 180 degrees
- **Increment**: 0.000001 degrees
- **User Level**: Standard
- **Description**: Initial tracker longitude position before GPS lock acquisition
- **Usage**: Combined with START_LATITUDE provides initial position reference
- **Safety**: Incorrect coordinates will cause bearing calculation errors
- **GPS-Free Operation**: Essential for stationary trackers without GPS modules

## Hardware Configuration Parameters

### SERVO_PITCH_TYPE
- **Type**: AP_Int8
- **Default**: 0 (Position)
- **Values**: 
  - 0: Position servo (standard RC servo with position feedback)
  - 1: OnOff servo (relay-controlled continuous rotation)
  - 2: ContinuousRotation (360-degree rotation capability)
- **User Level**: Standard
- **Description**: Defines the type of servo system used for pitch axis control
- **Hardware Selection**:
  - **Position servos**: Most common, provides precise angle control
  - **OnOff servos**: For systems with limit switches and DC motors
  - **Continuous rotation**: For unlimited rotation systems

### SERVO_YAW_TYPE
- **Type**: AP_Int8
- **Default**: 0 (Position)
- **Values**: 
  - 0: Position servo
  - 1: OnOff servo
  - 2: ContinuousRotation
- **User Level**: Standard
- **Description**: Defines the type of servo system used for yaw axis control
- **Usage**: Must match actual hardware configuration for proper operation
- **Safety**: Incorrect servo type selection can cause erratic movement or damage

### STARTUP_DELAY
- **Type**: AP_Float
- **Default**: 0.0 seconds
- **Range**: 0-10 seconds
- **Increment**: 0.1 seconds
- **User Level**: Standard
- **Description**: Delay before first servo movement from trim position
- **Usage**: Allows servos to settle to trim position before tracking begins
- **Hardware Compatibility**: Some servos require initialization time to avoid initial jerking

## OnOff Servo Configuration

These parameters apply only when SERVO_PITCH_TYPE or SERVO_YAW_TYPE is set to 1 (OnOff):

### ONOFF_YAW_RATE
- **Type**: AP_Float
- **Default**: 9.0 deg/s
- **Range**: 0-50 deg/s
- **Increment**: 0.1 deg/s
- **User Level**: Standard
- **Description**: Rate of yaw change for OnOff servo systems
- **Tuning**: Match to actual rotation speed of your mechanical system
- **Safety**: Excessive rates may cause overshooting and instability

### ONOFF_PITCH_RATE
- **Type**: AP_Float
- **Default**: 1.0 deg/s
- **Range**: 0-50 deg/s
- **Increment**: 0.1 deg/s
- **User Level**: Standard
- **Description**: Rate of pitch change for OnOff servo systems
- **Usage**: Typically slower than yaw due to gravity effects on elevation

### ONOFF_YAW_MINT
- **Type**: AP_Float
- **Default**: 0.1 seconds
- **Range**: 0-2 seconds
- **Increment**: 0.01 seconds
- **User Level**: Standard
- **Description**: Minimum time duration for yaw movement commands
- **Purpose**: Prevents rapid on/off cycling that could damage relays or motors

### ONOFF_PITCH_MINT
- **Type**: AP_Float
- **Default**: 0.1 seconds
- **Range**: 0-2 seconds
- **Increment**: 0.01 seconds
- **User Level**: Standard
- **Description**: Minimum time duration for pitch movement commands
- **Hardware Protection**: Ensures minimum activation time for mechanical systems

## Trim and Range Parameters

### YAW_TRIM
- **Type**: AP_Float
- **Default**: 0.0 degrees
- **Range**: -10 to 10 degrees
- **Increment**: 0.1 degrees
- **User Level**: Standard
- **Description**: Additional yaw offset for compass calibration errors
- **Usage**: Compensates for magnetic declination or compass mounting errors
- **Calibration**: Adjust if tracker consistently points to one side of target

### PITCH_TRIM
- **Type**: AP_Float
- **Default**: 0.0 degrees
- **Range**: -10 to 10 degrees
- **Increment**: 0.1 degrees
- **User Level**: Standard
- **Description**: Additional pitch offset for barometer calibration errors
- **Usage**: Compensates for altitude measurement errors or mounting angle
- **Calibration**: Adjust if tracker consistently points above or below target

### YAW_RANGE
- **Type**: AP_Int16
- **Default**: 360 degrees
- **Range**: 0-360 degrees
- **Increment**: 0.1 degrees
- **User Level**: Standard
- **Description**: Total range of motion available in yaw axis
- **Safety**: Must not exceed mechanical limits of tracking hardware
- **Configuration**: Set to actual hardware limits (e.g., 270° for limited rotation systems)

### PITCH_MIN
- **Type**: AP_Int16
- **Default**: -90 degrees
- **Range**: -90 to 0 degrees
- **Increment**: 1 degree
- **User Level**: Standard
- **Description**: Minimum pitch angle (lowest elevation)
- **Safety**: Prevents mechanical damage from excessive downward movement
- **Ground Clearance**: Ensure antenna/camera doesn't hit ground or support structure

### PITCH_MAX
- **Type**: AP_Int16
- **Default**: 90 degrees
- **Range**: 0-90 degrees
- **Increment**: 1 degree
- **User Level**: Standard
- **Description**: Maximum pitch angle (highest elevation)
- **Safety**: Prevents over-elevation that could damage mechanical stops
- **Zenith Pointing**: Set to 90° only if hardware supports vertical pointing

## Distance and Altitude Parameters

### DISTANCE_MIN
- **Type**: AP_Int16
- **Default**: 5 meters
- **Range**: 0-100 meters
- **Increment**: 1 meter
- **User Level**: Standard
- **Description**: Minimum distance to target before tracking engages
- **Purpose**: Prevents erratic movement when target is very close
- **Safety**: Avoids rapid direction changes during takeoff/landing

### ALT_SOURCE
- **Type**: AP_Int8
- **Default**: 0 (Barometer)
- **Values**:
  - 0: Barometer - uses tracker's barometric altitude
  - 1: GPS - uses tracker's GPS altitude
  - 2: GPS vehicle only - assumes tracker at vehicle's home altitude
- **User Level**: Standard
- **Description**: Source of altitude information for elevation calculations
- **Selection Guide**:
  - **Barometer**: Most accurate for short-range tracking
  - **GPS**: Better for long-range or mobile tracker applications
  - **GPS vehicle only**: For simplified setups without tracker altitude sensors

## Communication Parameters

### MAV_UPDATE_RATE
- **Type**: AP_Int8
- **Default**: 1 Hz
- **Range**: 1-10 Hz
- **Increment**: 1 Hz
- **User Level**: Standard
- **Description**: Rate of MAVLink position and barometric data updates
- **Performance**: Higher rates provide smoother tracking but increase radio bandwidth
- **Battery Impact**: Higher rates increase power consumption

## Scan Mode Parameters

### SCAN_SPEED_YAW
- **Type**: AP_Int16
- **Default**: 2 deg/s
- **Range**: 0-100 deg/s
- **Increment**: 1 deg/s
- **User Level**: Standard
- **Description**: Yaw rotation speed during SCAN mode operation
- **Usage**: Controls search pattern speed when target is lost
- **Battery Consideration**: Slower speeds extend operation time

### SCAN_SPEED_PIT
- **Type**: AP_Int16
- **Default**: 5 deg/s
- **Range**: 0-100 deg/s
- **Increment**: 1 deg/s
- **User Level**: Standard
- **Description**: Pitch movement speed during SCAN mode operation
- **Pattern**: Combined with yaw creates search pattern to reacquire target

## Mode and Safety Parameters

### INITIAL_MODE
- **Type**: AP_Int8
- **Default**: 10 (AUTO)
- **Values**:
  - 0: MANUAL - Direct RC control
  - 1: STOP - Hold current position
  - 2: SCAN - Search pattern
  - 10: AUTO - Automatic target tracking
- **User Level**: Standard
- **Description**: Mode entered after tracker initialization
- **Safety**: AUTO mode requires valid target communication for operation

### SAFE_DISARM_PWM
- **Type**: AP_Int8
- **Default**: 0 (Zero PWM)
- **Values**:
  - 0: Zero PWM output when disarmed
  - 1: Trim PWM output when disarmed
- **User Level**: Standard
- **Description**: Servo output behavior when disarmed or in STOP mode
- **Hardware Protection**: Zero PWM completely powers down servos

### AUTO_OPTIONS
- **Type**: AP_Int8
- **Default**: 0
- **Bitmask**: 0: Scan for unknown target
- **User Level**: Standard
- **Description**: Additional AUTO mode behavior options
- **Feature**: Enables automatic search when target signal is lost

## PID Controller Documentation

The AntennaTracker uses two AC_PID controllers for precise servo positioning:

### Pitch Axis Controller (PITCH2SRV_*)

The pitch controller manages elevation tracking with the following tuning parameters:

#### PITCH2SRV_P
- **Type**: AC_PID Parameter
- **Default**: 0.2
- **Range**: 0.0-3.0
- **Increment**: 0.01
- **User Level**: Standard
- **Description**: Proportional gain for pitch axis control
- **Function**: Converts pitch angle error to servo PWM change
- **Tuning Guide**:
  - **Too Low**: Slow response, tracking lag
  - **Too High**: Oscillation, overshooting
  - **Start Value**: 0.2 for most systems
  - **Adjustment**: Increase gradually until oscillation appears, then reduce by 20%

#### PITCH2SRV_I
- **Type**: AC_PID Parameter
- **Default**: 0.0
- **Range**: 0.0-3.0
- **Increment**: 0.01
- **User Level**: Standard
- **Description**: Integral gain for pitch axis control
- **Function**: Eliminates steady-state error in pitch tracking
- **Tuning Guide**:
  - **Start**: Usually 0.0 for most tracking applications
  - **Increase**: Only if persistent offset errors occur
  - **Warning**: Too high causes instability and windup

#### PITCH2SRV_IMAX
- **Type**: AC_PID Parameter
- **Default**: 4000 d%
- **Range**: 0-4000 d%
- **Increment**: 10 d%
- **User Level**: Standard
- **Description**: Maximum integral term contribution
- **Function**: Prevents integral windup and excessive correction
- **Safety**: Limits maximum PWM contribution from I term

#### PITCH2SRV_D
- **Type**: AC_PID Parameter
- **Default**: 0.05
- **Range**: 0.001-0.1
- **Increment**: 0.001
- **User Level**: Standard
- **Description**: Derivative gain for pitch axis control
- **Function**: Provides damping and improves transient response
- **Tuning Guide**:
  - **Start**: 0.05 for most systems
  - **Increase**: To reduce overshoot and improve settling
  - **Decrease**: If high-frequency oscillation occurs

#### PITCH2SRV_FF
- **Type**: AC_PID Parameter
- **Default**: 0.0
- **Range**: 0-0.5
- **Increment**: 0.001
- **User Level**: Standard
- **Description**: Feed-forward gain for pitch axis
- **Function**: Improves tracking of continuous pitch changes
- **Advanced**: Usually not required for antenna tracking

#### Filter Parameters (PITCH2SRV_FLT*)

- **PITCH2SRV_FLTT**: Target frequency filter (1-50 Hz, default varies)
- **PITCH2SRV_FLTE**: Error frequency filter (1-100 Hz, default varies)
- **PITCH2SRV_FLTD**: Derivative frequency filter (1-100 Hz, default varies)

**Filter Tuning**: Lower frequencies provide more filtering but increase lag.

#### Advanced Parameters

- **PITCH2SRV_SMAX**: Slew rate limit (0-200, default 0)
- **PITCH2SRV_PDMX**: PD sum maximum (0-4000 d%, default 4000)
- **PITCH2SRV_D_FF**: Derivative feed-forward (0-0.1, default 0)

### Yaw Axis Controller (YAW2SRV_*)

The yaw controller manages azimuth tracking with identical parameter structure to pitch:

#### YAW2SRV_P
- **Default**: 0.2
- **Range**: 0.0-3.0
- **Description**: Proportional gain for yaw axis control
- **Tuning**: Similar to pitch but may require higher values due to different mechanical characteristics

#### Yaw Controller Tuning Differences

- **Higher P Gain**: Yaw often requires higher P gain due to lower friction
- **Lower D Gain**: Yaw may need lower D gain to prevent hunting
- **Compass Interference**: Consider magnetic interference effects near large metal structures

## PID Tuning Procedure

### Initial Setup
1. Set all I and D gains to zero
2. Set P gain to 0.1
3. Enable target tracking
4. Gradually increase P gain until oscillation begins
5. Reduce P gain by 20% from oscillation point

### Adding Integral Control
1. If steady-state errors persist, slowly increase I gain
2. Monitor for instability or slow oscillation
3. Set IMAX to limit integral windup

### Adding Derivative Control
1. Add small amount of D gain (0.01-0.05)
2. Increase until tracking smooths
3. Reduce if high-frequency noise appears

### Performance Verification
- Verify smooth tracking during gentle maneuvers
- Check response during rapid target movements
- Ensure stability in windy conditions

## Logging Parameters

### LOG_BITMASK
- **Type**: AP_Int32
- **Default**: Varies by build
- **Bitmask Values**:
  - 0: ATTITUDE - Vehicle attitude data
  - 1: GPS - Position and navigation data
  - 2: RCIN - RC input channels
  - 3: IMU - Inertial measurement data
  - 4: RCOUT - Servo output channels
  - 5: COMPASS - Magnetometer data
  - 6: Battery - Power system data
- **User Level**: Standard
- **Description**: Selects which data types to log for analysis
- **Storage**: Higher logging rates require more storage space

## Advanced Parameters

### GCS_PID_MASK
- **Type**: AP_Int16
- **Default**: 0
- **Bitmask**: 0: Pitch, 1: Yaw
- **User Level**: Advanced
- **Description**: Enables real-time PID tuning data transmission
- **Usage**: For live tuning with ground control software
- **Bandwidth**: Increases MAVLink traffic significantly

### CMD_TOTAL
- **Type**: AP_Int8
- **Default**: 0
- **Range**: 1-255
- **User Level**: Advanced
- **Description**: Number of loaded mission items
- **Usage**: Automatically set by ground station, do not modify manually
- **Function**: Indicates HOME location has been loaded

## Parameter Migration and Compatibility

### Version History
The parameter system has evolved through several versions:

- **Version 1**: Current version with all documented parameters
- **Deprecated Parameters**: Old PID parameters (pidPitch_old, pidYaw_old)
- **Converted Parameters**: Statistics, scripting, and logging parameters migrated to new groups

### Migration Process
When firmware is updated:
1. Parameter version is checked
2. Incompatible parameters are converted automatically  
3. Deprecated parameters are migrated to new locations
4. Factory defaults are applied to new parameters

### Backup and Recovery
**Before Firmware Updates**:
- Save parameter file through ground control station
- Document any custom settings
- Note any modified PID values

**After Updates**:
- Verify critical parameters (location, hardware type)
- Re-tune PID controllers if needed
- Test operation before deployment

## Configuration Examples

### Basic Directional Antenna Setup
```
START_LATITUDE = 37.123456      # Your location
START_LONGITUDE = -122.654321   # Your location
SERVO_PITCH_TYPE = 0            # Position servo
SERVO_YAW_TYPE = 0              # Position servo
YAW_RANGE = 360                 # Full rotation
PITCH_MIN = -10                 # Ground clearance
PITCH_MAX = 90                  # Zenith pointing
DISTANCE_MIN = 10               # Minimum tracking distance
```

### Limited Rotation System
```
YAW_RANGE = 270                 # Limited rotation
MIN_REVERSE_TIME = 2            # Extra reversal time
YAW_SLEW_TIME = 3               # Slower movement
PITCH_SLEW_TIME = 2             # Controlled pitch
```

### OnOff Servo Configuration
```
SERVO_PITCH_TYPE = 1            # OnOff servo
SERVO_YAW_TYPE = 1              # OnOff servo
ONOFF_YAW_RATE = 10             # Degrees per second
ONOFF_PITCH_RATE = 5            # Slower pitch
ONOFF_YAW_MINT = 0.2            # Minimum move time
ONOFF_PITCH_MINT = 0.2          # Minimum move time
```

## Troubleshooting Guide

### Common Issues and Solutions

#### Tracker Not Moving
1. Check INITIAL_MODE setting (should be 10 for AUTO)
2. Verify SYSID_TARGET matches target vehicle
3. Confirm servo power and connections
4. Check SAFE_DISARM_PWM setting

#### Erratic Movement
1. Reduce PID P gains (PITCH2SRV_P, YAW2SRV_P)
2. Increase slew time parameters
3. Check for mechanical binding
4. Verify servo type configuration

#### Tracking Inaccuracy
1. Verify START_LATITUDE and START_LONGITUDE
2. Check trim parameters (YAW_TRIM, PITCH_TRIM)
3. Validate ALT_SOURCE setting
4. Confirm DISTANCE_MIN is appropriate

#### No Target Acquisition
1. Verify MAVLink communication
2. Check SYSID_TARGET parameter
3. Confirm target vehicle is transmitting position
4. Enable AUTO_OPTIONS scanning if needed

### Parameter Validation Checklist

Before deployment, verify:
- [ ] Geographic coordinates are correct
- [ ] Servo types match hardware
- [ ] Range limits prevent mechanical damage
- [ ] PID gains provide stable tracking
- [ ] Safety parameters are configured
- [ ] Logging is enabled for diagnostics

### Performance Monitoring

Monitor these parameters during operation:
- Tracking accuracy and smoothness
- Servo response time and stability  
- Power consumption and battery life
- Communication link quality
- Mechanical wear and maintenance needs

## Safety Considerations

### Critical Safety Parameters
- **PITCH_MIN/PITCH_MAX**: Prevent mechanical damage
- **YAW_RANGE**: Must not exceed hardware limits
- **Distance minimums**: Prevent close-range tracking issues
- **Slew rate limits**: Protect mechanical systems

### Regular Maintenance
- Verify parameter backups are current
- Check mechanical range limits periodically
- Monitor servo performance and wear
- Update firmware with parameter preservation

### Emergency Procedures
- Know how to enter STOP mode manually
- Understand RC override procedures
- Have parameter backup available
- Know factory reset procedure

This parameter reference provides comprehensive documentation for configuring and tuning the AntennaTracker system. Regular monitoring and proper parameter management ensure reliable operation and optimal tracking performance.