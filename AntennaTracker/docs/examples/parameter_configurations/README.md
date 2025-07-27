# AntennaTracker Parameter Configuration Examples

This comprehensive guide explains different AntennaTracker parameter configuration examples, hardware setup requirements, and servo type configurations for position, continuous rotation, and on/off servo systems.

## Overview

The ArduPilot AntennaTracker provides autonomous antenna pointing control for maintaining communication links with unmanned vehicles. Proper parameter configuration is essential for safe and accurate tracking operations across different hardware configurations and operational requirements.

This guide covers three primary servo control methods, each with specific parameter requirements and use cases:

- **Position Servos (Type 0)**: Standard RC servos with 180° travel range
- **On/Off Servos (Type 1)**: Binary control actuators with simple directional commands  
- **Continuous Rotation Servos (Type 2)**: 360° rotation capability for unlimited azimuth tracking

## Core System Parameters

### System Identification and Target Selection

**SYSID_TARGET** - Target Vehicle MAVLink System ID
- **Range**: 0-255
- **Default**: 0 (auto-detect)
- **Description**: Specifies which vehicle to track in multi-vehicle environments
- **Configuration**:
  - Set to 0 for single-vehicle operations (auto-detection)
  - Set to specific system ID (1-255) for multi-vehicle environments
  - Must match target vehicle's MAV_SYSID parameter exactly

```
# Single vehicle operation
SYSID_TARGET = 0

# Multi-vehicle environment - track vehicle with ID 1
SYSID_TARGET = 1
```

### Geographic Position Configuration

**START_LATITUDE** and **START_LONGITUDE** - Tracker Home Position
- **Units**: Decimal degrees (WGS84)
- **Precision**: 6 decimal places for sub-meter accuracy
- **Description**: Tracker's geographic location for bearing calculations

```
# Example: Tracker location in Canberra, Australia
START_LATITUDE = -35.363261
START_LONGITUDE = 149.165230
```

**Critical Requirements**:
- Must be set to actual tracker location with high accuracy
- Used for GPS-independent operation or during GPS acquisition
- Incorrect values cause systematic bearing errors proportional to position error

## Servo Configuration Types

### Type 0: Position Servo Configuration

Position servos provide precise angular control within a limited range, typically 180°. This is the most common configuration for antenna trackers using standard RC servos.

#### Key Parameters

**SERVO_PITCH_TYPE** = 0 and **SERVO_YAW_TYPE** = 0

**Motion Control Parameters**:
```
YAW_SLEW_TIME = 2.0      # Time for full yaw range movement (seconds)
PITCH_SLEW_TIME = 2.0    # Time for full pitch range movement (seconds)
MIN_REVERSE_TIME = 1.0   # Minimum time for yaw direction reversal (seconds)
```

**Mechanical Limits**:
```
YAW_RANGE = 360          # Total yaw movement range (degrees)
PITCH_MIN = -10          # Minimum pitch angle (degrees below horizon)
PITCH_MAX = 90           # Maximum pitch angle (degrees above horizon)
```

**Servo Trim Adjustments**:
```
YAW_TRIM = 0.0          # Yaw servo neutral position offset (degrees)
PITCH_TRIM = 0.0        # Pitch servo neutral position offset (degrees)
```

#### PID Controller Tuning

Position servos use PID controllers for precise positioning:

**Pitch PID (PITCH2SRV_)**:
```
PITCH2SRV_P = 0.2       # Proportional gain
PITCH2SRV_I = 0.0       # Integral gain (start with 0)
PITCH2SRV_D = 0.05      # Derivative gain
PITCH2SRV_IMAX = 0.02   # Integral windup protection
PITCH2SRV_FLTD = 4000   # Derivative filter frequency (Hz)
```

**Yaw PID (YAW2SRV_)**:
```
YAW2SRV_P = 0.2         # Proportional gain
YAW2SRV_I = 0.0         # Integral gain (start with 0)
YAW2SRV_D = 0.05        # Derivative gain  
YAW2SRV_IMAX = 0.02     # Integral windup protection
YAW2SRV_FLTD = 4000     # Derivative filter frequency (Hz)
```

#### Hardware Requirements

- **Servos**: Standard analog or digital RC servos (e.g., Hitec HS-645MG)
- **Torque**: Sufficient to handle antenna wind loading
- **Speed**: 0.15-0.20 sec/60° travel time recommended
- **Control**: Standard PWM (1000-2000µs pulse width)
- **Power**: External 5V/6V supply for adequate torque

#### Tuning Guidelines

1. **Start Conservative**: Begin with default PID values
2. **Increase P Gain**: Gradually increase until slight oscillation appears
3. **Reduce P Gain**: Back off by 20% for stability margin
4. **Add D Gain**: Small amount (0.01-0.1) to improve damping
5. **Add I Gain**: Only if steady-state errors exist (0.01-0.1)
6. **Enable Filtering**: Use FLTD if noise or vibration present

### Type 1: On/Off Servo Configuration

On/off servos provide simple binary control for systems that cannot achieve precise positioning but can move at controlled rates in either direction.

#### Key Parameters

**SERVO_PITCH_TYPE** = 1 and **SERVO_YAW_TYPE** = 1

**Rate Control Parameters**:
```
ONOFF_YAW_RATE = 9.0     # Yaw movement rate (degrees/second)
ONOFF_PITCH_RATE = 1.0   # Pitch movement rate (degrees/second)
ONOFF_YAW_MINT = 0.1     # Minimum yaw movement time (seconds)
ONOFF_PITCH_MINT = 0.1   # Minimum pitch movement time (seconds)
```

#### Hardware Requirements

- **Actuators**: Linear actuators, motor controllers, or relay-driven systems
- **Control**: Binary on/off control signals
- **Feedback**: External position sensing recommended
- **Power**: Appropriate for actuator specifications

#### Configuration Guidelines

**Rate Selection**:
- **Yaw Rate**: Typically 5-15°/s depending on actuator speed
- **Pitch Rate**: Usually slower than yaw (1-5°/s) due to gravity loading
- **Minimum Times**: Prevent rapid switching that could damage actuators

**Safety Considerations**:
- No position feedback may result in overshoot
- Mechanical stops required to prevent damage
- Manual override capability recommended

### Type 2: Continuous Rotation Configuration

Continuous rotation servos enable unlimited azimuth movement, ideal for applications requiring full 360° tracking without mechanical limits.

#### Key Parameters

**SERVO_PITCH_TYPE** = 0 (position) and **SERVO_YAW_TYPE** = 2 (continuous)

```
YAW_RANGE = 360          # Full rotation capability
YAW_SLEW_TIME = 2.0      # Rate limiting for smooth movement
```

#### Hardware Requirements

- **Yaw Servo**: Continuous rotation servo or stepper motor system
- **Pitch Servo**: Standard position servo for elevation control
- **Slip Rings**: For continuous cable rotation (power, data, RF)
- **Mechanical**: Bearing systems for smooth rotation

#### Special Considerations

**Cable Management**:
- Slip rings essential for continuous operation
- RF rotary joints for antenna signal path
- Power slip rings for servo and electronics

**Control System**:
- PID control still applicable for smooth positioning
- Rate limiting prevents rapid acceleration
- Position wrapping handled automatically

## Advanced Configuration

### Startup and Initialization

**STARTUP_DELAY** - Servo Initialization Delay
- **Range**: 0-10 seconds
- **Default**: 0 seconds
- **Purpose**: Hold servos at trim position during system initialization

```
STARTUP_DELAY = 2.0      # Allow 2 seconds for servo initialization
```

**Use Cases**:
- Digital servos requiring initialization time
- Heavy antenna systems needing stabilization
- Power supply stabilization requirements

### System Monitoring

**LOG_BITMASK** - Data Logging Configuration
```
LOG_BITMASK = 830        # Standard logging (GPS, Attitude, Motors)
LOG_BITMASK = 65535      # Comprehensive logging (all data streams)
```

### Communication Settings

**MAVLINK_UPDATE_RATE** - Telemetry Frequency
```
MAVLINK_UPDATE_RATE = 10  # 10Hz telemetry rate (standard)
MAVLINK_UPDATE_RATE = 4   # 4Hz for low-bandwidth links
```

## Hardware Setup Requirements

### Position Servo Hardware

**Required Components**:
- Flight controller (Pixhawk, CubeOrange, etc.)
- 2x Standard RC servos (yaw and pitch)
- External 5V/6V power supply (2-5A capacity)
- RC receiver (optional for manual control)
- GPS module with compass
- Telemetry radio (900MHz or 2.4GHz)

**Wiring Connections**:
```
Servo Channel 1 (Yaw):   RC Output 1
Servo Channel 2 (Pitch): RC Output 2
Power: External 5V supply to servo rail
GPS: Serial port 3 or 4
Telemetry: Serial port 1 or 2
```

### Continuous Rotation Hardware

**Additional Requirements**:
- Slip ring assembly (power, data, RF)
- Bearing system for smooth rotation
- Continuous rotation servo or stepper motor
- Position feedback system (optional encoder)

### Safety Systems

**Mechanical Limits**:
- Physical stops to prevent over-travel
- Emergency stop switches accessible to operators
- Manual override capability for emergency positioning

**Electrical Protection**:
- Fuses on servo power supply
- Current limiting to prevent servo damage
- Voltage monitoring for low-battery warnings

## Troubleshooting Common Issues

### Servo Oscillation

**Symptoms**: Rapid back-and-forth movement around target position

**Solutions**:
1. Reduce P gain in PID controller
2. Increase D gain for better damping
3. Enable derivative filtering (reduce FLTD value)
4. Check for mechanical backlash
5. Verify servo control signals are clean

### Poor Tracking Accuracy

**Symptoms**: Antenna not pointing at target vehicle

**Solutions**:
1. Verify START_LATITUDE and START_LONGITUDE accuracy
2. Perform compass calibration and declination setting
3. Check SYSID_TARGET matches vehicle system ID
4. Adjust trim values (YAW_TRIM, PITCH_TRIM)
5. Validate servo direction (may need reversal)

### Servo Chatter/Noise

**Symptoms**: Continuous small movements when stationary

**Solutions**:
1. Increase servo slew time limits
2. Add mechanical damping to antenna system
3. Implement servo deadband in ground station
4. Check power supply stability and filtering
5. Verify vibration isolation of flight controller

### Communication Issues

**Symptoms**: No telemetry or intermittent connection

**Solutions**:
1. Check serial port configuration and baud rates
2. Verify telemetry radio pairing and frequency
3. Confirm MAVLink system ID settings
4. Test with direct USB connection first
5. Check antenna polarization and orientation

## Example Parameter Files

### Basic Position Servo Configuration
```ini
# position_servo_example.parm
SYSID_TARGET = 1
START_LATITUDE = -35.363261
START_LONGITUDE = 149.165230
SERVO_PITCH_TYPE = 0
SERVO_YAW_TYPE = 0
YAW_SLEW_TIME = 2.0
PITCH_SLEW_TIME = 2.0
YAW_RANGE = 360
PITCH_MIN = -10
PITCH_MAX = 90
PITCH2SRV_P = 0.2
YAW2SRV_P = 0.2
LOG_BITMASK = 830
```

### On/Off Servo Configuration
```ini
# on_off_servo_example.parm
SYSID_TARGET = 1
START_LATITUDE = -35.363261
START_LONGITUDE = 149.165230
SERVO_PITCH_TYPE = 1
SERVO_YAW_TYPE = 1
ONOFF_YAW_RATE = 9.0
ONOFF_PITCH_RATE = 1.0
ONOFF_YAW_MINT = 0.1
ONOFF_PITCH_MINT = 0.1
STARTUP_DELAY = 1.0
LOG_BITMASK = 830
```

### Continuous Rotation Configuration
```ini
# continuous_rotation_example.parm
SYSID_TARGET = 1
START_LATITUDE = -35.363261
START_LONGITUDE = 149.165230
SERVO_PITCH_TYPE = 0
SERVO_YAW_TYPE = 2
YAW_RANGE = 360
YAW_SLEW_TIME = 3.0
PITCH_SLEW_TIME = 2.0
PITCH_MIN = -10
PITCH_MAX = 90
PITCH2SRV_P = 0.2
YAW2SRV_P = 0.15
STARTUP_DELAY = 2.0
LOG_BITMASK = 830
```

## Safety Considerations

### Parameter Validation

**Critical Parameters**:
- Always verify geographic coordinates before operation
- Test servo movement limits in safe environment
- Confirm PID gains don't cause oscillation
- Validate mechanical limits prevent collision

### Operational Safety

**Pre-Flight Checks**:
1. Verify antenna can move freely through full range
2. Check power supply voltage and current capacity
3. Test manual override functionality
4. Confirm communication link with target vehicle
5. Validate emergency stop procedures

### Mechanical Protection

**Installation Requirements**:
- Adequate clearance for full antenna movement
- Secure mounting preventing vibration or flexing
- Weather protection for outdoor installations
- Cable management preventing binding or damage

## Integration with Ground Control Stations

### Mission Planner Setup

1. **Connection**: Connect via USB or telemetry radio
2. **Parameter Loading**: Use parameter file loading feature
3. **Calibration**: Complete compass and accelerometer calibration
4. **Testing**: Use servo test function to verify movement
5. **Monitoring**: Enable real-time parameter monitoring

### MAVProxy Integration

```bash
# Load parameter file
param load position_servo_example.parm

# Start tracking module
module load tracker

# Configure tracker port
tracker set port /dev/ttyUSB0
tracker set baudrate 57600

# Start tracking
tracker start
```

## Performance Optimization

### Tracking Accuracy

- Use high-accuracy GPS coordinates for tracker position
- Perform regular compass calibration (monthly recommended)
- Implement vibration isolation for flight controller
- Use quality servo systems with minimal backlash

### Response Time

- Optimize PID controller gains for specific antenna load
- Use appropriate servo slew rates for tracking requirements
- Enable real-time telemetry for responsive tracking
- Consider predictive tracking algorithms for fast targets

## Related Documentation

- [AntennaTracker User Guide](../../../AntennaTracker.txt) - Complete setup and operation guide
- [Parameter Reference](../../parameter_reference.md) - Comprehensive parameter documentation
- [Hardware Integration](../../integration_guide.md) - Hardware setup and installation
- [Testing Procedures](../../testing_procedures.md) - Validation and verification methods

## Support and Community

For additional support and community discussions:
- [ArduPilot Forum](https://discuss.ardupilot.org/) - Community support and discussions
- [ArduPilot Documentation](https://ardupilot.org/antennatracker/) - Official documentation
- [GitHub Issues](https://github.com/ArduPilot/ardupilot/issues) - Bug reports and feature requests

---

**Source Code References**:
- Parameters definition: `AntennaTracker/Parameters.h:46-958`
- Parameter implementation: `AntennaTracker/Parameters.cpp:108-600`
- Configuration defaults: `AntennaTracker/config.h:1-82`
- System constants: `AntennaTracker/defines.h:1-100+`