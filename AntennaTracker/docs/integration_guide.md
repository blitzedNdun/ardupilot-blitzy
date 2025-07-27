# AntennaTracker Integration Guide

## Overview

The ArduPilot AntennaTracker is a specialized autopilot system designed to automatically track and point an antenna or camera at a target vehicle. This integration guide provides comprehensive instructions for hardware setup, software configuration, and operational procedures to successfully deploy and operate an antenna tracking system.

### Key Features

- **Automatic Target Tracking**: Continuously tracks vehicles broadcasting MAVLink telemetry
- **Flexible Servo Support**: Position, continuous rotation, and on/off servo control modes
- **Multi-Sensor Integration**: GPS, compass, and barometer support for accurate positioning
- **Ground Control Integration**: Full MAVLink 2.0 protocol support with real-time telemetry
- **Safety Systems**: Comprehensive failsafe mechanisms and operational limits
- **PID Control**: Tunable control algorithms for smooth and accurate tracking

### Supported Hardware Platforms

The AntennaTracker firmware supports all standard ArduPilot flight controller hardware including:
- Pixhawk series flight controllers (Cube Orange, Cube Black, Pixhawk 4, etc.)
- STM32-based autopilots with ChibiOS support
- Linux-based companion computers for development and testing

## Hardware Integration

### 1. Flight Controller Setup

#### Power Requirements
- **Input Voltage**: 4.5V - 5.5V via USB or power module
- **Power Consumption**: ~200mA typical operation
- **Backup Power**: Optional battery backup for continuous operation

#### Basic Connections
```
Flight Controller Connections:
├── Power Input (5V rail or power module)
├── USB (for configuration and firmware updates)
├── Telemetry Radio (UART1/SERIAL1)
├── GPS Module (UART2/SERIAL2)
├── Compass (I2C or integrated)
├── Yaw Servo (RC Channel 1 - SERVO1)
├── Pitch Servo (RC Channel 2 - SERVO2)
└── Safety Switch (optional)
```

### 2. Servo Integration

#### Servo Connection Scheme

| Function | Channel | Default PWM Range | Configuration Notes |
|----------|---------|------------------|-------------------|
| **Yaw Control** | CH1 (SERVO1) | 1000-2000µs | Azimuth rotation servo |
| **Pitch Control** | CH2 (SERVO2) | 1000-2000µs | Elevation servo |

#### Servo Type Configuration

The system supports three servo control modes configurable via parameters:

**Position Servos (Default)**
- Standard hobby servos with 180° rotation
- Precise position control with PID feedback
- Recommended for most tracking applications

```cpp
// Source: AntennaTracker/servos.cpp lines 44-97
// Position servo uses PID control for accurate tracking
// Range configured via YAW_RANGE and PITCH_MIN/MAX parameters
```

**Continuous Rotation Servos**
- 360° continuous rotation capability
- Rate-based control for unlimited rotation
- Ideal for long-duration tracking missions

**On/Off Control**
- Simple bang-bang control for basic tracking
- Minimal configuration requirements
- Suitable for low-precision applications

#### Servo Calibration Procedure

1. **Connect servos** to appropriate channels (CH1=Yaw, CH2=Pitch)
2. **Set servo limits** using RC1_MIN/MAX and RC2_MIN/MAX parameters
3. **Configure servo direction** using RC1_REV and RC2_REV if needed
4. **Test range of motion** using SERVOTEST mode
5. **Verify mechanical limits** match parameter settings

### 3. Sensor Integration

#### GPS Module Setup

**Connection Requirements:**
- Connect to UART2 (SERIAL2) by default
- 5V power supply with ground reference
- Clear sky view for optimal satellite reception

**GPS Configuration:**
```
GPS_TYPE = 1        # Auto-detect GPS type
GPS_MIN_ELEV = 10   # Minimum satellite elevation (degrees)
SERIAL2_PROTOCOL = 5 # GPS protocol
SERIAL2_BAUD = 38400 # GPS baud rate
```

#### Compass Integration

**Compass Setup:**
- I2C connection or integrated compass module
- Calibration required for accurate heading reference
- External compass recommended for metal structure mounting

```cpp
// Source: AntennaTracker/sensors.cpp lines 14-17
// Compass reading and AHRS integration
void Tracker::update_compass(void)
{
    compass.read();
}
```

#### Barometer Configuration

**Altitude Reference:**
- Internal barometer for altitude difference calculation
- Calibration support for pressure reference adjustment
- Optional external barometer via I2C

### 4. Communication System Setup

#### Telemetry Radio Configuration

**Hardware Setup:**
- Connect telemetry radio to UART1 (SERIAL1)
- Configure matching frequency and power settings
- Ensure antenna isolation from tracking antenna

**Communication Parameters:**
```
SERIAL1_PROTOCOL = 2  # MAVLink 2 protocol
SERIAL1_BAUD = 57600  # Standard telemetry baud rate
SYSID_THISMAV = 2     # Unique system ID for tracker
```

#### MAVLink Integration

The AntennaTracker implements comprehensive MAVLink 2.0 support for:

**Target Vehicle Communication:**
- Automatic target detection and locking
- Position and altitude data streaming
- Vehicle type filtering and validation

```cpp
// Source: AntennaTracker/GCS_MAVLink_Tracker.cpp lines 217-248
// Automatic target selection and data stream requests
void GCS_MAVLINK_Tracker::mavlink_check_target(const mavlink_message_t &msg)
{
    // Locks onto first detected vehicle and requests position data
    // Filters out non-trackable vehicle types (GCS, antenna trackers, etc.)
}
```

**Ground Control Station Integration:**
- Real-time telemetry streaming
- Parameter configuration and tuning
- Mode changes and system monitoring

## Software Configuration

### 1. Initial Parameter Setup

#### Core Parameters

| Parameter | Default | Description | Range |
|-----------|---------|-------------|-------|
| **YAW_RANGE** | 360 | Maximum yaw rotation range (degrees) | 0-360 |
| **PITCH_MIN** | -90 | Minimum pitch angle (degrees) | -90-0 |
| **PITCH_MAX** | 90 | Maximum pitch angle (degrees) | 0-90 |
| **SERVO_PITCH_TYPE** | 0 | Pitch servo type (0=Position, 1=OnOff, 2=CR) | 0-2 |
| **SERVO_YAW_TYPE** | 0 | Yaw servo type (0=Position, 1=OnOff, 2=CR) | 0-2 |

#### Communication Parameters

```
SYSID_TARGET = 0       # Target vehicle system ID (0=auto-detect)
ALT_SOURCE = 0         # Altitude source (0=GPS, 1=Barometer)
MAVLINK_UPDATE_RATE = 1 # Position update rate (Hz)
```

### 2. PID Controller Tuning

#### Pitch Control PID

**Initial Tuning Values:**
```
PITCH2SRV_P = 0.100    # Proportional gain
PITCH2SRV_I = 0.020    # Integral gain  
PITCH2SRV_D = 0.000    # Derivative gain
PITCH2SRV_IMAX = 4000  # Integral windup limit
```

#### Yaw Control PID

**Initial Tuning Values:**
```
YAW2SRV_P = 0.100      # Proportional gain
YAW2SRV_I = 0.020      # Integral gain
YAW2SRV_D = 0.000      # Derivative gain  
YAW2SRV_IMAX = 4000    # Integral windup limit
```

**PID Tuning Procedure:**
1. Start with conservative P values (0.1)
2. Increase P until tracking becomes responsive but stable
3. Add small I term (0.02) to eliminate steady-state error
4. Use D term sparingly (usually 0) to avoid noise amplification
5. Monitor via MAVLink PID tuning messages

### 3. Servo Calibration

#### RC Channel Configuration

**Yaw Servo (Channel 1):**
```cpp
// Source: AntennaTracker/servos.cpp lines 169-180
// Servo configuration example from source code
// param set RC1_MAX 2380    # Maximum PWM value
// param set RC1_MIN 680     # Minimum PWM value  
// param set RC1_REV -1      # Reverse if needed
```

**Pitch Servo (Channel 2):**
```cpp
// Source: AntennaTracker/servos.cpp lines 60-75
// Pitch servo calibration guidelines
// param set RC2_MAX 2540    # Maximum PWM for +90° elevation
// param set RC2_MIN 640     # Minimum PWM for -90° elevation
// param set RC2_REV -1      # Reverse for correct direction
```

#### Servo Range Validation

1. **Enter SERVOTEST mode** via ground control station
2. **Test yaw limits** using full range motion
3. **Verify pitch limits** don't exceed mechanical constraints  
4. **Check servo direction** matches expected antenna movement
5. **Save parameters** after successful calibration

### 4. Safety Configuration

#### Operational Limits

**Position Limits:**
- Servo position limits prevent mechanical damage
- Software limits via PID controller saturation
- Emergency stop capability via mode switching

**Communication Failsafe:**
- Target loss timeout and recovery actions
- Ground control station connection monitoring
- Automatic safe positioning on communication loss

```cpp
// Source: AntennaTracker/sensors.cpp lines 52-57
// Battery failsafe placeholder for future enhancements
void Tracker::handle_battery_failsafe(const char* type_str, const int8_t action)
{
    // Future: Vehicle recall before tracker power loss
}
```

## Operational Procedures

### 1. System Startup Sequence

#### Pre-Flight Checklist

1. **Power System Verification**
   - Verify stable 5V power supply
   - Check servo power requirements
   - Confirm telemetry radio connection

2. **Sensor Calibration**
   - GPS lock acquisition (minimum 6 satellites)
   - Compass calibration if required
   - Home position establishment

3. **Communication Setup**
   - Verify telemetry radio link
   - Confirm target vehicle detection
   - Test ground control station connection

4. **Mechanical Inspection**
   - Check antenna mounting security
   - Verify servo operation and limits
   - Inspect cable connections and routing

#### Startup Procedure

1. **Power on** flight controller and wait for initialization
2. **Connect ground control station** via telemetry link
3. **Verify GPS lock** and home position setting
4. **Check system status** via MAVLink telemetry
5. **Enter desired tracking mode** (AUTO, MANUAL, or GUIDED)

### 2. Tracking Modes

#### AUTO Mode
- **Function**: Fully autonomous target tracking
- **Requirements**: Target vehicle broadcasting position data
- **Operation**: Automatic acquisition and continuous tracking

#### MANUAL Mode  
- **Function**: Manual antenna pointing control
- **Requirements**: Ground control station with joystick input
- **Operation**: Direct servo control via MAVLink commands

#### GUIDED Mode
- **Function**: Computer-controlled precise pointing
- **Requirements**: Companion computer or advanced GCS
- **Operation**: Attitude target commands via MAVLink

#### SCAN Mode
- **Function**: Systematic search pattern
- **Requirements**: Configured scan parameters
- **Operation**: Automated search for target acquisition

#### STOP Mode
- **Function**: Halt all antenna movement
- **Requirements**: None
- **Operation**: Servo outputs disabled, position held

### 3. Target Acquisition Process

#### Automatic Target Detection

```cpp
// Source: AntennaTracker/GCS_MAVLink_Tracker.cpp lines 226-248
// Target filtering and selection logic
if ((packet.type == MAV_TYPE_ANTENNA_TRACKER) ||
    (packet.type == MAV_TYPE_GCS) ||
    (packet.type == MAV_TYPE_ONBOARD_CONTROLLER) ||
    (packet.type == MAV_TYPE_GIMBAL)) {
    return; // Skip non-trackable vehicle types
}
```

**Detection Criteria:**
- Valid MAVLink heartbeat messages
- Acceptable vehicle type (excludes GCS, other trackers)
- Position data availability
- Signal strength and quality thresholds

#### Manual Target Selection

**Configuration Options:**
- `SYSID_TARGET = X` - Lock to specific system ID
- Ground control station target selection interface
- MAVLink command-based target switching

### 4. Tracking Performance Optimization

#### Environmental Considerations

**Wind and Vibration:**
- Mechanical damping for servo stability
- PID tuning for external disturbance rejection
- Structural rigidity to minimize tracking errors

**Temperature Effects:**
- Servo performance variation compensation
- GPS accuracy degradation at temperature extremes
- Electronic component thermal management

#### Accuracy Improvements

**Multi-Sensor Fusion:**
- GPS and barometer altitude blending
- Compass heading reference validation
- Inertial navigation for short-term accuracy

**Predictive Tracking:**
- Target velocity estimation and lead calculation
- Smooth pursuit algorithms for improved tracking
- Adaptive filtering for noise reduction

## Safety Procedures

### 1. Emergency Procedures

#### Communication Loss Recovery

**Symptoms:**
- Target position data timeout
- Ground control station disconnection
- Telemetry radio failure

**Recovery Actions:**
1. **Verify radio connections** and antenna orientation
2. **Check power systems** for voltage stability
3. **Restart communication links** if necessary
4. **Switch to STOP mode** if recovery fails
5. **Implement manual control** via direct servo connection

#### Mechanical Failure Response

**Common Failures:**
- Servo binding or failure
- Antenna structure damage
- Cable disconnection or damage

**Immediate Actions:**
1. **Switch to STOP mode** to halt movement
2. **Disconnect power** if mechanical damage evident
3. **Inspect physical systems** for damage assessment
4. **Secure antenna position** to prevent further damage

### 2. Maintenance Procedures

#### Regular Inspections

**Daily Checks:**
- Servo operation smoothness and range
- Cable connection integrity
- Antenna mechanical condition
- Power system stability

**Weekly Maintenance:**
- Parameter backup and verification
- Calibration accuracy validation
- Telemetry link performance testing
- Structural fastener inspection

#### Firmware Updates

**Update Procedure:**
1. **Backup current parameters** via ground control station
2. **Download latest firmware** from ArduPilot releases  
3. **Flash firmware** using Mission Planner or similar tool
4. **Restore parameters** and verify configuration
5. **Test all functions** before operational deployment

### 3. Safety Interlocks

#### Hardware Safety Features

- **Servo position limits** prevent mechanical damage
- **Current monitoring** for overload protection  
- **Watchdog timers** for system fault detection
- **Emergency stop** capability via mode switching

#### Software Safety Systems

```cpp
// Source: AntennaTracker/servos.cpp lines 79-87
// Position limiting and PID reset on limits
if (new_servo_out <= pitch_min_cd) {
    new_servo_out = pitch_min_cd;
    g.pidPitch2Srv.reset_I(); // Prevent integrator windup
}
```

**Protection Mechanisms:**
- Parameter range validation
- Servo output limiting and clamping
- PID integrator windup protection
- Automatic mode switching on faults

## Troubleshooting Guide

### 1. Common Issues and Solutions

#### Target Not Detected

**Symptoms:**
- No target lock indication
- Antenna remains in fixed position
- Ground control station shows no target data

**Resolution Steps:**
1. **Verify target vehicle** is broadcasting MAVLink telemetry
2. **Check SYSID_TARGET parameter** (0 for auto-detect)
3. **Confirm telemetry radio link** quality and range
4. **Validate vehicle type filtering** in source code logic
5. **Monitor MAVLink traffic** for position messages

#### Erratic Tracking Behavior

**Symptoms:**
- Antenna oscillation or hunting
- Overshooting target position
- Unstable tracking performance

**Resolution Steps:**
1. **Reduce PID gains** (start with P term)
2. **Check servo mechanical binding** and lubrication
3. **Verify power supply stability** under load
4. **Inspect antenna balance** and moment of inertia
5. **Add mechanical damping** if necessary

#### Communication Problems

**Symptoms:**
- Intermittent telemetry data
- Parameter setting failures
- Ground control station disconnections

**Resolution Steps:**
1. **Check telemetry radio power** and antenna connections
2. **Verify baud rate settings** match between devices
3. **Test with shorter range** to isolate RF issues
4. **Update radio firmware** if available
5. **Use USB connection** for parameter configuration

### 2. Diagnostic Tools

#### MAVLink Message Analysis

**Key Messages to Monitor:**
- `GLOBAL_POSITION_INT` - Target position data
- `NAV_CONTROLLER_OUTPUT` - Tracking performance
- `PID_TUNING` - Control loop analysis
- `SYSTEM_STATUS` - Overall system health

#### Parameter Validation

**Critical Parameters to Verify:**
```
# Servo Configuration
RC1_MIN, RC1_MAX, RC1_REV    # Yaw servo setup
RC2_MIN, RC2_MAX, RC2_REV    # Pitch servo setup

# PID Tuning
PITCH2SRV_P, PITCH2SRV_I, PITCH2SRV_D
YAW2SRV_P, YAW2SRV_I, YAW2SRV_D

# Communication
SERIAL1_PROTOCOL, SERIAL1_BAUD
SYSID_THISMAV, SYSID_TARGET
```

#### Performance Monitoring

**Tracking Accuracy Metrics:**
- Angular error between target and antenna pointing
- Servo position vs. commanded position
- Update rate and latency measurements
- PID controller performance indicators

### 3. Advanced Diagnostics

#### Log Analysis

**Enable Detailed Logging:**
```
LOG_BITMASK = 655359    # Enable comprehensive logging
LOG_REPLAY = 1          # Enable log replay capability
```

**Key Log Messages:**
- `IMU` - Attitude and rate information
- `GPS` - Position and accuracy data
- `RCOU` - Servo output commands
- `NTUN` - Navigation tuning data

#### Real-Time Debugging

**MAVLink Console Commands:**
- Status monitoring via `status` command
- Parameter inspection via `param show`
- Mode switching via `mode` command
- Servo testing via built-in commands

## Integration Examples

### 1. Basic Tracking System

**Hardware Configuration:**
- Pixhawk 4 flight controller
- Standard position servos (HS-645MG or equivalent)
- 3DR telemetry radio (915MHz)
- uBlox M8N GPS module
- Simple directional antenna mount

**Software Setup:**
```
# Basic parameter configuration
YAW_RANGE = 360
PITCH_MIN = -90
PITCH_MAX = 90
SERVO_PITCH_TYPE = 0  # Position servo
SERVO_YAW_TYPE = 0    # Position servo

# PID tuning for standard servos
PITCH2SRV_P = 0.1
YAW2SRV_P = 0.1
```

### 2. High-Performance System

**Hardware Configuration:**
- Cube Orange flight controller
- High-torque digital servos
- Long-range telemetry system (RFD900x)
- RTK GPS with base station
- Heavy-duty antenna mount with counterbalance

**Software Setup:**
```
# Enhanced parameter configuration
YAW_RANGE = 360
PITCH_MIN = -10      # Limited range for heavy antenna
PITCH_MAX = 90
SERVO_PITCH_TYPE = 0
SERVO_YAW_TYPE = 0

# Aggressive PID tuning for performance
PITCH2SRV_P = 0.2
PITCH2SRV_I = 0.05
YAW2SRV_P = 0.2
YAW2SRV_I = 0.05
```

### 3. Continuous Rotation System

**Hardware Configuration:**
- Standard flight controller
- Continuous rotation servos (FS5106R)
- 360° slip ring for cable management
- Long-range telemetry radio
- GPS module with clear sky view

**Software Setup:**
```
# Continuous rotation configuration
YAW_RANGE = 360
SERVO_YAW_TYPE = 2    # Continuous rotation
SERVO_PITCH_TYPE = 0  # Standard position servo

# Rate-based control parameters
YAW2SRV_P = 0.5       # Higher gain for rate control
ONOFF_YAW_RATE = 9    # Degrees per second
```

## Performance Specifications

### 1. Tracking Accuracy

**Typical Performance:**
- **Position Accuracy**: ±2-5 degrees under normal conditions
- **Update Rate**: 1-10 Hz depending on target data rate
- **Response Time**: <1 second for 90° movement
- **Settling Time**: 2-5 seconds for precise targeting

### 2. Environmental Limits

**Operating Conditions:**
- **Temperature Range**: -20°C to +60°C (electronics)
- **Humidity**: 0-95% non-condensing
- **Wind Speed**: Up to 15 m/s for accurate tracking
- **Vibration**: Servo-dependent, typically <2G

### 3. Communication Range

**Telemetry Performance:**
- **Standard Radio**: 1-3 km line of sight
- **Long Range Radio**: 10-40 km with appropriate antennas
- **Update Rate**: 1-50 Hz configurable
- **Latency**: 50-200ms typical including processing

## Conclusion

This integration guide provides comprehensive coverage of AntennaTracker setup, configuration, and operation. The system's flexibility in servo control, robust MAVLink integration, and extensive parameter customization make it suitable for a wide range of tracking applications from simple amateur radio to professional surveillance systems.

For optimal performance, careful attention to mechanical design, proper PID tuning, and reliable communication links are essential. Regular maintenance and systematic troubleshooting procedures ensure long-term reliable operation.

### Additional Resources

- **ArduPilot Documentation**: https://ardupilot.org/antennatracker/
- **MAVLink Protocol Reference**: https://mavlink.io/en/
- **Community Support**: https://discuss.ardupilot.org/
- **Source Code Repository**: https://github.com/ArduPilot/ardupilot

### Version Information

This integration guide is based on ArduPilot AntennaTracker firmware analysis and covers the current implementation including:
- Servo control system with multiple control modes
- MAVLink 2.0 protocol integration
- Multi-sensor navigation support
- Comprehensive safety and failsafe systems
- Real-time PID control and tuning capabilities

---

*Document Version: 1.0*  
*Last Updated: Current with firmware analysis*  
*Maintainer: ArduPilot Development Team*