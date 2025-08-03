# AntennaTracker Hardware Setup and Wiring Guide

## Overview

This comprehensive guide covers hardware setup and wiring procedures for AntennaTracker systems, including servo connections, power requirements, GPS mounting, and compass calibration procedures for different tracker configurations. The AntennaTracker module provides precise antenna pointing control for maintaining communication links with vehicles during flight operations.

**Source References:**
- `AntennaTracker/config.h` - RC channel definitions and default configurations
- `AntennaTracker/defines.h` - Servo type enumerations and system constants  
- `AntennaTracker/servos.cpp` - Servo control implementation and calibration procedures

## RC Channel Assignments

### Standard Channel Configuration

The AntennaTracker uses a standardized RC channel mapping defined in `config.h`:

| Function | Channel | Default Assignment | Description |
|----------|---------|-------------------|-------------|
| **Yaw Control** | CH_1 | RC Channel 1 | Azimuth/bearing control (-180° to +180°) |
| **Pitch Control** | CH_2 | RC Channel 2 | Elevation/pitch control (-90° to +90°) |

```cpp
// From AntennaTracker/config.h
#ifndef CH_YAW
 # define CH_YAW        CH_1    // RC input/output for yaw on channel 1
#endif
#ifndef CH_PITCH
 # define CH_PITCH      CH_2    // RC input/output for pitch on channel 2
#endif
```

### Default Mechanical Ranges

```cpp
// Default range configurations from config.h
#ifndef YAW_RANGE_DEFAULT
 # define YAW_RANGE_DEFAULT 360  // Full 360-degree rotation
#endif
#ifndef PITCH_MIN_DEFAULT
 # define PITCH_MIN_DEFAULT -90  // -90 degrees (pointing down)
#endif
#ifndef PITCH_MAX_DEFAULT
 # define PITCH_MAX_DEFAULT 90   // +90 degrees (pointing up)
#endif
```

## Servo Types and Wiring Configurations

### Servo Type Overview

The AntennaTracker supports three distinct servo control modes defined in `defines.h`:

```cpp
enum ServoType {
    SERVO_TYPE_POSITION=0,  // Standard position servos (most common)
    SERVO_TYPE_ONOFF=1,     // Binary on/off movement servos
    SERVO_TYPE_CR=2         // Continuous rotation servos
};
```

### 1. Position Servos (SERVO_TYPE_POSITION = 0)

**Description:** Standard servo control with direct angle positioning
**Best For:** Most antenna tracker installations with standard pan-tilt mechanisms

#### Wiring Diagram - Position Servos

```
Flight Controller          Servo Connections
┌─────────────────┐       ┌──────────────────┐
│                 │       │   Yaw Servo      │
│  RC1 (Yaw)     ├───────┤ Signal (White)   │
│  5V Power      ├───────┤ Power (Red)      │
│  Ground        ├───────┤ Ground (Black)   │
│                 │       └──────────────────┘
│  RC2 (Pitch)   ├───────┐ ┌──────────────────┐
│  5V Power      ├───────┼─┤   Pitch Servo    │
│  Ground        ├───────┼─┤ Signal (White)   │
└─────────────────┘       │ │ Power (Red)      │
                          │ │ Ground (Black)   │
                          └─┘ └──────────────────┘

External 5V Power Supply (Recommended for large servos)
┌─────────────────┐
│   5V Regulator  │
│   (5A minimum)  ├──── To Servo Power Rails
│                 │
│   12V Input     ├──── From Main Battery
└─────────────────┘
```

#### Position Servo Configuration

```cpp
// From servos.cpp - Position servo calibration example
// RC2_REV = -1 (reverse pitch servo for upward pointing)
// RC2_MAX = 2540 (maximum PWM for +90 degrees)  
// RC2_MIN = 640  (minimum PWM for -90 degrees)
//
// PID Tuning Parameters:
// PITCH2SRV_P      0.100000
// PITCH2SRV_I      0.020000  
// PITCH2SRV_D      0.000000
// PITCH2SRV_IMAX   4000.000000
```

**Key Parameters:**
- `RC1_MIN/MAX`: Yaw servo PWM range (typically 600-2400 µs)
- `RC2_MIN/MAX`: Pitch servo PWM range (typically 600-2400 µs)
- `RC1_REV/RC2_REV`: Servo direction reversal (-1 or 1)
- `PITCH2SRV_*`: PID controller gains for pitch axis
- `YAW2SRV_*`: PID controller gains for yaw axis

### 2. On/Off Servos (SERVO_TYPE_ONOFF = 1)

**Description:** Binary servo control with full-range movement or stop
**Best For:** Simple tracking systems with bang-bang control

#### Wiring Diagram - On/Off Servos

```
Flight Controller          Servo Connections
┌─────────────────┐       ┌──────────────────┐
│                 │       │   Yaw Servo      │
│  RC1 (Yaw)     ├───────┤ Signal (White)   │
│  5V Power      ├───────┤ Power (Red)      │
│  Ground        ├───────┤ Ground (Black)   │
│                 │       └──────────────────┘
└─────────────────┘       
                          Note: On/Off servos move
                          to full extent or stop
```

#### On/Off Servo Configuration

**Key Parameters:**
- `ONOFF_YAW_RATE`: Yaw movement rate (degrees/second)
- `ONOFF_YAW_MINTIME`: Minimum movement time (seconds)
- `ONOFF_PITCH_RATE`: Pitch movement rate (degrees/second)  
- `ONOFF_PITCH_MINTIME`: Minimum movement time (seconds)

```cpp
// From servos.cpp - On/Off servo logic
float acceptable_error = g.onoff_pitch_rate * g.onoff_pitch_mintime;
if (fabsf(nav_status.angle_error_pitch) < acceptable_error) {
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 0);
} else if ((nav_status.angle_error_pitch > 0) && (pitch*100>pitch_min_cd)) {
    // Move servo to maximum position
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, -9000);
}
```

### 3. Continuous Rotation Servos (SERVO_TYPE_CR = 2)

**Description:** Continuous rotation with speed control
**Best For:** 360-degree rotation systems without mechanical limits

#### Wiring Diagram - Continuous Rotation Servos

```
Flight Controller          CR Servo Connections  
┌─────────────────┐       ┌──────────────────┐
│                 │       │   Yaw CR Servo   │
│  RC1 (Yaw)     ├───────┤ Signal (White)   │
│  5V Power      ├───────┤ Power (Red)      │
│  Ground        ├───────┤ Ground (Black)   │
│                 │       └──────────────────┘
│                 │       
│  RC2 (Pitch)   ├───────┐ ┌──────────────────┐
│  5V Power      ├───────┼─┤  Pitch CR Servo  │
│  Ground        ├───────┼─┤ Signal (White)   │
└─────────────────┘       │ │ Power (Red)      │
                          │ │ Ground (Black)   │
                          └─┘ └──────────────────┘

Note: CR servos rotate continuously
Speed/direction controlled by PWM
```

#### Continuous Rotation Configuration

```cpp
// From servos.cpp - CR servo implementation
void Tracker::update_pitch_cr_servo(float pitch)
{
    const float pitch_out = constrain_float(
        g.pidPitch2Srv.update_error(nav_status.angle_error_pitch, G_Dt), 
        -(-g.pitch_min+g.pitch_max) * 100/2, 
        (-g.pitch_min+g.pitch_max) * 100/2
    );
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, pitch_out);
}
```

## Power Supply Requirements

### Power System Architecture

```
Main Battery (12V)
     │
     ├─── Flight Controller (5V via internal regulator)
     │
     └─── External 5V Regulator ──── Servo Power Rails
                (5A minimum)              │
                                          ├─── Yaw Servo
                                          └─── Pitch Servo
```

### Power Requirements by Servo Type

| Servo Type | Voltage | Current Draw | Recommended Supply |
|------------|---------|--------------|-------------------|
| **Standard Position** | 5V | 1-2A per servo | 5V/5A regulator |
| **High-Torque Position** | 5V-6V | 2-4A per servo | 6V/8A regulator |
| **Continuous Rotation** | 5V | 1-3A per servo | 5V/6A regulator |
| **Digital Servos** | 6V-7.4V | 2-6A per servo | 7.4V/10A regulator |

### Power Wiring Safety

**⚠️ CRITICAL SAFETY NOTES:**
- **Never power high-torque servos from flight controller 5V rail**
- **Use external regulated power supply for servo power rails**
- **Ensure adequate current capacity for peak servo loads**
- **Include fuse protection in servo power circuits**

```
Power Distribution Example:
┌─────────────────────────────────────────────────────────────┐
│                    Main Power Distribution                   │
├─────────────────────────────────────────────────────────────┤
│  12V Battery ─── Main Switch ─── Power Distribution Board   │
│      │                                      │               │
│      │                                      ├─ FC Power      │
│      │                                      │                │
│      └─── 5V Regulator ──── Servo Power ───┼─ Yaw Servo     │
│           (with fuse)           Rails       │                │
│                                             └─ Pitch Servo   │
└─────────────────────────────────────────────────────────────┘
```

## GPS Module Integration

### GPS Mounting Requirements

#### Optimal GPS Placement

1. **Location Selection:**
   - Mount GPS module with clear sky view (360° horizon visibility)
   - Minimum 20cm separation from RF transmitters and power electronics
   - Avoid mounting near metal structures that can cause reflections
   - Ensure GPS antenna is level when tracker is in home position

2. **Mechanical Mounting:**
   - Use vibration damping mounting (foam pad or rubber isolation)
   - Secure GPS module to prevent movement during antenna tracking
   - Orient GPS module arrow toward magnetic north for best performance
   - Provide weather protection for outdoor installations

#### GPS Wiring Configuration

```
Flight Controller          GPS Module
┌─────────────────┐       ┌──────────────────┐
│                 │       │    GPS Module    │
│  UART GPS Port ├───────┤ TX (Data Out)    │
│  (typically    ├───────┤ RX (Data In)     │
│   SERIAL3)     │       │                  │
│  5V Power      ├───────┤ VCC (Power)      │
│  Ground        ├───────┤ GND (Ground)     │
└─────────────────┘       └──────────────────┘

GPS Configuration Parameters:
- GPS_TYPE = 1 (AUTO detect)
- GPS_AUTO_SWITCH = 1 (Enable GPS switching)
- GPS_BLEND_MASK = 5 (Use GPS for horizontal and vertical)
```

### GPS Accuracy Requirements

| GPS Type | Horizontal Accuracy | Vertical Accuracy | Tracking Quality |
|----------|-------------------|-------------------|------------------|
| **Standard GPS** | 2-5 meters | 5-10 meters | Basic tracking |
| **DGPS/WAAS** | 1-3 meters | 2-5 meters | Good tracking |
| **RTK GPS** | 2-10 cm | 5-20 cm | Precision tracking |

### RTK GPS Integration (Optional)

For high-precision tracking applications:

```
RTK Base Station ──── Radio Link ──── RTK Rover (on tracker)
     │                                        │
     └── Survey-grade GPS                     └── Flight Controller
         Position                                   │
                                                   └── Antenna Tracker
```

## Compass Integration and Calibration

### Compass Hardware Requirements

#### Compass Mounting Guidelines

1. **Physical Placement:**
   - Mount compass sensor minimum 10cm from power wires
   - Avoid mounting near magnetic materials (steel, ferrite cores)
   - Orient compass with X-axis pointing forward (nose direction)
   - Ensure compass is rigidly mounted to tracker frame

2. **Electromagnetic Interference (EMI) Considerations:**
   - Separate compass from servo power lines by minimum 15cm
   - Use twisted pair wiring for compass connections
   - Add ferrite cores on servo power cables if interference occurs
   - Consider external compass module for high-interference environments

#### Compass Wiring

```
Flight Controller          Compass Module
┌─────────────────┐       ┌──────────────────┐
│                 │       │  External Compass │
│  I2C Port      ├───────┤ SDA (Data)       │
│  (SCL/SDA)     ├───────┤ SCL (Clock)      │
│  5V Power      ├───────┤ VCC (Power)      │
│  Ground        ├───────┤ GND (Ground)     │
└─────────────────┘       └──────────────────┘

I2C Configuration:
- I2C speed: 400kHz (standard)
- Pull-up resistors: 4.7kΩ (usually internal)
- Cable length: Maximum 30cm for reliable operation
```

### Compass Calibration Procedures

#### Pre-Calibration Setup

**Equipment Required:**
- Ground Control Station (Mission Planner recommended)
- Calibrated space away from metal objects
- 3-meter radius clear area for calibration rotation

#### Calibration Procedure

**Step 1: Initial Parameter Setup**
```
# Set compass parameters before calibration
COMPASS_LEARN = 0        # Disable in-flight learning during calibration
COMPASS_AUTODEC = 1      # Auto-update magnetic declination  
COMPASS_USE = 1          # Enable primary compass
COMPASS_ORIENT = 0       # Set orientation (0=normal, adjust if needed)
```

**Step 2: Outdoor Compass Calibration**

1. **Connect to Mission Planner:**
   - Establish MAVLink connection to tracker
   - Navigate to Initial Setup > Mandatory Hardware > Compass

2. **Live Calibration Process:**
   - Select "Start" for Live Calibration
   - **Slowly rotate tracker through all orientations:**
     - Roll left/right (±90 degrees)
     - Pitch up/down (±90 degrees)  
     - Yaw full 360 degrees
   - **Perform figure-8 motions in all three axes**
   - Continue until progress bars reach 100%

3. **Calibration Validation:**
   - Verify offsets are reasonable (typically <500 for each axis)
   - Check interference levels are acceptable (<30%)
   - Test compass heading accuracy against known reference

**Step 3: Fine-Tuning Parameters**

```cpp
// Compass configuration from AntennaTracker implementation
COMPASS_OFS_X = [value]    # X-axis offset (from calibration)
COMPASS_OFS_Y = [value]    # Y-axis offset (from calibration)  
COMPASS_OFS_Z = [value]    # Z-axis offset (from calibration)
COMPASS_DIA_X = [value]    # X-axis scale factor
COMPASS_DIA_Y = [value]    # Y-axis scale factor
COMPASS_DIA_Z = [value]    # Z-axis scale factor
```

#### Compass Interference Troubleshooting

**Common Sources of Interference:**

| Source | Effect | Solution |
|--------|--------|----------|
| **Servo Power Wires** | Heading drift during movement | Separate power/signal wiring |
| **Metal Antenna Structure** | Consistent heading offset | Recalibrate in final position |
| **RF Transmitters** | Intermittent heading jumps | Increase separation distance |
| **Power Supply Switching** | Heading noise | Add filtering capacitors |

**Interference Detection:**
- Monitor compass heading stability during servo movement
- Check for systematic errors when pointing different directions
- Verify heading accuracy against GPS course over ground

### Accelerometer Leveling

The accelerometer must be properly leveled for accurate pitch calculations.

#### Leveling Procedure (MAVProxy Method)

**Equipment Required:**
- MAVProxy ground station software
- Level surface for tracker mounting
- Digital level or smartphone level app

**Step-by-Step Leveling:**

1. **Setup MAVProxy Connection:**
```bash
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600
```

2. **Place Tracker on Level Surface:**
   - Use precision level to ensure tracker base is perfectly horizontal
   - Verify antenna can move freely without obstruction
   - Allow 2-3 minutes for IMU to stabilize

3. **Perform Leveling Calibration:**
```
# In MAVProxy command line
disarm                    # Ensure tracker is disarmed
level                     # Execute leveling command
# Wait for "Calibration successful" message
arm throttle              # Re-arm after successful calibration
```

4. **Verify Leveling Accuracy:**
   - Check AHRS pitch reading shows 0° when level
   - Verify pitch accuracy with known angle references
   - Test tracking accuracy with stationary target

## Safety Considerations

### Mechanical Safety

#### Servo Power and Torque Management

**⚠️ CRITICAL SAFETY WARNINGS:**

1. **Mechanical Limit Enforcement:**
   - **NEVER exceed mechanical range limits in parameters**
   - **Set software limits 5-10 degrees inside physical limits**
   - **Test servo movement manually before powered operation**

2. **Emergency Stop Procedures:**
   - **Install physical emergency stop switch**
   - **Configure servo disarm procedures**
   - **Ensure manual antenna positioning capability**

#### Parameter Safety Limits

```cpp
// Safety limit examples from servos.cpp
// Pitch limits with safety margin
PITCH_MIN = -85           # Software limit (vs -90 mechanical)
PITCH_MAX = 85            # Software limit (vs +90 mechanical)

// Yaw range with mechanical protection  
YAW_RANGE = 350           # Software limit (vs 360 mechanical)

// Servo rate limiting for safety
PITCH2SRV_IMAX = 4000     # Prevent excessive integral windup
YAW2SRV_IMAX = 4000       # Limit maximum correction
```

### Electrical Safety

#### Power System Protection

1. **Overcurrent Protection:**
   - **Install appropriately rated fuses in servo power circuits**
   - **Use circuit breakers for high-current applications**
   - **Monitor servo current draw during operation**

2. **Voltage Protection:**
   - **Verify servo voltage ratings before connection**
   - **Use regulated power supplies with voltage monitoring**
   - **Implement undervoltage protection for servo power**

3. **Grounding and EMI:**
   - **Establish single-point grounding for all systems**
   - **Use shielded cables in high-EMI environments**
   - **Separate power and signal wiring where possible**

## Troubleshooting Common Hardware Issues

### Servo Control Problems

#### Servo Oscillation/Flapping

**Symptoms:** Servo continuously moves back and forth
**Causes:** 
- PID gains too high
- Mechanical backlash or binding
- Insufficient power supply current

**Solutions:**
1. **Reduce PID gains:**
```
PITCH2SRV_P = 0.05        # Reduce from default 0.1
YAW2SRV_P = 0.05          # Reduce from default 0.1
PITCH2SRV_D = 0.0         # Set derivative to zero initially
YAW2SRV_D = 0.0           # Set derivative to zero initially
```

2. **Check mechanical system:**
   - Lubricate pivot points
   - Tighten loose mechanical connections
   - Verify smooth servo movement without binding

3. **Verify power supply:**
   - Check servo power supply current capacity
   - Monitor voltage under load
   - Add filter capacitors if voltage ripple present

#### Servo Not Responding

**Symptoms:** No servo movement despite command signals
**Diagnostic Steps:**
1. **Verify wiring connections**
2. **Check servo power supply voltage and current**
3. **Test servo with known good controller**
4. **Verify PWM signal presence with oscilloscope**

**Parameter Checks:**
```
# Verify servo output configuration
SERVO1_FUNCTION = 7       # Yaw servo function
SERVO2_FUNCTION = 8       # Pitch servo function
RC1_MIN = 1000           # Minimum PWM value
RC1_MAX = 2000           # Maximum PWM value
```

### GPS and Navigation Issues

#### Poor GPS Performance

**Symptoms:** Erratic tracking, poor position accuracy
**Diagnostic Checks:**
1. **Verify GPS antenna placement and sky view**
2. **Check for RF interference sources**
3. **Monitor GPS satellite count and signal strength**
4. **Verify GPS module firmware version**

**Parameter Adjustments:**
```
GPS_HDOP_GOOD = 200       # Accept GPS with HDOP < 2.0
GPS_AUTO_SWITCH = 1       # Enable GPS switching
GPS_BLEND_MASK = 5        # Use GPS for position
```

#### Compass Heading Errors

**Symptoms:** Incorrect antenna pointing, heading drift
**Troubleshooting Steps:**
1. **Recalibrate compass in final installation location**
2. **Check for local magnetic interference**
3. **Verify compass orientation parameters**
4. **Test compass accuracy against known headings**

### Communication Problems

#### MAVLink Connection Issues

**Symptoms:** Intermittent telemetry, command failures
**Diagnostic Procedure:**
1. **Check serial connection parameters:**
```
SERIAL1_BAUD = 57600      # Match ground station baud rate
SERIAL1_PROTOCOL = 1      # MAVLink protocol
```

2. **Verify radio link quality:**
   - Check RSSI levels
   - Test range and interference
   - Verify antenna connections

3. **Monitor MAVLink message flow:**
   - Use MAVProxy for message debugging
   - Check for lost heartbeat messages
   - Verify command acknowledgments

## Hardware Configuration Examples

### Basic Position Servo Setup

**Hardware:**
- Pixhawk flight controller
- Standard analog servos (e.g., HS-645MG)
- External 5V power supply
- GPS module with compass

**Parameter Configuration:**
```
# Servo type configuration
SERVO_YAW_TYPE = 0        # Position servo for yaw
SERVO_PITCH_TYPE = 0      # Position servo for pitch

# RC channel mapping  
RC1_FUNCTION = 7          # Yaw servo output
RC2_FUNCTION = 8          # Pitch servo output

# Mechanical limits
PITCH_MIN = -85           # Minimum pitch angle
PITCH_MAX = 85            # Maximum pitch angle  
YAW_RANGE = 360           # Full rotation capability

# PID tuning (starting values)
PITCH2SRV_P = 0.1
PITCH2SRV_I = 0.02
YAW2SRV_P = 0.1
YAW2SRV_I = 0.02
```

### High-Precision RTK Setup

**Hardware:**
- Pixhawk with RTK GPS module
- High-torque digital servos
- Precision antenna mount
- RTK base station

**Configuration Highlights:**
```
# GPS configuration for RTK
GPS_TYPE = 17             # RTK GPS
GPS_TYPE2 = 0             # No secondary GPS
GPS_AUTO_SWITCH = 0       # Disable GPS switching for RTK

# Higher precision PID gains
PITCH2SRV_P = 0.15        # More aggressive for precision
YAW2SRV_P = 0.15          # Higher gain for accuracy
PITCH2SRV_D = 0.005       # Small derivative for smoothing
YAW2SRV_D = 0.005         # Derivative gain
```

## Maintenance and Long-Term Operation

### Periodic Maintenance Tasks

#### Monthly Checks
- **Verify servo operation and mechanical freedom**
- **Check GPS fix quality and satellite count**  
- **Test compass accuracy and recalibrate if needed**
- **Inspect wiring connections for corrosion or damage**
- **Verify power supply voltage and current capacity**

#### Quarterly Maintenance
- **Complete servo calibration verification**
- **GPS and compass recalibration**
- **Parameter backup and verification**
- **Mechanical lubrication and adjustment**
- **RF system performance testing**

### Performance Monitoring

#### Key Performance Metrics

| Metric | Target Value | Monitoring Method |
|--------|-------------|-------------------|
| **Tracking Accuracy** | <2 degrees RMS | Ground station telemetry |
| **Response Time** | <1 second | Manual target tracking |
| **GPS Accuracy** | <3 meters | GPS status messages |
| **Compass Heading** | ±5 degrees | Reference heading check |

## Related Documentation

For complete parameter configuration examples and usage scenarios, refer to:
- [Parameter Configurations README](README.md) - Overview of servo types and configuration examples
- [AntennaTracker System Overview](../../antenna_tracking_overview.md) - Complete system architecture
- [Calibration Procedures](../calibration_procedures.md) - Detailed calibration workflows
- [Troubleshooting Guide](../troubleshooting_guide.md) - Advanced problem resolution

---

**Document Status:** Created as part of ArduPilot documentation enhancement initiative
**Last Updated:** [Current Date]
**Source File References:** 
- `AntennaTracker/config.h` - RC channel assignments and default configurations
- `AntennaTracker/defines.h` - Servo type definitions and system constants
- `AntennaTracker/servos.cpp` - Servo control implementation and safety limits