# Stationary AntennaTracker Deployment Guide

## Overview

This comprehensive guide provides detailed instructions for deploying ArduPilot AntennaTracker systems in stationary ground-based configurations. Stationary antenna trackers are fixed installations designed to automatically track and maintain communication links with moving vehicles, providing higher quality radio connections over longer distances compared to omnidirectional antennas.

**Source:** AntennaTracker/AntennaTracker.txt:8-11

> "This software, combined with appropriate hardware, can be used to cause a high-gain antenna to track a mavlink equipped air or ground vehicle in real time, providing higher quality radio links over longer distances than a stationary or omnidirectional antenna."

Stationary installations offer several advantages:
- Stable platform with no movement-induced vibrations
- Permanent power supply connections
- Weatherproof enclosures for electronics protection
- Optimal positioning for maximum coverage area
- Integration with fixed ground control station infrastructure

## Architecture

### System Components

A stationary AntennaTracker deployment consists of the following key components:

```mermaid
graph TB
    subgraph "Ground Station Infrastructure"
        A[High-Gain Directional Antenna]
        B[Alt-Azimuth Mount System]
        C[Servo Motors - Yaw & Pitch]
        D[AntennaTracker Controller]
        E[Power Supply System]
        F[Telemetry Radio]
    end
    
    subgraph "Control & Monitoring"
        G[Ground Control Station]
        H[MAVLink Communication]
        I[Parameter Configuration]
        J[Real-time Telemetry]
    end
    
    subgraph "Target Tracking"
        K[Target Vehicle]
        L[GPS Position Data]
        M[GLOBAL_POSITION_INT Messages]
    end
    
    A --> B
    B --> C
    C --> D
    D --> E
    D --> F
    F --> H
    G --> H
    H --> I
    H --> J
    
    K --> L
    L --> M
    M --> H
    
    style A fill:#e1f5fe
    style D fill:#f3e5f5
    style G fill:#e8f5e8
```

### Position Determination Architecture

**Source:** AntennaTracker/AntennaTracker.txt:57-71

The AntennaTracker determines its position using the following hierarchy:

1. **GPS Fix (Primary)**: If equipped with GPS and has good 3D fix, uses most recent GPS position
2. **Last Good GPS**: If GPS loses fix, uses most recent good GPS position
3. **Set HOME Location**: If no GPS fix available, uses manually configured HOME position
4. **Default Coordinates**: Falls back to 0.0 Latitude, 0.0 Longitude (not recommended)

For stationary installations, using **START_LATITUDE** and **START_LONGITUDE** parameters provides the most reliable positioning.

## Hardware Requirements

### Antenna Mount System

**Source:** AntennaTracker/AntennaTracker.txt:19-24

The hardware system requires:
- **Alt-Azimuth mounted antenna tracker** with 2 servos:
  - **Azimuth servo**: -180° to +180° rotation (bearing/yaw)
  - **Elevation servo**: -90° to +90° rotation (pitch)
- **Recommended hardware**: Eagle Tree Antenna Pan-Tilt system

### Controller Hardware

**Source:** AntennaTracker/AntennaTracker.txt:26-28

Compatible processors include:
- ArduPilot-compatible flight controllers (Pixhawk, CubeOrange, etc.)
- Flymaple (legacy support)
- Other tested ArduPilot-compatible boards

### Power Supply Requirements

**Source:** AntennaTracker/AntennaTracker.txt:32-36

**Critical Power Considerations:**
- External regulated 5V supply required for large servos
- Onboard regulators may cause electrical noise with high-power servos
- Battery backup recommended for uninterrupted operation
- Power consumption varies based on servo load and tracking frequency

### Communication Links

Required communication interfaces:
- **MAVLink radio connection** for vehicle position data
- **USB/Serial connection** for configuration and monitoring
- **Telemetry radio** for real-time vehicle tracking data

## Installation Procedures

### 1. Site Selection and Positioning

#### Optimal Positioning Strategies

**Coverage Considerations:**
- **Line of sight**: Ensure clear visibility to operational area
- **Height advantage**: Elevated positions improve range and reduce obstructions
- **360° rotation capability**: Position for full azimuth range if required
- **Interference avoidance**: Distance from metal structures and RF sources

**Recommended Site Characteristics:**
- Stable, level mounting surface
- Weather protection for electronics
- Easy access for maintenance
- Proximity to power and communication infrastructure
- Clear horizon in primary operational directions

#### Physical Installation

1. **Mount Assembly**
   - Install alt-azimuth mount on stable platform
   - Ensure mechanical stops allow full range of motion
   - Verify smooth operation without binding

2. **Antenna Installation**
   - Mount high-gain directional antenna on tracker
   - Ensure antenna beam direction aligns with mount orientation
   - Secure all connections against weather and vibration

3. **Electronics Mounting**
   **Source:** AntennaTracker/AntennaTracker.txt:89-95
   
   > "The AntennaTracker processor must be mounted on the moving (ie the rotating, tilting) part of the antenna tracker hardware."
   
   - Mount controller on rotating platform with antenna
   - Configure AHRS_ORIENTATION parameter for mounting orientation
   - Example: Flymaple with AHRS_ORIENTATION = 1 (Yaw45)

### 2. Hardware Configuration

#### Servo Calibration Parameters

**Source:** AntennaTracker/Parameters.cpp:120-133

Essential servo parameters requiring configuration:

| Parameter | Description | Configuration Notes |
|-----------|-------------|-------------------|
| **RC1_MIN** | Yaw servo minimum PWM value | Calibrate to mechanical limits |
| **RC1_MAX** | Yaw servo maximum PWM value | Prevent binding at extremes |
| **RC1_REV** | Yaw servo direction reversal | Match servo direction to controller |
| **RC2_MIN** | Pitch servo minimum PWM value | Set elevation lower limit |
| **RC2_MAX** | Pitch servo maximum PWM value | Set elevation upper limit |
| **RC2_REV** | Pitch servo direction reversal | Ensure correct pitch direction |

#### Servo Type Configuration

**Source:** AntennaTracker/Parameters.cpp:80-92

Configure servo types based on hardware:

```
SERVO_PITCH_TYPE = 0    # Position servos (standard)
SERVO_YAW_TYPE = 0      # Position servos (standard)
```

**Servo Type Options:**
- **0: Position** - Standard servo with position feedback
- **1: OnOff** - Simple on/off control for stepper systems
- **2: ContinuousRotation** - Continuous rotation servos

### 3. Position Configuration

#### Geographic Position Setup

**Source:** AntennaTracker/Parameters.cpp:53-69

For stationary installations without GPS:

```
START_LATITUDE = [Your Latitude]     # Decimal degrees (-90 to 90)
START_LONGITUDE = [Your Longitude]   # Decimal degrees (-180 to 180)
```

**Example Configuration:**
```
START_LATITUDE = 37.7749     # San Francisco Bay Area
START_LONGITUDE = -122.4194  # San Francisco Bay Area
```

#### Manual HOME Position Setting

**Source:** AntennaTracker/AntennaTracker.txt:196-212

Alternative method using MAVProxy:
```bash
# Connect to AntennaTracker
mavproxy.py --master /dev/ttyUSB0 --baudrate 57600

# Load map module
module load map

# Navigate map to tracker location and click position
# Set HOME position
wp sethome
```

## Parameter Configuration

### Core Tracking Parameters

#### Target Identification

**Source:** AntennaTracker/Parameters.cpp:19-24

```
SYSID_TARGET = 0    # Auto-detect target vehicle (recommended)
                    # Or set to specific MAVLink system ID
```

#### Movement Control Parameters

**Source:** AntennaTracker/Parameters.cpp:26-42

```
YAW_SLEW_TIME = 2.0      # Seconds for full yaw rotation
PITCH_SLEW_TIME = 2.0    # Seconds for full pitch range
MIN_REVERSE_TIME = 1.0   # Minimum yaw reversal time
```

**Performance Tuning:**
- Lower values = faster tracking response
- Higher values = smoother movement, reduced servo wear
- Adjust based on servo capabilities and tracking requirements

#### Operational Range Parameters

**Source:** AntennaTracker/Parameters.cpp:148-164

```
YAW_RANGE = 360          # Total yaw range in degrees
DISTANCE_MIN = 5         # Minimum tracking distance in meters
PITCH_MIN = -90          # Minimum elevation angle
PITCH_MAX = 90           # Maximum elevation angle
```

### PID Controller Tuning

#### Pitch Control Configuration

**Source:** AntennaTracker/Parameters.cpp:263-337

```
PITCH2SRV_P = 1.0        # Proportional gain
PITCH2SRV_I = 0.5        # Integral gain
PITCH2SRV_D = 0.0        # Derivative gain
PITCH2SRV_IMAX = 4000    # Maximum integral output
```

#### Yaw Control Configuration

**Source:** AntennaTracker/Parameters.cpp:359-433

```
YAW2SRV_P = 1.0          # Proportional gain
YAW2SRV_I = 0.5          # Integral gain
YAW2SRV_D = 0.0          # Derivative gain
YAW2SRV_IMAX = 4000      # Maximum integral output
```

**Tuning Guidelines:**
- Start with conservative values (P=1.0, I=0.5, D=0.0)
- Increase P gain for faster response to tracking errors
- Add I gain to eliminate steady-state errors
- Use D gain sparingly to reduce oscillations
- Monitor for servo hunting or oscillations

### Operational Mode Configuration

#### Startup Configuration

**Source:** AntennaTracker/Parameters.cpp:491-495

```
INITIAL_MODE = 10        # Start in AUTO mode
STARTUP_DELAY = 0        # No startup delay (immediate operation)
```

**Mode Options:**
- **0: MANUAL** - Direct manual control
- **1: STOP** - Servos disabled, no movement
- **2: SCAN** - Automated scanning pattern
- **10: AUTO** - Automatic target tracking (recommended)

#### Safety Configuration

**Source:** AntennaTracker/Parameters.cpp:497-501

```
SAFE_DISARM_PWM = 0      # Zero PWM when disarmed
AUTO_OPTIONS = 0         # Standard auto mode behavior
```

## Calibration Procedures

### 1. Compass Calibration

**Source:** AntennaTracker/AntennaTracker.txt:140-168

**Critical Requirement:** Compass calibration is essential for accurate bearing determination.

#### Mission Planner Calibration:

1. **Preparation:**
   - Assemble complete tracker system
   - Install all equipment in final positions
   - Power up the tracker

2. **Calibration Process:**
   ```
   Mission Planner → INITIAL SETUP → Compass → Live Calibration
   ```
   - Click "Live Calibration"
   - Rotate entire tracker assembly in 3 dimensions
   - Complete full rotations in all axes within 60 seconds
   - **Note:** Rotate the complete assembly, not just servos

3. **Validation:**
   - Verify compass offsets are updated
   - Test pointing accuracy in known directions

### 2. Accelerometer Leveling

**Source:** AntennaTracker/AntennaTracker.txt:169-187

**Purpose:** Calibrate accelerometers for accurate elevation determination.

#### MAVProxy Leveling Procedure:

```bash
# Connect to tracker
mavproxy.py --master /dev/ttyUSB0 --baudrate 57600

# Disable servos
disarm

# Manually position antenna level (0° elevation)
# Point antenna at horizon

# Initiate leveling calibration
level

# Wait 60 seconds without moving antenna

# Re-enable servos
arm throttle
```

### 3. Servo Range Calibration

#### Range Determination:

1. **Manual Servo Test:**
   - Set mode to SERVOTEST
   - Move servos through full mechanical range
   - Record PWM values at mechanical limits

2. **Parameter Configuration:**
   ```
   RC1_MIN = [Minimum yaw PWM]      # Typically 1000-1100
   RC1_MAX = [Maximum yaw PWM]      # Typically 1900-2000
   RC2_MIN = [Minimum pitch PWM]    # Typically 1000-1100
   RC2_MAX = [Maximum pitch PWM]    # Typically 1900-2000
   ```

3. **Direction Verification:**
   - Test servo directions match expected movement
   - Set RC1_REV = 1 or RC2_REV = 1 if reversed

## Ground Control Station Integration

### MAVLink Communication Setup

#### Connection Configuration:

**Direct Serial Connection:**
```bash
# Mission Planner connection
COM Port: [Tracker Serial Port]
Baud Rate: 57600 (standard)
```

**Telemetry Radio Connection:**
```bash
# Radio settings
Frequency: 433MHz/915MHz (region dependent)
Power: Maximum allowed for range
Data Rate: 57600 baud (standard)
```

#### Parameter Management:

**Mission Planner Parameter Access:**
- Connect to tracker via MAVLink
- Navigate to CONFIG/TUNING → Full Parameter List
- Modify parameters as required
- Write parameters to save changes

### Telemetry Configuration

#### Update Rate Configuration

**Source:** AntennaTracker/Parameters.cpp:173-180

```
MAV_UPDATE_RATE = 1      # 1Hz telemetry update rate
                         # Increase for faster updates if bandwidth allows
```

#### Vehicle Position Data

**Source:** AntennaTracker/AntennaTracker.txt:72-86

The tracker receives GLOBAL_POSITION_INT messages from target vehicles through:

**MAVProxy Integration:**
```bash
# Start MAVProxy with vehicle connection
mavproxy.py --master /dev/ttyUSB0 --baudrate 57600

# Load tracker module
module load tracker

# Configure tracker connection
tracker set port /dev/ttyUSB1    # Tracker serial port
tracker set baudrate 57600       # Match tracker baud rate

# Start tracking
tracker start
```

## Operational Modes

### AUTO Mode Operation

**Source:** AntennaTracker/mode_auto.cpp:5-12

AUTO mode provides automatic target tracking with two operational states:

#### Active Tracking:
- **Condition:** `tracker.vehicle.location_valid == true`
- **Behavior:** Continuous tracking of valid vehicle position
- **Function:** `update_auto()` - calculates bearing and elevation to target

#### Scan Mode Fallback:
- **Condition:** No valid vehicle location AND (`tracker.target_set` OR scan option enabled)
- **Behavior:** Automated scanning pattern to locate target
- **Function:** `update_scan()` - systematic search pattern

### Scan Mode Configuration

**Source:** AntennaTracker/Parameters.cpp:473-489

```
SCAN_SPEED_YAW = 2       # Yaw scan rate (degrees/second)
SCAN_SPEED_PIT = 5       # Pitch scan rate (degrees/second)
AUTO_OPTIONS = 1         # Enable scan for unknown targets
```

**Scan Pattern Operation:**
- Systematic sweep across yaw and pitch ranges
- Automatic target acquisition when vehicle detected
- Transition to tracking mode upon target lock

## Performance Optimization

### Tracking Accuracy Optimization

#### Position Source Configuration

**Source:** AntennaTracker/Parameters.cpp:166-171

```
ALT_SOURCE = 0           # Use barometer for altitude
ALT_SOURCE = 1           # Use GPS for altitude
ALT_SOURCE = 2           # Use vehicle GPS only
```

**Selection Criteria:**
- **Barometer (0):** Best for local atmospheric conditions
- **GPS (1):** Consistent with vehicle GPS reference
- **Vehicle GPS Only (2):** Eliminates altitude offset errors

#### Trim Adjustments

**Source:** AntennaTracker/Parameters.cpp:130-146

```
YAW_TRIM = 0.0           # Yaw pointing correction (degrees)
PITCH_TRIM = 0.0         # Pitch pointing correction (degrees)
```

**Calibration Process:**
1. Track known target at known bearing/elevation
2. Measure pointing error
3. Adjust trim values to compensate
4. Iterate until pointing accuracy is satisfactory

### Communication Range Optimization

#### Antenna Selection:
- **High-gain directional antennas** for maximum range
- **Yagi or parabolic designs** for narrow beamwidth
- **Frequency-matched antennas** for optimal performance

#### Radio Configuration:
- **Maximum legal power output** for extended range
- **Optimal frequency selection** for propagation conditions
- **Error correction** and **packet retry** settings

## Safety Considerations

### Mechanical Safety

**Source:** AntennaTracker/AntennaTracker.txt:104-107

> "Unless you do this IT WILL PROBABLY NOT WORK AS EXPECTED. CAUTION: It might even oscillate or flap around. It might even damage itself."

#### Servo Limits:
- Configure mechanical stops to prevent overtravel
- Set conservative PWM limits initially
- Gradually expand range after testing

#### Weather Protection:
- Weatherproof enclosures for electronics
- Lightning protection for exposed installations
- Wind load considerations for antenna selection

### Operational Safety

#### Power Management:
- Uninterruptible power supply for continuous operation
- Battery backup for power failure scenarios
- Surge protection for electrical systems

#### RF Safety:
- Ensure high-power transmissions meet regulatory requirements
- Post appropriate RF exposure warnings
- Implement remote shutdown capability

## Troubleshooting

### Common Issues and Solutions

#### Pointing Accuracy Problems:

**Symptom:** Tracker points in wrong direction
**Causes:**
- Incorrect compass calibration
- Wrong AHRS_ORIENTATION setting
- Trim adjustment needed

**Solutions:**
1. Recalibrate compass outdoors with complete system
2. Verify processor mounting orientation
3. Adjust YAW_TRIM and PITCH_TRIM parameters

#### Servo Oscillation:

**Symptom:** Continuous servo hunting/oscillation
**Causes:**
- Excessive PID gains
- Mechanical backlash
- Insufficient servo power

**Solutions:**
1. Reduce P and D gains
2. Increase slew rate limiting
3. Check mechanical linkages
4. Verify adequate power supply

#### Communication Issues:

**Symptom:** Loss of vehicle tracking data
**Causes:**
- Radio link failure
- MAVLink configuration error
- Target vehicle communication failure

**Solutions:**
1. Verify radio connections and settings
2. Check MAVLink system ID configuration
3. Monitor telemetry signal strength
4. Implement backup communication links

### Performance Monitoring

#### Tracking Metrics:
- **Pointing accuracy:** Deviation from calculated bearing/elevation
- **Response time:** Lag between vehicle movement and tracker response
- **Communication reliability:** Packet loss rates and signal strength

#### System Health Monitoring:
- **Servo current draw:** Indicates mechanical binding or wear
- **Controller temperature:** Prevents overheating damage
- **Power supply voltage:** Ensures adequate power delivery

## Maintenance Schedule

### Regular Maintenance:

#### Weekly:
- Visual inspection of mechanical components
- Verify pointing accuracy with known targets
- Check communication link quality

#### Monthly:
- Lubricate mechanical joints and bearings
- Inspect weather seals and enclosures
- Update firmware if available

#### Annually:
- Complete compass recalibration
- Servo replacement if showing wear
- System performance validation and optimization

## Conclusion

Stationary AntennaTracker deployments provide reliable, high-performance tracking solutions for fixed ground station applications. Proper installation, calibration, and configuration ensure optimal tracking accuracy and communication range. Regular maintenance and monitoring maintain system performance over extended operational periods.

The combination of precise positioning, optimized parameters, and proper integration with ground control systems enables effective long-range communication with moving vehicles across diverse operational scenarios.

**Key Success Factors:**
- Accurate position configuration using START_LATITUDE/START_LONGITUDE
- Thorough compass calibration in operational environment
- Proper servo range configuration and PID tuning
- Robust mechanical installation with weather protection
- Regular maintenance and performance monitoring

For additional configuration examples and advanced deployment scenarios, refer to the companion documentation in this mission scenarios collection.