# AntennaTracker Basic Setup Guide

## Overview

This guide provides comprehensive step-by-step instructions for setting up and configuring an AntennaTracker system for first-time users. The AntennaTracker is an ArduPilot-based system that automatically points a high-gain directional antenna at a moving vehicle to maintain optimal radio link quality over long distances.

### What is ArduPilot AntennaTracker?

ArduPilot AntennaTracker is a sophisticated antenna tracking system that combines appropriate hardware with open-source software to provide real-time tracking of MAVLink-equipped air or ground vehicles. By maintaining optimal antenna orientation, it delivers significantly improved radio link quality and extended range compared to stationary or omnidirectional antennas.

**Key Capabilities:**
- **Real-time tracking**: Continuously tracks moving vehicles using GPS position data
- **High-precision pointing**: Closed-loop servo control for accurate antenna positioning  
- **Multiple operating modes**: Manual, automatic, scan, and guided operation modes
- **Mobile deployment**: Can be mounted on stationary installations or mobile platforms
- **Long-range performance**: Enables extended communication ranges for autonomous operations

## Architecture Overview

### System Components

The AntennaTracker system consists of several integrated components working together:

```mermaid
graph TB
    subgraph "AntennaTracker System Architecture"
        subgraph "Flight Controller"
            FC[ArduPilot Flight Controller<br/>- Attitude estimation (AHRS)<br/>- Navigation calculations<br/>- Servo control<br/>- MAVLink communication]
        end
        
        subgraph "Antenna Hardware"
            AM[Alt-Azimuth Mount<br/>- Yaw servo (-180° to +180°)<br/>- Pitch servo (-90° to +90°)<br/>- Antenna mounting platform]
        end
        
        subgraph "Sensors"
            GPS[GPS Module<br/>- Tracker position<br/>- Time reference]
            IMU[IMU Sensors<br/>- Attitude feedback<br/>- Vibration monitoring]
            COMP[Compass<br/>- Magnetic heading<br/>- Yaw reference]
            BARO[Barometer<br/>- Altitude reference<br/>- Weather monitoring]
        end
        
        subgraph "Communication"
            RADIO[Telemetry Radio<br/>- Vehicle position data<br/>- Command/control link]
            GCS[Ground Control Station<br/>- Configuration interface<br/>- Mission planning]
        end
    end
    
    FC --> AM
    GPS --> FC
    IMU --> FC
    COMP --> FC
    BARO --> FC
    RADIO --> FC
    GCS --> FC
```

### Operating Principle

The AntennaTracker operates using the following closed-loop control system:

1. **Position Acquisition**: Receives real-time GPS position reports from the tracked vehicle via MAVLink protocol
2. **Calculation**: Computes magnetic bearing and elevation angle to the target vehicle based on:
   - Vehicle GPS coordinates (latitude, longitude, altitude)
   - Tracker GPS coordinates (or manually set home position)
   - Compass heading for magnetic bearing reference
3. **Control**: Moves servos until the tracker (and mounted antenna) align with desired bearing and elevation
4. **Feedback**: Uses onboard IMU and compass to measure actual antenna orientation
5. **Correction**: Continuously adjusts servo positions to maintain accurate pointing as vehicle moves

**Critical Requirement**: The flight controller must be mounted on the moving part of the antenna tracker hardware to provide accurate orientation feedback.

## Hardware Requirements

### Flight Controller Requirements

**Supported Flight Controllers:**
- **Pixhawk Series**: Pixhawk 1, 2.1, 4, 5X, 6C, 6X (recommended)
- **CubePilot Series**: CubeOrange, CubeBlue, CubePurple
- **Legacy Boards**: APM 2.5/2.6 (limited support)

**Minimum Hardware Specifications:**
- ARM Cortex-M4 processor (168MHz minimum)
- 256KB RAM, 2MB Flash storage
- Built-in IMU (accelerometer, gyroscope)
- Magnetometer (compass) capability
- 2+ PWM servo outputs
- UART for telemetry communication
- MicroSD card slot (recommended for logging)

### Antenna Mount Hardware

**Alt-Azimuth Mount Requirements:**

| Component | Specification | Notes |
|-----------|---------------|-------|
| **Yaw Servo** | ±180° rotation range | Horizontal rotation (azimuth/bearing) |
| **Pitch Servo** | -90° to +90° range | Vertical elevation angle |
| **Servo Torque** | 15+ kg⋅cm minimum | Depends on antenna size and wind loading |
| **Gear Reduction** | 3:1 to 10:1 ratio | Improves precision and holding torque |
| **Mounting Platform** | Rigid construction | Must securely hold antenna and flight controller |

**Recommended Hardware:**
- **Eagle Tree Antenna Pan-Tilt System**: Proven compatibility with ArduPilot
- **Custom Alt-Az Mounts**: Many DIY designs available in community forums
- **Commercial Tracking Systems**: Various manufacturers offer compatible mounts

### Power Supply Requirements

**Power System Specifications:**

| Requirement | Specification | Rationale |
|-------------|---------------|-----------|
| **Voltage** | 5V regulated supply | Flight controller and servo power |
| **Current** | 3-5A capacity | Peak servo current draw |
| **Noise** | <50mV ripple | Critical for sensor accuracy |
| **Backup** | Battery backup recommended | Maintains operation during power outages |

**Important Power Considerations:**
- ⚠️ **Flymaple Warning**: Onboard 5V regulator insufficient for large servos - causes electrical noise affecting processor operation
- Use external 5V regulated power supply for reliable operation
- Consider battery backup for remote installations
- Ensure adequate wire gauge for servo current requirements

### Communication Hardware

**Telemetry Radio Options:**

| Radio Type | Range | Data Rate | Application |
|------------|-------|-----------|-------------|
| **3DR Radio** | 1-40km | 57.6kbps | Standard telemetry link |
| **RFD900** | 5-100km | 230kbps | Long-range applications |
| **WiFi Module** | 100-500m | 1Mbps+ | Short-range/indoor testing |
| **4G/LTE Modem** | Unlimited | Variable | Internet-based tracking |

## Step-by-Step Hardware Setup

### Step 1: Flight Controller Mounting

**Critical Mounting Requirements:**

1. **Location**: Mount flight controller on the **moving part** of antenna tracker hardware
2. **Orientation**: Default orientation has flight controller "forward" direction pointing same direction as antenna
3. **Secure Attachment**: Use vibration-dampening mount to reduce mechanical noise
4. **Access**: Ensure USB and SD card access for configuration and data retrieval

**Mounting Example (Eagle Tree System):**
```
Flight Controller Placement:
- Component side up
- Green pin headers horizontal 
- Pin headers perpendicular to antenna beam direction
- Secure with foam padding to reduce vibrations
```

**Orientation Configuration:**
If mounted in non-default orientation, configure `AHRS_ORIENTATION` parameter:
- Default (0): Forward direction aligned with antenna pointing
- Yaw45 (1): Flight controller rotated 45° clockwise
- Custom orientations available for other mounting arrangements

### Step 2: Servo Connection and Setup

**Servo Wiring Configuration:**

| Servo Function | Output Channel | Parameter Group | Wire Color |
|----------------|----------------|-----------------|------------|
| **Yaw (Azimuth)** | Channel 1 | RC1_* | Red=5V, Black=GND, White=Signal |
| **Pitch (Elevation)** | Channel 2 | RC2_* | Red=5V, Black=GND, White=Signal |

**Physical Installation:**
1. Connect yaw servo to horizontal rotation mechanism
2. Connect pitch servo to vertical tilt mechanism  
3. Ensure full range of motion without mechanical binding
4. Verify servo direction matches expected movement
5. Set mechanical stops to prevent over-rotation damage

### Step 3: Sensor Installation

**GPS Module Setup:**
- Mount GPS module with clear sky view
- Use GPS mast or elevated mounting for best reception
- Connect to flight controller GPS port (typically UART)
- Ensure adequate separation from telemetry radio (>20cm)

**Compass Calibration Preparation:**
- Install all metal components in final positions
- Route all wiring in final configuration
- Ensure compass is away from magnetic interference sources
- Keep compass >10cm from power wires and servo motors

### Step 4: Communication System Setup

**Telemetry Radio Installation:**
1. Connect telemetry radio to flight controller UART port
2. Configure matching radio parameters (frequency, air data rate, power)
3. Install radio antenna with appropriate polarization
4. Test communication range in target environment

**Ground Control Station Setup:**
- Install Mission Planner, QGroundControl, or APM Planner 2
- Configure COM port and baud rate (typically 57600)
- Verify connection and parameter access
- Update firmware to latest stable version

## Essential Parameter Configuration

### Core System Parameters

**System Identification:**
```
# MAVLink system identification
SYSID_TARGET = 1           # Target vehicle system ID (0 = auto-detect)
MAV_SYSID = 2             # Tracker system ID
MAV_GCS_SYSID = 255       # Ground control station ID
```

**Basic Operation Parameters:**
```
# Startup behavior
INITIAL_MODE = 10         # Start in AUTO mode (0=Manual, 1=Stop, 2=Scan, 10=Auto)
STARTUP_DELAY = 0.0       # Seconds to hold servos at trim before operation
```

### Servo Configuration Parameters

**Yaw (Channel 1) Parameters:**
```
# Servo limits and direction
RC1_MIN = 1100            # Minimum PWM pulse width (microseconds)
RC1_MAX = 1900            # Maximum PWM pulse width (microseconds)  
RC1_TRIM = 1500           # Center/neutral position
RC1_REV = 0               # Normal direction (1 = reversed)

# Movement control
YAW_SLEW_TIME = 2.0       # Seconds for full rotation (0 = unlimited speed)
YAW_RANGE = 360           # Total yaw range in degrees
YAW_TRIM = 0.0            # Additional yaw offset in degrees
```

**Pitch (Channel 2) Parameters:**
```
# Servo limits and direction  
RC2_MIN = 1100            # Minimum PWM pulse width (microseconds)
RC2_MAX = 1900            # Maximum PWM pulse width (microseconds)
RC2_TRIM = 1500           # Center/neutral position
RC2_REV = 0               # Normal direction (1 = reversed)

# Movement control
PITCH_SLEW_TIME = 2.0     # Seconds for full range movement
PITCH_MIN = -90           # Minimum pitch angle (degrees)
PITCH_MAX = 90            # Maximum pitch angle (degrees)  
PITCH_TRIM = 0.0          # Additional pitch offset in degrees
```

### Control Loop Tuning Parameters

**Yaw Control (YAW2SRV):**
```
# PID controller gains
YAW2SRV_P = 1.0           # Proportional gain (0.0-3.0)
YAW2SRV_I = 0.1           # Integral gain (0.0-3.0)  
YAW2SRV_D = 0.0           # Derivative gain (0.001-0.1)
YAW2SRV_IMAX = 4000       # Maximum integral windup (PWM units)

# Filter frequencies
YAW2SRV_FLTT = 20         # Target filter frequency (Hz)
YAW2SRV_FLTE = 2          # Error filter frequency (Hz)
YAW2SRV_FLTD = 10         # Derivative filter frequency (Hz)
```

**Pitch Control (PITCH2SRV):**
```
# PID controller gains
PITCH2SRV_P = 1.0         # Proportional gain (0.0-3.0)
PITCH2SRV_I = 0.1         # Integral gain (0.0-3.0)
PITCH2SRV_D = 0.0         # Derivative gain (0.001-0.1)  
PITCH2SRV_IMAX = 4000     # Maximum integral windup (PWM units)

# Filter frequencies
PITCH2SRV_FLTT = 20       # Target filter frequency (Hz)
PITCH2SRV_FLTE = 2        # Error filter frequency (Hz)
PITCH2SRV_FLTD = 10       # Derivative filter frequency (Hz)
```

### Position and Tracking Parameters

**Location Setup:**
```
# Manual position setting (if no GPS)
START_LATITUDE = 0.0      # Degrees (*10^7 format in some GCS)
START_LONGITUDE = 0.0     # Degrees (*10^7 format in some GCS)

# Tracking behavior
DISTANCE_MIN = 5          # Minimum tracking distance (meters)
ALT_SOURCE = 0            # Altitude source (0=Baro, 1=GPS, 2=GPS vehicle only)
```

**Communication Parameters:**
```
# MAVLink update rates
MAV_UPDATE_RATE = 1       # Position update rate from vehicle (Hz)
```

## Calibration Procedures

### Compass Calibration (Critical)

The compass calibration is **absolutely essential** for correct operation. An uncalibrated compass will cause the tracker to point in wrong directions or drift over time.

**⚠️ Critical Requirements:**
- Perform calibration **outdoors** only
- Complete tracker assembly must be **fully installed** and ready for operation
- All metal components, wiring, and equipment in final positions
- **Never** calibrate indoors or near metal structures

**Step-by-Step Compass Calibration:**

1. **Preparation:**
   ```
   - Assemble complete tracker system
   - Install all final hardware and wiring
   - Power up tracker system
   - Connect Mission Planner to tracker
   ```

2. **Calibration Process:**
   ```
   Mission Planner Steps:
   1. Navigate to INITIAL SETUP → Optional Hardware → Compass
   2. Click "Live Calibration" button
   3. Click "OK" to start 60-second calibration timer
   ```

3. **Physical Calibration Movement:**
   ```
   ⚠️ IMPORTANT: Rotate the COMPLETE antenna tracker assembly
   
   Required Movements (60 seconds):
   - Pick up entire tracker assembly 
   - Rotate in all three dimensions
   - Ensure every possible orientation is covered
   - DO NOT just move servos - move entire physical system
   - Include upside-down and tilted orientations
   ```

4. **Completion:**
   ```
   - Mission Planner automatically updates compass offsets
   - Verify green compass status in HUD
   - Test pointing accuracy with known landmarks
   ```

**Compass Troubleshooting:**
- **Poor calibration**: Redo outdoors with more thorough rotation
- **Drift during operation**: Check for loose metal components
- **Interference**: Identify and relocate magnetic sources
- **Inconsistent readings**: Verify compass is properly mounted and connected

### Accelerometer Leveling

Proper accelerometer calibration ensures accurate elevation angle calculations.

**Manual Leveling Procedure:**

1. **Preparation:**
   ```bash
   # Connect to tracker with MAVProxy
   mavproxy.py --master /dev/ttyUSB0 --baudrate 57600
   ```

2. **Leveling Process:**
   ```bash
   # Disarm servos for manual positioning
   disarm
   
   # Manually position antenna
   # Point antenna at horizon (0° elevation)
   # Ensure level pointing using bubble level or landmarks
   
   # Perform accelerometer calibration
   level
   
   # Wait 60 seconds without disturbing antenna position
   # Keep antenna perfectly still during calibration
   
   # Re-enable servo control
   arm throttle
   ```

3. **Verification:**
   ```
   - Check pitch reading shows 0° when pointed at horizon
   - Verify elevation tracking accuracy with known targets
   - Test pointing at various elevation angles
   ```

**Alternative Leveling Methods:**
- Use Mission Planner calibration interface
- Manual parameter adjustment if required
- Mechanical leveling with precision bubble level

### Servo Range and Direction Setup

**Servo Limit Configuration:**

1. **Find Physical Limits:**
   ```
   Manual Testing Process:
   1. Set tracker to MANUAL mode
   2. Use RC transmitter or GCS to move servos
   3. Find mechanical stops for yaw and pitch
   4. Record PWM values at each limit
   5. Set RC1_MIN, RC1_MAX, RC2_MIN, RC2_MAX accordingly
   ```

2. **Direction Verification:**
   ```
   Direction Testing:
   1. Command tracker to point North (0° yaw)
   2. Verify antenna points to magnetic North
   3. If reversed, set RC1_REV = 1
   4. Command tracker to point at horizon (0° pitch)  
   5. Verify antenna points level
   6. If reversed, set RC2_REV = 1
   ```

3. **Range Validation:**
   ```
   Range Testing:
   1. Command full yaw range (-180° to +180°)
   2. Verify smooth motion without binding
   3. Command full pitch range (-90° to +90°)
   4. Adjust mechanical stops if necessary
   ```

## Operating Modes

### AUTO Mode (Recommended)

**Description**: Fully autonomous tracking mode that automatically points antenna at target vehicle.

**Configuration:**
```
# Set AUTO as startup mode  
INITIAL_MODE = 10

# Configure tracking behavior
DISTANCE_MIN = 5          # Don't track targets closer than 5 meters
AUTO_OPTIONS = 0          # Standard tracking (1 = scan for unknown target)
```

**Operation:**
- Tracker automatically acquires vehicle position from MAVLink messages
- Continuously calculates and maintains optimal pointing angle
- Smoothly follows vehicle movement with configurable slew rate limiting
- Handles target loss with configurable failsafe actions

### MANUAL Mode

**Description**: Direct manual control of antenna position via RC transmitter or ground control station.

**Use Cases:**
- Initial setup and testing
- Manual pointing at specific landmarks
- Override automatic tracking when needed
- Emergency manual control

**Configuration:**
```
# Manual control sensitivity (if using RC)
RC1_DZ = 10              # Yaw deadzone (PWM units)
RC2_DZ = 10              # Pitch deadzone (PWM units)
```

### SCAN Mode  

**Description**: Automated scanning pattern for target acquisition or coverage testing.

**Configuration:**
```
# Scanning speeds
SCAN_SPEED_YAW = 2       # Yaw scan rate (degrees/second)
SCAN_SPEED_PIT = 5       # Pitch scan rate (degrees/second)
```

**Scan Patterns:**
- Horizontal sweeps at various elevation angles
- Vertical sweeps across azimuth range
- Configurable speed and pattern options
- Useful for target acquisition and system testing

### STOP Mode

**Description**: Holds antenna in current position with servo control active.

**Use Cases:**
- Temporary pause during operations
- Safe holding position during maintenance
- Emergency stop functionality

## Initial Testing and Verification

### Pre-Flight Testing Checklist

**System Power-Up Verification:**
```
□ Flight controller boots normally (LED indicators)
□ GPS achieves 3D lock (typically 30-60 seconds)
□ Compass calibration status green
□ Telemetry radio establishes connection  
□ Ground control station shows connected status
□ Battery voltage within normal range
□ All parameters loaded correctly
```

**Servo Operation Testing:**
```
□ Both servos respond to manual commands
□ Full range of motion achieved without binding
□ Servo direction matches expected movement
□ No mechanical interference or unusual noise
□ Servo position feedback matches commands
□ Slew rate limiting functions properly
```

**Sensor Verification:**
```
□ GPS position accurate (compare to known location)
□ Compass heading matches magnetic compass
□ Attitude display shows correct pitch/roll
□ Barometer altitude reasonable for location
□ IMU data stable without excessive noise
```

### Field Testing Procedures

**Static Pointing Test:**
1. **Setup**: Position tracker at known location with GPS lock
2. **Target**: Select visible landmark at known bearing/distance
3. **Command**: Use Mission Planner to point at landmark coordinates
4. **Verify**: Confirm antenna points accurately at target
5. **Repeat**: Test multiple targets at different bearings and elevations

**Dynamic Tracking Test:**
1. **Vehicle Setup**: Configure test vehicle with telemetry radio
2. **Communication**: Verify MAVLink position messages received
3. **Initial Track**: Start with vehicle stationary, verify pointing
4. **Movement Test**: Have vehicle move in predictable pattern
5. **Tracking Verification**: Confirm smooth, accurate tracking

**Range Testing:**
1. **Short Range**: Test tracking at 100m, 500m, 1km distances
2. **Communication**: Verify telemetry link quality at each range
3. **Pointing Accuracy**: Measure angular accuracy with optical methods
4. **Long Range**: Extend testing to operational range limits

### Performance Validation

**Accuracy Metrics:**
```
Target Specifications:
- Pointing accuracy: ±2° (typical)
- Tracking smoothness: <5°/sec slew rate
- Update rate: 1-10Hz depending on vehicle speed
- Communication range: Depends on radio system
```

**Troubleshooting Performance Issues:**

| Issue | Possible Cause | Solution |
|-------|---------------|----------|
| **Inaccurate pointing** | Compass calibration | Recalibrate compass outdoors |
| **Oscillation** | Excessive PID gains | Reduce P and D gains |
| **Slow response** | Low PID gains | Increase P gain gradually |
| **Drift over time** | Compass interference | Check for magnetic sources |
| **Jerky movement** | Mechanical binding | Check servo installation |

## Communication Setup

### Vehicle Configuration

**Target Vehicle Requirements:**

The tracked vehicle must be configured to send position data to the antenna tracker:

**MAVLink Configuration:**
```
# Vehicle parameters (ArduPilot)
SR0_POSITION = 4          # Send position at 4Hz
SR0_EXTRA1 = 4           # Send attitude at 4Hz  
SR0_EXTRA2 = 4           # Send VFR_HUD at 4Hz
```

**MAVProxy Setup (Recommended):**
```bash
# Start MAVProxy with vehicle connection
mavproxy.py --master /dev/ttyUSB0 --baudrate 57600

# Load tracker module  
module load tracker

# Configure tracker connection
tracker set port /dev/ttyUSB1
tracker set baudrate 57600

# Start tracking
tracker start
```

### Radio Link Configuration

**Frequency Coordination:**
- Use different frequencies for vehicle control and tracker telemetry
- Ensure adequate frequency separation (>5MHz) to prevent interference
- Consider antenna polarization for optimal link performance

**Data Rate Optimization:**
```
# Typical configuration for 3DR Radio
Air data rate: 64 kbps
Network ID: 25 (unique for each link)
TX Power: Appropriate for regulatory requirements
ECC: Enabled for error correction
Mavlink: Enabled for protocol optimization
```

### Multiple Tracker Support

**System ID Configuration:**
```
# Tracker 1
MAV_SYSID = 2
SYSID_TARGET = 1

# Tracker 2  
MAV_SYSID = 3
SYSID_TARGET = 1

# This allows multiple trackers to track same vehicle
```

## Troubleshooting Guide

### Common Setup Issues

**Power and Electrical Issues:**

| Symptom | Diagnosis | Solution |
|---------|-----------|----------|
| **Flight controller won't boot** | Power supply issue | Check voltage (4.8-5.2V), current capacity |
| **Servos don't move** | Insufficient power/wiring | Verify servo power connections, upgrade PSU |
| **Erratic behavior** | Electrical noise | Add filtering, check grounding, separate power |
| **GPS won't lock** | Poor reception/interference | Relocate GPS, check for RF interference |

**Mechanical Issues:**

| Symptom | Diagnosis | Solution |
|---------|-----------|----------|
| **Limited servo range** | Mechanical binding | Check mount assembly, adjust physical stops |
| **Servo buzzing/hunting** | Excessive gain or mechanical load | Reduce PID gains, check mechanical friction |
| **Inconsistent pointing** | Loose connections | Tighten all mechanical connections |
| **Slow response** | Excessive load | Check servo specifications vs. antenna load |

**Software Configuration Issues:**

| Symptom | Diagnosis | Solution |
|---------|-----------|----------|
| **Points wrong direction** | Compass/orientation issue | Recalibrate compass, check AHRS_ORIENTATION |
| **No vehicle tracking** | Communication/configuration | Verify MAVLink messages, check SYSID_TARGET |
| **Continuous oscillation** | PID tuning | Reduce P and D gains, increase filtering |
| **Won't arm/respond** | Safety checks | Check all parameters, verify sensor health |

### Diagnostic Procedures

**System Health Check:**
```bash
# Connect with MAVProxy for diagnostic info
mavproxy.py --master /dev/ttyUSB0 --baudrate 57600

# Check system status  
status

# Monitor key parameters
watch ATTITUDE
watch GPS_RAW_INT
watch SERVO_OUTPUT_RAW
```

**Parameter Validation:**
```
Critical Parameter Checklist:
□ AHRS_ORIENTATION matches physical mounting
□ RC1_MIN/MAX within servo specifications
□ RC2_MIN/MAX within servo specifications  
□ Compass offsets reasonable (-1000 to +1000)
□ PID gains within recommended ranges
□ SYSID_TARGET matches vehicle system ID
```

**Log Analysis:**
```
Log File Locations:
- DataFlash logs: On microSD card (/logs/ directory)  
- Telemetry logs: Ground control station records
- System logs: Flight controller internal logging

Key Messages for Diagnostics:
- ATTITUDE: Pitch/roll/yaw measurements
- GPS: Position and fix quality
- RCOU: Servo output commands
- MODE: Mode changes and transitions
```

### Advanced Troubleshooting

**Compass Issues:**
```
Advanced Compass Diagnostics:
1. Compare compass heading to GPS course over ground
2. Check for heading changes with servo movement
3. Monitor magnetic field strength variations
4. Test compass consistency across temperature range
```

**PID Tuning Issues:**
```
PID Tuning Process:
1. Start with P=1.0, I=0.1, D=0.0
2. Increase P until oscillation starts
3. Reduce P by 25-50%  
4. Add small amount of D (0.01-0.1)
5. Adjust I for steady-state error correction
```

**Communication Debugging:**
```bash
# Monitor MAVLink messages
mavproxy.py --master /dev/ttyUSB0 --baudrate 57600

# Show message rates
module load messagerate
messagerate

# Monitor specific messages
watch GLOBAL_POSITION_INT
watch HEARTBEAT
```

## Maintenance and Operation

### Routine Maintenance Schedule

**Daily/Pre-Operation:**
```
□ Visual inspection of all connections
□ Check servo operation and range of motion  
□ Verify GPS lock and compass heading
□ Test communication link with vehicle
□ Check battery voltage and charging status
```

**Weekly:**
```
□ Clean antenna and mounting hardware
□ Check all mechanical fasteners for tightness
□ Verify parameter settings haven't changed
□ Download and review log files
□ Test backup power systems
```

**Monthly:**
```
□ Comprehensive system calibration check
□ Update firmware if newer stable version available
□ Deep clean all components and connections
□ Lubricate mechanical components as needed
□ Performance verification with test flights
```

### Performance Optimization

**Mechanical Optimization:**
- Minimize antenna system weight and wind loading
- Use high-quality bearings for smooth rotation
- Balance antenna system to reduce servo loading
- Regular lubrication of moving parts
- Weatherproofing for outdoor installations

**Electrical Optimization:**
- Use high-quality servo cables (twisted pair, shielded)
- Ensure adequate power supply current capacity
- Add RF filtering if interference issues
- Regular connection inspection and cleaning
- Battery backup for critical installations

**Software Optimization:**
```
# Performance tuning parameters
YAW_SLEW_TIME = 1.0      # Faster response for agile vehicles
PITCH_SLEW_TIME = 1.0    # Faster response for agile vehicles

# Filtering for smoother operation
YAW2SRV_FLTE = 5         # Increased filtering for stability
PITCH2SRV_FLTE = 5       # Increased filtering for stability
```

### Operational Best Practices

**Setup Location Selection:**
- Choose elevated location with clear 360° view
- Avoid areas with strong magnetic anomalies
- Ensure stable platform for accurate tracking
- Consider prevailing wind direction for antenna loading
- Plan for weather protection and accessibility

**Mission Planning Integration:**
```
# Coordinate with vehicle mission planning
1. Set tracker home position in mission planner
2. Plan vehicle flight paths within tracker range
3. Consider communication link budgets
4. Plan for vehicle failsafe scenarios
5. Coordinate frequency usage between systems
```

**Safety Considerations:**
- Always maintain visual line of sight when possible
- Monitor weather conditions and wind loading
- Have manual override readily available
- Plan for emergency communication scenarios
- Regular safety equipment inspection

## Conclusion

This comprehensive setup guide provides the foundation for successful AntennaTracker deployment. The system's modular architecture enables flexible configuration for diverse applications while maintaining high performance and reliability.

**Key Success Factors:**
- **Proper Hardware Selection**: Choose appropriate servos and mounting hardware for your antenna and environmental conditions
- **Careful Installation**: Mount all components securely with proper orientation and connections
- **Thorough Calibration**: Compass and accelerometer calibration are critical for accurate operation
- **Parameter Tuning**: Adjust control parameters for your specific hardware and performance requirements
- **Testing and Validation**: Comprehensive testing ensures reliable operation in your specific environment

**Next Steps:**
1. **Advanced Configuration**: Explore additional features like geofencing, multiple vehicle tracking, and custom scripting
2. **Performance Optimization**: Fine-tune parameters for your specific application requirements  
3. **Integration**: Connect with mission planning software and automated vehicle systems
4. **Community Support**: Engage with ArduPilot community forums for additional guidance and troubleshooting

For additional support and advanced topics, refer to the complete ArduPilot documentation at [ardupilot.org](https://ardupilot.org) and engage with the community forums for specific technical questions and configuration assistance.

---

**Document Information:**
- **Version**: 1.0
- **Last Updated**: Created for ArduPilot documentation enhancement initiative
- **Compatibility**: ArduPilot AntennaTracker 4.0+ 
- **Source**: Based on AntennaTracker.txt, Parameters.cpp, and Tracker.h analysis