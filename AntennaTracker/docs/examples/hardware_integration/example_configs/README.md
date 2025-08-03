# AntennaTracker Hardware Integration Examples

## Overview

The ArduPilot AntennaTracker provides high-gain antenna tracking capabilities for autonomous vehicles through real-time azimuth and elevation control. This comprehensive guide documents hardware integration examples, parameter configuration sets, and setup procedures for various tracker hardware combinations.

**Source:** `AntennaTracker/Tracker.cpp`, `AntennaTracker/servos.cpp`

The AntennaTracker system operates through a closed-loop control system that:
- Receives vehicle position data via MAVLink telemetry
- Calculates bearing and elevation to the target vehicle
- Controls servo actuators to maintain antenna alignment with the target
- Provides multiple operational modes including AUTO, MANUAL, SCAN, and STOP

## Architecture

### System Component Hierarchy

```mermaid
graph TB
    subgraph "AntennaTracker Core System"
        A[Tracker Main Controller<br/>scheduler_tasks[]]
        B[AHRS Navigation System<br/>update_ahrs - 50Hz]
        C[Position Tracking Logic<br/>update_tracking - 50Hz]
        D[Servo Control System<br/>servos.cpp]
    end
    
    subgraph "Hardware Interface Layer"
        E[Flight Controller<br/>Pixhawk/Cube/Budget]
        F[Servo Actuators<br/>Position/OnOff/CR Types]
        G[Sensor Suite<br/>GPS/Compass/IMU]
        H[Communication Link<br/>MAVLink Telemetry]
    end
    
    subgraph "External Systems"
        I[Target Vehicle<br/>GLOBAL_POSITION_INT]
        J[Ground Control Station<br/>Parameter Configuration]
        K[Antenna Hardware<br/>Alt-Az Mount]
    end
    
    A --> B
    A --> C
    C --> D
    
    B --> E
    D --> F
    B --> G
    A --> H
    
    H --> I
    H --> J
    D --> K
```

### Key Components

**Core Control Loop** (Source: `AntennaTracker/Tracker.cpp:50-67`)
- **AHRS Updates**: 50Hz attitude and heading reference system updates
- **Position Tracking**: 50Hz target position calculation and servo command generation  
- **GPS Processing**: 10Hz GPS position updates for tracker location
- **Compass Updates**: 10Hz compass readings for accurate heading determination

**Servo Control Architecture** (Source: `AntennaTracker/servos.cpp`)
- **Position Servos**: Closed-loop PID control for precise positioning
- **OnOff Servos**: Bang-bang control for simple directional movement
- **Continuous Rotation**: Proportional control for 360-degree rotation capability

**Parameter System** (Source: `AntennaTracker/Parameters.cpp`)
- **184 configurable parameters** with persistent EEPROM storage
- **PID controllers** for pitch and yaw servo control (`pidPitch2Srv`, `pidYaw2Srv`)
- **Servo configuration** parameters for different actuator types
- **Safety limits** and operational constraints

## Hardware Configuration Examples

### Example 1: Pixhawk-Based Professional Configuration

**Hardware Components:**
- Flight Controller: Pixhawk 6C or equivalent STM32H7-based controller
- Servo System: High-torque position servos (HS-645MG or similar)
- GPS: RTK-capable receiver with external antenna
- Compass: External compass module mounted away from interference
- Power Supply: Regulated 5V/6V servo power with backup battery

**Parameter Configuration:**
```
# System Identification
SYSID_TARGET = 1                    # Target vehicle MAVLink system ID
MAV_UPDATE_RATE = 2                 # Higher update rate for professional use

# Servo Configuration - Position Type
SERVO_PITCH_TYPE = 0                # Position servo for pitch axis
SERVO_YAW_TYPE = 0                  # Position servo for yaw axis

# Servo Limits and Ranges
PITCH_MIN = -90                     # Full downward pitch capability
PITCH_MAX = 90                      # Full upward pitch capability  
YAW_RANGE = 360                     # Full 360-degree yaw rotation

# Servo PWM Configuration (adjust for your servos)
SERVO1_MIN = 680                    # Yaw servo minimum PWM
SERVO1_MAX = 2380                   # Yaw servo maximum PWM
SERVO1_TRIM = 1500                  # Yaw servo center position
SERVO1_REVERSED = 1                 # Reverse if needed for correct direction

SERVO2_MIN = 640                    # Pitch servo minimum PWM  
SERVO2_MAX = 2540                   # Pitch servo maximum PWM
SERVO2_TRIM = 1500                  # Pitch servo center position
SERVO2_REVERSED = 1                 # Reverse if needed for correct direction

# PID Tuning for High-Performance Servos
PITCH2SRV_P = 0.100                 # Proportional gain for pitch
PITCH2SRV_I = 0.020                 # Integral gain for pitch
PITCH2SRV_D = 0.000                 # Derivative gain for pitch (start with 0)
PITCH2SRV_IMAX = 4000               # Maximum integral windup

YAW2SRV_P = 0.100                   # Proportional gain for yaw
YAW2SRV_I = 0.020                   # Integral gain for yaw  
YAW2SRV_D = 0.000                   # Derivative gain for yaw (start with 0)
YAW2SRV_IMAX = 4000                 # Maximum integral windup

# Movement Rate Limiting
YAW_SLEW_TIME = 2.0                 # Seconds for full yaw rotation
PITCH_SLEW_TIME = 2.0               # Seconds for full pitch movement
MIN_REVERSE_TIME = 1.0              # Minimum yaw reversal time

# Safety and Operational Parameters
DISTANCE_MIN = 5                    # Minimum tracking distance (meters)
STARTUP_DELAY = 1.0                 # Delay before first servo movement
INITIAL_MODE = 10                   # Start in AUTO mode
```

### Example 2: Budget Configuration with Basic Servos

**Hardware Components:**  
- Flight Controller: Pixhawk Mini or equivalent budget option
- Servo System: Standard hobby servos (SG90 micro servos)
- GPS: Basic GNSS receiver
- Compass: Internal compass with careful mounting
- Power Supply: Basic 5V BEC from flight controller

**Parameter Configuration:**
```
# System Identification  
SYSID_TARGET = 0                    # Auto-detect target vehicle
MAV_UPDATE_RATE = 1                 # Standard update rate

# Servo Configuration - Position Type with Limitations
SERVO_PITCH_TYPE = 0                # Position servo for pitch axis
SERVO_YAW_TYPE = 0                  # Position servo for yaw axis

# Servo Limits for Budget Hardware
PITCH_MIN = -45                     # Limited pitch range for micro servos
PITCH_MAX = 45                      # Limited pitch range for micro servos
YAW_RANGE = 180                     # Limited yaw range to prevent binding

# Servo PWM Configuration for Micro Servos
SERVO1_MIN = 1000                   # Conservative yaw servo minimum
SERVO1_MAX = 2000                   # Conservative yaw servo maximum
SERVO1_TRIM = 1500                  # Yaw servo center position

SERVO2_MIN = 1000                   # Conservative pitch servo minimum
SERVO2_MAX = 2000                   # Conservative pitch servo maximum  
SERVO2_TRIM = 1500                  # Pitch servo center position

# Conservative PID Tuning for Budget Servos
PITCH2SRV_P = 0.050                 # Reduced proportional gain
PITCH2SRV_I = 0.010                 # Reduced integral gain
PITCH2SRV_D = 0.000                 # No derivative gain
PITCH2SRV_IMAX = 2000               # Reduced maximum integral

YAW2SRV_P = 0.050                   # Reduced proportional gain
YAW2SRV_I = 0.010                   # Reduced integral gain
YAW2SRV_D = 0.000                   # No derivative gain  
YAW2SRV_IMAX = 2000                 # Reduced maximum integral

# Slower Movement for Budget Hardware
YAW_SLEW_TIME = 4.0                 # Slower yaw movement
PITCH_SLEW_TIME = 4.0               # Slower pitch movement
MIN_REVERSE_TIME = 2.0              # Longer reversal time

# Safety Parameters
DISTANCE_MIN = 10                   # Larger minimum tracking distance
STARTUP_DELAY = 2.0                 # Longer startup delay
INITIAL_MODE = 1                    # Start in STOP mode for safety
```

### Example 3: OnOff Servo Configuration

**Hardware Components:**
- Flight Controller: Any ArduPilot-compatible controller
- Servo System: Simple on/off servos or motor controllers
- Basic sensor suite with GPS and compass

**Parameter Configuration:**
```
# OnOff Servo Configuration
SERVO_PITCH_TYPE = 1                # OnOff servo for pitch axis
SERVO_YAW_TYPE = 1                  # OnOff servo for yaw axis

# OnOff Control Parameters (Source: AntennaTracker/Parameters.cpp:94-128)
ONOFF_YAW_RATE = 9.0                # Yaw rate in degrees/second
ONOFF_PITCH_RATE = 1.0              # Pitch rate in degrees/second (slower for elevation)
ONOFF_YAW_MINT = 0.1                # Minimum yaw movement time
ONOFF_PITCH_MINT = 0.1              # Minimum pitch movement time

# Movement Limits
PITCH_MIN = -30                     # Practical pitch limits for OnOff
PITCH_MAX = 60                      # Practical pitch limits for OnOff  
YAW_RANGE = 360                     # Full rotation capability

# No PID tuning needed for OnOff servos
# Movement controlled by rate and minimum time parameters
```

### Example 4: Continuous Rotation Configuration

**Hardware Components:**
- Flight Controller: Standard ArduPilot-compatible
- Servo System: Continuous rotation servos (modified servos or CR servos)
- Standard sensor suite

**Parameter Configuration:**
```  
# Continuous Rotation Servo Configuration
SERVO_PITCH_TYPE = 2                # Continuous rotation for pitch
SERVO_YAW_TYPE = 2                  # Continuous rotation for yaw

# Standard PID Configuration for CR Servos
PITCH2SRV_P = 0.075                 # Moderate proportional gain
PITCH2SRV_I = 0.015                 # Moderate integral gain
PITCH2SRV_D = 0.000                 # Start with no derivative
PITCH2SRV_IMAX = 3000               # Moderate integral limit

YAW2SRV_P = 0.075                   # Moderate proportional gain
YAW2SRV_I = 0.015                   # Moderate integral gain
YAW2SRV_D = 0.000                   # Start with no derivative
YAW2SRV_IMAX = 3000                 # Moderate integral limit

# Movement Parameters
YAW_RANGE = 360                     # Full continuous rotation
PITCH_MIN = -90                     # Full pitch range
PITCH_MAX = 90                      # Full pitch range
```

## Integration Guide

### Hardware Setup Procedure

#### Step 1: Flight Controller Installation

**Safety Warning:** Always disconnect power when making connections. Ensure proper grounding and use appropriate gauged wire for servo power.

1. **Mount Flight Controller on Moving Platform**
   - **Critical:** The flight controller must be mounted on the rotating/tilting portion of the antenna tracker
   - Default orientation: Forward direction points in antenna beam direction
   - If non-standard mounting is used, configure `AHRS_ORIENTATION` parameter accordingly

   **Source:** `AntennaTracker/AntennaTracker.txt:88-101`

2. **Servo Connections**
   - **Yaw Servo:** Connect to flight controller output channel 1 (typically SERVO1)
   - **Pitch Servo:** Connect to flight controller output channel 2 (typically SERVO2)
   - **Power:** Ensure adequate power supply for servo requirements (typically 5V-6V, 2A+)

3. **Sensor Integration**
   - **GPS:** Mount with clear sky view, away from metal interference
   - **Compass:** Mount external compass away from power wires and metal components
   - **IMU:** Internal to flight controller, ensure secure mounting to minimize vibration

#### Step 2: Servo Configuration and Calibration

**Position Servo Setup** (Source: `AntennaTracker/servos.cpp:55-97`)

1. **PWM Range Calibration**
   ```
   # Determine actual servo PWM ranges
   # Connect to flight controller with ground control station
   # Manually set servo outputs and measure mechanical movement
   
   # For yaw servo (typically HS-645MG or equivalent):
   SERVO1_MIN = 680    # Adjust for your servo's actual minimum
   SERVO1_MAX = 2380   # Adjust for your servo's actual maximum
   
   # For pitch servo:
   SERVO2_MIN = 640    # Adjust for your servo's actual minimum  
   SERVO2_MAX = 2540   # Adjust for your servo's actual maximum
   ```

2. **Servo Direction Verification**
   - **Yaw Direction:** Positive servo output should cause clockwise rotation (when viewed from above)
   - **Pitch Direction:** Positive servo output should cause upward elevation (pointing higher)
   - Use `SERVO1_REVERSED` and `SERVO2_REVERSED` parameters to correct direction if needed

3. **Mechanical Limit Configuration**
   ```
   # Set mechanical limits based on your antenna mount
   YAW_RANGE = 360        # Total yaw rotation capability (degrees)
   PITCH_MIN = -90        # Lowest pitch angle (negative = downward)
   PITCH_MAX = 90         # Highest pitch angle (positive = upward)
   ```

#### Step 3: PID Controller Tuning

**Source:** `AntennaTracker/Parameters.cpp:263-453`

**Starting Values for Different Servo Types:**

1. **High-Performance Servos (Metal gear, high torque):**
   ```
   PITCH2SRV_P = 0.100
   PITCH2SRV_I = 0.020
   PITCH2SRV_D = 0.000    # Start with zero, add carefully if needed
   
   YAW2SRV_P = 0.100
   YAW2SRV_I = 0.020  
   YAW2SRV_D = 0.000
   ```

2. **Standard Hobby Servos:**
   ```
   PITCH2SRV_P = 0.075
   PITCH2SRV_I = 0.015
   PITCH2SRV_D = 0.000
   
   YAW2SRV_P = 0.075
   YAW2SRV_I = 0.015
   YAW2SRV_D = 0.000
   ```

3. **Budget/Micro Servos:**
   ```
   PITCH2SRV_P = 0.050
   PITCH2SRV_I = 0.010
   PITCH2SRV_D = 0.000
   
   YAW2SRV_P = 0.050
   YAW2SRV_I = 0.010
   YAW2SRV_D = 0.000
   ```

**Tuning Procedure:**
1. Start with conservative values (lower P and I gains)
2. Gradually increase P gain until system responds adequately without oscillation
3. Add small amount of I gain to eliminate steady-state error
4. Only add D gain if needed to reduce overshoot (start with 0.001-0.005)

### Compass Calibration Procedures

**Critical Safety Note:** Compass calibration is essential for accurate tracking. Incorrect calibration will result in pointing errors or continuous drift.

**Source:** `AntennaTracker/AntennaTracker.txt:140-168`

#### Calibration Steps:

1. **Pre-Calibration Setup**
   - Assemble complete tracker with all equipment installed and powered
   - Ensure all wiring is secured and in final configuration
   - Verify external compass is mounted away from interference sources

2. **Live Calibration Procedure**
   ```
   # Using Mission Planner:
   1. Connect to AntennaTracker via ground control station
   2. Navigate to INITIAL SETUP → Compass
   3. Click "Live Calibration"
   4. Click "OK" to start 1-minute calibration window
   
   # Physical calibration process:
   - Rotate ENTIRE antenna tracker assembly (not just servos)
   - Move through all possible orientations in 3D space
   - Include rotations around all three axes
   - Continue for full 1-minute duration
   - Mission Planner will automatically update compass offsets
   ```

3. **Verification**
   - Check compass heading accuracy using known reference bearings
   - Verify smooth rotation without sudden heading jumps
   - Test at different pitch angles to ensure 3D calibration success

#### AHRS Orientation Setup

**Source:** `AntennaTracker/AntennaTracker.txt:92-95`

Configure `AHRS_ORIENTATION` based on flight controller mounting:

| Mounting Orientation | AHRS_ORIENTATION Value | Description |
|---------------------|----------------------|-------------|
| Standard (forward → antenna direction) | 0 | Default orientation |
| Rotated 45° clockwise | 1 | Yaw45 |
| Rotated 90° clockwise | 2 | Yaw90 |
| Rotated 135° clockwise | 3 | Yaw135 |
| Rotated 180° | 4 | Yaw180 |
| Component side down | 8 | Upside down |
| Custom orientations | 1-23 | See ArduPilot documentation |

### Communication Setup

#### MAVLink Configuration

**Source:** `AntennaTracker/Parameters.cpp:19-24, 173-180`

```
# Target Vehicle Configuration
SYSID_TARGET = 1              # Specific vehicle system ID (0 = auto-detect)

# Telemetry Update Rate  
MAV_UPDATE_RATE = 1           # 1Hz standard, 2Hz for high-performance
```

#### Ground Control Station Integration

**Using MAVProxy for Setup:**
```bash
# Connect to tracker
mavproxy.py --master /dev/ttyUSB0 --baudrate 57600

# Load tracker module
module load tracker
tracker set port /dev/ttyUSB1  # Radio connection to vehicle
tracker set baudrate 57600
tracker start
```

### Testing Procedures

**Source:** Based on `Tools/autotest/` framework integration

#### Functional Tests

1. **Power-On Self Test**
   - Verify GPS lock acquisition
   - Check compass calibration status
   - Confirm servo movement during initialization
   - Validate parameter loading from EEPROM

2. **Servo Response Test**
   ```
   # Manual servo test using ground control station
   1. Set tracker to MANUAL mode
   2. Command specific pitch/yaw angles
   3. Verify smooth servo movement
   4. Check for mechanical binding or oscillation
   5. Test full range of motion
   ```

3. **Tracking Accuracy Test**
   ```
   # Static target test
   1. Place target vehicle at known bearing/elevation
   2. Switch tracker to AUTO mode
   3. Verify antenna points to target within 2-5 degrees
   4. Move target to different position
   5. Confirm tracking follows target movement
   ```

#### Performance Validation

**Tracking Accuracy Metrics:**
- **Static Accuracy:** ±2-5 degrees typical with proper calibration
- **Dynamic Response:** 1-3 second response time for mode changes
- **Range Capability:** Limited by radio link quality, not tracker hardware

**Source:** Performance characteristics derived from control loop timing in `AntennaTracker/Tracker.cpp:50-67`

## Safety Considerations

### Operational Safety

**Critical Safety Warning:** Improperly configured antenna trackers can cause mechanical damage, injury, or interference with aircraft operations.

#### Pre-Operation Checklist

1. **Mechanical Safety**
   - Verify all mounting hardware is secure and properly torqued
   - Check servo horns and linkages for wear or damage
   - Ensure antenna mounting prevents dangerous swing radius
   - Confirm emergency stop capability (power disconnect)

2. **Electrical Safety**
   - Verify adequate power supply for servo peak current requirements
   - Check all connections for security and proper polarity
   - Ensure proper grounding of all equipment
   - Test emergency shutdown procedures

3. **RF Safety**
   - Verify antenna is securely mounted and properly terminated
   - Check RF power levels comply with local regulations
   - Ensure personnel cannot enter antenna near-field region during operation
   - Confirm automatic shutdown for lost vehicle contact

#### Failsafe Configuration

**Source:** Parameters derived from `AntennaTracker/Parameters.cpp` safety systems

```
# Safety Parameters
DISTANCE_MIN = 5                # Minimum tracking distance (prevents close tracking)
STARTUP_DELAY = 1.0            # Startup delay allows system stabilization
INITIAL_MODE = 1               # Start in STOP mode (safest for initial power-on)
SAFE_DISARM_PWM = 0           # Output zero PWM when disarmed

# Movement Limiting
YAW_SLEW_TIME = 2.0           # Prevents rapid yaw movements
PITCH_SLEW_TIME = 2.0         # Prevents rapid pitch movements
MIN_REVERSE_TIME = 1.0        # Ensures complete yaw reversals
```

### Hardware-Specific Safety Requirements

#### High-Power Antenna Systems

- **RF Exposure:** Maintain safe distances per FCC/ISED/regulatory guidelines
- **Mechanical Loads:** Ensure servo torque ratings exceed wind loading requirements
- **Emergency Stop:** Implement hardware-level emergency stop independent of flight controller
- **Monitoring:** Include current monitoring for servo overload detection

#### Mobile Installation Safety

- **Vehicle Integration:** Secure all components to prevent movement during transport
- **Power Management:** Include voltage monitoring and low-voltage protection
- **Communication:** Maintain reliable radio links with extended range capability
- **Regulatory Compliance:** Ensure mobile operation complies with local regulations

## Troubleshooting Guide

### Common Issues and Solutions

#### Issue: Antenna Does Not Track Target

**Symptoms:** Antenna remains stationary or moves to wrong position

**Diagnostic Steps:**
1. **Check MAVLink Connection**
   ```
   # Verify target vehicle messages are received
   # Check SYSID_TARGET parameter matches vehicle
   # Confirm MAV_UPDATE_RATE is appropriate (1-2 Hz)
   ```

2. **Verify GPS Position**
   - Confirm tracker GPS has valid 3D fix
   - Check `START_LATITUDE` and `START_LONGITUDE` if no GPS
   - Verify vehicle is broadcasting position data

3. **Compass Calibration**
   - Re-calibrate compass following proper procedure
   - Check for magnetic interference sources
   - Verify AHRS_ORIENTATION setting

#### Issue: Servo Oscillation or Instability

**Symptoms:** Continuous servo movement, oscillation, or erratic behavior

**Solutions:**
1. **PID Tuning**
   ```
   # Reduce gains if oscillating
   PITCH2SRV_P = 0.050    # Reduce from higher values
   YAW2SRV_P = 0.050      # Reduce from higher values
   
   # Reset integral term
   PITCH2SRV_I = 0.000    # Temporarily disable
   YAW2SRV_I = 0.000      # Temporarily disable
   ```

2. **Mechanical Issues**
   - Check for binding in mechanical linkages
   - Verify servo horns are secure
   - Ensure adequate servo power supply
   - Look for backlash in gearing

#### Issue: Incorrect Pointing Direction

**Symptoms:** Antenna points in wrong direction but tracks movement

**Solutions:**
1. **Servo Reversal**
   ```
   SERVO1_REVERSED = 1    # Reverse yaw direction
   SERVO2_REVERSED = 1    # Reverse pitch direction
   ```

2. **AHRS Orientation**
   - Verify flight controller mounting orientation
   - Adjust `AHRS_ORIENTATION` parameter accordingly
   - Re-calibrate compass after orientation changes

3. **Trim Adjustments**
   ```
   YAW_TRIM = 5.0        # Add offset for compass misalignment
   PITCH_TRIM = -2.0     # Add offset for mount misalignment
   ```

### Advanced Diagnostics

#### Parameter Verification

**Complete Parameter Audit for Professional Installation:**
```bash
# Download current parameters from tracker
param fetch

# Verify critical parameters
param show SYSID_TARGET
param show SERVO_PITCH_TYPE  
param show SERVO_YAW_TYPE
param show PITCH_MIN
param show PITCH_MAX
param show YAW_RANGE
param show AHRS_ORIENTATION

# Check PID tuning
param show PITCH2SRV_P
param show PITCH2SRV_I
param show YAW2SRV_P
param show YAW2SRV_I
```

#### Log Analysis

**Enable Comprehensive Logging:**
```
LOG_BITMASK = 127      # Enable all logging (ATTITUDE,GPS,RCIN,IMU,RCOUT,COMPASS,Battery)
```

**Key Log Messages for Troubleshooting:**
- **ATTITUDE:** Verify AHRS attitude calculation
- **GPS:** Check GPS position accuracy and satellite count
- **RCOUT:** Monitor servo output commands
- **COMPASS:** Analyze compass heading and consistency

## References

### Source Code Documentation
- **Primary Implementation:** `AntennaTracker/Tracker.cpp` - Main control loop and task scheduling
- **Servo Control Logic:** `AntennaTracker/servos.cpp` - Servo types and control algorithms
- **Parameter Definitions:** `AntennaTracker/Parameters.cpp` - All configurable parameters with @Param documentation
- **Parameter Headers:** `AntennaTracker/Parameters.h` - Parameter structure and data types
- **System Overview:** `AntennaTracker/AntennaTracker.txt` - Theory of operation and basic setup

### Parameter Reference Documentation
All parameter descriptions in this guide reference the comprehensive @Param documentation in `AntennaTracker/Parameters.cpp`, providing:
- Parameter ranges and units
- Default values and increment steps  
- User access levels (Standard, Advanced)
- Detailed descriptions of parameter effects

### Testing Framework Integration
Hardware integration procedures support the automated testing framework found in `Tools/autotest/`, enabling:
- Systematic hardware validation procedures
- Repeatable configuration verification
- Performance benchmarking capabilities
- Integration with continuous testing systems

### Related ArduPilot Documentation
- **AP_AHRS:** Attitude and Heading Reference System configuration
- **AP_GPS:** GPS receiver setup and configuration
- **SRV_Channels:** Servo output channel configuration and calibration
- **GCS_MAVLink:** Ground control station communication protocols

This comprehensive documentation provides the foundation for successful AntennaTracker hardware integration across diverse applications, from budget hobby installations to professional-grade tracking systems.