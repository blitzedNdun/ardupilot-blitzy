# AntennaTracker System Overview

## Overview

The ArduPilot AntennaTracker is a specialized autopilot system designed to automatically point directional antennas toward tracked vehicles in real-time. Built on the same ArduPilot architecture as other vehicle types, the AntennaTracker provides continuous line-of-sight communication by precisely controlling pan (yaw) and tilt (pitch) servo mechanisms to maintain optimal antenna orientation.

**Source: AntennaTracker/Tracker.h:58-232, AntennaTracker/Tracker.cpp:160-166**

### Primary Capabilities

- **Real-time Vehicle Tracking**: Maintains antenna orientation toward moving vehicles using GPS position data and sensor fusion
- **Multiple Control Modes**: Supports manual, automatic, guided, scan, and servo test operational modes
- **Servo Control**: Precision control of yaw and pitch servos with PID feedback loops and configurable limits
- **Communication Integration**: Full MAVLink 2.0 support for ground control station communication and telemetry
- **Safety Systems**: Comprehensive pre-arm checks, safety switch integration, and failsafe mechanisms
- **Multi-Sensor Fusion**: Integrates GPS, compass, barometer, and IMU data for accurate position estimation

### Business Value

The AntennaTracker enables reliable long-range communication links for autonomous vehicle operations by:
- Maximizing communication range through optimal antenna pointing
- Reducing communication dropouts during vehicle missions
- Supporting automated mission operations without manual antenna adjustment
- Providing redundant communication paths for safety-critical applications

### Architecture Integration

The AntennaTracker integrates seamlessly with the ArduPilot ecosystem:
- **Hardware Compatibility**: Runs on standard ArduPilot flight controllers (CubePilot, Pixhawk)
- **Ground Station Support**: Compatible with Mission Planner, QGroundControl, and MAVProxy
- **Telemetry Integration**: Receives vehicle position data via MAVLink from tracked vehicles
- **Parameter System**: Full configuration through standard ArduPilot parameter interface

## Architecture

### System Architecture Diagram

```mermaid
classDiagram
    class AP_Vehicle {
        <<abstract>>
        +setup()
        +loop()
        +set_mode()
        +load_parameters()
    }
    
    class Tracker {
        -Parameters g
        -nav_status: NavStatus
        -vehicle: VehicleState
        -Mode* mode
        +update_tracking()
        +update_ahrs()
        +read_radio()
        +update_GPS()
        +arm_servos()
        +disarm_servos()
    }
    
    class NavStatus {
        +bearing: float
        +distance: float
        +pitch: float
        +angle_error_pitch: float
        +angle_error_yaw: float
        +altitude_offset: float
        +manual_control_yaw: bool
        +manual_control_pitch: bool
    }
    
    class Mode {
        <<abstract>>
        +update()
        +requires_armed_servos()
        +number()
        +name()
    }
    
    class ModeAuto {
        +update()
    }
    
    class ModeManual {
        +update()
    }
    
    class ModeScan {
        +update()
    }
    
    class ModeGuided {
        -_target_att: Quaternion
        +update()
    }
    
    class ModeServoTest {
        +set_servo(servo_num, pwm_us)
    }
    
    class ModeStop {
        +update()
    }
    
    class Parameters {
        +pidPitch2Srv: AC_PID
        +pidYaw2Srv: AC_PID
        +start_latitude: AP_Float
        +start_longitude: AP_Float
        +yaw_range: AP_Int16
        +pitch_min: AP_Int16
        +pitch_max: AP_Int16
    }
    
    AP_Vehicle <|-- Tracker
    Tracker --> NavStatus
    Tracker --> Parameters
    Tracker --> Mode
    Mode <|-- ModeAuto
    Mode <|-- ModeManual
    Mode <|-- ModeScan
    Mode <|-- ModeGuided
    Mode <|-- ModeServoTest
    Mode <|-- ModeStop
```

**Source: AntennaTracker/Tracker.h:58-232, AntennaTracker/mode.h:15-89**

### Control Flow Architecture

```mermaid
flowchart TD
    A[Tracker Main Loop<br/>50Hz Scheduler] --> B[Read Radio Input]
    A --> C[Update AHRS<br/>Attitude & Heading]
    A --> D[Update GPS Position]
    A --> E[Update Tracking Logic]
    
    E --> F{Vehicle Location Valid?}
    F -->|Yes| G[Calculate Bearing & Distance]
    F -->|No| H[Use Position Estimate]
    
    G --> I[Update Navigation Status]
    H --> I
    
    I --> J{Current Mode?}
    J -->|Manual| K[Apply RC Input to Servos]
    J -->|Auto| L[Point at Vehicle Position]
    J -->|Scan| M[Execute Scan Pattern]
    J -->|Guided| N[Point at Commanded Target]
    J -->|Stop| O[Hold Current Position]
    J -->|ServoTest| P[Apply Test Commands]
    
    K --> Q[Calculate PID Output]
    L --> Q
    M --> Q
    N --> Q
    O --> Q
    P --> R[Direct PWM Output]
    
    Q --> S[Apply Servo Limits]
    R --> S
    S --> T[Output to Servos]
    
    T --> U[Update Telemetry]
    U --> V[Log Data]
```

**Source: AntennaTracker/tracking.cpp:214-250, AntennaTracker/mode.cpp:25-150**

### Task Scheduling Architecture

```mermaid
gantt
    title AntennaTracker Task Schedule
    dateFormat X
    axisFormat %s
    
    section High Priority (50Hz)
    Update AHRS        :0, 20
    Read Radio         :0, 20
    Update Tracking    :0, 20
    
    section Medium Priority (10Hz)
    Update GPS         :0, 100
    Update Compass     :0, 100
    Battery Monitor    :0, 100
    Barometer Update   :0, 100
    
    section Low Priority (1Hz)
    One Second Loop    :0, 1000
    Stats Update       :0, 1000
    
    section Optional (10Hz)
    Logging Loop       :0, 100
```

**Source: AntennaTracker/Tracker.cpp:50-67**

## Key Components

### Tracker Class - Main System Orchestrator

The `Tracker` class serves as the central coordinator for all antenna tracking operations, inheriting from `AP_Vehicle` to integrate with the ArduPilot framework.

**Source: AntennaTracker/Tracker.h:58-232**

**Key Responsibilities:**
- **System Initialization**: Configures all subsystems during `init_ardupilot()` startup
- **Mode Management**: Handles transitions between operational modes with safety validation
- **Sensor Integration**: Coordinates data from GPS, IMU, compass, and barometer
- **Servo Control**: Commands pitch and yaw servos through PID control loops
- **Communication**: Manages MAVLink telemetry and ground control station interface

**Critical Data Structures:**
```cpp
// Navigation state tracking vehicle position and orientation
struct NavStatus {
    float bearing;                  // bearing to vehicle in centi-degrees
    float distance;                 // distance to vehicle in meters
    float pitch;                    // pitch angle to vehicle in degrees
    float angle_error_pitch;        // pitch error in centi-degrees
    float angle_error_yaw;          // yaw error in centi-degrees
    float alt_difference_baro;      // altitude difference via barometer
    float altitude_offset;          // calibration offset for altitude alignment
    bool manual_control_yaw    : 1; // manual yaw override active
    bool manual_control_pitch  : 1; // manual pitch override active
} nav_status;

// Vehicle state estimation when telemetry is lost
struct {
    bool location_valid;            // valid position data available
    Location location;              // current vehicle position
    Location location_estimate;     // estimated position during comm loss
    uint32_t last_update_us;        // timestamp of last position update
    Vector3f vel;                   // vehicle velocity vector
    int32_t relative_alt;           // relative altitude in cm
} vehicle;
```

**Source: AntennaTracker/Tracker.h:109-134**

### Mode System - Behavioral Strategy Pattern

The AntennaTracker implements multiple operational modes through a strategy pattern, enabling different tracking behaviors based on mission requirements.

**Source: AntennaTracker/mode.h:15-89, AntennaTracker/mode.cpp:25-150**

#### ModeAuto - Autonomous Tracking
Automatically points the antenna toward the tracked vehicle's last known position.

```cpp
void ModeAuto::update() 
{
    if (tracker.vehicle.location_valid) {
        // Point directly at vehicle
        update_auto();
    } else if (tracker.target_set || (tracker.g.auto_opts.get() & 1)) {
        // Scan for lost vehicle
        update_scan();
    }
}
```

**Source: AntennaTracker/mode_auto.cpp:13-21**

#### ModeManual - Direct RC Control
Provides direct pilot control over antenna positioning through RC transmitter inputs.

```cpp
void ModeManual::update()
{
    // Map RC inputs directly to servo outputs
    SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, 
                                RC_Channels::rc_channel(CH_YAW)->get_radio_in());
    SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, 
                                RC_Channels::rc_channel(CH_PITCH)->get_radio_in());
}
```

**Source: AntennaTracker/mode_manual.cpp:13-19**

#### ModeScan - Search Pattern
Executes systematic scan patterns to locate lost vehicles or survey areas.

**Source: AntennaTracker/mode_scan.cpp:13-15**

#### ModeGuided - External Command Interface
Accepts external positioning commands from ground control stations or companion computers.

**Source: AntennaTracker/mode_guided.cpp:13-35**

### Navigation and Tracking Algorithms

The tracking system combines multiple data sources to maintain accurate antenna pointing:

#### Position Estimation
```cpp
void Tracker::update_vehicle_pos_estimate()
{
    // Use velocity integration when GPS data is stale
    if (vehicle.location_valid) {
        float dt = (AP_HAL::micros() - vehicle.last_update_us) * 1.0e-6f;
        if (dt < TRACKING_TIMEOUT_SEC) {
            // Extrapolate position using last known velocity
            location_update(vehicle.location_estimate, 
                          vehicle.vel.x * dt, vehicle.vel.y * dt);
        }
    }
}
```

**Source: AntennaTracker/tracking.cpp:25-45**

#### Bearing and Distance Calculation
```cpp
void Tracker::update_bearing_and_distance()
{
    Location target_location = vehicle.location_valid ? 
                               vehicle.location : vehicle.location_estimate;
    
    nav_status.bearing = get_bearing_cd(current_loc, target_location);
    nav_status.distance = get_distance(current_loc, target_location);
    nav_status.pitch = degrees(atan2f(alt_difference, nav_status.distance));
}
```

**Source: AntennaTracker/tracking.cpp:107-125**

### Servo Control System

The servo control system provides precise antenna positioning through PID feedback control with multiple drive modes.

**Source: AntennaTracker/servos.cpp:25-250**

#### PID Position Control
```cpp
void Tracker::update_pitch_position_servo()
{
    float pid_output = g.pidPitch2Srv.update_error(nav_status.angle_error_pitch, G_Dt);
    
    // Apply servo limits and integrator reset on saturation
    pid_output = constrain_float(pid_output, 
                                g.pitch_min * 0.01f, g.pitch_max * 0.01f);
    
    if (!pitch_servo_out_filt_init) {
        pitch_servo_out_filt.apply(pid_output, G_Dt);
        pitch_servo_out_filt_init = true;
    }
    
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 
                                   pitch_servo_out_filt.get() * 4500);
}
```

**Source: AntennaTracker/servos.cpp:85-110**

#### Servo Drive Modes
- **Position Mode**: Closed-loop PID control to absolute angular positions
- **On/Off Mode**: Bang-bang control for maximum slew rate positioning
- **Continuous Rotation Mode**: Variable speed control for continuous rotation servos

**Source: AntennaTracker/defines.h:6-10**

### Communication and Telemetry

The AntennaTracker provides comprehensive MAVLink 2.0 integration for ground control station communication and vehicle position updates.

#### MAVLink Message Processing
```cpp
void GCS_MAVLINK_Tracker::handle_message(const mavlink_message_t &msg)
{
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
        tracker.tracking_update_position(msg);
        break;
    case MAVLINK_MSG_ID_SCALED_PRESSURE:
        tracker.tracking_update_pressure(msg);
        break;
    case MAVLINK_MSG_ID_MANUAL_CONTROL:
        tracker.tracking_manual_control(msg);
        break;
    }
}
```

**Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:150-200**

#### Telemetry Streaming
The system provides real-time telemetry including:
- Navigation controller output (bearing, distance, pitch errors)
- PID tuning data for servo control analysis
- Global position and system status
- Available flight modes and current mode status

**Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:75-125**

## Integration Guide

### Hardware Setup and Configuration

#### Required Hardware Components
- **Flight Controller**: Any ArduPilot-compatible autopilot (CubePilot, Pixhawk series)
- **Antenna Mount**: Pan-tilt mechanism with two servo outputs for yaw and pitch control
- **Servos**: Standard hobby servos with 90-180° travel range
- **GPS Module**: For tracker position reference and home location setting
- **Power Supply**: External 5V power recommended for high-torque servos
- **Telemetry Radio**: For receiving vehicle position data via MAVLink

**Source: AntennaTracker/AntennaTracker.txt:1-50**

#### Wiring Configuration
```
Flight Controller Connections:
- SERVO1 (CH_YAW): Yaw/Azimuth servo control
- SERVO2 (CH_PITCH): Pitch/Elevation servo control  
- GPS Port: UBLOX or NMEA GPS module
- TELEM1/2: Telemetry radio for MAVLink communication
- RC Input: Optional RC receiver for manual control
```

**Source: AntennaTracker/config.h:15-21**

### Software Configuration

#### Initial Parameter Setup
```bash
# Set vehicle type to AntennaTracker
SYSID_THISMAV = 2

# Configure servo channels
SERVO1_FUNCTION = 10  # Yaw/Tracker_Yaw
SERVO2_FUNCTION = 11  # Pitch/Tracker_Pitch

# Set mechanical limits (degrees * 100)
YAW_RANGE = 36000     # ±180° yaw travel
PITCH_MIN = -9000     # -90° minimum pitch
PITCH_MAX = 9000      # +90° maximum pitch

# Configure tracking behavior
DISTANCE_MIN = 5.0    # Minimum tracking distance (meters)
SYSID_TARGET = 1      # MAVLink system ID of tracked vehicle
```

**Source: AntennaTracker/Parameters.h:25-45, AntennaTracker/config.h:22-47**

#### PID Controller Configuration
The tracker uses separate PID controllers for yaw and pitch servo control:

```cpp
// Default PID gains for servo control
AC_PID pidPitch2Srv(0.2f, 0.0f, 0.0f);  // P=0.2, I=0.0, D=0.0
AC_PID pidYaw2Srv(0.2f, 0.0f, 0.0f);    // P=0.2, I=0.0, D=0.0
```

**Source: AntennaTracker/Parameters.h:60-65**

**PID Tuning Guidelines:**
- Start with P=0.2, I=0.0, D=0.0 for initial testing
- Increase P gain for faster response, reduce if oscillation occurs  
- Add I gain only if steady-state error exists
- Use D gain sparingly to reduce overshoot

### Ground Control Station Integration

#### MAVProxy Configuration
```bash
# Start MAVProxy with tracker module
mavproxy.py --master /dev/ttyUSB0 --baudrate 57600
module load tracker
tracker set port /dev/ttyUSB0
tracker set baudrate 57600
tracker start
```

**Source: AntennaTracker/AntennaTracker.txt:75-90**

#### Mission Planner Setup
1. Connect to AntennaTracker via telemetry link
2. Navigate to Config/Tuning → Antenna Tracker
3. Configure servo limits and PID parameters
4. Perform compass calibration and leveling
5. Set home position for tracker location

### Vehicle Integration

The tracked vehicle must be configured to stream position data to the antenna tracker:

```bash
# Vehicle parameter configuration
SR1_POSITION = 4      # Stream position at 4Hz
SR1_RAW_SENSORS = 2   # Stream sensor data at 2Hz
SYSID_MYGCS = 255     # Accept GCS from any system ID
```

**Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:25-50**

## Configuration Parameters

### Core Tracking Parameters

| Parameter | Type | Default | Description | Range |
|-----------|------|---------|-------------|-------|
| **SYSID_TARGET** | INT8 | 1 | MAVLink system ID of vehicle to track | 1-255 |
| **YAW_RANGE** | INT16 | 36000 | Maximum yaw travel in centi-degrees | 0-36000 |
| **PITCH_MIN** | INT16 | -9000 | Minimum pitch angle in centi-degrees | -9000-0 |
| **PITCH_MAX** | INT16 | 9000 | Maximum pitch angle in centi-degrees | 0-9000 |
| **DISTANCE_MIN** | FLOAT | 5.0 | Minimum tracking distance in meters | 0-100 |

**Source: AntennaTracker/Parameters.h:25-40**

### Servo Control Parameters

| Parameter | Type | Default | Description | Range |
|-----------|------|---------|-------------|-------|
| **PITCH2SRV_P** | FLOAT | 0.2 | Pitch servo proportional gain | 0-3.0 |
| **PITCH2SRV_I** | FLOAT | 0.0 | Pitch servo integral gain | 0-3.0 |
| **PITCH2SRV_D** | FLOAT | 0.0 | Pitch servo derivative gain | 0-0.4 |
| **YAW2SRV_P** | FLOAT | 0.2 | Yaw servo proportional gain | 0-3.0 |
| **YAW2SRV_I** | FLOAT | 0.0 | Yaw servo integral gain | 0-3.0 |
| **YAW2SRV_D** | FLOAT | 0.0 | Yaw servo derivative gain | 0-0.4 |

**Source: AntennaTracker/Parameters.h:60-75**

### Safety and Operational Parameters

| Parameter | Type | Default | Description | Range |
|-----------|------|---------|-------------|-------|
| **INITIAL_MODE** | INT8 | 0 | Mode to enter on startup | 0-10 |
| **STARTUP_DELAY** | INT16 | 0 | Delay before servo movement (seconds) | 0-30 |
| **AUTO_OPTIONS** | INT8 | 0 | Autonomous mode behavior options | 0-255 |
| **SERVO_PITCH_TYPE** | INT8 | 0 | Pitch servo drive type (Position/OnOff/CR) | 0-2 |
| **SERVO_YAW_TYPE** | INT8 | 0 | Yaw servo drive type (Position/OnOff/CR) | 0-2 |

**Source: AntennaTracker/Parameters.h:45-60**

### Logging Configuration

| Parameter | Type | Default | Description | Bitmask |
|-----------|------|---------|-------------|---------|
| **LOG_BITMASK** | INT32 | 176126 | Enable specific log message types | See below |

**Logging Bitmask Values:**
- ATTITUDE (1): Vehicle attitude and servo positions
- GPS (2): GPS position and status data  
- RCIN (4): RC receiver input values
- IMU (8): Inertial measurement unit data
- RCOUT (16): Servo output PWM values
- COMPASS (32): Compass heading and health
- CURRENT (64): Battery voltage and current

**Source: AntennaTracker/config.h:54-63, AntennaTracker/defines.h:28-35**

## Testing Procedures

### Pre-Flight Testing and Calibration

#### 1. Compass Calibration
```bash
# Using Mission Planner
1. Connect to tracker via telemetry
2. Navigate to Initial Setup → Mandatory Hardware → Compass
3. Click "Live Calibration" 
4. Rotate tracker slowly in all axes for 60 seconds
5. Verify declination and orientation settings
```

**Source: AntennaTracker/AntennaTracker.txt:45-55**

#### 2. Servo Range and Direction Testing
```bash
# Using MAVProxy
mode SERVOTEST
servo set 1 1500  # Center yaw servo
servo set 2 1500  # Center pitch servo
servo set 1 1100  # Test yaw minimum
servo set 1 1900  # Test yaw maximum  
servo set 2 1100  # Test pitch minimum
servo set 2 1900  # Test pitch maximum
```

**Source: AntennaTracker/mode_servotest.cpp:13-25**

#### 3. Home Position Setting
```bash
# Set current location as home
arm throttle
level
disarm
```

**Source: AntennaTracker/AntennaTracker.txt:60-65**

### Software-in-the-Loop (SITL) Testing

#### Starting SITL Simulation
```bash
# Terminal 1: Start AntennaTracker SITL
cd ArduPilot/Tools/autotest
./sim_tracker.py --console --map

# Terminal 2: Start simulated vehicle to track
./sim_arduplane.py --console --map --aircraft plane

# Terminal 3: Connect MAVProxy to tracker
mavproxy.py --master tcp:127.0.0.1:5770 --console
```

**Source: AntennaTracker/AntennaTracker.txt:95-110**

#### SITL Test Scenarios
1. **Stationary Vehicle Tracking**: Verify antenna points to static GPS coordinate
2. **Moving Vehicle Tracking**: Test continuous tracking of vehicle in motion
3. **Communication Loss Recovery**: Validate position estimation during telemetry gaps
4. **Mode Transition Testing**: Test switches between Manual/Auto/Scan modes
5. **Servo Limit Testing**: Verify mechanical limits prevent over-rotation

### Hardware-in-the-Loop (HIL) Validation

#### Test Configuration
```python
# HIL test setup for antenna tracker validation
import pymavlink

# Connect to hardware tracker
tracker = mavutil.mavlink_connection('/dev/ttyUSB0', baud=57600)

# Send simulated vehicle positions
for waypoint in test_mission:
    # Send GLOBAL_POSITION_INT message
    tracker.mav.global_position_int_send(
        int(time.time() * 1000),  # timestamp
        waypoint.lat,             # latitude
        waypoint.lon,             # longitude  
        waypoint.alt,             # altitude
        waypoint.relative_alt,    # relative altitude
        0, 0, 0,                  # velocity components
        65535                     # heading
    )
    time.sleep(0.25)  # 4Hz update rate
```

#### Performance Validation Criteria
- **Tracking Accuracy**: ±2° pointing error under normal conditions
- **Response Time**: <500ms response to position updates
- **Servo Smoothness**: No oscillation or chattering in position mode
- **Communication Resilience**: Graceful handling of 5+ second telemetry gaps
- **Safety Compliance**: Proper servo disarming on safety switch activation

**Source: AntennaTracker/tracking.cpp:214-250**

### Field Testing Procedures

#### Range Testing Protocol
1. Set up tracker at known GPS coordinates
2. Deploy vehicle at measured distances (100m, 500m, 1km, 5km)
3. Verify antenna pointing accuracy using compass bearing measurements
4. Test tracking during vehicle movement at various speeds
5. Validate communication link quality throughout operational range

#### Environmental Testing
- **Temperature Range**: -20°C to +60°C operational testing
- **Vibration Tolerance**: Mount stability during high-wind conditions  
- **Power Consumption**: Measure current draw under various servo loads
- **Electromagnetic Interference**: Test near high-power transmitters

### Troubleshooting Common Issues

#### GPS Lock Problems
```bash
# Check GPS status
gps
# Expected: 3D Fix, >6 satellites, HDOP <2.0

# Force GPS reinitialization
param set GPS_TYPE 1
reboot
```

#### Servo Movement Issues
```bash
# Verify servo channel assignments
param show SERVO1_FUNCTION  # Should be 10 (Tracker_Yaw)
param show SERVO2_FUNCTION  # Should be 11 (Tracker_Pitch)

# Check servo limits
param show PITCH_MIN    # Should be negative value
param show PITCH_MAX    # Should be positive value
param show YAW_RANGE    # Should be 36000 for full rotation
```

#### Communication Link Problems
```bash
# Verify MAVLink system IDs
param show SYSID_THISMAV  # Tracker system ID (default 2)
param show SYSID_TARGET   # Vehicle system ID to track (default 1)

# Check telemetry stream rates
param show SR1_POSITION   # Should be >0 for position updates
```

**Source: AntennaTracker/Parameters.h:25-75, AntennaTracker/GCS_MAVLink_Tracker.cpp:25-75**

## References and Source Code Citations

### Primary Implementation Files
- **AntennaTracker/Tracker.h:58-232** - Main Tracker class definition and interfaces
- **AntennaTracker/Tracker.cpp:50-166** - Core system scheduling and lifecycle management  
- **AntennaTracker/system.cpp:6-254** - System initialization and configuration procedures
- **AntennaTracker/tracking.cpp:25-250** - Vehicle tracking algorithms and servo control logic
- **AntennaTracker/mode.h:15-89** - Abstract mode interface and concrete mode implementations
- **AntennaTracker/Parameters.h:25-75** - Complete parameter definitions and PID controller setup

### Mode Implementation Files  
- **AntennaTracker/mode_auto.cpp:13-21** - Autonomous vehicle tracking mode
- **AntennaTracker/mode_manual.cpp:13-19** - Direct RC control mode
- **AntennaTracker/mode_guided.cpp:13-35** - External command interface mode
- **AntennaTracker/mode_scan.cpp:13-15** - Search pattern scanning mode
- **AntennaTracker/mode_servotest.cpp:13-25** - Servo testing and calibration mode

### Communication and Control Files
- **AntennaTracker/GCS_MAVLink_Tracker.cpp:75-200** - MAVLink protocol implementation
- **AntennaTracker/servos.cpp:25-250** - Servo control system with PID feedback
- **AntennaTracker/sensors.cpp:25-125** - GPS, compass, and AHRS sensor integration
- **AntennaTracker/radio.cpp:13-19** - RC receiver input processing

### Configuration Files
- **AntennaTracker/config.h:6-68** - Compile-time configuration defaults
- **AntennaTracker/defines.h:6-42** - System constants and enumeration definitions
- **AntennaTracker/AntennaTracker.txt:1-110** - User manual and setup procedures

This comprehensive documentation provides complete coverage of the AntennaTracker system architecture, implementation details, and operational procedures, enabling developers and operators to effectively understand, configure, and maintain antenna tracking systems within the ArduPilot ecosystem.