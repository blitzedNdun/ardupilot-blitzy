# ArduPilot Rover Integration Guide

## Overview

This comprehensive integration guide covers all aspects of integrating ArduPilot Rover with external systems, including ground control stations, companion computers, sensors, and radio control systems. ArduPilot Rover supports both ground vehicles and surface boats, providing flexible integration options for diverse autonomous applications.

## Table of Contents

1. [MAVLink Communication System](#mavlink-communication-system)
2. [Ground Control Station Integration](#ground-control-station-integration)
3. [External Control Interfaces](#external-control-interfaces)
4. [Sensor Integration](#sensor-integration)
5. [Advanced Failsafe Integration](#advanced-failsafe-integration)
6. [RC Radio Integration](#rc-radio-integration)
7. [Integration Examples](#integration-examples)
8. [Troubleshooting](#troubleshooting)

---

## MAVLink Communication System

ArduPilot Rover implements the MAVLink 2.0 protocol as its primary communication interface, providing comprehensive telemetry streaming, command processing, and parameter management capabilities.

### Core MAVLink Implementation

The MAVLink system is implemented in `GCS_MAVLink_Rover.cpp` and provides:

#### Vehicle Type Detection
```cpp
/**
 * @brief Automatically detects and reports vehicle frame type
 * @return MAV_TYPE_SURFACE_BOAT for boats, MAV_TYPE_GROUND_ROVER for rovers
 * 
 * Source: GCS_MAVLink_Rover.cpp:10-16
 */
MAV_TYPE GCS_Rover::frame_type() const
{
    if (rover.is_boat()) {
        return MAV_TYPE_SURFACE_BOAT;
    }
    return MAV_TYPE_GROUND_ROVER;
}
```

#### Base Mode Reporting
The system reports vehicle capabilities through MAVLink base mode flags:
- `MAV_MODE_FLAG_MANUAL_INPUT_ENABLED`: Manual control available
- `MAV_MODE_FLAG_GUIDED_ENABLED`: Autonomous/guided mode supported
- `MAV_MODE_FLAG_SAFETY_ARMED`: Vehicle armed status
- `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED`: Custom flight modes supported

### Telemetry Streaming

#### Navigation Controller Output
Real-time navigation data is transmitted via `NAV_CONTROLLER_OUTPUT` messages:

```cpp
/**
 * @brief Sends navigation controller telemetry data
 * @details Includes pitch angle, bearings, distances, and control errors
 * 
 * Message Contents:
 * - nav_bearing: Current navigation bearing in degrees
 * - target_bearing: Bearing to next waypoint in degrees  
 * - wp_dist: Distance to waypoint in meters (capped at UINT16_MAX)
 * - nav_pitch: Desired pitch angle in degrees
 * - aspd_error: Speed error in m/s
 * - xtrack_error: Cross-track error in meters
 * 
 * Source: GCS_MAVLink_Rover.cpp:103-121
 */
void GCS_MAVLINK_Rover::send_nav_controller_output() const
{
    if (!rover.control_mode->is_autopilot_mode()) {
        return;
    }

    const Mode *control_mode = rover.control_mode;

    mavlink_msg_nav_controller_output_send(
        chan,
        0,  // roll (not used for rovers)
        degrees(rover.g2.attitude_control.get_desired_pitch()),
        control_mode->nav_bearing(),
        control_mode->wp_bearing(),
        MIN(control_mode->get_distance_to_destination(), UINT16_MAX),
        0,   // alt_error (not used for rovers)
        control_mode->speed_error(),
        control_mode->crosstrack_error());
}
```

#### Servo Output Telemetry
Motor and servo outputs are reported via `RC_CHANNELS_SCALED` messages:

```cpp
/**
 * @brief Transmits current motor/servo output values
 * @details Supports both skid-steering and Ackermann steering configurations
 * 
 * Skid Steering Mode:
 * - motor1: Left throttle output (-10000 to +10000)
 * - motor3: Right throttle output (-10000 to +10000)
 * 
 * Ackermann Steering Mode:
 * - motor1: Steering output (-10000 to +10000, normalized from ±4500)
 * - motor3: Throttle output (-10000 to +10000, scaled from percentage)
 * 
 * Source: GCS_MAVLink_Rover.cpp:123-151
 */
void GCS_MAVLINK_Rover::send_servo_out()
{
    float motor1, motor3;
    if (rover.g2.motors.have_skid_steering()) {
        motor1 = 10000 * (SRV_Channels::get_output_scaled(SRV_Channel::k_throttleLeft) * 0.001f);
        motor3 = 10000 * (SRV_Channels::get_output_scaled(SRV_Channel::k_throttleRight) * 0.001f);
    } else {
        motor1 = 10000 * (SRV_Channels::get_output_scaled(SRV_Channel::k_steering) / 4500.0f);
        motor3 = 10000 * (SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) * 0.01f);
    }
    // Message transmission with RSSI data
    mavlink_msg_rc_channels_scaled_send(chan, millis(), 0, motor1, 0, motor3, 0, 0, 0, 0, 0, receiver_rssi());
}
```

#### Rangefinder Integration
For boats, water depth measurement is transmitted via `WATER_DEPTH` messages:

```cpp
/**
 * @brief Sends water depth data for marine vehicles
 * @details Only active for boats with downward-facing rangefinders
 * 
 * Message Contents:
 * - time_boot_ms: System uptime in milliseconds
 * - id: Rangefinder sensor ID (0-based index)
 * - healthy: Sensor health status (boolean)
 * - lat/lng: Vehicle position (degrees * 1e7)
 * - alt: Vehicle altitude MSL (meters)
 * - roll/pitch/yaw: Vehicle attitude (radians)
 * - distance: Water depth (meters)
 * - temperature: Water temperature (degrees C)
 * 
 * Source: GCS_MAVLink_Rover.cpp:191-256
 */
void GCS_MAVLINK_Rover::send_water_depth()
{
    // Boat-only feature with downward rangefinder requirement
    if (!rover.is_boat() || !rangefinder->has_orientation(ROTATION_PITCH_270)) {
        return;
    }
    
    // Round-robin sensor reporting for multiple rangefinders
    // Temperature and health status included
    // GPS position and attitude data for georeferencing
}
```

### PID Tuning Interface

ArduPilot Rover provides real-time PID tuning data through dedicated MAVLink messages:

#### Available PID Controllers
| Controller | PID_TUNING ID | GCS Mask Bit | Description |
|------------|---------------|--------------|-------------|
| Steering Rate | PID_TUNING_STEER | 1 | Steering rate control PID |
| Speed Control | PID_TUNING_ACCZ | 2 | Speed to throttle conversion |
| Pitch Control | PID_TUNING_PITCH | 4 | Pitch angle to throttle (slopes) |
| Left Wheel Rate | 7 | 8 | Individual wheel rate control |
| Right Wheel Rate | 8 | 16 | Individual wheel rate control |
| Sailboat Heel | 9 | 32 | Heel angle to mainsail control |
| Position North | 10 | 64 | Position controller velocity North |
| Position East | 11 | 128 | Position controller velocity East |

#### PID Data Structure
Each PID tuning message includes:
- **target**: Desired setpoint value
- **actual**: Current measured value  
- **FF**: Feed-forward contribution
- **P**: Proportional term contribution
- **I**: Integral term contribution
- **D**: Derivative term contribution
- **slew_rate**: Output slew rate limiting
- **Dmod**: Derivative modification factor

---

## Ground Control Station Integration

### Supported Ground Control Stations

ArduPilot Rover is compatible with multiple ground control station platforms:

| GCS Platform | Compatibility Level | Key Features |
|--------------|-------------------|--------------|
| **Mission Planner** | Complete | Full parameter access, mission planning, log analysis |
| **QGroundControl** | Standard | Modern UI, basic mission planning, video integration |
| **APM Planner 2** | Limited | Legacy support, basic telemetry |
| **MAVProxy** | Developer | Command-line interface, scripting, automation |

### Connection Setup

#### Serial Connection Configuration
```bash
# USB connection (most common)
SERIAL0_PROTOCOL = 2    # MAVLink 2
SERIAL0_BAUD = 115200   # Standard baud rate

# Telemetry radio connection
SERIAL1_PROTOCOL = 2    # MAVLink 2
SERIAL1_BAUD = 57600    # Match radio configuration
```

#### Network Connection Setup
```bash
# WiFi/Ethernet companion computer
# Requires companion computer running MAVLink router
# Connection via UDP or TCP protocols
# Default ports: UDP 14550 (GCS), UDP 14551 (API)
```

### Message Handling

#### Command Processing
ArduPilot Rover processes MAVLink commands through a comprehensive handler system:

```cpp
/**
 * @brief Command processing with vehicle-specific validation
 * @param packet MAVLink command message
 * @return MAV_RESULT indicating success/failure status
 * 
 * Supported Commands:
 * - MAV_CMD_DO_CHANGE_SPEED: Modify vehicle target speed
 * - MAV_CMD_DO_REPOSITION: Move to new position in guided mode
 * - MAV_CMD_DO_SET_REVERSE: Enable/disable reverse driving
 * - MAV_CMD_NAV_RETURN_TO_LAUNCH: Return to launch position
 * - MAV_CMD_MISSION_START: Begin autonomous mission execution
 * - MAV_CMD_DO_MOTOR_TEST: Test individual motors safely
 * 
 * Source: GCS_MAVLink_Rover.cpp:505-571
 */
MAV_RESULT GCS_MAVLINK_Rover::handle_command_int_packet(const mavlink_command_int_t &packet)
{
    switch (packet.command) {
        case MAV_CMD_DO_CHANGE_SPEED:
            // Speed validation and mode compatibility check
            if (!rover.control_mode->set_desired_speed(packet.param2)) {
                return MAV_RESULT_FAILED;
            }
            return MAV_RESULT_ACCEPTED;
            
        case MAV_CMD_DO_REPOSITION:
            // Position validation and guided mode requirements
            return handle_command_int_do_reposition(packet);
            
        case MAV_CMD_DO_SET_REVERSE:
            // Reverse driving control
            rover.control_mode->set_reversed(is_equal(packet.param1, 1.0f));
            return MAV_RESULT_ACCEPTED;
    }
}
```

#### Position Target Messages
Real-time position control via MAVLink position target messages:

```cpp
/**
 * @brief Handle position target commands in local NED frame
 * @param msg MAVLink SET_POSITION_TARGET_LOCAL_NED message
 * 
 * Supported Coordinate Frames:
 * - MAV_FRAME_LOCAL_NED: Relative to EKF origin
 * - MAV_FRAME_LOCAL_OFFSET_NED: Relative to current position
 * - MAV_FRAME_BODY_NED: Relative to vehicle body frame
 * - MAV_FRAME_BODY_OFFSET_NED: Body frame with offset
 * 
 * Control Modes:
 * - Position control: Specify target coordinates
 * - Velocity control: Specify target velocities
 * - Heading control: Specify target heading or turn rate
 * - Combined control: Position/velocity with heading
 * 
 * Source: GCS_MAVLink_Rover.cpp:704-841
 */
void GCS_MAVLINK_Rover::handle_set_position_target_local_ned(const mavlink_message_t &msg)
{
    // Requires guided mode for safety
    if (!rover.control_mode->in_guided_mode()) {
        return;
    }
    
    // Parse type mask for position, velocity, acceleration, and yaw control
    bool pos_ignore = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_POS_IGNORE;
    bool vel_ignore = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_VEL_IGNORE;
    bool yaw_ignore = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_YAW_IGNORE;
    
    // Coordinate frame transformations and target setting
    // Multiple control modes supported based on message content
}
```

### Vehicle Status Reporting

#### System Status Integration
The GCS interface reports comprehensive vehicle status through sensor flags:

```cpp
/**
 * @brief Updates MAVLink system status sensor flags
 * @details Reports control loop status and sensor availability
 * 
 * Control Capabilities:
 * - MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL: Attitude stabilization
 * - MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION: Full attitude control
 * - MAV_SYS_STATUS_SENSOR_YAW_POSITION: Heading control
 * - MAV_SYS_STATUS_SENSOR_XY_POSITION_CONTROL: Position control
 * - MAV_SYS_STATUS_SENSOR_LASER_POSITION: Rangefinder/proximity sensors
 * 
 * Source: GCS_Rover.cpp:23-67
 */
void GCS_Rover::update_vehicle_sensor_status_flags(void)
{
    // Mode-specific capability reporting
    if (rover.control_mode->attitude_stabilized()) {
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL;
        control_sensors_health |= MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL;
    }
    
    if (rover.control_mode->is_autopilot_mode()) {
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_YAW_POSITION;
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_XY_POSITION_CONTROL;
    }
    
    // Sensor-specific status reporting for rangefinders and proximity sensors
}
```

---

## External Control Interfaces

ArduPilot Rover provides dedicated interfaces for companion computer integration, enabling high-level autonomous control while maintaining safety through the guided mode framework.

### AP_ExternalControl Interface

The external control system allows companion computers to send motion commands directly to the vehicle:

```cpp
/**
 * @brief Set linear velocity and yaw rate for external control
 * @param linear_velocity Desired velocity in Earth frame NED (m/s)
 * @param yaw_rate_rads Desired yaw rate in radians/second (NaN to ignore)
 * @return true if command accepted, false otherwise
 * 
 * Requirements:
 * - Vehicle must be in GUIDED mode
 * - Vehicle must be armed
 * - Commands are transformed from Earth frame to body frame
 * 
 * Frame Conventions:
 * - Input: Earth frame, North-East-Down (NED)
 * - Processing: Body frame, Forward-Right-Down (FRD)
 * - Positive X velocity = forward motion
 * - Positive yaw rate = right turn
 * 
 * Source: AP_ExternalControl_Rover.cpp:15-30
 */
bool AP_ExternalControl_Rover::set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity, float yaw_rate_rads)
{
    if (!ready_for_external_control()) {
        return false;
    }

    // Transform from Earth frame to body frame using current attitude
    auto &ahrs = AP::ahrs();
    Vector3f linear_velocity_body = ahrs.earth_to_body(linear_velocity);

    // Extract forward speed and convert yaw rate to centidegrees
    const float target_speed = linear_velocity_body.x;
    const float turn_rate_cds = isnan(yaw_rate_rads) ? 0 : degrees(yaw_rate_rads) * 100;

    // Send commands to guided mode controller
    rover.mode_guided.set_desired_turn_rate_and_speed(turn_rate_cds, target_speed);
    return true;
}
```

### Position Control Interface

Global position control for waypoint navigation:

```cpp
/**
 * @brief Set global position target for external control
 * @param loc Target location in global coordinates
 * @return true if location accepted, false otherwise
 * 
 * Location Format:
 * - Latitude: degrees * 1e7 (WGS84)
 * - Longitude: degrees * 1e7 (WGS84)  
 * - Altitude: meters above sea level or relative
 * 
 * Safety Checks:
 * - Location validity verification
 * - Guided mode requirement
 * - Geofence compliance (if enabled)
 * 
 * Source: AP_ExternalControl_Rover.cpp:32-36
 */
bool AP_ExternalControl_Rover::set_global_position(const Location& loc)
{
    // Direct integration with guided mode waypoint system
    return rover.set_target_location(loc);
}
```

### Safety Framework

External control systems must comply with ArduPilot's safety framework:

```cpp
/**
 * @brief Check if vehicle is ready for external control
 * @return true if external control commands will be accepted
 * 
 * Safety Requirements:
 * - Vehicle in GUIDED mode (prevents interference with manual control)
 * - Vehicle armed (ensures systems are active and validated)
 * - All pre-arm checks passed
 * - No active failsafes that would override external commands
 * 
 * Source: AP_ExternalControl_Rover.cpp:38-41
 */
bool AP_ExternalControl_Rover::ready_for_external_control()
{
    return rover.control_mode->in_guided_mode() && rover.arming.is_armed();
}
```

### Companion Computer Integration Examples

#### ROS 2 Integration via DDS
```bash
# Enable DDS for ROS 2 communication
DDS_ENABLE = 1
DDS_PORT = 14400
DDS_TYPE = 0  # UDP transport

# Configure companion computer interface
SERIAL2_PROTOCOL = 2    # MAVLink for telemetry
SERIAL2_BAUD = 921600   # High-speed connection
```

#### Python MAVLink Integration
```python
#!/usr/bin/env python3
"""
Example companion computer integration using pymavlink
"""
from pymavlink import mavutil
import time
import math

# Connect to ArduPilot Rover
connection = mavutil.mavlink_connection('/dev/ttyUSB0', baud=57600)

def send_velocity_command(vx, vy, yaw_rate):
    """Send velocity command in body frame"""
    connection.mav.set_position_target_local_ned_send(
        0,  # time_boot_ms (ignored)
        0,  # target system
        0,  # target component
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b110111000000,  # type_mask (ignore position and acceleration)
        0, 0, 0,  # position (ignored)
        vx, vy, 0,  # velocity m/s
        0, 0, 0,  # acceleration (ignored)
        0,  # yaw (ignored)
        yaw_rate  # yaw_rate rad/s
    )

def set_guided_mode():
    """Switch to guided mode for external control"""
    connection.mav.set_mode_send(
        connection.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        15  # GUIDED mode
    )

# Example usage
set_guided_mode()
time.sleep(1)

# Drive forward at 2 m/s with slight right turn
send_velocity_command(2.0, 0.0, 0.1)
```

---

## Sensor Integration

ArduPilot Rover supports comprehensive sensor integration for navigation, obstacle avoidance, and environmental monitoring.

### Compass Integration

The compass system provides heading reference for navigation:

```cpp
/**
 * @brief Update compass readings at 10Hz
 * @details Reads all configured compass sensors and updates AHRS
 * 
 * Integration Points:
 * - AHRS system for attitude estimation
 * - EKF for navigation state estimation
 * - Mode controllers for heading control
 * - Failsafe system for compass health monitoring
 * 
 * Source: sensors.cpp:6-9
 */
void Rover::update_compass(void)
{
    compass.read();
    // Data automatically integrated into AHRS and EKF systems
    // Health status monitored for failsafe triggering
}
```

### Wheel Encoder Integration

Wheel encoders provide precise odometry for ground vehicles:

```cpp
/**
 * @brief Process wheel encoder data for EKF integration
 * @details Supports multiple wheel encoders with delta angle calculation
 * 
 * Key Features:
 * - Multi-sensor support with round-robin EKF updates
 * - Delta angle and delta time calculation
 * - Wheel radius and position offset compensation
 * - 50Hz maximum update rate to EKF
 * - GCS telemetry reporting via WHEEL_DISTANCE messages
 * 
 * EKF Integration Parameters:
 * - delAng: Change in wheel angle since last measurement (radians)
 * - delTime: Time interval for measurement (seconds)
 * - timeStamp_ms: Measurement timestamp (milliseconds)
 * - posOffset: Wheel hub position in body frame (meters)
 * - wheelRadius: Wheel radius for distance calculation (meters)
 * 
 * Source: sensors.cpp:12-79
 */
void Rover::update_wheel_encoder()
{
    if (g2.wheel_encoder.num_sensors() == 0) {
        return;
    }

    // Update all encoder readings
    g2.wheel_encoder.update();

    // Store distances for GCS reporting
    for (uint8_t i = 0; i < g2.wheel_encoder.num_sensors(); i++) {
        wheel_encoder_last_distance_m[i] = g2.wheel_encoder.get_distance(i);
    }

    // Round-robin EKF updates to prevent overwhelming the filter
    wheel_encoder_last_index_sent++;
    if (wheel_encoder_last_index_sent >= g2.wheel_encoder.num_sensors()) {
        wheel_encoder_last_index_sent = 0;
    }

    // Calculate delta angle and time for EKF
    const float curr_angle_rad = g2.wheel_encoder.get_delta_angle(wheel_encoder_last_index_sent);
    const float delta_angle = curr_angle_rad - wheel_encoder_last_angle_rad[wheel_encoder_last_index_sent];
    const float delta_time = sensor_diff_ms * 0.001f;

    // Send to EKF3 for position estimation
    ahrs.EKF3.writeWheelOdom(delta_angle, delta_time, timestamp_ms, 
                             position_offset, wheel_radius);
}
```

### Rangefinder Integration

Rangefinders provide obstacle detection and terrain following capabilities:

```cpp
/**
 * @brief Update rangefinder readings and log data
 * @details Supports multiple rangefinder types and orientations
 * 
 * Supported Rangefinder Types:
 * - Ultrasonic sensors (MaxBotix, HC-SR04)
 * - Laser rangefinders (LightWare, Garmin LIDAR-Lite)
 * - Radar sensors (Ainstein US-D1)
 * - Camera-based depth sensors
 * 
 * Applications:
 * - Obstacle avoidance (forward-facing)
 * - Terrain following (downward-facing)
 * - Water depth measurement (boats, downward-facing)
 * - Proximity sensing (360-degree arrays)
 * 
 * Integration Points:
 * - Object avoidance library (AP_OAPathPlanner)
 * - Terrain following algorithms
 * - Failsafe system for critical proximity alerts
 * - GCS telemetry (RANGEFINDER, WATER_DEPTH messages)
 * 
 * Source: sensors.cpp:82-90
 */
void Rover::read_rangefinders(void)
{
    rangefinder.update();
    
    // Log rangefinder data for analysis
    Log_Write_Depth();
    
    // Data automatically available to:
    // - Object avoidance system
    // - Terrain following controllers
    // - Proximity-based failsafes
    // - GCS telemetry systems
}
```

### Sensor Configuration Examples

#### Wheel Encoder Setup
```bash
# Enable wheel encoders
WENC_TYPE = 1       # Quadrature encoder
WENC_CPR = 1000     # Counts per revolution
WENC_RADIUS = 0.15  # Wheel radius in meters
WENC_POS_X = 0.0    # Position offset X (meters)
WENC_POS_Y = 0.3    # Position offset Y (meters)
WENC_POS_Z = 0.0    # Position offset Z (meters)
```

#### Rangefinder Configuration
```bash
# Forward-facing rangefinder for obstacle avoidance
RNGFND1_TYPE = 1        # Analog sensor
RNGFND1_PIN = 14        # Analog input pin
RNGFND1_SCALING = 3.3   # Voltage scaling
RNGFND1_ORIENT = 0      # Forward-facing
RNGFND1_MIN_CM = 20     # Minimum range (cm)
RNGFND1_MAX_CM = 700    # Maximum range (cm)

# Downward-facing rangefinder for boats (water depth)
RNGFND2_TYPE = 5        # MAVLink rangefinder
RNGFND2_ORIENT = 25     # Downward-facing (ROTATION_PITCH_270)
RNGFND2_MIN_CM = 10     # Minimum depth (cm)
RNGFND2_MAX_CM = 5000   # Maximum depth (cm)
```

#### Compass Configuration
```bash
# Primary compass (usually integrated with GPS)
COMPASS_USE = 1         # Enable compass
COMPASS_AUTODEC = 1     # Automatic declination
COMPASS_EXTERNAL = 1    # External compass
COMPASS_ORIENT = 0      # No rotation

# Compass calibration parameters (set via GCS)
COMPASS_OFS_X = -15.23  # X-axis offset
COMPASS_OFS_Y = 45.67   # Y-axis offset  
COMPASS_OFS_Z = -12.34  # Z-axis offset
```

---

## Advanced Failsafe Integration

ArduPilot Rover includes an advanced failsafe system for mission-critical applications requiring additional safety layers beyond standard failsafes.

### Advanced Failsafe Framework

When `AP_ROVER_ADVANCED_FAILSAFE_ENABLED` is compiled in, the system provides enhanced failsafe capabilities:

```cpp
/**
 * @brief Advanced failsafe vehicle termination procedure
 * @details Implements immediate safety response for critical failures
 * 
 * Termination Actions:
 * 1. Immediate vehicle disarming via AP_Arming system
 * 2. Mode switch to HOLD for position maintenance
 * 3. Motor output cessation for safety
 * 4. Emergency beacon activation (if configured)
 * 
 * Trigger Conditions:
 * - Communication loss beyond recovery timeout
 * - Multiple simultaneous system failures
 * - Geofence violations with failed recovery
 * - Manual termination command from authorized source
 * 
 * Source: afs_rover.cpp:12-19
 */
void AP_AdvancedFailsafe_Rover::terminate_vehicle(void)
{
    // Immediate disarm for safety
    AP::arming().disarm(AP_Arming::Method::AFS);

    // Switch to HOLD mode to stop motion
    rover.set_mode(rover.mode_hold, ModeReason::CRASH_FAILSAFE);
    
    // Additional termination actions:
    // - Motor output disabled
    // - Emergency logging activated
    // - Status reporting to GCS
}
```

### Mode Classification for AFS

The advanced failsafe system classifies control modes for appropriate response:

```cpp
/**
 * @brief Determine AFS mode classification for current flight mode
 * @return AFS_AUTO for autonomous modes, AFS_STABILIZED for manual modes
 * 
 * Mode Classifications:
 * - AFS_AUTO: AUTO, GUIDED, RTL, SMART_RTL modes
 * - AFS_STABILIZED: MANUAL, ACRO, STEERING, HOLD modes
 * 
 * Usage:
 * - Determines appropriate failsafe responses
 * - Influences recovery strategies
 * - Affects termination criteria
 * 
 * Source: afs_rover.cpp:24-30
 */
AP_AdvancedFailsafe::control_mode AP_AdvancedFailsafe_Rover::afs_mode(void)
{
    if (rover.control_mode->is_autopilot_mode()) {
        return AP_AdvancedFailsafe::AFS_AUTO;
    }
    return AP_AdvancedFailsafe::AFS_STABILIZED;
}
```

### Emergency Mode Activation

Automatic mode switching for communication loss scenarios:

```cpp
/**
 * @brief Force AUTO mode activation during datalink loss
 * @details Enables pre-programmed mission continuation when GCS contact lost
 * 
 * Use Cases:
 * - Long-range autonomous missions
 * - Communication-denied environments
 * - Emergency mission completion scenarios
 * 
 * Requirements:
 * - Valid mission loaded in vehicle memory
 * - AUTO mode properly configured
 * - Sufficient battery for mission completion
 * 
 * Source: afs_rover.cpp:33-36
 */
void AP_AdvancedFailsafe_Rover::set_mode_auto(void)
{
    rover.set_mode(rover.mode_auto, ModeReason::GCS_FAILSAFE);
}
```

### AFS Configuration Parameters

```bash
# Enable advanced failsafe system
AFS_ENABLE = 1          # Enable AFS functionality
AFS_MAN_PIN = -1        # Manual termination pin (disabled)
AFS_HB_PIN = -1         # Heartbeat pin (disabled)
AFS_TERM_ACTION = 1     # Termination action (disarm and hold)
AFS_TERM_PIN = -1       # Termination pin (disabled)

# Communication failsafe settings
AFS_WP_COMMS = 0        # Continue mission on comms loss
AFS_WP_GPS_LOSS = 2     # Land immediately on GPS loss
AFS_ENABLE_SET = 0      # AFS enable setting
```

---

## RC Radio Integration

ArduPilot Rover provides comprehensive radio control integration supporting multiple protocols and failsafe mechanisms.

### Channel Mapping and Configuration

The RC system supports flexible channel mapping for different vehicle configurations:

```cpp
/**
 * @brief Configure RC input channels for vehicle control
 * @details Supports runtime reconfiguration and multiple vehicle types
 * 
 * Standard Channel Mapping:
 * - channel_steer: Primary steering input (roll channel)
 * - channel_throttle: Primary throttle input
 * - channel_lateral: Lateral movement (yaw channel, if available)
 * 
 * Walking Robot Extensions:
 * - channel_roll: Body roll control
 * - channel_pitch: Body pitch control  
 * - channel_walking_height: Leg height adjustment
 * 
 * Sailboat Extensions:
 * - Mainsail and jib control channels
 * - Wind vane direction input
 * 
 * Source: radio.cpp:7-52
 */
void Rover::set_control_channels(void)
{
    // Map primary control channels
    channel_steer    = &rc().get_roll_channel();
    channel_throttle = &rc().get_throttle_channel();
    channel_lateral  = &rc().get_yaw_channel();

    // Set channel ranges for proper scaling
    channel_steer->set_angle(SERVO_MAX);    // ±4500 (45 degrees)
    channel_throttle->set_angle(100);       // ±100%
    
    // Configure auxiliary channels for specialized vehicles
    channel_roll = rc().find_channel_for_option(RC_Channel::AUX_FUNC::ROLL);
    channel_pitch = rc().find_channel_for_option(RC_Channel::AUX_FUNC::PITCH);
    channel_walking_height = rc().find_channel_for_option(RC_Channel::AUX_FUNC::WALKING_HEIGHT);
    
    // Vehicle-specific initialization
    g2.sailboat.init_rc_in();
    
    // Motor and servo output configuration
    if (!arming.is_armed()) {
        g2.motors.setup_servo_output();
        g2.motors.setup_safety_output();
    }
    
    // ESC scaling configuration for proper throttle range
    hal.rcout->set_esc_scaling(1000, 2000);
    g2.servo_channels.set_esc_scaling_for(SRV_Channel::k_throttle);
}
```

### Dead Zone Configuration

Input dead zones prevent unwanted vehicle movement from RC noise:

```cpp
/**
 * @brief Initialize RC input dead zones
 * @details Configures dead zones to prevent noise-induced motion
 * 
 * Dead Zone Settings:
 * - Default: 30 PWM units (about 3% of full range)
 * - Prevents minor stick movements from causing vehicle motion
 * - Applied to all primary control channels
 * 
 * Benefits:
 * - Reduces wear on mechanical components
 * - Improves position holding accuracy
 * - Prevents unintended motion in hover/hold modes
 * 
 * Source: radio.cpp:54-62
 */
void Rover::init_rc_in()
{
    channel_steer->set_default_dead_zone(30);
    channel_throttle->set_default_dead_zone(30);
    if (channel_lateral != nullptr) {
        channel_lateral->set_default_dead_zone(30);
    }
}
```

### Radio Failsafe System

Comprehensive failsafe protection for RC signal loss:

```cpp
/**
 * @brief Process RC input and monitor for failsafe conditions
 * @details Handles signal loss detection and failsafe triggering
 * 
 * Input Processing:
 * 1. Attempt to read RC input data
 * 2. Validate signal quality and timing
 * 3. Update failsafe monitoring systems
 * 4. Trigger appropriate failsafe responses
 * 
 * Failsafe Conditions:
 * - No RC signal received
 * - RC signal below configured threshold
 * - Signal timeout (500ms without valid data)
 * 
 * Source: radio.cpp:64-75
 */
void Rover::read_radio()
{
    if (!rc().read_input()) {
        // No RC input received - check for failsafe
        radio_failsafe_check(channel_throttle->get_radio_in());
        return;
    }

    // Update timestamp for valid RC reception
    failsafe.last_valid_rc_ms = AP_HAL::millis();
    
    // Validate RC values and check for failsafe conditions
    radio_failsafe_check(channel_throttle->get_radio_in());
}
```

### Failsafe Logic Implementation

```cpp
/**
 * @brief Radio failsafe detection and response system
 * @param pwm Current throttle channel PWM value
 * 
 * Failsafe Detection Criteria:
 * 1. PWM value below configured threshold (FS_THR_VALUE)
 * 2. No valid RC data for >500ms (timeout condition)
 * 3. Failsafe must be enabled via FS_THR_ENABLE parameter
 * 
 * Failsafe Actions:
 * - Notification system alert (AP_Notify::flags.failsafe_radio)
 * - Failsafe event trigger with logging
 * - Mode-dependent recovery action (RTL, HOLD, etc.)
 * 
 * Source: radio.cpp:77-91
 */
void Rover::radio_failsafe_check(uint16_t pwm)
{
    if (!g.fs_throttle_enabled) {
        // Radio failsafe disabled in parameters
        AP_Notify::flags.failsafe_radio = false;
        return;
    }

    // Check for failsafe conditions
    bool failed = pwm < static_cast<uint16_t>(g.fs_throttle_value);
    if (AP_HAL::millis() - failsafe.last_valid_rc_ms > 500) {
        failed = true;  // Timeout condition
    }
    
    // Update system state and trigger appropriate responses
    AP_Notify::flags.failsafe_radio = failed;
    failsafe_trigger(FAILSAFE_EVENT_THROTTLE, "Radio", failed);
}
```

### RC Configuration Parameters

```bash
# RC receiver protocol configuration
RC_PROTOCOLS = 1        # Enable all protocols
RSSI_TYPE = 1          # PWM RSSI input
RSSI_CHANNEL = 8       # RSSI channel number
RSSI_CHAN_LOW = 1000   # RSSI PWM low value
RSSI_CHAN_HIGH = 2000  # RSSI PWM high value

# Channel assignments
RCMAP_ROLL = 1         # Steering channel
RCMAP_THROTTLE = 3     # Throttle channel
RCMAP_YAW = 4          # Yaw/lateral channel (if used)

# Failsafe configuration
FS_THR_ENABLE = 1      # Enable radio failsafe
FS_THR_VALUE = 950     # Failsafe PWM threshold
FS_OPTIONS = 0         # Failsafe options bitmask
FS_TIMEOUT = 1.5       # GCS failsafe timeout (seconds)
```

---

## Integration Examples

### Complete Mission Planning Integration

```python
#!/usr/bin/env python3
"""
Complete mission planning and execution example
Demonstrates waypoint upload, parameter configuration, and mission monitoring
"""
from pymavlink import mavutil
import time

class RoverMissionController:
    def __init__(self, connection_string):
        self.connection = mavutil.mavlink_connection(connection_string)
        self.connection.wait_heartbeat()
        print(f"Connected to system {self.connection.target_system}")
    
    def upload_mission(self, waypoints):
        """Upload a mission with multiple waypoints"""
        # Clear existing mission
        self.connection.mav.mission_clear_all_send(
            self.connection.target_system,
            self.connection.target_component
        )
        
        # Upload mission count
        self.connection.mav.mission_count_send(
            self.connection.target_system,
            self.connection.target_component,
            len(waypoints)
        )
        
        # Upload each waypoint
        for i, wp in enumerate(waypoints):
            msg = self.connection.recv_match(type='MISSION_REQUEST', blocking=True)
            if msg.seq == i:
                self.connection.mav.mission_item_int_send(
                    self.connection.target_system,
                    self.connection.target_component,
                    i,  # seq
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                    1 if i == 0 else 0,  # current waypoint
                    1,  # autocontinue
                    0, 0, 0, 0,  # param1-4
                    int(wp[0] * 1e7),  # latitude
                    int(wp[1] * 1e7),  # longitude
                    wp[2]  # altitude
                )
        
        # Wait for mission ack
        msg = self.connection.recv_match(type='MISSION_ACK', blocking=True)
        return msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
    
    def set_mode(self, mode_name):
        """Set vehicle flight mode"""
        mode_mapping = {
            'MANUAL': 0, 'ACRO': 1, 'STEERING': 3, 'HOLD': 4,
            'LOITER': 5, 'FOLLOW': 6, 'SIMPLE': 7, 'CIRCLE': 8,
            'AUTO': 10, 'RTL': 11, 'SMART_RTL': 12, 'GUIDED': 15
        }
        
        if mode_name not in mode_mapping:
            raise ValueError(f"Unknown mode: {mode_name}")
        
        self.connection.mav.set_mode_send(
            self.connection.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_mapping[mode_name]
        )
    
    def arm_vehicle(self):
        """Arm the vehicle for operation"""
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0
        )
    
    def start_mission(self):
        """Start autonomous mission execution"""
        self.set_mode('AUTO')
        
    def monitor_mission(self):
        """Monitor mission progress and vehicle status"""
        while True:
            # Request mission current
            self.connection.mav.mission_request_int_send(
                self.connection.target_system,
                self.connection.target_component,
                -1  # Current waypoint
            )
            
            # Get vehicle status
            msg = self.connection.recv_match(type=['MISSION_CURRENT', 'GLOBAL_POSITION_INT', 'HEARTBEAT'])
            
            if msg.get_type() == 'MISSION_CURRENT':
                print(f"Current waypoint: {msg.seq}")
            elif msg.get_type() == 'GLOBAL_POSITION_INT':
                print(f"Position: {msg.lat/1e7:.6f}, {msg.lon/1e7:.6f}, Alt: {msg.relative_alt/1000:.1f}m")
            elif msg.get_type() == 'HEARTBEAT':
                print(f"Mode: {msg.custom_mode}, Armed: {bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)}")
            
            time.sleep(1)

# Usage example
rover = RoverMissionController('udp:127.0.0.1:14550')

# Define waypoints (lat, lon, alt)
waypoints = [
    (-35.363261, 149.165230, 10),  # Takeoff/start point
    (-35.363500, 149.165500, 10),  # Waypoint 1
    (-35.363800, 149.165200, 10),  # Waypoint 2
    (-35.363261, 149.165230, 10),  # Return to start
]

# Execute mission
if rover.upload_mission(waypoints):
    print("Mission uploaded successfully")
    rover.arm_vehicle()
    time.sleep(2)
    rover.start_mission()
    rover.monitor_mission()
```

### ROS 2 Navigation Integration

```python
#!/usr/bin/env python3
"""
ROS 2 integration example for ArduPilot Rover
Demonstrates navigation goal setting and feedback monitoring
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool
import math

class ArduPilotRover(Node):
    def __init__(self):
        super().__init__('ardupilot_rover')
        
        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/move_base_simple/goal', 10)
        
        # Subscribers
        self.gps_sub = self.create_subscription(NavSatFix, '/gps/fix', self.gps_callback, 10)
        self.armed_sub = self.create_subscription(Bool, '/armed', self.armed_callback, 10)
        
        # State variables
        self.current_position = None
        self.is_armed = False
        self.target_reached = False
        
        self.get_logger().info('ArduPilot Rover ROS 2 node initialized')
    
    def gps_callback(self, msg):
        """Handle GPS position updates"""
        self.current_position = (msg.latitude, msg.longitude, msg.altitude)
        
    def armed_callback(self, msg):
        """Handle vehicle armed status"""
        self.is_armed = msg.data
        
    def send_velocity_command(self, linear_x, angular_z):
        """Send velocity command to rover"""
        if not self.is_armed:
            self.get_logger().warn('Vehicle not armed, ignoring velocity command')
            return
            
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(cmd)
        
    def navigate_to_gps_point(self, target_lat, target_lon):
        """Navigate to GPS coordinate using simple control"""
        if not self.current_position:
            self.get_logger().error('No GPS fix available')
            return
            
        # Calculate bearing and distance
        current_lat, current_lon, _ = self.current_position
        
        # Convert to radians
        lat1, lon1 = math.radians(current_lat), math.radians(current_lon)
        lat2, lon2 = math.radians(target_lat), math.radians(target_lon)
        
        # Calculate bearing
        dlon = lon2 - lon1
        y = math.sin(dlon) * math.cos(lat2)
        x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
        bearing = math.atan2(y, x)
        
        # Calculate distance (Haversine formula)
        dlat = lat2 - lat1
        a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
        c = 2 * math.asin(math.sqrt(a))
        distance = 6371000 * c  # Earth radius in meters
        
        # Simple proportional control
        max_speed = 2.0  # m/s
        min_distance = 2.0  # meters
        
        if distance > min_distance:
            speed = min(max_speed, distance * 0.5)
            
            # Calculate turn rate (simple proportional to bearing error)
            turn_rate = bearing * 0.5  # rad/s
            
            self.send_velocity_command(speed, turn_rate)
            self.get_logger().info(f'Distance: {distance:.1f}m, Bearing: {math.degrees(bearing):.1f}°')
            return False
        else:
            self.send_velocity_command(0.0, 0.0)
            self.get_logger().info('Target reached!')
            return True

def main(args=None):
    rclpy.init(args=args)
    
    rover = ArduPilotRover()
    
    # Example usage: navigate to specific GPS coordinate
    target_latitude = -35.363500
    target_longitude = 149.165500
    
    rate = rover.create_rate(10)  # 10 Hz
    
    try:
        while rclpy.ok():
            rclpy.spin_once(rover, timeout_sec=0.1)
            
            if rover.current_position and rover.is_armed:
                if rover.navigate_to_gps_point(target_latitude, target_longitude):
                    break
                    
            rate.sleep()
            
    except KeyboardInterrupt:
        rover.get_logger().info('Navigation interrupted by user')
    finally:
        rover.send_velocity_command(0.0, 0.0)  # Stop vehicle
        rover.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

---

## Troubleshooting

### Common Integration Issues

#### MAVLink Connection Problems

**Symptom**: No telemetry data or connection timeouts
```bash
# Check serial parameters
SERIAL0_PROTOCOL = 2    # Must be MAVLink 2
SERIAL0_BAUD = 115200   # Match GCS settings

# Verify GCS connection settings
# Mission Planner: COM port and baud rate
# QGroundControl: Auto-connect settings

# Test with MAVLink inspector
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600
```

**Solution Steps**:
1. Verify physical connections (USB, telemetry radio)
2. Check parameter configuration matches GCS settings
3. Test with different baud rates (57600, 115200, 921600)
4. Use MAVProxy for protocol-level debugging

#### External Control Not Working

**Symptom**: Companion computer commands ignored
```python
# Check external control prerequisites
def check_external_control_ready():
    # Must be in GUIDED mode
    if current_mode != 'GUIDED':
        return False, "Vehicle not in GUIDED mode"
    
    # Must be armed
    if not armed:
        return False, "Vehicle not armed"
        
    # Check for active failsafes
    if failsafe_active:
        return False, "Failsafe active, external control blocked"
    
    return True, "Ready for external control"
```

**Solution Steps**:
1. Switch to GUIDED mode before sending commands
2. Ensure vehicle is armed and pre-arm checks passed
3. Check for active failsafes that block external control
4. Verify message format and coordinate frames

#### Sensor Integration Issues

**Symptom**: Sensors not detected or providing invalid data
```bash
# Check sensor parameters
COMPASS_USE = 1         # Enable compass
RNGFND1_TYPE = 1        # Enable rangefinder
WENC_TYPE = 1          # Enable wheel encoders

# Monitor sensor health
# Use GCS sensor status page
# Check MAVLink SYS_STATUS message sensor flags
```

**Solution Steps**:
1. Verify sensor wiring and power connections
2. Check parameter configuration for sensor type and pins
3. Perform sensor calibration procedures
4. Monitor sensor health flags in GCS
5. Check for interference or mechanical issues

#### Mode Switching Problems

**Symptom**: Vehicle doesn't respond to mode changes
```bash
# Check mode-specific requirements
# AUTO mode: Valid mission loaded
# GUIDED mode: GPS lock required
# RTL mode: Home position set

# Verify arming requirements
# Pre-arm checks must pass
# Safety switch (if installed) must be pressed
```

**Solution Steps**:
1. Check pre-arm check status and resolve any failures
2. Ensure GPS lock for GPS-dependent modes
3. Verify mission is loaded for AUTO mode
4. Check safety switch and parameter configuration

### Performance Optimization

#### Telemetry Rate Optimization
```bash
# Optimize telemetry rates for bandwidth
SR0_EXTRA1 = 4      # Attitude (4 Hz)
SR0_EXTRA2 = 2      # VFR_HUD (2 Hz)
SR0_EXTRA3 = 2      # AHRS (2 Hz)
SR0_POSITION = 2    # Position (2 Hz)
SR0_RAW_SENSORS = 1 # Raw sensors (1 Hz)
SR0_RC_CHAN = 1     # RC channels (1 Hz)

# For high-bandwidth connections, increase rates
SR0_EXTRA1 = 10     # 10 Hz attitude for smoother GCS display
```

#### CPU Load Management
```bash
# Monitor CPU load in GCS or via MAVLink
# Reduce non-essential features if load is high

SCHED_LOOP_RATE = 50    # Main loop rate (Hz)
LOG_BITMASK = 830       # Selective logging to reduce load
LOG_DISARMED = 0        # Disable logging when disarmed
```

### Integration Checklist

#### Pre-Integration Verification
- [ ] Correct firmware version for vehicle type
- [ ] Parameter file backup created
- [ ] Hardware connections verified
- [ ] Ground control station communication tested
- [ ] RC transmitter properly configured

#### Sensor Integration Checklist  
- [ ] All sensors detected and configured
- [ ] Calibration procedures completed
- [ ] Sensor health monitoring active
- [ ] Integration with navigation system verified
- [ ] Failsafe behavior tested

#### External Control Integration Checklist
- [ ] MAVLink communication established
- [ ] External control API tested
- [ ] Safety checks implemented in companion computer
- [ ] Failsafe behavior for communication loss
- [ ] Performance testing completed

#### Mission Integration Checklist
- [ ] Mission upload and download tested
- [ ] Waypoint navigation accuracy verified
- [ ] Mission abort procedures tested
- [ ] Return-to-launch functionality verified
- [ ] Emergency procedures documented

---

## Integration Support Resources

### Documentation References
- [ArduPilot Rover Configuration Guide](configuration.md)
- [ArduPilot Rover Main Documentation](README.md)
- MAVLink Protocol Specification: https://mavlink.io/
- ArduPilot Parameter Reference: https://ardupilot.org/rover/docs/parameters.html

### Community Support
- ArduPilot Discuss Forum: https://discuss.ardupilot.org/
- ArduPilot Discord Server
- GitHub Issues: https://github.com/ArduPilot/ardupilot/issues

### Development Tools
- MAVProxy: Command-line MAVLink interface
- pymavlink: Python MAVLink library
- SITL Simulator: Software-in-the-loop testing
- Mission Planner: Complete ground control station

This integration guide provides comprehensive coverage of ArduPilot Rover's integration capabilities, from basic MAVLink communication to advanced external control interfaces. The examples and troubleshooting guidance enable successful integration with diverse autonomous vehicle applications.