# Rover Communication System API

## Overview

The ArduPilot Rover communication system provides comprehensive ground control station (GCS) integration through standardized protocols including MAVLink 2.0, telemetry streaming, and bidirectional command interfaces. This system enables real-time vehicle monitoring, parameter configuration, mission management, and automated control for autonomous ground vehicles and surface boats.

## Architecture

The communication architecture follows a layered design with clear separation between protocol handling and vehicle-specific implementations:

```mermaid
graph TB
    subgraph "Ground Control Stations"
        GCS1[Mission Planner]
        GCS2[QGroundControl]
        GCS3[MavProxy]
    end
    
    subgraph "Communication Layer"
        MAV[MAVLink 2.0 Protocol]
        TEL[Telemetry Streams]
        CMD[Command Interface]
    end
    
    subgraph "Rover Implementation"
        GCS_R[GCS_Rover]
        MAV_R[GCS_MAVLINK_Rover]
        VEH[Vehicle Systems]
    end
    
    GCS1 <--> MAV
    GCS2 <--> MAV
    GCS3 <--> MAV
    
    MAV <--> TEL
    MAV <--> CMD
    
    TEL <--> GCS_R
    CMD <--> MAV_R
    
    GCS_R <--> VEH
    MAV_R <--> VEH
```

## Core Classes

### GCS_Rover Class

The `GCS_Rover` class serves as the primary interface for ground control station communication, extending the base GCS functionality with rover-specific implementations.

**Source**: `Rover/GCS_Rover.h`, `Rover/GCS_Rover.cpp`

#### Class Definition

```cpp
/**
 * @brief Ground control station interface for Rover vehicles
 * 
 * @details Provides rover-specific implementations for vehicle status reporting,
 *          sensor monitoring, and communication channel management. Supports
 *          both ground rover and surface boat configurations with appropriate
 *          frame type identification.
 */
class GCS_Rover : public GCS
{
    friend class Rover; // for access to _chan in parameter declarations

public:
    /**
     * @brief Get current vehicle custom mode
     * @return uint32_t Current flight mode number
     * @note Maps to rover.control_mode->mode_number() for GCS display
     */
    uint32_t custom_mode() const override;

    /**
     * @brief Get MAVLink frame type for vehicle identification
     * @return MAV_TYPE Vehicle type (MAV_TYPE_GROUND_ROVER or MAV_TYPE_SURFACE_BOAT)
     * @note Automatically detects boat configuration via rover.is_boat()
     */
    MAV_TYPE frame_type() const override;

    /**
     * @brief Check if vehicle initialization is complete
     * @return bool True if vehicle is ready for operation
     */
    bool vehicle_initialised() const override;

    /**
     * @brief Update sensor status flags for MAVLink SYS_STATUS message
     * @details Updates control_sensors_present, control_sensors_enabled, and
     *          control_sensors_health based on current sensor status and mode
     */
    void update_vehicle_sensor_status_flags(void) override;

    /**
     * @brief Check if simple input mode is active
     * @return bool True if in simple mode with initial heading type
     */
    bool simple_input_active() const override;

    /**
     * @brief Check if super simple input mode is active  
     * @return bool True if in simple mode with cardinal directions type
     */
    bool supersimple_input_active() const override;

protected:
    /**
     * @brief Create new MAVLink backend for communication channel
     * @param uart UART driver for the communication link
     * @return GCS_MAVLINK_Rover* New backend instance
     */
    GCS_MAVLINK_Rover *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override;
};
```

#### Key Methods

##### custom_mode()
Returns the current flight mode as a 32-bit integer for MAVLink HEARTBEAT messages. This enables ground control stations to display the appropriate mode name and configuration options.

**Implementation**:
```cpp
uint32_t GCS_Rover::custom_mode() const
{
    return (uint32_t)rover.control_mode->mode_number();
}
```

**Usage Example**:
```cpp
// Ground station can decode mode from heartbeat
switch (custom_mode) {
    case 0: // MANUAL
    case 1: // ACRO  
    case 3: // STEERING
    case 4: // HOLD
    case 10: // AUTO
    case 11: // RTL
    case 15: // GUIDED
    // Handle mode-specific UI updates
}
```

##### frame_type()
Identifies the vehicle type for proper GCS configuration and display. Automatically detects surface boat configuration based on vehicle parameters.

**Implementation**:
```cpp
MAV_TYPE GCS_Rover::frame_type() const
{
    if (rover.is_boat()) {
        return MAV_TYPE_SURFACE_BOAT;
    }
    return MAV_TYPE_GROUND_ROVER;
}
```

##### update_vehicle_sensor_status_flags()
Maintains real-time sensor health reporting for the MAVLink SYS_STATUS message. Critical for operator situational awareness and system diagnostics.

**Sensor Status Mapping**:
- `MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL` - Attitude stabilization capability
- `MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION` - 3D attitude control active
- `MAV_SYS_STATUS_SENSOR_YAW_POSITION` - Heading control in autopilot modes
- `MAV_SYS_STATUS_SENSOR_XY_POSITION_CONTROL` - Position control in guided modes
- `MAV_SYS_STATUS_SENSOR_LASER_POSITION` - Proximity sensors and rangefinders

### GCS_MAVLINK_Rover Class

The `GCS_MAVLINK_Rover` class implements MAVLink protocol-specific functionality including message handling, telemetry streaming, and command processing.

**Source**: `Rover/GCS_MAVLink_Rover.h`, `Rover/GCS_MAVLink_Rover.cpp`

#### Class Definition

```cpp
/**
 * @brief MAVLink protocol implementation for Rover vehicles
 * 
 * @details Handles MAVLink message processing, command execution, telemetry
 *          streaming, and protocol-specific functionality. Supports message
 *          signing, multi-channel communication, and vehicle-specific commands.
 */
class GCS_MAVLINK_Rover : public GCS_MAVLINK
{
public:
    using GCS_MAVLINK::GCS_MAVLINK;

protected:
    /**
     * @brief Handle preflight calibration commands
     * @param packet Command parameters
     * @param msg Original MAVLink message
     * @return MAV_RESULT Command execution result
     * @note Supports wind vane direction and speed calibration
     */
    MAV_RESULT _handle_command_preflight_calibration(const mavlink_command_int_t &packet, 
                                                   const mavlink_message_t &msg) override;

    /**
     * @brief Process MAVLink command_int messages
     * @param packet Command parameters and target information
     * @param msg Original MAVLink message
     * @return MAV_RESULT Command acceptance/execution result
     */
    MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, 
                                       const mavlink_message_t &msg) override;

    /**
     * @brief Send current position target for guided mode
     * @details Transmits POSITION_TARGET_GLOBAL_INT message with current
     *          navigation target when in autopilot modes
     */
    void send_position_target_global_int() override;

    /**
     * @brief Get vehicle capabilities bitmask
     * @return uint64_t MAVLink capability flags
     * @note Advertises supported features to ground control stations
     */
    uint64_t capabilities() const override;

    /**
     * @brief Send navigation controller output telemetry
     * @details Transmits NAV_CONTROLLER_OUTPUT with current navigation
     *          state, bearing, distance, and control errors
     */
    void send_nav_controller_output() const override;

    /**
     * @brief Send PID tuning telemetry
     * @details Streams PID controller internal state for real-time tuning
     *          Supports steering, throttle, pitch, wheel rate, and position PIDs
     */
    void send_pid_tuning() override;

private:
    /**
     * @brief Process incoming MAVLink messages
     * @param msg Received MAVLink message
     * @details Routes messages to appropriate handlers based on message ID
     */
    void handle_message(const mavlink_message_t &msg) override;

    /**
     * @brief Handle guided mode navigation requests
     * @param cmd Mission command with target location
     * @return bool True if command accepted and processed
     */
    bool handle_guided_request(AP_Mission::Mission_Command &cmd) override;

    /**
     * @brief Send specific message types
     * @param id Message identifier
     * @return bool True if message sent successfully
     */
    bool try_send_message(enum ap_message id) override;
};
```

## Communication Protocols

### MAVLink Protocol Implementation

The Rover implementation supports MAVLink 2.0 with backward compatibility and optional message signing for security.

#### Protocol Features

| Feature | Implementation | Purpose |
|---------|---------------|---------|
| **Message Routing** | Multi-channel with system/component ID filtering | Support multiple GCS connections |
| **Message Signing** | HMAC-SHA256 cryptographic authentication | Prevent unauthorized commands |
| **Heartbeat** | 1Hz system status transmission | Connection monitoring |
| **Parameter Protocol** | Complete parameter read/write support | Remote configuration |
| **Mission Protocol** | Waypoint upload/download/monitoring | Autonomous navigation |
| **Command Interface** | MAV_CMD_* command processing | Real-time vehicle control |

#### Message Handling Architecture

```cpp
/**
 * @brief Core message processing dispatcher
 * @param msg Received MAVLink message
 * 
 * @details Routes incoming messages to specialized handlers based on message ID.
 *          Supports rover-specific messages while delegating common messages
 *          to the base GCS_MAVLINK implementation.
 */
void GCS_MAVLINK_Rover::handle_message(const mavlink_message_t &msg)
{
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
        handle_set_attitude_target(msg);
        break;
        
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
        handle_set_position_target_local_ned(msg);
        break;
        
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT:
        handle_set_position_target_global_int(msg);
        break;
        
    default:
        GCS_MAVLINK::handle_message(msg);
        break;
    }
}
```

### Vehicle Status Reporting

#### System Status Methods

The communication system provides comprehensive vehicle status reporting through multiple specialized methods:

##### base_mode()
Computes MAVLink base mode flags indicating vehicle capabilities and current state:

```cpp
/**
 * @brief Calculate MAVLink base mode flags
 * @return uint8_t Bitmask of MAV_MODE_FLAG values
 * 
 * @details Analyzes current control mode, arming state, and configuration
 *          to generate appropriate mode flags for GCS display
 */
uint8_t GCS_MAVLINK_Rover::base_mode() const
{
    uint8_t _base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;

    // Manual input available in modes with pilot control
    if (rover.control_mode->has_manual_input()) {
        _base_mode |= MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
    }

    // Guided mode indicates autopilot control
    if (rover.control_mode->is_autopilot_mode()) {
        _base_mode |= MAV_MODE_FLAG_GUIDED_ENABLED;
    }

    // Stick mixing allows manual override in auto modes
    if (rover.g2.stick_mixing > 0 && rover.control_mode != &rover.mode_initializing) {
        _base_mode |= MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
    }

    // Armed state (excluding initialization)
    if (rover.control_mode != &rover.mode_initializing && rover.arming.is_armed()) {
        _base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
    }

    return _base_mode;
}
```

##### vehicle_system_status()
Reports overall vehicle health and operational state:

```cpp
/**
 * @brief Determine vehicle system status for MAVLink
 * @return MAV_STATE Current system state
 * 
 * @details Evaluates failsafe conditions, mode state, and system health
 *          to provide appropriate status indication to ground control
 */
MAV_STATE GCS_MAVLINK_Rover::vehicle_system_status() const
{
    // Critical state during failsafe conditions
    if ((rover.failsafe.triggered != 0) || rover.failsafe.ekf) {
        return MAV_STATE_CRITICAL;
    }
    
    // Calibrating during initialization
    if (rover.control_mode == &rover.mode_initializing) {
        return MAV_STATE_CALIBRATING;
    }
    
    // Standby when holding position
    if (rover.control_mode == &rover.mode_hold) {
        return MAV_STATE_STANDBY;
    }

    return MAV_STATE_ACTIVE;
}
```

## Telemetry Streaming

### Real-Time Data Transmission

The telemetry system provides configurable streaming of vehicle state, sensor data, and navigation information at rates optimized for different communication links.

#### Navigation Controller Output

```cpp
/**
 * @brief Send navigation controller telemetry
 * @details Transmits NAV_CONTROLLER_OUTPUT message with current autopilot
 *          navigation state including bearing, distance, and control errors
 * 
 * @note Only transmitted when in autopilot modes to reduce bandwidth usage
 * @warning Critical for monitoring autonomous navigation performance
 */
void GCS_MAVLINK_Rover::send_nav_controller_output() const
{
    if (!rover.control_mode->is_autopilot_mode()) {
        return;
    }

    const Mode *control_mode = rover.control_mode;

    mavlink_msg_nav_controller_output_send(
        chan,
        0,  // roll (not applicable to rovers)
        degrees(rover.g2.attitude_control.get_desired_pitch()),
        control_mode->nav_bearing(),
        control_mode->wp_bearing(), 
        MIN(control_mode->get_distance_to_destination(), UINT16_MAX),
        0,  // alt_error (not applicable)
        control_mode->speed_error(),
        control_mode->crosstrack_error());
}
```

#### Servo Output Telemetry

```cpp
/**
 * @brief Send actuator output telemetry
 * @details Transmits RC_CHANNELS_SCALED message with current motor/servo
 *          commands scaled to -10000 to 10000 range for GCS display
 */
void GCS_MAVLINK_Rover::send_servo_out()
{
    float motor1, motor3;
    
    if (rover.g2.motors.have_skid_steering()) {
        // Skid steering: separate left/right motor outputs
        motor1 = 10000 * (SRV_Channels::get_output_scaled(SRV_Channel::k_throttleLeft) * 0.001f);
        motor3 = 10000 * (SRV_Channels::get_output_scaled(SRV_Channel::k_throttleRight) * 0.001f);
    } else {
        // Regular steering: steering + throttle outputs  
        motor1 = 10000 * (SRV_Channels::get_output_scaled(SRV_Channel::k_steering) / 4500.0f);
        motor3 = 10000 * (SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) * 0.01f);
    }

    mavlink_msg_rc_channels_scaled_send(
        chan,
        millis(),
        0,  // port 0
        motor1,    // steering or left motor
        0,         // unused
        motor3,    // throttle or right motor  
        0, 0, 0, 0, 0,  // unused channels
        receiver_rssi());
}
```

#### PID Tuning Telemetry

The system supports real-time PID controller telemetry for performance optimization:

```cpp
/**
 * @brief Send PID controller tuning data
 * @details Streams internal PID state for multiple controllers based on
 *          GCS_PID_MASK parameter configuration. Enables real-time tuning
 *          and performance analysis.
 * 
 * Supported PIDs:
 * - Bit 0: Steering rate controller
 * - Bit 1: Throttle speed controller  
 * - Bit 2: Pitch to throttle controller
 * - Bit 3: Left wheel rate controller
 * - Bit 4: Right wheel rate controller
 * - Bit 5: Sailboat heel controller
 * - Bit 6: Position velocity North controller
 * - Bit 7: Position velocity East controller
 */
void GCS_MAVLINK_Rover::send_pid_tuning() override
{
    const AP_PIDInfo *pid_info;

    // Steering rate control PID
    if (g.gcs_pid_mask & 1) {
        pid_info = &g2.attitude_control.get_steering_rate_pid().get_pid_info();
        mavlink_msg_pid_tuning_send(chan, PID_TUNING_STEER,
                                   pid_info->target,
                                   pid_info->actual,
                                   pid_info->FF,
                                   pid_info->P,  
                                   pid_info->I,
                                   pid_info->D,
                                   pid_info->slew_rate,
                                   pid_info->Dmod);
    }
    // Additional PID controllers follow similar pattern...
}
```

### Sensor Data Streaming

#### Rangefinder Telemetry

```cpp
/**
 * @brief Send rangefinder sensor data
 * @details Transmits RANGEFINDER message with distance and voltage from
 *          the closest detected obstacle across all rangefinder sensors
 */
void GCS_MAVLINK_Rover::send_rangefinder() const
{
    float distance = 0;
    float voltage = 0;
    bool got_one = false;

    // Report smallest distance of all rangefinders
    for (uint8_t i = 0; i < rover.rangefinder.num_sensors(); i++) {
        AP_RangeFinder_Backend *s = rover.rangefinder.get_backend(i);
        if (s == nullptr) {
            continue;
        }
        if (!got_one || s->distance() < distance) {
            distance = s->distance();
            voltage = s->voltage_mv();
            got_one = true;
        }
    }

    if (got_one) {
        mavlink_msg_rangefinder_send(chan, distance, voltage);
    }
}
```

## Command and Control Interface

### MAVLink Command Processing

The command interface supports comprehensive vehicle control through the MAVLink command protocol with proper validation and error handling.

#### Command Handler Architecture

```cpp
/**
 * @brief Process MAVLink COMMAND_INT messages
 * @param packet Command parameters and target information
 * @param msg Original MAVLink message for context
 * @return MAV_RESULT Command acceptance and execution result
 * 
 * @details Handles rover-specific commands while delegating common commands
 *          to base implementation. Provides comprehensive validation and
 *          error reporting for reliable operation.
 */
MAV_RESULT GCS_MAVLINK_Rover::handle_command_int_packet(const mavlink_command_int_t &packet, 
                                                      const mavlink_message_t &msg)
{
    switch (packet.command) {
    case MAV_CMD_DO_CHANGE_SPEED:
        // Speed change command with type validation
        switch (SPEED_TYPE(packet.param1)) {
            case SPEED_TYPE_CLIMB_SPEED:
            case SPEED_TYPE_DESCENT_SPEED:
            case SPEED_TYPE_ENUM_END:
                return MAV_RESULT_DENIED;  // Not applicable to rovers
                
            case SPEED_TYPE_AIRSPEED:      // Treated as ground speed
            case SPEED_TYPE_GROUNDSPEED:
                break;
        }
        
        if (!rover.control_mode->set_desired_speed(packet.param2)) {
            return MAV_RESULT_FAILED;
        }
        return MAV_RESULT_ACCEPTED;

    case MAV_CMD_DO_REPOSITION:
        return handle_command_int_do_reposition(packet);

    case MAV_CMD_DO_SET_REVERSE:
        // Direction control: 0=Forward, 1=Reverse
        rover.control_mode->set_reversed(is_equal(packet.param1, 1.0f));
        return MAV_RESULT_ACCEPTED;

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        if (rover.set_mode(rover.mode_rtl, ModeReason::GCS_COMMAND)) {
            return MAV_RESULT_ACCEPTED;
        }
        return MAV_RESULT_FAILED;

    case MAV_CMD_DO_MOTOR_TEST:
        // Motor testing for diagnostics
        return rover.mavlink_motor_test_start(*this,
                                            (AP_MotorsUGV::motor_test_order)packet.param1,
                                            static_cast<uint8_t>(packet.param2),
                                            static_cast<int16_t>(packet.param3),
                                            packet.param4);

    default:
        return GCS_MAVLINK::handle_command_int_packet(packet, msg);
    }
}
```

#### Repositioning Command Handler

```cpp
/**
 * @brief Handle DO_REPOSITION command for guided navigation
 * @param packet Command with target position and speed
 * @return MAV_RESULT Command processing result
 * 
 * @details Validates target location and switches to GUIDED mode if necessary.
 *          Supports optional speed override and comprehensive error checking.
 * 
 * @note Requires valid GPS position and reasonable target coordinates
 * @warning Rejects zero coordinates to prevent navigation to null island
 */
MAV_RESULT GCS_MAVLINK_Rover::handle_command_int_do_reposition(const mavlink_command_int_t &packet)
{
    const bool change_modes = ((int32_t)packet.param2 & MAV_DO_REPOSITION_FLAGS_CHANGE_MODE) == MAV_DO_REPOSITION_FLAGS_CHANGE_MODE;

    if (!rover.control_mode->in_guided_mode() && !change_modes) {
        return MAV_RESULT_DENIED;
    }

    // Sanity check location coordinates
    if (!check_latlng(packet.x, packet.y)) {
        return MAV_RESULT_DENIED;
    }
    if (packet.x == 0 && packet.y == 0) {
        return MAV_RESULT_DENIED;
    }

    Location requested_location {};
    if (!location_from_command_t(packet, requested_location)) {
        return MAV_RESULT_DENIED;
    }

    // Switch to GUIDED mode if required
    if (!rover.control_mode->in_guided_mode()) {
        if (!rover.set_mode(Mode::Number::GUIDED, ModeReason::GCS_COMMAND)) {
            return MAV_RESULT_FAILED;
        }
    }

    // Set optional speed override
    if (is_positive(packet.param1)) {
        if (!rover.control_mode->set_desired_speed(packet.param1)) {
            return MAV_RESULT_FAILED;
        }
    }

    // Set the navigation destination
    if (!rover.mode_guided.set_desired_location(requested_location)) {
        return MAV_RESULT_FAILED;
    }

    return MAV_RESULT_ACCEPTED;
}
```

### Attitude and Position Control

#### Attitude Target Handler

```cpp
/**
 * @brief Handle SET_ATTITUDE_TARGET messages for direct attitude control
 * @param msg MAVLink message with attitude and thrust commands
 * 
 * @details Processes quaternion or yaw rate commands with thrust control.
 *          Converts thrust to ground speed and handles both absolute heading
 *          and turn rate control modes.
 * 
 * @note Only active in GUIDED mode for safety
 * @warning Requires thrust field to be enabled in type_mask
 */
void GCS_MAVLINK_Rover::handle_set_attitude_target(const mavlink_message_t &msg)
{
    mavlink_set_attitude_target_t packet;
    mavlink_msg_set_attitude_target_decode(&msg, &packet);

    // Exit if vehicle is not in Guided mode
    if (!rover.control_mode->in_guided_mode()) {
        return;
    }

    // Ensure type_mask specifies to use thrust
    if ((packet.type_mask & MAVLINK_SET_ATT_TYPE_MASK_THROTTLE_IGNORE) != 0) {
        return;
    }

    // Convert thrust to ground speed
    packet.thrust = constrain_float(packet.thrust, -1.0f, 1.0f);
    const float target_speed = rover.control_mode->get_speed_default() * packet.thrust;

    if ((packet.type_mask & MAVLINK_SET_ATT_TYPE_MASK_YAW_RATE_IGNORE) != 0) {
        // Use quaternion for absolute heading
        float target_heading_cd = degrees(Quaternion(packet.q[0], packet.q[1], 
                                                   packet.q[2], packet.q[3]).get_euler_yaw()) * 100.0f;
        rover.mode_guided.set_desired_heading_and_speed(target_heading_cd, target_speed);
    } else {
        // Use body_yaw_rate for turn rate control
        rover.mode_guided.set_desired_turn_rate_and_speed((RAD_TO_DEG * packet.body_yaw_rate) * 100.0f, target_speed);
    }
}
```

### Manual Control Integration

```cpp
/**
 * @brief Handle MANUAL_CONTROL messages for joystick input
 * @param packet Manual control inputs
 * @param tnow Current timestamp for input validation
 * 
 * @details Processes joystick input for direct vehicle control.
 *          Maps Y-axis to steering and Z-axis to throttle with
 *          appropriate scaling and override timeout handling.
 */
void GCS_MAVLINK_Rover::handle_manual_control_axes(const mavlink_manual_control_t &packet, 
                                                  const uint32_t tnow)
{
    manual_override(rover.channel_steer, packet.y, 1000, 2000, tnow);
    manual_override(rover.channel_throttle, packet.z, 1000, 2000, tnow);
}
```

## Communication Channel Management

### Multi-GCS Support

The communication system supports multiple simultaneous ground control station connections with independent configuration and message routing.

#### Channel Backend Creation

```cpp
/**
 * @brief Create new MAVLink backend for communication channel
 * @param uart UART driver for the communication link  
 * @return GCS_MAVLINK_Rover* New backend instance
 * 
 * @details Instantiates rover-specific MAVLink backend with full protocol
 *          support. Each backend handles independent communication channel
 *          with separate message queues and configuration.
 */
GCS_MAVLINK_Rover *GCS_Rover::new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override 
{
    return NEW_NOTHROW GCS_MAVLINK_Rover(uart);
}
```

#### Channel Configuration

| Parameter | Purpose | Default | Range |
|-----------|---------|---------|-------|
| `SERIAL1_PROTOCOL` | Enable MAVLink on UART | 1 (MAVLink1) | 0-23 |
| `SERIAL1_BAUD` | Communication speed | 57600 | 1200-2000000 |
| `SR1_EXTRA1` | Extended status rate | 4 Hz | 0-50 |
| `SR1_EXTRA2` | VFR_HUD message rate | 4 Hz | 0-50 |
| `SR1_EXTRA3` | AHRS and position | 2 Hz | 0-50 |
| `SR1_POSITION` | Global position | 2 Hz | 0-50 |
| `SR1_RAW_CTRL` | RC channel outputs | 1 Hz | 0-50 |

### Message Prioritization

The telemetry system implements intelligent message prioritization to optimize bandwidth usage:

```cpp
/**
 * @brief Send message based on priority and bandwidth availability
 * @param id Message type identifier
 * @return bool True if message was sent successfully
 * 
 * @details Handles rover-specific messages with appropriate priority.
 *          High-priority messages (servo outputs, navigation) get precedence
 *          over diagnostic messages during bandwidth constraints.
 */
bool GCS_MAVLINK_Rover::try_send_message(enum ap_message id)
{
    switch (id) {
    case MSG_SERVO_OUT:
        CHECK_PAYLOAD_SIZE(RC_CHANNELS_SCALED);
        send_servo_out();
        break;

    case MSG_NAV_CONTROLLER_OUTPUT:
        if (rover.control_mode->is_autopilot_mode()) {
            CHECK_PAYLOAD_SIZE(NAV_CONTROLLER_OUTPUT);
            send_nav_controller_output();
        }
        break;

    case MSG_POSITION_TARGET_GLOBAL_INT:
        CHECK_PAYLOAD_SIZE(POSITION_TARGET_GLOBAL_INT);
        send_position_target_global_int();
        break;

    case MSG_PID_TUNING:
        CHECK_PAYLOAD_SIZE(PID_TUNING);
        send_pid_tuning();
        break;

    default:
        return GCS_MAVLINK::try_send_message(id);
    }
    return true;
}
```

## Security Features

### MAVLink Message Signing

The communication system supports cryptographic message signing to prevent unauthorized command injection and ensure message integrity.

#### Security Configuration

| Parameter | Purpose | Default | Security Level |
|-----------|---------|---------|---------------|
| `GCS_PID_MASK` | PID telemetry enable | 0 | Information disclosure |
| `SERIAL_PASS1` | Serial passthrough | -1 (disabled) | Tunnel access control |
| `BRD_SERIAL_NUM` | Board serial number | Auto | Device identification |

#### Authentication Features

- **Message Signing**: HMAC-SHA256 authentication prevents command tampering
- **Timestamp Validation**: Anti-replay protection with monotonic timestamps  
- **Channel Security**: USB connections bypass signing for trusted local access
- **Accept Lists**: Configurable unsigned message acceptance for telemetry

#### Implementation Example

```cpp
// Message signing validation occurs automatically in base GCS_MAVLINK class
// Rover-specific commands inherit security context from parent message
MAV_RESULT GCS_MAVLINK_Rover::handle_command_int_packet(const mavlink_command_int_t &packet, 
                                                      const mavlink_message_t &msg)
{
    // Security validation already performed by base class
    // Safe to process authenticated commands
    switch (packet.command) {
        case MAV_CMD_DO_CHANGE_SPEED:
            // Command authenticated - safe to execute
            return handle_speed_change(packet);
        // ... other commands
    }
}
```

## Integration Examples

### Basic GCS Connection

```cpp
/**
 * @brief Initialize MAVLink communication on UART
 * @details Example setup for ground control station connection
 */
void setup_gcs_communication() {
    // Configure UART for MAVLink (typically SERIAL1)
    // SERIAL1_PROTOCOL = 1 (MAVLink v1) or 2 (MAVLink v2)
    // SERIAL1_BAUD = 57600 (common GCS baud rate)
    
    // Set telemetry rates for different message groups
    // SR1_EXTRA1 = 4    // Extended status (mode, battery, etc.)
    // SR1_EXTRA2 = 4    // VFR HUD (speed, altitude, heading)
    // SR1_EXTRA3 = 2    // AHRS, attitude, position  
    // SR1_POSITION = 2  // Global position
    // SR1_RAW_CTRL = 1  // RC input/servo output
    
    // Enable specific rover telemetry
    // SR1_RAW_SENS = 1  // IMU, barometer, compass
    // SR1_RC_CHAN = 1   // RC channel values
}
```

### Mission Upload Integration

```cpp
/**
 * @brief Handle mission upload from ground control station
 * @param cmd Mission command received via MAVLink
 * @return bool True if mission command accepted
 */
bool GCS_MAVLINK_Rover::handle_guided_request(AP_Mission::Mission_Command &cmd)
{
    if (!rover.control_mode->in_guided_mode()) {
        // Only accept position updates when in GUIDED mode
        return false;
    }

    // Make any new waypoint uploaded instant (in case already in Guided mode)
    return rover.mode_guided.set_desired_location(cmd.content.location);
}
```

### Real-time Control Example

```python
# Python example using pymavlink for real-time rover control
from pymavlink import mavutil

# Connect to rover
connection = mavutil.mavlink_connection('udp:127.0.0.1:14550')

# Wait for heartbeat
connection.wait_heartbeat()
print(f"Connected to system {connection.target_system}")

# Set guided mode
connection.mav.set_mode_send(
    connection.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    15)  # GUIDED mode

# Send position target
connection.mav.set_position_target_global_int_send(
    0,  # time_boot_ms
    connection.target_system,
    connection.target_component,
    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
    0b0000111111111000,  # type_mask (positions only)
    -35.363261 * 1e7,    # lat
    149.165230 * 1e7,    # lon  
    20,                  # alt
    0, 0, 0,            # velocities (ignored)
    0, 0, 0,            # accelerations (ignored)
    0, 0)               # yaw, yaw_rate (ignored)

# Monitor navigation progress
while True:
    msg = connection.recv_match(type='NAV_CONTROLLER_OUTPUT', blocking=True)
    if msg:
        print(f"Distance to target: {msg.wp_dist}m, Cross-track error: {msg.xtrack_error}m")
        if msg.wp_dist < 2.0:  # Within 2 meters
            print("Target reached!")
            break
```

## Troubleshooting Guide

### Common Communication Issues

#### No Heartbeat from Vehicle

**Symptoms**: Ground control station shows "No Heartbeat" or connection timeout

**Diagnosis**:
1. Check UART configuration: `SERIAL1_PROTOCOL = 1` or `2`
2. Verify baud rate matching: `SERIAL1_BAUD = 57600`
3. Test physical connection and cable integrity
4. Monitor with MAVProxy: `mavproxy.py --master=/dev/ttyUSB0 --baud=57600`

**Resolution**:
```cpp
// Verify heartbeat transmission in GCS_Rover
uint32_t GCS_Rover::custom_mode() const
{
    // Should return valid mode number
    return (uint32_t)rover.control_mode->mode_number();
}
```

#### Commands Not Accepted

**Symptoms**: MAV_RESULT_DENIED responses, commands ignored

**Diagnosis**:
1. Check vehicle mode compatibility
2. Verify message signing configuration  
3. Confirm parameter ranges and validation
4. Monitor with `--show-errors` in MAVProxy

**Resolution**:
```cpp
// Command validation example
MAV_RESULT GCS_MAVLINK_Rover::handle_command_int_do_reposition(const mavlink_command_int_t &packet)
{
    // Must be in GUIDED mode or allow mode changes
    if (!rover.control_mode->in_guided_mode() && !change_modes) {
        return MAV_RESULT_DENIED;  // Mode not compatible
    }
    
    // Validate coordinates
    if (!check_latlng(packet.x, packet.y)) {
        return MAV_RESULT_DENIED;  // Invalid coordinates
    }
    
    // Process command...
}
```

#### Telemetry Rate Issues  

**Symptoms**: Slow or missing telemetry updates, bandwidth warnings

**Diagnosis**:
1. Check SR1_* parameters for message rates
2. Monitor link bandwidth utilization
3. Verify UART buffer sizes and flow control
4. Test with reduced message rates

**Resolution**:
```cpp
// Bandwidth management in try_send_message
bool GCS_MAVLINK_Rover::try_send_message(enum ap_message id)
{
    switch (id) {
    case MSG_SERVO_OUT:
        CHECK_PAYLOAD_SIZE(RC_CHANNELS_SCALED);  // Ensure bandwidth available
        send_servo_out();
        break;
    // ...
    }
}
```

### Protocol Configuration Issues

#### MAVLink Version Compatibility

**Issue**: Mixed MAVLink v1/v2 causing message corruption

**Solution**:
- Use `SERIAL1_PROTOCOL = 2` for MAVLink v2
- Enable signing: `SERIAL1_OPTIONS = 0` (unsigned) or `1` (signed)
- Verify ground station MAVLink version support

#### System ID Conflicts

**Issue**: Multiple vehicles with same system ID

**Solution**:
```cpp
// Configure unique system IDs
// SYSID_THISMAV = 1 (default, change for multiple vehicles)
// Component ID automatically set to MAV_COMP_ID_AUTOPILOT1

// Verify in heartbeat message
mavlink_msg_heartbeat_send(
    chan,
    rover.frame_type(),
    MAV_AUTOPILOT_ARDUPILOTMEGA,
    base_mode(),
    custom_mode(),
    vehicle_system_status());
```

### Performance Optimization

#### High CPU Usage from Telemetry

**Symptoms**: Main loop timing degradation, performance warnings

**Solution**:
1. Reduce telemetry rates: Lower SR1_* parameters
2. Disable unnecessary PID tuning: `GCS_PID_MASK = 0`
3. Optimize message prioritization
4. Monitor with performance counters

#### Memory Issues

**Symptoms**: Low memory warnings, communication dropouts

**Solution**:
1. Reduce message queue sizes in source configuration
2. Lower telemetry rates during high-bandwidth operations
3. Monitor heap usage and stack overflow detection
4. Consider firmware build optimizations

## Performance Characteristics

### Latency Specifications

| Communication Path | Typical Latency | Maximum Latency | Factors |
|-------------------|----------------|-----------------|---------|
| Command to Execution | 10-50ms | 100ms | Mode validation, safety checks |
| Telemetry Update | 20-250ms | 1000ms | Message rate, bandwidth |
| Heartbeat Response | <100ms | 1000ms | System load, buffer full |
| Parameter Update | 50-200ms | 2000ms | EEPROM write, validation |

### Bandwidth Utilization

| Message Type | Size (bytes) | Rate (Hz) | Bandwidth (bps) | Priority |
|-------------|-------------|-----------|-----------------|----------|
| HEARTBEAT | 9 | 1 | 72 | Critical |
| ATTITUDE | 32 | 10 | 2560 | High |
| GLOBAL_POSITION_INT | 28 | 5 | 1120 | High |
| NAV_CONTROLLER_OUTPUT | 26 | 10 | 2080 | Medium |
| RC_CHANNELS_SCALED | 22 | 4 | 704 | Medium |
| SYS_STATUS | 31 | 1 | 248 | Low |

### Scalability Considerations

- **Maximum GCS Connections**: 4 simultaneous (hardware dependent)
- **Message Queue Depth**: 32 messages per channel
- **Parameter Count**: 500+ configurable parameters
- **Mission Waypoints**: 700+ waypoints (EEPROM dependent)
- **Telemetry Streams**: 8 independent message groups

## Conclusion

The ArduPilot Rover communication system provides a comprehensive, robust interface for ground control station integration with advanced features including real-time telemetry, secure command processing, and multi-channel support. The modular architecture enables easy extension while maintaining compatibility with standard MAVLink ground control stations and custom applications.

For additional information and support:
- ArduPilot Documentation: https://ardupilot.org/rover/
- MAVLink Protocol: https://mavlink.io/en/
- Community Support: https://discuss.ardupilot.org/

---

**API Version**: ArduPilot 4.5+  
**Protocol Support**: MAVLink 1.0/2.0  
**Last Updated**: 2024  
**Maintainers**: ArduPilot Development Team