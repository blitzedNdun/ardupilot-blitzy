# AntennaTracker GCS Interface API Documentation

## Overview

The AntennaTracker Ground Control Station (GCS) interface provides comprehensive communication capabilities between the antenna tracker vehicle and external ground control stations. The interface implements the MAVLink 2.0 protocol standard, enabling bidirectional telemetry, command execution, and data streaming functionality.

This API documentation covers the complete ground control station communication interfaces including the `GCS_Tracker` class, `GCS_MAVLink_Tracker` backend implementation, and all associated MAVLink protocol support mechanisms.

## Architecture

```mermaid
graph TB
    subgraph "AntennaTracker GCS Architecture"
        A[GCS_Tracker<br/>Main Interface] --> B[GCS_MAVLink_Tracker<br/>Protocol Backend]
        
        subgraph "Protocol Support"
            C[MAVLink 2.0 Protocol]
            D[Data Stream Management]
            E[Command Processing]
            F[Status Reporting]
        end
        
        subgraph "Communication Channels"
            G[UART/Serial Links]
            H[USB Connection]
            I[Network Interfaces]
        end
        
        B --> C
        B --> D
        B --> E
        B --> F
        
        C --> G
        C --> H
        C --> I
    end
```

## Class Documentation

### GCS_Tracker Class

**Source:** `AntennaTracker/GCS_Tracker.h`, `AntennaTracker/GCS_Tracker.cpp`

The `GCS_Tracker` class serves as the primary interface for ground control station communication in the AntennaTracker vehicle. It extends the base `GCS` class to provide antenna tracker-specific functionality including data stream management, sensor status reporting, and protocol-specific communication handling.

#### Class Declaration

```cpp
class GCS_Tracker : public GCS
{
    friend class Tracker;
    friend class GCS_MAVLINK_Tracker;

public:
    // Channel management methods
    GCS_MAVLINK_CHAN_METHOD_DEFINITIONS(GCS_MAVLINK_Tracker);
    
    // System status and identification
    void update_vehicle_sensor_status_flags() override;
    uint32_t custom_mode() const override;
    MAV_TYPE frame_type() const override;

protected:
    // Backend factory method
    GCS_MAVLINK_Tracker *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override;

private:
    // Data stream request methods
    void request_datastream_position(uint8_t sysid, uint8_t compid);
    void request_datastream_airpressure(uint8_t sysid, uint8_t compid);
};
```

#### Public Methods

##### update_vehicle_sensor_status_flags()

```cpp
/**
 * @brief Update vehicle sensor status flags for GCS reporting
 * 
 * @details Updates the sensor status flags that are reported to ground control
 *          stations via the SYS_STATUS MAVLink message. This method configures
 *          the present, enabled, and health status for antenna tracker-specific
 *          sensors and subsystems.
 * 
 * The method sets the following status flags:
 * - MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL: Angular rate control system
 * - MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION: Attitude stabilization
 * - MAV_SYS_STATUS_SENSOR_YAW_POSITION: Yaw position control
 * 
 * @note This method is called automatically by the telemetry system
 * @warning Modifying sensor flags affects GCS display and autopilot awareness
 * 
 * @see MAVLink SYS_STATUS message documentation
 * @see control_sensors_present, control_sensors_enabled, control_sensors_health
 */
void update_vehicle_sensor_status_flags() override;
```

**Implementation Details:**
- Sets sensor flags for angular rate control, attitude stabilization, and yaw position
- Updates present, enabled, and health status simultaneously
- Called periodically by the telemetry system for SYS_STATUS message generation

##### custom_mode()

```cpp
/**
 * @brief Get the current vehicle flight mode as a custom mode number
 * 
 * @details Returns the current flight mode of the antenna tracker as a 32-bit
 *          custom mode identifier. This value corresponds to the Mode::Number
 *          enumeration values defined in the tracker mode system.
 * 
 * @return uint32_t Current flight mode number
 * 
 * Available modes:
 * - MANUAL: Manual servo control mode
 * - STOP: Stationary tracking disabled
 * - SCAN: Automated scanning pattern
 * - SERVOTEST: Servo testing and calibration
 * - AUTO: Autonomous tracking mode
 * - GUIDED: Guided mode for external control
 * - INITIALISING: System initialization mode
 * 
 * @note Used for MAVLink HEARTBEAT message mode reporting
 * @see Mode::Number enumeration for mode definitions
 */
uint32_t custom_mode() const override;
```

**Usage Example:**
```cpp
uint32_t current_mode = tracker.gcs().custom_mode();
if (current_mode == (uint32_t)Mode::Number::AUTO) {
    // Tracker is in autonomous tracking mode
}
```

##### frame_type()

```cpp
/**
 * @brief Get the MAVLink frame type identifier for antenna tracker
 * 
 * @details Returns the MAVLink vehicle type identifier that classifies this
 *          vehicle as an antenna tracker system. This information is used by
 *          ground control stations to determine appropriate interface layouts
 *          and available commands.
 * 
 * @return MAV_TYPE Always returns MAV_TYPE_ANTENNA_TRACKER
 * 
 * @note Used in MAVLink HEARTBEAT message for vehicle identification
 * @see MAVLink MAV_TYPE enumeration documentation
 */
MAV_TYPE frame_type() const override;
```

#### Protected Methods

##### new_gcs_mavlink_backend()

```cpp
/**
 * @brief Factory method for creating MAVLink backend instances
 * 
 * @details Creates and returns a new GCS_MAVLink_Tracker backend instance
 *          configured with the specified UART driver. This method is called
 *          by the base GCS class when establishing new communication channels.
 * 
 * @param[in] uart UART driver instance for the communication channel
 * @return GCS_MAVLink_Tracker* Pointer to new backend instance
 * 
 * @note Called automatically during communication channel initialization
 * @warning Returned pointer must be managed by the calling code
 */
GCS_MAVLINK_Tracker *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override;
```

#### Private Methods

##### request_datastream_position()

```cpp
/**
 * @brief Request position data stream from target vehicle
 * 
 * @details Sends MAVLink REQUEST_DATA_STREAM messages to the specified target
 *          system requesting position telemetry data. The request is sent on
 *          all available GCS channels with the configured update rate.
 * 
 * @param[in] sysid Target system ID to request data from
 * @param[in] compid Target component ID to request data from
 * 
 * The method requests:
 * - MAV_DATA_STREAM_POSITION: Position, velocity, and navigation data
 * - Update rate: Configured via mavlink_update_rate parameter
 * - Stream control: Enables continuous streaming (start=1)
 * 
 * @note Called automatically when a tracking target is identified
 * @see request_datastream_airpressure() for pressure data requests
 * @see mavlink_update_rate parameter for rate configuration
 */
void request_datastream_position(uint8_t sysid, uint8_t compid);
```

**Protocol Details:**
```cpp
// MAVLink message sent:
mavlink_msg_request_data_stream_send(
    channel,                           // Communication channel
    sysid,                            // Target system ID
    compid,                           // Target component ID
    MAV_DATA_STREAM_POSITION,         // Position data stream
    tracker.g.mavlink_update_rate,    // Update rate (Hz)
    1                                 // Start streaming
);
```

##### request_datastream_airpressure()

```cpp
/**
 * @brief Request air pressure data stream from target vehicle
 * 
 * @details Sends MAVLink REQUEST_DATA_STREAM messages to the specified target
 *          system requesting raw sensor data including barometric pressure.
 *          The request enables altitude-based tracking calculations.
 * 
 * @param[in] sysid Target system ID to request data from
 * @param[in] compid Target component ID to request data from
 * 
 * The method requests:
 * - MAV_DATA_STREAM_RAW_SENSORS: Raw sensor data including barometer
 * - Update rate: Configured via mavlink_update_rate parameter
 * - Stream control: Enables continuous streaming (start=1)
 * 
 * @note Called automatically when a tracking target is identified
 * @see request_datastream_position() for position data requests
 * @see MAVLink SCALED_PRESSURE message handling
 */
void request_datastream_airpressure(uint8_t sysid, uint8_t compid);
```

### GCS_MAVLink_Tracker Class

**Source:** `AntennaTracker/GCS_MAVLink_Tracker.h`, `AntennaTracker/GCS_MAVLink_Tracker.cpp`

The `GCS_MAVLink_Tracker` class implements the MAVLink protocol backend for antenna tracker communication. It handles specific MAVLink message processing, command execution, and telemetry generation tailored for antenna tracking operations.

#### Class Declaration

```cpp
class GCS_MAVLINK_Tracker : public GCS_MAVLINK
{
public:
    using GCS_MAVLINK::GCS_MAVLINK;

protected:
    // Command handling methods
    MAV_RESULT handle_command_component_arm_disarm(const mavlink_command_int_t &packet) override;
    MAV_RESULT _handle_command_preflight_calibration_baro(const mavlink_message_t &msg) override;
    MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;
    
    // Telemetry methods
    void send_nav_controller_output() const override;
    void send_pid_tuning() override;
    uint8_t send_available_mode(uint8_t index) const override;
    bool try_send_message(enum ap_message id) override;
    
    // Status methods
    int32_t global_position_int_relative_alt() const override;
    uint8_t base_mode() const override;
    MAV_STATE vehicle_system_status() const override;

private:
    // Message processing methods
    void packetReceived(const mavlink_status_t &status, const mavlink_message_t &msg) override;
    void handle_message(const mavlink_message_t &msg) override;
    void mavlink_check_target(const mavlink_message_t &msg);
    
    // Specific message handlers
    void handle_message_mission_write_partial_list(const mavlink_message_t &msg);
    void handle_message_mission_item(const mavlink_message_t &msg);
    void handle_message_manual_control(const mavlink_message_t &msg);
    void handle_message_global_position_int(const mavlink_message_t &msg);
    void handle_message_scaled_pressure(const mavlink_message_t &msg);
    void handle_set_attitude_target(const mavlink_message_t &msg);
    
    void send_global_position_int() override;
    
    bool waypoint_receiving;
};
```

#### Protected Methods

##### handle_command_component_arm_disarm()

```cpp
/**
 * @brief Handle MAVLink component arm/disarm command
 * 
 * @details Processes MAV_CMD_COMPONENT_ARM_DISARM commands to control servo
 *          arming state. When armed, servos are enabled for tracking operations.
 *          When disarmed, servos are disabled for safety.
 * 
 * @param[in] packet MAVLink command packet containing arm/disarm parameters
 * @return MAV_RESULT Command execution result
 * 
 * Command parameters:
 * - param1 = 1.0: Arm servos for tracking operations
 * - param1 = 0.0: Disarm servos and disable tracking
 * 
 * @retval MAV_RESULT_ACCEPTED Command executed successfully
 * @retval MAV_RESULT_UNSUPPORTED Invalid parameter value
 * 
 * @note Servo arming enables physical antenna movement
 * @warning Ensure antenna has clear range of motion before arming
 * @see tracker.arm_servos(), tracker.disarm_servos()
 */
MAV_RESULT handle_command_component_arm_disarm(const mavlink_command_int_t &packet) override;
```

##### _handle_command_preflight_calibration_baro()

```cpp
/**
 * @brief Handle barometer calibration command
 * 
 * @details Processes MAV_CMD_PREFLIGHT_CALIBRATION commands for barometer
 *          calibration. After successful calibration, the altitude difference
 *          is zeroed on the next barometer update for accurate tracking.
 * 
 * @param[in] msg MAVLink message containing calibration parameters
 * @return MAV_RESULT Command execution result
 * 
 * @retval MAV_RESULT_ACCEPTED Calibration initiated successfully
 * @retval MAV_RESULT_FAILED Calibration failed to start
 * 
 * @note Sets need_altitude_calibration flag for next baro update
 * @see nav_status.need_altitude_calibration flag
 */
MAV_RESULT _handle_command_preflight_calibration_baro(const mavlink_message_t &msg) override;
```

##### handle_command_int_packet()

```cpp
/**
 * @brief Handle MAVLink command integer packets
 * 
 * @details Processes specific MAVLink commands that use integer parameters.
 *          Supports servo testing and mission start commands specific to
 *          antenna tracker operations.
 * 
 * @param[in] packet Command packet with integer parameters
 * @param[in] msg Original MAVLink message
 * @return MAV_RESULT Command execution result
 * 
 * Supported commands:
 * - MAV_CMD_DO_SET_SERVO: Set servo position for testing
 *   * param1: Servo number (1-based)
 *   * param2: Servo position (PWM microseconds)
 * - MAV_CMD_MISSION_START: Start autonomous tracking mode
 * 
 * @retval MAV_RESULT_ACCEPTED Command executed successfully
 * @retval MAV_RESULT_FAILED Command execution failed
 * @retval MAV_RESULT_UNSUPPORTED Command not supported
 * 
 * @note MAV_CMD_DO_SET_SERVO automatically switches to SERVOTEST mode
 * @see tracker.mode_servotest.set_servo()
 */
MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;
```

##### send_nav_controller_output()

```cpp
/**
 * @brief Send navigation controller output telemetry
 * 
 * @details Transmits NAV_CONTROLLER_OUTPUT MAVLink message containing current
 *          tracking controller status including bearing, pitch, distance, and
 *          altitude difference to the tracked target.
 * 
 * Message fields:
 * - nav_roll: Always 0 (not used for antenna tracker)
 * - nav_pitch: Current pitch servo output (degrees)
 * - nav_bearing: Bearing to target (degrees)
 * - target_bearing: Same as nav_bearing for antenna tracker
 * - wp_dist: Distance to target (meters, max UINT16_MAX)
 * - alt_error: Altitude difference based on configured source
 * - aspd_error: Always 0 (not applicable)
 * - xtrack_error: Always 0 (not applicable)
 * 
 * @note Altitude source selected via g.alt_source parameter
 * @see nav_status.alt_difference_baro, nav_status.alt_difference_gps
 * @see ALT_SOURCE_BARO, ALT_SOURCE_GPS configuration options
 */
void send_nav_controller_output() const override;
```

##### send_pid_tuning()

```cpp
/**
 * @brief Send PID tuning telemetry messages
 * 
 * @details Transmits PID_TUNING MAVLink messages for pitch and yaw controllers
 *          when enabled via the gcs_pid_mask parameter. Used for real-time
 *          controller tuning and performance analysis.
 * 
 * Transmitted PID data:
 * - Target value: Controller setpoint
 * - Actual value: Current measured value
 * - FF: Feedforward term contribution
 * - P: Proportional term contribution
 * - I: Integral term contribution
 * - D: Derivative term contribution
 * - Slew rate: Rate limiting applied
 * - D modifier: Derivative term modification
 * 
 * Controller selection via gcs_pid_mask parameter:
 * - Bit 0 (value 1): Enable pitch PID tuning messages
 * - Bit 1 (value 2): Enable yaw PID tuning messages
 * 
 * @note Messages sent only when sufficient bandwidth available
 * @see g.gcs_pid_mask parameter for enabling specific controllers
 * @see pidPitch2Srv, pidYaw2Srv controller instances
 */
void send_pid_tuning() override;
```

##### send_available_mode()

```cpp
/**
 * @brief Send available flight mode information
 * 
 * @details Transmits AVAILABLE_MODES MAVLink message for the specified mode
 *          index. Used by ground control stations to display available flight
 *          modes and their properties.
 * 
 * @param[in] index Mode index (1-based) to send information for
 * @return uint8_t Total number of available modes
 * 
 * Available modes (in order):
 * 1. MANUAL: Manual servo control
 * 2. STOP: Tracking disabled, servos stationary
 * 3. SCAN: Automated scanning pattern
 * 4. GUIDED: External guidance control
 * 5. SERVOTEST: Servo testing and calibration
 * 6. AUTO: Autonomous target tracking
 * 7. INITIALISING: System initialization
 * 
 * @note Index parameter is 1-based, converted to 0-based internally
 * @retval mode_count Total number of supported modes (7)
 * @see Mode classes for detailed mode descriptions
 */
uint8_t send_available_mode(uint8_t index) const override;
```

##### base_mode()

```cpp
/**
 * @brief Get MAVLink base mode flags for current state
 * 
 * @details Calculates and returns the base mode flags that describe the
 *          current operational state of the antenna tracker. These flags
 *          provide generic information about system capabilities and status.
 * 
 * @return uint8_t Base mode flags combination
 * 
 * Base mode flag combinations by tracker mode:
 * - MANUAL: MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
 * - STOP: Only custom mode enabled
 * - SCAN/SERVOTEST/AUTO/GUIDED: MAV_MODE_FLAG_GUIDED_ENABLED | MAV_MODE_FLAG_STABILIZE_ENABLED
 * - INITIALISING: Only custom mode enabled
 * 
 * Additional flags:
 * - MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: Always set
 * - MAV_MODE_FLAG_SAFETY_ARMED: Set when servos are armed and system is not in INITIALISING mode
 * 
 * @note Used in MAVLink HEARTBEAT message generation
 * @see custom_mode() for specific mode identification
 */
uint8_t base_mode() const override;
```

##### vehicle_system_status()

```cpp
/**
 * @brief Get current vehicle system status
 * 
 * @details Returns the MAVLink system status that describes the current
 *          operational state of the antenna tracker vehicle.
 * 
 * @return MAV_STATE Current system status
 * 
 * @retval MAV_STATE_CALIBRATING System is in initialization mode
 * @retval MAV_STATE_ACTIVE System is operational and ready
 * 
 * @note Used in MAVLink HEARTBEAT and SYS_STATUS messages
 * @see tracker.mode_initialising for calibration state detection
 */
MAV_STATE vehicle_system_status() const override;
```

#### Private Methods

##### packetReceived()

```cpp
/**
 * @brief Process received MAVLink packets for tracking operations
 * 
 * @details Intercepts specific MAVLink messages for target tracking before
 *          passing them to the base class handler. Filters messages based on
 *          the configured target system ID to focus on a single tracked vehicle.
 * 
 * @param[in] status MAVLink parser status information
 * @param[in] msg Received MAVLink message
 * 
 * Target filtering:
 * - If sysid_target parameter is set (non-zero), only processes messages from that system
 * - If sysid_target is 0, processes messages from any system
 * 
 * Intercepted message types:
 * - HEARTBEAT: Target vehicle identification and locking
 * - GLOBAL_POSITION_INT: Target position updates for tracking
 * - SCALED_PRESSURE: Target altitude data for tracking calculations
 * 
 * @note Calls base class packetReceived() for standard message processing
 * @see mavlink_check_target() for target identification logic
 * @see tracker.g.sysid_target parameter for target filtering
 */
void packetReceived(const mavlink_status_t &status, const mavlink_message_t &msg) override;
```

##### handle_message()

```cpp
/**
 * @brief Handle received MAVLink messages
 * 
 * @details Processes specific MAVLink messages relevant to antenna tracker
 *          operations including attitude control, mission management, manual
 *          control, and telemetry updates.
 * 
 * @param[in] msg MAVLink message to process
 * 
 * Handled message types:
 * - SET_ATTITUDE_TARGET: External attitude control commands
 * - MISSION_WRITE_PARTIAL_LIST: Home position updates (if enabled)
 * - MISSION_ITEM: Mission waypoint reception (if enabled)
 * - MANUAL_CONTROL: Manual tracking control inputs
 * - GLOBAL_POSITION_INT: Target position updates
 * - SCALED_PRESSURE: Target altitude/pressure updates
 * 
 * @note Calls base class handle_message() for standard processing
 * @see Individual handle_message_* methods for specific processing
 * @see AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED for mission support
 */
void handle_message(const mavlink_message_t &msg) override;
```

##### mavlink_check_target()

```cpp
/**
 * @brief Check and lock onto tracking target from heartbeat
 * 
 * @details Analyzes HEARTBEAT messages to identify and lock onto a suitable
 *          tracking target. Once a target is identified, requests position
 *          and pressure data streams for tracking operations.
 * 
 * @param[in] msg HEARTBEAT MAVLink message to analyze
 * 
 * Target selection criteria:
 * - Excludes antenna trackers (MAV_TYPE_ANTENNA_TRACKER)
 * - Excludes ground control stations (MAV_TYPE_GCS)
 * - Excludes onboard controllers (MAV_TYPE_ONBOARD_CONTROLLER)
 * - Excludes gimbals (MAV_TYPE_GIMBAL)
 * - Accepts aircraft, rovers, boats, submarines, etc.
 * 
 * Target locking process:
 * 1. Set sysid_target parameter to lock onto specific system
 * 2. Request position data stream from target
 * 3. Request air pressure data stream from target
 * 4. Set target_set flag to prevent re-locking
 * 
 * @note Only processes messages when target_set flag is false
 * @see request_datastream_position(), request_datastream_airpressure()
 * @see tracker.target_set flag for lock status
 */
void mavlink_check_target(const mavlink_message_t &msg);
```

##### handle_set_attitude_target()

```cpp
/**
 * @brief Handle SET_ATTITUDE_TARGET message for guided control
 * 
 * @details Processes SET_ATTITUDE_TARGET messages to control antenna pointing
 *          in guided mode. Validates message parameters and applies attitude
 *          commands when the tracker is in guided mode.
 * 
 * @param[in] msg SET_ATTITUDE_TARGET MAVLink message
 * 
 * Message validation requirements:
 * - Body roll rate must be zero
 * - Type mask must ignore body roll rate (bit 0 set)
 * - Type mask must ignore throttle (bit 6 set)
 * - Type mask must not ignore attitude (bit 7 clear)
 * - Must not ignore both pitch and yaw rates simultaneously
 * 
 * Supported control modes:
 * - Quaternion attitude targets: q[0], q[1], q[2], q[3]
 * - Optional yaw rate control: body_yaw_rate parameter
 * - Rate control selection via type_mask bit 2
 * 
 * @note Only processes commands when tracker is in GUIDED mode
 * @see tracker.mode_guided.set_angle() for attitude command execution
 * @see SET_ATTITUDE_TARGET message documentation for type_mask details
 */
void handle_set_attitude_target(const mavlink_message_t &msg);
```

#### Message Handler Methods

##### handle_message_global_position_int()

```cpp
/**
 * @brief Handle GLOBAL_POSITION_INT message for position tracking
 * 
 * @details Processes GLOBAL_POSITION_INT messages containing target vehicle
 *          position information. Updates internal tracking calculations with
 *          the latest target position data.
 * 
 * @param[in] msg GLOBAL_POSITION_INT MAVLink message
 * 
 * Message fields processed:
 * - lat: Latitude in 1E7 degrees format
 * - lon: Longitude in 1E7 degrees format  
 * - alt: Altitude in millimeters (MSL)
 * - relative_alt: Altitude above home in millimeters
 * - vx, vy, vz: Velocity components in cm/s
 * - hdg: Heading in centidegrees
 * 
 * @note Calls tracker.tracking_update_position() with decoded packet data
 * @see mavlink_global_position_int_t structure for field definitions
 */
void handle_message_global_position_int(const mavlink_message_t &msg);
```

##### handle_message_scaled_pressure()

```cpp
/**
 * @brief Handle SCALED_PRESSURE message for altitude tracking
 * 
 * @details Processes SCALED_PRESSURE messages containing barometric pressure
 *          and temperature data from the target vehicle. Used for altitude-based
 *          tracking calculations and altitude difference computation.
 * 
 * @param[in] msg SCALED_PRESSURE MAVLink message
 * 
 * Message fields processed:
 * - press_abs: Absolute pressure in hectopascals
 * - press_diff: Differential pressure in hectopascals  
 * - temperature: Temperature in centidegrees Celsius
 * - time_boot_ms: Timestamp in milliseconds since boot
 * 
 * @note Calls tracker.tracking_update_pressure() with decoded packet data
 * @see mavlink_scaled_pressure_t structure for field definitions
 */
void handle_message_scaled_pressure(const mavlink_message_t &msg);
```

##### handle_message_manual_control()

```cpp
/**
 * @brief Handle MANUAL_CONTROL message for manual tracking input
 * 
 * @details Processes MANUAL_CONTROL messages containing manual control inputs
 *          for antenna pointing. Allows external systems to provide manual
 *          control commands for tracking operations.
 * 
 * @param[in] msg MANUAL_CONTROL MAVLink message
 * 
 * Message fields processed:
 * - x: Forward/backward control (-1000 to 1000)
 * - y: Left/right control (-1000 to 1000)
 * - z: Up/down control (-1000 to 1000)
 * - r: Rotation control (-1000 to 1000)
 * - buttons: Button states (bitmask)
 * - target: Target system/component ID
 * 
 * @note Calls tracker.tracking_manual_control() with decoded packet data
 * @see mavlink_manual_control_t structure for field definitions
 */
void handle_message_manual_control(const mavlink_message_t &msg);
```

## Protocol Support and Compatibility

### MAVLink Protocol Version

The AntennaTracker GCS interface implements **MAVLink 2.0** protocol with backward compatibility support for MAVLink 1.0 ground control stations. The implementation includes:

- **Message Signing**: Optional cryptographic message authentication
- **Command Acknowledgment**: Proper ACK/NACK responses for all commands
- **Parameter Protocol**: Complete parameter read/write support
- **Mission Protocol**: Home position setting via mission upload (optional)

### Ground Control Station Compatibility

| GCS Platform | Compatibility Level | Supported Features |
|-------------|-------------------|-------------------|
| **Mission Planner** | Full Support | All telemetry, parameter tuning, PID tuning |
| **QGroundControl** | Standard Support | Basic telemetry, mode changes, parameters |
| **MAVProxy** | Full Support | Command line control, scripting, monitoring |
| **APM Planner 2** | Legacy Support | Basic telemetry and parameter access |

### Data Stream Management

The GCS interface automatically manages data stream requests to target vehicles:

```cpp
// Automatic data stream requests when target identified
tracker.gcs().request_datastream_position(target_sysid, target_compid);
tracker.gcs().request_datastream_airpressure(target_sysid, target_compid);
```

**Requested Data Streams:**
- **MAV_DATA_STREAM_POSITION**: 
  - GLOBAL_POSITION_INT: Target position and velocity
  - GPS_RAW_INT: Raw GPS data
  - HOME_POSITION: Home location reference
  
- **MAV_DATA_STREAM_RAW_SENSORS**:
  - SCALED_PRESSURE: Barometric altitude data
  - RAW_IMU: Inertial measurement data
  - SCALED_IMU: Processed inertial data

## Integration Examples

### Basic GCS Integration

```cpp
// Initialize GCS interface
GCS_Tracker gcs;
gcs.init();

// Check current tracking mode
uint32_t mode = gcs.custom_mode();
if (mode == (uint32_t)Mode::Number::AUTO) {
    // Tracker is in autonomous mode
    // GCS will display AUTO mode in interface
}

// Update sensor status for telemetry
gcs.update_vehicle_sensor_status_flags();
```

### Target Vehicle Integration

```cpp
// Target selection is automatic via heartbeat processing
// When suitable target detected:
// 1. System locks onto target (sets sysid_target parameter)
// 2. Requests position data stream at configured rate
// 3. Requests pressure data stream for altitude tracking
// 4. Begins tracking operations

// Monitor target lock status
if (tracker.target_set) {
    // Locked onto target, tracking active
    // GCS displays target information
}
```

### Command Processing Integration

```cpp
// Ground control stations can send commands:

// Arm/disarm servos
MAV_CMD_COMPONENT_ARM_DISARM:
  param1 = 1.0  // Arm servos
  param1 = 0.0  // Disarm servos

// Set servo positions for testing
MAV_CMD_DO_SET_SERVO:
  param1 = 1    // Servo number (pitch)
  param2 = 1500 // Position in microseconds

// Start autonomous tracking
MAV_CMD_MISSION_START:
  // Switches to AUTO mode
```

### Telemetry Configuration

```cpp
// Configure PID tuning telemetry
tracker.g.gcs_pid_mask = 3; // Enable both pitch (bit 0) and yaw (bit 1)

// Configure telemetry update rate
tracker.g.mavlink_update_rate = 10; // 10 Hz data stream requests

// Configure altitude source for tracking
tracker.g.alt_source = ALT_SOURCE_BARO; // Use barometric altitude
// or
tracker.g.alt_source = ALT_SOURCE_GPS;  // Use GPS altitude
```

## Error Handling and Diagnostics

### Command Result Codes

All MAVLink commands return appropriate result codes:

- **MAV_RESULT_ACCEPTED**: Command executed successfully
- **MAV_RESULT_FAILED**: Command execution failed
- **MAV_RESULT_UNSUPPORTED**: Command not supported or invalid parameters
- **MAV_RESULT_DENIED**: Command denied due to system state

### System Status Reporting

The GCS interface provides comprehensive system status through:

- **SYS_STATUS**: System health, sensor status, battery information
- **HEARTBEAT**: System type, mode, and armed status
- **NAV_CONTROLLER_OUTPUT**: Tracking performance and target information
- **GLOBAL_POSITION_INT**: Tracker position (when not stationary)

### Diagnostic Messages

```cpp
// Text messages for status updates
send_text(MAV_SEVERITY_INFO, "New HOME received");
send_text(MAV_SEVERITY_WARNING, "Target acquisition failed");
send_text(MAV_SEVERITY_ERROR, "Servo arming failed");
```

## Performance Considerations

### Message Rate Optimization

- **Critical Messages**: HEARTBEAT (1 Hz), SYS_STATUS (1 Hz)
- **Navigation Data**: NAV_CONTROLLER_OUTPUT (4 Hz when tracking)
- **PID Tuning**: Variable rate based on bandwidth availability
- **Position Updates**: Rate matches target vehicle data stream

### Bandwidth Management

The implementation includes bandwidth management:
- Payload space checking before message transmission
- Priority-based message queuing
- Automatic rate adaptation based on link capacity
- Optional message filtering for low-bandwidth links

### Memory Usage

- Minimal memory footprint for embedded operation
- No dynamic memory allocation during normal operation
- Efficient message parsing and generation
- Optimized data structures for real-time performance

## See Also

- **[AntennaTracker Class Documentation](tracker_class.md)**: Main tracker system documentation
- **MAVLink Protocol Specification**: Complete protocol documentation
- **ArduPilot GCS Common**: Base GCS functionality and common interfaces
- **Parameter Documentation**: Complete parameter reference for GCS configuration

---

*This documentation is automatically generated from source code analysis and provides complete API coverage for AntennaTracker ground control station interfaces. For the latest updates and additional examples, refer to the ArduPilot documentation wiki.*