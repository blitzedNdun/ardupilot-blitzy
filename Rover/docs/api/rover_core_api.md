# ArduRover Core API Reference

## Overview

This document provides comprehensive API documentation for the main `Rover` class, which serves as the central control system for ArduPilot's ground vehicle autopilot. The Rover class inherits from `AP_Vehicle` and provides a complete autonomous vehicle control framework supporting multiple vehicle types including rovers, boats, balance bots, and sailboats.

**Source Files:**
- `Rover/Rover.h` - Main class definition and interface declarations
- `Rover/Rover.cpp` - Core implementation and vehicle lifecycle management

## Class Definition

```cpp
class Rover : public AP_Vehicle
```

The Rover class serves as the primary interface for autonomous ground vehicle control, integrating navigation, safety systems, communication protocols, and vehicle-specific control algorithms.

---

## Constructor

### Rover()

```cpp
Rover(void);
```

**Brief:** Default constructor for the Rover class

**Details:** Initializes the ArduRover autonomous vehicle control system with default configuration. The constructor establishes the vehicle control framework by initializing the parameter loader, flight mode array, and setting the initial control mode to the initializing state.

**Initialization Sequence:**
- Calls `AP_Vehicle()` base constructor
- Initializes parameter loader with variable information table
- Sets up flight modes array pointer to parameter storage
- Establishes initial control mode as `mode_initializing`

**Usage Example:**
```cpp
// Global rover instance (defined in Rover.cpp)
Rover rover;
```

**Note:** This constructor is called once during system startup and should not be called directly by user code.

**See Also:** `init_ardupilot()`, `startup_ground()`

---

## Vehicle Lifecycle Management

### init_ardupilot()

```cpp
void init_ardupilot() override;
```

**Brief:** Initialize the ArduRover system and perform startup sequence

**Details:** This method performs the complete system initialization sequence including hardware setup, sensor initialization, parameter loading, and system validation. Called automatically during vehicle startup to establish a safe operational state.

**Initialization Process:**
1. Hardware abstraction layer initialization
2. Parameter system loading and validation
3. Sensor discovery and calibration
4. Communication system setup
5. Safety system validation
6. Flight mode initialization

**Parameters:** None

**Returns:** void

**Note:** This method is called once during system boot and handles all critical startup tasks. Failure during initialization will prevent vehicle operation.

**Warning:** Critical system initialization - do not call directly during normal operation

**See Also:** `startup_ground()`, `load_parameters()`

### get_scheduler_tasks()

```cpp
void get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                        uint8_t &task_count,
                        uint32_t &log_bit) override;
```

**Brief:** Retrieve the vehicle-specific scheduler task table for real-time execution

**Details:** Returns the array of scheduled tasks specific to rover operation, including sensor updates, control loops, telemetry processing, and safety monitoring. The scheduler executes these tasks at their specified frequencies to maintain real-time vehicle control.

**Parameters:**
- `tasks` [out] - Reference to pointer receiving the task array
- `task_count` [out] - Number of tasks in the returned array
- `log_bit` [out] - Logging bitmask for performance monitoring

**Returns:** void

**Task Categories:**
- High-frequency control tasks (400Hz): `ahrs_update`, `update_current_mode`, `set_servos`
- Medium-frequency sensor tasks (50Hz): `read_radio`, `read_rangefinders`
- Low-frequency maintenance tasks (10Hz): `update_logging`, `gcs_failsafe_check`
- Background tasks (1Hz): `one_second_loop`

**Note:** Tasks are ordered by priority with critical control functions having highest priority

**See Also:** `AP_Scheduler::Task`, `update_current_mode()`, `ahrs_update()`

---

## Navigation Methods

### get_wp_distance_m()

```cpp
bool get_wp_distance_m(float &distance) const override;
```

**Brief:** Get the distance in meters to the current waypoint destination

**Details:** Calculates and returns the straight-line distance from the vehicle's current position to the active waypoint target. This method only provides valid data when the vehicle is operating in an autopilot mode that uses waypoint navigation.

**Parameters:**
- `distance` [out] - Distance to destination in meters

**Returns:** 
- `true` - Distance calculation successful and valid
- `false` - Vehicle not in autopilot mode or distance unavailable

**Usage Example:**
```cpp
float wp_distance;
if (rover.get_wp_distance_m(wp_distance)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Distance to waypoint: %.1f m", wp_distance);
}
```

**Note:** Distance calculation uses current vehicle position from EKF state estimation

**See Also:** `get_wp_bearing_deg()`, `get_wp_crosstrack_error_m()`

### get_wp_bearing_deg()

```cpp
bool get_wp_bearing_deg(float &bearing) const override;
```

**Brief:** Get the bearing in degrees to the current waypoint destination

**Details:** Calculates the compass bearing from the vehicle's current position to the active waypoint target. The bearing is returned in degrees relative to true north (0-360°) following standard navigation conventions.

**Parameters:**
- `bearing` [out] - Bearing to destination in degrees (0-360°)

**Returns:**
- `true` - Bearing calculation successful and valid
- `false` - Vehicle not in autopilot mode or bearing unavailable

**Usage Example:**
```cpp
float wp_bearing;
if (rover.get_wp_bearing_deg(wp_bearing)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Bearing to waypoint: %.0f degrees", wp_bearing);
}
```

**Note:** Bearing calculation accounts for magnetic declination when configured

**See Also:** `get_wp_distance_m()`, `wp_bearing()` in Mode class

### get_wp_crosstrack_error_m()

```cpp
bool get_wp_crosstrack_error_m(float &xtrack_error) const override;
```

**Brief:** Get the crosstrack error in meters for current path following

**Details:** Calculates the perpendicular distance between the vehicle's current position and the desired path line between waypoints. Positive values indicate the vehicle is to the right of the desired path, negative values indicate left of path.

**Parameters:**
- `xtrack_error` [out] - Crosstrack error in meters (+ = right, - = left)

**Returns:**
- `true` - Crosstrack calculation successful and valid
- `false` - Vehicle not in autopilot mode or crosstrack unavailable

**Usage Example:**
```cpp
float crosstrack_error;
if (rover.get_wp_crosstrack_error_m(crosstrack_error)) {
    if (abs(crosstrack_error) > 5.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "High crosstrack error: %.1f m", crosstrack_error);
    }
}
```

**Note:** Crosstrack error is calculated using the L1 navigation controller

**See Also:** `get_wp_distance_m()`, `get_wp_bearing_deg()`

### set_home_to_current_location()

```cpp
bool set_home_to_current_location(bool lock) override WARN_IF_UNUSED;
```

**Brief:** Set the home position to the vehicle's current location

**Details:** Updates the home position using the current vehicle location from the EKF position estimate. The home position is used as the default return target for RTL (Return to Launch) operations and serves as the coordinate system origin for relative navigation.

**Parameters:**
- `lock` [in] - If true, prevents further automatic home position updates

**Returns:**
- `true` - Home position successfully updated
- `false` - Failed to set home (no position estimate available)

**Usage Example:**
```cpp
if (rover.set_home_to_current_location(true)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Home position updated and locked");
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set home - no position fix");
}
```

**Warning:** Should only be called when vehicle has valid position estimate

**Note:** Automatically called during system initialization if home is not already set

**See Also:** `set_home()`, `update_home()`

### set_home()

```cpp
bool set_home(const Location& loc, bool lock) override WARN_IF_UNUSED;
```

**Brief:** Set the home position to a specified location

**Details:** Updates the home position to the provided location coordinates. This method allows explicit setting of the home position to a known location rather than using the current vehicle position.

**Parameters:**
- `loc` [in] - Location structure containing latitude, longitude, and altitude
- `lock` [in] - If true, prevents further automatic home position updates

**Returns:**
- `true` - Home position successfully set
- `false` - Failed to set home (invalid location data)

**Usage Example:**
```cpp
Location new_home;
new_home.lat = 123456789;  // degrees * 1e7
new_home.lng = -987654321; // degrees * 1e7
new_home.alt = 100;        // meters * 100
if (rover.set_home(new_home, false)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Home position set to specified location");
}
```

**Note:** Location coordinates use ArduPilot standard units (degrees * 1e7, altitude in cm)

**See Also:** `set_home_to_current_location()`, `Location` structure

---

## Vehicle Control Methods

### set_mode() (by Mode reference)

```cpp
bool set_mode(Mode &new_mode, ModeReason reason);
```

**Brief:** Change the vehicle control mode using a Mode class reference

**Details:** Transitions the vehicle to the specified flight mode with proper validation and safety checks. The mode change includes exit procedures for the current mode, safety validation, and initialization of the new mode.

**Parameters:**
- `new_mode` [in] - Reference to the target Mode object
- `reason` [in] - Enumerated reason for the mode change (for logging)

**Returns:**
- `true` - Mode change successful
- `false` - Mode change rejected (safety check failed or invalid mode)

**Mode Change Process:**
1. Validate transition is safe from current mode
2. Execute current mode exit procedures
3. Perform pre-entry safety checks
4. Initialize new mode
5. Update control_mode pointer
6. Log mode change event

**Usage Example:**
```cpp
if (rover.set_mode(rover.mode_hold, ModeReason::GCS_COMMAND)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Mode changed to HOLD");
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "Mode change rejected");
}
```

**Note:** Mode objects are statically allocated as member variables of the Rover class

**See Also:** `get_mode()`, `Mode` class, `ModeReason` enumeration

### set_mode() (by mode number)

```cpp
bool set_mode(const uint8_t new_mode, ModeReason reason) override;
```

**Brief:** Change the vehicle control mode using a numeric mode identifier

**Details:** Transitions the vehicle to the flight mode specified by the numeric mode identifier. This overload provides compatibility with MAVLink protocol and ground control station interfaces that use numeric mode values.

**Parameters:**
- `new_mode` [in] - Numeric mode identifier (see Mode::Number enum)
- `reason` [in] - Enumerated reason for the mode change

**Returns:**
- `true` - Mode change successful
- `false` - Mode change rejected or invalid mode number

**Valid Mode Numbers:**
- `0` - MANUAL: Direct pilot control
- `1` - ACRO: Rate-controlled manual mode
- `3` - STEERING: Steering-only manual control
- `4` - HOLD: Position hold mode
- `5` - LOITER: Loiter at current position
- `10` - AUTO: Autonomous mission mode
- `11` - RTL: Return to Launch
- `12` - SMART_RTL: Smart Return to Launch

**Usage Example:**
```cpp
// Change to AUTO mode
if (rover.set_mode(10, ModeReason::GCS_COMMAND)) {
    gcs().send_text(MAV_SEVERITY_INFO, "AUTO mode activated");
}
```

**See Also:** `Mode::Number` enumeration, MAVLink protocol documentation

### get_mode()

```cpp
uint8_t get_mode() const override;
```

**Brief:** Get the current vehicle control mode as a numeric identifier

**Details:** Returns the numeric identifier of the currently active flight mode. This method provides the mode number used by MAVLink protocol and ground control stations to identify the vehicle's operational state.

**Parameters:** None

**Returns:** Numeric mode identifier (0-255)

**Usage Example:**
```cpp
uint8_t current_mode = rover.get_mode();
switch (current_mode) {
    case 0:
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle in MANUAL mode");
        break;
    case 10:
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle in AUTO mode");
        break;
    default:
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle in mode %u", current_mode);
}
```

**Note:** Mode numbers correspond to the Mode::Number enumeration values

**See Also:** `set_mode()`, `control_mode` member variable

### current_mode_requires_mission()

```cpp
bool current_mode_requires_mission() const override;
```

**Brief:** Check if the current mode requires a valid mission for operation

**Details:** Determines whether the currently active flight mode requires mission waypoints to be loaded and valid. This is used by the system to validate mission availability before allowing certain mode transitions.

**Parameters:** None

**Returns:**
- `true` - Current mode requires valid mission data
- `false` - Current mode can operate without mission data

**Usage Example:**
```cpp
if (rover.current_mode_requires_mission()) {
    if (!rover.mission.num_commands()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Mission required but not loaded");
    }
}
```

**Note:** Currently only AUTO mode requires mission data

**See Also:** `AP_Mission` class, `set_mode()`

---

## Scripting and External Control Interface

### set_target_location()

```cpp
bool set_target_location(const Location& target_loc) override;
```

**Brief:** Set target location for external control and scripting systems

**Details:** Provides a standardized interface for external systems (scripting, companion computers) to command the vehicle to navigate to a specific location. The vehicle must be in a guided mode (GUIDED or AUTO with guided commands) for this command to be accepted.

**Parameters:**
- `target_loc` [in] - Target location with latitude, longitude, and altitude

**Returns:**
- `true` - Target location accepted and set
- `false` - Command rejected (vehicle not in guided mode)

**Usage Example:**
```cpp
Location target;
target.lat = 123456789;  // degrees * 1e7
target.lng = -987654321; // degrees * 1e7
target.alt = 50;         // meters * 100

if (rover.set_target_location(target)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Navigation target updated");
}
```

**Note:** Available when `AP_SCRIPTING_ENABLED` or `AP_EXTERNAL_CONTROL_ENABLED`

**See Also:** `set_target_velocity_NED()`, guided mode documentation

### set_target_velocity_NED()

```cpp
bool set_target_velocity_NED(const Vector3f& vel_ned) override;
```

**Brief:** Set target velocity in North-East-Down coordinates for scripting

**Details:** Commands the vehicle to move with the specified velocity vector in the NED coordinate frame. The method converts the 3D velocity vector into speed and heading commands suitable for ground vehicle control.

**Parameters:**
- `vel_ned` [in] - Velocity vector in NED frame (m/s), Z component ignored for ground vehicles

**Returns:**
- `true` - Velocity command accepted
- `false` - Command rejected (vehicle not in guided mode)

**Coordinate System:**
- X (North): Positive values = northward movement
- Y (East): Positive values = eastward movement  
- Z (Down): Ignored for ground vehicles

**Usage Example:**
```cpp
Vector3f target_vel;
target_vel.x = 2.0f;  // 2 m/s north
target_vel.y = 1.0f;  // 1 m/s east
target_vel.z = 0.0f;  // ignored

if (rover.set_target_velocity_NED(target_vel)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Velocity target set");
}
```

**Note:** Only available when `AP_SCRIPTING_ENABLED`

**See Also:** `set_desired_turn_rate_and_speed()`, NED coordinate system

### set_steering_and_throttle()

```cpp
bool set_steering_and_throttle(float steering, float throttle) override;
```

**Brief:** Set direct steering and throttle control values for scripting

**Details:** Provides direct control over vehicle steering and throttle outputs, bypassing higher-level navigation systems. This low-level interface allows scripting systems to implement custom control algorithms.

**Parameters:**
- `steering` [in] - Steering command (-1.0 to +1.0, -1=full left, +1=full right)
- `throttle` [in] - Throttle command (-1.0 to +1.0, -1=full reverse, +1=full forward)

**Returns:**
- `true` - Commands accepted and applied
- `false` - Command rejected (vehicle not in guided mode)

**Usage Example:**
```cpp
// Command gentle right turn with forward motion
if (rover.set_steering_and_throttle(0.2f, 0.5f)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Direct control active");
}
```

**Warning:** Direct control bypasses safety systems - use with caution

**Note:** Only available when `AP_SCRIPTING_ENABLED`

**See Also:** `get_steering_and_throttle()`, motor mixing documentation

### get_steering_and_throttle()

```cpp
bool get_steering_and_throttle(float& steering, float& throttle) override;
```

**Brief:** Get current steering and throttle output values for scripting

**Details:** Retrieves the current steering and throttle values being sent to the motor outputs. This allows scripting systems to monitor the vehicle's control state and implement feedback control algorithms.

**Parameters:**
- `steering` [out] - Current steering output (-1.0 to +1.0)
- `throttle` [out] - Current throttle output (-1.0 to +1.0)

**Returns:**
- `true` - Values successfully retrieved
- `false` - Error retrieving control values

**Usage Example:**
```cpp
float current_steering, current_throttle;
if (rover.get_steering_and_throttle(current_steering, current_throttle)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Steering: %.2f, Throttle: %.2f", 
                   current_steering, current_throttle);
}
```

**Note:** Only available when `AP_SCRIPTING_ENABLED`

**See Also:** `set_steering_and_throttle()`, motor output documentation

### set_desired_turn_rate_and_speed()

```cpp
bool set_desired_turn_rate_and_speed(float turn_rate, float speed) override;
```

**Brief:** Set desired turn rate and forward speed for scripting control

**Details:** Commands the vehicle to maintain a specific forward speed while turning at the specified rate. This provides a higher-level interface than direct steering/throttle control while still allowing precise motion control.

**Parameters:**
- `turn_rate` [in] - Desired turn rate in degrees per second (+ = right turn)
- `speed` [in] - Desired forward speed in meters per second

**Returns:**
- `true` - Commands accepted and applied
- `false` - Command rejected (vehicle not in guided mode)

**Usage Example:**
```cpp
// Command vehicle to drive forward at 3 m/s while turning right at 10°/s
if (rover.set_desired_turn_rate_and_speed(10.0f, 3.0f)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Turn rate and speed set");
}
```

**Note:** Only available when `AP_SCRIPTING_ENABLED`

**See Also:** `set_desired_speed()`, `set_target_velocity_NED()`

### set_desired_speed()

```cpp
bool set_desired_speed(float speed) override;
```

**Brief:** Set desired navigation speed for the current mode

**Details:** Updates the target speed for the currently active navigation mode. This allows dynamic speed control during autonomous operations without changing the navigation target or mode.

**Parameters:**
- `speed` [in] - Desired speed in meters per second

**Returns:**
- `true` - Speed command accepted by current mode
- `false` - Current mode does not support speed commands

**Usage Example:**
```cpp
// Reduce speed to 1 m/s for precision navigation
if (rover.set_desired_speed(1.0f)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Speed reduced for precision mode");
}
```

**Note:** Only available when `AP_SCRIPTING_ENABLED`

**See Also:** `set_desired_turn_rate_and_speed()`, mode-specific speed control

---

## Safety and Failsafe Methods

### failsafe_check()

```cpp
void failsafe_check();
```

**Brief:** Perform comprehensive failsafe monitoring and response coordination

**Details:** Coordinates all failsafe monitoring systems including radio signal loss, battery voltage monitoring, GPS health checks, and EKF consistency validation. This method is called regularly by the scheduler to ensure continuous safety monitoring.

**Monitored Systems:**
- Radio communication link status
- Battery voltage and current levels
- GPS signal quality and availability
- Extended Kalman Filter health
- Ground control station communication
- Sensor health and consistency

**Parameters:** None

**Returns:** void

**Usage Example:**
```cpp
// Called automatically by scheduler - typically not called directly
rover.failsafe_check();
```

**Note:** Failsafe responses are configured through parameters and trigger automatic mode changes

**Warning:** Critical safety function - modification requires thorough testing

**See Also:** `handle_battery_failsafe()`, `gcs_failsafe_check()`

### handle_battery_failsafe()

```cpp
void handle_battery_failsafe(const char* type_str, const int8_t action);
```

**Brief:** Execute battery failsafe response actions

**Details:** Handles battery failsafe events triggered by low voltage, high current draw, or capacity exhaustion. The response action is determined by configuration parameters and can range from warnings to immediate emergency landing.

**Parameters:**
- `type_str` [in] - String description of the battery failsafe type
- `action` [in] - Configured failsafe action (see FailsafeAction enum)

**Returns:** void

**Failsafe Actions:**
- `None`: Log event only
- `RTL`: Return to Launch mode
- `Hold`: Hold current position
- `SmartRTL`: Smart Return to Launch with path optimization
- `Terminate`: Immediate motor shutdown
- `Loiter_Hold`: Loiter mode if available, otherwise Hold

**Usage Example:**
```cpp
// Typically called automatically by battery monitor
// Manual trigger example:
rover.handle_battery_failsafe("Low Voltage", (int8_t)Rover::FailsafeAction::RTL);
```

**Warning:** Emergency safety function - triggers immediate vehicle response

**See Also:** `AP_BattMonitor`, `FailsafeAction` enumeration

### crash_check()

```cpp
void crash_check();
```

**Brief:** Monitor vehicle state for crash detection and response

**Details:** Analyzes vehicle motion, attitude, and sensor data to detect potential crash conditions. When a crash is detected, appropriate safety actions are taken including motor shutdown and emergency beacon activation.

**Detection Criteria:**
- Excessive attitude angles beyond normal operation
- Sudden deceleration indicating collision
- Stuck condition with high motor output but no movement
- Sensor inconsistencies suggesting physical damage

**Parameters:** None

**Returns:** void

**Usage Example:**
```cpp
// Called automatically by scheduler
rover.crash_check();
```

**Note:** Crash detection sensitivity is configurable through parameters

**See Also:** Crash detection parameters, safety system documentation

---

## Motor Testing and Calibration

### mavlink_motor_test_start()

```cpp
MAV_RESULT mavlink_motor_test_start(const GCS_MAVLINK &gcs_chan, 
                                   AP_MotorsUGV::motor_test_order motor_instance,
                                   uint8_t throttle_type, 
                                   int16_t throttle_value, 
                                   float timeout_sec);
```

**Brief:** Start motor testing sequence via MAVLink command

**Details:** Initiates a controlled motor test sequence for vehicle setup and diagnostics. This allows individual motor testing to verify correct wiring, rotation direction, and output calibration without full vehicle operation.

**Parameters:**
- `gcs_chan` [in] - MAVLink channel for command acknowledgment
- `motor_instance` [in] - Specific motor to test (or all motors)
- `throttle_type` [in] - Throttle command type (PWM or percentage)
- `throttle_value` [in] - Throttle value to apply during test
- `timeout_sec` [in] - Test duration in seconds

**Returns:**
- `MAV_RESULT_ACCEPTED` - Test started successfully
- `MAV_RESULT_DENIED` - Test rejected (vehicle armed or conditions unsafe)
- `MAV_RESULT_FAILED` - Test start failed

**Safety Requirements:**
- Vehicle must be disarmed
- No active failsafe conditions
- Valid throttle range and test duration
- Ground control station connection active

**Usage Example:**
```cpp
// Test left motor at 10% throttle for 3 seconds
MAV_RESULT result = rover.mavlink_motor_test_start(
    gcs_chan, 
    AP_MotorsUGV::MOTOR_TEST_LEFT,
    MOTOR_TEST_THROTTLE_PERCENT,
    10,
    3.0f
);
```

**Warning:** Only use for diagnostic purposes with vehicle secured

**See Also:** `motor_test_output()`, `motor_test_stop()`

### motor_test_output()

```cpp
void motor_test_output();
```

**Brief:** Execute motor test output during active test sequence

**Details:** Generates the specified test outputs to motors during an active motor test sequence. This method is called by the scheduler when a motor test is in progress to apply the commanded throttle values safely.

**Parameters:** None

**Returns:** void

**Test Process:**
1. Verify test conditions remain safe
2. Apply configured throttle values to selected motors
3. Monitor test duration and timeout
4. Update test status indicators

**Usage Example:**
```cpp
// Called automatically by scheduler during motor test
rover.motor_test_output();
```

**Note:** Only active when motor test sequence is in progress

**See Also:** `mavlink_motor_test_start()`, `motor_test_stop()`

### motor_test_stop()

```cpp
void motor_test_stop();
```

**Brief:** Stop active motor test sequence and return to safe state

**Details:** Immediately terminates any active motor test sequence, returns motor outputs to safe idle state, and clears the motor test active flag. This provides an emergency stop capability for motor testing operations.

**Parameters:** None

**Returns:** void

**Stop Actions:**
1. Set all motor outputs to safe idle values
2. Clear motor test active flag
3. Reset test timeout timers
4. Log test completion event

**Usage Example:**
```cpp
// Emergency stop of motor test
rover.motor_test_stop();
```

**Note:** Automatically called when test timeout expires or safety conditions change

**See Also:** `mavlink_motor_test_start()`, `motor_test_output()`

---

## System Status and Diagnostics

### get_frame_type()

```cpp
uint8_t get_frame_type() const;
```

**Brief:** Get the configured vehicle frame type identifier

**Details:** Returns the numeric identifier for the configured vehicle frame type, which determines motor mixing, control algorithms, and available features. Frame types include rovers, boats, balance bots, and specialized configurations.

**Parameters:** None

**Returns:** Frame type identifier (see frame type definitions)

**Frame Types:**
- `0` - Undefined/Generic rover
- `1` - Rover (differential steering)
- `2` - Skid steering rover  
- `3` - Boat (water surface vehicle)
- `4` - Balance bot (self-balancing)

**Usage Example:**
```cpp
uint8_t frame = rover.get_frame_type();
switch (frame) {
    case 1:
        gcs().send_text(MAV_SEVERITY_INFO, "Differential steering rover");
        break;
    case 3:
        gcs().send_text(MAV_SEVERITY_INFO, "Boat configuration");
        break;
}
```

**See Also:** Frame type parameters, motor mixing documentation

### is_boat()

```cpp
bool is_boat() const;
```

**Brief:** Check if vehicle is configured as a boat/water surface vehicle

**Details:** Determines if the current vehicle configuration is set for boat operation, which affects control algorithms, failsafe behavior, and available navigation modes.

**Parameters:** None

**Returns:**
- `true` - Vehicle is configured as a boat
- `false` - Vehicle is not a boat configuration

**Usage Example:**
```cpp
if (rover.is_boat()) {
    // Enable boat-specific features
    gcs().send_text(MAV_SEVERITY_INFO, "Marine vehicle configuration active");
}
```

**Note:** Boat configuration affects motor mixing and control response

**See Also:** `get_frame_type()`, boat-specific parameters

### is_balancebot()

```cpp
bool is_balancebot() const;
```

**Brief:** Check if vehicle is configured as a balance bot

**Details:** Determines if the current vehicle configuration is set for balance bot operation, which requires specialized attitude control and stabilization algorithms.

**Parameters:** None

**Returns:**
- `true` - Vehicle is configured as a balance bot
- `false` - Vehicle is not a balance bot

**Usage Example:**
```cpp
if (rover.is_balancebot()) {
    // Balance bot requires continuous attitude control
    gcs().send_text(MAV_SEVERITY_INFO, "Balance bot stabilization active");
}
```

**Note:** Balance bots use pitch control for forward/reverse motion

**See Also:** `balancebot_pitch_control()`, balance bot parameters

---

## Logging and Telemetry Methods

### should_log()

```cpp
bool should_log(uint32_t mask);
```

**Brief:** Check if specific logging categories should be recorded

**Details:** Determines whether logging is enabled for the specified log message categories based on the current log bitmask configuration. This allows selective logging to manage storage space and processing overhead.

**Parameters:**
- `mask` [in] - Bitmask of log categories to check (MASK_LOG_* constants)

**Returns:**
- `true` - Logging is enabled for the specified categories
- `false` - Logging is disabled for these categories

**Common Log Masks:**
- `MASK_LOG_ATTITUDE_FAST` - High-rate attitude data
- `MASK_LOG_GPS` - GPS position and status
- `MASK_LOG_IMU` - Inertial measurement data  
- `MASK_LOG_RCIN` - RC input values
- `MASK_LOG_RCOUT` - Servo/motor output values

**Usage Example:**
```cpp
if (rover.should_log(MASK_LOG_ATTITUDE_FAST)) {
    rover.Log_Write_Attitude();
}
```

**See Also:** Log bitmask parameters, `AP_Logger` documentation

### Log_Write_Attitude()

```cpp
void Log_Write_Attitude();
```

**Brief:** Write current vehicle attitude data to flight log

**Details:** Records the current vehicle attitude (roll, pitch, yaw) along with angular rates and attitude control targets to the flight data log. This data is essential for post-flight analysis and control system tuning.

**Logged Data:**
- Current attitude angles (roll, pitch, yaw)
- Angular rates from gyroscopes
- Attitude control targets and errors
- Control system state information

**Parameters:** None

**Returns:** void

**Usage Example:**
```cpp
// High-rate attitude logging (typically 50-400Hz)
if (rover.should_log(MASK_LOG_ATTITUDE_FAST)) {
    rover.Log_Write_Attitude();
}
```

**Note:** Called automatically by scheduler based on logging configuration

**See Also:** `should_log()`, attitude control documentation

### Log_Write_Nav_Tuning()

```cpp
void Log_Write_Nav_Tuning();
```

**Brief:** Write navigation controller tuning data to flight log

**Details:** Records navigation system performance data including waypoint tracking errors, controller outputs, and path following metrics. This information is crucial for navigation system analysis and parameter tuning.

**Logged Data:**
- Distance to target waypoint
- Bearing to target
- Crosstrack error
- Navigation controller outputs
- Speed and heading targets vs. actual

**Parameters:** None

**Returns:** void

**Usage Example:**
```cpp
if (rover.should_log(MASK_LOG_NTUN)) {
    rover.Log_Write_Nav_Tuning();
}
```

**Note:** Provides data for navigation system performance analysis

**See Also:** Navigation parameters, waypoint navigation

### Log_Write_Steering()

```cpp
void Log_Write_Steering();
```

**Brief:** Write steering control system data to flight log

**Details:** Records steering controller performance including commanded vs. actual steering angles, controller errors, and PID loop outputs. Essential for steering system tuning and performance analysis.

**Logged Data:**
- Desired steering angle/rate
- Actual steering output
- Steering controller errors
- PID controller terms
- Rate limiting and saturation status

**Parameters:** None

**Returns:** void

**Usage Example:**
```cpp
if (rover.should_log(MASK_LOG_STEERING)) {
    rover.Log_Write_Steering();
}
```

**See Also:** Steering parameters, PID tuning documentation

### Log_Write_Throttle()

```cpp
void Log_Write_Throttle();
```

**Brief:** Write throttle control system data to flight log

**Details:** Records throttle controller performance including speed targets, actual speed, controller outputs, and motor drive levels. Critical for speed control system analysis and tuning.

**Logged Data:**
- Target speed and actual speed
- Throttle controller output
- Motor drive percentages
- Speed control errors
- Acceleration limiting status

**Parameters:** None

**Returns:** void

**Usage Example:**
```cpp
if (rover.should_log(MASK_LOG_THR)) {
    rover.Log_Write_Throttle();
}
```

**See Also:** Speed control parameters, motor configuration

### Log_Write_RC()

```cpp
void Log_Write_RC(void);
```

**Brief:** Write RC input values to flight log

**Details:** Records all RC (Radio Control) input channel values including stick positions, switch states, and signal quality information. Essential for diagnosing control input issues and validating RC configuration.

**Logged Data:**
- All RC input channel values (1-16)
- RC signal strength indicators
- Failsafe status
- Override flags and mode switches

**Parameters:** None

**Returns:** void

**Usage Example:**
```cpp
if (rover.should_log(MASK_LOG_RC)) {
    rover.Log_Write_RC();
}
```

**Note:** Helps diagnose RC setup and interference issues

**See Also:** RC input parameters, failsafe configuration

---

## Advanced System Methods

### get_control_output()

```cpp
bool get_control_output(AP_Vehicle::ControlOutput control_output, float &control_value) override;
```

**Brief:** Get current control output values for scripting and analysis

**Details:** Retrieves the current output values for various vehicle control systems, providing normalized values in the range -1.0 to +1.0. This allows external systems to monitor vehicle control state.

**Parameters:**
- `control_output` [in] - Type of control output to retrieve
- `control_value` [out] - Current control value (-1.0 to +1.0)

**Returns:**
- `true` - Control value successfully retrieved
- `false` - Invalid control output type or value unavailable

**Available Control Outputs:**
- `Roll` - Roll control output (for balancing vehicles)
- `Pitch` - Pitch control output (balance bots)
- `Yaw` - Steering control output
- `Throttle` - Forward/reverse throttle
- `Lateral` - Lateral movement (omni-directional)
- `MainSail` - Main sail position (sailboats)
- `WingSail` - Wing sail position (sailboats)

**Usage Example:**
```cpp
float steering_output;
if (rover.get_control_output(AP_Vehicle::ControlOutput::Yaw, steering_output)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Steering output: %.2f", steering_output);
}
```

**See Also:** `set_steering_and_throttle()`, motor output documentation

### nav_scripting_enable()

```cpp
bool nav_scripting_enable(uint8_t mode) override;
```

**Brief:** Check if navigation scripting is supported in specified mode

**Details:** Determines whether the specified flight mode supports NAV_SCRIPT_TIME mission commands, which allow Lua scripts to take control of vehicle navigation during mission execution.

**Parameters:**
- `mode` [in] - Mode number to check for scripting support

**Returns:**
- `true` - Mode supports navigation scripting commands
- `false` - Mode does not support scripting navigation

**Usage Example:**
```cpp
if (rover.nav_scripting_enable(10)) {  // Check AUTO mode
    gcs().send_text(MAV_SEVERITY_INFO, "Navigation scripting available in AUTO");
}
```

**Note:** Currently only AUTO mode supports navigation scripting

**See Also:** `nav_script_time()`, Lua scripting documentation

### update_home()

```cpp
void update_home();
```

**Brief:** Update home position if conditions allow automatic updates

**Details:** Checks if the home position should be updated automatically based on current vehicle state, position accuracy, and configuration parameters. Called periodically to maintain accurate home position.

**Update Conditions:**
- Vehicle is disarmed
- GPS has sufficient accuracy
- Home position is not locked
- EKF position estimate is valid

**Parameters:** None

**Returns:** void

**Usage Example:**
```cpp
// Called automatically during one_second_loop
rover.update_home();
```

**Note:** Automatic updates prevent home position drift during extended operations

**See Also:** `set_home()`, `set_home_to_current_location()`

---

## Implementation Notes

### Thread Safety

The Rover class is designed for single-threaded operation within the ArduPilot scheduler framework. Most methods are not thread-safe and should only be called from the main vehicle thread or appropriate scheduler tasks.

### Performance Considerations

- High-frequency methods (attitude control, sensor updates) are optimized for minimal latency
- Logging methods use efficient binary formats to minimize storage overhead
- Navigation calculations use integer arithmetic where possible for consistent performance

### Safety Considerations

Many methods include built-in safety checks and will reject unsafe commands or operations. Always check return values for methods that can fail, especially those involving mode changes or control commands.

### Error Handling

The Rover class uses a combination of return value checking and internal error logging. Critical errors trigger appropriate failsafe responses automatically.

---

## Related Documentation

- **Mode System API**: Detailed documentation of flight mode interfaces and behavior
- **Parameter API**: Complete parameter system documentation with configuration guides
- **Safety API**: Comprehensive failsafe and safety system documentation
- **Navigation API**: Advanced navigation and waypoint management systems
- **Communication API**: MAVLink protocol and GCS interface documentation

## Source Code References

- **Main Implementation**: `Rover/Rover.cpp` - Core vehicle lifecycle and control methods
- **Class Definition**: `Rover/Rover.h` - Complete interface and member variable definitions
- **System Integration**: `Rover/system.cpp` - System initialization and configuration methods
- **Mode Management**: `Rover/mode.cpp` - Flight mode coordination and transitions
- **Safety Systems**: `Rover/failsafe.cpp` - Failsafe monitoring and response systems

---

*This documentation covers ArduPilot Rover firmware version 4.5+. For the most current information, refer to the source code and official ArduPilot documentation.*