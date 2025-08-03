# AP_Vehicle Library API Reference

## Overview

The AP_Vehicle library provides the foundational base class for all ArduPilot autonomous vehicle implementations. This library serves as the central orchestrator managing subsystem lifecycle, mode transitions, and vehicle-specific behavior across multiple vehicle types including planes, multirotors, helicopters, rovers, boats, and submarines.

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h](../AP_Vehicle.h)

## Class Hierarchy

```mermaid
classDiagram
    AP_HAL_HAL_Callbacks <|-- AP_Vehicle
    AP_Vehicle <|-- Copter
    AP_Vehicle <|-- Plane
    AP_Vehicle <|-- Rover
    AP_Vehicle <|-- Sub
    AP_Vehicle <|-- Tracker
    AP_Vehicle <|-- Blimp
    
    class AP_Vehicle {
        +setup() void
        +loop() void
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +get_control_mode_reason() ModeReason
        +set_likely_flying(flying) void
        +get_likely_flying() bool
        +reboot(hold_in_bootloader) void
    }
```

## Core Classes

### AP_Vehicle Class

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:88-585](../AP_Vehicle.h#L88)

The main vehicle base class that provides the common interface and functionality for all ArduPilot vehicle types. This class implements the singleton pattern and serves as the central coordinator for all vehicle subsystems.

```cpp
class AP_Vehicle : public AP_HAL::HAL::Callbacks
```

#### Public Methods

---

#### Constructor

```cpp
AP_Vehicle()
```

**Description**: Constructs a new AP_Vehicle instance and initializes the singleton pattern.

**Details**: 
- Initializes parameter defaults for the vehicle instance
- Enforces singleton pattern by panicking if multiple instances are created
- Sets up the global vehicle singleton pointer

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:92-98](../AP_Vehicle.h#L92)

**@warning** Only one AP_Vehicle instance may exist at any time. Creating multiple instances will cause a system panic.

**Example Usage**:
```cpp
// Vehicle instances are typically created in vehicle-specific main files
// Example from ArduCopter/Copter.cpp:
Copter copter;  // Inherits from AP_Vehicle
```

---

#### get_singleton

```cpp
static AP_Vehicle *get_singleton()
```

**Description**: Returns the singleton instance of the AP_Vehicle.

**@return** Pointer to the global AP_Vehicle instance, or nullptr if not initialized

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:103](../AP_Vehicle.h#L103)

**@note** This method provides global access to the vehicle instance from any part of the codebase.

**Example Usage**:
```cpp
AP_Vehicle *vehicle = AP_Vehicle::get_singleton();
if (vehicle != nullptr) {
    bool flying = vehicle->get_likely_flying();
}
```

---

#### setup

```cpp
void setup(void) override final
```

**Description**: Performs one-time vehicle initialization during startup.

**Details**: 
- Called once during vehicle startup to initialize the vehicle object and all contained objects
- Creates the main(...) function entry point through AP_HAL_MAIN_CALLBACKS pragma
- Calls vehicle-specific `init_ardupilot()` method for subclass initialization
- Sets up all subsystems including sensors, communication, logging, and safety systems

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:112](../AP_Vehicle.h#L112)

**@warning** This method is marked `final` and cannot be overridden by vehicle subclasses. Vehicle-specific initialization should be implemented in `init_ardupilot()`.

**@note** Initialization sequence includes parameter loading, sensor calibration, and subsystem startup.

**Example Usage**:
```cpp
// Called automatically by HAL framework
// Vehicle subclasses implement init_ardupilot() for custom initialization:

void Copter::init_ardupilot()
{
    // Initialize copter-specific systems
    motors->init();
    attitude_control->parameter_sanity_check();
    pos_control->set_dt(scheduler.get_loop_period_s());
}
```

---

#### loop

```cpp
void loop() override final
```

**Description**: Main control loop executed continuously during vehicle operation.

**Details**: 
- Executes the primary vehicle control logic at high frequency (typically 400-8000Hz)
- Manages real-time task scheduling through AP_Scheduler
- Processes sensor data, executes control algorithms, and updates actuator outputs
- Handles telemetry transmission and system monitoring

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:115](../AP_Vehicle.h#L115)

**@warning** This method is marked `final` and cannot be overridden. Control loop timing is critical for vehicle stability.

**@note** The loop frequency is hardware-dependent and configurable through scheduler parameters.

**Example Usage**:
```cpp
// Called automatically by HAL framework in continuous loop
// Vehicle behavior is controlled through scheduled tasks:

void Copter::fast_loop()
{
    // Run at 400-8000Hz
    read_radio();
    attitude_control->rate_controller_run();
    motors->output();
}
```

---

#### set_mode

```cpp
virtual bool set_mode(const uint8_t new_mode, const ModeReason reason) = 0
```

**Description**: Changes the vehicle's flight mode to the specified mode.

**@param new_mode** The numerical identifier of the target flight mode (vehicle-specific)
**@param reason** The reason for the mode change (see ModeReason enumeration)

**@return** `true` if mode change was successful, `false` if rejected

**Details**: 
- Pure virtual method that must be implemented by each vehicle type
- Validates mode transition legality and safety conditions
- Updates internal state and notifies ground control stations
- Records mode change reason for telemetry and logging

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:118](../AP_Vehicle.h#L118)

**@warning** Mode changes may be rejected due to safety conditions, arming state, or vehicle configuration. Always check return value.

**@note** All mode changes must specify a reason for proper logging and telemetry reporting.

**Example Usage**:
```cpp
// Change to AUTO mode due to mission command
bool success = vehicle->set_mode(AUTO, ModeReason::MISSION_CMD);
if (!success) {
    gcs().send_text(MAV_SEVERITY_WARNING, "Mode change to AUTO failed");
}

// Vehicle-specific implementation example (Copter):
bool Copter::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    const Mode::Number mode_num = static_cast<Mode::Number>(new_mode);
    
    // Validate mode exists
    if (!flight_mode_exists(mode_num)) {
        notify_no_such_mode(new_mode);
        return false;
    }
    
    // Attempt mode change
    if (flightmode->set_mode(mode_num, reason)) {
        control_mode_reason = reason;
        logger.Write_Mode(control_mode, reason);
        return true;
    }
    return false;
}
```

---

#### get_mode

```cpp
virtual uint8_t get_mode() const = 0
```

**Description**: Returns the current flight mode of the vehicle.

**@return** Numerical identifier of the current flight mode (vehicle-specific numbering)

**Details**: 
- Pure virtual method implemented by each vehicle type
- Returns the active flight mode as a numerical identifier
- Mode numbering is vehicle-specific (e.g., Copter modes differ from Plane modes)

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:119](../AP_Vehicle.h#L119)

**@note** Mode numbers are defined per vehicle type and may not be comparable across different vehicle classes.

**Example Usage**:
```cpp
uint8_t current_mode = vehicle->get_mode();
ModeReason reason = vehicle->get_control_mode_reason();

// Vehicle-specific interpretation
if (vehicle_type == COPTER) {
    if (current_mode == static_cast<uint8_t>(Copter::Mode::Number::STABILIZE)) {
        // Vehicle is in stabilize mode
    }
}
```

---

#### get_control_mode_reason

```cpp
ModeReason get_control_mode_reason() const
```

**Description**: Returns the reason for the last mode change.

**@return** ModeReason enumeration indicating why the current mode was selected

**Details**: 
- Provides context for the most recent mode transition
- Essential for understanding automatic mode changes due to failsafes
- Used for telemetry reporting and post-flight analysis

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:121-123](../AP_Vehicle.h#L121)

**@note** Mode reason is updated whenever `set_mode()` is called successfully.

**Example Usage**:
```cpp
ModeReason reason = vehicle->get_control_mode_reason();

switch (reason) {
    case ModeReason::RADIO_FAILSAFE:
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Mode changed due to RC loss");
        break;
    case ModeReason::BATTERY_FAILSAFE:
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Mode changed due to low battery");
        break;
    case ModeReason::GCS_COMMAND:
        // Normal operator-commanded mode change
        break;
}
```

---

#### set_likely_flying

```cpp
void set_likely_flying(bool b)
```

**Description**: Sets the vehicle's "likely flying" status flag.

**@param b** `true` if vehicle is believed to be flying, `false` if on ground

**Details**: 
- Updates internal flying status based on vehicle code assessment
- Records timestamp when transitioning from ground to flying state
- Used for flight time calculation and operational mode decisions
- Not guaranteed to be accurate but represents vehicle's best estimate

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:145-150](../AP_Vehicle.h#L145)

**@note** This flag is used for flight time tracking and certain operational decisions but should not be relied upon for critical safety functions.

**Example Usage**:
```cpp
// Example from Copter takeoff detection
if (motors->get_thrust_boost() && !ap.land_complete) {
    set_likely_flying(true);
}

// Example from Plane ground speed detection  
if (airspeed > AIRSPEED_FBW_MIN * 0.8f) {
    set_likely_flying(true);
}
```

---

#### get_likely_flying

```cpp
bool get_likely_flying(void) const
```

**Description**: Returns the current "likely flying" status.

**@return** `true` if vehicle code believes it is currently flying, `false` otherwise

**Details**: 
- Provides the vehicle's assessment of its flight status
- Based on various sensor inputs and vehicle-specific logic
- Used for telemetry, logging, and operational decisions

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:157-159](../AP_Vehicle.h#L157)

**@warning** This is an estimate only and may not reflect actual flight status. Do not use for critical safety decisions.

**Example Usage**:
```cpp
if (vehicle->get_likely_flying()) {
    // Enable in-flight specific features
    enable_advanced_failsafes();
    start_mission_monitoring();
} else {
    // Ground-based operations
    allow_parameter_changes();
}
```

---

#### get_time_flying_ms

```cpp
uint32_t get_time_flying_ms(void) const
```

**Description**: Returns the time in milliseconds since the vehicle started flying.

**@return** Time in milliseconds since `likely_flying` was last set to `true`, or 0 if not currently flying

**Details**: 
- Calculates flight time duration from when flying status was detected
- Returns zero when vehicle is not currently flying
- Used for flight time telemetry and operational limits

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:165-170](../AP_Vehicle.h#L165)

**@note** Flight time is calculated from internal timestamp and may not represent actual airborne time.

**Example Usage**:
```cpp
uint32_t flight_time_ms = vehicle->get_time_flying_ms();
if (flight_time_ms > 0) {
    float flight_time_minutes = flight_time_ms / 60000.0f;
    gcs().send_text(MAV_SEVERITY_INFO, "Flight time: %.1f minutes", flight_time_minutes);
}

// Check flight time limits
if (flight_time_ms > MAX_FLIGHT_TIME_MS) {
    set_mode(RTL, ModeReason::MISSION_END);
}
```

---

#### is_crashed

```cpp
virtual bool is_crashed() const
```

**Description**: Indicates whether the vehicle has detected a crash condition.

**@return** `true` if crash has been detected, `false` otherwise

**Details**: 
- Virtual method with default implementation that can be overridden by vehicle types
- Used to trigger crash recovery procedures and safety measures
- Crash detection algorithms are vehicle-specific

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:173](../AP_Vehicle.h#L173)

**@warning** Crash detection may not be instantaneous and should not be the only safety mechanism.

**Example Usage**:
```cpp
if (vehicle->is_crashed()) {
    // Disable motors immediately
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    
    // Notify ground control
    gcs().send_text(MAV_SEVERITY_EMERGENCY, "CRASH DETECTED");
    
    // Log crash event
    logger.Write_Error(LogErrorSubsystem::CRASH_CHECK, LogErrorCode::CRASH_CHECK_CRASH);
}
```

---

#### reboot

```cpp
void reboot(bool hold_in_bootloader)
```

**Description**: Performs an orderly system reboot with proper cleanup procedures.

**@param hold_in_bootloader** If `true`, system will remain in bootloader for firmware updates

**Details**: 
- Executes proper shutdown sequence including LED notifications
- Flushes logs and saves critical parameters
- Provides visual feedback through LED patterns during reboot
- Used for firmware updates and system recovery

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:270](../AP_Vehicle.h#L270)

**@warning** This will immediately terminate vehicle operation. Ensure vehicle is in a safe state before rebooting.

**@note** LED patterns indicate reboot progress to provide user feedback.

**Example Usage**:
```cpp
// Normal reboot
vehicle->reboot(false);

// Reboot for firmware update
vehicle->reboot(true);

// Conditional reboot after parameter changes
if (requires_reboot_for_parameter_change) {
    gcs().send_text(MAV_SEVERITY_WARNING, "Rebooting for parameter changes");
    vehicle->reboot(false);
}
```

---

## External Control and Scripting Interface

The AP_Vehicle class provides extensive interfaces for external control through scripting engines and companion computers. These methods enable high-level autonomous behaviors while maintaining safety boundaries.

#### start_takeoff

```cpp
virtual bool start_takeoff(const float alt) { return false; }
```

**Description**: Initiates autonomous takeoff to specified altitude.

**@param alt** Target takeoff altitude in meters above ground

**@return** `true` if takeoff command accepted, `false` if rejected or not supported

**Details**: 
- Available when AP_SCRIPTING_ENABLED or AP_EXTERNAL_CONTROL_ENABLED
- Vehicle-specific implementation determines takeoff behavior
- Default implementation returns `false` (not supported)

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:177](../AP_Vehicle.h#L177)

**@warning** Takeoff altitude limits are enforced by vehicle-specific logic. Verify vehicle is armed and ready.

**Example Usage**:
```cpp
// Scripting example: takeoff to 20 meters
if (vehicle:start_takeoff(20.0)) {
    gcs():send_text(6, "Autonomous takeoff initiated")
} else {
    gcs():send_text(4, "Takeoff command rejected")
}
```

---

#### set_target_location

```cpp
virtual bool set_target_location(const Location& target_loc) { return false; }
```

**Description**: Commands the vehicle to navigate to a specific location.

**@param target_loc** Target location with latitude, longitude, and altitude

**@return** `true` if navigation command accepted, `false` if rejected

**Details**: 
- For use by external control systems and scripting
- Location includes GPS coordinates and altitude reference
- Vehicle will navigate using current navigation mode settings

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:179](../AP_Vehicle.h#L179)

**@note** Location coordinate system and altitude reference depend on vehicle configuration.

---

#### set_target_pos_NED

```cpp
virtual bool set_target_pos_NED(const Vector3f& target_pos, bool use_yaw, float yaw_deg, 
                                bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative, 
                                bool terrain_alt) { return false; }
```

**Description**: Sets target position in North-East-Down coordinates with optional yaw control.

**@param target_pos** Target position vector in NED frame (meters)
**@param use_yaw** Whether to control yaw angle
**@param yaw_deg** Target yaw angle in degrees
**@param use_yaw_rate** Whether to control yaw rate instead of angle
**@param yaw_rate_degs** Target yaw rate in degrees per second
**@param yaw_relative** Whether yaw is relative to current heading
**@param terrain_alt** Whether altitude is terrain-relative

**@return** `true` if position command accepted, `false` if rejected

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:187](../AP_Vehicle.h#L187)

**@warning** NED coordinates are relative to vehicle's origin point. Ensure coordinate frame understanding.

---

#### set_target_velocity_NED

```cpp
virtual bool set_target_velocity_NED(const Vector3f& vel_ned) { return false; }
```

**Description**: Commands target velocity in North-East-Down frame.

**@param vel_ned** Target velocity vector in NED frame (m/s)

**@return** `true` if velocity command accepted, `false` if rejected

**Details**: 
- Provides direct velocity control for advanced scripting applications
- Velocity limits are enforced by vehicle-specific parameters
- Continuous velocity commands required for sustained control

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:190](../AP_Vehicle.h#L190)

**@note** High-frequency velocity updates (>10Hz) recommended for smooth control.

---

## Mode and State Management

#### notify_no_such_mode

```cpp
void notify_no_such_mode(uint8_t mode_number)
```

**Description**: Handles notification when an invalid mode number is requested.

**@param mode_number** The invalid mode number that was requested

**Details**: 
- Called when mode change requests specify non-existent modes
- Provides user feedback through ground control stations
- Logs the error for debugging purposes
- Can occur due to bad MAVLink packets or invalid parameters

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:131](../AP_Vehicle.h#L131)

**@note** Invalid mode requests can originate from GCS commands, RC switches, or script errors.

**Example Usage**:
```cpp
// Called automatically when set_mode() receives invalid mode
// Implementation typically includes:
void Vehicle::notify_no_such_mode(uint8_t mode_number) {
    gcs().send_text(MAV_SEVERITY_WARNING, "No such mode: %u", mode_number);
    logger.Write_Error(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode::FLIGHT_MODE_CHANGE_FAILED);
}
```

---

#### current_mode_requires_mission

```cpp
virtual bool current_mode_requires_mission() const { return false; }
```

**Description**: Indicates whether the current flight mode requires a valid mission.

**@return** `true` if current mode needs mission waypoints, `false` otherwise

**Details**: 
- Used to validate mode transitions and mission requirements
- Prevents mode changes to mission-dependent modes without valid missions
- Default implementation returns `false`

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:125](../AP_Vehicle.h#L125)

**Example Usage**:
```cpp
if (vehicle->current_mode_requires_mission() && !mission.num_commands()) {
    gcs().send_text(MAV_SEVERITY_WARNING, "Current mode requires mission");
    return false;
}
```

---

## Navigation and Waypoint Interface

#### get_wp_distance_m

```cpp
virtual bool get_wp_distance_m(float &distance) const { return false; }
```

**Description**: Gets the distance to the next waypoint in meters.

**@param distance** Reference to store the distance value

**@return** `true` if distance is available, `false` if not applicable

**Details**: 
- Provides distance to current navigation target
- Used for mission monitoring and telemetry
- Distance calculation depends on current navigation mode

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:276](../AP_Vehicle.h#L276)

**Example Usage**:
```cpp
float wp_distance;
if (vehicle->get_wp_distance_m(wp_distance)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Distance to waypoint: %.1f m", wp_distance);
    
    // Check if close to waypoint
    if (wp_distance < WAYPOINT_RADIUS) {
        advance_to_next_waypoint();
    }
}
```

---

#### get_wp_bearing_deg

```cpp
virtual bool get_wp_bearing_deg(float &bearing) const { return false; }
```

**Description**: Gets the bearing to the next waypoint in degrees.

**@param bearing** Reference to store the bearing value (0-360 degrees)

**@return** `true` if bearing is available, `false` if not applicable

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:282](../AP_Vehicle.h#L282)

**@note** Bearing is typically measured clockwise from North (0°).

---

#### get_wp_crosstrack_error_m

```cpp
virtual bool get_wp_crosstrack_error_m(float &xtrack_error) const { return false; }
```

**Description**: Gets the crosstrack error for current waypoint navigation.

**@param xtrack_error** Reference to store crosstrack error in meters

**@return** `true` if crosstrack error is available, `false` if not applicable

**Details**: 
- Crosstrack error indicates lateral deviation from desired track
- Positive values typically indicate deviation to the right
- Used for navigation performance monitoring

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:288](../AP_Vehicle.h#L288)

**@note** Crosstrack calculation methods vary by vehicle type and navigation algorithm.

---

## Safety and Status Methods

#### is_landing

```cpp
virtual bool is_landing() const { return false; }
```

**Description**: Indicates if the vehicle is currently in a landing phase.

**@return** `true` if vehicle is actively landing, `false` otherwise

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:260](../AP_Vehicle.h#L260)

---

#### is_taking_off

```cpp
virtual bool is_taking_off() const { return false; }
```

**Description**: Indicates if the vehicle is currently in a takeoff phase.

**@return** `true` if vehicle is actively taking off, `false` otherwise

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:263](../AP_Vehicle.h#L263)

---

#### has_ekf_failsafed

```cpp
virtual bool has_ekf_failsafed() const { return false; }
```

**Description**: Indicates if the Extended Kalman Filter has entered a failsafe state.

**@return** `true` if EKF failsafe is active, `false` otherwise

**Details**: 
- EKF failsafe triggers when navigation estimates become unreliable
- Critical for flight safety as it affects position and velocity estimates
- May trigger automatic mode changes to safer flight modes

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:225](../AP_Vehicle.h#L225)

**@warning** EKF failsafe indicates degraded navigation capability. Consider switching to manual control modes.

---

## ModeReason Enumeration

**Source**: [libraries/AP_Vehicle/ModeReason.h:19-76](../ModeReason.h#L19)

The ModeReason enumeration provides context for flight mode changes, essential for understanding automatic mode transitions and system behavior.

### Critical Failsafe Reasons

| Reason | Value | Description | Typical Response |
|--------|-------|-------------|------------------|
| **RADIO_FAILSAFE** | 3 | RC transmitter signal lost | RTL or Land mode |
| **BATTERY_FAILSAFE** | 4 | Battery voltage/capacity critical | RTL or Emergency Land |
| **GCS_FAILSAFE** | 5 | Ground control station communication lost | Continue mission or RTL |
| **EKF_FAILSAFE** | 6 | Navigation filter health degraded | Land or manual control |
| **GPS_GLITCH** | 7 | GPS position jumped unexpectedly | Position hold or Land |
| **FENCE_BREACHED** | 10 | Geofence boundary violated | RTL or guided return |
| **TERRAIN_FAILSAFE** | 11 | Terrain following data unavailable | Altitude hold mode |
| **CRASH_FAILSAFE** | 19 | Crash detected by sensors | Motor shutdown |
| **LEAK_FAILSAFE** | 29 | Water ingress detected (Sub) | Surface immediately |

### Operational Reasons

| Reason | Value | Description | Usage Context |
|--------|-------|-------------|---------------|
| **RC_COMMAND** | 1 | Pilot mode switch activation | Normal operation |
| **GCS_COMMAND** | 2 | Ground station mode change | Remote operation |
| **MISSION_END** | 8 | Mission completed successfully | Automatic transition |
| **SCRIPTING** | 32 | Lua script initiated change | Advanced automation |
| **UNAVAILABLE** | 33 | Requested mode not available | Mode validation failure |

### Example Usage in Safety Logic

```cpp
void handle_mode_change_result(bool success, uint8_t requested_mode, ModeReason reason) {
    if (!success) {
        switch (reason) {
            case ModeReason::RADIO_FAILSAFE:
                // Critical - immediate attention required
                notify.play_tune(TONE_BATTERY_WARNING_FAST);
                gcs().send_text(MAV_SEVERITY_CRITICAL, "RC FAILSAFE - Check transmitter");
                break;
                
            case ModeReason::BATTERY_FAILSAFE:
                // Critical - landing required
                notify.play_tune(TONE_BATTERY_WARNING_SLOW);
                gcs().send_text(MAV_SEVERITY_CRITICAL, "BATTERY FAILSAFE - Landing required");
                break;
                
            case ModeReason::GCS_COMMAND:
                // Normal operation
                gcs().send_text(MAV_SEVERITY_INFO, "Mode change to %u completed", requested_mode);
                break;
        }
    }
}
```

## Protected Interface for Vehicle Implementations

These methods are available to vehicle subclasses but not exposed to external users:

#### init_ardupilot

```cpp
virtual void init_ardupilot() = 0
```

**Description**: Pure virtual method for vehicle-specific initialization.

**Details**: 
- Called from `setup()` after common initialization
- Must be implemented by each vehicle type
- Handles vehicle-specific sensor setup, parameter loading, and subsystem initialization

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:314](../AP_Vehicle.h#L314)

**@warning** Critical initialization code. Failure here can prevent vehicle operation.

---

#### load_parameters

```cpp
virtual void load_parameters() = 0
```

**Description**: Loads vehicle-specific parameters from persistent storage.

**Source**: [libraries/AP_Vehicle/AP_Vehicle.h:315](../AP_Vehicle.h#L315)

---

## Integration Examples

### Complete Vehicle Initialization

```cpp
// Example from ArduCopter main initialization
void Copter::init_ardupilot()
{
    // Load parameters first
    load_parameters();
    
    // Initialize flight mode
    if (!flightmode->init(true)) {
        cliSerial->printf("Flight mode init failed\n");
    }
    
    // Configure motors and control systems  
    motors->init();
    attitude_control->parameter_sanity_check();
    pos_control->set_dt(scheduler.get_loop_period_s());
    
    // Set up safety systems
    failsafe_disable();
    setup_failsafe_values();
    
    // Initialize mission system
    mission.init();
    
    // Final setup
    startup_INS_ground();
    set_mode(Mode::Number::STABILIZE, ModeReason::INITIALISED);
    
    // Ready for operation
    ap.initialised = true;
    cliSerial->print("\nReady to FLY ");
}
```

### Mode Change with Safety Validation

```cpp
// Example safe mode change implementation
bool safe_mode_change(uint8_t new_mode, ModeReason reason) {
    // Pre-flight checks for autonomous modes
    if (new_mode >= AUTO_MODES_START) {
        if (!vehicle->get_likely_flying() && !pre_arm_checks(false)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Pre-arm checks failed");
            return false;
        }
        
        if (vehicle->current_mode_requires_mission()) {
            if (!mission.num_commands()) {
                gcs().send_text(MAV_SEVERITY_WARNING, "No mission loaded");
                return false;
            }
        }
    }
    
    // Attempt mode change
    bool success = vehicle->set_mode(new_mode, reason);
    
    if (success) {
        // Log successful change
        logger.Write_Mode(new_mode, reason);
        
        // Update telemetry
        gcs().send_message(MSG_HEARTBEAT);
    } else {
        // Handle failure
        vehicle->notify_no_such_mode(new_mode);
    }
    
    return success;
}
```

### Scripting Integration Example

```lua
-- Lua script example using vehicle API
function update()
    local vehicle = ahrs:get_vehicle()
    
    -- Check if we're flying
    if vehicle:get_likely_flying() then
        local flight_time = vehicle:get_time_flying_ms()
        
        -- After 5 minutes of flight, return to launch
        if flight_time > 300000 then  -- 5 minutes in ms
            if vehicle:set_mode(6, 8) then  -- RTL mode, MISSION_END reason
                gcs:send_text(6, "Auto RTL after 5 minutes flight time")
            end
        end
        
        -- Check for crash
        if vehicle:is_crashed() then
            gcs:send_text(0, "CRASH DETECTED - DISARMING")
            arming:disarm()
        end
    end
    
    return update, 1000  -- Run every 1 second
end

return update()
```

## Safety Considerations

### Critical Safety Warnings

**@warning** **Flight Mode Changes**: Always validate mode transitions in safety-critical applications. Not all mode changes will be accepted.

**@warning** **Real-time Constraints**: The `setup()` and `loop()` methods operate under strict timing constraints. Excessive processing time can destabilize vehicle control.

**@warning** **Singleton Pattern**: Only one AP_Vehicle instance can exist. Multiple instances will cause system panic.

**@warning** **Parameter Dependencies**: Many vehicle functions depend on proper parameter configuration. Invalid parameters can cause unsafe behavior.

### Best Practices

1. **Always check return values** from mode change requests
2. **Monitor mode change reasons** to understand automatic transitions
3. **Validate vehicle state** before issuing commands
4. **Use appropriate coordinate frames** for position commands
5. **Handle graceful degradation** when advanced features are unavailable

## Related Documentation

- [AP_Vehicle Implementation Guide](implementation_guide.md)
- [Vehicle-Specific Mode Documentation](../../../ArduCopter/docs/modes.md)
- [Parameter Reference](../../../docs/parameters.md)
- [Safety System Architecture](../../../docs/safety_systems.md)

---

**Source Documentation**: Based on [libraries/AP_Vehicle/AP_Vehicle.h](../AP_Vehicle.h) and [libraries/AP_Vehicle/ModeReason.h](../ModeReason.h)

**Last Updated**: Generated from current ArduPilot source code

**API Stability**: Core interfaces are stable across versions. Vehicle-specific implementations may vary.