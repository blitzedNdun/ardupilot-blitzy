# AP_Mission Commands API Reference

## Overview

The AP_Mission command execution system provides comprehensive support for MAVLink mission commands that control hardware devices, subsystems, and vehicle behaviors. This API reference documents all mission command handlers, their parameters, safety considerations, and integration patterns.

**Source Files:**
- `libraries/AP_Mission/AP_Mission_Commands.cpp` - Command handler implementations
- `libraries/AP_Mission/AP_Mission.h` - Command structure definitions and interfaces
- `libraries/AP_Mission/AP_Mission_config.h` - Compile-time configuration flags

## Mission Command Handler Architecture

### Core Command Processing Interface

```cpp
/**
 * @brief Function pointer type for mission command handlers
 * 
 * @param cmd Mission command to execute
 * @return true if command started successfully, false on failure
 */
FUNCTOR_TYPEDEF(mission_cmd_fn_t, bool, const Mission_Command&);
```

### Mission Command Structure

```cpp
/**
 * @brief Core mission command structure containing MAVLink command data
 * 
 * All mission commands are stored in this unified format, with command-specific
 * data stored in the Content union based on the command ID.
 */
struct Mission_Command {
    uint16_t index;             ///< Command position in mission list
    uint16_t id;                ///< MAVLink command ID (MAV_CMD_*)
    uint16_t p1;                ///< General purpose parameter 1
    Content content;            ///< Command-specific data union
    uint8_t type_specific_bits; ///< Additional bit storage for location-based commands
    
    /**
     * @brief Get human-readable command type name
     * @return String representation of command type
     */
    const char *type() const;
    
    /**
     * @brief Get loiter turns for LOITER_TURNS commands
     * @return Number of turns including fractional turns
     * @details Special handling for fractional turns using type_specific_bits
     */
    float get_loiter_turns(void) const;
};
```

## Hardware Integration Command Handlers

### Auxiliary RC Function Commands (MAV_CMD_DO_AUX_FUNCTION)

```cpp
/**
 * @brief Execute auxiliary RC function command
 * 
 * @param cmd Mission command containing auxiliary function parameters
 * @return true if function executed successfully, false on failure
 * 
 * @details Triggers RC auxiliary functions programmatically during missions.
 * Supports all RC_Channel::AUX_FUNC functions including switches, modes,
 * and hardware controls.
 * 
 * @warning Requires AP_RC_CHANNEL_ENABLED compilation flag
 * @warning Validate switch position before execution to prevent invalid states
 * 
 * Command Structure: AuxFunction
 * - function: RC_Channel::AUX_FUNC enumeration value
 * - switchpos: RC_Channel::AuxSwitchPos (LOW/MIDDLE/HIGH)
 * 
 * Safety Considerations:
 * - Function execution logged with mission index for audit trail
 * - Invalid switch positions rejected with false return
 * - Function availability depends on vehicle configuration
 */
#if AP_RC_CHANNEL_ENABLED
bool start_command_do_aux_function(const AP_Mission::Mission_Command& cmd);
#endif
```

**AuxFunction Command Structure:**
```cpp
struct PACKED AuxFunction {
    uint16_t function;  ///< RC_Channel::AUX_FUNC enumeration
    uint8_t switchpos;  ///< RC_Channel::AuxSwitchPos value
};
```

### Gripper Control Commands (MAV_CMD_DO_GRIPPER)

```cpp
/**
 * @brief Control gripper hardware device
 * 
 * @param cmd Mission command with gripper control parameters
 * @return true if gripper command executed, false on hardware failure
 * 
 * @details Controls gripper mechanisms for cargo handling, sample collection,
 * and payload deployment operations. Single gripper instance supported.
 * 
 * @warning Requires AP_GRIPPER_ENABLED compilation flag
 * @warning Gripper num parameter ignored - only one gripper supported
 * 
 * Command Structure: Gripper_Command
 * - num: Gripper number (currently ignored)
 * - action: GRIPPER_ACTION_RELEASE (0) or GRIPPER_ACTION_GRAB (1)
 * 
 * Hardware Integration:
 * - Interfaces with AP_Gripper singleton instance
 * - Supports servo-based and motor-based gripper mechanisms
 * - Status messages sent to GCS on operation completion
 * 
 * Safety Considerations:
 * - Operations logged for mission audit trail
 * - Immediate execution without position feedback
 * - Hardware failure detection through AP_Gripper status
 */
#if AP_GRIPPER_ENABLED
bool start_command_do_gripper(const AP_Mission::Mission_Command& cmd);
#endif
```

**Gripper Command Structure:**
```cpp
struct PACKED Gripper_Command {
    uint8_t num;        ///< Gripper number (1-4, currently only 1 supported)
    uint8_t action;     ///< Action: 0=release, 1=grab
};
```

### Servo and Relay Commands

```cpp
/**
 * @brief Execute servo and relay control commands
 * 
 * @param cmd Mission command for servo/relay operation
 * @return true if command executed successfully, false on failure
 * 
 * @details Handles multiple servo and relay control commands:
 * - MAV_CMD_DO_SET_SERVO: Set servo to specific PWM value
 * - MAV_CMD_DO_SET_RELAY: Control relay on/off state
 * - MAV_CMD_DO_REPEAT_SERVO: Cyclic servo movement
 * - MAV_CMD_DO_REPEAT_RELAY: Cyclic relay toggling
 * 
 * @warning Requires AP_SERVORELAYEVENTS_ENABLED compilation flag
 * @warning Relay commands require AP_RELAY_ENABLED sub-flag
 * 
 * Hardware Integration:
 * - Interfaces with AP_ServoRelayEvents subsystem
 * - Supports PWM servo control (typically 1000-2000μs)
 * - Relay control for electrical device switching
 * 
 * Safety Considerations:
 * - Servo PWM values should be within safe operating range
 * - Relay switching may affect power systems - validate electrical safety
 * - Repeat commands continue until completion - no interrupt mechanism
 */
#if AP_SERVORELAYEVENTS_ENABLED
bool start_command_do_servorelayevents(const AP_Mission::Mission_Command& cmd);
#endif
```

**Servo Command Structures:**
```cpp
struct PACKED Set_Servo_Command {
    uint8_t channel;        ///< Servo channel number
    uint16_t pwm;          ///< PWM value in microseconds
};

struct PACKED Repeat_Servo_Command {
    uint8_t channel;        ///< Servo channel number
    uint16_t pwm;          ///< PWM value in microseconds
    int16_t repeat_count;   ///< Number of repetition cycles
    float cycle_time;       ///< Cycle time in seconds
};

struct PACKED Set_Relay_Command {
    uint8_t num;            ///< Relay number (1-4)
    uint8_t state;          ///< Relay state: 0=off, 1=on
};

struct PACKED Repeat_Relay_Command {
    uint8_t num;            ///< Relay number (1-4)
    int16_t repeat_count;   ///< Number of toggle cycles
    float cycle_time;       ///< Cycle period in seconds
};
```

## Camera Control Commands

### Camera Configuration and Control

```cpp
/**
 * @brief Execute camera control and configuration commands
 * 
 * @param cmd Mission command for camera operation
 * @return true if camera command accepted, false on failure
 * 
 * @details Comprehensive camera control supporting:
 * - Digital camera configuration (exposure, ISO, aperture)
 * - Camera control (zoom, focus, capture)
 * - Trigger distance for automated photography
 * - Video recording start/stop
 * - Multi-camera source switching
 * 
 * Supported Commands:
 * - MAV_CMD_DO_DIGICAM_CONFIGURE: Camera parameter setup
 * - MAV_CMD_DO_DIGICAM_CONTROL: Camera operation control
 * - MAV_CMD_DO_SET_CAM_TRIGG_DIST: Distance-based triggering
 * - MAV_CMD_SET_CAMERA_ZOOM: Zoom control (continuous/range)
 * - MAV_CMD_SET_CAMERA_FOCUS: Focus control (auto/manual)
 * - MAV_CMD_SET_CAMERA_SOURCE: Input source selection
 * - MAV_CMD_IMAGE_START_CAPTURE: Photo capture (single/multiple)
 * - MAV_CMD_IMAGE_STOP_CAPTURE: Stop continuous capture
 * - MAV_CMD_VIDEO_START_CAPTURE: Video recording start
 * - MAV_CMD_VIDEO_STOP_CAPTURE: Video recording stop
 * 
 * @warning Requires AP_CAMERA_ENABLED compilation flag
 * @warning Some features require specific sub-flags (e.g., AP_CAMERA_SET_CAMERA_SOURCE_ENABLED)
 * 
 * Hardware Integration:
 * - Interfaces with AP_Camera subsystem
 * - Supports multiple camera instances (up to AP_CAMERA_MAX_INSTANCES)
 * - Instance 0 applies commands to all cameras
 * - Individual camera targeting via instance parameter
 * 
 * Safety Considerations:
 * - Engine cutoff time available for safety during capture
 * - Zoom/focus range validation to prevent hardware damage
 * - Multiple capture modes with configurable intervals
 * - Video stream ID mapping to camera instances
 */
#if AP_CAMERA_ENABLED
bool start_command_camera(const AP_Mission::Mission_Command& cmd);
#endif
```

**Camera Command Structures:**
```cpp
struct PACKED Digicam_Configure {
    uint8_t shooting_mode;      ///< Shooting mode: 1=ProgramAuto, 2=AV, 3=TV, 4=Manual, 5=IntelligentAuto, 6=SuperiorAuto
    uint16_t shutter_speed;     ///< Shutter speed divisor for 1 second
    uint8_t aperture;           ///< F-stop number * 10
    uint16_t ISO;               ///< ISO value (80, 100, 200, etc.)
    uint8_t exposure_type;      ///< Exposure type enumeration
    uint8_t cmd_id;             ///< Command identifier
    float engine_cutoff_time;   ///< Engine cutoff time in seconds before trigger
};

struct PACKED Digicam_Control {
    uint8_t session;            ///< Session control: 1=on, 0=off
    uint8_t zoom_pos;           ///< Zoom absolute position
    int8_t zoom_step;           ///< Zoom step: +1=zoom in, -1=zoom out
    uint8_t focus_lock;         ///< Focus lock control
    uint8_t shooting_cmd;       ///< Shooting command
    uint8_t cmd_id;             ///< Command identifier
};

struct PACKED Cam_Trigg_Distance {
    float meters;               ///< Trigger distance in meters
    uint8_t trigger;            ///< Immediate trigger flag
};

struct PACKED set_camera_zoom_Command {
    uint8_t zoom_type;          ///< ZOOM_TYPE_CONTINUOUS or ZOOM_TYPE_RANGE
    float zoom_value;           ///< Zoom value (rate or percentage)
};

struct PACKED set_camera_focus_Command {
    uint8_t focus_type;         ///< Focus type: AUTO/AUTO_SINGLE/AUTO_CONTINUOUS/CONTINUOUS/RANGE
    float focus_value;          ///< Focus value for manual modes
};

struct PACKED image_start_capture_Command {
    uint8_t instance;           ///< Camera instance (0=all cameras)
    float interval_s;           ///< Interval between captures in seconds
    uint16_t total_num_images;  ///< Total number of images (0=infinite)
    uint16_t start_seq_number;  ///< Starting sequence number
};
```

## Subsystem Control Commands

### Parachute Deployment Commands (MAV_CMD_DO_PARACHUTE)

```cpp
/**
 * @brief Control parachute deployment system
 * 
 * @param cmd Mission command with parachute control parameters
 * @return true if parachute command executed, false on failure
 * 
 * @details Emergency parachute system control for aircraft recovery.
 * Supports enable/disable and deployment commands.
 * 
 * @warning Requires HAL_PARACHUTE_ENABLED compilation flag
 * @warning Parachute deployment is irreversible - use with extreme caution
 * @warning Deploy command should only be used in genuine emergency situations
 * 
 * Command Parameters (cmd.p1):
 * - PARACHUTE_DISABLE (0): Disable parachute system
 * - PARACHUTE_ENABLE (1): Enable parachute system
 * - PARACHUTE_RELEASE (2): Deploy parachute immediately
 * 
 * Hardware Integration:
 * - Interfaces with AP_Parachute singleton
 * - Typically controls servo or pyrotechnic deployment mechanism
 * - System state persists across mission commands
 * 
 * Safety Considerations:
 * - Parachute deployment terminates normal flight operations
 * - Enable/disable commands affect emergency response capability
 * - System must be enabled before deployment is possible
 * - Consider altitude and airspeed limitations for effective deployment
 */
bool start_command_parachute(const AP_Mission::Mission_Command& cmd);
```

### Sprayer Control Commands (MAV_CMD_DO_SPRAYER)

```cpp
/**
 * @brief Control agricultural sprayer system
 * 
 * @param cmd Mission command with sprayer on/off control
 * @return true if sprayer command executed successfully
 * 
 * @details Controls agricultural spraying systems for precision agriculture
 * applications. Integrates with flow rate and pressure monitoring.
 * 
 * @warning Requires HAL_SPRAYER_ENABLED compilation flag
 * @warning Sprayer operation may be subject to agricultural regulations
 * 
 * Command Parameters:
 * - cmd.p1 = 1: Enable sprayer operation
 * - cmd.p1 = 0: Disable sprayer operation
 * 
 * Hardware Integration:
 * - Interfaces with AC_Sprayer subsystem
 * - Controls pump motors and valve actuators
 * - Supports flow rate monitoring and feedback
 * 
 * Safety Considerations:
 * - Sprayer operation should coordinate with flight path
 * - Consider wind conditions for drift prevention
 * - Payload capacity affects flight performance
 * - Emergency shutoff available through disable command
 */
#if HAL_SPRAYER_ENABLED
bool start_command_do_sprayer(const AP_Mission::Mission_Command& cmd);
#endif
```

### Scripting Commands (MAV_CMD_DO_SCRIPTING)

```cpp
/**
 * @brief Execute user-defined scripting commands
 * 
 * @param cmd Mission command with scripting parameters
 * @return true if script command queued successfully
 * 
 * @details Enables custom behaviors through Lua scripting integration.
 * Provides flexibility for specialized mission requirements.
 * 
 * @warning Requires AP_SCRIPTING_ENABLED compilation flag
 * @warning Script execution safety depends on user script implementation
 * @warning Scripts have access to vehicle control APIs - validate thoroughly
 * 
 * Command Structure: scripting_Command
 * - p1, p2, p3: Three floating-point parameters passed to script
 * 
 * Integration Pattern:
 * - Command passed to AP_Scripting subsystem
 * - Script handles interpretation and execution
 * - Mission progression depends on script completion
 * 
 * Safety Considerations:
 * - Scripts can override vehicle control - implement safety checks
 * - Script timeout mechanisms prevent mission blocking
 * - Parameter validation should occur within script
 * - Consider computational load impact on real-time performance
 */
#if AP_SCRIPTING_ENABLED
bool start_command_do_scripting(const AP_Mission::Mission_Command& cmd);
#endif
```

**Scripting Command Structure:**
```cpp
struct PACKED scripting_Command {
    float p1;                   ///< First script parameter
    float p2;                   ///< Second script parameter
    float p3;                   ///< Third script parameter
};
```

## Gimbal and Mount Control

### Gimbal Manager Commands (MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW)

```cpp
/**
 * @brief Control gimbal/mount pitch and yaw positioning
 * 
 * @param cmd Mission command with gimbal control parameters
 * @return true if gimbal command accepted, false on failure
 * 
 * @details Advanced gimbal control supporting angle targeting, rate control,
 * and special positioning modes (retract, neutral).
 * 
 * @warning Requires HAL_MOUNT_ENABLED compilation flag
 * @warning Gimbal angle limits vary by hardware - validate against specifications
 * 
 * Command Structure: gimbal_manager_pitchyaw_Command
 * - pitch_angle_deg: Target pitch angle (-90 to +90 degrees)
 * - yaw_angle_deg: Target yaw angle (-360 to +360 degrees)  
 * - pitch_rate_degs: Pitch rate in degrees/second
 * - yaw_rate_degs: Yaw rate in degrees/second
 * - flags: Control flags (RETRACT, NEUTRAL, YAW_LOCK)
 * - gimbal_id: Gimbal instance (0=primary, 1+=specific gimbal)
 * 
 * Operation Modes:
 * - RETRACT: Fold gimbal to storage position
 * - NEUTRAL: Move to neutral/center position
 * - Angle Control: Absolute angle targeting
 * - Rate Control: Velocity-based control
 * 
 * Hardware Integration:
 * - Interfaces with AP_Mount subsystem
 * - Supports multiple gimbal instances
 * - Primary instance used if gimbal_id = 0
 * 
 * Safety Considerations:
 * - Angle validation prevents hardware damage
 * - Rate limits prevent excessive gimbal movement
 * - YAW_LOCK flag maintains heading reference
 * - Mode changes take precedence over angle/rate commands
 */
#if HAL_MOUNT_ENABLED
bool start_command_do_gimbal_manager_pitchyaw(const AP_Mission::Mission_Command& cmd);
#endif
```

**Gimbal Command Structure:**
```cpp
struct PACKED gimbal_manager_pitchyaw_Command {
    int8_t pitch_angle_deg;     ///< Pitch angle in degrees
    int16_t yaw_angle_deg;      ///< Yaw angle in degrees
    int8_t pitch_rate_degs;     ///< Pitch rate in degrees/second
    int8_t yaw_rate_degs;       ///< Yaw rate in degrees/second
    uint8_t flags;              ///< Control flags (RETRACT, NEUTRAL, YAW_LOCK)
    uint8_t gimbal_id;          ///< Gimbal instance identifier
};
```

## Safety and Geofence Commands

### Geofence Control Commands (MAV_CMD_DO_FENCE_ENABLE)

```cpp
/**
 * @brief Control geofence enable/disable state
 * 
 * @param cmd Mission command with fence control parameters
 * @return true if fence command executed successfully
 * 
 * @details Dynamic geofence control for mission-specific boundary management.
 * Allows temporary fence disable for specialized operations.
 * 
 * @warning Requires AP_FENCE_ENABLED compilation flag
 * @warning Disabling fences removes important safety boundaries
 * @warning Consider regulatory requirements before fence disable
 * 
 * Command Parameters (cmd.p1):
 * - AC_Fence::MavlinkFenceActions::DISABLE_FENCE: Disable all configured fences
 * - AC_Fence::MavlinkFenceActions::ENABLE_FENCE: Enable all configured fences
 * - AC_Fence::MavlinkFenceActions::DISABLE_ALT_MIN_FENCE: Disable altitude floor only
 * 
 * Hardware Integration:
 * - Interfaces with AC_Fence subsystem
 * - Affects all fence types (circular, polygon, altitude)
 * - Status messages sent to GCS on fence state changes
 * 
 * Safety Considerations:
 * - Fence disable should be temporary and mission-specific
 * - Re-enable fences after specialized operations complete
 * - Altitude floor disable useful for landing operations
 * - Monitor vehicle position relative to boundaries when fences disabled
 */
#if AP_FENCE_ENABLED
bool start_command_fence(const AP_Mission::Mission_Command& cmd);
#endif
```

## Utility Commands

### Mission Resume Distance Commands (MAV_CMD_DO_SET_RESUME_REPEAT_DIST)

```cpp
/**
 * @brief Set mission resume repeat distance
 * 
 * @param cmd Mission command with distance parameter
 * @return true always (command cannot fail)
 * 
 * @details Configures the distance to repeat when resuming a mission after
 * interruption. Helps ensure critical mission segments are properly executed.
 * 
 * Command Parameters:
 * - cmd.p1: Repeat distance in meters
 * 
 * Use Cases:
 * - Photography missions requiring overlap
 * - Survey patterns with position accuracy requirements
 * - Critical waypoint approach procedures
 * 
 * Integration:
 * - Sets internal _repeat_dist variable
 * - Used by mission resume logic
 * - Confirmation message sent to GCS
 * 
 * Safety Considerations:
 * - Large repeat distances may affect mission timing
 * - Consider fuel/battery consumption for repeated segments
 * - Zero distance disables repeat functionality
 */
bool command_do_set_repeat_dist(const AP_Mission::Mission_Command& cmd);
```

## Advanced Command Structures

### Navigation Script Commands

```cpp
#if AP_SCRIPTING_ENABLED
/**
 * @brief Navigation scripting command structure (current version)
 * 
 * @details Enhanced navigation command for scripted behaviors with 
 * compact storage using Float16_t for improved space efficiency.
 */
struct PACKED nav_script_time_Command {
    uint8_t command;            ///< Script command identifier
    uint8_t timeout_s;          ///< Maximum execution time in seconds
    Float16_t arg1;             ///< First script argument (16-bit float)
    Float16_t arg2;             ///< Second script argument (16-bit float)
    int16_t arg3;               ///< Third script argument (integer)
    int16_t arg4;               ///< Fourth script argument (integer)
};

/**
 * @brief Legacy navigation scripting command structure
 * 
 * @details Older format maintained for compatibility. New missions
 * should use the current nav_script_time_Command format.
 */
struct PACKED nav_script_time_Command_tag0 {
    uint8_t command;            ///< Script command identifier
    uint8_t timeout_s;          ///< Maximum execution time in seconds
    float arg1;                 ///< First script argument (full float)
    float arg2;                 ///< Second script argument (full float)
};
#endif
```

### Specialized Navigation Commands

```cpp
/**
 * @brief Attitude time navigation command
 * 
 * @details Specialized navigation command for direct attitude control
 * during specific time periods. Used for advanced flight maneuvers.
 */
struct PACKED nav_attitude_time_Command {
    uint16_t time_sec;          ///< Command duration in seconds
    int16_t roll_deg;           ///< Target roll angle in degrees
    int8_t pitch_deg;           ///< Target pitch angle in degrees
    int16_t yaw_deg;            ///< Target yaw angle in degrees
    int16_t climb_rate;         ///< Vertical climb rate
};

/**
 * @brief Yaw speed navigation command
 * 
 * @details Combined yaw and speed control for coordinated turns
 * and velocity management.
 */
struct PACKED Set_Yaw_Speed {
    float angle_deg;            ///< Target yaw angle in degrees (0=north, 90=east)
    float speed;                ///< Target speed in meters/second
    uint8_t relative_angle;     ///< 0=absolute angle, 1=relative angle
};

/**
 * @brief Winch control command
 * 
 * @details Controls winch mechanisms for cable deployment, cargo handling,
 * and tethered operations.
 */
struct PACKED Winch_Command {
    uint8_t num;                ///< Winch number identifier
    uint8_t action;             ///< Action: 0=relax, 1=length control, 2=rate control
    float release_length;       ///< Cable distance in meters (negative to wind in)
    float release_rate;         ///< Release rate in meters/second
};
```

## Compile-Time Configuration

### Feature Enable Flags

```cpp
/**
 * @brief Mission subsystem enable flag
 * 
 * Controls compilation of entire AP_Mission subsystem. When disabled,
 * mission functionality is not available.
 */
#ifndef AP_MISSION_ENABLED
#define AP_MISSION_ENABLED 1
#endif

/**
 * @brief Navigation payload place command support
 * 
 * Enables support for NAV_PAYLOAD_PLACE command for precision
 * cargo delivery operations.
 */
#ifndef AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 1
#endif
```

### Subsystem Dependencies

The mission command handlers depend on various subsystem compilation flags:

- `AP_RC_CHANNEL_ENABLED`: Required for auxiliary function commands
- `AP_GRIPPER_ENABLED`: Required for gripper control commands
- `AP_SERVORELAYEVENTS_ENABLED`: Required for servo/relay commands
- `AP_RELAY_ENABLED`: Required for relay-specific commands (subset of servo/relay)
- `AP_CAMERA_ENABLED`: Required for camera control commands
- `AP_CAMERA_SET_CAMERA_SOURCE_ENABLED`: Required for camera source switching
- `HAL_PARACHUTE_ENABLED`: Required for parachute deployment commands
- `HAL_SPRAYER_ENABLED`: Required for sprayer control commands
- `AP_SCRIPTING_ENABLED`: Required for scripting commands
- `HAL_MOUNT_ENABLED`: Required for gimbal/mount commands
- `AP_FENCE_ENABLED`: Required for geofence control commands

## Vehicle-Specific Integration

### Integration Pattern

```cpp
/**
 * @brief Vehicle integration example for command handlers
 * 
 * @details Vehicle-specific classes override base mission command handlers
 * to provide specialized behavior while maintaining common interfaces.
 */
class VehicleSpecificMission : public AP_Mission {
    
    /**
     * @brief Vehicle-specific command start handler
     * 
     * @param cmd Mission command to execute
     * @return true if command handled, false to use default behavior
     * 
     * @details Override this method to provide vehicle-specific command
     * handling. Call parent implementation for unhandled commands.
     */
    bool start_command(const Mission_Command& cmd) override {
        // Handle vehicle-specific commands first
        switch (cmd.id) {
            case MAV_CMD_VEHICLE_SPECIFIC_COMMAND:
                return handle_vehicle_command(cmd);
            default:
                // Delegate to parent for standard commands
                return AP_Mission::start_command(cmd);
        }
    }
    
private:
    bool handle_vehicle_command(const Mission_Command& cmd);
};
```

### Common Integration Points

1. **ArduCopter Integration:**
   - Enhanced payload commands for precision dropping
   - Gimbal stabilization for camera missions
   - Sprayer integration for agricultural operations

2. **ArduPlane Integration:**
   - Camera trigger distance for mapping missions
   - Servo control for payload bay doors
   - Parachute deployment for emergency recovery

3. **ArduRover Integration:**
   - Sprayer control for ground-based applications
   - Gripper control for sample collection
   - Servo control for mechanical operations

## Safety Considerations

### Command Execution Safety

- **Hardware Validation:** All hardware commands include null pointer checks for subsystem availability
- **Parameter Validation:** Command parameters validated against safe operating ranges
- **State Monitoring:** Command execution status reported through GCS messaging
- **Error Handling:** Failed commands return false to trigger mission error handling
- **Audit Trail:** All command executions logged with mission index for forensic analysis

### Critical Safety Commands

Commands with immediate safety implications:
- **Parachute Deployment:** Irreversible emergency action
- **Fence Disable:** Removes important safety boundaries
- **Engine Control:** Affects primary propulsion system
- **Servo/Relay:** May control flight-critical systems

### Best Practices

1. **Pre-Mission Validation:** Verify all required subsystems are available and configured
2. **Range Checking:** Validate all numerical parameters against hardware specifications
3. **Sequence Planning:** Consider command interaction effects in mission sequences
4. **Emergency Planning:** Include recovery commands for critical operations
5. **Testing:** Thoroughly test command sequences in simulation before field deployment

## Error Handling

### Command Failure Modes

- **Subsystem Unavailable:** Command handler returns false if required subsystem not compiled or initialized
- **Parameter Invalid:** Commands with out-of-range parameters rejected with false return
- **Hardware Failure:** Hardware-level failures detected and reported through subsystem status
- **Mission Context:** Some commands may be context-sensitive (e.g., arming state requirements)

### Recovery Mechanisms

- **Mission Continuation:** Failed non-critical commands allow mission to continue
- **Mission Abort:** Critical command failures may trigger mission abort procedures
- **Manual Override:** RC control maintains priority over mission commands
- **Failsafe Integration:** Command failures integrate with vehicle failsafe systems

## Integration Examples

### Example: Photography Mission

```cpp
// Mission sequence for automated photography
Mission_Command commands[] = {
    // Configure camera settings
    {id: MAV_CMD_DO_DIGICAM_CONFIGURE, content.digicam_configure: {
        shooting_mode: 1,        // Program Auto
        shutter_speed: 125,      // 1/125s
        aperture: 56,            // f/5.6
        ISO: 200,                // ISO 200
        exposure_type: 0,        // Auto exposure
        cmd_id: 1,               // Command ID
        engine_cutoff_time: 0.0  // No engine cutoff
    }},
    
    // Set trigger distance for survey
    {id: MAV_CMD_DO_SET_CAM_TRIGG_DIST, content.cam_trigg_dist: {
        meters: 50.0,            // Trigger every 50 meters
        trigger: 0               // No immediate trigger
    }},
    
    // Take single photo at waypoint
    {id: MAV_CMD_IMAGE_START_CAPTURE, content.image_start_capture: {
        instance: 0,             // All cameras
        interval_s: 0.0,         // Single shot
        total_num_images: 1,     // One image
        start_seq_number: 1      // Sequence start
    }}
};
```

### Example: Agricultural Spraying

```cpp
// Mission sequence for precision spraying
Mission_Command spray_commands[] = {
    // Enable sprayer at field entry
    {id: MAV_CMD_DO_SPRAYER, p1: 1},  // Enable sprayer
    
    // Configure spray rate via servo
    {id: MAV_CMD_DO_SET_SERVO, content.servo: {
        channel: 9,              // Spray valve servo
        pwm: 1500               // 50% flow rate
    }},
    
    // Monitor via auxiliary function
    {id: MAV_CMD_DO_AUX_FUNCTION, content.auxfunction: {
        function: RC_Channel::AUX_FUNC::SPRAYER,
        switchpos: RC_Channel::AuxSwitchPos::HIGH
    }},
    
    // Disable sprayer at field exit
    {id: MAV_CMD_DO_SPRAYER, p1: 0}   // Disable sprayer
};
```

## Reference Documentation

### Related APIs
- **AP_Camera API:** Camera control and configuration interfaces
- **AP_Gripper API:** Gripper mechanism control
- **AP_ServoRelayEvents API:** Hardware output control
- **AC_Sprayer API:** Agricultural spraying system control
- **AP_Scripting API:** Lua scripting integration
- **AP_Mount API:** Gimbal and mount control
- **AC_Fence API:** Geofence management

### MAVLink Command Reference
- **MAVLink Common Message Set:** Standard command definitions
- **ArduPilot MAVLink Extensions:** Custom command implementations
- **MAVLink Command Protocol:** Command acknowledgment and error handling

---

**Note:** This API documentation is based on ArduPilot source code analysis. Command availability and behavior may vary based on vehicle type, hardware configuration, and firmware compilation options. Always verify command support and test thoroughly before deployment in operational missions.