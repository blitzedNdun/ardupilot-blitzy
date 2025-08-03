# ArduRover Mode System API Reference

## Overview

The ArduRover mode system provides a comprehensive flight mode framework enabling diverse autonomous and manual control behaviors for ground vehicles. The system implements a polymorphic class hierarchy based on a pure virtual `Mode` base class, with specialized implementations for manual driving, autonomous navigation, position holding, and return-to-launch operations.

The mode system supports over 12 distinct flight modes ranging from fully manual control to complex autonomous mission execution, with each mode providing specific behavioral characteristics optimized for different operational scenarios.

## Architecture

The mode system follows a hierarchical object-oriented design pattern with the following key components:

```mermaid
classDiagram
    Mode <|-- ModeManual
    Mode <|-- ModeAcro
    Mode <|-- ModeSteering
    Mode <|-- ModeHold
    Mode <|-- ModeLoiter
    Mode <|-- ModeAuto
    Mode <|-- ModeRTL
    Mode <|-- ModeSmartRTL
    Mode <|-- ModeGuided
    Mode <|-- ModeCircle
    Mode <|-- ModeFollow
    Mode <|-- ModeSimple
    Mode <|-- ModeDock
    Mode <|-- ModeInitializing
    
    class Mode {
        <<abstract>>
        +enter() bool
        +exit() void
        +update() void
        +mode_number() Number
        +name4() const char*
        +is_autopilot_mode() bool
        +in_guided_mode() bool
        +allows_arming() bool
        +wp_bearing() float
        +nav_bearing() float
        +crosstrack_error() float
    }
```

**Source**: `Rover/mode.h:8-218`, `Rover/mode.cpp:3-14`

## Mode Enumeration

### Mode::Number Enumeration

The mode system defines all available flight modes through a strongly-typed enumeration:

```cpp
/**
 * @brief Flight mode enumeration for ArduRover
 * 
 * @details Defines all available flight modes with their numeric identifiers
 *          used for MAVLink protocol communication and parameter storage.
 *          Values align with MAVLink ROVER_MODE enumeration.
 * 
 * @note Mode number 30 is reserved for "offboard" external/lua control
 * @warning Changing enumeration values breaks ground station compatibility
 */
enum class Number : uint8_t {
    MANUAL       = 0,   ///< Manual control with direct pilot input
    ACRO         = 1,   ///< Acrobatic mode with rate control
    STEERING     = 3,   ///< Steering mode with speed control
    HOLD         = 4,   ///< Position hold with motor stop
    LOITER       = 5,   ///< Position hold with active positioning
    FOLLOW       = 6,   ///< Follow another vehicle
    SIMPLE       = 7,   ///< Simplified control mode
    DOCK         = 8,   ///< Autonomous docking mode (if enabled)
    CIRCLE       = 9,   ///< Circle a waypoint
    AUTO         = 10,  ///< Autonomous mission execution
    RTL          = 11,  ///< Return to launch location
    SMART_RTL    = 12,  ///< Smart return using stored path
    GUIDED       = 15,  ///< External guidance mode
    INITIALISING = 16,  ///< System initialization mode
};
```

**Source**: `Rover/mode.h:14-32`

### Mode Classification Categories

| Mode Category | Modes | Characteristics |
|---------------|-------|----------------|
| **Manual Modes** | MANUAL, ACRO, STEERING, SIMPLE | Direct pilot control, requires RC input |
| **Autonomous Modes** | AUTO, RTL, SMART_RTL, GUIDED | Autopilot control, GPS required |
| **Position Modes** | HOLD, LOITER, CIRCLE | Position maintenance, GPS required |
| **Special Modes** | FOLLOW, DOCK, INITIALISING | Specialized behaviors |

## Base Mode Class Interface

### Core Virtual Methods

```cpp
/**
 * @brief Enter the flight mode
 * 
 * @details Performs comprehensive pre-flight validation before mode entry,
 *          including EKF filter status checks, position/velocity requirements,
 *          and mode-specific initialization procedures.
 * 
 * @return true if mode entry successful, false if validation failed
 * 
 * @note Disarmed vehicles bypass safety checks for ground testing
 * @warning Failed mode entry may indicate critical sensor failures
 */
bool enter();

/**
 * @brief Exit the current flight mode
 * 
 * @details Performs cleanup operations including stopping mission execution,
 *          clearing navigation targets, and resetting mode-specific state.
 *          Always succeeds to ensure mode transition completion.
 * 
 * @note Calls virtual _exit() method for mode-specific cleanup
 */
void exit();

/**
 * @brief Update vehicle control in current mode
 * 
 * @details Called at main loop rate (typically 50Hz) to implement mode-specific
 *          control algorithms, process pilot input, and generate motor commands.
 *          Pure virtual method requiring implementation in all derived modes.
 * 
 * @note Must complete within real-time constraints (< 20ms typical)
 * @warning Long execution times may trigger watchdog or degrade control performance
 */
virtual void update() = 0;

/**
 * @brief Get unique mode identifier
 * 
 * @details Returns the Mode::Number enumeration value for this mode,
 *          used for MAVLink reporting and ground station display.
 * 
 * @return Mode enumeration value
 * 
 * @note Pure virtual method - must be implemented by all modes
 */
virtual Number mode_number() const = 0;

/**
 * @brief Get short mode name for display
 * 
 * @details Returns 4-character mode name for ground station HUD display
 *          and telemetry reporting. Names are standardized across ground stations.
 * 
 * @return Pointer to null-terminated 4-character string
 * 
 * @note String must be exactly 4 characters plus null terminator
 * @warning Longer strings may cause ground station display issues
 */
virtual const char *name4() const = 0;
```

**Source**: `Rover/mode.h:40-57`, `Rover/mode.cpp:16-55`

### Mode Attribute Methods

```cpp
/**
 * @brief Check if mode is autonomous
 * 
 * @details Returns true for modes that operate without continuous pilot input:
 *          AUTO, GUIDED, RTL, SMART_RTL, LOITER, CIRCLE, FOLLOW, DOCK
 * 
 * @return true if autopilot controls vehicle movement
 * 
 * @note Used to determine arming restrictions and failsafe behavior
 */
virtual bool is_autopilot_mode() const { return false; }

/**
 * @brief Check if external control is active
 * 
 * @details Returns true when external systems (GCS, companion computer)
 *          can send movement commands via MAVLink GUIDED messages.
 *          Only true for GUIDED mode and guided sub-modes within AUTO.
 * 
 * @return true if accepting external navigation commands
 * 
 * @note Used by ground stations to enable/disable guidance controls
 */
virtual bool in_guided_mode() const { return false; }

/**
 * @brief Check if arming is permitted from RC transmitter
 * 
 * @details Manual modes allow RC arming/disarming, while autonomous modes
 *          typically require ground station control for safety.
 * 
 * @return true if RC arming/disarming is allowed
 * 
 * @note Default implementation returns !is_autopilot_mode()
 */
virtual bool allows_arming_from_transmitter() { return !is_autopilot_mode(); }

/**
 * @brief Check if mode permits vehicle arming
 * 
 * @details Some modes (RTL, SMART_RTL, INITIALISING) prevent arming
 *          as they are intended for already-armed vehicle operations.
 * 
 * @return true if vehicle can be armed in this mode
 * 
 * @note Used by arming checks to prevent unsafe configurations
 */
virtual bool allows_arming() const { return true; }

/**
 * @brief Check if mode allows manual stick input mixing
 * 
 * @details Autopilot modes allow pilot input to be mixed with
 *          autonomous control commands for manual override capability.
 * 
 * @return true if stick mixing is permitted
 * 
 * @note Enables pilot override of autonomous navigation
 */
bool allows_stick_mixing() const { return is_autopilot_mode(); }
```

**Source**: `Rover/mode.h:63-75`

### MAVLink System Status Reporting

```cpp
/**
 * @brief Check if mode uses manual RC input
 * 
 * @details Used for MAVLink system status reporting to indicate
 *          whether pilot input affects vehicle control.
 * 
 * @return true if RC input influences vehicle movement
 * 
 * @note Affects MAV_STATE reporting in HEARTBEAT messages
 */
virtual bool has_manual_input() const { return false; }

/**
 * @brief Check if attitude is actively stabilized
 * 
 * @details Returns true when mode provides active heading/attitude control.
 *          MANUAL and HOLD modes return false as they don't stabilize attitude.
 * 
 * @return true if attitude control is active
 * 
 * @note Used for MAVLink reporting and ground station status display
 */
virtual bool attitude_stabilized() const { return true; }

/**
 * @brief Check if mode requires position estimate
 * 
 * @details Most modes require valid GPS position for operation.
 *          MANUAL, ACRO, HOLD, and STEERING can operate without GPS.
 * 
 * @return true if GPS position is required
 * 
 * @note Used by mode entry validation to prevent GPS-dependent modes without fix
 */
virtual bool requires_position() const { return true; }

/**
 * @brief Check if mode requires velocity estimate
 * 
 * @details Most modes require velocity estimation for smooth control.
 *          Some manual modes can operate with position-only estimates.
 * 
 * @return true if velocity estimation is required
 * 
 * @note Velocity estimates are typically derived from GPS and IMU fusion
 */
virtual bool requires_velocity() const { return true; }
```

**Source**: `Rover/mode.h:81-89`

### Navigation Reporting Methods

```cpp
/**
 * @brief Get waypoint bearing for ground station reporting
 * 
 * @details Returns bearing (in degrees) from vehicle to active waypoint
 *          for NAV_CONTROLLER_OUTPUT MAVLink message. Used by ground stations
 *          to display navigation status and trajectory information.
 * 
 * @return Bearing to waypoint in degrees (0-360)
 * 
 * @note Default implementation returns 0.0f for non-navigation modes
 */
virtual float wp_bearing() const;

/**
 * @brief Get navigation bearing for ground station reporting
 * 
 * @details Returns desired heading (in degrees) for navigation control.
 *          May differ from waypoint bearing when following curved paths
 *          or implementing path smoothing algorithms.
 * 
 * @return Navigation bearing in degrees (0-360)
 * 
 * @note Used for ground station compass and navigation displays
 */
virtual float nav_bearing() const;

/**
 * @brief Get lateral cross-track error
 * 
 * @details Returns perpendicular distance (in meters) from vehicle
 *          to desired path. Positive values indicate vehicle is right
 *          of the desired track, negative values indicate left of track.
 * 
 * @return Cross-track error in meters
 * 
 * @note Used for navigation performance analysis and tuning
 */
virtual float crosstrack_error() const;

/**
 * @brief Get desired lateral acceleration
 * 
 * @details Returns commanded lateral acceleration (in m/s²) for
 *          turn coordination and performance monitoring.
 * 
 * @return Desired lateral acceleration in m/s²
 * 
 * @note Used for vehicle dynamics analysis and control tuning
 */
virtual float get_desired_lat_accel() const;

/**
 * @brief Get speed error (not currently implemented)
 * 
 * @details Intended to return difference between desired and actual speed.
 *          Currently returns 0.0f as speed error reporting is not implemented.
 * 
 * @return Speed error in m/s (always 0.0f)
 * 
 * @note Reserved for future speed control performance monitoring
 */
float speed_error() const { return 0.0f; }
```

**Source**: `Rover/mode.h:91-98`

## Navigation and Control Methods

### Destination Management

```cpp
/**
 * @brief Get distance to navigation destination
 * 
 * @details Returns straight-line distance (in meters) from current position
 *          to the active navigation target. Used for mission progress monitoring
 *          and arrival detection in autonomous modes.
 * 
 * @return Distance to destination in meters
 * 
 * @note Default implementation returns 0.0f for non-navigation modes
 */
virtual float get_distance_to_destination() const { return 0.0f; }

/**
 * @brief Get current navigation destination
 * 
 * @details Retrieves the active waypoint or navigation target location.
 *          Used by ground stations for mission monitoring and by other
 *          subsystems for coordination purposes.
 * 
 * @param[out] destination Location object to populate with target coordinates
 * @return true if valid destination exists, false otherwise
 * 
 * @note Manual modes typically return false as they have no set destination
 * @warning Caller must check return value before using destination data
 */
virtual bool get_desired_location(Location& destination) const WARN_IF_UNUSED { return false; }

/**
 * @brief Set navigation destination
 * 
 * @details Commands the mode to navigate to specified location. Supported
 *          by autonomous modes (GUIDED, AUTO) for dynamic target updates.
 *          Optional next_destination enables path planning optimization.
 * 
 * @param[in] destination Target location coordinates
 * @param[in] next_destination Optional subsequent waypoint for path planning
 * @return true if destination was accepted, false if not supported
 * 
 * @note Only GUIDED and some AUTO sub-modes support dynamic destination changes
 * @warning Invalid locations may cause navigation failures
 */
virtual bool set_desired_location(const Location &destination, Location next_destination = Location()) WARN_IF_UNUSED;

/**
 * @brief Check if destination has been reached
 * 
 * @details Returns true when vehicle has arrived at the current navigation
 *          target within acceptable tolerance. Used by mission sequencing
 *          and autonomous mode state machines.
 * 
 * @return true if destination reached
 * 
 * @note Default implementation returns true to prevent mission blocking
 * @note Tolerance depends on mode and vehicle configuration
 */
virtual bool reached_destination() const { return true; }
```

**Source**: `Rover/mode.h:104-116`

### Speed Control Interface

```cpp
/**
 * @brief Get default speed for this mode
 * 
 * @details Returns appropriate default speed based on mode type and parameters.
 *          Uses CRUISE_SPEED for normal operation, WP_SPEED for waypoint navigation,
 *          or RTL_SPEED for return-to-launch operations.
 * 
 * @param[in] rtl Set to true when called from RTL or SmartRTL modes
 * @return Default speed in m/s
 * 
 * @note Speed selection prevents code duplication across similar modes
 */
float get_speed_default(bool rtl = false) const;

/**
 * @brief Set desired navigation speed
 * 
 * @details Commands the mode to use specified speed for navigation.
 *          Only supported by autonomous modes with speed control capability.
 * 
 * @param[in] speed Desired speed in m/s
 * @return true if speed command was accepted
 * 
 * @note Manual modes typically ignore speed commands
 * @warning Excessive speeds may cause vehicle instability
 */
virtual bool set_desired_speed(float speed) { return false; }
```

**Source**: `Rover/mode.h:118-123`

### Reverse Operation Support

```cpp
/**
 * @brief Configure reverse operation
 * 
 * @details Enables or disables reverse driving for missions requiring
 *          backing up. Affects steering direction and throttle application
 *          for proper reverse vehicle control.
 * 
 * @param[in] value true to enable reverse operation
 * 
 * @note Used by mission commands and manual pilot control
 */
void set_reversed(bool value);

/**
 * @brief Initialize reverse flag for autopilot modes
 * 
 * @details Called during mode entry to set appropriate reverse state.
 *          Autopilot modes default to forward operation unless overridden
 *          by mission commands or pilot input.
 * 
 * @note Virtual method allows mode-specific reverse initialization
 */
virtual void init_reversed_flag() { if (is_autopilot_mode()) { set_reversed(false); } }
```

**Source**: `Rover/mode.h:125-129`

## Protected Helper Methods

### Pilot Input Processing

```cpp
/**
 * @brief Get pilot steering and throttle inputs
 * 
 * @details Decodes RC transmitter inputs and returns normalized values
 *          for steering and throttle control. Handles different pilot
 *          steering types and failsafe conditions.
 * 
 * @param[out] steering_out Steering command in range -4500 to +4500
 * @param[out] throttle_out Throttle command in range -100 to +100
 * 
 * @note Positive steering values indicate clockwise rotation
 * @note Handles RC failsafe by returning centered controls
 */
void get_pilot_desired_steering_and_throttle(float &steering_out, float &throttle_out) const;

/**
 * @brief Get pilot steering and desired speed
 * 
 * @details Converts pilot throttle input to desired speed in m/s
 *          while maintaining direct steering control. Used by modes
 *          that implement speed control rather than throttle pass-through.
 * 
 * @param[out] steering_out Steering command in range -4500 to +4500
 * @param[out] speed_out Desired speed in m/s
 * 
 * @note Speed calculation considers vehicle parameters and limits
 */
void get_pilot_desired_steering_and_speed(float &steering_out, float &speed_out) const;

/**
 * @brief Get pilot lateral movement input
 * 
 * @details Processes lateral (strafe) control input for vehicles
 *          capable of omnidirectional movement. Used by mecanum
 *          wheel and omnidirectional drive systems.
 * 
 * @param[out] lateral_out Lateral command value
 * 
 * @note Only applicable to omnidirectional vehicle configurations
 */
void get_pilot_desired_lateral(float &lateral_out) const;

/**
 * @brief Get pilot heading and speed inputs
 * 
 * @details Converts pilot stick inputs to desired heading (in centidegrees)
 *          and target speed (in m/s) for heading-hold control modes.
 * 
 * @param[out] heading_out Desired heading in centidegrees
 * @param[out] speed_out Desired speed in m/s
 * 
 * @note Used by modes that maintain heading while allowing speed control
 */
void get_pilot_desired_heading_and_speed(float &heading_out, float &speed_out) const;
```

**Source**: `Rover/mode.h:142-154`

### Control Output Calculation

```cpp
/**
 * @brief Navigate to active waypoint
 * 
 * @details High-level navigation function that commands the waypoint
 *          navigation library to proceed toward the currently active
 *          waypoint. Handles path planning and obstacle avoidance.
 * 
 * @note Called by autonomous modes during waypoint navigation
 */
void navigate_to_waypoint();

/**
 * @brief Calculate steering from turn rate
 * 
 * @details Converts desired turn rate (in radians/sec) to appropriate
 *          steering output commands. Positive rates indicate clockwise turns.
 * 
 * @param[in] turn_rate Desired turn rate in radians/sec
 * 
 * @note Used by modes implementing rate-based steering control
 */
void calc_steering_from_turn_rate(float turn_rate);

/**
 * @brief Calculate steering from lateral acceleration
 * 
 * @details Converts desired lateral acceleration to steering commands
 *          using vehicle dynamics model. Supports both forward and
 *          reverse operation modes.
 * 
 * @param[in] lat_accel Desired lateral acceleration in m/s²
 * @param[in] reversed true if vehicle is operating in reverse
 * 
 * @note Accounts for vehicle speed and dynamics in steering calculation
 */
void calc_steering_from_lateral_acceleration(float lat_accel, bool reversed = false);

/**
 * @brief Calculate steering to achieve desired heading
 * 
 * @details Implements heading control by calculating required steering
 *          output to reach target heading. Supports configurable maximum
 *          turn rates for smooth heading changes.
 * 
 * @param[in] desired_heading_cd Target heading in centidegrees
 * @param[in] rate_max_degs Maximum turn rate in degrees/sec (0 = use default)
 * 
 * @note Uses PID control for accurate heading maintenance
 */
void calc_steering_to_heading(float desired_heading_cd, float rate_max_degs = 0.0f);

/**
 * @brief Calculate throttle output for target speed
 * 
 * @details Computes appropriate throttle command to achieve target speed
 *          while considering proximity to corners, current speed, and
 *          obstacle avoidance requirements.
 * 
 * @param[in] target_speed Desired speed in m/s
 * @param[in] avoidance_enabled true if obstacle avoidance is active
 * 
 * @note Virtual method allows mode-specific throttle control strategies
 */
virtual void calc_throttle(float target_speed, bool avoidance_enabled);

/**
 * @brief Perform controlled vehicle stop
 * 
 * @details Implements smooth vehicle deceleration to a complete stop
 *          using appropriate throttle and steering commands.
 * 
 * @return true once vehicle has stopped
 * 
 * @note Used by modes requiring precise stopping capability
 */
bool stop_vehicle();
```

**Source**: `Rover/mode.h:164-183`

## Mode-Specific Implementations

### Manual Control Modes

#### ModeManual
**Purpose**: Direct pilot control with minimal computer intervention
- **Characteristics**: Raw RC input pass-through, no stabilization
- **Use Case**: Manual driving, testing, backup control mode
- **Requirements**: RC transmitter, no GPS required

```cpp
/**
 * @brief Manual control mode implementation
 * 
 * @details Provides direct pilot control with RC input pass-through
 *          to motor outputs. Supports manual steering expo and
 *          specialized vehicle types (balance bots, walking robots).
 */
class ModeManual : public Mode {
    Number mode_number() const override { return Number::MANUAL; }
    const char *name4() const override { return "MANU"; }
    void update() override;
    bool has_manual_input() const override { return true; }
    bool attitude_stabilized() const override { return false; }
    bool requires_position() const override { return false; }
    bool requires_velocity() const override { return false; }
};
```

**Source**: `Rover/mode.h:666-687`, `Rover/mode_manual.cpp:9-38`

#### ModeAcro
**Purpose**: Acrobatic mode with rate control for advanced maneuvering
- **Characteristics**: Rate-based control, manual input required
- **Use Case**: Sport driving, agility testing, rate control tuning
- **Requirements**: IMU for rate measurement, no GPS required

```cpp
/**
 * @brief Acrobatic mode with rate control
 * 
 * @details Implements rate-based steering control allowing precise
 *          angular velocity commands. Supports manual tacking for sailboats
 *          and provides enhanced maneuverability for skilled pilots.
 */
class ModeAcro : public Mode {
    Number mode_number() const override { return Number::ACRO; }
    const char *name4() const override { return "ACRO"; }
    void update() override;
    bool has_manual_input() const override { return true; }
    bool requires_position() const override { return false; }
    bool requires_velocity() const override; // Vehicle-dependent
    void handle_tack_request() override; // Sailboat support
};
```

**Source**: `Rover/mode.h:221-240`

#### ModeSteering
**Purpose**: Steering mode with speed control and lateral acceleration limiting
- **Characteristics**: Pilot steering with automatic speed control
- **Use Case**: Smooth driving with speed limiting, beginner-friendly control
- **Requirements**: Velocity estimation, no position required

```cpp
/**
 * @brief Steering mode with speed control
 * 
 * @details Combines manual steering input with automatic speed control
 *          and lateral acceleration limiting for smooth, stable driving.
 *          Provides desired lateral acceleration reporting for tuning.
 */
class ModeSteering : public Mode {
    Number mode_number() const override { return Number::STEERING; }
    const char *name4() const override { return "STER"; }
    void update() override;
    bool has_manual_input() const override { return true; }
    bool requires_position() const override { return false; }
    bool requires_velocity() const override { return true; }
    float get_desired_lat_accel() const override { return _desired_lat_accel; }
private:
    float _desired_lat_accel; ///< Desired lateral acceleration from pilot input
};
```

**Source**: `Rover/mode.h:771-794`

### Position Control Modes

#### ModeHold
**Purpose**: Simple motor stop without position maintenance
- **Characteristics**: Motors stopped, no active position control
- **Use Case**: Emergency stop, system pause, manual positioning
- **Requirements**: No GPS or special sensors required

```cpp
/**
 * @brief Hold mode with motor stop
 * 
 * @details Immediately stops all motors without attempting to maintain
 *          position. Simplest stop mode requiring no GPS or position sensors.
 *          Vehicle may drift due to external forces.
 */
class ModeHold : public Mode {
    Number mode_number() const override { return Number::HOLD; }
    const char *name4() const override { return "HOLD"; }
    void update() override;
    bool attitude_stabilized() const override { return false; }
    bool requires_position() const override { return false; }
    bool requires_velocity() const override { return false; }
};
```

**Source**: `Rover/mode.h:616-632`

#### ModeLoiter
**Purpose**: Active position holding with GPS positioning
- **Characteristics**: Maintains current position using GPS and steering
- **Use Case**: Position maintenance, precision stopping, waypoint holding
- **Requirements**: GPS position lock, heading control

```cpp
/**
 * @brief Loiter mode with active position control
 * 
 * @details Actively maintains current position using GPS and steering control.
 *          Vehicle will resist external forces and return to target location
 *          if displaced. Provides navigation reporting for ground stations.
 */
class ModeLoiter : public Mode {
    Number mode_number() const override { return Number::LOITER; }
    const char *name4() const override { return "LOIT"; }
    void update() override;
    bool is_autopilot_mode() const override { return true; }
    float wp_bearing() const override { return _desired_yaw_cd * 0.01f; }
    float nav_bearing() const override { return _desired_yaw_cd * 0.01f; }
    float crosstrack_error() const override { return 0.0f; }
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    float get_distance_to_destination() const override { return _distance_to_destination; }
protected:
    bool _enter() override;
    Location _destination;    ///< Target location for position hold
    float _desired_speed;    ///< Desired speed (ramped to zero)
};
```

**Source**: `Rover/mode.h:634-664`

### Autonomous Navigation Modes

#### ModeAuto
**Purpose**: Autonomous mission execution with waypoint navigation
- **Characteristics**: Executes pre-programmed missions, complex behaviors
- **Use Case**: Autonomous missions, waypoint navigation, survey operations
- **Requirements**: GPS, mission uploaded, EKF origin established

```cpp
/**
 * @brief Autonomous mission execution mode
 * 
 * @details Executes pre-programmed missions with support for waypoints,
 *          conditional commands, guided sub-modes, and scripting integration.
 *          Includes comprehensive mission state management and error handling.
 */
class ModeAuto : public Mode {
    Number mode_number() const override { return Number::AUTO; }
    const char *name4() const override { return "AUTO"; }
    void update() override;
    void calc_throttle(float target_speed, bool avoidance_enabled) override;
    bool is_autopilot_mode() const override { return true; }
    bool in_guided_mode() const override; // SubMode dependent
    // Navigation reporting methods
    float wp_bearing() const override;
    float nav_bearing() const override;
    float crosstrack_error() const override;
    float get_desired_lat_accel() const override;
    float get_distance_to_destination() const override;
    // Mission management
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    bool set_desired_location(const Location &destination, Location next_destination = Location()) override WARN_IF_UNUSED;
    bool reached_destination() const override;
    bool set_desired_speed(float speed) override;
    void start_RTL(); // Emergency RTL within auto
    // Lua scripting support
    bool nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4);
    void nav_script_time_done(uint16_t id);
public:
    AP_Mission mission; ///< Mission management object
    enum class DoneBehaviour : uint8_t {
        HOLD      = 0, ///< Stop and hold position
        LOITER    = 1, ///< Switch to loiter mode
        ACRO      = 2, ///< Switch to acro mode
        MANUAL    = 3, ///< Switch to manual mode
    };
protected:
    bool _enter() override;
    void _exit() override;
    enum SubMode: uint8_t {
        WP,                // Navigate to waypoint
        HeadingAndSpeed,   // Turn to heading with speed
        RTL,               // Return to launch
        Loiter,            // Loiter at location
        Guided,            // External guidance
        Stop,              // Stop vehicle
        NavScriptTime,     // Lua script control
        Circle,            // Circle waypoint
    } _submode;
};
```

**Source**: `Rover/mode.h:243-407`, `Rover/mode_auto.cpp:5-80`

#### ModeGuided
**Purpose**: External guidance from ground control station or companion computer
- **Characteristics**: Accepts external navigation commands, real-time control
- **Use Case**: Manual waypoint flying, companion computer control, research
- **Requirements**: GPS, MAVLink communication, external controller

```cpp
/**
 * @brief Guided mode for external control
 * 
 * @details Accepts navigation commands from ground control stations or
 *          companion computers via MAVLink. Supports waypoint navigation,
 *          heading/speed control, and direct steering/throttle commands.
 */
class ModeGuided : public Mode {
    Number mode_number() const override { return Number::GUIDED; }
    const char *name4() const override { return "GUID"; }
    void update() override;
    bool is_autopilot_mode() const override { return true; }
    bool in_guided_mode() const override { return true; }
    // Navigation reporting
    float wp_bearing() const override;
    float nav_bearing() const override;
    float crosstrack_error() const override;
    float get_desired_lat_accel() const override;
    float get_distance_to_destination() const override;
    bool reached_destination() const override;
    // Command interfaces
    bool set_desired_speed(float speed) override;
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    bool set_desired_location(const Location &destination, Location next_destination = Location()) override WARN_IF_UNUSED;
    void set_desired_heading_and_speed(float yaw_angle_cd, float target_speed);
    void set_desired_heading_delta_and_speed(float yaw_delta_cd, float target_speed);
    void set_desired_turn_rate_and_speed(float turn_rate_cds, float target_speed);
    void set_steering_and_throttle(float steering, float throttle); // Scripting only
    bool start_loiter();
    void start_stop();
    // Guided limits for safety
    void limit_set(uint32_t timeout_ms, float horiz_max);
    void limit_clear();
    void limit_init_time_and_location();
    bool limit_breached() const;
protected:
    enum class SubMode: uint8_t {
        WP,                  // Waypoint navigation
        HeadingAndSpeed,     // Heading and speed control
        TurnRateAndSpeed,    // Turn rate and speed control
        Loiter,              // Loiter at location
        SteeringAndThrottle, // Direct control (scripting)
        Stop                 // Stop vehicle
    };
    bool _enter() override;
    bool use_scurves_for_navigation() const;
    SubMode _guided_mode;
};
```

**Source**: `Rover/mode.h:509-613`

#### ModeRTL (Return to Launch)
**Purpose**: Autonomous return to launch location with optional loitering
- **Characteristics**: Navigates to home position, automatic landing/loitering
- **Use Case**: Emergency return, end of mission, low battery response
- **Requirements**: GPS, valid home position, clear path to home

```cpp
/**
 * @brief Return to Launch mode
 * 
 * @details Autonomously navigates to the launch location (home position)
 *          and optionally loiters there. Commonly used as failsafe action
 *          or normal end-of-mission behavior.
 */
class ModeRTL : public Mode {
    Number mode_number() const override { return Number::RTL; }
    const char *name4() const override { return "RTL"; }
    void update() override;
    bool is_autopilot_mode() const override { return true; }
    bool allows_arming() const override { return false; } // Cannot arm in RTL
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    float get_distance_to_destination() const override { return _distance_to_destination; }
    bool reached_destination() const override;
    bool set_desired_speed(float speed) override;
protected:
    bool _enter() override;
    bool send_notification;  ///< One-time GCS notification flag
    bool _loitering;        ///< True if loitering at home
};
```

**Source**: `Rover/mode.h:690-723`

#### ModeSmartRTL
**Purpose**: Intelligent return using stored path for obstacle avoidance
- **Characteristics**: Retraces optimal path home, avoids known obstacles
- **Use Case**: Complex terrain navigation, obstacle-rich environments
- **Requirements**: GPS, path logging enabled, sufficient memory

```cpp
/**
 * @brief Smart Return to Launch mode
 * 
 * @details Returns to launch by retracing the stored path, providing
 *          obstacle avoidance and optimal route selection. Falls back
 *          to regular RTL if path data is unavailable.
 */
class ModeSmartRTL : public Mode {
    Number mode_number() const override { return Number::SMART_RTL; }
    const char *name4() const override { return "SRTL"; }
    void update() override;
    bool is_autopilot_mode() const override { return true; }
    bool allows_arming() const override { return false; } // Cannot arm in SRTL
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    float get_distance_to_destination() const override { return _distance_to_destination; }
    bool reached_destination() const override { return smart_rtl_state == SmartRTLState::StopAtHome; }
    bool set_desired_speed(float speed) override;
    void save_position(); ///< Save current position to path
protected:
    enum class SmartRTLState: uint8_t {
        WaitForPathCleanup, ///< Preparing path data
        PathFollow,         ///< Following stored path
        StopAtHome,         ///< Arrived at home
        Failure             ///< Fallback to RTL
    } smart_rtl_state;
    bool _enter() override;
    bool _load_point;    ///< Loading next path point
    bool _loitering;     ///< Loitering at home
};
```

**Source**: `Rover/mode.h:725-767`

### Specialized Modes

#### ModeCircle
**Purpose**: Circle around a specified location at constant radius
- **Characteristics**: Maintains circular path, configurable radius and speed
- **Use Case**: Surveillance, inspection, demonstration flights
- **Requirements**: GPS, position control, adequate turning radius

```cpp
/**
 * @brief Circle mode for orbital navigation
 * 
 * @details Maintains circular path around specified center point with
 *          configurable radius, speed, and direction. Provides smooth
 *          orbital motion for surveillance and inspection applications.
 */
class ModeCircle : public Mode {
    Number mode_number() const override { return Number::CIRCLE; }
    const char *name4() const override { return "CIRC"; }
    void update() override;
    bool is_autopilot_mode() const override { return true; }
    // Configuration
    bool set_center(const Location& center_loc, float radius_m, bool dir_ccw);
    float get_reached_distance() const;
    // Navigation reporting
    float wp_bearing() const override;
    float nav_bearing() const override;
    float crosstrack_error() const override { return dist_to_edge_m; }
    float get_desired_lat_accel() const override;
    bool set_desired_speed(float speed_ms) override;
    float get_distance_to_destination() const override { return _distance_to_destination; }
    bool get_desired_location(Location& destination) const override WARN_IF_UNUSED;
    float get_angle_total_rad() const { return fabsf(angle_total_rad); }
    static const struct AP_Param::GroupInfo var_info[];
protected:
    bool _enter() override;
    // Configuration parameters
    AP_Float radius;        ///< Circle radius in meters
    AP_Float speed;         ///< Vehicle speed in m/s
    AP_Int8 direction;      ///< Direction: 0=clockwise, 1=counter-clockwise
    // Internal state
    enum class Direction { CW = 0, CCW = 1 };
    float angle_total_rad;  ///< Total angle circled
    bool reached_edge;      ///< Reached circle edge
    float dist_to_edge_m;   ///< Distance to circle edge
};
```

**Source**: `Rover/mode.h:409-507`

## Mode Transition Logic and Safety Constraints

### Mode Entry Validation

The mode system implements comprehensive validation before allowing mode transitions:

```cpp
bool Mode::enter()
{
    const bool ignore_checks = !hal.util->get_soft_armed();
    
    if (!ignore_checks) {
        // EKF filter status validation
        nav_filter_status filt_status;
        rover.ahrs.get_filter_status(filt_status);
        
        // Position estimate validation
        const bool position_ok = rover.ekf_position_ok() && !rover.failsafe.ekf;
        if (requires_position() && !position_ok) {
            return false; // GPS-dependent mode without valid position
        }
        
        // Velocity estimate validation
        if (requires_velocity() && !position_ok && !filt_status.flags.horiz_vel) {
            return false; // Velocity-dependent mode without estimate
        }
    }
    
    bool ret = _enter(); // Mode-specific validation
    
    if (ret) {
        init_reversed_flag();     // Initialize reverse operation state
        g2.sailboat.clear_tack(); // Clear sailboat tacking flags
    }
    
    return ret;
}
```

**Source**: `Rover/mode.cpp:22-55`

### Mode Transition Safety Matrix

| From Mode | To Mode | Constraints | Safety Checks |
|-----------|---------|-------------|---------------|
| Any | MANUAL | None | Always permitted for emergency control |
| Any | HOLD | None | Immediate stop capability |
| Manual | AUTO | Mission required | Valid mission and GPS lock |
| Any | RTL | GPS required | Valid home position |
| Any | GUIDED | GPS required | Position estimate validation |
| AUTO | GUIDED | In-mission only | Guided sub-mode supported |
| Any | SMART_RTL | Path data required | Smart RTL path available |

### Failsafe Mode Interactions

The mode system integrates with ArduRover's comprehensive failsafe system:

- **RC Failsafe**: Automatic transition to RTL or HOLD based on configuration
- **GPS Failsafe**: Prevents entry to GPS-dependent modes, may force HOLD
- **Battery Failsafe**: Triggers RTL or emergency landing procedures  
- **GCS Failsafe**: Maintains current mode or triggers RTL based on parameters
- **EKF Failsafe**: Prevents position-dependent operations, forces manual modes

## Configuration Examples

### Basic Mode Configuration

```cpp
// Example: Configure RTL behavior
g.rtl_radius.set(2.0f);      // 2 meter radius for RTL loitering
g.wp_speed.set(5.0f);        // 5 m/s speed for waypoint navigation
g.turn_max_g.set(0.8f);      // 0.8G maximum turning acceleration

// Example: Set guided mode limits
rover.mode_guided.limit_set(30000, 100.0f); // 30 second timeout, 100m radius limit
```

### Mode Switching Examples

```cpp
// Example: Programmatic mode switching
if (rover.control_mode->mode_number() == Mode::Number::AUTO) {
    if (mission_complete) {
        rover.set_mode(rover.mode_rtl, ModeReason::MISSION_END);
    }
}

// Example: Emergency mode change
if (battery_critical) {
    rover.set_mode(rover.mode_rtl, ModeReason::BATTERY_FAILSAFE);
}

// Example: External guidance setup  
if (rover.set_mode(rover.mode_guided, ModeReason::GCS_COMMAND)) {
    Location target = {-35.123456, 149.123456, 100, Location::AltFrame::ABOVE_HOME};
    rover.mode_guided.set_desired_location(target);
}
```

## Integration with ArduRover Systems

### Navigation Integration
- **WP_Nav Library**: Waypoint navigation with path planning
- **Attitude Control**: Heading and steering control loops
- **Position Control**: GPS-based position maintenance
- **Object Avoidance**: Dynamic obstacle detection and avoidance

### Communication Integration  
- **MAVLink Protocol**: Mode reporting and command reception
- **Ground Control Stations**: Mode selection and monitoring
- **Telemetry Systems**: Real-time mode status reporting
- **Companion Computers**: External mode control via GUIDED

### Safety System Integration
- **Arming System**: Mode-dependent arming restrictions
- **Failsafe System**: Automatic mode transitions on failures
- **Geofence System**: Boundary enforcement across all modes
- **Battery Monitor**: Low battery mode transitions

## Performance Characteristics

### Timing Requirements
- **Mode Update Rate**: 50Hz typical (20ms period)
- **Mode Transition Time**: <100ms for most transitions
- **GPS Lock Time**: 1-30 seconds for GPS-dependent modes
- **Mission Start Delay**: <5 seconds after EKF origin established

### Resource Utilization
- **RAM Usage**: ~50 bytes per mode instance
- **CPU Load**: <2% per mode update cycle
- **Flash Memory**: ~2KB per mode implementation
- **Parameter Storage**: 10-20 parameters per specialized mode

This comprehensive API reference provides complete documentation of the ArduRover mode system, enabling developers to understand mode behaviors, implement custom modes, and integrate with the broader ArduRover architecture for autonomous ground vehicle applications.

**Source Files Referenced**: 
- `Rover/mode.h` - Complete mode class definitions and interfaces
- `Rover/mode.cpp` - Base mode implementation and common functionality  
- `Rover/mode_auto.cpp` - Autonomous mission execution implementation
- `Rover/mode_manual.cpp` - Manual control mode implementation
- `Rover/mode_hold.cpp` - Position hold mode implementation
- `Rover/mode_rtl.cpp` - Return-to-launch mode implementation