# ArduPilot Rover Flight Modes

## Overview

ArduPilot Rover supports 12 distinct flight modes plus specialized configurations for balance bots and sailboats. Each mode provides different levels of autonomy and control, from direct manual control to fully autonomous mission execution. The flight mode system is implemented through a polymorphic architecture with a base `Mode` class and specialized implementations for each mode type.

**Source References:**
- Base mode implementation: `Rover/mode.cpp`, `Rover/mode.h`
- Individual mode implementations: `Rover/mode_*.cpp`
- Specialized vehicle support: `Rover/balance_bot.cpp`, `Rover/sailboat.cpp`

## Architecture

The flight mode architecture follows an object-oriented design pattern with inheritance and polymorphism to enable consistent behavior across different control modes while allowing mode-specific implementations.

```mermaid
classDiagram
    class Mode {
        +update()
        +enter()
        +exit()
        +calc_throttle()
        +calc_steering()
        +navigate_to_waypoint()
        +stop_vehicle()
        #_desired_speed
        #_desired_lat_accel
    }
    
    class ModeManual {
        +update()
        +_exit()
        -pilot_desired_steering
        -pilot_desired_throttle
    }
    
    class ModeAcro {
        +update()
        +requires_velocity()
        +handle_tack_request()
        -target_turn_rate
    }
    
    class ModeSteering {
        +update()
        -max_g_force
        -desired_lat_accel
    }
    
    class ModeAuto {
        +_enter()
        +_exit()
        +update()
        +calc_throttle()
        -SubMode _submode
        -waiting_to_start
    }
    
    class ModeGuided {
        +_enter()
        +update()
        +set_desired_location()
        +set_desired_heading_and_speed()
        -SubMode _guided_mode
    }
    
    class ModeRTL {
        +_enter()
        +update()
        -send_notification
        -_loitering
    }
    
    class ModeHold {
        +update()
    }
    
    Mode <|-- ModeManual
    Mode <|-- ModeAcro
    Mode <|-- ModeSteering
    Mode <|-- ModeAuto
    Mode <|-- ModeGuided
    Mode <|-- ModeRTL
    Mode <|-- ModeHold
    Mode <|-- ModeLoiter
    Mode <|-- ModeCircle
    Mode <|-- ModeFollow
    Mode <|-- ModeDock
    Mode <|-- ModeSmartRTL
```

### Mode State Management

The flight mode system integrates with ArduPilot's overall state management and provides seamless transitions between different control paradigms:

```mermaid
stateDiagram-v2
    [*] --> MANUAL: Vehicle Armed
    
    MANUAL --> ACRO: Rate Control Request
    MANUAL --> STEERING: Speed Control Request
    MANUAL --> AUTO: Mission Start
    MANUAL --> GUIDED: External Control
    MANUAL --> HOLD: Stop Request
    
    ACRO --> MANUAL: Direct Control Request
    ACRO --> STEERING: Speed Control
    ACRO --> HOLD: Stop Request
    
    STEERING --> MANUAL: Direct Control
    STEERING --> ACRO: Rate Control
    STEERING --> AUTO: Mission Start
    STEERING --> HOLD: Stop Request
    
    AUTO --> RTL: Mission Complete/Emergency
    AUTO --> HOLD: Mission Pause
    AUTO --> GUIDED: External Override
    AUTO --> MANUAL: Pilot Override
    
    GUIDED --> AUTO: Resume Mission
    GUIDED --> RTL: Return Request
    GUIDED --> HOLD: Stop Request
    GUIDED --> MANUAL: Pilot Override
    
    RTL --> HOLD: Destination Reached
    RTL --> LOITER: Boat at Home
    RTL --> MANUAL: Pilot Override
    
    HOLD --> MANUAL: Resume Control
    HOLD --> AUTO: Resume Mission
    HOLD --> RTL: Return Request
    
    LOITER --> HOLD: Stop Loitering
    LOITER --> MANUAL: Pilot Override
    LOITER --> RTL: Return Request
    
    state AUTO {
        [*] --> WP: Waypoint Navigation
        [*] --> HeadingAndSpeed: Direct Control
        [*] --> RTL: Return to Launch
        [*] --> Loiter: Position Hold
        [*] --> Guided: External Control
        [*] --> Stop: Vehicle Stop
        [*] --> NavScriptTime: Script Control
        [*] --> Circle: Circular Motion
        
        WP --> HeadingAndSpeed: Command Change
        HeadingAndSpeed --> WP: Navigation Resume
        RTL --> Stop: Home Reached
        Loiter --> WP: Continue Mission
    }
```

## Key Components

### 1. MANUAL Mode

**Purpose:** Direct pilot control through RC transmitter inputs with minimal flight controller intervention.

**Implementation:** `Rover/mode_manual.cpp`

**Key Features:**
- Direct RC input translation to motor outputs
- Manual steering exponential curve application
- Balance bot pitch control integration
- Walking robot support (roll, pitch, walking height)
- Sailboat sail control
- Optional speed scaling for steering sensitivity

**Source Analysis:**
```cpp
// Source: Rover/mode_manual.cpp:11-16
void ModeManual::update()
{
    float desired_steering, desired_throttle, desired_lateral;
    get_pilot_desired_steering_and_throttle(desired_steering, desired_throttle);
    get_pilot_desired_lateral(desired_lateral);
    
    // apply manual steering expo
    desired_steering = 4500.0 * input_expo(desired_steering / 4500, g2.manual_steering_expo);
```

**Behavior Characteristics:**
- **Control Input:** RC transmitter stick positions directly control vehicle
- **Steering Range:** ±4500 (±100% deflection) with exponential curve support
- **Throttle Control:** Direct throttle mapping or balance bot pitch control
- **Exit Behavior:** Clears lateral motor commands on mode exit

### 2. ACRO Mode

**Purpose:** Rate-controlled flight mode providing precise angular velocity control for advanced maneuvering.

**Implementation:** `Rover/mode_acro.cpp`

**Key Features:**
- Turn rate control instead of direct steering
- Configurable maximum turn rate (`ACRO_TURN_RATE` parameter)
- Speed-based control when velocity feedback available
- Sailboat tacking support with manual initiation
- Balance bot compatibility

**Source Analysis:**
```cpp
// Source: Rover/mode_acro.cpp:43-49
// convert pilot steering input to desired turn rate in radians/sec
const float target_turn_rate = (desired_steering / 4500.0f) * radians(g2.acro_turn_rate);

// run steering turn rate controller and throttle controller
steering_out = attitude_control.get_steering_out_rate(target_turn_rate,
                                                      g2.motors.limit.steer_left,
                                                      g2.motors.limit.steer_right,
                                                      rover.G_Dt);
```

**Behavior Characteristics:**
- **Control Authority:** Angular rate control up to configured maximum (default ~180°/sec)
- **Speed Integration:** Uses vehicle velocity when available for enhanced control
- **Sailboat Integration:** Supports manual tacking requests via `handle_tack_request()`
- **Vehicle Compatibility:** Requires velocity feedback for non-skid-steering vehicles

### 3. STEERING Mode

**Purpose:** Combined speed and lateral acceleration control providing smooth, car-like driving characteristics.

**Implementation:** `Rover/mode_steering.cpp`

**Key Features:**
- Lateral acceleration-based steering control
- Speed-dependent maximum G-force calculation
- Pivot turn support for skid-steering vehicles
- Forward/reverse operation support
- Turn radius limiting based on vehicle configuration

**Source Analysis:**
```cpp
// Source: Rover/mode_steering.cpp:34-49
// In steering mode we control lateral acceleration directly.
// For regular steering vehicles we use the maximum lateral acceleration
//  at full steering lock for this speed: V^2/R where R is the radius of turn.
float max_g_force = speed * speed / MAX(g2.turn_radius, 0.1f);
max_g_force = constrain_float(max_g_force, 0.1f, attitude_control.get_turn_lat_accel_max());

// convert pilot steering input to desired lateral acceleration
_desired_lat_accel = max_g_force * (desired_steering / 4500.0f);
```

**Behavior Characteristics:**
- **Lateral Control:** Physics-based lateral acceleration limiting
- **Turn Radius:** Configurable minimum turn radius for vehicle dynamics
- **Pivot Capability:** Zero-speed pivot turns for skid-steering configurations
- **Speed Integration:** G-force limits scale with vehicle velocity

### 4. AUTO Mode

**Purpose:** Fully autonomous mission execution with support for complex waypoint navigation, conditional logic, and specialized mission commands.

**Implementation:** `Rover/mode_auto.cpp`

AUTO mode represents the most complex flight mode, implementing a state machine with multiple submodes to handle different mission command types and operational requirements.

#### AUTO Mode Submodes

```mermaid
stateDiagram-v2
    [*] --> Stop: Mode Entry
    
    Stop --> WP: Mission Start
    Stop --> HeadingAndSpeed: DO_CHANGE_SPEED Command
    
    WP --> Stop: Mission Complete
    WP --> HeadingAndSpeed: Speed/Heading Command
    WP --> RTL: RTL Command
    WP --> Loiter: Loiter Command
    WP --> Guided: Guided Command
    WP --> Circle: Circle Command
    
    HeadingAndSpeed --> WP: Waypoint Command
    HeadingAndSpeed --> Stop: Target Reached
    HeadingAndSpeed --> Loiter: Boat at Target
    
    RTL --> Stop: Home Reached
    RTL --> WP: Mission Resume
    
    Loiter --> WP: Continue Mission
    Loiter --> Stop: Mission End
    
    Guided --> WP: Resume Mission
    Guided --> Stop: Mission End
    
    Circle --> WP: Circle Complete
    Circle --> Stop: Mission End
    
    NavScriptTime --> WP: Script Complete
    NavScriptTime --> Stop: Timeout
```

**Source Analysis:**
```cpp
// Source: Rover/mode_auto.cpp:82-96
switch (_submode) {
    case SubMode::WP:
    {
        // boats loiter once the waypoint is reached
        bool keep_navigating = true;
        if (rover.is_boat() && g2.wp_nav.reached_destination() && !g2.wp_nav.is_fast_waypoint()) {
            keep_navigating = !start_loiter();
        }
        
        // update navigation controller
        if (keep_navigating) {
            navigate_to_waypoint();
        }
        break;
    }
```

**Mission Integration:**
- **Mission Library:** Uses `AP_Mission` for command storage and execution
- **Waypoint Navigation:** Integrates with `AC_WPNav` for path planning
- **Command Support:** Supports all standard MAVLink mission commands
- **Dynamic Updates:** Handles mission changes during flight execution

**Entry Conditions:**
```cpp
// Source: Rover/mode_auto.cpp:6-11
bool ModeAuto::_enter()
{
    // fail to enter auto if no mission commands
    if (!mission.present()) {
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "No Mission. Can't set AUTO.");
        return false;
    }
```

### 5. GUIDED Mode

**Purpose:** External computer control mode enabling companion computers, ground control stations, or mission planners to provide real-time navigation commands.

**Implementation:** `Rover/mode_guided.cpp`

**Key Features:**
- Real-time waypoint updates via MAVLink
- Heading and speed command support
- Timeout protection for lost communication
- Seamless integration with AUTO mode
- Mission item reached notifications

**Source Analysis:**
```cpp
// Source: Rover/mode_guided.cpp:52-65
case SubMode::HeadingAndSpeed:
{
    // stop vehicle if target not updated within 3 seconds
    if (have_attitude_target && (millis() - _des_att_time_ms) > 3000) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "target not received last 3secs, stopping");
        have_attitude_target = false;
    }
    if (have_attitude_target) {
        // run steering and throttle controllers
```

**Behavior Characteristics:**
- **External Control:** Accepts commands from MAVLink-enabled systems
- **Safety Timeout:** 3-second communication timeout with automatic stop
- **Boat Integration:** Uses loiter behavior when destination reached
- **Notification System:** Reports mission item completion to ground control

### 6. RTL (Return to Launch) Mode

**Purpose:** Autonomous return to launch location or closest rally point with safe landing/stopping behavior.

**Implementation:** `Rover/mode_rtl.cpp`

**Key Features:**
- Automatic home/rally point selection
- Obstacle avoidance integration
- Vehicle-specific stopping behavior
- Configurable RTL speed
- Rally point support (if enabled)

**Source Analysis:**
```cpp
// Source: Rover/mode_rtl.cpp:10-23
// set target to the closest rally point or home
#if HAL_RALLY_ENABLED
if (!g2.wp_nav.set_desired_location(g2.rally.calc_best_rally_or_home_location(rover.current_loc, ahrs.get_home().alt))) {
    return false;
}
#else
// set destination
if (!g2.wp_nav.set_desired_location(ahrs.get_home())) {
    return false;
}
#endif
```

**Behavior Characteristics:**
- **Destination Logic:** Closest rally point or home position
- **Vehicle Differentiation:** Rovers stop, boats loiter at destination
- **Speed Control:** Configurable RTL speed parameter
- **Safety Checks:** Requires valid home position to enter mode

### 7. SMART_RTL Mode

**Purpose:** Intelligent return to launch using stored breadcrumb path for optimal route selection.

**Implementation:** `Rover/mode_smart_rtl.cpp`

**Key Features:**
- Breadcrumb path recording during navigation
- Optimal path selection for return
- Fallback to standard RTL if path unavailable
- Memory-efficient path storage
- Obstacle avoidance along recorded path

### 8. HOLD Mode

**Purpose:** Immediate vehicle stop with position maintenance.

**Implementation:** `Rover/mode_hold.cpp`

**Source Analysis:**
```cpp
// Source: Rover/mode_hold.cpp:3-18
void ModeHold::update()
{
    float throttle = 0.0f;
    
    // if vehicle is balance bot, calculate actual throttle required for balancing
    if (rover.is_balancebot()) {
        rover.balancebot_pitch_control(throttle);
    }
    
    // relax mainsail
    g2.sailboat.relax_sails();
    
    // hold position - stop motors and center steering
    g2.motors.set_throttle(throttle);
    g2.motors.set_steering(0.0f);
}
```

**Behavior Characteristics:**
- **Motor Control:** Zero throttle (except balance bots)
- **Steering:** Centered steering position
- **Balance Bot Support:** Active pitch control for stability
- **Sailboat Integration:** Relaxes sails to reduce wind force

### 9. LOITER Mode

**Purpose:** Maintain position in a circular pattern around a specified location.

**Implementation:** `Rover/mode_loiter.cpp`

**Key Features:**
- Circular navigation pattern
- Configurable loiter radius
- Direction control (clockwise/counterclockwise)
- Integration with AUTO and GUIDED modes
- Boat-optimized behavior

### 10. CIRCLE Mode

**Purpose:** Drive in continuous circles with configurable radius and rate.

**Implementation:** `Rover/mode_circle.cpp`

**Key Features:**
- Continuous circular motion
- Configurable circle radius and rate
- Center point definition
- Integration with mission commands
- Precision circle following

### 11. FOLLOW Mode

**Purpose:** Follow another vehicle or moving target using position updates.

**Implementation:** `Rover/mode_follow.cpp`

**Key Features:**
- Real-time target tracking
- Configurable follow distance
- Lead vehicle position estimation
- Obstacle avoidance integration
- Communication timeout handling

### 12. DOCK Mode

**Purpose:** Precision docking operations for autonomous charging or payload operations.

**Implementation:** `Rover/mode_dock.cpp`

**Key Features:**
- Precision approach control
- Sensor integration for docking guidance
- Multi-stage docking sequence
- Safety abort mechanisms
- Configurable approach parameters

## Specialized Vehicle Configurations

### Balance Bot Configuration

ArduPilot Rover supports balance bots (two-wheeled self-balancing vehicles) through specialized pitch control algorithms integrated across all flight modes.

**Implementation:** `Rover/balance_bot.cpp`

```cpp
// Source: Rover/balance_bot.cpp:5-12
void Rover::balancebot_pitch_control(float &throttle)
{
    // calculate desired pitch angle
    const float demanded_pitch = radians(-throttle * 0.01f * g2.bal_pitch_max) + radians(g2.bal_pitch_trim);
    
    // calculate required throttle using PID controller
    throttle = g2.attitude_control.get_throttle_out_from_pitch(demanded_pitch, radians(g2.bal_pitch_max), g2.motors.limit.throttle_lower || g2.motors.limit.throttle_upper, G_Dt) * 100.0f;
}
```

**Balance Bot Flight Mode Integration:**

```mermaid
flowchart TD
    A[Flight Mode Update] --> B{Is Balance Bot?}
    B -->|No| C[Standard Throttle Control]
    B -->|Yes| D[Calculate Desired Pitch]
    D --> E[PID Pitch Controller]
    E --> F[Throttle Output for Balance]
    F --> G[Motor Command]
    C --> G
    
    H[Pilot Throttle Input] --> I[Map to Pitch Angle]
    I --> J[Add Pitch Trim]
    J --> K[Constrain to Max Pitch]
    K --> D
```

**Key Parameters:**
- `BAL_PITCH_MAX`: Maximum pitch angle for balance control
- `BAL_PITCH_TRIM`: Pitch trim for level balance
- `FRAME_CLASS`: Must be set to FRAME_BALANCEBOT (4)

**Mode-Specific Behavior:**
- **MANUAL/ACRO/STEERING:** Pilot throttle input maps to desired pitch angle
- **AUTO/GUIDED:** Navigation speed commands map to pitch angle
- **HOLD:** Active pitch control maintains vertical balance
- **RTL:** Balance maintained during return to launch

### Sailboat Configuration

ArduPilot Rover includes comprehensive sailboat support with automatic sail trimming, tacking behavior, and wind-aware navigation.

**Implementation:** `Rover/sailboat.cpp`

**Key Sailboat Features:**
- Automatic sail angle calculation based on apparent wind
- Tacking behavior for upwind navigation
- No-go zone implementation
- Heel angle limiting
- Wind-based speed control

**Sailboat Parameters:**
```cpp
// Source: Rover/sailboat.cpp:34-49
// @Param: ANGLE_MIN
// @DisplayName: Sail min angle
// @Description: Mainsheet tight, angle between centerline and boom
// @Units: deg
// @Range: 0 90
AP_GROUPINFO("ANGLE_MIN", 2, Sailboat, sail_angle_min, 0),

// @Param: ANGLE_MAX  
// @DisplayName: Sail max angle
// @Description: Mainsheet loose, angle between centerline and boom
// @Units: deg
// @Range: 0 90
AP_GROUPINFO("ANGLE_MAX", 3, Sailboat, sail_angle_max, 90),
```

**Tacking State Machine:**

```mermaid
stateDiagram-v2
    [*] --> SailingNormal: Wind Available
    
    SailingNormal --> PreTack: Target in No-Go Zone
    PreTack --> TackingPort: Tack to Port
    PreTack --> TackingStarboard: Tack to Starboard
    
    TackingPort --> SailingNormal: Tack Complete
    TackingPort --> TackTimeout: 5 Second Timeout
    
    TackingStarboard --> SailingNormal: Tack Complete
    TackingStarboard --> TackTimeout: 5 Second Timeout
    
    TackTimeout --> SailingNormal: Resume Normal
    
    SailingNormal --> MotorMode: Wind Below Minimum
    MotorMode --> SailingNormal: Wind Returns
```

**Sailboat Mode Integration:**
- **MANUAL:** Direct sail control by pilot
- **ACRO:** Manual tack initiation support
- **STEERING/AUTO:** Automatic sail trimming and tacking
- **HOLD:** Sails relaxed to minimize wind force

## Mode Transition Logic

### Safety Interlocks

The flight mode system implements comprehensive safety interlocks to prevent dangerous mode transitions and ensure safe vehicle operation.

**Pre-Arm Checks:**
- Valid home position for RTL/SMART_RTL modes
- Mission validation for AUTO mode
- Sensor health verification
- Parameter range validation
- Motor/ESC functionality verification

**Runtime Safety Monitoring:**
- Communication timeout detection
- Battery voltage monitoring
- GPS signal quality assessment
- Geofence breach detection
- Obstacle detection integration

### Failsafe Integration

```mermaid
flowchart TD
    A[Normal Operation] --> B{Failsafe Trigger?}
    B -->|No| A
    B -->|RC Lost| C[RC Failsafe Action]
    B -->|Battery Low| D[Battery Failsafe Action]
    B -->|GPS Lost| E[GPS Failsafe Action]
    B -->|GCS Lost| F[GCS Failsafe Action]
    
    C --> G{FS_ACTION Setting}
    D --> H{BATT_FS_LOW_ACT}
    E --> I{GPS_FS_ACTION}
    F --> J{FS_GCS_ACTION}
    
    G -->|0| K[No Change]
    G -->|1| L[RTL Mode]
    G -->|2| M[HOLD Mode]
    G -->|3| N[SMART_RTL Mode]
    
    H -->|1| L
    H -->|2| M
    H -->|3| O[SMART_RTL/RTL]
    H -->|4| P[Terminate]
    
    I -->|1| M
    I -->|2| L
    I -->|3| O
    
    J -->|1| L
    J -->|2| M
    J -->|5| Q[Continue Mission]
```

## Configuration Parameters

### Primary Mode Parameters

| Parameter | Description | Range | Default | Impact |
|-----------|-------------|-------|---------|---------|
| `MANUAL_OPTIONS` | Manual mode behavior options | Bitmask | 0 | Speed scaling, expo curves |
| `ACRO_TURN_RATE` | Maximum turn rate in ACRO mode | 0-360 deg/s | 180 | Agility vs stability |
| `WP_SPEED` | Default waypoint navigation speed | 0-100 m/s | 2.0 | Mission execution speed |
| `RTL_SPEED` | Return to launch speed | 0-100 m/s | 0 | RTL performance |
| `TURN_RADIUS` | Minimum turn radius | 0.1-1000 m | 0.9 | Steering mode dynamics |

### Balance Bot Parameters

| Parameter | Description | Range | Default | Critical Safety |
|-----------|-------------|-------|---------|----------------|
| `BAL_PITCH_MAX` | Maximum pitch angle | 0-45 deg | 2.0 | ⚠️ Prevents tip-over |
| `BAL_PITCH_TRIM` | Pitch trim for level | -45-45 deg | 0 | Balance point adjustment |
| `FRAME_CLASS` | Vehicle frame type | 0-5 | 0 | Must be 4 for balance bot |

### Sailboat Parameters

| Parameter | Description | Range | Default | Wind Dependency |
|-----------|-------------|-------|---------|-----------------|
| `SAIL_ANGLE_MIN` | Minimum sail angle | 0-90 deg | 0 | Close-hauled sailing |
| `SAIL_ANGLE_MAX` | Maximum sail angle | 0-90 deg | 90 | Downwind sailing |
| `SAIL_NO_GO` | No-go zone angle | 0-90 deg | 45 | Upwind performance |
| `SAIL_WNDSPD_MIN` | Minimum wind speed | 0-50 m/s | 0 | Motor/sail transition |

## Integration Guide

### Adding Custom Flight Modes

To add a new flight mode to ArduPilot Rover:

1. **Create Mode Class:**
```cpp
class ModeCustom : public Mode
{
public:
    Number mode_number() const override { return Number::CUSTOM; }
    const char *name4() const override { return "CSTM"; }
    
    void update() override;
    bool _enter() override;
    void _exit() override;
    
private:
    // mode-specific state variables
};
```

2. **Register Mode:**
```cpp
// In Rover.h
ModeCustom mode_custom;

// In mode.cpp constructor
mode_custom{mode_custom}
```

3. **Add Mode Number:**
```cpp
// In mode.h
enum class Number : uint8_t {
    MANUAL        = 0,
    ACRO         = 1,
    // ... existing modes
    CUSTOM       = 20,  // New mode number
};
```

### Vehicle Type Integration

Different vehicle types require specific considerations:

**Ground Vehicles:**
- Standard steering and throttle control
- Skid steering vs Ackermann steering
- Differential drive support

**Boats:**
- Loiter behavior instead of stopping
- Current and drift compensation
- Rudder control integration

**Balance Bots:**
- Pitch control integration in all modes
- Stability monitoring
- Fall detection and recovery

### External System Integration

**MAVLink Command Interface:**
```cpp
// Mission command handling in AUTO mode
case MAV_CMD_NAV_WAYPOINT:
    start_waypoint(cmd);
    break;

case MAV_CMD_NAV_RETURN_TO_LAUNCH:
    set_mode(mode_rtl, MODE_REASON_MISSION);
    break;

case MAV_CMD_DO_CHANGE_SPEED:
    set_desired_speed(cmd.content.speed.speed);
    break;
```

**Sensor Integration:**
- GPS for navigation modes (AUTO, GUIDED, RTL)
- Compass for heading control
- Wheel encoders for odometry
- Lidar/sonar for obstacle avoidance

## Testing Procedures

### Mode Transition Testing

1. **Pre-Arm Validation:**
   - Verify all modes can be entered with proper conditions
   - Test entry failure conditions (no GPS, no mission, etc.)
   - Validate parameter range checking

2. **Runtime Transition Testing:**
   - Test all valid mode transitions
   - Verify invalid transitions are rejected
   - Test failsafe-induced transitions

3. **Behavioral Verification:**
   - Validate mode-specific control behavior
   - Test specialized vehicle configurations
   - Verify parameter changes take effect

### Balance Bot Testing

```python
# SITL test example for balance bot
def test_balancebot_stability():
    # Set balance bot parameters
    set_parameter("FRAME_CLASS", 4)
    set_parameter("BAL_PITCH_MAX", 2.0)
    
    # Test manual mode balance
    set_mode("MANUAL")
    set_rc(3, 1600)  # Forward throttle
    wait_for_pitch_stable()
    
    # Test hold mode balance
    set_mode("HOLD")
    verify_pitch_within_limits()
```

### Sailboat Testing

```python
# SITL test example for sailboat
def test_sailboat_tacking():
    # Enable sailboat
    set_parameter("SAIL_ENABLE", 1)
    set_parameter("SAIL_NO_GO", 45)
    
    # Set upwind target
    set_mode("GUIDED")
    send_target_upwind()
    
    # Verify tacking behavior
    wait_for_tack()
    verify_tack_completion()
```

## Safety Considerations

### Critical Safety Features

1. **Failsafe Integration:** All modes integrate with failsafe systems
2. **Mode Entry Validation:** Comprehensive pre-conditions checking
3. **Communication Timeouts:** Guided mode timeout protection
4. **Parameter Validation:** Range and sanity checking
5. **Vehicle Limits:** Respect physical vehicle constraints

### Emergency Procedures

1. **Manual Override:** RC transmitter always has priority
2. **Emergency Stop:** HOLD mode available from any state
3. **Return to Launch:** RTL available for recovery
4. **Geofence Protection:** Automatic boundary enforcement
5. **Battery Protection:** Low battery automatic actions

### Vehicle-Specific Safety

**Balance Bots:**
- Pitch angle limiting prevents tip-over
- Active balance in HOLD mode
- Graceful degradation on sensor loss

**Sailboats:**
- Automatic sail relaxation in emergencies
- Wind speed monitoring for safety
- Tacking timeout protection

## Conclusion

The ArduPilot Rover flight mode system provides comprehensive vehicle control capabilities ranging from direct manual control to fully autonomous mission execution. The modular architecture enables consistent behavior across vehicle types while supporting specialized configurations for balance bots, sailboats, and other unique platforms.

Key strengths of the system include:
- **Robust Safety:** Multiple failsafe layers and validation systems
- **Vehicle Flexibility:** Support for diverse ground vehicle configurations
- **Autonomous Capability:** Full mission execution with complex command support
- **External Integration:** MAVLink and companion computer compatibility
- **Specialized Support:** Balance bot and sailboat specific optimizations

The comprehensive parameter system allows fine-tuning of behavior for specific applications, while the well-defined mode transition logic ensures predictable and safe vehicle operation across all supported configurations.

**Documentation Maintenance Note:** This documentation is based on source code analysis from the ArduPilot codebase. For the most current parameter lists and detailed configuration options, refer to the parameter documentation and mission planner configuration tools. Regular updates to this documentation should reflect changes in mode implementations and new feature additions.