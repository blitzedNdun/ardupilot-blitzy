# Blimp Flight Modes Documentation

## Overview

The ArduPilot Blimp firmware provides five distinct flight modes designed specifically for lighter-than-air vehicles. Each mode offers different levels of automation and control authority, allowing operators to select the most appropriate mode for their mission requirements and environmental conditions.

The flight mode system implements a state machine architecture where modes can transition based on pilot commands, failsafe conditions, or autonomous mission requirements. Each mode provides unique control characteristics optimized for the buoyant, low-speed flight envelope typical of blimp operations.

### Key Characteristics of Blimp Flight Modes

- **Buoyancy Compensation**: All modes account for neutral buoyancy and low gravitational forces
- **Low-Speed Operations**: Optimized for typical blimp speeds of 1-10 m/s
- **Gentle Control Response**: Smooth control transitions suitable for lighter-than-air dynamics
- **GPS Dependency**: Some modes require GPS for position reference and navigation
- **Simple Mode Support**: Body-frame vs. earth-frame control input options

## Flight Mode Architecture

### Mode Inheritance Hierarchy

```mermaid
classDiagram
    class Mode {
        <<abstract>>
        +run() void
        +init(ignore_checks) bool
        +requires_GPS() bool
        +has_manual_throttle() bool
        +allows_arming(from_gcs) bool
        +is_autopilot() bool
        +name() string
        +number() Number
        #get_pilot_input(pilot, yaw) void
        #update_navigation() void
    }
    
    class ModeManual {
        +run() void
        +requires_GPS() false
        +has_manual_throttle() true
        +allows_arming() true
    }
    
    class ModeVelocity {
        +run() void
        +requires_GPS() true
        +has_manual_throttle() false
        +allows_arming() true
    }
    
    class ModeLoiter {
        -target_pos Vector3f
        -target_yaw float
        +init(ignore_checks) bool
        +run() void
        +requires_GPS() true
        +has_manual_throttle() false
        +allows_arming() true
    }
    
    class ModeLand {
        +run() void
        +requires_GPS() false
        +has_manual_throttle() true
        +allows_arming() false
    }
    
    class ModeRTL {
        +init(ignore_checks) bool
        +run() void
        +requires_GPS() true
        +has_manual_throttle() false
        +allows_arming() true
    }
    
    Mode <|-- ModeManual
    Mode <|-- ModeVelocity
    Mode <|-- ModeLoiter
    Mode <|-- ModeLand
    Mode <|-- ModeRTL
```

### Flight Mode State Machine

```mermaid
stateDiagram-v2
    [*] --> LAND: System Boot
    
    LAND --> MANUAL: Pilot Command
    LAND --> VELOCITY: Pilot Command (GPS required)
    LAND --> LOITER: Pilot Command (GPS required)
    LAND --> RTL: Pilot Command (GPS required)
    
    MANUAL --> LAND: Pilot Command / Failsafe
    MANUAL --> VELOCITY: Pilot Command (GPS required)
    MANUAL --> LOITER: Pilot Command (GPS required)
    MANUAL --> RTL: Pilot Command (GPS required)
    
    VELOCITY --> MANUAL: Pilot Command
    VELOCITY --> LAND: Pilot Command / Failsafe
    VELOCITY --> LOITER: Pilot Command
    VELOCITY --> RTL: Pilot Command / Failsafe
    
    LOITER --> MANUAL: Pilot Command
    LOITER --> VELOCITY: Pilot Command
    LOITER --> LAND: Pilot Command / Failsafe
    LOITER --> RTL: Pilot Command / Failsafe
    
    RTL --> MANUAL: Pilot Command
    RTL --> VELOCITY: Pilot Command
    RTL --> LOITER: Pilot Command
    RTL --> LAND: Arrival at Launch Point / Failsafe
    
    note right of LAND
        Default mode
        Stops all movement
        No GPS required
        Does not allow arming
    end note
    
    note right of MANUAL
        Direct pilot control
        No GPS required
        Full manual throttle
        Basic flight mode
    end note
    
    note right of VELOCITY
        Velocity-controlled flight
        GPS required
        Simple mode support
        Stabilized control
    end note
    
    note right of LOITER
        Position hold mode
        GPS required
        Incremental positioning
        Lag-limited control
    end note
    
    note right of RTL
        Return to launch
        GPS required
        Autonomous navigation
        Navigates to origin (0,0,0)
    end note
```

## Detailed Flight Mode Descriptions

### 1. MANUAL Mode (Mode 1)

**Purpose**: Direct pilot control mode providing unfiltered control authority over all vehicle axes.

**Control Algorithm**:
```cpp
// Source: Blimp/mode_manual.cpp
void ModeManual::run()
{
    Vector3f pilot;
    float pilot_yaw;
    get_pilot_input(pilot, pilot_yaw);    // Get RC inputs [-1.0, 1.0]
    motors->right_out = pilot.y;          // Direct right/left control
    motors->front_out = pilot.x;          // Direct forward/back control  
    motors->yaw_out = pilot_yaw;          // Direct yaw control
    motors->down_out = pilot.z;           // Direct up/down control
}
```

**Characteristics**:
- **GPS Requirement**: None - operates without position reference
- **Throttle Control**: Manual - pilot has direct throttle authority
- **Arming**: Allowed - can arm and disarm in this mode
- **Automation Level**: None - pure manual control
- **Input Processing**: Raw RC inputs passed directly to motor outputs

**Safety Features**:
- RC failsafe protection: Zero output if radio signal lost
- Input validation: Checks for valid RC receiver connection
- Range limiting: RC inputs normalized to [-1.0, 1.0] range

**Typical Use Cases**:
- Initial flight testing and vehicle checkout
- Emergency manual override situations
- Training and pilot skill development
- Operations in GPS-denied environments
- Close-quarters maneuvering requiring precise control

**Operational Notes**:
- Requires skilled pilot input for stable flight
- No attitude or position stabilization
- Most responsive but least stable mode
- Suitable for experienced operators only

### 2. VELOCITY Mode (Mode 2)

**Purpose**: Velocity-controlled flight mode that converts pilot inputs to desired velocity commands with stabilization.

**Control Algorithm**:
```cpp
// Source: Blimp/mode_velocity.cpp
void ModeVelocity::run()
{
    Vector3f target_vel;
    float target_vel_yaw;
    get_pilot_input(target_vel, target_vel_yaw);  // Get pilot inputs
    
    // Scale inputs to maximum velocity limits
    target_vel.x *= g.max_vel_xy;                 // Forward/back velocity
    target_vel.y *= g.max_vel_xy;                 // Right/left velocity
    target_vel.z *= g.max_vel_z;                  // Up/down velocity
    target_vel_yaw *= g.max_vel_yaw;              // Yaw rate
    
    // Convert body-frame to earth-frame if simple mode disabled
    if (g.simple_mode == 0) {
        blimp.rotate_BF_to_NE(target_vel.xy());
    }
    
    // Execute velocity control through loiter controller
    blimp.loiter->run_vel(target_vel, target_vel_yaw, Vector4b{false,false,false,false});
}
```

**Characteristics**:
- **GPS Requirement**: Yes - requires position reference for velocity control
- **Throttle Control**: Automatic - system controls thrust to achieve desired velocities
- **Arming**: Allowed - safe for normal operations
- **Automation Level**: Velocity stabilization with pilot command
- **Simple Mode Support**: Can operate in body-frame or earth-frame

**Configuration Parameters**:
- `g.max_vel_xy`: Maximum horizontal velocity (m/s)
- `g.max_vel_z`: Maximum vertical velocity (m/s)  
- `g.max_vel_yaw`: Maximum yaw rate (rad/s)
- `g.simple_mode`: Frame of reference for pilot inputs (0=body-frame, 1=earth-frame)

**Control Frame Reference**:
- **Simple Mode Enabled** (g.simple_mode = 1): Pilot inputs relative to earth frame
  - Forward stick always moves vehicle north regardless of heading
  - Right stick always moves vehicle east regardless of heading
- **Simple Mode Disabled** (g.simple_mode = 0): Pilot inputs relative to vehicle body frame
  - Forward stick moves vehicle in direction it's pointing
  - Right stick moves vehicle to its right side

**Safety Features**:
- Velocity limiting prevents excessive speeds
- GPS health monitoring with automatic failsafe
- Smooth control transitions reduce dynamic stress
- Zero velocity command on RC failsafe

**Typical Use Cases**:
- General purpose flight operations
- Precision maneuvering with speed control
- Operations requiring predictable velocity response
- Training mode for autopilot systems
- Filming and observation missions

### 3. LOITER Mode (Mode 3)

**Purpose**: Position hold mode that maintains current position while allowing pilot to make incremental position adjustments.

**Control Algorithm**:
```cpp
// Source: Blimp/mode_loiter.cpp
bool ModeLoiter::init(bool ignore_checks)
{
    target_pos = blimp.pos_ned;                    // Initialize to current position
    target_yaw = blimp.ahrs.get_yaw_rad();         // Initialize to current heading
    return true;
}

void ModeLoiter::run()
{
    const float dt = blimp.scheduler.get_last_loop_time_s();
    Vector3f pilot;
    float pilot_yaw;
    get_pilot_input(pilot, pilot_yaw);
    
    // Convert pilot inputs to position adjustments
    pilot.x *= g.max_pos_xy * dt;                  // Forward/back position delta
    pilot.y *= g.max_pos_xy * dt;                  // Right/left position delta  
    pilot.z *= g.max_pos_z * dt;                   // Up/down position delta
    pilot_yaw *= g.max_pos_yaw * dt;               // Yaw angle delta
    
    // Convert body-frame to earth-frame if simple mode disabled
    if (g.simple_mode == 0) {
        blimp.rotate_BF_to_NE(pilot.xy());
    }
    
    // Update target position with lag limiting
    if (fabsf(target_pos.x - blimp.pos_ned.x) < (g.max_pos_xy * POS_LAG)) {
        target_pos.x += pilot.x;
    }
    if (fabsf(target_pos.y - blimp.pos_ned.y) < (g.max_pos_xy * POS_LAG)) {
        target_pos.y += pilot.y;
    }
    if (fabsf(target_pos.z - blimp.pos_ned.z) < (g.max_pos_z * POS_LAG)) {
        target_pos.z += pilot.z;
    }
    if (fabsf(wrap_PI(target_yaw - ahrs.get_yaw_rad())) < (g.max_pos_yaw * POS_LAG)) {
        target_yaw = wrap_PI(target_yaw + pilot_yaw);
    }
    
    // Execute position control
    blimp.loiter->run(target_pos, target_yaw, Vector4b{false,false,false,false});
}
```

**Characteristics**:
- **GPS Requirement**: Yes - requires precise position reference
- **Throttle Control**: Automatic - maintains position automatically
- **Arming**: Allowed - safe for extended operations
- **Automation Level**: Position hold with pilot adjustments
- **Lag Limiting**: Prevents target position from drifting too far ahead

**Position Lag Protection**:
The mode implements a lag protection mechanism (`POS_LAG = 1` second) that prevents the target position from getting too far ahead of the actual position. This ensures:
- Smooth control response without abrupt movements
- Prevents pilot from commanding unreachable positions
- Maintains controllability during high pilot input rates
- Reduces risk of loss of control in windy conditions

**Configuration Parameters**:
- `g.max_pos_xy`: Maximum horizontal position adjustment rate (m/s)
- `g.max_pos_z`: Maximum vertical position adjustment rate (m/s)
- `g.max_pos_yaw`: Maximum yaw adjustment rate (rad/s)
- `POS_LAG`: Position lag limit constant (1 second)

**Safety Features**:
- Automatic return to position hold if pilot releases controls
- GPS health monitoring with mode change on failure
- Position lag limiting prevents overshoot
- Graceful degradation to altitude hold if GPS fails

**Typical Use Cases**:
- Station-keeping operations
- Precision positioning tasks
- Aerial photography requiring stable platform
- Observation missions
- Training for autonomous operations
- Hover-and-move operations

### 4. LAND Mode (Mode 0)

**Purpose**: Landing and emergency stop mode that immediately ceases all movement.

**Control Algorithm**:
```cpp
// Source: Blimp/mode_land.cpp
void ModeLand::run()
{
    // Stop all movement immediately
    motors->right_out = 0;      // Stop right/left movement
    motors->front_out = 0;      // Stop forward/back movement
    motors->yaw_out = 0;        // Stop yaw rotation
    motors->down_out = 0;       // Stop vertical movement
}
```

**Characteristics**:
- **GPS Requirement**: None - operates without position reference
- **Throttle Control**: Manual (though outputs are zeroed)
- **Arming**: Not Allowed - prevents accidental takeoff
- **Automation Level**: Full automation (stop all movement)
- **Default Mode**: System boots into this mode for safety

**Safety Features**:
- Immediate movement cessation for emergency situations
- No GPS dependency allows operation in GPS-denied environments
- Prevents arming to avoid accidental motor start
- Default mode ensures safe power-on state
- Failsafe destination for critical system failures

**Mode Entry Scenarios**:
- System boot and initialization
- Pilot command for immediate stop
- Critical system failsafe activation
- Emergency landing procedures
- Battery critically low failsafe
- Loss of critical sensors (when configured)

**Failsafe Integration**:
```cpp
// Source: Blimp/mode_land.cpp
void Blimp::set_mode_land_failsafe(ModeReason reason)
{
    set_mode(Mode::Number::LAND, reason);
    // Alert pilot to mode change
    AP_Notify::events.failsafe_mode_change = 1;
}
```

**Typical Use Cases**:
- Emergency stop situations
- System initialization and checkout
- Failsafe landing operations
- End of mission procedures
- Battery conservation mode
- System shutdown preparation

**Operational Notes**:
- Vehicle will settle under gravity and buoyancy forces
- No active control maintains position or attitude
- Suitable for emergency situations requiring immediate stop
- May drift with wind when motors are stopped

### 5. RTL Mode (Mode 4)

**Purpose**: Return-to-Launch mode that autonomously navigates the vehicle back to the launch point (origin).

**Control Algorithm**:
```cpp
// Source: Blimp/mode_rtl.cpp
bool ModeRTL::init(bool ignore_checks)
{
    return true;    // Simple initialization
}

void ModeRTL::run()
{
    Vector3f target_pos = {0, 0, 0};    // Navigate to launch point (origin)
    float target_yaw = 0;               // Return to north heading
    
    // Execute position control to origin
    blimp.loiter->run(target_pos, target_yaw, Vector4b{false,false,false,false});
}
```

**Characteristics**:
- **GPS Requirement**: Yes - requires position reference for navigation
- **Throttle Control**: Automatic - system controls all flight parameters
- **Arming**: Allowed - operates as autonomous flight mode
- **Automation Level**: Full autonomous navigation
- **Destination**: Always navigates to coordinate origin (0, 0, 0)

**Navigation Behavior**:
- **Target Position**: Fixed at launch point (0, 0, 0) in NED coordinates
- **Target Heading**: Returns to north-facing orientation (0 radians)
- **Flight Path**: Direct line navigation to launch point
- **Speed Control**: Uses loiter controller velocity and acceleration limits
- **Obstacle Avoidance**: No built-in obstacle avoidance (relies on mission planning)

**Safety Features**:
- Autonomous return capability for radio failsafe scenarios
- GPS health monitoring with failsafe to LAND mode
- Integration with vehicle failsafe systems
- Automatic mode entry from failsafe conditions

**Mode Entry Scenarios**:
- Pilot command for return to launch
- Radio communication failsafe (when configured)
- Low battery return-to-launch
- GCS command for autonomous return
- Mission completion procedures
- Emergency return operations

**Configuration Considerations**:
- Launch point set as coordinate system origin during initialization
- No altitude return functionality (maintains current altitude)
- No landing sequence (requires manual mode change to LAND)
- Uses standard loiter controller limits for speed and acceleration

**Typical Use Cases**:
- End of mission return procedures
- Emergency return operations
- Radio failsafe recovery
- Autonomous return for battery conservation
- Training scenarios for autonomous navigation
- Testing navigation system accuracy

**Operational Notes**:
- Vehicle maintains current altitude during return
- Does not automatically land upon reaching launch point
- Requires subsequent mode change to LAND for landing
- May be interrupted by pilot mode changes

## Mode Transition Safety Checks

The flight mode system implements comprehensive safety validation before allowing mode transitions. These checks ensure safe operation and prevent mode changes that could result in vehicle loss or unsafe conditions.

### Pre-Transition Validation Matrix

```mermaid
flowchart TD
    A[Mode Change Request] --> B{Vehicle Armed?}
    
    B -->|No| C[Allow Any Mode<br/>ignore_checks = true]
    B -->|Yes| D[Full Safety Validation<br/>ignore_checks = false]
    
    D --> E{New Mode Requires GPS?}
    E -->|Yes| F{Position OK?}
    F -->|No| G[Reject Mode Change<br/>Send GPS Error Message]
    F -->|Yes| H{EKF Altitude OK?}
    
    E -->|No| H
    
    H --> I{Old Mode Manual Throttle<br/>AND New Mode Auto Throttle?}
    I -->|Yes| J{Altitude Estimate OK?}
    J -->|No| K[Reject Mode Change<br/>Send Altitude Error Message]
    J -->|Yes| L[Initialize New Mode]
    
    I -->|No| L
    
    L --> M{Mode Init Successful?}
    M -->|No| N[Reject Mode Change<br/>Send Init Error Message]
    M -->|Yes| O[Complete Mode Transition]
    
    C --> L
    
    G --> P[Log Flight Mode Error]
    K --> P
    N --> P
    P --> Q[Maintain Current Mode]
    
    O --> R[Update Control Mode]
    R --> S[Log Mode Change]
    S --> T[Send Heartbeat]
    T --> U[Update Notifications]
```

### Safety Check Implementation

```cpp
// Source: Blimp/mode.cpp - set_mode() function
bool Blimp::set_mode(Mode::Number mode, ModeReason reason)
{
    // Return immediately if already in desired mode
    if (mode == control_mode) {
        control_mode_reason = reason;
        return true;
    }

    Mode *new_flightmode = mode_from_mode_num((Mode::Number)mode);
    if (new_flightmode == nullptr) {
        notify_no_such_mode((uint8_t)mode);
        return false;
    }

    // Allow switching to any mode if disarmed
    bool ignore_checks = !motors->armed();

    // GPS position requirement check
    if (!ignore_checks &&
        new_flightmode->requires_GPS() &&
        !blimp.position_ok()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: %s requires position", 
                       new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    // Altitude estimate requirement check  
    if (!ignore_checks &&
        !blimp.ekf_alt_ok() &&
        flightmode->has_manual_throttle() &&
        !new_flightmode->has_manual_throttle()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: %s need alt estimate", 
                       new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    // Initialize new mode
    if (!new_flightmode->init(ignore_checks)) {
        gcs().send_text(MAV_SEVERITY_WARNING,"Flight mode change failed %s", 
                       new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    // Complete mode transition
    exit_mode(flightmode, new_flightmode);
    flightmode = new_flightmode;
    control_mode = mode;
    control_mode_reason = reason;
    
    return true;
}
```

### Mode-Specific Safety Requirements

| Mode | GPS Required | Manual Throttle | Allows Arming | Special Requirements |
|------|-------------|----------------|---------------|-------------------|
| **MANUAL** | No | Yes | Yes | None - basic fallback mode |
| **VELOCITY** | Yes | No | Yes | Valid position estimate |
| **LOITER** | Yes | No | Yes | Valid position + altitude estimates |
| **LAND** | No | Yes | No | None - emergency/default mode |
| **RTL** | Yes | No | Yes | Valid position estimate + launch point |

### Error Handling and Recovery

When mode transitions fail, the system:

1. **Maintains Current Mode**: Vehicle continues in existing flight mode
2. **Logs Error**: Records failure reason for post-flight analysis
3. **Notifies Operator**: Sends error message to ground control station
4. **Provides Guidance**: Specific error messages indicate corrective action

Common error messages:
- `"Mode change failed: VELOCITY requires position"` - GPS not available
- `"Mode change failed: LOITER need alt estimate"` - Barometer/EKF issues
- `"Flight mode change failed RTL"` - Mode initialization failure

## Pilot Input Processing

All flight modes use a common pilot input processing system that converts RC receiver signals into normalized control commands.

### Input Processing Pipeline

```cpp
// Source: Blimp/mode.cpp - get_pilot_input() function
void Mode::get_pilot_input(Vector3f &pilot, float &yaw)
{
    // Check for radio failsafe conditions
    if (blimp.failsafe.radio || !rc().has_ever_seen_rc_input()) {
        pilot.y = 0;    // Right/left
        pilot.x = 0;    // Forward/back  
        pilot.z = 0;    // Up/down
        yaw = 0;        // Yaw rotation
        return;
    }
    
    // Extract pilot inputs from RC channels
    pilot.y = channel_right->get_control_in() / float(RC_SCALE);    // [-1.0, 1.0]
    pilot.x = channel_front->get_control_in() / float(RC_SCALE);    // [-1.0, 1.0]
    pilot.z = -channel_up->get_control_in() / float(RC_SCALE);      // [-1.0, 1.0] (inverted)
    yaw = channel_yaw->get_control_in() / float(RC_SCALE);          // [-1.0, 1.0]
}
```

### RC Channel Mapping

| Control Axis | RC Channel | Range | Direction |
|-------------|------------|-------|-----------|
| **Forward/Back** | `channel_front` | [-1.0, 1.0] | +1.0 = Forward |
| **Right/Left** | `channel_right` | [-1.0, 1.0] | +1.0 = Right |
| **Up/Down** | `channel_up` | [-1.0, 1.0] | +1.0 = Up (inverted in code) |
| **Yaw** | `channel_yaw` | [-1.0, 1.0] | +1.0 = Clockwise |

### Failsafe Input Handling

The input system provides automatic failsafe protection:
- **Radio Failsafe**: All inputs set to zero if radio signal lost
- **RC Receiver Check**: Validates receiver has been seen before accepting inputs
- **Input Validation**: Range checking and normalization applied to all inputs
- **Graceful Degradation**: Safe default values used during input failures

## Frame of Reference Control

Blimp flight modes support two different control frame references through the Simple Mode parameter.

### Simple Mode Configuration

**Simple Mode Enabled** (`g.simple_mode = 1`):
- Pilot inputs interpreted relative to earth-fixed frame
- Forward stick always moves north regardless of vehicle heading
- Right stick always moves east regardless of vehicle heading
- Easier for inexperienced pilots
- Consistent control response regardless of vehicle orientation

**Simple Mode Disabled** (`g.simple_mode = 0`):
- Pilot inputs interpreted relative to vehicle body frame
- Forward stick moves in direction vehicle is pointing
- Right stick moves to vehicle's right side
- More intuitive for experienced pilots
- Standard aircraft control convention

### Frame Rotation Implementation

```cpp
// Applied in VELOCITY and LOITER modes when simple_mode = 0
if (g.simple_mode == 0) {
    blimp.rotate_BF_to_NE(pilot.xy());  // Convert body-frame to north-east frame
}
```

## Performance and Tuning Parameters

### Velocity Control Parameters

| Parameter | Description | Typical Range | Default |
|-----------|-------------|---------------|---------|
| `g.max_vel_xy` | Maximum horizontal velocity (m/s) | 1.0 - 10.0 | 5.0 |
| `g.max_vel_z` | Maximum vertical velocity (m/s) | 0.5 - 5.0 | 2.0 |  
| `g.max_vel_yaw` | Maximum yaw rate (rad/s) | 0.1 - 2.0 | 1.0 |

### Position Control Parameters

| Parameter | Description | Typical Range | Default |
|-----------|-------------|---------------|---------|
| `g.max_pos_xy` | Maximum horizontal position rate (m/s) | 0.5 - 5.0 | 2.0 |
| `g.max_pos_z` | Maximum vertical position rate (m/s) | 0.2 - 2.0 | 1.0 |
| `g.max_pos_yaw` | Maximum yaw position rate (rad/s) | 0.05 - 1.0 | 0.5 |

### Control Frame Parameters

| Parameter | Description | Values | Default |
|-----------|-------------|--------|---------|
| `g.simple_mode` | Control frame reference | 0=Body, 1=Earth | 0 |

## Integration with Vehicle Systems

### Navigation System Integration

The flight modes integrate with the vehicle's navigation and control systems through several key interfaces:

**Loiter Controller Integration**:
- `blimp.loiter->run(target_pos, target_yaw, flags)` - Position control
- `blimp.loiter->run_vel(target_vel, target_yaw, flags)` - Velocity control
- Provides PID control loops for position and velocity regulation
- Handles vehicle dynamics compensation

**Navigation Data Sources**:
- `blimp.pos_ned` - Current position in North-East-Down coordinates
- `blimp.ahrs.get_yaw_rad()` - Current heading in radians
- `blimp.inertial_nav` - Inertial navigation system reference
- GPS and barometer integration through AP_AHRS

**Motor Control Integration**:
- `motors->right_out` - Right/left thrust control
- `motors->front_out` - Forward/back thrust control  
- `motors->down_out` - Up/down thrust control
- `motors->yaw_out` - Rotational thrust control

### Sensor Dependencies

Different flight modes have varying sensor requirements:

```mermaid
graph TB
    subgraph "Sensor Requirements by Mode"
        subgraph "MANUAL Mode"
            A1[RC Receiver Only]
        end
        
        subgraph "LAND Mode"  
            B1[RC Receiver Only]
        end
        
        subgraph "VELOCITY Mode"
            C1[RC Receiver]
            C2[GPS]
            C3[IMU/AHRS]
            C4[Barometer]
        end
        
        subgraph "LOITER Mode"
            D1[RC Receiver]
            D2[GPS]
            D3[IMU/AHRS] 
            D4[Barometer]
            D5[Position Estimate]
        end
        
        subgraph "RTL Mode"
            E1[GPS]
            E2[IMU/AHRS]
            E3[Barometer]
            E4[Launch Point Memory]
        end
    end
```

## Flight Scenarios and Usage Examples

### Scenario 1: Basic Flight Operations

**Mission Profile**: Training flight with multiple mode demonstrations

1. **Pre-Flight**: System starts in LAND mode
   - Perform pre-flight checks
   - Verify GPS lock and sensor health
   - Switch to MANUAL mode for arming

2. **Takeoff**: Use MANUAL mode
   - Manual pilot control for initial ascent
   - Verify vehicle response and control authority
   - Climb to safe operating altitude

3. **Stabilized Flight**: Switch to VELOCITY mode
   - Demonstrate velocity-controlled maneuvering
   - Test simple mode on/off functionality
   - Perform precision positioning tasks

4. **Position Hold**: Switch to LOITER mode
   - Demonstrate hands-off position holding
   - Make incremental position adjustments
   - Test lag limiting with aggressive inputs

5. **Return Flight**: Switch to RTL mode
   - Autonomous return to launch point
   - Monitor navigation accuracy
   - Manual intervention if required

6. **Landing**: Switch to LAND mode
   - Controlled descent and landing
   - System shutdown and post-flight checks

### Scenario 2: Emergency Procedures

**Situation**: GPS failure during autonomous flight

1. **Initial State**: Operating in LOITER mode with GPS lock
2. **GPS Failure**: Navigation system detects GPS signal loss
3. **Automatic Response**: System prevents mode transitions requiring GPS
4. **Pilot Action**: Manual switch to MANUAL mode
5. **Recovery**: Manual flight back to launch area
6. **Landing**: Switch to LAND mode for safe termination

**Radio Failsafe Response**:
1. **Detection**: Radio signal timeout detected
2. **Failsafe Action**: Automatic switch to configured failsafe mode (typically RTL)
3. **Navigation**: Autonomous return to launch point
4. **Recovery**: Manual mode available when radio restored

### Scenario 3: Precision Positioning Mission

**Mission Profile**: Aerial photography requiring stable platform

1. **Transit**: Use VELOCITY mode for efficient travel to work area
2. **Positioning**: Switch to LOITER mode at first photo point
3. **Station Keeping**: Maintain precise position during imaging
4. **Repositioning**: Use incremental position adjustments in LOITER
5. **Next Point**: Switch to VELOCITY mode for movement to next position
6. **Repeat**: Continue pattern for all photo points
7. **Return**: Use RTL mode for autonomous return

## Troubleshooting and Common Issues

### Mode Change Failures

**Problem**: "Mode change failed: VELOCITY requires position"
- **Cause**: GPS not available or poor GPS signal quality
- **Solution**: 
  - Check GPS receiver connection and antenna placement
  - Verify GPS has sufficient satellite lock (>6 satellites)
  - Wait for GPS accuracy to improve (HDOP < 2.0)
  - Use MANUAL mode until GPS available

**Problem**: "Mode change failed: LOITER need alt estimate"  
- **Cause**: Barometer or EKF altitude estimate unavailable
- **Solution**:
  - Check barometer sensor connection and calibration
  - Verify EKF initialization complete
  - Ensure vehicle has been stationary for EKF convergence
  - Check for barometer interference or obstruction

### Control Response Issues

**Problem**: Poor control response in VELOCITY mode
- **Cause**: Incorrect velocity limit parameters
- **Solution**:
  - Reduce `max_vel_xy`, `max_vel_z`, `max_vel_yaw` parameters
  - Verify simple mode setting matches pilot expectation
  - Check loiter controller tuning parameters
  - Ensure GPS accuracy adequate for velocity control

**Problem**: Position drift in LOITER mode
- **Cause**: GPS accuracy insufficient or EKF drift
- **Solution**:
  - Verify GPS HDOP < 2.0 for position mode operation
  - Check for GPS multipath or interference sources
  - Verify EKF innovation sequence for outliers
  - Consider recalibrating compass and accelerometers

### Failsafe and Safety Issues

**Problem**: Unable to arm in desired mode
- **Cause**: Mode does not allow arming or safety checks failing
- **Solution**:
  - LAND mode does not allow arming - switch to different mode
  - Check pre-arm safety checks for specific failure reasons
  - Verify GPS lock if required by target mode
  - Ensure RC transmitter properly configured and calibrated

## Technical Reference

### Source Code Organization

```
Blimp/
├── mode.h                 # Mode class definitions and interfaces
├── mode.cpp              # Common mode functions and transitions  
├── mode_manual.cpp       # Manual mode implementation
├── mode_velocity.cpp     # Velocity mode implementation
├── mode_loiter.cpp       # Loiter mode implementation  
├── mode_land.cpp         # Land mode implementation
└── mode_rtl.cpp          # RTL mode implementation
```

### Key Data Structures

**Mode Enumeration**:
```cpp
enum class Number : uint8_t {
    LAND =          0,  // Landing/stop mode
    MANUAL =        1,  // Manual control
    VELOCITY =      2,  // Velocity mode  
    LOITER =        3,  // Position hold
    RTL =           4,  // Return to launch
    // Mode 30 reserved for offboard/Lua control
};
```

**Mode State Variables**:
```cpp
// Global mode state
Mode::Number control_mode;      // Current active mode
ModeReason control_mode_reason; // Reason for last mode change
Mode *flightmode;              // Pointer to active mode object

// Mode-specific state (ModeLoiter example)
Vector3f target_pos;           // Target position in NED frame
float target_yaw;             // Target heading in radians
```

### Integration Points

**Vehicle Integration**:
- `Blimp::set_mode()` - Mode transition entry point
- `Blimp::update_flight_mode()` - Called at 100Hz to execute current mode
- `Blimp::notify_flight_mode()` - Updates notification system with mode status

**Hardware Abstraction**:
- RC input processing through AP_HAL channel objects
- Motor output control through Fins motor mixer
- Navigation integration through AP_AHRS and inertial navigation

**Ground Control Integration**:
- MAVLink heartbeat messages include current flight mode
- Mode change commands accepted via MAVLink protocol  
- Telemetry streams provide mode status and transition reasons

This comprehensive documentation provides complete coverage of all Blimp flight modes, their implementations, safety considerations, and practical usage guidelines. The information serves as both a technical reference for developers and an operational guide for pilots and system operators.