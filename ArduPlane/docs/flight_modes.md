# ArduPlane Flight Modes

## Overview

ArduPlane implements a comprehensive flight mode system supporting both traditional fixed-wing aircraft and VTOL (Vertical Takeoff and Landing) hybrid configurations known as QuadPlanes. The flight mode architecture provides over 25 different operational modes, each designed for specific flight phases and operational requirements.

The flight mode system is implemented through a class hierarchy in `ArduPlane/mode.h` with each mode inheriting from the base `Mode` class. This architecture enables consistent behavior patterns while allowing mode-specific implementations for different flight characteristics.

### Flight Mode Categories

ArduPlane flight modes are organized into four primary categories:

1. **Manual/Stabilized Modes**: Direct pilot control with varying levels of stabilization assistance
2. **Fly-by-Wire Modes**: Computer-assisted flight with pilot input interpretation
3. **Autonomous Navigation Modes**: GPS-guided autonomous flight with minimal pilot intervention
4. **VTOL/QuadPlane Modes**: Vertical flight modes for hybrid aircraft configurations

## Fixed-Wing Flight Modes

### MANUAL Mode (0)

**Purpose**: Direct servo control with no flight computer assistance, providing complete pilot authority over all control surfaces.

**Implementation**: Located in `ArduPlane/mode_manual.cpp`

**Control Behavior**:
- Roll input directly controls ailerons via exponential scaling
- Pitch input directly controls elevator with exponential response curves  
- Yaw input controls rudder with exponential scaling for smooth control feel
- Throttle input passes directly to motor/ESC without modification
- No stabilization assistance or flight envelope protection

**Key Characteristics**:
- **Control Authority**: 100% pilot control, no computer intervention
- **Sensor Dependencies**: Minimal - only requires RC receiver input
- **Use Cases**: Aerobatic flight, system testing, emergency backup mode
- **Safety Considerations**: Requires skilled pilot, no protection against dangerous attitudes

**Configuration Parameters**:
```
RLL_RATE_FF     # Roll feedforward gain for manual mode feel
PTCH_RATE_FF    # Pitch feedforward gain for elevator response  
YAW_RATE_FF     # Yaw feedforward gain for rudder authority
```

**Pre-arm Requirements**:
- Valid RC calibration with full range movement
- Safety switch disengaged (if configured)
- No critical sensor failures

### STABILIZE Mode (2)

**Purpose**: Attitude stabilization with pilot input commanding desired bank and pitch angles rather than direct surface deflection.

**Implementation**: Located in `ArduPlane/mode_stabilize.cpp`

**Control Behavior**:
- Pilot stick inputs command target attitudes in roll and pitch axes
- Flight computer maintains commanded attitudes using PID controllers
- Yaw axis remains pilot-controlled for coordination
- Throttle management remains under pilot control
- Automatic leveling when sticks are centered

**Key Control Laws**:
```cpp
void ModeStabilize::update()
{
    plane.nav_roll_cd = 0;    // No navigation demands
    plane.nav_pitch_cd = 0;   // Pure attitude hold mode
}

void ModeStabilize::run()
{
    plane.stabilize_roll();   // PID-controlled roll stabilization
    plane.stabilize_pitch();  // PID-controlled pitch stabilization
    plane.stabilize_yaw();    // Coordinated turn assistance
    output_pilot_throttle();  // Direct throttle pass-through
}
```

**Configuration Parameters**:
```
RLL_RATE_P      # Roll rate proportional gain
RLL_RATE_I      # Roll rate integral gain  
RLL_RATE_D      # Roll rate derivative gain
PTCH_RATE_P     # Pitch rate proportional gain
PTCH_RATE_I     # Pitch rate integral gain
PTCH_RATE_D     # Pitch rate derivative gain
```

**Use Cases**:
- Pilot training and skill development
- Smooth flight in turbulent conditions
- Photography/videography requiring stable platform
- Recovery from unusual attitudes

### FLY_BY_WIRE_A (FBWA) Mode (5)

**Purpose**: Enhanced pilot control with airspeed and altitude stabilization assistance while maintaining direct pilot authority over flight path.

**Implementation**: Located in `ArduPlane/mode_fbwa.cpp`

**Control Behavior**:
- Roll stick input commands bank angle with automatic roll rate limiting
- Pitch stick input commands pitch angle with load factor protection
- Automatic airspeed control when throttle stick is centered  
- Altitude hold when pitch stick is centered (if airspeed allows)
- Coordinated turns with automatic rudder mixing

**Advanced Features**:
```cpp
void ModeFBWA::update()
{
    // Command bank angle proportional to stick input
    plane.nav_roll_cd = plane.channel_roll->norm_input() * plane.roll_limit_cd;
    
    // Pitch angle with asymmetric limits
    if (pitch_input > 0) {
        plane.nav_pitch_cd = pitch_input * plane.aparm.pitch_limit_max*100;
    } else {
        plane.nav_pitch_cd = -(pitch_input * plane.pitch_limit_min*100);
    }
    
    // Load factor and airspeed protection
    plane.update_load_factor();
    plane.adjust_nav_pitch_throttle();
}
```

**Failsafe Behavior**:
- RC failsafe triggers automatic glide mode with wings-level flight
- Throttle automatically reduced to minimum for maximum glide distance
- Flight path stabilized for emergency landing procedures

**Configuration Parameters**:
```
ROLL_LIMIT_DEG    # Maximum bank angle limit (degrees)
PTCH_LIM_MAX_DEG  # Maximum pitch up limit (degrees) 
PTCH_LIM_MIN_DEG  # Maximum pitch down limit (degrees)
ARSPD_FBW_MIN     # Minimum airspeed for FBWA mode
```

### FLY_BY_WIRE_B (FBWB) Mode (6)

**Purpose**: Altitude and airspeed hold with pilot commanding climb/descent rates and heading changes.

**Control Behavior**:
- Roll input commands turn rate rather than bank angle
- Pitch input commands climb/descent rate rather than pitch attitude
- Automatic airspeed maintenance within configured envelope
- Altitude hold when pitch stick centered
- Ground track following with wind compensation

**Key Features**:
- **Altitude Hold**: Maintains altitude when pitch stick neutral
- **Airspeed Control**: Automatic throttle management for target airspeed
- **Turn Rate Control**: Coordinated turns at pilot-commanded rates
- **Terrain Following**: Optional terrain-relative altitude maintenance

**Configuration Parameters**:
```
FBWB_ELEV_REV     # Elevator reverse for climb/descent commands
FBWB_CLIMB_RATE   # Maximum climb rate in FBWB mode (m/s)
ARSPD_FBW_MAX     # Maximum airspeed limit 
ARSPD_FBW_MIN     # Minimum airspeed limit
```

### CRUISE Mode (7)

**Purpose**: Long-range cruise flight with automatic heading and altitude maintenance, optimized for efficiency and endurance.

**Control Behavior**:
- Heading lock when rudder stick centered
- Altitude hold with automatic throttle management
- Automatic airspeed control for optimal L/D ratio
- Wind compensation for accurate ground track following
- Thermal soaring integration for gliders

**Navigation Features**:
```cpp
bool ModeCruise::get_target_heading_cd(int32_t &target_heading) const
{
    if (locked_heading) {
        target_heading = locked_heading_cd;
        return true;
    }
    return false;
}
```

**Configuration Parameters**:
```
CRUISE_HEADING_HOLD  # Heading hold time threshold (seconds)
TECS_CLMB_MAX       # Maximum climb rate for cruise optimization
TECS_SINK_MAX       # Maximum sink rate for energy management
```

### AUTO Mode (10)

**Purpose**: Fully autonomous mission execution following pre-programmed waypoints with support for complex mission commands.

**Implementation**: Located in `ArduPlane/mode_auto.cpp`

**Mission Command Support**:
- **NAV_WAYPOINT**: Standard waypoint navigation with altitude and speed control
- **NAV_TAKEOFF**: Automatic takeoff with configurable pitch angle and target altitude
- **NAV_LAND**: Precision landing with flare control and touchdown detection
- **NAV_LOITER_UNLIM**: Unlimited loitering at specified location and altitude
- **NAV_RETURN_TO_LAUNCH**: Return to home position with automatic landing

**Advanced Mission Features**:
```cpp
bool ModeAuto::_enter()
{
    // Resume mission based on MIS_AUTORESET parameter
    plane.mission.start_or_resume();
    
    // Watchdog recovery support for mission continuation
    if (hal.util->was_watchdog_armed()) {
        if (hal.util->persistent_data.waypoint_num != 0) {
            plane.mission.set_current_cmd(hal.util->persistent_data.waypoint_num);
        }
    }
    return true;
}
```

**Mission Execution Logic**:
- Sequential waypoint processing with precise navigation algorithms
- Conditional commands for mission branching and logic control
- Jump commands with loop counting for repetitive mission segments
- DO commands for camera control, servo activation, and payload operations

**Configuration Parameters**:
```
WP_RADIUS         # Waypoint acceptance radius (meters)
WP_LOITER_RAD     # Loiter circle radius (meters)  
MISSION_TIMEOUT   # Maximum time between waypoints (seconds)
```

### RTL (Return to Launch) Mode (11)

**Purpose**: Autonomous return to launch location with configurable approach patterns and automatic landing capability.

**Implementation**: Located in `ArduPlane/mode_rtl.cpp`

**RTL Sequence**:
1. **Initial Climb**: Climb to RTL altitude if below minimum height
2. **Direct Navigation**: Fly direct course to home position using L1 guidance
3. **Approach Pattern**: Configurable approach (direct, loiter, or spiral)
4. **Landing Sequence**: Automatic landing with flare and touchdown detection

**Advanced RTL Features**:
```cpp
bool ModeRTL::_enter()
{
    plane.do_RTL(plane.get_RTL_altitude_cm());
    
    // QuadPlane RTL decision logic
    if (plane.quadplane.available()) {
        if (plane.quadplane.rtl_mode == QuadPlane::RTL_MODE::QRTL_ALWAYS) {
            plane.set_mode(plane.mode_qrtl, ModeReason::QRTL_INSTEAD_OF_RTL);
            return true;
        }
    }
    return true;
}
```

**Climb Management**:
- Initial climb to RTL_ALTITUDE before turning toward home
- Bank angle limiting during climb phase for safety
- Minimum climb distance before allowing full bank authority

**Configuration Parameters**:
```
RTL_ALTITUDE      # Target altitude for RTL flight (meters)
RTL_AUTOLAND      # Automatic landing after reaching home
RTL_CLIMB_MIN     # Minimum climb before turning (meters)
RTL_RADIUS        # Loiter radius at home position (meters)
```

### LOITER Mode (12)

**Purpose**: Maintain station at current location with configurable loiter patterns and altitude control.

**Loiter Patterns**:
- **Circular Loiter**: Standard circular flight pattern with configurable radius
- **Figure-8 Loiter**: Advanced pattern for wind-independent positioning
- **Directional Loiter**: Maintain specific heading during loiter for optimal positioning

**Dynamic Loiter Control**:
- Real-time radius adjustment via GCS commands
- Altitude changes during loiter for tactical maneuvering
- Wind compensation for accurate station keeping

**Configuration Parameters**:
```
WP_LOITER_RAD     # Default loiter radius (meters)
LOITER_ALT_MIN    # Minimum loiter altitude (meters)
LOITER_ALT_MAX    # Maximum loiter altitude (meters)
```

### ACRO Mode (4)

**Purpose**: Aerobatic flight mode with rate control for advanced maneuvering and precision aerobatics.

**Control Characteristics**:
- Roll and pitch sticks command angular rates rather than attitudes
- Yaw stick controls yaw rate for coordinated aerobatic maneuvers
- No attitude limits or flight envelope protection
- Exponential rate response curves for smooth control feel

**Safety Features**:
- Automatic attitude recovery when sticks centered (configurable)
- Rate limiting to prevent structural damage from excessive G-forces
- Optional attitude lock when sticks released for training purposes

## VTOL/QuadPlane Flight Modes

ArduPlane supports hybrid VTOL aircraft through QuadPlane modes, which provide vertical flight capabilities while maintaining fixed-wing efficiency for forward flight.

### QSTABILIZE Mode (17)

**Purpose**: VTOL attitude stabilization with pilot commanding desired roll, pitch, and yaw rates.

**Implementation**: Located in `ArduPlane/mode_qstabilize.cpp`

**Control Behavior**:
- Multi-rotor attitude control using quadcopter control algorithms
- Fixed-wing surfaces provide additional stability and control authority
- Throttle stick directly commands collective thrust to VTOL motors
- Tailsitter-specific control mixing for transition aircraft

**Tailsitter Support**:
```cpp
void ModeQStabilize::set_tailsitter_roll_pitch(const float roll_input, const float pitch_input)
{
    if (plane.quadplane.tailsitter.max_roll_angle > 0) {
        plane.nav_roll_cd = plane.quadplane.tailsitter.max_roll_angle * 100.0f * roll_input;
    } else {
        plane.nav_roll_cd = roll_input * plane.quadplane.aparm.angle_max;
    }
    plane.nav_pitch_cd = pitch_input * plane.quadplane.aparm.angle_max;
}
```

**Configuration Parameters**:
```
Q_ANGLE_MAX       # Maximum attitude angle in VTOL modes (centidegrees)
Q_TAILSIT_RLL_MX  # Maximum roll angle for tailsitters (degrees)
Q_A_RAT_RLL_P     # Roll attitude control P gain
Q_A_RAT_PIT_P     # Pitch attitude control P gain
```

### QHOVER Mode (18)

**Purpose**: VTOL altitude hold with automatic position maintenance and pilot-commanded climb rates.

**Implementation**: Located in `ArduPlane/mode_qhover.cpp`

**Control Features**:
- Automatic altitude hold using barometric and GPS altitude fusion
- Pilot throttle stick commands climb/descent rates
- Automatic position hold using GPS and optical flow (if available)
- Wind compensation for stationary hover performance

**Hover Control Logic**:
```cpp
void ModeQHover::run()
{
    if (quadplane.throttle_wait) {
        // Ground idle state during startup
        quadplane.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        attitude_control->set_throttle_out(0, true, 0);
        quadplane.relax_attitude_control();
    } else {
        // Active hover with position/altitude hold
        quadplane.hold_hover(quadplane.get_pilot_desired_climb_rate_cms());
    }
}
```

**Configuration Parameters**:
```
Q_WP_SPEED_UP     # Maximum vertical climb rate (cm/s)
Q_WP_SPEED_DN     # Maximum vertical descent rate (cm/s)  
Q_WP_ACCEL_Z      # Vertical acceleration limit (cm/s²)
```

### QLOITER Mode (19)

**Purpose**: VTOL position hold with pilot-commanded horizontal movement and automatic return to center.

**Control Behavior**:
- GPS-based position hold with centimeter-level precision (with RTK)
- Pilot stick inputs command velocity in body-fixed coordinate frame
- Automatic return to loiter center when sticks released
- Altitude hold with pilot-commanded vertical rates

**Advanced Position Control**:
- EKF-based position estimation for accurate station keeping
- Wind estimation and compensation for stable hover performance
- Optical flow integration for GPS-denied environments
- Configurable loiter radius and speed limits

**Configuration Parameters**:
```
Q_LOIT_SPEED      # Maximum horizontal speed in loiter (cm/s)
Q_LOIT_ACC_MAX    # Maximum horizontal acceleration (cm/s²)
Q_LOIT_BRK_ACCEL  # Braking acceleration when sticks centered (cm/s²)
```

### QLAND Mode (20)

**Purpose**: Automatic VTOL landing with precision touchdown and motor disarm sequence.

**Landing Sequence**:
1. **Descent Phase**: Controlled descent at configured rate with position hold
2. **Ground Detection**: Multiple sensor fusion for touchdown detection
3. **Ground Contact**: Throttle reduction and attitude stabilization
4. **Motor Disarm**: Automatic disarm after confirmed landing

**Precision Landing Features**:
- Landing target detection using computer vision
- GPS-based precision landing with RTK positioning
- Sonar/lidar integration for ground proximity detection
- Wind compensation during final approach

### QRTL Mode (21)

**Purpose**: VTOL return to launch with automatic transition to vertical landing.

**QRTL Sequence**:
1. **Initial Climb**: Climb to QRTL altitude for obstacle clearance
2. **Transition to Forward Flight**: Switch to fixed-wing mode for efficient travel
3. **Approach Phase**: Return to launch location using optimal flight path
4. **VTOL Transition**: Switch back to VTOL mode near home position
5. **Precision Landing**: Vertical landing at launch location

**Hybrid Flight Integration**:
```cpp
enum class SubMode {
    climb,    // Initial climb to QRTL altitude
    RTL,      // Return to launch navigation
} submode;
```

### QACRO Mode (23)

**Purpose**: VTOL aerobatic mode with rate control for advanced multi-rotor maneuvering.

**Control Characteristics**:
- Angular rate control on all three axes
- No attitude or altitude limits for aerobatic freedom
- Manual throttle control for vertical maneuvering
- Fixed-wing surfaces disabled to prevent interference

## Flight Mode State Machine

The ArduPlane mode system implements a comprehensive state machine managing transitions between flight modes with safety validation and failsafe integration.

```mermaid
stateDiagram-v2
    [*] --> INITIALISING: Power On
    
    INITIALISING --> MANUAL: Manual Selection
    INITIALISING --> STABILIZE: Default Safe Mode
    
    MANUAL --> STABILIZE: Mode Switch
    MANUAL --> FBWA: Fly-by-Wire Request
    MANUAL --> ACRO: Aerobatic Mode
    
    STABILIZE --> MANUAL: Manual Override
    STABILIZE --> FBWA: Assistant Mode
    STABILIZE --> AUTO: Mission Start
    STABILIZE --> RTL: Return Home
    
    FBWA --> FBWB: Advanced FBW
    FBWA --> CRUISE: Long Range
    FBWA --> AUTO: Mission Mode
    FBWA --> RTL: Emergency RTL
    
    FBWB --> CRUISE: Efficiency Mode
    FBWB --> LOITER: Station Keep
    FBWB --> AUTO: Mission Mode
    
    CRUISE --> LOITER: Hold Position
    CRUISE --> AUTO: Mission Resume
    CRUISE --> THERMAL: Soaring Mode
    
    AUTO --> RTL: Mission Complete
    AUTO --> LOITER: Mission Pause
    AUTO --> GUIDED: External Control
    
    RTL --> MANUAL: Manual Recovery
    RTL --> AUTO: Mission Resume
    RTL --> [*]: Landing Complete
    
    LOITER --> AUTO: Mission Resume
    LOITER --> RTL: Return Home
    LOITER --> GUIDED: GCS Control
    
    note right of AUTO
        Mission execution with
        waypoint navigation and
        complex mission commands
    end note
    
    note right of RTL
        Autonomous return with
        configurable approach
        patterns and landing
    end note
```

### VTOL Mode Transitions

```mermaid
stateDiagram-v2
    [*] --> QSTABILIZE: VTOL Startup
    
    QSTABILIZE --> QHOVER: Altitude Control
    QSTABILIZE --> QACRO: Aerobatic Mode
    QSTABILIZE --> FBWA: Forward Transition
    
    QHOVER --> QLOITER: Position Control
    QHOVER --> QLAND: Landing Sequence
    QHOVER --> STABILIZE: Fixed Wing Transition
    
    QLOITER --> QHOVER: Altitude Only
    QLOITER --> QRTL: Return Home
    QLOITER --> AUTO: Mission Mode
    
    QRTL --> QLAND: Final Approach
    QRTL --> RTL: Fixed Wing RTL
    
    QLAND --> [*]: Landing Complete
    
    STABILIZE --> QSTABILIZE: VTOL Transition
    FBWA --> QHOVER: Vertical Mode
    AUTO --> QRTL: VTOL Return
    RTL --> QRTL: VTOL RTL Switch
    
    note right of QRTL
        Hybrid return-to-launch
        with optimal flight path
        and vertical landing
    end note
    
    note left of QLAND
        Precision vertical landing
        with ground detection and
        automatic disarm sequence
    end note
```

## Mode Transition Logic

### Pre-flight Mode Validation

Each flight mode implements pre-arm checks to ensure safe operation:

```cpp
bool Mode::pre_arm_checks(size_t buflen, char *buffer) const
{
    // Base class performs common checks
    return _pre_arm_checks(buflen, buffer);
}

// Mode-specific implementation example
bool ModeAuto::_pre_arm_checks(size_t buflen, char *buffer) const
{
    if (!plane.mission.num_commands()) {
        hal.util->snprintf(buffer, buflen, "No mission loaded");
        return false;
    }
    return true;
}
```

### Failsafe Mode Transitions

ArduPlane implements hierarchical failsafe systems that automatically transition between modes based on system health:

| Failsafe Condition | Trigger | Default Action | Configurable Options |
|-------------------|---------|----------------|-------------------|
| **RC Signal Loss** | No RC input for >3 seconds | Continue current mode | RTL, FBWA, Auto-land |
| **GCS Communication Loss** | No heartbeat for >5 seconds | Continue mission | RTL, Loiter, Auto-land |
| **GPS Signal Loss** | No GPS fix for >20 seconds | Continue current mode | RTL (if position known) |
| **Battery Critical** | Voltage below threshold | Immediate RTL | Auto-land, Continue |
| **Geofence Breach** | Outside defined boundaries | RTL or guided return | Loiter, Continue |

### Mode Entry Conditions

Each mode validates entry conditions to ensure safe transitions:

```cpp
// Example: AUTO mode entry validation
bool ModeAuto::_enter()
{
    // Check for valid mission
    if (!plane.mission.num_commands()) {
        return false;
    }
    
    // QuadPlane takeoff validation
    if (plane.quadplane.available() && 
        plane.previous_mode == &plane.mode_guided &&
        quadplane.guided_wait_takeoff_on_mode_enter) {
        if (!plane.mission.starts_with_takeoff_cmd()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Takeoff waypoint required");
            return false;
        }
    }
    
    return true;
}
```

## Configuration Parameters

### Core Flight Mode Parameters

| Parameter | Range | Description | Default |
|-----------|-------|-------------|---------|
| `FLTMODE1` - `FLTMODE6` | 0-26 | Flight mode assignments for mode switch positions | Various |
| `FLTMODE_CH` | 5-8 | RC channel for flight mode selection | 8 |
| `INITIAL_MODE` | 0-26 | Default mode on startup | 0 (MANUAL) |

### Fixed-Wing Control Parameters

| Parameter | Range | Description | Default |
|-----------|-------|-------------|---------|
| `ROLL_LIMIT_DEG` | 0-90 | Maximum bank angle limit (degrees) | 45 |
| `PTCH_LIM_MAX_DEG` | 0-45 | Maximum pitch up limit (degrees) | 20 |
| `PTCH_LIM_MIN_DEG` | -45-0 | Maximum pitch down limit (degrees) | -25 |
| `ARSPD_FBW_MIN` | 5-100 | Minimum airspeed for fly-by-wire modes (m/s) | 10 |
| `ARSPD_FBW_MAX` | 5-100 | Maximum airspeed for fly-by-wire modes (m/s) | 20 |

### VTOL/QuadPlane Parameters

| Parameter | Range | Description | Default |
|-----------|-------|-------------|---------|
| `Q_ENABLE` | 0-2 | QuadPlane enable (0=disable, 1=enable, 2=auto) | 0 |
| `Q_ANGLE_MAX` | 1000-8000 | Maximum attitude angle in VTOL modes (centidegrees) | 4500 |
| `Q_WP_SPEED_UP` | 10-1000 | Maximum vertical climb rate (cm/s) | 250 |
| `Q_WP_SPEED_DN` | 10-500 | Maximum vertical descent rate (cm/s) | 150 |
| `Q_RTL_ALT` | 0-200 | QRTL altitude (meters) | 15 |

### Navigation Parameters

| Parameter | Range | Description | Default |
|-----------|-------|-------------|---------|
| `WP_RADIUS` | 1-1000 | Waypoint acceptance radius (meters) | 30 |
| `WP_LOITER_RAD` | 10-1000 | Default loiter radius (meters) | 60 |
| `RTL_ALTITUDE` | 0-40000 | RTL flight altitude (meters) | 100 |
| `RTL_AUTOLAND` | 0-2 | Automatic landing after RTL | 0 |

## Safety Considerations

### Pre-flight Validation

Before engaging any autonomous mode, operators must verify:

1. **Mission Validation**: Ensure uploaded missions have valid waypoints and altitudes
2. **Sensor Health**: Verify GPS lock, compass calibration, and airspeed sensor operation
3. **Control Surface Check**: Confirm proper servo movement and control response
4. **Failsafe Configuration**: Test RC failsafe and verify failsafe mode settings
5. **Geofence Setup**: Configure appropriate boundaries for operating area

### Emergency Procedures

| Emergency Condition | Immediate Action | Recovery Procedure |
|-------------------|-----------------|-------------------|
| **Loss of Control** | Switch to MANUAL mode | Hand-fly aircraft to safe altitude and location |
| **Navigation Failure** | Engage STABILIZE mode | Maintain visual orientation, navigate manually |
| **Engine Failure** | Activate best glide mode | Configure for emergency landing, find suitable field |
| **Communication Loss** | Monitor failsafe action | Prepare for autonomous RTL or manual recovery |

### Operating Limitations

Each flight mode has specific operational limitations:

- **MANUAL**: No flight envelope protection, requires skilled pilot
- **STABILIZE**: Limited to attitude control, no navigation assistance  
- **FBWA/FBWB**: Requires functional airspeed sensor for proper operation
- **AUTO**: Depends on GPS accuracy and mission programming quality
- **VTOL Modes**: Higher power consumption, limited flight endurance

### Weather Considerations

| Condition | Recommended Modes | Modes to Avoid |
|-----------|------------------|---------------|
| **High Winds** | STABILIZE, FBWA with reduced gains | MANUAL, ACRO |
| **Turbulence** | AUTO with increased WP_RADIUS | Precision hover modes |
| **Poor Visibility** | AUTO, RTL with good GPS | MANUAL, visual modes |
| **Precipitation** | Avoid flight or use AUTO with weather routing | Any manual modes |

## Troubleshooting

### Common Mode Transition Issues

**Problem**: Mode switch not responding
- **Cause**: RC channel assignment incorrect
- **Solution**: Verify FLTMODE_CH parameter matches physical switch channel

**Problem**: Cannot arm in AUTO mode  
- **Cause**: Missing or invalid mission
- **Solution**: Upload valid mission with takeoff command

**Problem**: VTOL modes unavailable
- **Cause**: QuadPlane not enabled
- **Solution**: Set Q_ENABLE=1 and configure VTOL parameters

### Performance Optimization

**Fixed-Wing Efficiency**:
- Tune TECS controller for optimal speed/altitude coupling
- Configure L1 navigation parameters for smooth waypoint tracking
- Optimize cruise airspeed for maximum endurance or range

**VTOL Performance**:
- Balance attitude controller gains for stability vs responsiveness
- Configure motor outputs for optimal hover efficiency
- Tune position controller for precision vs power consumption

### Parameter Tuning Guidelines

1. **Start with Default Values**: Use factory defaults as baseline
2. **Incremental Changes**: Make small adjustments and test thoroughly
3. **Log Analysis**: Use flight data logs to validate parameter changes
4. **Environmental Testing**: Verify performance across operating conditions
5. **Safety Margins**: Maintain conservative settings for operational safety

This comprehensive documentation provides operators and developers with detailed understanding of ArduPlane's flight mode system, enabling safe and effective operation across diverse mission requirements and aircraft configurations.