# ArduSub Flight Modes Documentation

## Overview

ArduSub implements a comprehensive set of flight modes designed specifically for underwater vehicle operations, providing varying levels of autonomy and control characteristics. Each mode offers distinct capabilities for different operational scenarios, from direct manual control to fully autonomous mission execution with underwater-specific behaviors including depth control, buoyancy management, and 6-degree-of-freedom (6DOF) motion control.

**Source Code References:**
- `ArduSub/mode.h` - Mode class definitions and interfaces
- `ArduSub/mode.cpp` - Core mode management and switching logic
- `ArduSub/mode_*.cpp` - Individual mode implementations

## Flight Mode Architecture

### Mode Base Class Structure

```mermaid
graph TB
    subgraph "Mode Class Hierarchy"
        A[Mode Base Class] --> B[ModeManual]
        A --> C[ModeStabilize]
        A --> D[ModeAlthold]
        A --> E[ModeGuided]
        A --> F[ModeAuto]
        A --> G[ModePoshold]
        A --> H[ModeSurface]
        A --> I[ModeMotordetect]
        A --> J[ModeCircle]
        A --> K[ModeSurftrak]
        
        D --> K
        D --> G
        E --> F
    end
    
    subgraph "Core Interfaces"
        L[init() - Mode initialization]
        M[run() - Control loop execution]
        N[requires_GPS() - GPS requirement]
        O[requires_altitude() - Depth sensor requirement]
        P[allows_arming() - Safety validation]
    end
    
    A --> L
    A --> M
    A --> N
    A --> O
    A --> P
```

### Mode Transition State Machine

```mermaid
stateDiagram-v2
    [*] --> MANUAL: Initial startup
    
    MANUAL --> STABILIZE: Enable attitude stabilization
    MANUAL --> MOTOR_DETECT: Motor configuration mode
    
    STABILIZE --> ALT_HOLD: Add depth control
    STABILIZE --> MANUAL: Disable stabilization
    
    ALT_HOLD --> POSHOLD: Add position control (GPS required)
    ALT_HOLD --> SURFACE: Emergency surface
    ALT_HOLD --> SURFTRAK: Seafloor tracking
    ALT_HOLD --> STABILIZE: Remove depth control
    
    POSHOLD --> GUIDED: External control
    POSHOLD --> AUTO: Mission execution
    POSHOLD --> ALT_HOLD: Disable position hold
    
    GUIDED --> AUTO: Mission takeover
    GUIDED --> POSHOLD: Manual override
    
    AUTO --> POSHOLD: Mission complete/abort
    AUTO --> SURFACE: Emergency surface
    
    SURFACE --> ALT_HOLD: Surface reached
    
    SURFTRAK --> ALT_HOLD: Disable seafloor tracking
    
    MOTOR_DETECT --> MANUAL: Detection complete
    
    CIRCLE --> POSHOLD: Manual override
    
    note right of AUTO
        Requires GPS lock and
        valid mission data
    end note
    
    note right of POSHOLD
        Requires GPS lock and
        position estimate
    end note
```

## Flight Mode Detailed Documentation

### 1. MANUAL Mode

**Purpose:** Direct pilot control with no vehicle assistance or stabilization - raw pilot inputs are passed directly to thrusters.

**Safety Criticality:** High - No automatic corrections or failsafes active

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Manual mode with direct thruster control
 * 
 * @details Sets neutral control positions and disables all stabilization
 *          systems. Position control target set to zero for telemetry reporting.
 * 
 * @param ignore_checks Safety check bypass flag (unused in manual mode)
 * @return true Always succeeds - no prerequisites for manual mode
 * 
 * @note Manual mode can be entered in any vehicle state
 * @warning All pilot safety systems disabled - pilot has full responsibility
 */
bool ModeManual::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode_manual.cpp:4-13`

#### Control Characteristics
- **Attitude Control:** None - raw pilot inputs
- **Depth Control:** None - direct throttle control
- **Position Control:** None - pilot controls all movement
- **Yaw Control:** Direct yaw input with configurable scaling
- **Thruster Mapping:** 
  - Roll: Direct channel input to roll thrusters
  - Pitch: Direct channel input to pitch thrusters  
  - Yaw: Scaled by `ACRO_YAW_P` parameter for rate control
  - Throttle: Normalized to 0.0-1.0 range for vertical thrusters
  - Forward/Lateral: Direct input for translational movement

#### Parameter Dependencies
| Parameter | Function | Default | Safety Impact |
|-----------|----------|---------|---------------|
| `ACRO_YAW_P` | Yaw input scaling factor | 4.5 | Controls yaw response sensitivity |
| `THR_FILT` | Throttle filtering | 0.0 | Smooths vertical control response |

#### Operational Considerations
- **Best Use Cases:** Vehicle testing, advanced pilot operations, emergency manual override
- **Limitations:** No stability assistance, requires experienced pilot
- **Safety Notes:** Vehicle may become unstable without pilot skill, no automatic depth limiting

### 2. STABILIZE Mode

**Purpose:** Attitude stabilization with manual depth control - provides stable platform while pilot controls depth and translation.

**Safety Criticality:** Medium - Attitude stabilization prevents uncontrolled rotation

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Stabilize mode with attitude stabilization
 * 
 * @details Activates attitude control system while maintaining manual depth control.
 *          Records initial pilot heading for yaw hold functionality.
 * 
 * @param ignore_checks Safety check bypass flag (unused)
 * @return true Always succeeds - no sensors required beyond IMU
 * 
 * @note IMU must be healthy for proper attitude control
 * @warning Depth control remains manual - pilot must maintain safe depth
 */
bool ModeStabilize::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode_stabilize.cpp:4-11`

#### Control Characteristics
- **Attitude Control:** Full 3-axis stabilization with pilot angle inputs
- **Depth Control:** Manual throttle control by pilot
- **Position Control:** None - vehicle will drift with currents
- **Yaw Control:** Rate control with heading hold when stick centered
- **Heading Hold Logic:** 250ms settling time after pilot yaw input stops

#### Advanced Features
- **Pilot Angle Limits:** Constrained by `ANGLE_MAX` parameter for safety
- **Yaw Rate Control:** Smooth transition between rate control and heading hold
- **Attitude Recovery:** Automatic leveling assistance when configured

#### Parameter Dependencies
| Parameter | Function | Default | Safety Impact |
|-----------|----------|---------|---------------|
| `ANGLE_MAX` | Maximum roll/pitch angle | 4500 (45°) | Prevents extreme attitudes |
| `THR_FILT` | Throttle response filtering | 0.0 | Smooths depth control |

#### Control Loop Implementation
```cpp
/**
 * @brief Main stabilize mode control loop
 * 
 * @details Executes at 100Hz minimum:
 *          1. Convert pilot inputs to target angles
 *          2. Apply yaw rate control or heading hold
 *          3. Execute attitude controller with targets
 *          4. Apply manual throttle and translation commands
 * 
 * @note Heading hold engages after 250ms without yaw input
 * @warning Manual depth control requires constant pilot attention
 */
void ModeStabilize::run();
```

**Source Implementation:** `ArduSub/mode_stabilize.cpp:13-69`

### 3. ALT_HOLD Mode (Depth Hold)

**Purpose:** Attitude and depth stabilization - pilot controls horizontal movement while vehicle maintains depth automatically.

**Safety Criticality:** Medium-High - Automatic depth control with surface/bottom protection

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Altitude Hold mode with depth control
 * 
 * @details Activates barometer-based depth control system with configurable
 *          vertical speeds and acceleration limits. Requires functional
 *          barometer for depth sensing.
 * 
 * @param ignore_checks Safety check bypass flag
 * @return true if barometer functional, false otherwise
 * 
 * @note Barometer health checked via control_check_barometer()
 * @warning Mode initialization fails without functional depth sensor
 */
bool ModeAlthold::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode_althold.cpp:4-20`

#### Control Characteristics
- **Attitude Control:** Full stabilization as in Stabilize mode
- **Depth Control:** Automatic depth hold with pilot climb rate inputs
- **Position Control:** None - horizontal drift allowed
- **Surface Protection:** Automatic throttle limiting near surface
- **Bottom Detection:** Automatic depth adjustment when at bottom

#### Depth Control Algorithm
```cpp
/**
 * @brief Depth control implementation with surface/bottom protection
 * 
 * @details Advanced depth control features:
 *          - Surface throttle limiting based on distance to surface
 *          - Automatic depth hold when pilot input neutral
 *          - Bottom avoidance with 10cm clearance
 *          - Configurable climb/descent rates
 * 
 * @note Uses barometer and surface detection for safety
 * @warning Surface depth parameter must be properly calibrated
 */
void ModeAlthold::control_depth();
```

**Source Implementation:** `ArduSub/mode_althold.cpp:106-128`

#### Advanced Safety Features
- **Surface Throttle Limiting:** Reduces maximum throttle near surface to prevent broaching
- **Automatic Depth Targets:**
  - Surface detection: Target set to 5cm below surface
  - Bottom detection: Target set to 10cm above bottom
- **Depth Rate Limiting:** Configurable ascent/descent rates for safety

#### Parameter Dependencies
| Parameter | Function | Default | Safety Impact |
|-----------|----------|---------|---------------|
| `PILOT_SPEED_UP` | Maximum ascent rate (cm/s) | 500 | Limits rapid ascent |
| `PILOT_SPEED_DN` | Maximum descent rate (cm/s) | 500 | Limits rapid descent |
| `PILOT_ACCEL_Z` | Vertical acceleration (cm/s²) | 250 | Controls depth response |
| `SURFACE_DEPTH` | Surface reference depth (cm) | -20 | Critical for surface detection |
| `SURFACE_MAX_THROTTLE` | Throttle limit at surface (%) | 20 | Prevents surface breach |

### 4. POSHOLD Mode (Position Hold)

**Purpose:** Full 3D position and attitude hold - vehicle maintains position using GPS while pilot can override with minimal inputs.

**Safety Criticality:** High - GPS-dependent autonomous position control

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Position Hold mode with GPS position locking
 * 
 * @details Requires valid GPS position estimate for initialization.
 *          Sets up horizontal and vertical position controllers with
 *          configurable speeds and accelerations.
 * 
 * @param ignore_checks Safety check bypass flag
 * @return false if GPS position unavailable, true if successful
 * 
 * @note Requires position_ok() validation for GPS health
 * @warning Mode fails without adequate GPS signal quality
 */
bool ModePoshold::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode_poshold.cpp:10-35`

#### Control Characteristics
- **Attitude Control:** Full stabilization with GPS-assisted position hold
- **Depth Control:** Automatic depth hold inherited from ALT_HOLD mode
- **Position Control:** GPS-based horizontal position hold with pilot override
- **Current Compensation:** Automatic correction for underwater currents
- **Pilot Override:** Proportional stick input for position adjustment

#### Horizontal Control Algorithm
```cpp
/**
 * @brief Horizontal position control with pilot override capability
 * 
 * @details Implements position hold with pilot rate inputs:
 *          1. Convert pilot stick inputs to body-frame rates
 *          2. Transform to earth-frame velocity commands
 *          3. Execute position controller with velocity inputs
 *          4. Convert position control outputs back to thruster commands
 * 
 * @note GPS position quality continuously monitored
 * @warning Falls back to manual control if GPS fails during operation
 */
void ModePoshold::control_horizontal();
```

**Source Implementation:** `ArduSub/mode_poshold.cpp:99-132`

#### GPS Requirements and Failsafe
- **Minimum GPS Quality:** HDOP < 2.0, minimum 6 satellites
- **Position Accuracy:** Typically 2-5m horizontal accuracy
- **GPS Failsafe:** Automatic fallback to manual control if position lost
- **Recovery Procedure:** Position controller reinitializes when GPS restored

#### Parameter Dependencies
| Parameter | Function | Default | Safety Impact |
|-----------|----------|---------|---------------|
| `PILOT_SPEED` | Horizontal movement speed (cm/s) | 500 | Controls position override rate |
| `PILOT_ACCEL_Z` | Horizontal acceleration (cm/s²) | 250 | Position response characteristics |
| GPS quality parameters | Position accuracy requirements | Various | Critical for position hold accuracy |

### 5. GUIDED Mode

**Purpose:** External computer control interface - allows companion computers or ground control stations to command vehicle movements programmatically.

**Safety Criticality:** High - External system control requires robust validation

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Guided mode for external control systems
 * 
 * @details Sets up guided mode for external computer control with multiple
 *          control options: position targets, velocity commands, attitude
 *          control, or combined position-velocity control.
 * 
 * @param ignore_checks Safety check bypass flag
 * @return false if position estimate unavailable, true if successful
 * 
 * @note Requires valid position estimate unless ignore_checks set
 * @warning External system must send regular updates to prevent timeout
 */
bool ModeGuided::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode_guided.cpp:32-41`

#### Control Sub-Modes

##### Position Control (Guided_WP)
- **Function:** Navigate to specified 3D waypoints
- **Input:** Target position in NED coordinates
- **Behavior:** Smooth trajectory generation with configurable speeds
- **Timeout:** No automatic timeout - holds position until new command

##### Velocity Control (Guided_Velocity)
- **Function:** Maintain specified velocity vector
- **Input:** Velocity commands in body or earth frame
- **Behavior:** Direct velocity control with pilot yaw override
- **Timeout:** 3 seconds without updates reverts to position hold

##### Position-Velocity Control (Guided_PosVel)
- **Function:** Combined position and velocity commands
- **Input:** Simultaneous position target and velocity vector
- **Behavior:** Advanced trajectory control for smooth motion
- **Timeout:** 3 seconds without updates reverts to position hold

##### Attitude Control (Guided_Angle)
- **Function:** Direct attitude and climb rate control
- **Input:** Quaternion attitude and vertical velocity
- **Behavior:** Low-level attitude control for advanced applications
- **Timeout:** 1 second without updates triggers safety response

#### Safety and Timeout Management
```cpp
/**
 * @brief Guided mode safety limits and timeout validation
 * 
 * @details Implements multiple safety mechanisms:
 *          - Timeout detection for external command streams
 *          - Altitude limits (minimum/maximum depth bounds)
 *          - Horizontal position limits from start location
 *          - Automatic fallback to safe modes on limit violations
 * 
 * @return true if within all safety limits, false if violated
 * 
 * @note Safety limits configurable via guided_limit_set()
 * @warning Limit violations trigger immediate safety response
 */
bool ModeGuided::guided_limit_check();
```

**Source Implementation:** Distributed across `ArduSub/mode_guided.cpp`

#### Parameter Dependencies
| Parameter | Function | Default | Safety Impact |
|-----------|----------|---------|---------------|
| `WP_YAW_BEHAVIOR` | Yaw control behavior | 0 | Determines automatic yaw control |
| Timeout values | Command stream timeouts | 1-3s | Critical for external system safety |
| Speed/acceleration limits | Motion constraints | Various | Controls guided mode response |

### 6. AUTO Mode

**Purpose:** Autonomous mission execution - executes predefined mission commands with full waypoint navigation and conditional logic.

**Safety Criticality:** Very High - Fully autonomous operation with mission-critical navigation

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Auto mode for mission execution
 * 
 * @details Requires valid GPS position and uploaded mission for initialization.
 *          Initializes waypoint controller and starts/resumes mission based
 *          on MIS_RESTART parameter configuration.
 * 
 * @param ignore_checks Safety check bypass flag
 * @return false if no GPS position or mission, true if successful
 * 
 * @note Validates both position_ok() and mission.present()
 * @warning Mission must be validated before mode entry
 */
bool ModeAuto::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode_auto.cpp:10-32`

#### Mission Execution Sub-Modes

##### Auto_WP (Waypoint Navigation)
- **Function:** Navigate to mission waypoints with specified parameters
- **Features:** 3D waypoint navigation, speed control, loiter time
- **Safety:** Automatic terrain avoidance, depth limiting
- **Failure Response:** Mission abort or alternative waypoint

##### Auto_Loiter (Position Hold)
- **Function:** Hold position at current location during mission
- **Features:** Dynamic position hold, current compensation
- **Applications:** Sensor data collection, payload operations
- **Duration:** Configurable loiter time or indefinite hold

##### Auto_Circle (Circular Flight Pattern)
- **Function:** Execute circular flight patterns around specified center
- **Parameters:** Radius, direction (clockwise/counterclockwise), altitude
- **Applications:** Survey operations, inspection patterns
- **Safety:** Collision avoidance, depth monitoring

##### Auto_NavGuided (External Navigation)
- **Function:** Hand off navigation to external system during mission
- **Interface:** MAVLink guided mode integration within mission
- **Applications:** Advanced path planning, obstacle avoidance
- **Safety:** Timeout protection, automatic mission resume

##### Auto_TerrainRecover (Terrain Following)
- **Function:** Automatic terrain following and obstacle avoidance
- **Sensors:** Rangefinder, sonar, terrain databases
- **Behavior:** Maintain specified distance from seafloor/obstacles
- **Safety:** Emergency ascent on sensor failure

#### Mission Command Support
ArduSub AUTO mode supports comprehensive MAVLink mission commands:

| Command Type | Function | Underwater Specific |
|--------------|----------|-------------------|
| `NAV_WAYPOINT` | Navigate to 3D position | Depth control, current compensation |
| `NAV_LOITER_UNLIM` | Loiter indefinitely | Position hold with depth |
| `NAV_LOITER_TIME` | Loiter for specified time | Time-based operations |
| `NAV_RETURN_TO_LAUNCH` | Return to start position | Surface or configured depth |
| `DO_CHANGE_SPEED` | Modify navigation speed | Horizontal and vertical speeds |
| `DO_SET_ROI` | Point camera/vehicle at target | 3D pointing with depth |
| `CONDITION_*` | Conditional mission logic | Depth, time, distance conditions |

#### Safety and Error Handling
- **GPS Loss:** Automatic dead reckoning or surface procedures
- **Mission Validation:** Pre-flight mission analysis and validation
- **Geofencing:** Automatic mission abort on boundary violations
- **Emergency Procedures:** RTL, surface, or loiter on critical failures
- **Mission Monitoring:** Continuous progress tracking and error detection

### 7. SURFACE Mode

**Purpose:** Emergency surface procedure - automatically ascend to surface while maintaining horizontal position control for pilot.

**Safety Criticality:** Very High - Emergency safety mode for rapid ascent

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Surface mode for emergency ascent procedures
 * 
 * @details Detects barometer availability and configures appropriate ascent
 *          strategy. With barometer: controlled ascent to surface depth.
 *          Without barometer: fixed throttle ascent with pilot control.
 * 
 * @param ignore_checks Safety check bypass flag (unused)
 * @return true Always succeeds - designed for emergency use
 * 
 * @note Barometer availability affects ascent control strategy
 * @warning Mode designed for emergency use - may override normal depth limits
 */
bool ModeSurface::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode_surface.cpp:4-17`

#### Surface Control Strategies

##### Barometer-Assisted Surface
- **Control Method:** Closed-loop depth control to surface reference
- **Target Depth:** Configured surface depth parameter
- **Ascent Rate:** Configurable maximum ascent rate for safety
- **Transition:** Automatic switch to ALT_HOLD when surface reached
- **Safety:** Controlled ascent prevents rapid decompression

##### No-Barometer Surface
- **Control Method:** Fixed throttle output for consistent ascent
- **Throttle Setting:** Configurable via `SURFACE_NOBARO_THRUST` parameter
- **Pilot Control:** Full horizontal control maintained during ascent
- **Safety:** Conservative throttle setting prevents surface breach

#### Surface Detection Logic
```cpp
/**
 * @brief Surface detection and mode transition logic
 * 
 * @details Monitors surface detection flag and automatically transitions
 *          to altitude hold mode when surface conditions detected.
 *          Provides controlled ascent with pilot horizontal override.
 * 
 * @note Surface detection via ap.at_surface flag
 * @warning Automatic mode transition when surface reached
 */
void ModeSurface::run();
```

**Source Implementation:** `ArduSub/mode_surface.cpp:19-63`

#### Parameter Dependencies
| Parameter | Function | Default | Safety Impact |
|-----------|----------|---------|---------------|
| `SURFACE_NOBARO_THRUST` | No-barometer throttle (%) | 50 | Emergency ascent rate |
| `PILOT_SPEED_UP` | Maximum ascent rate (cm/s) | 500 | Controls surface approach speed |
| `SURFACE_DEPTH` | Surface reference depth (cm) | -20 | Target depth for surface operations |

### 8. MOTOR_DETECT Mode

**Purpose:** Automatic motor direction detection and configuration - systematically tests each thruster to determine correct rotation direction.

**Safety Criticality:** High - Automated system testing requires careful monitoring

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Motor Detection mode for thruster configuration
 * 
 * @details Resets detection state machine to begin systematic testing
 *          of all enabled thrusters. Mode designed for initial vehicle
 *          setup and configuration validation.
 * 
 * @param ignore_checks Safety check bypass flag (unused)
 * @return true Always succeeds for configuration purposes
 * 
 * @note Vehicle must be armed for thruster testing
 * @warning Requires stable, clear water environment for accurate detection
 */
bool ModeMotordetect::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode_motordetect.cpp:48-54`

#### Detection State Machine

```mermaid
stateDiagram-v2
    [*] --> STANDBY: Mode activated
    
    STANDBY --> SETTLING: Begin detection sequence
    
    SETTLING --> THRUSTING: Vehicle stable for 500ms
    SETTLING --> SETTLING: Gyro motion detected
    
    THRUSTING --> DETECTING: 500ms thrust complete
    
    DETECTING --> SETTLING: Good result - next motor
    DETECTING --> SETTLING: Bad result - try opposite direction  
    DETECTING --> DONE: Second bad result - detection failed
    DETECTING --> DONE: All motors tested successfully
    
    DONE --> [*]: Return to previous mode
    
    note right of SETTLING
        Waits for gyro product < 0.01
        plus 500ms settling time
    end note
    
    note right of THRUSTING
        Applies 300 PWM offset
        in UP or DOWN direction
    end note
    
    note right of DETECTING
        Analyzes gyro response:
        Roll > ±0.4, Pitch > ±0.4
        Yaw > ±0.5 rad/s
    end note
```

#### Detection Algorithm
```cpp
/**
 * @brief Motor direction detection through gyroscopic response analysis
 * 
 * @details Systematic detection process for each motor:
 *          1. Wait for vehicle stability (gyro product < 0.01)
 *          2. Apply calibrated thrust for 500ms
 *          3. Analyze gyroscopic response in roll, pitch, yaw
 *          4. Compare with expected motor angular factors
 *          5. Save correct/reversed direction to parameters
 *          6. Repeat for all enabled motors
 * 
 * @note Requires clear water and stable platform for accurate results
 * @warning False detection possible in confined spaces or strong currents
 */
void ModeMotordetect::run();
```

**Source Implementation:** `ArduSub/mode_motordetect.cpp:56-174`

#### Detection Validation Criteria
- **Roll Response:** ±0.4 rad/s threshold for roll thrusters
- **Pitch Response:** ±0.4 rad/s threshold for pitch thrusters  
- **Yaw Response:** ±0.5 rad/s threshold for yaw thrusters
- **Settling Requirement:** Gyro magnitude < 0.01 for 500ms
- **Thrust Duration:** 500ms consistent thrust application
- **Direction Testing:** Both positive and negative thrust directions

#### Safety Considerations
- **Environment:** Requires stable, open water environment
- **Monitoring:** Pilot must monitor detection process for safety
- **Failure Handling:** Detection failure requires manual configuration
- **Recovery:** Automatic disarm and mode switch on completion

### 9. SURFTRAK Mode (Surface Tracking)

**Purpose:** Maintain constant distance from seafloor using rangefinder - enables bottom-following operations with configurable clearance.

**Safety Criticality:** High - Terrain following requires reliable rangefinder data

#### Initialization Behavior
```cpp
/**
 * @brief Initialize Surface Tracking mode for seafloor following
 * 
 * @details Inherits depth control from ALT_HOLD mode while adding
 *          rangefinder-based bottom tracking capability. Requires
 *          functional rangefinder for terrain following operations.
 * 
 * @param ignore_checks Safety check bypass flag
 * @return Result of parent ALT_HOLD initialization
 * 
 * @note Extends ALT_HOLD with rangefinder integration
 * @warning Requires reliable rangefinder data for safe operation
 */
bool ModeSurftrak::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode.h:227` (constructor and interface)

#### Range Control Algorithm
The SURFTRAK mode implements sophisticated range control that maintains a constant distance from the seafloor:

- **Range Target:** Configurable target distance from bottom
- **Pilot Override:** Pilot can adjust target range with depth stick
- **Surface Offset Tracking:** Maintains relative position to seafloor
- **Safety Limits:** Prevents excessive descent or ascent beyond safe limits

#### Integration with Altitude Hold
SURFTRAK mode inherits all altitude hold functionality while adding:
- **Rangefinder Integration:** Primary control reference from bottom distance
- **Dual Control Mode:** Barometer backup for rangefinder failure
- **Automatic Fallback:** Returns to barometer control if rangefinder fails
- **Terrain Adaptation:** Follows bottom contours automatically

#### Parameter Dependencies
| Parameter | Function | Default | Safety Impact |
|-----------|----------|---------|---------------|
| `RANGEFINDER_*` | Rangefinder configuration | Various | Critical for bottom detection |
| Range target settings | Target distance from bottom | Configurable | Operational clearance |
| Inherited ALT_HOLD parameters | Depth control backup | Various | Fallback safety system |

### 10. CIRCLE Mode

**Purpose:** Automated circular flight pattern - maintains circular motion around a specified center point with configurable radius and direction.

**Safety Criticality:** Medium-High - GPS-dependent autonomous circular navigation

#### Initialization and Control
```cpp
/**
 * @brief Initialize Circle mode for automated circular flight patterns
 * 
 * @details Sets up circular flight pattern with configurable parameters:
 *          radius, center point, direction (CW/CCW), and altitude.
 *          Requires GPS position lock for accurate circle navigation.
 * 
 * @param ignore_checks Safety check bypass flag
 * @return false if GPS unavailable, true if successful
 * 
 * @note Requires valid GPS position and altitude estimates
 * @warning Circle parameters must be validated for safe operation
 */
bool ModeCircle::init(bool ignore_checks);
```

**Source Implementation:** `ArduSub/mode.h:372-392` (interface definition)

#### Circle Control Characteristics
- **Center Point:** Configurable center position for circular motion
- **Radius:** Variable radius from 1m to maximum configured distance
- **Direction:** Clockwise or counter-clockwise motion
- **Speed:** Configurable tangential velocity around circle
- **Altitude:** Maintains specified depth during circular motion
- **Entry Behavior:** Smooth approach to circle edge before beginning pattern

## Mode Transition Safety and Validation

### Pre-Mode Change Validation

```cpp
/**
 * @brief Mode change validation and safety checking system
 * 
 * @details Comprehensive validation before mode transitions:
 *          1. GPS requirement validation for GPS-dependent modes
 *          2. Altitude sensor validation for depth-control modes  
 *          3. Mode-specific initialization checks
 *          4. Safety interlock validation
 *          5. Parameter consistency verification
 * 
 * @param mode Target flight mode number
 * @param reason Reason code for mode change logging
 * @return true if mode change successful, false if validation failed
 * 
 * @note All mode changes logged for analysis and debugging
 * @warning Failed mode changes trigger error logging and notifications
 */
bool Sub::set_mode(Mode::Number mode, ModeReason reason);
```

**Source Implementation:** `ArduSub/mode.cpp:74-132`

### Mode Change Safety Matrix

| From Mode | To Mode | Prerequisites | Safety Checks | Failure Response |
|-----------|---------|---------------|---------------|------------------|
| Any | MANUAL | None | Always allowed | None - Emergency override |
| Any | STABILIZE | IMU healthy | Attitude system functional | Revert to MANUAL |
| STABILIZE | ALT_HOLD | Barometer OK | Depth sensor validation | Remain in STABILIZE |
| ALT_HOLD | POSHOLD | GPS lock | Position estimate valid | Remain in ALT_HOLD |
| POSHOLD | GUIDED | GPS lock | External system connected | Revert to POSHOLD |
| GUIDED | AUTO | GPS + Mission | Mission validation | Revert to GUIDED |
| Any | SURFACE | None | Emergency mode - always allowed | None |

### Emergency Mode Transitions

Certain critical situations trigger automatic mode transitions for safety:

- **GPS Loss in POSHOLD/AUTO:** Automatic fallback to ALT_HOLD
- **Barometer Failure in ALT_HOLD:** Automatic fallback to STABILIZE  
- **Mission Critical Error:** Automatic transition to SURFACE or RTL
- **Communication Loss:** Configurable failsafe mode activation
- **Battery Critical:** Automatic SURFACE mode activation

## Pilot Input Integration and Joystick Support

### Joystick Channel Mapping

ArduSub supports comprehensive joystick integration with configurable channel mapping:

```mermaid
graph LR
    subgraph "Physical Joystick Inputs"
        A[Roll Stick] --> E[channel_roll]
        B[Pitch Stick] --> F[channel_pitch]  
        C[Yaw Stick] --> G[channel_yaw]
        D[Throttle Stick] --> H[channel_throttle]
        I[Forward Stick] --> J[channel_forward]
        K[Lateral Stick] --> L[channel_lateral]
    end
    
    subgraph "Control Processing"
        E --> M[get_pilot_desired_lean_angles]
        F --> M
        G --> N[get_pilot_desired_yaw_rate]
        H --> O[get_pilot_desired_climb_rate]
        J --> P[get_pilot_desired_horizontal_rate]
        L --> P
    end
    
    subgraph "Mode-Specific Output"
        M --> Q[Attitude Controller]
        N --> Q
        O --> R[Position Controller]
        P --> S[Motor Mixing]
    end
```

### Input Processing Functions

```cpp
/**
 * @brief Convert pilot inputs to desired angle rates for acro/manual modes
 * 
 * @details Processes pilot stick inputs through configurable expo curves
 *          and scaling factors. Includes trainer mode for attitude limiting
 *          and automatic leveling assistance.
 * 
 * @param roll_in Pilot roll input (-1000 to +1000)
 * @param pitch_in Pilot pitch input (-1000 to +1000) 
 * @param yaw_in Pilot yaw input (-1000 to +1000)
 * @param roll_out Desired roll rate output (centi-degrees/sec)
 * @param pitch_out Desired pitch rate output (centi-degrees/sec)
 * @param yaw_out Desired yaw rate output (centi-degrees/sec)
 * 
 * @note Expo curves configurable via ACRO_EXPO parameter
 * @warning Trainer mode can override pilot inputs for safety
 */
void Mode::get_pilot_desired_angle_rates(int16_t roll_in, int16_t pitch_in, 
                                        int16_t yaw_in, float &roll_out, 
                                        float &pitch_out, float &yaw_out);
```

**Source Implementation:** `ArduSub/mode.cpp:181-288`

### Joystick Configuration Parameters

| Parameter | Function | Range | Default | Impact |
|-----------|----------|-------|---------|--------|
| `ACRO_RP_P` | Roll/Pitch rate scaling | 0.1-10.0 | 4.5 | Control sensitivity |
| `ACRO_YAW_P` | Yaw rate scaling | 0.1-10.0 | 4.5 | Yaw response rate |
| `ACRO_EXPO` | Exponential input curve | 0.0-1.0 | 0.0 | Stick feel and precision |
| `ACRO_TRAINER` | Trainer mode setting | 0-2 | 0 | Automatic leveling assistance |
| `PILOT_SPEED` | Horizontal translation speed | 50-2000 cm/s | 500 | Movement rate in position modes |

### Button and Switch Integration

ArduSub supports auxiliary functions through joystick buttons and switches:

- **Mode Selection:** Direct mode switching via button assignments
- **Arm/Disarm:** Safety-critical arming system integration
- **Camera Control:** Tilt, pan, recording functions
- **Light Control:** Variable intensity LED lighting
- **Gain Adjustment:** Real-time sensitivity adjustment
- **Emergency Functions:** Immediate surface, motor stop, failsafe activation

## Parameter Reference and Configuration

### Critical Safety Parameters

| Parameter | Description | Default | Valid Range | Safety Impact |
|-----------|-------------|---------|-------------|---------------|
| `SURFACE_DEPTH` | Surface reference depth (cm) | -20 | -100 to 0 | Critical for surface detection |
| `ANGLE_MAX` | Maximum roll/pitch angle (cd) | 4500 | 1000-8000 | Limits extreme attitudes |
| `PILOT_SPEED_UP` | Maximum ascent rate (cm/s) | 500 | 50-1000 | Ascent safety limiting |
| `PILOT_SPEED_DN` | Maximum descent rate (cm/s) | 500 | 50-1000 | Descent safety limiting |
| `PILOT_ACCEL_Z` | Vertical acceleration (cm/s²) | 250 | 50-1000 | Depth response characteristics |

### Mode-Specific Parameters

| Mode | Key Parameters | Configuration Notes |
|------|---------------|-------------------|
| MANUAL | `ACRO_YAW_P`, `THR_FILT` | Direct control scaling |
| STABILIZE | `ANGLE_MAX`, attitude PIDs | Stability and response |
| ALT_HOLD | Depth control parameters, surface settings | Depth hold performance |
| POSHOLD | `PILOT_SPEED`, position PIDs | Horizontal position control |
| GUIDED | Timeout values, limit settings | External control safety |
| AUTO | Mission parameters, waypoint settings | Autonomous navigation |
| SURFACE | `SURFACE_NOBARO_THRUST`, ascent rates | Emergency surface procedure |

### Performance Tuning Guidelines

1. **Attitude Control Tuning:**
   - Start with conservative PID values
   - Increase gradually while monitoring stability
   - Test in calm conditions before advanced operations

2. **Position Control Optimization:**
   - Verify GPS accuracy and update rates
   - Adjust speed parameters for operational requirements
   - Configure acceleration limits for smooth motion

3. **Depth Control Calibration:**
   - Accurate surface depth calibration critical
   - Test depth sensor accuracy across operating range
   - Validate surface detection thresholds

## Operational Safety Guidelines

### Pre-Flight Mode Configuration

1. **Mode Availability Verification:**
   - Verify all required sensors functional for intended modes
   - Validate GPS lock quality for GPS-dependent modes
   - Test mode transitions in safe environment

2. **Parameter Validation:**
   - Verify critical safety parameters configured correctly
   - Test emergency mode transitions (SURFACE, MANUAL)
   - Validate joystick input mapping and response

3. **Environmental Assessment:**
   - Assess water conditions for selected modes
   - Verify adequate clearance for position hold operations
   - Plan emergency procedures for each operational mode

### In-Flight Mode Management

1. **Mode Transition Monitoring:**
   - Monitor mode change confirmations and errors
   - Verify GPS health in position-dependent modes
   - Watch for automatic mode transitions due to failures

2. **Performance Monitoring:**
   - Monitor control system performance indicators
   - Watch for degraded sensor performance
   - Assess battery performance impact of different modes

3. **Emergency Procedures:**
   - Immediate SURFACE mode for emergency ascent
   - MANUAL mode for direct control override
   - Monitor communication link for GUIDED/AUTO modes

### Post-Flight Analysis

1. **Mode Performance Review:**
   - Analyze mode transition logs for issues
   - Review control system performance data
   - Assess any mode-related failures or warnings

2. **Parameter Optimization:**
   - Adjust parameters based on operational experience
   - Fine-tune control system response characteristics
   - Update safety limits based on operational requirements

## Conclusion

ArduSub's flight mode system provides comprehensive underwater vehicle control capabilities ranging from direct manual control to fully autonomous mission execution. Each mode is designed with specific operational scenarios in mind, incorporating safety features and failsafes appropriate for underwater operations. The modular architecture allows for seamless transitions between modes while maintaining vehicle safety through comprehensive validation and monitoring systems.

The system's design prioritizes safety through multiple layers of protection including sensor validation, operational limits, automatic mode transitions, and emergency procedures. Proper understanding and configuration of these modes is essential for safe and effective underwater vehicle operations.

**References:**
- ArduSub source code repository: `ArduSub/mode*.cpp` files
- ArduPilot documentation: Flight mode specifications and safety guidelines
- Technical implementation details: Source code analysis and operational validation