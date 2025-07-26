# ArduPlane Navigation System API

## Overview

The ArduPlane navigation system provides comprehensive autonomous navigation capabilities for fixed-wing and VTOL aircraft. The system integrates L1 guidance control, terrain following, waypoint management, and mission execution to enable precise autonomous flight operations.

### Architecture

The navigation system is implemented across multiple interconnected subsystems:

- **Core Navigation Controller**: L1-based guidance algorithms for path following
- **Mission Management**: Waypoint storage, sequencing, and execution
- **Terrain Following**: Ground-relative altitude control with safety margins
- **VTOL Integration**: Transition coordination and hover-to-forward flight management
- **Failsafe Integration**: Emergency navigation procedures and recovery modes

```mermaid
graph TB
    subgraph "Navigation System Architecture"
        A[GPS/EKF Position] --> B[L1 Guidance Controller]
        B --> C[Roll/Pitch Commands]
        C --> D[Flight Control System]
        
        E[Mission Waypoints] --> F[Waypoint Manager]
        F --> G[Path Planning]
        G --> B
        
        H[Terrain Database] --> I[Terrain Following]
        I --> J[Altitude Target]
        J --> K[TECS Controller]
        
        L[VTOL State Machine] --> M[Navigation Mode Selection]
        M --> B
        M --> N[Hover Navigation]
    end
```

## Core Navigation Functions

### Primary Navigation Interface

#### `void navigate()`

**Purpose**: Main navigation update function called from the control loop to calculate desired aircraft attitude and flight path.

**Details**: 
- Executes at main loop frequency (typically 50-400Hz)
- Validates position data integrity before navigation calculations
- Updates waypoint distance and path proportion for mission tracking
- Integrates with TECS controller for energy management
- Delegates to flight mode-specific navigation handlers

**Parameters**: None

**Returns**: void

**Thread Safety**: Must be called from main control thread only

**Example Usage**:
```cpp
// Called from main control loop
void Plane::loop()
{
    // ... sensor updates ...
    
    // Execute navigation calculations
    navigate();
    
    // ... control output ...
}
```

**Source**: `ArduPlane/navigation.cpp:86`

**Note**: Navigation is bypassed if position data is invalid or waypoint is undefined
**Warning**: Critical function - failure affects vehicle safety

---

#### `void set_next_WP(const Location &loc)`

**Purpose**: Configures the next waypoint target for autonomous navigation with crosstrack management and altitude handling.

**Details**:
- Manages crosstrack enable/disable logic for smooth path transitions
- Handles special case of zero lat/lon for "loiter on spot" commands
- Performs terrain altitude conversion and validation
- Initializes loiter angle tracking and turn angle calculations
- Updates altitude targets immediately to prevent navigation delays

**Parameters**:
- `loc` (const Location&): Target waypoint location in global coordinates

**Returns**: void

**Side Effects**:
- Updates `next_WP_loc` and `prev_WP_loc` global navigation targets
- Modifies altitude target through `adjust_altitude_target()`
- Resets loiter state variables
- Configures crosstrack behavior for path following

**Example Usage**:
```cpp
// Set waypoint for autonomous navigation
Location target_waypoint;
target_waypoint.lat = -35.363261 * 1e7;  // Latitude in 1e7 degrees
target_waypoint.lng = 149.165230 * 1e7;  // Longitude in 1e7 degrees
target_waypoint.set_alt_cm(10000, Location::AltFrame::ABSOLUTE);  // 100m MSL

set_next_WP(target_waypoint);
```

**Source**: `ArduPlane/commands.cpp:10`

**Note**: Automatically handles relative-to-absolute altitude conversion
**Warning**: Invalid altitude frames may cause unexpected behavior

---

#### `void set_guided_WP(const Location &loc)`

**Purpose**: Sets waypoint target for GUIDED mode operations with immediate direct navigation to the specified location.

**Details**:
- Designed for external guidance systems and mission commanders
- Disables crosstrack to ensure direct point-to-point navigation
- Configures loiter direction based on parameters or location flags
- Resets VTOL mode flags and takeoff states for clean transitions
- Provides immediate altitude target update for responsive control

**Parameters**:
- `loc` (const Location&): Guided target location in global coordinates

**Returns**: void

**Side Effects**:
- Sets `auto_state.crosstrack = false` for direct navigation
- Resets `loiter.start_time_ms` for new loiter operations
- Cancels pending quadplane takeoff operations
- Updates altitude slope calculations

**Example Usage**:
```cpp
// External guidance system requesting position change
Location guided_target;
guided_target.lat = current_loc.lat + 100;  // 100 units north
guided_target.lng = current_loc.lng + 200;  // 200 units east
guided_target.set_alt_cm(15000, Location::AltFrame::ABSOLUTE);

set_guided_WP(guided_target);
```

**Source**: `ArduPlane/commands.cpp:71`

**Note**: Optimized for dynamic mission updates from ground control systems
**Warning**: Overrides current navigation target without transition planning

---

## L1 Guidance Controller Integration

### Mathematical Foundation

The L1 guidance controller implements a nonlinear guidance law based on vector fields for path following. The controller maintains aircraft on desired ground tracks while providing coordinated turns and crosstrack error correction.

#### Core Algorithm

The L1 controller calculates lateral acceleration demand using:

```
L1_dist = max(0.3183 * airspeed * period, wp_radius)
lateral_accel = 2 * airspeed² * sin(eta) / L1_dist
```

Where:
- `period`: L1 damping parameter (typically 15-25 seconds)
- `eta`: Track angle error between aircraft heading and desired track
- `wp_radius`: Waypoint acceptance radius

#### `void loiter_angle_update()`

**Purpose**: Tracks total loiter angle for multi-turn loiter commands and altitude achievement monitoring.

**Details**:
- Implements lap counting for MAV_CMD_NAV_LOITER_TURNS commands
- Monitors altitude target achievement during loiter operations
- Provides terrain-following integration for ground-relative loitering
- Uses statistical filtering to prevent oscillation in lap detection

**Parameters**: None

**Returns**: void

**Algorithm Details**:
```cpp
// Bearing change calculation
loiter_delta_cd = target_bearing_cd - loiter.old_target_bearing_cd;
loiter_delta_cd = wrap_180_cd(loiter_delta_cd);

// Accumulate angle with direction consideration
loiter.sum_cd += loiter_delta_cd * loiter.direction;

// Altitude achievement check (terrain-aware)
if (terrain_status_ok && 
    fabsF(altitude_agl - target_altitude.terrain_alt_cm*0.01) < 5) {
    reached_target_alt = true;
}
```

**Source**: `ArduPlane/navigation.cpp:18`

**Note**: Altitude achievement uses 5-meter tolerance for terrain operations
**Warning**: Terrain data unavailability affects altitude monitoring accuracy

---

#### `bool reached_loiter_target()`

**Purpose**: Determines if aircraft has reached the loiter center point within acceptable tolerance.

**Details**:
- Delegates to navigation controller for geometric calculations
- Provides special handling for VTOL operations with reduced tolerance
- Integrates with waypoint acceptance radius for consistent behavior

**Parameters**: None

**Returns**: 
- `true`: Aircraft is within loiter acceptance radius
- `false`: Aircraft has not yet reached loiter center

**VTOL Behavior**:
```cpp
#if HAL_QUADPLANE_ENABLED
if (quadplane.in_vtol_auto()) {
    return auto_state.wp_distance < 3;  // 3-meter tolerance for VTOL
}
#endif
return nav_controller->reached_loiter_target();
```

**Source**: `ArduPlane/navigation.cpp:475`

**Note**: VTOL operations use tighter acceptance criteria
**Warning**: May affect mission timing in mixed fixed-wing/VTOL sequences

---

## Waypoint Management System

### Mission Command Processing

#### `bool start_command(const AP_Mission::Mission_Command& cmd)`

**Purpose**: Initiates execution of a mission command with comprehensive parameter validation and state initialization.

**Details**:
- Provides unified interface for all MAVLink mission command types
- Handles navigation vs. non-navigation command categorization
- Implements mission lookahead for approach planning optimization
- Manages VTOL/fixed-wing transition coordination

**Parameters**:
- `cmd` (const AP_Mission::Mission_Command&): Mission command to execute

**Returns**:
- `true`: Command accepted and initialization successful
- `false`: Command not recognized or initialization failed

**Supported Commands**:
| Command Type | Handler Function | Description |
|--------------|------------------|-------------|
| `MAV_CMD_NAV_WAYPOINT` | `do_nav_wp()` | Navigate to geographic waypoint |
| `MAV_CMD_NAV_LOITER_UNLIM` | `do_loiter_unlimited()` | Unlimited duration loiter |
| `MAV_CMD_NAV_LOITER_TURNS` | `do_loiter_turns()` | Multi-turn loiter with count |
| `MAV_CMD_NAV_LOITER_TIME` | `do_loiter_time()` | Time-limited loiter operation |
| `MAV_CMD_NAV_LOITER_TO_ALT` | `do_loiter_to_alt()` | Loiter until altitude achieved |
| `MAV_CMD_NAV_LAND` | `do_land()` | Autonomous landing sequence |
| `MAV_CMD_NAV_TAKEOFF` | `do_takeoff()` | Autonomous takeoff sequence |
| `MAV_CMD_NAV_RETURN_TO_LAUNCH` | `set_mode(mode_rtl)` | Return to launch procedure |

**Example Implementation**:
```cpp
switch(cmd.id) {
    case MAV_CMD_NAV_WAYPOINT:
        do_nav_wp(cmd);
        break;
    
    case MAV_CMD_NAV_LOITER_TURNS:
        do_loiter_turns(cmd);
        break;
    
    // ... additional command handlers
}
```

**Source**: `ArduPlane/commands_logic.cpp:6`

**Note**: Navigation commands reset takeoff_complete flag and mission lookahead
**Warning**: Unrecognized commands are skipped, potentially affecting mission integrity

---

#### `bool verify_command(const AP_Mission::Mission_Command& cmd)`

**Purpose**: Verifies completion status of active mission commands to enable mission progression.

**Details**:
- Implements command-specific completion criteria
- Provides continuous monitoring during command execution
- Handles both geometric and temporal completion conditions
- Integrates with failsafe systems for safety monitoring

**Parameters**:
- `cmd` (const AP_Mission::Mission_Command&): Currently executing mission command

**Returns**:
- `true`: Command completed successfully, proceed to next command
- `false`: Command still executing, maintain current operation

**Verification Strategies**:

| Command Type | Completion Criteria | Additional Checks |
|--------------|-------------------|------------------|
| Waypoint Navigation | Distance < acceptance radius | Altitude tolerance |
| Loiter Operations | Lap count or time elapsed | Altitude achievement |
| Landing Sequence | Ground contact detected | Runway alignment |
| Takeoff Sequence | Target altitude reached | Airspeed threshold |

**Source**: `ArduPlane/commands_logic.cpp:221`

**Note**: Returns true for unrecognized commands to prevent mission stalling
**Warning**: Premature completion may compromise mission safety objectives

---

## Terrain Following System

### Terrain Database Integration

The terrain following system provides ground-relative altitude control using global terrain databases and real-time terrain detection through rangefinders.

#### Key Features

- **Global Coverage**: Uses SRTM terrain database for worldwide operations
- **Real-time Validation**: Rangefinder integration for terrain database verification
- **Safety Margins**: Configurable minimum altitude above ground level
- **Adaptive Behavior**: Automatic terrain following enable/disable based on data quality

#### `void fix_terrain_WP(Location &loc, uint32_t linenum)`

**Purpose**: Validates and corrects terrain altitude references for waypoint locations with comprehensive error handling.

**Details**:
- Performs terrain database lookup for waypoint locations
- Validates terrain data quality and availability
- Applies safety margins for terrain-relative operations
- Provides debugging information for terrain validation failures

**Parameters**:
- `loc` (Location &): Waypoint location to validate (modified in place)
- `linenum` (uint32_t): Source code line number for debugging

**Returns**: void

**Side Effects**:
- Modifies location altitude if terrain correction required
- May disable terrain following if data unavailable
- Logs terrain validation errors for post-flight analysis

**Safety Considerations**:
```cpp
// Minimum terrain clearance validation
if (terrain_altitude + TERRAIN_MIN_CLEARANCE > loc.alt) {
    // Terrain following disabled - insufficient clearance
    loc.terrain_alt = false;
    gcs().send_text(MAV_SEVERITY_WARNING, "Terrain: Insufficient clearance");
}
```

**Source**: Referenced in `ArduPlane/commands.cpp:40,87`

**Note**: Critical for mission safety in mountainous terrain
**Warning**: Terrain database errors may cause mission altitude deviations

---

### Altitude Management

#### `void setup_alt_slope()`

**Purpose**: Calculates optimal altitude slope between waypoints for smooth vertical profile management.

**Details**:
- Computes altitude change rate based on horizontal distance
- Considers aircraft performance limitations for climb/descent rates
- Integrates with TECS energy management system
- Provides altitude anticipation for waypoint approach

**Parameters**: None

**Returns**: void

**Algorithm Overview**:
```cpp
// Calculate altitude difference between waypoints
float alt_difference = next_WP_loc.alt - prev_WP_loc.alt;
float horizontal_distance = prev_WP_loc.get_distance(next_WP_loc);

// Determine optimal climb/descent angle
if (horizontal_distance > 0) {
    float slope_angle = atan2(alt_difference, horizontal_distance);
    // Apply aircraft performance constraints
    slope_angle = constrain_float(slope_angle, max_descent_angle, max_climb_angle);
}
```

**Source**: Referenced in `ArduPlane/commands.cpp:59,93`

**Note**: Prevents excessive climb/descent angles that exceed aircraft capability
**Warning**: Steep terrain may require manual altitude profile adjustment

---

## VTOL Navigation Integration

### Transition Coordination

VTOL aircraft require specialized navigation handling during transitions between fixed-wing and multirotor flight modes.

#### Hover Navigation Mode

**Purpose**: Manages precision positioning during VTOL hover operations with GPS and optical flow integration.

**Key Characteristics**:
- **Position Hold Accuracy**: ±1 meter horizontal position tolerance
- **Altitude Control**: Barometric and rangefinder fusion for precise height control
- **Transition Management**: Smooth handoff between hover and forward flight navigation
- **Wind Compensation**: Automatic adjustment for environmental disturbances

#### Forward Flight Transition

**Algorithm Flow**:
```mermaid
stateDiagram-v2
    [*] --> Hover_Navigation
    Hover_Navigation --> Transition_Start: Airspeed_Threshold
    Transition_Start --> Forward_Flight: Wing_Loading_Sufficient
    Forward_Flight --> [*]: Mission_Complete
    
    Transition_Start --> Hover_Navigation: Transition_Abort
    Forward_Flight --> Transition_Start: Emergency_Hover
```

#### `void update_loiter(uint16_t radius)`

**Purpose**: Manages loiter operations with VTOL-aware radius and direction control.

**Details**:
- Handles variable loiter radius based on aircraft configuration
- Manages loiter direction from parameter settings or waypoint flags
- Provides VTOL-specific loiter timing and position accuracy
- Integrates with terrain following for ground-relative loitering

**Parameters**:
- `radius` (uint16_t): Loiter radius in meters (0 = use default parameter)

**Returns**: void

**VTOL Integration**:
```cpp
#if HAL_QUADPLANE_ENABLED
if (loiter.start_time_ms != 0 && quadplane.guided_mode_enabled()) {
    if (!auto_state.vtol_loiter) {
        auto_state.vtol_loiter = true;
        loiter.start_time_ms = 0;  // Reset for VTOL precision
        quadplane.guided_start();
    }
    return;  // VTOL handles loiter internally
}
#endif
```

**Source**: `ArduPlane/navigation.cpp:362`

**Note**: VTOL loiter uses separate precision control algorithms
**Warning**: Mixed operations require careful radius and timing coordination

---

## Airspeed and Performance Management

### Dynamic Airspeed Control

The navigation system integrates closely with airspeed management to optimize performance across different flight phases and environmental conditions.

#### `void calc_airspeed_errors()`

**Purpose**: Calculates airspeed errors and targets for integration with navigation system performance optimization.

**Details**:
- Implements flight mode-specific airspeed targeting strategies
- Provides ground speed undershoot compensation for headwind operations
- Integrates with soaring controller for thermal navigation optimization
- Manages airspeed transitions during landing and takeoff phases

**Key Features**:
- **Adaptive Targeting**: Airspeed varies based on flight mode and conditions
- **Wind Compensation**: Automatic adjustment for ground speed maintenance
- **Energy Management**: Integration with TECS controller for optimal efficiency
- **Safety Limits**: Enforcement of minimum and maximum airspeed boundaries

**Flight Mode Integration**:

| Flight Mode | Airspeed Strategy | Navigation Impact |
|-------------|------------------|-------------------|
| **FBWB/Cruise** | Throttle-controlled targeting | Manual override of navigation speeds |
| **Auto** | Mission-defined speeds | Optimized for waypoint timing |
| **Guided** | External speed commands | Real-time performance adjustment |
| **Landing** | Progressive speed reduction | Coordinated with approach navigation |
| **Soaring** | Thermal-optimized speeds | Dynamic speed for lift optimization |

**Source**: `ArduPlane/navigation.cpp:143`

**Note**: Airspeed errors directly affect navigation performance and timing
**Warning**: Excessive airspeed deviations may compromise mission execution

---

#### `void calc_gndspeed_undershoot()`

**Purpose**: Calculates ground speed deficit to maintain minimum ground speed requirements during navigation.

**Details**:
- Computes forward ground speed component to prevent backward drift
- Provides airspeed compensation recommendations for headwind conditions
- Integrates with navigation system for course correction optimization
- Validates ground speed calculations using inertial navigation data

**Algorithm Implementation**:
```cpp
// Extract forward velocity component
Vector3f velNED;
if (ahrs.have_inertial_nav() && ahrs.get_velocity_NED(velNED)) {
    const Matrix3f &rotMat = ahrs.get_rotation_body_to_ned();
    Vector2f yawVect = Vector2f(rotMat.a.x, rotMat.b.x);
    
    if (!yawVect.is_zero()) {
        yawVect.normalize();
        float gndSpdFwd = yawVect * velNED.xy();
        
        // Calculate undershoot compensation
        groundspeed_undershoot = (aparm.min_groundspeed*100 - gndSpdFwd*100);
    }
}
```

**Source**: `ArduPlane/navigation.cpp:300`

**Note**: Essential for maintaining progress in strong headwind conditions
**Warning**: Invalid velocity data disables ground speed compensation

---

## Mission Execution Examples

### Basic Waypoint Navigation

```cpp
/**
 * @brief Execute waypoint navigation mission
 * @details Example of typical autonomous waypoint navigation setup
 * 
 * @param waypoints Array of mission waypoints
 * @param count Number of waypoints in mission
 * @return true if mission uploaded successfully
 */
bool execute_waypoint_mission(const Location waypoints[], uint8_t count) {
    // Validate mission parameters
    if (count == 0 || count > AP_MISSION_MAX_COMMANDS) {
        return false;
    }
    
    // Upload mission to flight controller
    for (uint8_t i = 0; i < count; i++) {
        AP_Mission::Mission_Command cmd;
        cmd.id = MAV_CMD_NAV_WAYPOINT;
        cmd.content.location = waypoints[i];
        
        // Set waypoint acceptance radius
        cmd.p1 = 50.0f;  // 50-meter acceptance radius
        
        if (!mission.add_cmd(cmd)) {
            return false;
        }
    }
    
    // Start autonomous mission
    set_mode(mode_auto, ModeReason::GCS_COMMAND);
    return true;
}
```

### Terrain Following Mission

```cpp
/**
 * @brief Configure terrain following waypoint navigation
 * @details Example of terrain-relative altitude mission setup
 * 
 * @param ground_clearance Desired height above ground level (meters)
 * @return true if terrain following enabled successfully
 */
bool setup_terrain_following(float ground_clearance) {
    // Enable terrain following globally
    g2.terrain_enable = 1;
    
    // Set minimum terrain clearance
    g2.terrain_margin = ground_clearance;
    
    // Configure waypoints for terrain following
    Location terrain_wp;
    terrain_wp.lat = -35.363261 * 1e7;
    terrain_wp.lng = 149.165230 * 1e7;
    
    // Set terrain-relative altitude
    terrain_wp.set_alt_cm(ground_clearance * 100, Location::AltFrame::ABOVE_TERRAIN);
    terrain_wp.terrain_alt = true;
    
    // Upload terrain-following waypoint
    set_next_WP(terrain_wp);
    
    return terrain_wp.terrain_alt;  // Confirm terrain mode enabled
}
```

### VTOL Transition Navigation

```cpp
/**
 * @brief Coordinate VTOL transition with navigation system
 * @details Example of VTOL transition waypoint management
 * 
 * @param transition_wp Waypoint where transition should occur
 * @param forward_wp Target waypoint for forward flight
 * @return true if transition setup successful
 */
bool setup_vtol_transition_navigation(const Location &transition_wp, 
                                    const Location &forward_wp) {
#if HAL_QUADPLANE_ENABLED
    // Set up transition waypoint
    set_next_WP(transition_wp);
    
    // Configure for VTOL hover initially
    auto_state.vtol_loiter = true;
    auto_state.vtol_mode = true;
    
    // Plan forward flight segment
    AP_Mission::Mission_Command fw_cmd;
    fw_cmd.id = MAV_CMD_NAV_WAYPOINT;
    fw_cmd.content.location = forward_wp;
    
    // Add transition command
    AP_Mission::Mission_Command transition_cmd;
    transition_cmd.id = MAV_CMD_DO_VTOL_TRANSITION;
    transition_cmd.content.do_vtol_transition.target_state = MAV_VTOL_STATE_FW;
    
    return true;
#else
    return false;  // VTOL not available
#endif
}
```

## Error Handling and Diagnostics

### Navigation Error Recovery

The navigation system implements comprehensive error detection and recovery mechanisms to handle various failure scenarios.

#### Common Error Conditions

| Error Type | Detection Method | Recovery Action | Prevention Strategy |
|------------|------------------|-----------------|-------------------|
| **GPS Loss** | Position validity timeout | Switch to dead reckoning | Redundant navigation sensors |
| **Waypoint Overshoot** | Distance threshold exceeded | Direct navigation to target | Lookahead path planning |
| **Terrain Data Error** | Database validation failure | Disable terrain following | Real-time rangefinder validation |
| **Navigation Divergence** | Crosstrack error exceeded | Course correction algorithm | Regular navigation parameter tuning |

#### Debug Information

```cpp
/**
 * @brief Log navigation system status for debugging
 * @details Comprehensive navigation state logging for analysis
 */
void log_navigation_status() {
    gcs().send_text(MAV_SEVERITY_INFO, 
        "Nav: WP_dist=%.1fm, XTrack=%.1fm, Bear=%d", 
        (double)auto_state.wp_distance,
        (double)nav_controller->crosstrack_error(),
        (int)(nav_controller->target_bearing_cd() / 100));
    
    gcs().send_text(MAV_SEVERITY_INFO,
        "Alt: Target=%dm, Current=%dm, Error=%dm",
        (int)(target_altitude.amsl_cm / 100),
        (int)(current_loc.alt / 100),
        (int)(calc_altitude_error_cm() / 100));
}
```

## Performance Considerations

### Real-time Requirements

The navigation system operates under strict real-time constraints to maintain flight safety and performance:

- **Update Frequency**: 50-400Hz for critical navigation calculations
- **Latency Limits**: <10ms from GPS update to navigation output
- **Memory Usage**: Static allocation to prevent runtime fragmentation
- **CPU Load**: <5% of available processing capacity during normal operations

### Optimization Guidelines

1. **Minimize Mathematical Operations**: Use lookup tables for trigonometric functions
2. **Batch Processing**: Group related calculations to improve cache efficiency
3. **Early Exit Conditions**: Validate inputs before expensive computations
4. **Fixed-Point Arithmetic**: Use integer mathematics where precision permits

## Integration Requirements

### Hardware Dependencies

- **GPS Receiver**: Minimum 5Hz update rate, HDOP < 2.0 for navigation
- **Inertial Sensors**: IMU with 400Hz+ sample rate for attitude reference
- **Barometric Altimeter**: For altitude control and terrain following
- **Compass**: For heading reference and crosstrack calculations
- **Rangefinder** (Optional): For terrain validation and low-altitude operations

### Software Dependencies

- **AP_AHRS**: Attitude and heading reference system for navigation coordinates
- **AP_Mission**: Mission storage and command sequencing
- **AP_TECS**: Total energy control system for altitude/airspeed management
- **AP_L1_Control**: L1 guidance controller for lateral navigation
- **AP_Terrain**: Terrain database and following system

## Safety Considerations

### Critical Safety Features

1. **Position Validation**: Continuous GPS/INS position integrity monitoring
2. **Altitude Limits**: Minimum and maximum altitude enforcement
3. **Geofence Integration**: Boundary violation detection and recovery
4. **Failsafe Navigation**: Emergency return-to-launch procedures
5. **Terrain Avoidance**: Automatic terrain clearance maintenance

### Best Practices

- **Pre-flight Validation**: Verify navigation system integrity before takeoff
- **Mission Planning**: Include abort waypoints and alternate landing sites
- **Parameter Tuning**: Adjust navigation gains based on aircraft characteristics
- **Weather Considerations**: Account for wind effects on navigation performance
- **Regular Calibration**: Maintain sensor calibration for optimal accuracy

---

*This documentation covers the core ArduPlane navigation system APIs. For implementation details and parameter tuning, refer to the ArduPilot developer documentation and flight mode-specific guides.*

**References**:
- Source: ArduPlane/navigation.cpp - Core navigation algorithms
- Source: ArduPlane/commands.cpp - Waypoint management system  
- Source: ArduPlane/commands_logic.cpp - Mission command processing
- Related: libraries/AP_L1_Control/ - L1 guidance controller implementation
- Related: libraries/AP_Navigation/ - Navigation interface definitions