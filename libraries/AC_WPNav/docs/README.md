# AC_WPNav Library

## Overview

The AC_WPNav library provides a comprehensive waypoint navigation system for ArduPilot autonomous vehicles, handling precise three-dimensional navigation between waypoints with support for multiple flight patterns and terrain following. The library serves as the core navigation engine for autonomous missions across planes, multirotors, helicopters, rovers, boats, and submarines.

The AC_WPNav system implements advanced trajectory generation using S-curve acceleration profiles and spline interpolation to achieve smooth, jerk-limited flight paths. The library integrates seamlessly with the ArduPilot navigation stack, providing configurable speed and acceleration limits while maintaining safety-critical real-time performance requirements up to 400Hz control loop rates.

**Key Capabilities:**
- **Waypoint Navigation**: Straight-line navigation between 3D waypoints with configurable speed and acceleration
- **Spline Waypoints**: Smooth curved flight paths using spline interpolation between multiple waypoints
- **Circle Navigation**: Orbital flight patterns with configurable radius, rate, and direction for surveillance missions
- **Loiter Control**: Station-keeping with pilot input processing for position hold and pilot-assisted flight modes
- **Terrain Following**: Advanced altitude control relative to terrain using rangefinder and terrain database integration
- **Object Avoidance**: Optional integration with AP_OAPathPlanner for dynamic obstacle avoidance during navigation

## Architecture

The AC_WPNav library implements a modular architecture with specialized controllers for different navigation patterns, all built on a common foundation of position control and trajectory generation algorithms.

```mermaid
classDiagram
    class AC_WPNav {
        +AC_PosControl& pos_control
        +AP_AHRS_View& ahrs
        +AC_AttitudeControl& attitude_control
        +wp_and_spline_init_cm()
        +set_wp_destination_loc()
        +update_wpnav()
        +get_wp_distance_to_destination_cm()
        +reached_wp_destination()
    }
    
    class AC_Circle {
        +AC_WPNav& wpnav
        +init()
        +set_center()
        +set_radius_cm()
        +set_rate_cds()
        +update()
        +get_distance_to_target()
    }
    
    class AC_Loiter {
        +AC_PosControl& pos_control
        +init_target()
        +update()
        +run_pilot_loiter()
        +brake_mode()
        +get_pilot_desired_acceleration()
    }
    
    class AC_WPNav_OA {
        +AP_OAPathPlanner* oa_pathplanner
        +set_wp_destination_NEU_cm()
        +update_wpnav()
        +get_oa_wp_destination()
    }
    
    class AC_PosControl {
        +set_target_to_stopping_point_NE()
        +set_vel_target_NE_cms()
        +update_pos_controller()
        +get_roll_rad()
        +get_pitch_rad()
    }
    
    class SCurve {
        +calculate()
        +get_position()
        +get_velocity()
        +get_acceleration()
    }
    
    class SplineCurve {
        +calculate()
        +update_target()
        +get_position()
        +get_velocity()
    }
    
    AC_WPNav --> AC_PosControl
    AC_WPNav --> SCurve
    AC_WPNav --> SplineCurve
    AC_Circle --> AC_WPNav
    AC_Loiter --> AC_PosControl
    AC_WPNav_OA --|> AC_WPNav
    AC_WPNav_OA --> AP_OAPathPlanner
    
    note for AC_WPNav "Main waypoint navigation controller\nSupports terrain following and\nspline interpolation"
    note for AC_Circle "Circular orbital navigation\nfor surveillance and mapping"
    note for AC_Loiter "Station-keeping controller\nwith pilot input processing"
    note for AC_WPNav_OA "Obstacle avoidance extension\nusing dynamic path planning"
```

## Navigation Flow Architecture

The navigation system processes waypoint commands through a sophisticated pipeline that generates smooth trajectory profiles and provides real-time position control commands.

```mermaid
flowchart TD
    A[Mission Waypoint] --> B{Waypoint Type}
    B -->|Straight Line| C[AC_WPNav Processor]
    B -->|Spline Curve| D[SplineCurve Calculator]
    B -->|Circle Pattern| E[AC_Circle Controller]
    B -->|Loiter Hold| F[AC_Loiter Controller]
    
    C --> G[SCurve Trajectory Generator]
    D --> H[Spline Interpolation Engine]
    G --> I[Position/Velocity Target]
    H --> I
    E --> I
    F --> I
    
    I --> J{Obstacle Avoidance}
    J -->|Enabled| K[AC_WPNav_OA Path Planner]
    J -->|Disabled| L[Direct Path]
    K --> M[Adjusted Target]
    L --> M
    
    M --> N[AC_PosControl Integration]
    N --> O[Attitude Controller Commands]
    O --> P[Motor/Servo Outputs]
    
    Q[Terrain Database] --> R[Terrain Following Logic]
    S[Rangefinder Data] --> R
    R --> N
    
    T[Pilot RC Input] --> F
    U[Mission Parameters] --> C
    
    style C fill:#e1f5fe
    style E fill:#f3e5f5
    style F fill:#e8f5e8
    style K fill:#fff3e0
```

## Key Components

### AC_WPNav (Main Controller)
The primary waypoint navigation controller implementing straight-line and spline navigation between 3D waypoints. Handles trajectory generation using S-curve acceleration profiles for smooth, jerk-limited motion.

**Core Functions:**
- `wp_and_spline_init_cm()`: Initializes navigation controller with speed limits and stopping point
- `set_wp_destination_loc()`: Sets target waypoint using Location class with terrain altitude support
- `update_wpnav()`: Main update function running at 100-400Hz for real-time navigation control
- `advance_wp_target_along_track()`: Advances intermediate target along trajectory path

**Key Features:**
- S-curve trajectory generation with configurable jerk and snap limits
- Terrain following using rangefinder and terrain database integration
- Spline interpolation for smooth curved flight paths between multiple waypoints
- Configurable speed, acceleration, and radius parameters for mission customization

### AC_Circle (Orbital Navigation)
Specialized controller for circular flight patterns used in surveillance, mapping, and inspection missions. Implements smooth orbital motion with configurable radius and angular rates.

**Core Functions:**
- `init()`: Initializes circle center and flight parameters
- `set_radius_cm()`: Configures orbital radius with safety limits (10cm to 200,000cm)
- `set_rate_cds()`: Sets angular velocity in centidegrees per second
- `update()`: Provides position and velocity targets for circular flight

**Applications:**
- Aerial photography and mapping missions requiring circular flight patterns
- Surveillance operations with continuous target observation
- Structure inspection with orbital flight around buildings or towers

### AC_Loiter (Station-Keeping)
Position hold controller that maintains vehicle position while processing pilot inputs for manual position adjustments. Implements acceleration-based pilot input interpretation.

**Core Functions:**
- `init_target()`: Initializes loiter position and controller state
- `run_pilot_loiter()`: Processes pilot stick inputs with acceleration shaping
- `brake_mode()`: Executes controlled deceleration to stopping point
- `update()`: Maintains position hold with wind compensation

**Pilot Input Features:**
- Acceleration-based stick interpretation for intuitive control feel
- Smooth acceleration shaping with jerk limiting for natural flight characteristics
- Intelligent brake sequences for predictable stopping behavior
- Configurable maximum lean angles and speed limits for safety

### AC_WPNav_OA (Obstacle Avoidance Extension)
Optional extension providing intelligent obstacle avoidance during waypoint navigation. Integrates with AP_OAPathPlanner for dynamic path planning around detected obstacles.

**Core Functions:**
- `set_wp_destination_NEU_cm()`: Enhanced waypoint setting with obstacle consideration
- `update_wpnav()`: Navigation update with real-time obstacle avoidance
- `get_oa_wp_destination()`: Returns avoidance-adjusted destination coordinates

**Avoidance Capabilities:**
- Real-time obstacle detection and path replanning
- Integration with BendyRuler and Dijkstra path planning algorithms
- Transparent fallback to base navigation when avoidance systems fail
- Automatic path restoration when obstacles are cleared

## Integration Guide

### Basic Waypoint Navigation Setup

1. **Initialize the Navigation Controller**
```cpp
// Create AC_WPNav instance with required dependencies
AC_WPNav wpnav(ahrs, pos_control, attitude_control);

// Initialize with default speed (optional)
wpnav.wp_and_spline_init_cm(1000.0f); // 10 m/s horizontal speed
```

2. **Configure Navigation Parameters**
```cpp
// Set waypoint navigation speeds
wpnav.set_speed_NE_cms(800.0f);      // Horizontal speed: 8 m/s
wpnav.set_speed_up_cms(250.0f);      // Climb rate: 2.5 m/s
wpnav.set_speed_down_cms(150.0f);    // Descent rate: 1.5 m/s
```

3. **Navigate to Waypoint**
```cpp
// Set destination using Location class
Location target_loc;
target_loc.lat = -35123456;  // Latitude in 1e7 degrees
target_loc.lng = 149123456;  // Longitude in 1e7 degrees
target_loc.alt = 5000;       // Altitude in cm above home
target_loc.set_alt_frame(Location::AltFrame::ABOVE_HOME);

if (wpnav.set_wp_destination_loc(target_loc)) {
    // Waypoint set successfully
    navigation_active = true;
}
```

4. **Main Navigation Loop**
```cpp
void navigation_update() {
    if (navigation_active) {
        // Update navigation controller (call at 100-400Hz)
        wpnav.update_wpnav();
        
        // Check if waypoint reached
        if (wpnav.reached_wp_destination()) {
            navigation_active = false;
            // Process next waypoint or complete mission
        }
        
        // Get distance to destination for progress monitoring
        float distance_cm = wpnav.get_wp_distance_to_destination_cm();
        float bearing_cd = wpnav.get_wp_bearing_to_destination_cd();
    }
}
```

### Terrain Following Configuration

1. **Enable Terrain Following**
```cpp
// Configure rangefinder terrain following
wpnav.set_rangefinder_terrain_offset_cm(true, true, terrain_offset);

// Set terrain following margin (safety buffer)
// WPNAV_TER_MARGIN parameter controls this value
```

2. **Terrain-Relative Waypoints**
```cpp
Location terrain_waypoint;
terrain_waypoint.lat = target_lat;
terrain_waypoint.lng = target_lng;
terrain_waypoint.alt = 2000;  // 20m above terrain
terrain_waypoint.set_alt_frame(Location::AltFrame::ABOVE_TERRAIN);

wpnav.set_wp_destination_loc(terrain_waypoint);
```

### Spline Waypoint Configuration

1. **Setup Spline Navigation**
```cpp
// Initialize spline navigation with current and next waypoints
Location current_dest, next_dest;
bool next_is_spline = true;

wpnav.set_spline_destination_loc(current_dest, next_dest, next_is_spline);
```

2. **Multi-Segment Spline Setup**
```cpp
// Configure spline chain for smooth curved flight
Location dest1, dest2, dest3;
wpnav.set_spline_destination_loc(dest1, dest2, true);
wpnav.set_spline_destination_next_loc(dest2, dest3, true);
```

### Circle Navigation Setup

1. **Initialize Circle Controller**
```cpp
AC_Circle circle(wpnav);

// Initialize circle navigation
circle.init();

// Set circle center to current position
circle.set_center(current_location);

// Configure circle parameters
circle.set_radius_cm(5000.0f);        // 50m radius
circle.set_rate_cds(1800);             // 18 deg/sec = 20 second orbit
```

2. **Circle Navigation Loop**
```cpp
void circle_update() {
    // Update circle navigation (call at 100-400Hz)
    circle.update();
    
    // Monitor circle progress
    float angle_cd = circle.get_angle_cd();
    float distance_cm = circle.get_distance_to_target();
}
```

### Loiter/Position Hold Setup

1. **Initialize Loiter Controller**
```cpp
AC_Loiter loiter(pos_control);

// Initialize loiter at current position
loiter.init_target();

// Configure loiter parameters
loiter.set_pilot_desired_acceleration(pilot_roll, pilot_pitch);
```

2. **Loiter with Pilot Input**
```cpp
void loiter_update() {
    // Process pilot inputs (from RC transmitter)
    int16_t pilot_roll = channel_roll->get_control_in();
    int16_t pilot_pitch = channel_pitch->get_control_in();
    
    // Update loiter with pilot inputs
    loiter.run_pilot_loiter(pilot_roll, pilot_pitch);
    
    // Or run pure position hold
    loiter.update();
}
```

## Configuration Parameters

The AC_WPNav library provides comprehensive parameter configuration for mission customization and vehicle-specific tuning. All parameters use the `WPNAV_` prefix and are stored persistently in EEPROM.

### Speed and Velocity Parameters

| Parameter | Description | Units | Range | Default | Safety Notes |
|-----------|-------------|-------|-------|---------|--------------|
| **WPNAV_SPEED** | Horizontal speed target during waypoint navigation | cm/s | 10-2000 | 1000 | Higher speeds require increased safety margins |
| **WPNAV_SPEED_UP** | Maximum climb rate during waypoint missions | cm/s | 10-1000 | 250 | Limited by vehicle climb performance |
| **WPNAV_SPEED_DN** | Maximum descent rate during waypoint missions | cm/s | 10-500 | 150 | Rapid descent may compromise altitude control |

### Acceleration and Motion Control

| Parameter | Description | Units | Range | Default | Safety Notes |
|-----------|-------------|-------|-------|---------|--------------|
| **WPNAV_ACCEL** | Horizontal acceleration during missions | cm/s² | 50-500 | 250 | Higher values increase vehicle stress |
| **WPNAV_ACCEL_Z** | Vertical acceleration during missions | cm/s² | 50-500 | 100 | Affects climb/descent smoothness |
| **WPNAV_ACCEL_C** | Cornering acceleration at waypoints | cm/s² | 0-500 | 2×WPNAV_ACCEL | Zero uses automatic calculation |
| **WPNAV_JERK** | Maximum jerk for smooth trajectory generation | m/s³ | 1-20 | 1.0 | Higher values create sharper maneuvers |

### Navigation Precision Parameters

| Parameter | Description | Units | Range | Default | Safety Notes |
|-----------|-------------|-------|-------|---------|--------------|
| **WPNAV_RADIUS** | Waypoint radius for completion detection | cm | 5-1000 | 200 | Smaller values require better GPS accuracy |

### Terrain Following Parameters

| Parameter | Description | Units | Range | Default | Safety Notes |
|-----------|-------------|-------|-------|---------|--------------|
| **WPNAV_RFND_USE** | Enable rangefinder for terrain following | - | 0=Disable, 1=Enable | 1 | Requires reliable rangefinder |
| **WPNAV_TER_MARGIN** | Terrain following altitude margin | m | 0.1-100 | 10 | Safety buffer above terrain |

### Parameter Safety Considerations

**Critical Safety Parameters:**
- **WPNAV_RADIUS**: Too small values (<50cm) may cause waypoint oscillation with poor GPS accuracy
- **WPNAV_SPEED**: Excessive speeds may compromise vehicle stability and battery life
- **WPNAV_TER_MARGIN**: Insufficient margin increases terrain collision risk

**Performance Optimization:**
- Increase **WPNAV_ACCEL** for faster mission completion on high-performance vehicles
- Reduce **WPNAV_JERK** for smoother flight on photography missions
- Adjust **WPNAV_SPEED_UP/DN** based on vehicle climb/descent capabilities

**Parameter Interaction Effects:**
- Higher **WPNAV_SPEED** requires proportionally higher **WPNAV_ACCEL** for responsive control
- **WPNAV_ACCEL_C** affects cornering behavior - zero uses automatic calculation (2×WPNAV_ACCEL)
- **WPNAV_JERK** influences trajectory smoothness - lower values create gentler acceleration profiles

## Testing Procedures

### Unit Testing Framework

The AC_WPNav library includes comprehensive unit tests using the Google Test framework integrated with ArduPilot's testing infrastructure.

**Test Categories:**
- **Basic Navigation**: Waypoint setting, distance calculations, bearing computations
- **Trajectory Generation**: S-curve profile validation, spline interpolation accuracy
- **Terrain Following**: Altitude frame conversions, terrain margin enforcement
- **Parameter Validation**: Range checking, safety limit enforcement

**Running Unit Tests:**
```bash
# Build and run AC_WPNav unit tests
cd ArduPilot
./waf configure --board=sitl
./waf build --target=tests
./build/sitl/tests/test_wpnav
```

### SITL Integration Testing

Software-In-The-Loop testing provides comprehensive validation of navigation behavior in simulated environments.

**Basic Waypoint Navigation Test:**
```python
# Test straight-line waypoint navigation
def test_waypoint_navigation():
    # Initialize SITL with default parameters
    sitl = util.start_SITL()
    
    # Set waypoint navigation parameters
    sitl.set_parameter("WPNAV_SPEED", 800)      # 8 m/s
    sitl.set_parameter("WPNAV_RADIUS", 100)     # 1m radius
    
    # Upload test mission with waypoints
    mission_items = [
        mavutil.mavlink.MAVLink_mission_item_message(
            target_system=1, target_component=1, seq=0,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            current=0, autocontinue=1,
            param1=0, param2=0, param3=0, param4=0,
            x=-35.363261, y=149.165230, z=20
        )
    ]
    
    # Execute mission and validate navigation accuracy
    sitl.upload_mission(mission_items)
    sitl.arm_and_takeoff(10)
    sitl.change_mode("AUTO")
    
    # Monitor navigation progress
    while not sitl.mission_complete():
        distance = sitl.get_distance_to_waypoint()
        assert distance >= 0, "Invalid distance calculation"
        time.sleep(0.1)
```

**Terrain Following Validation:**
```python
# Test terrain following with rangefinder
def test_terrain_following():
    sitl = util.start_SITL()
    
    # Enable terrain following
    sitl.set_parameter("WPNAV_RFND_USE", 1)
    sitl.set_parameter("WPNAV_TER_MARGIN", 5)   # 5m margin
    
    # Create terrain-relative waypoint
    terrain_waypoint = create_terrain_waypoint(
        lat=-35.363261, lng=149.165230, 
        alt_above_terrain=20  # 20m above terrain
    )
    
    # Validate terrain following behavior
    execute_terrain_mission(terrain_waypoint)
    verify_terrain_clearance(min_clearance=15)  # Above margin
```

**Performance Validation:**
```python
# Test navigation performance and timing
def test_navigation_performance():
    sitl = util.start_SITL()
    
    # Set high-performance parameters
    sitl.set_parameter("WPNAV_SPEED", 1500)     # 15 m/s
    sitl.set_parameter("WPNAV_ACCEL", 400)      # 4 m/s²
    
    # Execute performance mission
    start_time = time.time()
    execute_speed_test_mission()
    elapsed_time = time.time() - start_time
    
    # Validate timing and accuracy
    assert elapsed_time < expected_mission_time + tolerance
    assert max_position_error < 2.0  # Within 2m accuracy
```

### Hardware-in-the-Loop (HIL) Testing

HIL testing validates AC_WPNav performance on actual flight controller hardware with simulated sensors and environment.

**HIL Test Configuration:**
```bash
# Configure HIL testing environment
cd ArduPilot/Tools/autotest
python sim_vehicle.py -v ArduCopter -f gazebo-iris --console --map
```

**Real-World Flight Testing:**
- Start with conservative parameters (low speed, large radius)
- Test in open areas away from obstacles and no-fly zones
- Monitor telemetry for navigation accuracy and system health
- Gradually increase performance parameters based on vehicle capabilities

### Test Coverage Requirements

| Component | Coverage Target | Critical Test Cases |
|-----------|----------------|-------------------|
| **Waypoint Navigation** | >90% | Distance calculation, bearing computation, waypoint completion |
| **Terrain Following** | >85% | Altitude frame conversion, terrain margin enforcement |
| **Spline Navigation** | >80% | Curve interpolation, multi-segment splines |
| **Circle Navigation** | >85% | Orbital mechanics, rate control, radius validation |
| **Parameter Validation** | >95% | Range checking, safety limits, type validation |

The comprehensive testing strategy ensures reliable operation across diverse vehicle platforms and mission profiles while maintaining the safety-critical performance requirements of autonomous navigation systems.

---

## Integration Examples

### Vehicle-Specific Integration

**Multirotor Integration:**
```cpp
// Copter-specific navigation setup
void Copter::mode_auto_nav_init() {
    // Initialize waypoint navigation with copter-specific speeds
    wp_nav->wp_and_spline_init_cm();
    
    // Set mode-specific parameters
    wp_nav->set_speed_NE_cms(g.pilot_speed_dn * 100);
    wp_nav->set_speed_up_cms(g.pilot_speed_up * 100);
    
    // Enable terrain following if configured
    if (terrain.enabled()) {
        wp_nav->set_rangefinder_terrain_offset_cm(
            rangefinder_state.enabled,
            rangefinder_state.healthy,
            rangefinder_state.terrain_offset_cm
        );
    }
}
```

**Fixed-Wing Integration:**
```cpp
// Plane-specific navigation with different performance characteristics
void Plane::setup_waypoint_navigation() {
    // Configure for fixed-wing flight characteristics
    wp_nav->set_speed_NE_cms(target_airspeed_cm);
    wp_nav->set_speed_up_cms(climb_rate_cms);
    wp_nav->set_speed_down_cms(sink_rate_cms);
    
    // Larger radius for fixed-wing turns
    wp_nav->set_wp_radius_cm(loiter_radius_cm);
}
```

This comprehensive documentation provides complete coverage of the AC_WPNav library architecture, functionality, and integration procedures, following the specified template format with detailed Mermaid diagrams, parameter documentation, and testing guidance.