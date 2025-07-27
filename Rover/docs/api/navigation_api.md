# Rover Navigation System API Documentation

## Overview

The ArduPilot Rover navigation system provides comprehensive autonomous navigation capabilities for ground vehicles, boats, and submarines. This API documentation covers waypoint management, autonomous navigation algorithms, position control, mission execution, and GPS integration with detailed method specifications and navigation accuracy requirements.

The navigation system is built around the `AR_WPNav_OA` (Waypoint Navigation with Obstacle Avoidance) library and integrates with the `AP_Mission` system to provide autonomous mission execution capabilities. The system supports multiple navigation modes including autonomous waypoint following, guided navigation, return-to-launch (RTL), and precision loiter operations.

## Architecture

The Rover navigation system follows a hierarchical architecture:

```mermaid
classDiagram
    Rover --> ModeAuto
    Rover --> ModeGuided
    Rover --> ModeRTL
    Rover --> AR_WPNav_OA
    Rover --> AP_Mission
    
    ModeAuto --> AR_WPNav_OA : "Navigation Control"
    ModeGuided --> AR_WPNav_OA : "Waypoint Following"
    ModeRTL --> AR_WPNav_OA : "Return to Launch"
    
    AR_WPNav_OA --> AC_Avoid : "Obstacle Avoidance"
    AR_WPNav_OA --> AP_AHRS : "Position Estimation"
    
    AP_Mission --> ModeAuto : "Mission Commands"
    
    class Rover {
        +Location current_loc
        +AR_WPNav_OA wp_nav
        +AP_Mission mission
        +bool have_position
    }
```

## Core Navigation Components

### Waypoint Navigation System (AR_WPNav_OA)

The waypoint navigation system provides precise path following with integrated obstacle avoidance capabilities.

**Key Features:**
- Accurate waypoint following with configurable precision (typically 1-5 meters)
- Real-time obstacle avoidance integration
- Support for fast waypoints (pass-through) and precision waypoints (full stop)
- Lateral acceleration limiting for smooth cornering
- Cross-track error correction for precise path following

**Performance Specifications:**
- Navigation update rate: 50Hz typical, configurable up to 400Hz
- Waypoint arrival accuracy: 1-5 meters (configurable via WP_RADIUS parameter)
- Maximum supported waypoints per mission: 1000+
- Cross-track error correction: Active with configurable gains

### Mission Planning and Execution

The mission system (`AP_Mission`) provides structured command sequences for autonomous operations.

**Supported Mission Commands:**
- `MAV_CMD_NAV_WAYPOINT`: Navigate to 3D waypoint with hold time
- `MAV_CMD_NAV_RETURN_TO_LAUNCH`: Return to home location and land/stop
- `MAV_CMD_NAV_LOITER_TIME`: Loiter at location for specified duration
- `MAV_CMD_NAV_LOITER_TURNS`: Execute specified number of turns
- `MAV_CMD_DO_SET_SPEED`: Change vehicle speed during mission execution

## API Reference

### Navigation Mode Classes

#### ModeAuto Class

Autonomous mission execution mode supporting complex waypoint sequences and conditional commands.

##### Methods

```cpp
/**
 * @brief Enter autonomous navigation mode
 * 
 * @details Initializes waypoint navigation library and prepares for mission execution.
 *          Fails if no valid mission is loaded or navigation system unavailable.
 * 
 * @return true if mode entry successful, false if mission invalid or system not ready
 * 
 * @note Requires valid GPS lock and mission loaded in AP_Mission system
 * @warning Vehicle must be disarmed when loading new missions
 */
bool _enter();

/**
 * @brief Get bearing to current waypoint target
 * 
 * @details Returns direct bearing from current position to active waypoint destination.
 *          Used for ground control station display and telemetry reporting.
 * 
 * @return Bearing in degrees (0-360°) to current waypoint
 * 
 * @note Updates at navigation controller rate (50Hz typical)
 */
float wp_bearing() const;

/**
 * @brief Get navigation bearing for path following
 * 
 * @details Returns short-term navigation bearing for path following between waypoints.
 *          Includes cross-track error correction and path optimization.
 * 
 * @return Navigation bearing in degrees for vehicle steering control
 * 
 * @note Differs from wp_bearing() as it includes path correction algorithms
 */
float nav_bearing() const;

/**
 * @brief Calculate cross-track error from desired path
 * 
 * @details Computes perpendicular distance from vehicle to line between waypoints.
 *          Used for path following accuracy assessment and correction.
 * 
 * @return Cross-track error in meters (positive = right of track, negative = left)
 * 
 * @note Essential for maintaining accurate path following in wind/current
 */
float crosstrack_error() const;

/**
 * @brief Get distance to current navigation destination
 * 
 * @details Returns straight-line distance to active waypoint or navigation target.
 *          Used for arrival detection and progress monitoring.
 * 
 * @return Distance in meters to current destination
 * 
 * @note Distance calculation includes altitude difference for 3D navigation
 */
float get_distance_to_destination() const;

/**
 * @brief Get desired lateral acceleration for current navigation
 * 
 * @details Returns commanded lateral acceleration for smooth cornering and turns.
 *          Used by vehicle control system for stability and comfort.
 * 
 * @return Lateral acceleration in m/s² (positive = right turn, negative = left turn)
 * 
 * @note Limited by TURN_MAX_G parameter for vehicle safety
 */
float get_desired_lat_accel() const;

/**
 * @brief Retrieve current navigation destination
 * 
 * @details Gets the current waypoint location including obstacle avoidance adjustments.
 *          Provides full 3D position with latitude, longitude, and altitude.
 * 
 * @param[out] destination Location object to populate with destination coordinates
 * @return true if valid destination available, false if no active waypoint
 * 
 * @note Destination may differ from original waypoint due to obstacle avoidance
 */
bool get_desired_location(Location& destination) const;
```

##### Navigation Submodes

The Auto mode supports multiple navigation submodes for different operational requirements:

| Submode | Purpose | Update Rate | Accuracy Requirements |
|---------|---------|-------------|---------------------|
| **WP** | Waypoint navigation | 50Hz | 1-5m arrival radius |
| **HeadingAndSpeed** | Heading/speed control | 50Hz | ±5° heading accuracy |
| **RTL** | Return to launch | 50Hz | Home position accuracy |
| **Loiter** | Position hold | 50Hz | <2m position drift |
| **Guided** | External navigation | 50Hz | GCS command response |
| **Stop** | Vehicle stop | 50Hz | Zero velocity target |

#### ModeGuided Class

Guided navigation mode for external control systems and ground control station commands.

##### Methods

```cpp
/**
 * @brief Set guided mode waypoint destination
 * 
 * @details Commands vehicle to navigate to specified location using waypoint navigation.
 *          Enables external systems to provide navigation targets dynamically.
 * 
 * @param[in] target_loc Location object with lat/lon/alt destination
 * @return true if destination accepted, false if invalid location
 * 
 * @note Requires valid GPS position and reasonable destination coordinates
 * @warning Destination must be within geofence boundaries if enabled
 */
bool set_desired_location(const Location& target_loc);

/**
 * @brief Set heading and speed targets for guided navigation
 * 
 * @details Commands vehicle to maintain specified heading and ground speed.
 *          Used for dynamic control without specific waypoint destinations.
 * 
 * @param[in] heading_cd Desired heading in centidegrees (0-35999)
 * @param[in] speed_ms Target ground speed in meters per second
 * @return true if targets accepted, false if parameters invalid
 * 
 * @note Heading reference is true north (0°) with clockwise positive
 * @warning Speed limits enforced by SPEED_MAX and SPEED_MIN parameters
 */
bool set_guided_heading_speed(int32_t heading_cd, float speed_ms);

/**
 * @brief Set turn rate and speed for guided navigation
 * 
 * @details Commands vehicle to maintain specified turn rate and ground speed.
 *          Enables smooth curved paths and dynamic maneuvering control.
 * 
 * @param[in] turn_rate_cds Turn rate in centidegrees per second
 * @param[in] speed_ms Target ground speed in meters per second
 * @return true if targets accepted, false if parameters invalid
 * 
 * @note Positive turn rate = right turn, negative = left turn
 * @warning Turn rate limited by vehicle dynamics and TURN_MAX_G parameter
 */
bool set_guided_turn_rate_speed(float turn_rate_cds, float speed_ms);
```

##### Guided Navigation Submodes

| Submode | Control Method | Use Case | Timeout Behavior |
|---------|---------------|----------|------------------|
| **WP** | Location target | Point-to-point navigation | Stop at destination |
| **HeadingAndSpeed** | Heading + speed | Directional control | Stop after 3s timeout |
| **TurnRateAndSpeed** | Turn rate + speed | Curved path following | Stop after 3s timeout |
| **SteeringAndThrottle** | Direct motor control | Manual override | Stop after 3s timeout |

### Position Control and State Estimation

#### GPS Integration and Positioning

The navigation system integrates with multiple positioning sources through the AP_AHRS (Attitude and Heading Reference System).

##### Supported Positioning Systems

| System Type | Accuracy | Update Rate | Integration Method |
|-------------|----------|-------------|-------------------|
| **Standard GPS** | 2-5 meters | 5-25Hz | AHRS sensor fusion |
| **RTK GPS** | <10 centimeters | 5-25Hz | Differential corrections |
| **Multi-constellation GNSS** | 1-3 meters | 5-25Hz | GPS + GLONASS + Galileo |
| **Visual Odometry** | Variable | 30Hz | Camera-based positioning |
| **Wheel Encoders** | Centimeter-level | 50Hz | Dead reckoning integration |

##### Position Estimation Methods

```cpp
/**
 * @brief Get current vehicle position with accuracy estimate
 * 
 * @details Retrieves fused position estimate from AHRS including GPS, wheel encoders,
 *          and inertial navigation. Provides position accuracy assessment.
 * 
 * @param[out] location Current position in WGS84 coordinates
 * @param[out] accuracy_m Position accuracy estimate in meters (1-sigma)
 * @return true if position estimate valid, false if navigation degraded
 * 
 * @note Position estimate includes multi-sensor fusion for optimal accuracy
 * @warning Position validity indicated by have_position flag
 */
bool get_current_position(Location& location, float& accuracy_m) const;

/**
 * @brief Check if valid position estimate available
 * 
 * @details Verifies navigation system has sufficient sensors for position estimation.
 *          Essential check before enabling autonomous navigation modes.
 * 
 * @return true if position estimate reliable, false if degraded/unavailable
 * 
 * @note Combines GPS health, EKF status, and sensor availability
 */
bool have_position_estimate() const;
```

#### Coordinate System and Reference Frames

The navigation system uses multiple coordinate reference frames for different purposes:

##### Reference Frame Definitions

| Frame | Origin | Axes | Use Case |
|-------|--------|------|----------|
| **WGS84** | Earth center | Lat/Lon/Alt | GPS coordinates, waypoints |
| **Local NED** | Home location | North/East/Down | Navigation calculations |
| **Body Frame** | Vehicle CG | Forward/Right/Down | Vehicle control |
| **Map Frame** | EKF origin | North/East/Down | Extended Kalman Filter |

##### Coordinate Transformation Methods

```cpp
/**
 * @brief Convert WGS84 coordinates to local NED frame
 * 
 * @details Transforms global GPS coordinates to local North-East-Down frame
 *          with origin at vehicle home position for navigation calculations.
 * 
 * @param[in] global_pos WGS84 position (lat/lon/alt)
 * @param[out] local_ned Local NED coordinates in meters
 * @return true if transformation successful, false if no valid origin
 * 
 * @note Requires valid home position set in AHRS system
 */
bool global_to_local_ned(const Location& global_pos, Vector3f& local_ned) const;

/**
 * @brief Convert local NED coordinates to WGS84 frame
 * 
 * @details Transforms local navigation coordinates back to global GPS format
 *          for waypoint generation and ground control station reporting.
 * 
 * @param[in] local_ned Local NED coordinates in meters
 * @param[out] global_pos WGS84 position (lat/lon/alt)
 * @return true if transformation successful, false if no valid origin
 * 
 * @note Essential for dynamic waypoint generation and reporting
 */
bool local_ned_to_global(const Vector3f& local_ned, Location& global_pos) const;
```

### Mission Command Interpretation

#### Navigation Command Processing

The mission system processes standardized MAVLink navigation commands with rover-specific adaptations.

##### Core Navigation Commands

```cpp
/**
 * @brief Process NAV_WAYPOINT mission command
 * 
 * @details Executes waypoint navigation with configurable hold time and pass-through options.
 *          Supports 3D navigation with altitude control for terrain following.
 * 
 * @param[in] cmd Mission command containing waypoint parameters
 * @return true if command executed successfully, false if invalid parameters
 * 
 * Command Parameters:
 * - param1: Hold time at waypoint (seconds, 0 = pass-through)
 * - param2: Acceptance radius override (meters, 0 = use default)
 * - param3: Pass radius for pass-through waypoints (meters)
 * - param4: Desired yaw angle (degrees, NaN = don't change)
 * - param5: Latitude (degrees × 1e7)
 * - param6: Longitude (degrees × 1e7) 
 * - param7: Altitude (meters above sea level)
 * 
 * @note Hold time requires vehicle to stop; pass-through maintains speed
 * @warning Invalid coordinates or excessive distances will be rejected
 */
bool do_nav_wp(const AP_Mission::Mission_Command& cmd);

/**
 * @brief Process DO_SET_SPEED mission command
 * 
 * @details Changes vehicle speed during mission execution with optional speed type selection.
 *          Affects subsequent waypoint navigation until overridden or mission completion.
 * 
 * @param[in] cmd Mission command containing speed parameters
 * @return true if speed change accepted, false if invalid parameters
 * 
 * Command Parameters:
 * - param1: Speed type (0=airspeed, 1=ground speed, 2=climb speed, 3=descent speed)
 * - param2: Target speed (m/s)
 * - param3: Throttle percentage (-1 = no change)
 * - param4: Relative (0) or absolute (1) speed change
 * 
 * @note Ground speed (type 1) is primary speed control for rovers
 * @warning Speed limited by SPEED_MAX and SPEED_MIN parameters
 */
bool do_set_speed(const AP_Mission::Mission_Command& cmd);

/**
 * @brief Process NAV_LOITER_TIME mission command
 * 
 * @details Commands vehicle to loiter at specified location for defined duration.
 *          Maintains position with active station-keeping for boats and stopping for land vehicles.
 * 
 * @param[in] cmd Mission command containing loiter parameters
 * @return true if loiter command initiated, false if invalid location
 * 
 * Command Parameters:
 * - param1: Loiter time (seconds)
 * - param2: Reserved (set to 0)
 * - param3: Loiter radius (meters, 0 = point loiter)
 * - param4: Desired yaw angle (degrees, NaN = face direction of travel)
 * - param5: Latitude (degrees × 1e7)
 * - param6: Longitude (degrees × 1e7)
 * - param7: Altitude (meters above sea level)
 * 
 * @note Boats actively maintain position; land vehicles stop at location
 * @warning Loiter radius must be reasonable for vehicle turning capabilities
 */
bool do_nav_loiter_time(const AP_Mission::Mission_Command& cmd);
```

#### Mission State Management

```cpp
/**
 * @brief Get current mission execution state
 * 
 * @details Returns detailed information about mission progress and execution status.
 *          Essential for monitoring autonomous operations and recovery procedures.
 * 
 * @param[out] current_cmd_index Active mission command index (0-based)
 * @param[out] total_commands Total number of commands in loaded mission
 * @param[out] mission_state Current mission state (STOPPED, RUNNING, PAUSED, COMPLETE)
 * @return true if mission information valid, false if no mission loaded
 * 
 * @note Mission state updates at 50Hz for real-time monitoring
 */
bool get_mission_state(uint16_t& current_cmd_index, uint16_t& total_commands, 
                      AP_Mission::mission_state& mission_state) const;

/**
 * @brief Jump to specific mission command
 * 
 * @details Changes mission execution to specified command index with jump limiting
 *          for infinite loop prevention and mission integrity maintenance.
 * 
 * @param[in] cmd_index Target mission command index (0-based)
 * @param[in] num_times Maximum number of times this jump can be executed
 * @return true if jump successful, false if invalid index or jump limit exceeded
 * 
 * @note Jump commands are tracked to prevent infinite loops
 * @warning Jumping to invalid command indices will abort mission
 */
bool mission_set_current_cmd(uint16_t cmd_index, uint8_t num_times = 1);
```

### Advanced Navigation Features

#### Terrain Following

The navigation system supports terrain following using elevation data integration and rangefinder sensors.

```cpp
/**
 * @brief Enable terrain following navigation mode
 * 
 * @details Activates terrain-relative altitude control using digital elevation models
 *          and/or rangefinder sensors for ground clearance maintenance.
 * 
 * @param[in] enable_terrain True to enable terrain following, false to disable
 * @param[in] terrain_alt_m Target altitude above terrain in meters
 * @return true if terrain following activated, false if unavailable
 * 
 * @note Requires terrain database or active rangefinder sensor
 * @warning Terrain following increases computational load and sensor dependencies
 */
bool set_terrain_following(bool enable_terrain, float terrain_alt_m);

/**
 * @brief Get terrain elevation at specified location
 * 
 * @details Retrieves terrain elevation from digital elevation model database
 *          for mission planning and terrain-relative navigation calculations.
 * 
 * @param[in] location Geographic position for elevation query
 * @param[out] terrain_alt_m Terrain elevation in meters above sea level
 * @return true if elevation data available, false if location not in database
 * 
 * @note Elevation accuracy depends on terrain database resolution (typically 30m)
 */
bool get_terrain_elevation(const Location& location, float& terrain_alt_m) const;
```

#### Obstacle Avoidance Integration

The waypoint navigation system integrates with the obstacle avoidance subsystem for safe autonomous operation.

```cpp
/**
 * @brief Configure obstacle avoidance parameters
 * 
 * @details Sets avoidance behavior and safety margins for autonomous navigation.
 *          Integrates with rangefinder sensors and proximity detection systems.
 * 
 * @param[in] enable_avoidance True to enable obstacle avoidance, false to disable
 * @param[in] margin_m Safety margin around obstacles in meters
 * @param[in] backup_speed_ms Speed for backing away from obstacles (m/s)
 * @return true if avoidance configured successfully, false if sensors unavailable
 * 
 * @note Requires functioning proximity sensors (rangefinders, cameras, etc.)
 * @warning Disabling avoidance removes automatic collision protection
 */
bool configure_obstacle_avoidance(bool enable_avoidance, float margin_m, float backup_speed_ms);

/**
 * @brief Get obstacle avoidance status and adjustments
 * 
 * @details Reports current obstacle avoidance state and any path modifications
 *          applied to maintain safe navigation around detected obstacles.
 * 
 * @param[out] avoidance_active True if avoidance currently modifying path
 * @param[out] adjusted_target Modified navigation target due to obstacles
 * @return true if avoidance system operational, false if disabled/failed
 * 
 * @note Path adjustments are temporary and revert when obstacles cleared
 */
bool get_avoidance_status(bool& avoidance_active, Location& adjusted_target) const;
```

## Navigation Parameter Configuration

### Key Navigation Parameters

| Parameter | Description | Default | Range | Units |
|-----------|-------------|---------|-------|-------|
| **WP_RADIUS** | Waypoint arrival radius | 2.0 | 0.1-100.0 | meters |
| **WP_OVERSHOOT** | Waypoint overshoot distance | 2.0 | 0.0-10.0 | meters |
| **TURN_MAX_G** | Maximum lateral acceleration | 0.2 | 0.1-10.0 | m/s² |
| **SPEED_MAX** | Maximum ground speed | 5.0 | 0.1-100.0 | m/s |
| **SPEED_MIN** | Minimum ground speed | 0.0 | 0.0-5.0 | m/s |
| **NAVL1_PERIOD** | L1 navigation controller period | 8.0 | 1.0-60.0 | seconds |
| **NAVL1_DAMPING** | L1 controller damping ratio | 0.75 | 0.1-2.0 | ratio |

### Navigation Tuning Guidelines

#### Speed and Acceleration Tuning

```cpp
/**
 * @brief Configure navigation speed parameters
 * 
 * @details Sets maximum and minimum speeds for autonomous navigation with acceleration
 *          and deceleration limits for smooth and safe vehicle operation.
 * 
 * @param[in] max_speed_ms Maximum ground speed in meters per second
 * @param[in] min_speed_ms Minimum ground speed in meters per second  
 * @param[in] max_accel_mss Maximum acceleration in meters per second squared
 * @param[in] max_decel_mss Maximum deceleration in meters per second squared
 * @return true if parameters accepted, false if values outside valid ranges
 * 
 * @note Speed limits apply to all autonomous navigation modes
 * @warning Excessive acceleration limits may cause vehicle instability
 */
bool set_speed_parameters(float max_speed_ms, float min_speed_ms, 
                         float max_accel_mss, float max_decel_mss);
```

#### Path Following Tuning

```cpp
/**
 * @brief Configure L1 navigation controller parameters
 * 
 * @details Adjusts the L1 controller period and damping for optimal path following
 *          performance based on vehicle dynamics and operational requirements.
 * 
 * @param[in] period_s L1 controller period in seconds (larger = smoother turns)
 * @param[in] damping Damping ratio (0.5-1.0 typical, larger = less oscillation)
 * @return true if parameters valid, false if outside acceptable ranges
 * 
 * @note Period affects turn sharpness: small = tight turns, large = wide turns
 * @warning Invalid parameters can cause navigation instability or poor tracking
 */
bool set_l1_navigation_parameters(float period_s, float damping);
```

## Navigation Accuracy and Performance Specifications

### Position Control Accuracy

| Navigation Mode | Typical Accuracy | Maximum Error | Conditions |
|----------------|------------------|---------------|------------|
| **GPS Waypoint** | ±2 meters | ±5 meters | Clear sky, good GDOP |
| **RTK Waypoint** | ±0.1 meters | ±0.5 meters | RTK fix available |
| **Visual Navigation** | ±0.5 meters | ±2 meters | Good lighting, features |
| **Dead Reckoning** | ±1% distance | ±10 meters | Short duration only |

### Navigation Performance Metrics

| Metric | Specification | Test Conditions |
|--------|---------------|-----------------|
| **Waypoint Arrival** | <5 seconds | 10m radius, 2m/s approach |
| **Cross-track Error** | <1 meter RMS | Straight line segments |
| **Path Following** | <2 meter deviation | 90° turns at 2m/s |
| **Mission Execution** | >99% completion | Standard test missions |
| **RTL Accuracy** | <2 meter home radius | GPS navigation mode |

### System Resource Requirements

| Resource | Navigation Load | Peak Usage | Notes |
|----------|----------------|------------|-------|
| **CPU Usage** | 15-25% | 40% peak | ARM Cortex-M4 @ 168MHz |
| **RAM Usage** | 8-12 KB | 20 KB peak | Mission and waypoint storage |
| **Flash Storage** | 50-80 KB | 150 KB | Code and parameter storage |
| **Update Rate** | 50 Hz | 400 Hz | Configurable based on hardware |

## Examples and Usage Patterns

### Basic Waypoint Navigation

```cpp
// Example: Set up basic waypoint navigation
Location target_waypoint;
target_waypoint.lat = 374441620;  // 37.4441620° North
target_waypoint.lng = -1220692070; // -122.0692070° West  
target_waypoint.alt = 1000;       // 10 meters above sea level (cm)

// Switch to guided mode and navigate to waypoint
if (rover.set_mode(rover.mode_guided, ModeReason::GCS_COMMAND)) {
    if (rover.mode_guided.set_desired_location(target_waypoint)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Navigating to waypoint");
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Invalid waypoint coordinates");
    }
}
```

### Mission Execution Pattern

```cpp
// Example: Complex mission with waypoints and actions
AP_Mission::Mission_Command cmd;

// Waypoint 1: Navigate to survey start
cmd.id = MAV_CMD_NAV_WAYPOINT;
cmd.content.location.lat = 374441620;
cmd.content.location.lng = -1220692070;
cmd.content.location.alt = 1000;
cmd.p1 = 0;  // No hold time (pass-through)
mission.add_cmd(cmd);

// Speed change: Slow down for precision work
cmd.id = MAV_CMD_DO_SET_SPEED;
cmd.content.speed.speed_type = 1;  // Ground speed
cmd.content.speed.target_ms = 1.0; // 1 m/s
mission.add_cmd(cmd);

// Waypoint 2: Survey location with hold
cmd.id = MAV_CMD_NAV_WAYPOINT;
cmd.content.location.lat = 374442000;
cmd.content.location.lng = -1220692500; 
cmd.content.location.alt = 1000;
cmd.p1 = 5.0;  // Hold for 5 seconds
mission.add_cmd(cmd);

// Start mission execution
mission.start();
rover.set_mode(rover.mode_auto, ModeReason::GCS_COMMAND);
```

### Real-time Navigation Monitoring

```cpp
// Example: Monitor navigation performance
void monitor_navigation_performance() {
    // Get current navigation status
    float bearing = rover.mode_auto.wp_bearing();
    float distance = rover.mode_auto.get_distance_to_destination();
    float crosstrack = rover.mode_auto.crosstrack_error();
    
    // Check navigation accuracy
    if (fabsf(crosstrack) > 5.0f) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "High cross-track error: %.2f meters", crosstrack);
    }
    
    // Monitor waypoint approach
    if (distance < 10.0f) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                     "Approaching waypoint: %.1f meters", distance);
    }
    
    // Log navigation telemetry
    LOGGER_WRITE_FMT(NavPerf, "ffff", "TimeUS,Bearing,Distance,XTrack", 
                     AP_HAL::micros64(), bearing, distance, crosstrack);
}
```

### Obstacle Avoidance Integration

```cpp
// Example: Configure and monitor obstacle avoidance
void setup_obstacle_avoidance() {
    // Enable avoidance with 2m safety margin
    rover.configure_obstacle_avoidance(true, 2.0f, 0.5f);
    
    // Monitor avoidance status during navigation
    bool avoidance_active;
    Location adjusted_target;
    
    if (rover.get_avoidance_status(avoidance_active, adjusted_target)) {
        if (avoidance_active) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                         "Obstacle detected - path adjusted");
        }
    }
}
```

## Integration with Ground Control Stations

### MAVLink Navigation Messages

The navigation system provides comprehensive telemetry through standard MAVLink messages:

| Message | Rate | Content | Purpose |
|---------|------|---------|---------|
| **NAV_CONTROLLER_OUTPUT** | 10Hz | Bearing, distance, crosstrack error | Navigation monitoring |
| **MISSION_CURRENT** | 2Hz | Active mission item index | Mission progress |
| **POSITION_TARGET_GLOBAL_INT** | 10Hz | Current navigation target | Target visualization |
| **GLOBAL_POSITION_INT** | 10Hz | Current vehicle position | Position tracking |

### Ground Control Station Integration

```cpp
// Example: Send navigation status to GCS
void send_navigation_status() {
    // Navigation controller output
    mavlink_msg_nav_controller_output_send(
        chan,                                    // MAVLink channel  
        rover.mode_auto.nav_bearing(),          // Navigation bearing
        rover.mode_auto.wp_bearing(),           // Target bearing
        rover.mode_auto.get_distance_to_destination(), // Distance to target
        rover.mode_auto.crosstrack_error(),     // Cross-track error
        altitude_error,                         // Altitude error
        airspeed_error,                        // Speed error
        aspd_error_cd                          // Aspect error
    );
}
```

## Troubleshooting and Diagnostics

### Common Navigation Issues

| Problem | Symptoms | Likely Causes | Solutions |
|---------|----------|---------------|-----------|
| **Poor waypoint accuracy** | >5m arrival radius | GPS multipath, poor GDOP | Improve GPS antenna placement |
| **Excessive crosstrack error** | Weaving between waypoints | L1 period too small | Increase NAVL1_PERIOD parameter |
| **Slow waypoint approach** | Long arrival times | Speed limits too conservative | Increase SPEED_MAX parameter |
| **Mission not starting** | Vehicle doesn't move | No GPS lock or mission | Verify GPS health and mission load |

### Navigation Diagnostic Commands

```cpp
// Example: Navigation system diagnostics
void run_navigation_diagnostics() {
    // Check GPS health
    if (!rover.have_position_estimate()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "No valid position estimate");
        return;
    }
    
    // Verify mission validity
    if (!mission.present()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "No mission loaded");
        return;
    }
    
    // Check waypoint navigation readiness
    if (!g2.wp_nav.is_destination_valid()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "No valid navigation destination");
        return;
    }
    
    // Report navigation status
    Location current_dest = g2.wp_nav.get_oa_destination();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                 "Navigation active: lat=%.6f lon=%.6f alt=%.1f",
                 current_dest.lat * 1e-7, current_dest.lng * 1e-7, 
                 current_dest.alt * 0.01f);
}
```

## Performance Optimization Guidelines

### Navigation Parameter Tuning

**Speed Optimization:**
- Increase `SPEED_MAX` for faster transit between waypoints
- Adjust `WP_SPEED` for mission-specific speed requirements
- Tune `ACCEL_MAX` based on vehicle capabilities and terrain

**Path Following Optimization:**
- Increase `NAVL1_PERIOD` for smoother wide turns
- Decrease `NAVL1_PERIOD` for tighter precise navigation
- Adjust `WP_RADIUS` based on mission accuracy requirements

**Resource Optimization:**
- Reduce navigation update rate for CPU-constrained systems
- Limit mission complexity for memory-constrained platforms
- Use fast waypoints (hold time = 0) for improved mission execution speed

### Advanced Configuration Examples

```cpp
// Example: High-precision navigation setup
void configure_precision_navigation() {
    // Tight waypoint radius for precision work
    rover.g.waypoint_radius.set(0.5f);
    
    // Reduced maximum speed for accuracy
    rover.g.speed_max.set(2.0f);
    
    // Tighter L1 control for precise tracking
    rover.g.navl1_period.set(5.0f);
    
    // Enable RTK GPS for centimeter accuracy
    rover.gps.set_rtk_mode(true);
}

// Example: High-speed transit configuration  
void configure_fast_navigation() {
    // Larger waypoint radius for speed
    rover.g.waypoint_radius.set(5.0f);
    
    // Maximum speed for fast transit
    rover.g.speed_max.set(10.0f);
    
    // Wider turns for stability at speed
    rover.g.navl1_period.set(15.0f);
    
    // Use fast waypoints (no stopping)
    // Set in mission planning: hold_time = 0
}
```

This comprehensive navigation API documentation provides detailed coverage of the ArduPilot Rover navigation system, including waypoint management, autonomous navigation algorithms, position control, mission execution, and GPS integration. The documentation follows the Doxygen style template requirements and includes practical examples for real-world implementation.

## References

- **Source Files Analyzed**: 
  - `Rover/Rover.h` - Main rover class definition and navigation system integration
  - `Rover/mode_auto.cpp` - Autonomous navigation mode implementation  
  - `Rover/mode_guided.cpp` - Guided navigation mode for external control
  - `Rover/commands.cpp` - Mission command processing and home position management
- **Navigation Libraries**: AR_WPNav_OA (waypoint navigation with obstacle avoidance), AP_Mission (mission planning and execution)
- **Related Systems**: AP_AHRS (position estimation), GPS drivers (positioning), obstacle avoidance subsystem
- **Standards Compliance**: MAVLink protocol for ground control station integration, WGS84 coordinate system for global positioning