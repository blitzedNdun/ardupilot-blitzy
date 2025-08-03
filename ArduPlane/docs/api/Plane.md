# ArduPlane Core Vehicle API Reference

## Overview

The `Plane` class serves as the central orchestrator for the ArduPlane fixed-wing and VTOL autopilot system, providing the primary interface for vehicle initialization, control, mode management, and system coordination. This class inherits from `AP_Vehicle` and implements the core functionality required for autonomous and semi-autonomous flight operations.

**Key Responsibilities:**
- **Vehicle Lifecycle Management**: System initialization, main loop execution, and shutdown procedures
- **Flight Mode Coordination**: Mode transitions, validation, and state management across 26+ flight modes
- **Safety System Integration**: Failsafe monitoring, pre-arm checks, and emergency response coordination
- **Sensor Fusion Orchestration**: Integration of IMU, GPS, compass, airspeed, and auxiliary sensors
- **Mission Execution**: Autonomous navigation, waypoint following, and landing operations
- **External Interface Management**: MAVLink communication, companion computer integration, and logging

**⚠️ SAFETY CRITICAL**: The Plane class manages safety-critical flight operations. Improper use of its methods can result in vehicle loss, property damage, or injury. Always validate changes in simulation before flight testing.

## Class Hierarchy

```mermaid
classDiagram
    class AP_Vehicle {
        <<abstract>>
        +setup() void
        +loop() void
        +set_mode(mode, reason) bool
        +init_ardupilot() void
        +failsafe_check() void
        +is_landing() bool
        +is_taking_off() bool
    }
    
    class Plane {
        -Parameters g
        -ParametersG2 g2
        -AP_FixedWing aparm
        -GCS_Plane _gcs
        -AP_Mission mission
        -QuadPlane quadplane
        -Mode* control_mode
        -AP_TECS TECS_controller
        -AP_L1_Control L1_controller
        
        +Plane() 
        +init_ardupilot() void
        +set_mode(mode, reason) bool
        +failsafe_check() void
        +is_landing() bool
        +is_taking_off() bool
        +set_target_location(loc) bool
        +get_target_location(loc) bool
        +get_mode() uint8_t
        +update_current_loc() void
        +set_home_persistently(loc) bool
        +get_wp_distance_m(distance) bool
        +get_wp_bearing_deg(bearing) bool
        +get_wp_crosstrack_error_m(error) bool
    }
    
    class Mode {
        <<abstract>>
        +mode_number() Number
        +name() char*
        +update() void
        +enter() bool
        +exit() void
    }
    
    class ModeManual {
        +mode_number() Number::MANUAL
        +update() void
        +get_pilot_desired_angle() void
    }
    
    class ModeAuto {
        +mode_number() Number::AUTO
        +update() void
        +mission_start() void
        +verify_command() bool
    }
    
    class ModeRTL {
        +mode_number() Number::RTL
        +update() void
        +start_rtl() void
    }
    
    class AP_TECS {
        +update_pitch_throttle() void
        +get_throttle_demand() float
        +get_pitch_demand() float
    }
    
    class AP_L1_Control {
        +navigate_waypoint() void
        +get_nav_bearing() int32_t
        +reached_loiter_target() bool
    }
    
    AP_Vehicle <|-- Plane
    Plane *-- Mode
    Mode <|-- ModeManual
    Mode <|-- ModeAuto
    Mode <|-- ModeRTL
    Plane *-- AP_TECS
    Plane *-- AP_L1_Control
    
    note for Plane "Main vehicle class coordinating\nall flight operations and\nsafety systems"
    note for Mode "Flight mode base class with\n26+ specialized implementations"
    note for AP_TECS "Total Energy Control System\nfor altitude and airspeed control"
    note for AP_L1_Control "L1 guidance controller for\npath following and navigation"
```

## Constructor and Initialization

### `Plane()`

**Purpose**: Constructs the main Plane object and initializes all subsystem references.

**Details**: 
- Initializes all member variables to safe default states
- Sets up subsystem object references and function pointers
- Configures parameter system with default aircraft parameters
- Establishes mission callback functions for autonomous operations

**Usage Example**:
```cpp
// Global Plane instance (defined in ArduPlane/Plane.cpp)
Plane plane;

// The constructor is called automatically during static initialization
// No direct constructor calls are needed in application code
```

**Note**: The constructor runs before `init_ardupilot()` and should not perform hardware initialization or complex operations.

### `void init_ardupilot()`

**Purpose**: Primary system initialization function that configures all hardware, initializes subsystems, and prepares the vehicle for operation.

**Details**:
- Initializes inertial navigation system (INS) and calibrates sensors
- Configures RC input/output channels and sets up control surface mapping
- Initializes communication systems (MAVLink, telemetry, GCS interfaces)
- Sets up mission planning system and parameter management
- Establishes failsafe monitoring and safety system configuration
- Performs ground start procedures and pre-flight validation

**Safety Considerations**:
- **⚠️ WARNING**: This function must complete successfully before vehicle arming
- **⚠️ WARNING**: Sensor calibration failures will prevent safe flight operations
- **⚠️ WARNING**: RC system failure during initialization requires manual intervention

**Implementation Flow**:
```cpp
void Plane::init_ardupilot()
{
    // 1. Initialize core sensors and navigation
    ins.set_log_raw_bit(MASK_LOG_IMU_RAW);
    barometer.init();
    gps.init();
    
    // 2. Configure control systems
    rollController.convert_pid();
    pitchController.convert_pid();
    
    // 3. Setup communication interfaces
    gcs().setup_uarts();
    
    // 4. Initialize RC and servo systems
    rc().init();
    init_rc_out_main();
    
    // 5. Configure mission and navigation
    mission.init();
    set_mode(mode_initializing, ModeReason::INITIALISED);
    
    // 6. Perform ground start and sensor calibration
    startup_INS();
    
    // 7. Set initial flight mode
    set_mode_by_number((enum Mode::Number)g.initial_mode.get(), 
                       ModeReason::INITIALISED);
}
```

**Return**: None (void function)

**Note**: Initialization failures are reported through GCS messages and prevent vehicle arming.

## Mode Management System

### `bool set_mode(Mode& new_mode, const ModeReason reason)`

**Purpose**: Primary mode transition function that safely changes the vehicle's flight mode with comprehensive validation and safety checks.

**Parameters**:
- `new_mode`: Reference to the target Mode object to transition into
- `reason`: Enumerated reason for the mode change (pilot command, failsafe, etc.)

**Returns**: 
- `true`: Mode change successful and vehicle is operating in new mode
- `false`: Mode change rejected due to safety checks or system constraints

**Details**:
- Validates mode transition legality based on current system state
- Performs pre-arm checks for autonomous modes requiring GPS position
- Executes exit procedures for current mode and entry procedures for new mode
- Updates mode change timing for telemetry and logging systems
- Integrates with failsafe system to prevent unsafe mode transitions during emergencies

**Safety Validations**:
- **GPS Lock Requirement**: AUTO, RTL, LOITER modes require valid GPS position
- **Pre-arm Status**: Autonomous modes blocked until all pre-arm checks pass
- **Battery Voltage**: Critical modes prevented when battery voltage is below safe threshold
- **Airspeed Validity**: Modes requiring airspeed blocked when sensor is unhealthy
- **Geofence Status**: Mode changes blocked when outside configured flight boundaries

**Usage Examples**:

```cpp
// Example 1: Manual mode transition from pilot command
if (plane.set_mode(plane.mode_manual, ModeReason::RC_COMMAND)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Manual mode engaged");
} else {
    gcs().send_text(MAV_SEVERITY_WARNING, "Manual mode transition failed");
}

// Example 2: Autonomous mode with safety validation
if (plane.set_mode(plane.mode_auto, ModeReason::GCS_COMMAND)) {
    // Mission execution will begin automatically
    plane.mission.start_or_resume();
} else {
    // Check pre-arm status and GPS health
    if (!plane.arming.pre_arm_checks(false)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Pre-arm checks failed for AUTO mode");
    }
}

// Example 3: Emergency failsafe mode transition
if (plane.any_failsafe_triggered()) {
    // Failsafe system will automatically select appropriate recovery mode
    plane.set_mode(plane.mode_rtl, ModeReason::RADIO_FAILSAFE);
}
```

**Warning**: Mode transitions during critical flight phases (takeoff, landing) require extra validation to ensure safety.

### `bool set_mode(const uint8_t mode, const ModeReason reason)`

**Purpose**: Overloaded mode transition function accepting numerical mode identifiers for MAVLink and parameter compatibility.

**Parameters**:
- `mode`: Numerical mode identifier (0-255) corresponding to Mode::Number enumeration
- `reason`: Enumerated reason for the mode change

**Returns**: 
- `true`: Mode change successful
- `false`: Invalid mode number or mode change rejected

**Details**:
- Validates mode number against available flight modes
- Converts numerical identifier to corresponding Mode object reference
- Delegates to primary `set_mode(Mode&, ModeReason)` function for actual transition
- Provides backward compatibility with legacy mode selection systems

**Usage Example**:
```cpp
// Set mode using numerical identifier (from MAVLink command)
uint8_t requested_mode = 4; // ACRO mode
if (plane.set_mode(requested_mode, ModeReason::GCS_COMMAND)) {
    gcs().send_text(MAV_SEVERITY_INFO, "ACRO mode engaged");
}
```

### `uint8_t get_mode() const`

**Purpose**: Returns the current flight mode as a numerical identifier for telemetry and external interface compatibility.

**Returns**: Current flight mode number (0-255) corresponding to Mode::Number enumeration

**Details**:
- Provides const-qualified access to current mode information
- Compatible with MAVLink HEARTBEAT message mode field
- Used by ground control stations for mode display and logging

**Usage Example**:
```cpp
uint8_t current_mode = plane.get_mode();
switch (current_mode) {
    case static_cast<uint8_t>(Mode::Number::MANUAL):
        // Handle manual mode operations
        break;
    case static_cast<uint8_t>(Mode::Number::AUTO):
        // Handle autonomous mode operations
        break;
    default:
        // Handle other modes
        break;
}
```

## Navigation and Positioning

### `void update_current_loc()`

**Purpose**: Updates the vehicle's current position estimate by integrating GPS, inertial navigation, and auxiliary positioning sensors.

**Details**:
- Retrieves latest position estimate from AHRS (Attitude and Heading Reference System)
- Integrates GPS position with inertial navigation for improved accuracy
- Updates altitude estimate using barometric and GPS altitude fusion
- Provides position data for navigation controllers and mission management
- Maintains position history for velocity and acceleration calculations

**Execution Context**:
- Called from main control loop at 50Hz frequency
- Executes before navigation calculations and control updates
- Integrates with EKF (Extended Kalman Filter) for state estimation

**Safety Considerations**:
- **⚠️ WARNING**: Navigation accuracy depends on GPS health and EKF status
- **⚠️ WARNING**: Poor position estimates can cause navigation errors and potential crashes
- **⚠️ WARNING**: Always monitor GPS satellite count and HDOP values during flight

**Usage Example**:
```cpp
// Called automatically from main loop - typically not called directly
void Plane::loop()
{
    // Update position estimate
    update_current_loc();
    
    // Use updated position for navigation
    navigate();
    
    // Log position data
    Log_Write_Nav_Tuning();
}

// Access current position after update
Location current_position = plane.current_loc;
float latitude = current_position.lat * 1.0e-7f;  // Convert to degrees
float longitude = current_position.lng * 1.0e-7f; // Convert to degrees
int32_t altitude_cm = current_position.alt;       // Altitude in centimeters
```

### `bool set_home_persistently(const Location &loc)`

**Purpose**: Sets the home position for return-to-launch operations and stores it persistently in non-volatile memory.

**Parameters**:
- `loc`: Location structure containing latitude, longitude, and altitude for home position

**Returns**:
- `true`: Home position set successfully and saved to EEPROM
- `false`: Home position validation failed or storage error occurred

**Details**:
- Validates home location for reasonable latitude/longitude values
- Stores home position in EEPROM for persistence across power cycles
- Updates AHRS system with new home reference for relative position calculations
- Triggers home position update notifications to ground control stations
- Resets relative altitude references and terrain following systems

**Safety Validations**:
- **GPS Lock Requirement**: Home position requires valid GPS fix with HDOP < 2.0
- **Altitude Validation**: Home altitude must be within reasonable range (-1000m to +10000m)
- **Position Sanity Check**: Latitude/longitude values validated against Earth coordinate limits

**Usage Examples**:

```cpp
// Example 1: Set home to current GPS position
Location current_gps_loc;
if (plane.ahrs.get_location(current_gps_loc)) {
    if (plane.set_home_persistently(current_gps_loc)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Home position updated");
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set home position");
    }
}

// Example 2: Set home to specific coordinates
Location custom_home;
custom_home.lat = -35123456;  // Latitude in 1e-7 degrees
custom_home.lng = 149123456;  // Longitude in 1e-7 degrees  
custom_home.alt = 58400;      // Altitude in centimeters (584m MSL)

if (plane.set_home_persistently(custom_home)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Custom home position set");
}

// Example 3: Set home with altitude above ground level
Location home_agl = plane.current_loc;
home_agl.alt = plane.current_loc.alt; // Use current barometric altitude
if (plane.set_home_persistently(home_agl)) {
    // Home is now set with proper altitude reference
}
```

**Warning**: Setting home position during flight can affect RTL behavior and should only be done with careful consideration of safety implications.

### `bool get_wp_distance_m(float &distance) const`

**Purpose**: Retrieves the straight-line distance in meters from the current position to the active waypoint.

**Parameters**:
- `distance`: Reference to float variable that will receive the distance value in meters

**Returns**:
- `true`: Valid waypoint distance calculated and returned
- `false`: No active waypoint or invalid position data

**Details**:
- Calculates great-circle distance using current GPS position and target waypoint
- Accounts for Earth curvature for accurate long-distance measurements
- Updates continuously during autonomous navigation modes
- Used by ground control stations for mission progress monitoring

**Usage Example**:
```cpp
float distance_to_waypoint;
if (plane.get_wp_distance_m(distance_to_waypoint)) {
    if (distance_to_waypoint < 50.0f) {
        gcs().send_text(MAV_SEVERITY_INFO, "Approaching waypoint: %.0fm", distance_to_waypoint);
    }
} else {
    // No active waypoint in current mode
}
```

### `bool get_wp_bearing_deg(float &bearing) const`

**Purpose**: Retrieves the bearing angle in degrees from the current position to the active waypoint.

**Parameters**:
- `bearing`: Reference to float variable that will receive the bearing in degrees (0-360)

**Returns**:
- `true`: Valid waypoint bearing calculated and returned
- `false`: No active waypoint or invalid position data

**Details**:
- Calculates true bearing from current position to waypoint
- Returns bearing in degrees with 0° = North, 90° = East, 180° = South, 270° = West
- Accounts for magnetic declination when configured
- Updates continuously during navigation for accurate heading guidance

**Usage Example**:
```cpp
float bearing_to_waypoint;
if (plane.get_wp_bearing_deg(bearing_to_waypoint)) {
    float heading_error = bearing_to_waypoint - plane.ahrs.yaw_sensor / 100.0f;
    gcs().send_text(MAV_SEVERITY_DEBUG, "Waypoint bearing: %.1f°, heading error: %.1f°", 
                    bearing_to_waypoint, heading_error);
}
```

### `bool get_wp_crosstrack_error_m(float &xtrack_error) const`

**Purpose**: Retrieves the cross-track error in meters, representing the perpendicular distance from the desired flight path.

**Parameters**:
- `xtrack_error`: Reference to float variable that will receive the cross-track error in meters

**Returns**:
- `true`: Valid cross-track error calculated and returned
- `false`: No active navigation path or invalid position data

**Details**:
- Calculates perpendicular distance from current position to the line between previous and current waypoints
- Positive values indicate the aircraft is to the right of the desired track
- Negative values indicate the aircraft is to the left of the desired track
- Used by L1 guidance controller for path following and navigation accuracy assessment

**Usage Example**:
```cpp
float crosstrack_error;
if (plane.get_wp_crosstrack_error_m(crosstrack_error)) {
    if (fabsf(crosstrack_error) > 100.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "High cross-track error: %.1fm", crosstrack_error);
    }
}
```

## Safety and Failsafe System

### `void failsafe_check()`

**Purpose**: Primary safety monitoring function that continuously evaluates system health and triggers appropriate failsafe responses when dangerous conditions are detected.

**Details**:
- Monitors RC (Radio Control) signal integrity and triggers radio failsafe when signal is lost
- Evaluates battery voltage and current consumption for power system failsafes
- Checks GPS signal quality and satellite count for navigation failsafes
- Monitors ground control station communication health via MAVLink heartbeat messages
- Integrates with geofence system to detect boundary violations
- Coordinates multiple simultaneous failsafe conditions using priority-based response system

**Failsafe Monitoring Systems**:

| Failsafe Type | Trigger Condition | Default Response | Safety Priority |
|---------------|------------------|------------------|-----------------|
| **Radio Failsafe** | RC signal loss > 3 seconds | RTL (Return to Launch) | High |
| **Battery Failsafe** | Voltage < critical threshold | Emergency Land | Critical |
| **GCS Failsafe** | MAVLink heartbeat loss > 5 seconds | Continue Mission | Medium |
| **GPS Failsafe** | GPS loss > 20 seconds | Dead Reckoning → Land | High |
| **Geofence Failsafe** | Boundary violation | RTL or Circle | Medium |
| **EKF Failsafe** | Navigation variance too high | Emergency stabilization | Critical |

**Safety Response Priority**:
```cpp
// Failsafe priority order (highest to lowest priority)
static constexpr int8_t _failsafe_priorities[] = {
    Failsafe_Action_Terminate,    // Immediate motor shutdown
    Failsafe_Action_Parachute,    // Deploy recovery parachute
    Failsafe_Action_QLand,        // VTOL emergency landing
    Failsafe_Action_Land,         // Fixed-wing emergency landing
    Failsafe_Action_RTL,          // Return to launch point
    Failsafe_Action_None,         // Continue current operation
};
```

**Execution Context**:
- Called from main control loop at 50Hz frequency
- Executes independently of flight mode to ensure continuous safety monitoring
- Integrates with vehicle arming system to prevent unsafe operations

**Usage Example**:
```cpp
// Called automatically from scheduler - typically not invoked directly
void Plane::loop()
{
    // Continuous safety monitoring
    failsafe_check();
    
    // Check if any failsafe condition is active
    if (any_failsafe_triggered()) {
        // Failsafe response is handled automatically
        // Log the condition for analysis
        Log_Write_Status();
    }
}

// Manual failsafe status check
bool is_safe_to_arm = !plane.any_failsafe_triggered() && 
                      plane.arming.pre_arm_checks(false);
```

**⚠️ CRITICAL SAFETY WARNING**: The failsafe system is the last line of defense against vehicle loss. Never disable failsafe monitoring in flight, and always test failsafe responses in simulation before relying on them in actual flight operations.

### `bool is_landing() const`

**Purpose**: Determines if the aircraft is currently in a landing phase, which affects numerous safety systems and operational parameters.

**Returns**:
- `true`: Aircraft is actively executing landing procedures
- `false`: Aircraft is not in landing phase

**Details**:
- Evaluates current flight stage against landing-specific phases
- Considers both fixed-wing and VTOL landing procedures
- Used by safety systems to modify failsafe responses during critical landing phase
- Affects battery failsafe behavior (may continue landing instead of RTL)
- Integrates with terrain avoidance and obstacle detection systems

**Landing Phase Detection**:
```cpp
bool Plane::is_landing() const
{
    // Check multiple landing indicators
    return (flight_stage == AP_FixedWing::FlightStage::LAND) ||
           (control_mode == &mode_qland) ||
           (control_mode == &mode_auto && auto_state.wp_is_land_approach) ||
           (in_auto_mission_id(MAV_CMD_NAV_LAND)) ||
           (landing.is_commanded_go_around());
}
```

**Safety Implications**:
- **Reduced Failsafe Sensitivity**: Some failsafes are suppressed during landing to prevent aborts
- **Modified Battery Behavior**: Battery failsafe may continue landing instead of triggering RTL
- **Terrain Following**: Landing phases disable terrain following to ensure ground contact
- **Control Authority**: Landing modes may use different control parameters for touchdown

**Usage Example**:
```cpp
// Check landing status for operational decisions
if (plane.is_landing()) {
    // Modify operational parameters for landing phase
    if (plane.flight_stage == AP_FixedWing::FlightStage::LAND) {
        // Aircraft is in final landing approach
        // Reduce throttle and prepare for touchdown
    }
    
    // Suppress non-critical warnings during landing
    if (!critical_error_condition) {
        return; // Don't interrupt landing for minor issues
    }
}

// Integration with external systems
if (plane.is_landing() && external_payload_active) {
    // Secure payload systems before touchdown
    secure_payload_for_landing();
}
```

### `bool is_taking_off() const`

**Purpose**: Determines if the aircraft is currently in a takeoff phase, affecting control parameters and safety system behavior.

**Returns**:
- `true`: Aircraft is actively executing takeoff procedures
- `false`: Aircraft is not in takeoff phase

**Details**:
- Monitors takeoff altitude thresholds and airspeed targets
- Considers both conventional and VTOL takeoff procedures
- Used to modify control gains during critical takeoff phase
- Affects failsafe behavior to prevent premature RTL during takeoff
- Integrates with runway detection and obstacle avoidance systems

**Takeoff Phase Detection**:
```cpp
bool Plane::is_taking_off() const
{
    // Multiple takeoff condition checks
    return (flight_stage == AP_FixedWing::FlightStage::TAKEOFF) ||
           (control_mode == &mode_takeoff) ||
           (control_mode == &mode_auto && !auto_state.takeoff_complete) ||
           (in_auto_mission_id(MAV_CMD_NAV_TAKEOFF)) ||
           (in_auto_mission_id(MAV_CMD_NAV_VTOL_TAKEOFF));
}
```

**Safety Considerations**:
- **Extended Failsafe Delays**: Radio failsafe may be delayed during initial takeoff phase
- **Ground Effect Compensation**: Control systems account for ground proximity effects
- **Minimum Altitude Enforcement**: Prevents premature mode changes before safe altitude
- **Runway Tracking**: Maintains runway heading until sufficient altitude is reached

**Usage Example**:
```cpp
// Takeoff-specific operational logic
if (plane.is_taking_off()) {
    // Apply takeoff-specific control parameters
    if (plane.auto_state.takeoff_altitude_rel_cm > 0 && 
        plane.current_loc.alt < plane.auto_state.takeoff_altitude_rel_cm) {
        // Still climbing to takeoff altitude
        // Maintain runway heading and climb rate
    }
    
    // Modify failsafe behavior during takeoff
    if (plane.failsafe.rc_failsafe && plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF) {
        // Continue takeoff to safe altitude before executing RTL
        if (plane.current_loc.alt - plane.home.alt > plane.g.RTL_altitude * 100) {
            // Now safe to execute RTL
            plane.set_mode(plane.mode_rtl, ModeReason::RADIO_FAILSAFE);
        }
    }
}
```

## Mission and Autonomous Flight

### `bool set_target_location(const Location& target_loc)`

**Purpose**: Sets a target location for guided mode operations, enabling dynamic waypoint updates from external systems or companion computers.

**Parameters**:
- `target_loc`: Location structure containing target latitude, longitude, and altitude

**Returns**:
- `true`: Target location accepted and navigation updated
- `false`: Invalid location or current mode doesn't support guided navigation

**Details**:
- Validates target location for reasonable coordinate values and altitude constraints
- Updates internal navigation targets for immediate path following
- Integrates with terrain following system when enabled
- Supports both absolute and relative altitude specifications
- Compatible with MAVLink guided mode commands and companion computer control

**Location Validation**:
- **Coordinate Bounds**: Latitude -90° to +90°, Longitude -180° to +180°
- **Altitude Limits**: Configurable minimum and maximum altitude constraints
- **Distance Limits**: Optional maximum distance from home position for safety
- **Geofence Compliance**: Target must be within configured flight boundaries

**Usage Examples**:

```cpp
// Example 1: Set guided target from GPS coordinates
Location target;
target.lat = -35123456;    // Latitude in 1e-7 degrees
target.lng = 149123456;    // Longitude in 1e-7 degrees
target.alt = 10000;        // Altitude in centimeters (100m)

if (plane.set_target_location(target)) {
    // Switch to guided mode for autonomous navigation
    plane.set_mode(plane.mode_guided, ModeReason::GCS_COMMAND);
    gcs().send_text(MAV_SEVERITY_INFO, "Navigating to guided target");
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "Invalid target location");
}

// Example 2: Dynamic waypoint update from companion computer
void update_guided_target(float lat_deg, float lng_deg, float alt_m) {
    Location new_target;
    new_target.lat = lat_deg * 1e7;           // Convert to 1e-7 degrees
    new_target.lng = lng_deg * 1e7;           // Convert to 1e-7 degrees
    new_target.alt = alt_m * 100;             // Convert to centimeters
    
    if (plane.control_mode == &plane.mode_guided) {
        if (plane.set_target_location(new_target)) {
            // Target updated successfully
            float distance;
            if (plane.get_wp_distance_m(distance)) {
                gcs().send_text(MAV_SEVERITY_DEBUG, "New target: %.0fm", distance);
            }
        }
    }
}

// Example 3: Terrain-following guided navigation
Location terrain_target = plane.current_loc;
terrain_target.lat += 1000000;  // Move 0.1 degrees north
terrain_target.alt = 15000;     // 150m AGL when terrain following enabled

#if AP_TERRAIN_AVAILABLE
if (plane.terrain.enabled()) {
    terrain_target.flags.terrain_alt = 1;  // Enable terrain-relative altitude
}
#endif

plane.set_target_location(terrain_target);
```

**Safety Warnings**:
- **⚠️ WARNING**: Always validate target locations are within safe flight boundaries
- **⚠️ WARNING**: Rapid target changes can cause aggressive maneuvering and potential structural stress
- **⚠️ WARNING**: Ensure adequate altitude margins when using terrain-following targets

### `bool get_target_location(Location& target_loc)`

**Purpose**: Retrieves the current navigation target location for external monitoring and coordination systems.

**Parameters**:
- `target_loc`: Reference to Location structure that will receive the current target coordinates

**Returns**:
- `true`: Valid target location retrieved and copied to parameter
- `false`: No active navigation target or invalid navigation state

**Details**:
- Returns active waypoint location during autonomous navigation modes
- Provides guided mode target for external system coordination
- Includes altitude reference frame information for proper interpretation
- Updates in real-time as mission progresses or guided targets change

**Usage Example**:
```cpp
Location current_target;
if (plane.get_target_location(current_target)) {
    // Convert to human-readable coordinates
    float target_lat = current_target.lat * 1e-7f;
    float target_lng = current_target.lng * 1e-7f;
    float target_alt_m = current_target.alt * 0.01f;
    
    gcs().send_text(MAV_SEVERITY_DEBUG, "Target: %.6f, %.6f @ %.1fm", 
                    target_lat, target_lng, target_alt_m);
    
    // Calculate progress towards target
    float distance, bearing;
    if (plane.get_wp_distance_m(distance) && plane.get_wp_bearing_deg(bearing)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Target: %.0fm @ %.0f°", distance, bearing);
    }
}
```

## External Interface Integration

### MAVLink Communication Integration

The Plane class provides comprehensive integration with MAVLink protocol for ground control station communication, telemetry streaming, and mission management.

**Primary GCS Interface**:
```cpp
// Access GCS communication system
GCS_Plane &gcs_interface = plane.gcs();

// Send status messages
gcs_interface.send_text(MAV_SEVERITY_INFO, "Flight mode: %s", plane.control_mode->name());

// Handle MAVLink commands
bool handle_guided_request(const mavlink_set_position_target_global_int_t &packet) {
    Location target_loc;
    target_loc.lat = packet.lat_int;
    target_loc.lng = packet.lon_int;
    target_loc.alt = packet.alt * 100;  // Convert to centimeters
    
    return plane.set_target_location(target_loc);
}
```

### Companion Computer Integration

**ROS 2/DDS Integration**:
```cpp
#if AP_DDS_ENABLED
// Set guided targets from ROS 2 navigation commands
void ros2_guided_callback(const geometry_msgs::PoseStamped& target) {
    Location ros_target;
    
    // Convert ROS coordinates to ArduPilot Location
    // (Implementation depends on coordinate frame conventions)
    convert_ros_to_location(target, ros_target);
    
    if (plane.set_target_location(ros_target)) {
        // Successfully updated guided target
        publish_navigation_feedback(true);
    } else {
        publish_navigation_feedback(false);
    }
}
#endif
```

**Serial Protocol Integration**:
```cpp
// Custom companion computer protocol
void process_companion_command(uint8_t* buffer, size_t length) {
    // Parse custom command format
    CompanionCommand cmd;
    if (parse_companion_message(buffer, length, cmd)) {
        switch (cmd.type) {
            case COMPANION_SET_TARGET:
                plane.set_target_location(cmd.target_location);
                break;
            case COMPANION_MODE_CHANGE:
                plane.set_mode(cmd.requested_mode, ModeReason::COMPANION_COMPUTER);
                break;
            case COMPANION_MISSION_ITEM:
                // Handle mission item upload
                break;
        }
    }
}
```

## Performance Monitoring and Diagnostics

### System Health Monitoring

**Performance Metrics Access**:
```cpp
// Monitor control loop performance
void check_system_performance() {
    // Main loop timing
    uint32_t loop_time_us = plane.scheduler.get_loop_time_us();
    if (loop_time_us > 2500) {  // 400Hz target = 2500us max
        gcs().send_text(MAV_SEVERITY_WARNING, "Slow loop: %u us", loop_time_us);
    }
    
    // CPU load monitoring
    float cpu_load = plane.scheduler.get_filtered_loop_time() / 2500.0f * 100.0f;
    if (cpu_load > 80.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "High CPU load: %.1f%%", cpu_load);
    }
    
    // Memory usage
    uint32_t free_memory = hal.util->available_memory();
    if (free_memory < 1024) {  // Less than 1KB free
        gcs().send_text(MAV_SEVERITY_ERROR, "Low memory: %u bytes", free_memory);
    }
}
```

**Sensor Health Monitoring**:
```cpp
// Check critical sensor status
void monitor_sensor_health() {
    // GPS health
    if (plane.gps.status() < AP_GPS::GPS_OK_FIX_3D) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS health: %d satellites", 
                        plane.gps.num_sats());
    }
    
    // IMU health
    if (!plane.ins.get_gyro_health(0) || !plane.ins.get_accel_health(0)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "IMU health degraded");
    }
    
    // Battery monitoring
    if (plane.battery.has_failsafed()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Battery failsafe active: %.2fV", 
                        plane.battery.voltage());
    }
    
    // EKF health
    float posVar, hgtVar, tasVar;
    Vector3f magVar;
    Vector2f offset;
    if (plane.ahrs.get_variances(posVar, hgtVar, tasVar, magVar, offset)) {
        if (posVar > 100.0f) {  // Position variance threshold
            gcs().send_text(MAV_SEVERITY_WARNING, "EKF position variance: %.1f", posVar);
        }
    }
}
```

## Code Examples and Integration Patterns

### Complete Flight Operation Example

```cpp
/**
 * @brief Complete autonomous flight mission example
 * 
 * @details Demonstrates initialization, mission setup, execution, and landing
 *          with comprehensive error handling and safety monitoring
 */
void execute_autonomous_mission() {
    // 1. Verify system readiness
    if (!plane.arming.pre_arm_checks(false)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Pre-arm checks failed");
        return;
    }
    
    // 2. Set home position if not already set
    if (!plane.ahrs.home_is_set()) {
        Location current_pos;
        if (plane.ahrs.get_location(current_pos)) {
            plane.set_home_persistently(current_pos);
            gcs().send_text(MAV_SEVERITY_INFO, "Home position set");
        } else {
            gcs().send_text(MAV_SEVERITY_ERROR, "Cannot determine position for home");
            return;
        }
    }
    
    // 3. Load mission waypoints
    if (!load_mission_from_storage()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Mission load failed");
        return;
    }
    
    // 4. Arm the vehicle
    if (!plane.arming.arm(AP_Arming::Method::MAVLINK)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Arming failed");
        return;
    }
    
    // 5. Switch to AUTO mode for mission execution
    if (!plane.set_mode(plane.mode_auto, ModeReason::GCS_COMMAND)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "AUTO mode switch failed");
        plane.arming.disarm(AP_Arming::Method::MAVLINK);
        return;
    }
    
    // 6. Monitor mission progress
    uint32_t mission_start_time = AP_HAL::millis();
    while (plane.control_mode == &plane.mode_auto && plane.motors.armed()) {
        // Check for mission completion or timeout
        if (plane.mission.state() == AP_Mission::MISSION_COMPLETE) {
            gcs().send_text(MAV_SEVERITY_INFO, "Mission completed successfully");
            break;
        }
        
        // Safety monitoring during mission
        if (plane.any_failsafe_triggered()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Failsafe triggered during mission");
            // Failsafe handling is automatic
        }
        
        // Mission timeout check (example: 30 minutes)
        if (AP_HAL::millis() - mission_start_time > 30 * 60 * 1000) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Mission timeout - switching to RTL");
            plane.set_mode(plane.mode_rtl, ModeReason::GCS_COMMAND);
            break;
        }
        
        hal.scheduler->delay(1000); // 1 second monitoring interval
    }
    
    // 7. Post-mission procedures
    if (plane.motors.armed()) {
        // Wait for landing completion
        while (!plane.is_landing() && plane.motors.armed()) {
            hal.scheduler->delay(100);
        }
        
        // Auto-disarm after landing (if configured)
        gcs().send_text(MAV_SEVERITY_INFO, "Flight completed");
    }
}
```

### Custom Flight Mode Integration

```cpp
/**
 * @brief Example of integrating custom flight behavior
 * 
 * @details Shows how to create custom flight modes or modify existing ones
 *          while maintaining safety and system integration requirements
 */
class CustomFlightBehavior {
private:
    Plane& vehicle;
    uint32_t behavior_start_time;
    Location initial_position;
    
public:
    CustomFlightBehavior(Plane& plane_ref) : vehicle(plane_ref) {}
    
    bool start_custom_behavior() {
        // Verify prerequisites
        if (!vehicle.motors.armed()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Vehicle must be armed for custom behavior");
            return false;
        }
        
        if (vehicle.is_landing() || vehicle.is_taking_off()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Cannot start during takeoff/landing");
            return false;
        }
        
        // Initialize behavior
        behavior_start_time = AP_HAL::millis();
        initial_position = vehicle.current_loc;
        
        // Switch to guided mode for custom control
        if (!vehicle.set_mode(vehicle.mode_guided, ModeReason::GCS_COMMAND)) {
            return false;
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Custom behavior started");
        return true;
    }
    
    void update_behavior() {
        if (vehicle.control_mode != &vehicle.mode_guided) {
            return; // Behavior not active
        }
        
        uint32_t elapsed_time = AP_HAL::millis() - behavior_start_time;
        
        // Example: Circular pattern around initial position
        float angle = elapsed_time * 0.001f * 0.1f; // 0.1 rad/sec
        float radius = 100.0f; // 100 meter radius
        
        Location target = initial_position;
        target.offset(radius * cosf(angle), radius * sinf(angle));
        target.alt = initial_position.alt + 5000; // 50m above initial altitude
        
        vehicle.set_target_location(target);
        
        // Safety monitoring
        float distance_from_home;
        if (vehicle.get_wp_distance_m(distance_from_home)) {
            if (distance_from_home > 1000.0f) { // 1km safety limit
                gcs().send_text(MAV_SEVERITY_WARNING, "Custom behavior exceeded distance limit");
                vehicle.set_mode(vehicle.mode_rtl, ModeReason::GCS_COMMAND);
            }
        }
        
        // Behavior timeout (5 minutes)
        if (elapsed_time > 5 * 60 * 1000) {
            gcs().send_text(MAV_SEVERITY_INFO, "Custom behavior completed");
            vehicle.set_mode(vehicle.mode_loiter, ModeReason::GCS_COMMAND);
        }
    }
};
```

## Error Handling and Troubleshooting

### Common Integration Issues

**GPS/Navigation Issues**:
```cpp
void diagnose_navigation_issues() {
    // Check GPS status
    if (plane.gps.status() < AP_GPS::GPS_OK_FIX_3D) {
        gcs().send_text(MAV_SEVERITY_ERROR, "GPS fix required: %d sats, HDOP: %.1f", 
                        plane.gps.num_sats(), plane.gps.get_hdop());
        return;
    }
    
    // Check EKF health
    if (!plane.ahrs.healthy()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "AHRS unhealthy - check compass calibration");
        return;
    }
    
    // Check position estimate quality
    float posVar, hgtVar, tasVar;
    Vector3f magVar;
    Vector2f offset;
    if (plane.ahrs.get_variances(posVar, hgtVar, tasVar, magVar, offset)) {
        if (posVar > 100.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Poor position estimate: %.1f", posVar);
        }
    }
}
```

**Mode Transition Failures**:
```cpp
void diagnose_mode_change_failure(Mode& requested_mode) {
    // Check arming status
    if (!plane.motors.armed() && requested_mode.requires_arming()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Mode requires armed vehicle");
        return;
    }
    
    // Check GPS requirements
    if (requested_mode.requires_GPS() && !plane.ahrs.home_is_set()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Mode requires GPS lock and home position");
        return;
    }
    
    // Check failsafe conditions
    if (plane.any_failsafe_triggered()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Cannot change modes during failsafe");
        return;
    }
    
    // Check mode-specific requirements
    if (&requested_mode == &plane.mode_auto) {
        if (!plane.mission.state() == AP_Mission::MISSION_STOPPED) {
            gcs().send_text(MAV_SEVERITY_ERROR, "AUTO mode requires valid mission");
            return;
        }
    }
}
```

## API Reference Summary

### Core Public Methods

| Method | Purpose | Returns | Safety Level |
|--------|---------|---------|--------------|
| `Plane()` | Constructor | N/A | Safe |
| `init_ardupilot()` | System initialization | void | Critical |
| `set_mode(Mode&, ModeReason)` | Mode transition | bool | Critical |
| `set_mode(uint8_t, ModeReason)` | Mode transition by number | bool | Critical |
| `get_mode()` | Current mode query | uint8_t | Safe |
| `update_current_loc()` | Position update | void | Safe |
| `set_home_persistently(Location&)` | Set home position | bool | Important |
| `get_wp_distance_m(float&)` | Waypoint distance | bool | Safe |
| `get_wp_bearing_deg(float&)` | Waypoint bearing | bool | Safe |
| `get_wp_crosstrack_error_m(float&)` | Cross-track error | bool | Safe |
| `failsafe_check()` | Safety monitoring | void | Critical |
| `is_landing()` | Landing status | bool | Safe |
| `is_taking_off()` | Takeoff status | bool | Safe |
| `set_target_location(Location&)` | Guided target | bool | Important |
| `get_target_location(Location&)` | Current target | bool | Safe |

### Safety Classifications

- **Critical**: Methods that directly affect flight safety and must be used with extreme caution
- **Important**: Methods that affect flight behavior but have built-in safety validations
- **Safe**: Query methods and status functions that do not modify vehicle state

### Integration Checklist

Before integrating with the Plane class:

- [ ] **Hardware Setup**: Verify all sensors are calibrated and healthy
- [ ] **Parameter Configuration**: Review and set appropriate parameters for your aircraft
- [ ] **Simulation Testing**: Test all integration code in SITL before hardware testing
- [ ] **Safety Procedures**: Establish emergency procedures and failsafe configurations
- [ ] **Ground Testing**: Verify all systems function correctly on the ground
- [ ] **Flight Testing**: Start with simple, low-risk flight tests before complex operations

### Documentation References

- **Flight Modes**: [ArduPlane Flight Modes API](flight_modes.md)
- **Parameters**: [ArduPlane Parameter Reference](parameters.md)  
- **Navigation**: [ArduPlane Navigation System API](navigation.md)
- **MAVLink Integration**: ArduPilot MAVLink Implementation Guide
- **Safety Systems**: ArduPilot Failsafe and Safety Reference

---

**⚠️ FINAL SAFETY REMINDER**: The ArduPlane system controls a potentially dangerous autonomous vehicle. Always prioritize safety in any integration work:

1. **Test in simulation first** using SITL (Software In The Loop)
2. **Validate all parameters** before flight operations
3. **Maintain emergency procedures** for all operational scenarios
4. **Monitor system health** continuously during operations
5. **Keep current with software updates** and security patches

For additional support and community resources, visit [ardupilot.org](https://ardupilot.org) and the [ArduPilot Discourse Forum](https://discuss.ardupilot.org).