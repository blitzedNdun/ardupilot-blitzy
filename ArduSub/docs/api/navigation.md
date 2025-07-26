# ArduSub Navigation API Reference

**Version**: ArduPilot Latest  
**Last Updated**: 2024  
**Source**: `ArduSub/commands.cpp`, `ArduSub/commands_logic.cpp`, `ArduSub/terrain.cpp`

## Overview

The ArduSub Navigation API provides comprehensive underwater navigation capabilities including waypoint following, position control, depth management, and terrain following adapted for submarine operations. The system integrates with ArduPilot's core navigation libraries while addressing unique underwater challenges including GPS limitations, buoyancy control, and 6-degree-of-freedom motion control.

### Key Features

- **Waypoint Navigation**: Precise 3D waypoint following with underwater-specific path planning
- **Position Hold**: Stable position maintaining with depth control integration  
- **Circle Navigation**: Circular pattern flying with configurable radius and rate
- **Loiter Control**: Station-keeping with pilot input integration
- **Surface Operations**: Intelligent surfacing procedures and emergency ascent
- **Terrain Following**: Limited terrain following using rangefinder data
- **Mission Execution**: Complete autonomous mission execution with underwater adaptations

### Underwater Navigation Challenges

```mermaid
graph TB
    subgraph "Navigation Environment"
        A[GPS Signal Loss<br/>Below Surface] --> B[Dead Reckoning<br/>Navigation]
        C[Pressure Sensors<br/>Depth Control] --> D[Vertical Position<br/>Reference]
        E[Water Currents<br/>Drift Effects] --> F[Position Error<br/>Compensation]
        G[Limited Visibility<br/>Optical Navigation] --> H[Sensor Fusion<br/>Required]
    end
    
    subgraph "ArduSub Solutions"
        B --> I[EKF Integration<br/>State Estimation]
        D --> J[Barometer/Pressure<br/>Altitude Reference]
        F --> K[Current Estimation<br/>Drift Compensation]
        H --> L[Multi-sensor Fusion<br/>IMU+Compass+Depth]
    end
    
    style A fill:#ffcccc
    style C fill:#ccffcc
    style E fill:#ffffcc
    style G fill:#ccccff
```

## Navigation Command Processing

### MAVLink Navigation Commands

ArduSub supports the following MAVLink navigation commands with underwater-specific implementations:

| Command ID | Command Name | Underwater Behavior | Source |
|------------|--------------|-------------------|---------|
| `MAV_CMD_NAV_WAYPOINT` (16) | Navigate to Waypoint | 3D navigation with depth control | `commands_logic.cpp:33` |
| `MAV_CMD_NAV_LAND` (21) | Surface Command | Emergency or planned surface procedure | `commands_logic.cpp:37` |
| `MAV_CMD_NAV_RETURN_TO_LAUNCH` (20) | Return to Launch | Navigate to home position at surface | `commands_logic.cpp:41` |
| `MAV_CMD_NAV_LOITER_UNLIM` (17) | Loiter Unlimited | Station-keeping at depth | `commands_logic.cpp:45` |
| `MAV_CMD_NAV_LOITER_TURNS` (18) | Circle Navigation | Circular pattern with turn counting | `commands_logic.cpp:49` |
| `MAV_CMD_NAV_LOITER_TIME` (19) | Loiter Time | Time-limited station-keeping | `commands_logic.cpp:53` |

### Command Processing Architecture

```mermaid
flowchart TD
    A[MAVLink Command<br/>Received] --> B{Altitude Frame<br/>Validation}
    
    B -->|ABOVE_HOME| C{Altitude > 0?}
    B -->|ABOVE_TERRAIN| D{Altitude < 0?}
    B -->|Invalid Frame| E[Command Rejected<br/>Bad Alt Frame]
    
    C -->|Yes| F[Warning: Alt Above<br/>Home Must Be Negative]
    C -->|No| G[Process Command]
    
    D -->|Yes| H[Warning: Alt Above<br/>Terrain Must Be Positive]  
    D -->|No| G
    
    G --> I{Command Type}
    
    I -->|Navigation| J[do_nav_wp<br/>do_surface<br/>do_RTL<br/>do_loiter_*<br/>do_circle]
    I -->|Conditional| K[do_wait_delay<br/>do_within_distance<br/>do_yaw]
    I -->|Do Command| L[do_change_speed<br/>do_set_home<br/>do_roi]
    
    J --> M[Update Navigation<br/>Target]
    K --> N[Set Condition<br/>Parameters]
    L --> O[Execute Immediate<br/>Action]
    
    style F fill:#ffcccc
    style H fill:#ffcccc
    style E fill:#ffcccc
```

**Source Reference**: `ArduSub/commands_logic.cpp:8-120`

## Core Navigation Classes

### Home Position Management

#### `Sub::update_home_from_EKF()`

```cpp
/**
 * @brief Updates home position from EKF when appropriate
 * 
 * @details Checks if home position should be updated from the Extended Kalman Filter
 *          state estimate. For submarine operations, this handles both surface and
 *          underwater home position initialization.
 * 
 * @note Called periodically to establish initial home position
 * @warning Home position critical for RTL and emergency procedures
 * 
 * Source: ArduSub/commands.cpp:4-20
 */
void update_home_from_EKF();
```

#### `Sub::set_home_to_current_location(bool lock)`

```cpp
/**
 * @brief Sets home position to current GPS location with water surface reference
 * 
 * @details Establishes home position at water surface level for submarine operations.
 *          This ensures mission items with relative altitude frame are always relative
 *          to water surface, whether in high elevation lakes or at sea level.
 * 
 * @param[in] lock If true, locks home position to prevent further updates
 * 
 * @return true if home location set successfully, false on failure
 * 
 * @note Home altitude adjusted to water surface using barometer reading
 * @warning Critical for proper depth control and emergency procedures
 * 
 * Implementation Details:
 * - Gets current location from EKF
 * - Adjusts altitude to water surface: `temp_loc.alt -= barometer.get_altitude() * 100.0f`
 * - Allows disarming and arming at depth while maintaining surface reference
 * 
 * Source: ArduSub/commands.cpp:37-51
 */
bool set_home_to_current_location(bool lock);
```

### Waypoint Navigation

#### `Sub::do_nav_wp(const AP_Mission::Mission_Command& cmd)`

```cpp
/**
 * @brief Initiates navigation to specified waypoint with underwater adaptations
 * 
 * @details Processes MAV_CMD_NAV_WAYPOINT commands for submarine operations, handling
 *          coordinate frame conversions and depth control initialization.
 * 
 * @param[in] cmd Mission command containing target location and parameters
 * 
 * Navigation Features:
 * - Uses current lat/lon if target coordinates are zero
 * - Handles altitude frame conversions (ABOVE_HOME, ABOVE_TERRAIN)
 * - Integrates loiter time parameters for station-keeping
 * - Initializes waypoint navigation controller
 * 
 * @note Loiter time extracted from cmd.p1 parameter (seconds)
 * @warning Coordinate frame must be validated before calling
 * 
 * Source: ArduSub/commands_logic.cpp:225-252
 */
void do_nav_wp(const AP_Mission::Mission_Command& cmd);
```

#### `Sub::verify_nav_wp(const AP_Mission::Mission_Command& cmd)`

```cpp
/**
 * @brief Verifies waypoint arrival and manages loiter timing
 * 
 * @details Checks if submarine has reached waypoint destination and handles
 *          optional loiter time at waypoint before proceeding to next command.
 * 
 * @param[in] cmd Current mission command being verified
 * 
 * @return true when waypoint complete (reached + loiter time expired)
 * 
 * Verification Logic:
 * 1. Check if waypoint destination reached via wp_nav.reached_wp_destination()
 * 2. Start loiter timer if not already started
 * 3. Compare elapsed time against loiter_time_max parameter
 * 4. Generate waypoint complete notification
 * 
 * @note Waypoint complete notification triggers next mission command
 * @warning Loiter timing critical for mission synchronization
 * 
 * Source: ArduSub/commands_logic.cpp:434-456
 */
bool verify_nav_wp(const AP_Mission::Mission_Command& cmd);
```

### Surface Operations

#### `Sub::do_surface(const AP_Mission::Mission_Command& cmd)`

```cpp
/**
 * @brief Initiates surface procedure with optional lateral navigation
 * 
 * @details Implements MAV_CMD_NAV_LAND command for submarine emergency or planned
 *          surfacing operations with intelligent two-phase approach.
 * 
 * @param[in] cmd Mission command with optional surface location
 * 
 * Surface Procedure Phases:
 * 1. **GO_TO_LOCATION**: Navigate to specified horizontal position (if provided)
 * 2. **ASCEND**: Ascend to surface (zero depth) at current or target location
 * 
 * Location Handling:
 * - If lat/lon provided: Navigate to location at current depth, then surface
 * - If lat/lon zero: Surface immediately at current location
 * - Terrain following: Uses current altitude above terrain if available
 * - Fallback: Uses current altitude above home as reference
 * 
 * @note Surface operations critical for emergency procedures and mission completion
 * @warning GPS required for lateral navigation; ensure GPS lock before surfacing
 * 
 * Source: ArduSub/commands_logic.cpp:255-288
 */
void do_surface(const AP_Mission::Mission_Command& cmd);
```

#### `Sub::verify_surface(const AP_Mission::Mission_Command& cmd)`

```cpp
/**
 * @brief Verifies surface procedure completion through state machine
 * 
 * @details Manages two-phase surface procedure state machine with position
 *          and depth control verification.
 * 
 * @param[in] cmd Surface command being verified
 * 
 * @return true when surface procedure complete
 * 
 * State Machine:
 * - **AUTO_SURFACE_STATE_GO_TO_LOCATION**: Wait for horizontal position arrival
 * - **AUTO_SURFACE_STATE_ASCEND**: Wait for depth target achievement
 * 
 * @note State transitions managed automatically based on waypoint controller status
 * @warning Surface completion critical for mission progression and safety
 * 
 * Source: ArduSub/commands_logic.cpp:459-493
 */
bool verify_surface(const AP_Mission::Mission_Command& cmd);
```

### Circle Navigation

#### `Sub::do_circle(const AP_Mission::Mission_Command& cmd)`

```cpp
/**
 * @brief Initiates circular navigation pattern with configurable parameters
 * 
 * @details Implements MAV_CMD_NAV_LOITER_TURNS for submarine circular patterns
 *          with radius, direction, and turn count control.
 * 
 * @param[in] cmd Mission command containing circle parameters
 * 
 * Circle Parameters:
 * - **Center Position**: Uses provided lat/lon or defaults to current position
 * - **Altitude**: Command altitude or current altitude in specified frame
 * - **Radius**: Extracted from cmd.p1 high byte (meters), with 10x multiplier option
 * - **Direction**: Counter-clockwise if cmd.content.location.loiter_ccw is true
 * 
 * Implementation Details:
 * ```cpp
 * uint16_t circle_radius_m = HIGHBYTE(cmd.p1); // Extract radius from high byte
 * if (cmd.type_specific_bits & (1U << 0)) {
 *     circle_radius_m *= 10; // 10x multiplier for large circles
 * }
 * ```
 * 
 * @note Circle navigation useful for inspection and surveillance patterns
 * @warning Radius validation prevents excessive circle sizes
 * 
 * Source: ArduSub/commands_logic.cpp:335-371
 */
void do_circle(const AP_Mission::Mission_Command& cmd);
```

#### `Sub::verify_circle(const AP_Mission::Mission_Command& cmd)`

```cpp
/**
 * @brief Verifies circle navigation completion based on turn count
 * 
 * @details Manages two-phase circle execution: move to edge, then circle with
 *          turn counting for completion detection.
 * 
 * @param[in] cmd Circle command with turn count parameter
 * 
 * @return true when specified number of turns completed
 * 
 * Circle Phases:
 * 1. **Auto_CircleMoveToEdge**: Navigate to circle edge at specified radius
 * 2. **Auto_Circle**: Execute circular pattern with turn counting
 * 
 * Turn Counting:
 * ```cpp
 * const float turns = cmd.get_loiter_turns();
 * return fabsf(sub.circle_nav.get_angle_total_rad()/M_2PI) >= turns;
 * ```
 * 
 * @note Turn completion based on accumulated angle in radians
 * @warning Center position dynamically adjusted if not specified
 * 
 * Source: ArduSub/commands_logic.cpp:522-549
 */
bool verify_circle(const AP_Mission::Mission_Command& cmd);
```

### Loiter Operations

#### `Sub::do_loiter_unlimited(const AP_Mission::Mission_Command& cmd)`

```cpp
/**
 * @brief Initiates unlimited loiter (station-keeping) at specified position
 * 
 * @details Implements MAV_CMD_NAV_LOITER_UNLIM for submarine position holding
 *          with dynamic position and altitude management.
 * 
 * @param[in] cmd Mission command with target position (optional)
 * 
 * Position Management:
 * - **Lat/Lon**: Uses provided coordinates or current stopping point
 * - **Altitude**: Uses command altitude or current altitude in specified frame
 * - **Frame Support**: ABSOLUTE (0), ABOVE_HOME (1), ABOVE_TERRAIN (3)
 * 
 * Implementation Notes:
 * - Stopping point calculation for smooth transitions from current trajectory
 * - Altitude frame validation with fallback to current altitude
 * - Integration with waypoint navigation controller for position maintenance
 * 
 * @note Unlimited loiter continues until mode change or new command
 * @warning Altitude frame validation critical for depth control
 * 
 * Source: ArduSub/commands_logic.cpp:297-332
 */
void do_loiter_unlimited(const AP_Mission::Mission_Command& cmd);
```

#### `Sub::do_loiter_time(const AP_Mission::Mission_Command& cmd)`

```cpp
/**
 * @brief Initiates time-limited loiter operation
 * 
 * @details Implements MAV_CMD_NAV_LOITER_TIME using unlimited loiter base
 *          functionality with added timer management.
 * 
 * @param[in] cmd Mission command with loiter duration in cmd.p1 (seconds)
 * 
 * Timer Management:
 * ```cpp
 * loiter_time = 0;           // Reset timer
 * loiter_time_max = cmd.p1;  // Set duration in seconds
 * ```
 * 
 * @note Reuses do_loiter_unlimited() implementation with timer overlay
 * @warning Timer accuracy depends on mission update rate
 * 
 * Source: ArduSub/commands_logic.cpp:375-383
 */
void do_loiter_time(const AP_Mission::Mission_Command& cmd);
```

#### `Sub::verify_loiter_time()`

```cpp
/**
 * @brief Verifies time-limited loiter completion
 * 
 * @details Checks both waypoint arrival and timer expiration for loiter
 *          command completion.
 * 
 * @return true when both position reached and timer expired
 * 
 * Verification Logic:
 * 1. Verify waypoint destination reached
 * 2. Start timer on first arrival
 * 3. Check elapsed time against loiter_time_max
 * 
 * @note Timer starts only after position arrival for accurate timing
 * @warning Position tolerance affects timer start accuracy
 * 
 * Source: ArduSub/commands_logic.cpp:505-519
 */
bool verify_loiter_time();
```

## Terrain Following System

### Terrain Update Integration

#### `Sub::terrain_update()`

```cpp
/**
 * @brief Updates terrain data and integrates with rangefinder
 * 
 * @details Maintains terrain database and provides rangefinder integration
 *          for underwater terrain following operations (limited capability).
 * 
 * Terrain Integration:
 * - Updates AP_Terrain database if available
 * - Provides height-above-terrain to rangefinder for power management
 * - Supports limited terrain following using rangefinder data
 * 
 * @note Terrain following limited in underwater environments
 * @warning Rangefinder required for terrain height estimation
 * 
 * Underwater Considerations:
 * - Limited range and accuracy of underwater rangefinders
 * - Terrain data primarily from pre-loaded databases
 * - Real-time terrain updates not available underwater
 * 
 * Source: ArduSub/terrain.cpp:4-18
 */
void terrain_update();
```

#### `Sub::terrain_logging()`

```cpp
/**
 * @brief Logs terrain data for analysis and debugging
 * 
 * @details Records terrain height and rangefinder data to flight logs
 *          at 1Hz for post-mission analysis.
 * 
 * @note Logging rate optimized for terrain data characteristics
 * @warning Terrain data quality varies significantly underwater
 * 
 * Source: ArduSub/terrain.cpp:23-30
 */
void terrain_logging();
```

## Auto Mode Navigation Integration

### Auto Mode State Machine

```mermaid
stateDiagram-v2
    [*] --> Auto_Loiter: Mode Init
    
    Auto_Loiter --> Auto_WP: Waypoint Command
    Auto_Loiter --> Auto_CircleMoveToEdge: Circle Command
    Auto_Loiter --> Auto_NavGuided: Guided Command
    
    Auto_WP --> Auto_Loiter: Waypoint Complete
    Auto_WP --> Auto_CircleMoveToEdge: Circle Command
    
    Auto_CircleMoveToEdge --> Auto_Circle: Edge Reached
    Auto_Circle --> Auto_Loiter: Circles Complete
    
    Auto_NavGuided --> Auto_Loiter: Guided Complete
    
    Auto_Loiter --> Auto_TerrainRecover: Terrain Failsafe
    Auto_TerrainRecover --> Auto_Loiter: Recovery Complete
    
    note right of Auto_TerrainRecover
        Terrain failsafe triggered when
        rangefinder data unavailable
        for terrain following
    end note
```

### Auto Mode Navigation Controllers

#### `ModeAuto::auto_wp_start(const Vector3f& destination)`

```cpp
/**
 * @brief Initializes waypoint navigation to 3D position vector
 * 
 * @details Configures waypoint navigation controller for submarine operations
 *          with position vector input in NEU coordinate frame.
 * 
 * @param[in] destination Target position in cm from EKF origin (North-East-Up)
 * 
 * Navigation Setup:
 * - Sets auto mode to Auto_WP state
 * - Configures wp_nav controller with NEU destination
 * - Initializes yaw control mode (preserves ROI if active)
 * - No terrain data required for position vector navigation
 * 
 * @note NEU coordinate frame: North-East-Up from EKF origin
 * @warning Destination altitude must be appropriate for underwater operations
 * 
 * Source: ArduSub/mode_auto.cpp:69-81
 */
void auto_wp_start(const Vector3f& destination);
```

#### `ModeAuto::auto_wp_start(const Location& dest_loc)`

```cpp
/**
 * @brief Initializes waypoint navigation to geographic location
 * 
 * @details Configures waypoint navigation controller using Location class
 *          with terrain data validation for submarine operations.
 * 
 * @param[in] dest_loc Target location with lat/lon/alt and altitude frame
 * 
 * Error Handling:
 * - Validates terrain data availability for altitude frame conversion
 * - Triggers terrain failsafe if conversion fails
 * - Sends warning message to ground control station
 * 
 * @note Terrain data required for ABOVE_TERRAIN altitude frame
 * @warning Terrain failsafe triggered on conversion failure
 * 
 * Source: ArduSub/mode_auto.cpp:84-100
 */
void auto_wp_start(const Location& dest_loc);
```

## Navigation Library Integration

### AC_WPNav Integration

ArduSub leverages the ArduPilot AC_WPNav library for precision waypoint navigation with underwater-specific adaptations:

#### Key AC_WPNav Features for Submarines

- **3D Waypoint Navigation**: Full 6-DOF navigation control
- **Spline Waypoints**: Smooth trajectory generation between waypoints  
- **Terrain Following**: Limited support using rangefinder data
- **Speed Control**: Configurable horizontal and vertical speed limits
- **Stopping Point Calculation**: Predictive stopping for smooth transitions

#### AC_WPNav Parameters for Submarines

| Parameter | Default | Range | Description |
|-----------|---------|-------|-------------|
| `WPNAV_SPEED` | 500 cm/s | 50-2000 | Horizontal navigation speed |  
| `WPNAV_SPEED_UP` | 250 cm/s | 10-1000 | Maximum climb rate |
| `WPNAV_SPEED_DN` | 150 cm/s | 10-1000 | Maximum descent rate |
| `WPNAV_RADIUS` | 200 cm | 10-1000 | Waypoint acceptance radius |
| `WPNAV_ACCEL` | 100 cm/s² | 50-400 | Horizontal acceleration limit |
| `WPNAV_ACCEL_Z` | 100 cm/s² | 50-400 | Vertical acceleration limit |

### AC_Circle Integration  

Circle navigation provides inspection and surveillance patterns:

#### Circle Navigation Features

- **Configurable Radius**: 1-2000 meter circle radius
- **Direction Control**: Clockwise or counter-clockwise rotation  
- **Turn Counting**: Precise turn completion detection
- **Speed Control**: Configurable tangential velocity
- **Center Adjustment**: Dynamic center point modification

### AC_Loiter Integration

Position holding and station-keeping capabilities:

#### Loiter Control Features

- **Pilot Input Integration**: Manual position adjustments during loiter
- **Wind/Current Compensation**: Automatic drift compensation
- **Precision Holding**: Sub-meter position accuracy
- **Speed Limiting**: Maximum horizontal speed constraints
- **Brake Control**: Smooth deceleration when stopping

## Underwater Navigation Constraints

### GPS Limitations

```mermaid
graph TB
    subgraph "Surface Operations"
        A[GPS Available<br/>High Accuracy] --> B[Precise Position<br/>Updates]
        B --> C[EKF GPS Fusion<br/>Optimal Performance]
    end
    
    subgraph "Underwater Operations"  
        D[GPS Signal Lost<br/>Below Surface] --> E[Dead Reckoning<br/>Navigation]
        E --> F[IMU Integration<br/>Drift Accumulation]
        F --> G[Position Uncertainty<br/>Increases Over Time]
    end
    
    subgraph "Navigation Strategies"
        H[Surface Periodically<br/>GPS Updates] --> I[Reset Position<br/>Error]
        J[Acoustic Positioning<br/>External Beacons] --> K[Alternative Position<br/>Reference]
        L[Terrain Matching<br/>Rangefinder] --> M[Relative Position<br/>Maintenance]
    end
    
    C --> D
    G --> H
    G --> J  
    G --> L
    
    style D fill:#ffcccc
    style G fill:#ffcccc
```

### Depth Control Considerations

#### Pressure-Based Altitude

- **Barometer Reference**: Water surface pressure as altitude zero
- **Depth Accuracy**: Typically ±10-20cm depending on conditions
- **Pressure Variations**: Temperature and salinity corrections required
- **Altitude Frames**: ABOVE_HOME preferred for underwater operations

#### Depth Safety Limits

```cpp
/**
 * @brief Depth safety parameters for submarine operations
 * 
 * Critical depth limits enforced by navigation system:
 * - Maximum operational depth to prevent pressure damage
 * - Minimum surface clearance for emergency procedures  
 * - Rate limits for ascent/descent to prevent barotrauma
 * - Emergency surface thresholds for automatic ascent
 */

// Example depth limit validation
if (target_depth_cm > MAX_OPERATIONAL_DEPTH_CM) {
    // Clamp to maximum safe depth
    target_depth_cm = MAX_OPERATIONAL_DEPTH_CM;
    gcs().send_text(MAV_SEVERITY_WARNING, "Depth limited to %.1fm", 
                    MAX_OPERATIONAL_DEPTH_CM * 0.01f);
}
```

### Current and Drift Compensation

#### Environmental Factors

- **Water Currents**: Horizontal drift compensation through EKF
- **Buoyancy Changes**: Vertical position drift due to buoyancy variations
- **Temperature Effects**: Water density changes affecting neutral buoyancy  
- **Pressure Changes**: Compressibility effects on vehicle buoyancy

#### Compensation Strategies

```cpp
/**
 * @brief Current estimation and compensation methods
 * 
 * ArduSub employs several strategies for current compensation:
 * 1. EKF wind estimation adapted for water currents
 * 2. GPS position updates when surfaced for drift reset
 * 3. Dead reckoning improvements through IMU integration
 * 4. Position feedback control with integral wind-up protection
 */
```

## Navigation Parameter Reference

### Core Waypoint Navigation Parameters

#### `WPNAV_SPEED` - Horizontal Navigation Speed
```cpp
/**
 * @param WPNAV_SPEED
 * @brief Horizontal navigation speed for waypoint navigation
 * 
 * @details Maximum horizontal speed during waypoint navigation in cm/s.
 *          For submarine operations, consider hydrodynamic drag and
 *          power consumption when setting this parameter.
 * 
 * @range 50-2000 cm/s
 * @default 500 cm/s  
 * @units cm/s
 * 
 * @note Lower speeds provide better position accuracy in currents
 * @warning High speeds may cause overshoot in dense water
 */
```

#### `WPNAV_SPEED_UP` - Ascent Speed Limit
```cpp
/**
 * @param WPNAV_SPEED_UP
 * @brief Maximum ascent speed during navigation
 * 
 * @details Controls maximum climb rate for submarine operations.
 *          Critical for preventing rapid ascent which could cause
 *          damage or loss of control due to buoyancy changes.
 * 
 * @range 10-1000 cm/s
 * @default 250 cm/s
 * @units cm/s
 * 
 * @note Conservative ascent rates recommended for safety
 * @warning Rapid ascent can cause buoyancy control issues
 */
```

#### `WPNAV_SPEED_DN` - Descent Speed Limit  
```cpp
/**
 * @param WPNAV_SPEED_DN
 * @brief Maximum descent speed during navigation
 * 
 * @details Controls maximum descent rate for submarine operations.
 *          Prevents uncontrolled descent and allows time for pressure
 *          equalization and buoyancy adjustment.
 * 
 * @range 10-1000 cm/s  
 * @default 150 cm/s
 * @units cm/s
 * 
 * @note Slower descent allows better depth control
 * @warning Rapid descent may exceed pressure limits
 */
```

### Circle Navigation Parameters

#### `CIRCLE_RADIUS` - Circle Pattern Radius
```cpp
/**
 * @param CIRCLE_RADIUS
 * @brief Default radius for circle navigation patterns
 * 
 * @details Sets default radius for circular navigation patterns used
 *          in inspection and surveillance missions. Radius can be
 *          overridden by individual mission commands.
 * 
 * @range 100-200000 cm (1m - 2km)
 * @default 1000 cm (10m)
 * @units cm
 * 
 * @note Larger radii useful for wide area surveys
 * @warning Small radii may cause high G-forces in water
 */
```

#### `CIRCLE_RATE` - Circle Turn Rate
```cpp
/**
 * @param CIRCLE_RATE
 * @brief Turn rate for circle navigation in degrees per second
 * 
 * @details Controls rotational speed during circular patterns.
 *          Positive values for clockwise, negative for counter-clockwise.
 * 
 * @range -90 to 90 deg/s
 * @default 20 deg/s
 * @units deg/s
 * 
 * @note Higher rates increase centripetal acceleration
 * @warning Excessive rates may cause vehicle instability
 */
```

## Navigation Safety Systems

### Emergency Surface Procedures

#### Automatic Surface Triggers

1. **Communication Loss**: Extended loss of GCS communication
2. **Low Battery**: Critical battery voltage levels  
3. **Leak Detection**: Water ingress detected by leak sensors
4. **Pressure Limits**: Maximum operational depth exceeded
5. **System Failures**: Critical navigation system failures

#### Surface Procedure Implementation

```mermaid
sequenceDiagram
    participant NAV as Navigation Controller
    participant WP as Waypoint Navigation  
    participant POS as Position Controller
    participant SURF as Surface Detector
    
    Note over NAV: Emergency Surface Triggered
    
    NAV->>WP: Cancel Current Mission
    NAV->>WP: Set Surface Target (0,0,0)
    WP->>POS: Configure Ascent Profile
    
    loop Surface Ascent
        POS->>POS: Execute Controlled Ascent
        POS->>SURF: Check Surface Detection
        SURF-->>POS: Surface Status
    end
    
    SURF->>NAV: Surface Reached
    NAV->>NAV: Enable GPS Acquisition
    NAV->>NAV: Update Position Estimate
```

### Navigation Failsafe Integration

#### Terrain Following Failsafe

```cpp
/**
 * @brief Terrain following failsafe for submarine operations
 * 
 * @details Triggered when terrain data becomes unavailable during
 *          altitude-above-terrain navigation commands.
 * 
 * Failsafe Actions:
 * 1. Switch to altitude-above-home reference
 * 2. Maintain current depth if safe
 * 3. Issue warning to ground control station  
 * 4. Log terrain failsafe event for analysis
 * 
 * @note Limited terrain following capability underwater
 * @warning Rangefinder required for terrain height estimation
 * 
 * Source: ArduSub/mode_auto.cpp:91-93
 */
void failsafe_terrain_on_event();
```

## Usage Examples

### Basic Waypoint Navigation

```cpp
// Example: Navigate to underwater waypoint
Location underwater_waypoint;
underwater_waypoint.lat = -35.123456 * 1e7;  // Latitude in 1e7 format
underwater_waypoint.lng = 138.654321 * 1e7;  // Longitude in 1e7 format  
underwater_waypoint.alt = -500;              // 5 meters below home (cm)
underwater_waypoint.set_alt_frame(Location::AltFrame::ABOVE_HOME);

// Initialize waypoint navigation
mode_auto.auto_wp_start(underwater_waypoint);
```

### Circle Pattern Navigation

```cpp
// Example: Circular inspection pattern
AP_Mission::Mission_Command circle_cmd;
circle_cmd.id = MAV_CMD_NAV_LOITER_TURNS;
circle_cmd.content.location.lat = current_loc.lat;
circle_cmd.content.location.lng = current_loc.lng;
circle_cmd.content.location.alt = -300; // 3m depth
circle_cmd.content.location.set_alt_frame(Location::AltFrame::ABOVE_HOME);
circle_cmd.content.location.loiter_ccw = false; // Clockwise
circle_cmd.p1 = (50 << 8) | 3; // 50m radius, 3 turns

// Execute circle navigation  
do_circle(circle_cmd);
```

### Emergency Surface Procedure

```cpp
// Example: Emergency surface with location specification
AP_Mission::Mission_Command surface_cmd;
surface_cmd.id = MAV_CMD_NAV_LAND;
surface_cmd.content.location.lat = emergency_surface_lat;
surface_cmd.content.location.lng = emergency_surface_lng;
surface_cmd.content.location.alt = 0; // Surface level
surface_cmd.content.location.set_alt_frame(Location::AltFrame::ABOVE_HOME);

// Execute emergency surface
do_surface(surface_cmd);
```

## Integration with Other Systems

### Position Control Integration

```mermaid
graph LR
    subgraph "Navigation Layer"
        A[Waypoint Navigation<br/>AC_WPNav] --> B[Position Targets<br/>NEU Coordinates]
        C[Circle Navigation<br/>AC_Circle] --> B
        D[Loiter Control<br/>AC_Loiter] --> B
    end
    
    subgraph "Control Layer"
        B --> E[Position Controller<br/>AC_PosControl]
        E --> F[Attitude Controller<br/>AC_AttitudeControl]
        F --> G[Motor Mixing<br/>6DOF Allocation]
    end
    
    subgraph "Hardware Layer"
        G --> H[Thruster Control<br/>PWM/ESC Output]
        I[Sensor Feedback<br/>IMU/GPS/Pressure] --> A
    end
    
    style E fill:#e1f5fe
    style F fill:#f3e5f5
    style G fill:#e8f5e8
```

### Sensor Integration

- **EKF Integration**: Navigation targets fed to Extended Kalman Filter
- **GPS Updates**: Position corrections when surfaced
- **Pressure Sensors**: Depth control and altitude reference
- **Rangefinder**: Limited terrain following and obstacle detection
- **Compass**: Heading reference and magnetic declination correction

### Communication Systems

- **MAVLink Commands**: Ground station mission upload and navigation control
- **Telemetry Streaming**: Real-time navigation status and position updates  
- **Parameter Updates**: Dynamic navigation parameter modification
- **Status Reporting**: Navigation mode, target position, and completion status

## Development and Debugging

### Navigation Logging

Key log messages for navigation debugging:

- **WPNV**: Waypoint navigation targets and status
- **PSCD**: Position controller desired states  
- **PSCE**: Position controller errors and corrections
- **CTUN**: Control tuning and navigation performance
- **TERR**: Terrain following data and failsafe events

### Common Issues and Solutions

#### GPS Loss Recovery
```cpp
// Monitor GPS health during surface operations
if (!gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
    gcs().send_text(MAV_SEVERITY_WARNING, "GPS accuracy degraded");
    // Consider extending surface time for GPS recovery
}
```

#### Position Drift Compensation  
```cpp
// Check for excessive position error accumulation
if (pos_control.get_pos_error_cm() > MAX_POSITION_ERROR_CM) {
    gcs().send_text(MAV_SEVERITY_WARNING, "Position error excessive: %.1fm", 
                    pos_control.get_pos_error_cm() * 0.01f);
    // Consider surface GPS update or mission abort
}
```

#### Depth Control Issues
```cpp
// Validate depth targets for safety
if (target_depth_m > g.depth_limit_max) {
    target_depth_m = g.depth_limit_max;
    gcs().send_text(MAV_SEVERITY_WARNING, "Depth limited to %.1fm", 
                    g.depth_limit_max);
}
```

---

**Note**: This documentation covers the core ArduSub navigation API as implemented in the current codebase. For the latest updates and additional features, refer to the ArduPilot development repository and release notes.

## References

- **Source Files**:
  - `ArduSub/commands.cpp` - Home position management and basic navigation commands
  - `ArduSub/commands_logic.cpp` - Mission command processing and verification  
  - `ArduSub/terrain.cpp` - Terrain following system integration
  - `ArduSub/mode_auto.cpp` - Auto mode navigation controller integration

- **Library Dependencies**:
  - `libraries/AC_WPNav/` - Waypoint navigation controller
  - `libraries/AC_WPNav/AC_Circle.h` - Circle navigation implementation  
  - `libraries/AC_WPNav/AC_Loiter.h` - Loiter and position hold control
  - `libraries/AP_Mission/` - Mission command management and execution

- **Related Documentation**:
  - ArduSub Flight Modes Documentation
  - ArduSub Safety Systems Documentation  
  - ArduPilot Navigation Library Reference
  - MAVLink Protocol Specification for Navigation Commands