# Blimp Navigation API Reference

## Overview

The ArduPilot Blimp navigation system provides comprehensive autonomous flight capabilities including position holding, velocity control, waypoint navigation, and GPS-based positioning for lighter-than-air vehicles. This API reference documents the core navigation interfaces, algorithms, and integration points for autonomous blimp control.

The navigation system is built around cascaded PID control loops that translate high-level position commands into motor outputs through a multi-stage control architecture:
- **Outer Loop**: Position → Velocity control (typically 50-400Hz)
- **Inner Loop**: Velocity → Motor commands (400-8000Hz)

## Architecture Overview

The Blimp navigation system employs a hierarchical control structure with multiple coordinate frames and sensor fusion capabilities:

```mermaid
graph TB
    subgraph "Navigation Control Architecture"
        A[GPS/EKF Position Estimate] --> B[Loiter Position Controller]
        B --> C[Velocity Controller]
        C --> D[Motor Mixing & Output]
        
        E[Pilot Input/Waypoint Commands] --> B
        F[IMU/AHRS Attitude Data] --> G[Coordinate Frame Transforms]
        G --> C
        
        H[Safety Systems] --> I[Axis Disable Logic]
        I --> B
        I --> C
    end
```

## Coordinate Systems and Reference Frames

### Navigation Coordinate System (NED)
- **North-East-Down (NED) Frame**: Primary navigation reference frame
  - X-axis: Points North (positive forward)
  - Y-axis: Points East (positive right)  
  - Z-axis: Points Down (positive down)
  - Origin: EKF origin or home position

### Body-Fixed Frame (BF)
- **Body Frame**: Vehicle-relative coordinate system
  - X-axis: Points forward through vehicle nose
  - Y-axis: Points right through vehicle starboard
  - Z-axis: Points down through vehicle belly
  - Origin: Vehicle center of mass

### Coordinate Frame Transformations
The navigation system performs coordinate transformations between NED and body frames using the `blimp.rotate_NE_to_BF()` function for translating global navigation commands to vehicle-relative actuator outputs.

---

# Core Navigation Classes

## Vector4b Class

```cpp
class Vector4b
```

**Purpose**: Boolean vector class for selective axis control enabling independent control of X, Y, Z position and yaw rotation axes during navigation operations.

### Constructor

```cpp
/**
 * @brief Default constructor initializing all axes to false (enabled)
 * 
 * @details Creates a Vector4b with all control axes enabled (false values).
 *          This is the default state allowing full 4-axis control.
 */
constexpr Vector4b()
```

```cpp
/**
 * @brief Parameterized constructor for axis-specific control
 * 
 * @param[in] x0   X-axis disable flag (true = disabled, false = enabled)
 * @param[in] y0   Y-axis disable flag (true = disabled, false = enabled)  
 * @param[in] z0   Z-axis disable flag (true = disabled, false = enabled)
 * @param[in] yaw0 Yaw-axis disable flag (true = disabled, false = enabled)
 * 
 * @note Disabled axes will not receive control updates or motor outputs
 */
constexpr Vector4b(const bool x0, const bool y0, const bool z0, const bool yaw0)
```

### Public Members

| Member | Type | Description |
|--------|------|-------------|
| `x` | `bool` | X-axis (North/Forward) control disable flag |
| `y` | `bool` | Y-axis (East/Right) control disable flag |
| `z` | `bool` | Z-axis (Down/Vertical) control disable flag |
| `yaw` | `bool` | Yaw rotation control disable flag |

### Operators

```cpp
/**
 * @brief Logical AND operator for axis control combination
 * 
 * @param[in] v Vector4b to combine with logical AND
 * @return Vector4b Result of element-wise AND operation
 * 
 * @details Combines two Vector4b objects with logical AND. Used for
 *          combining multiple disable conditions (both must be true).
 */
Vector4b operator &&(const Vector4b &v)
```

```cpp
/**
 * @brief Logical OR operator for axis control combination
 * 
 * @param[in] v Vector4b to combine with logical OR
 * @return Vector4b Result of element-wise OR operation
 * 
 * @details Combines two Vector4b objects with logical OR. Used for
 *          combining disable conditions where either condition applies.
 */
Vector4b operator ||(const Vector4b &v)
```

### Usage Example

```cpp
// Create axis disable mask for X and Z axes
Vector4b disable_mask(true, false, true, false);  // Disable X and Z, enable Y and yaw

// Combine with safety conditions
Vector4b safety_disable = get_safety_conditions();
Vector4b final_disable = disable_mask || safety_disable;

// Use in loiter control
loiter.run(target_position, target_yaw, final_disable);
```

---

## Loiter Class

```cpp
class Loiter
```

**Purpose**: Primary navigation controller implementing position holding and velocity control for autonomous blimp navigation. Provides cascaded PID control loops for precise positioning and smooth trajectory following.

### Constructor

```cpp
/**
 * @brief Initialize Loiter controller with specified loop rate
 * 
 * @param[in] loop_rate Control loop execution frequency in Hz
 * 
 * @details Initializes the loiter controller with default scaling factors.
 *          The loop rate should match the main control loop frequency for
 *          optimal performance (typically 400Hz for blimps).
 * 
 * @note Scaling factors are initialized to 1.0 and will be dynamically
 *       adjusted based on actuator saturation conditions.
 */
Loiter(uint16_t loop_rate)
```

### Public Members

| Member | Type | Description |
|--------|------|-------------|
| `scaler_xz` | `float` | Dynamic scaling factor for X and Z axis control outputs |
| `scaler_yyaw` | `float` | Dynamic scaling factor for Y and yaw axis control outputs |

### Core Navigation Methods

#### Position-Based Control

```cpp
/**
 * @brief Execute position-based loiter control with target position and yaw
 * 
 * @param[in,out] target_pos Target position in NED coordinates (meters)
 * @param[in,out] target_yaw Target yaw angle in radians (0 = North)
 * @param[in]     axes_disabled Boolean mask for disabled control axes
 * 
 * @details Implements cascaded position and velocity control:
 *          1. Position error calculation in NED frame
 *          2. Position PID → Target velocity generation  
 *          3. Velocity PID → Actuator commands
 *          4. Coordinate frame transformation to body frame
 *          5. Motor output with saturation scaling
 * 
 * @note This method expects to be called at the main loop rate (typically 400Hz)
 *       for optimal control performance and stability.
 * 
 * @warning Target position and yaw are modified when motors are disarmed to
 *          prevent integrator windup and maintain smooth arming transitions.
 */
void run(Vector3f& target_pos, float& target_yaw, Vector4b axes_disabled);
```

**Algorithm Details**:

1. **Dynamic Scaling Calculation**: Prevents actuator saturation by monitoring motor outputs
   ```cpp
   // XZ scaling based on front and down motor outputs
   float xz_out = fabsf(blimp.motors->front_out) + fabsf(blimp.motors->down_out);
   scaler_xz = (xz_out > 1) ? (1 / xz_out) : 1;
   
   // Y-Yaw scaling based on right and yaw motor outputs  
   float yyaw_out = fabsf(blimp.motors->right_out) + fabsf(blimp.motors->yaw_out);
   scaler_yyaw = (yyaw_out > 1) ? (1 / yyaw_out) : 1;
   ```

2. **Position Error Calculation**: 
   ```cpp
   Vector3f err_xyz = target_pos - blimp.pos_ned;  // NED position error
   float err_yaw = wrap_PI(target_yaw - yaw_ef);   // Wrapped yaw error
   ```

3. **Deadzone and Safety Logic**:
   - Position deadzone check: `fabsf(err_xyz.x) < blimp.g.pid_dz`
   - Arming state validation: `!blimp.motors->_armed`
   - Axis disable mask: `blimp.g.dis_mask & (1<<(axis-1))`

4. **Cascaded PID Control**:
   - Position PID controllers generate target velocities
   - Velocity PID controllers generate actuator commands
   - Outputs constrained by maximum velocity limits

#### Velocity-Based Control

```cpp
/**
 * @brief Execute velocity-based loiter control with target velocities
 * 
 * @param[in,out] target_vel Target velocity in NED coordinates (m/s)
 * @param[in,out] target_vel_yaw Target yaw rate in radians/second
 * @param[in]     axes_disabled Boolean mask for disabled control axes
 * 
 * @details Implements direct velocity control bypassing position loop:
 *          1. Velocity constraint application
 *          2. Scaling factor application
 *          3. Velocity PID → Actuator commands
 *          4. Coordinate frame transformation
 *          5. Motor output generation
 * 
 * @note This method is used for manual velocity control or when position
 *       feedback is unavailable (GPS loss scenarios).
 * 
 * @warning Integrator reset occurs when motors are disarmed to prevent
 *          windup and ensure clean restart behavior.
 */
void run_vel(Vector3f& target_vel, float& target_vel_yaw, Vector4b axes_disabled);
```

**Velocity Control Algorithm**:

1. **Velocity Constraining**:
   ```cpp
   Vector3f target_vel_ef_c{
       constrain_float(target_vel_ef.x, -blimp.g.max_vel_xy, blimp.g.max_vel_xy),
       constrain_float(target_vel_ef.y, -blimp.g.max_vel_xy, blimp.g.max_vel_xy), 
       constrain_float(target_vel_ef.z, -blimp.g.max_vel_z, blimp.g.max_vel_z)
   };
   ```

2. **Scaling Application**: Dynamic scaling applied to prevent actuator saturation
3. **Velocity PID Processing**: Direct velocity error processing to actuator commands

### Control Loop Integration

#### PID Controller Architecture

The Loiter class integrates with multiple PID controllers:

| Controller | Purpose | Input | Output |
|------------|---------|-------|--------|
| `pid_pos_xy` | Horizontal position control | Position error (NED) | Target velocity (NED) |
| `pid_pos_z` | Vertical position control | Altitude error | Target climb rate |
| `pid_pos_yaw` | Yaw position control | Yaw error | Target yaw rate |
| `pid_vel_xy` | Horizontal velocity control | Velocity error | Horizontal thrust |
| `pid_vel_z` | Vertical velocity control | Climb rate error | Vertical thrust |
| `pid_vel_yaw` | Yaw rate control | Yaw rate error | Yaw moment |

#### Integrator Management

```cpp
/**
 * @brief Integrator reset during disarmed state
 * 
 * @details When motors are disarmed, all PID integrators are reset to zero
 *          to prevent windup and ensure clean initialization on next arming.
 *          Target position and yaw are also reset to current state.
 */
if (!blimp.motors->armed()) {
    blimp.pid_pos_xy.set_integrator(Vector2f(0,0));
    blimp.pid_pos_z.set_integrator(0);
    blimp.pid_pos_yaw.set_integrator(0);
    blimp.pid_vel_xy.set_integrator(Vector2f(0,0));
    blimp.pid_vel_z.set_integrator(0);
    blimp.pid_vel_yaw.set_integrator(0);
    target_pos = blimp.pos_ned;
    target_yaw = blimp.ahrs.get_yaw_rad();
}
```

### Usage Examples

#### Basic Position Hold

```cpp
// Initialize loiter controller at 400Hz
Loiter position_controller(400);

// Set target position (10m North, 5m East, -20m altitude)
Vector3f target_position(10.0f, 5.0f, -20.0f);
float target_yaw = 0.0f;  // Face North

// Enable all axes
Vector4b axes_disabled(false, false, false, false);

// Execute position control (call at loop rate)
position_controller.run(target_position, target_yaw, axes_disabled);
```

#### Altitude-Only Control

```cpp
// Disable horizontal position control, enable altitude only
Vector4b disable_horizontal(true, true, false, true);  // Disable X, Y, yaw

Vector3f current_pos = blimp.pos_ned;
current_pos.z = -15.0f;  // Command 15m altitude
float current_yaw = blimp.ahrs.get_yaw_rad();

position_controller.run(current_pos, current_yaw, disable_horizontal);
```

#### Manual Velocity Control

```cpp
// Direct velocity control for joystick input
Vector3f pilot_velocity(2.0f, 0.0f, -0.5f);  // 2m/s North, 0.5m/s climb
float pilot_yaw_rate = 0.2f;  // 0.2 rad/s yaw rate

Vector4b no_disable(false, false, false, false);
position_controller.run_vel(pilot_velocity, pilot_yaw_rate, no_disable);
```

---

# GPS Integration and Sensor Fusion

## Home Position Management

The navigation system provides comprehensive home position management for Return-to-Launch (RTL) functionality and origin reference establishment.

### Home Position Setting

```cpp
/**
 * @brief Set home position to current GPS location
 * 
 * @param[in] lock Whether to lock home position against future changes
 * @return true if home position set successfully, false on failure
 * 
 * @details Establishes home position using current EKF location estimate.
 *          Home position is used for RTL operations and as a navigation
 *          reference point. Requires valid EKF origin and GPS lock.
 * 
 * @note This function should be called during system initialization
 *       or when manually setting home position via ground control.
 */
bool set_home_to_current_location(bool lock);
```

```cpp
/**
 * @brief Set home position to specific location
 * 
 * @param[in] loc Location to set as home position
 * @param[in] lock Whether to lock home position against changes
 * @return true if home position set successfully, false on failure
 * 
 * @details Sets home position to specified location with EKF origin
 *          validation. Home position coordinates must be compatible
 *          with current EKF origin for navigation accuracy.
 * 
 * @warning Ensure location is within reasonable proximity to EKF origin
 *          to maintain navigation accuracy and prevent coordinate errors.
 */
bool set_home(const Location& loc, bool lock);
```

### In-Flight Home Setting

```cpp
/**
 * @brief Set home position during flight operations
 * 
 * @details Special logic for setting home position while motors are armed.
 *          Uses current GPS horizontal position but maintains EKF origin
 *          altitude to prevent altitude reference changes during flight.
 * 
 * @note Horizontal position taken from GPS, vertical reference from EKF origin
 *       to maintain consistent altitude control during flight operations.
 */
void set_home_to_current_location_inflight();
```

### Automatic Home Updates

```cpp
/**
 * @brief Update home position from EKF when not previously set
 * 
 * @details Automatically establishes home position during system startup
 *          or after GPS acquisition. Uses different logic for armed vs
 *          disarmed states to maintain navigation stability.
 * 
 * @note Called continuously during startup until home position is established.
 *       Essential for GPS-based navigation and RTL functionality.
 */
void update_home_from_EKF();
```

## Position Estimation and Sensor Fusion

### Extended Kalman Filter Integration

The navigation system relies on ArduPilot's Extended Kalman Filter (EKF) for robust position estimation:

#### Key EKF Features for Navigation:
- **Multi-sensor fusion**: GPS, barometer, magnetometer, IMU integration
- **Robust state estimation**: Position, velocity, and attitude estimation
- **Sensor failure detection**: Automatic fallback to backup sensors
- **Origin management**: Consistent coordinate frame reference

#### Navigation State Variables:
```cpp
// Primary navigation states (updated by EKF)
Vector3f blimp.pos_ned;        // Position in NED frame (meters)
Vector3f blimp.vel_ned_filtd;  // Filtered velocity in NED (m/s)
float yaw_ef;                  // Yaw angle in earth frame (radians)
float blimp.vel_yaw_filtd;     // Filtered yaw rate (rad/s)
```

### GPS Integration Requirements

#### GPS Accuracy Thresholds:
- **Minimum satellites**: 6 satellites for navigation use
- **HDOP threshold**: <2.0 for position control activation
- **Position accuracy**: <5m for standard navigation, <1m for precision modes
- **RTK support**: Centimeter-level accuracy when RTK corrections available

#### GPS Failover Mechanisms:
1. **GPS timeout detection**: Position hold if GPS signal lost >3 seconds
2. **Dead reckoning mode**: IMU-based navigation during GPS outages
3. **Home position RTL**: Return using last known GPS coordinates
4. **Optical flow backup**: Alternative position reference if available

---

# Autonomous Navigation Capabilities

## Mission Planning Integration

### Waypoint Navigation System

The Blimp navigation system integrates with ArduPilot's mission planning framework through MAVLink protocol support:

#### Mission Command Processing:
- **NAV_WAYPOINT**: Navigate to 3D waypoint with position tolerance
- **NAV_LOITER_UNLIM**: Unlimited loiter at position  
- **NAV_LOITER_TIME**: Time-limited position holding
- **NAV_RETURN_TO_LAUNCH**: Return to home position
- **NAV_LAND**: Autonomous landing sequence

#### Waypoint Accuracy Standards:
- **Position tolerance**: Configurable waypoint radius (typically 1-5 meters)
- **Altitude tolerance**: ±1 meter for vertical waypoint acceptance
- **Yaw tolerance**: ±5 degrees for heading targets
- **Velocity constraints**: Maximum approach speed limits

### Mission Execution Flow

```mermaid
graph TD
    A[Mission Upload] --> B[Waypoint Validation]
    B --> C{GPS Lock Available?}
    C -->|No| D[Wait for GPS]
    C -->|Yes| E[Load Next Waypoint]
    E --> F[Execute Loiter Control]
    F --> G{Waypoint Reached?}
    G -->|No| H[Continue Navigation]
    G -->|Yes| I[Advance Mission]
    H --> F
    I --> J{More Waypoints?}
    J -->|Yes| E
    J -->|No| K[Mission Complete]
    D --> C
    K --> L[Execute RTL]
```

## Autonomous Flight Modes

### Loiter Mode
- **Purpose**: Precise position holding with GPS reference
- **Control**: Automated position maintenance with pilot override capability
- **Accuracy**: Typically <2 meter position hold radius
- **Applications**: Station-keeping, payload operations, waiting patterns

### Auto Mode  
- **Purpose**: Fully autonomous mission execution
- **Control**: Sequential waypoint navigation with minimal pilot input
- **Features**: Automatic takeoff, waypoint following, landing sequences
- **Safety**: Continuous failsafe monitoring with RTL capability

### Guided Mode
- **Purpose**: Real-time position commands from ground control station
- **Control**: Dynamic waypoint updates via MAVLink commands
- **Applications**: Manual guidance, obstacle avoidance, precision positioning
- **Integration**: Compatible with companion computer navigation algorithms

## Advanced Navigation Features

### Obstacle Avoidance Integration

```cpp
/**
 * @brief Integration points for obstacle avoidance systems
 * 
 * @details The Loiter controller provides hooks for external obstacle
 *          avoidance algorithms through target position modification:
 *          
 *          1. Original waypoint → Obstacle detection
 *          2. Path planning → Modified target position  
 *          3. Loiter execution → Safe navigation path
 * 
 * @note Obstacle avoidance typically operates at 10-20Hz update rates
 *       to provide smooth path corrections without destabilizing control.
 */
```

### Precision Landing Capabilities

#### GPS-Based Landing:
- **Approach pattern**: Configurable descent rate and approach angle
- **Accuracy**: ±1 meter landing precision with standard GPS
- **RTK precision**: Centimeter-level accuracy with RTK corrections
- **Wind compensation**: Automatic drift correction during descent

#### Sensor-Assisted Landing:
- **Rangefinder integration**: Terrain-relative altitude control
- **Camera-based guidance**: Visual target tracking for precision landing
- **Beacon following**: Radio beacon or infrared target approach

---

# Data Logging and Telemetry

## Navigation Data Logging

### High-Rate Position Control Logging

The navigation system provides comprehensive logging for performance analysis and tuning:

#### Position Control Logs (PSCN, PSCE, PSCD):
```cpp
/**
 * @brief Position controller data logging
 * 
 * @details Logs complete position control loop data at navigation rate:
 *          - Target position vs actual position
 *          - Target velocity vs actual velocity  
 *          - Control loop timing and performance
 *          - PID controller internal states
 * 
 * @note Logged at navigation update rate (typically 50-400Hz) for
 *       detailed control loop analysis and parameter tuning.
 */
AC_PosControl::Write_PSCN(0.0, target_pos.x * 100.0, blimp.pos_ned.x * 100.0, 
                          0.0, target_vel_ef_c.x * 100.0, blimp.vel_ned_filtd.x * 100.0, 
                          0.0, 0.0, 0.0);
```

#### Scaling Factor Logging (BSC):
```cpp
/**
 * @brief Dynamic scaling factor data logging
 * 
 * @details Records actuator saturation compensation:
 *          - XZ axis scaling factors (scaler_xz, scaler_xz_n)
 *          - Y-Yaw axis scaling factors (scaler_yyaw, scaler_yyaw_n)
 *          - Real-time scaling adaptation
 * 
 * @note Critical for understanding control authority limits and
 *       motor saturation effects during aggressive maneuvers.
 */
logger.WriteStreaming("BSC", "TimeUS,xz,yyaw,xzn,yyawn", "Qffff",
                      AP_HAL::micros64(), scaler_xz, scaler_yyaw, 
                      scaler_xz_n, scaler_yyaw_n);
```

### PID Controller Logging

#### Complete PID State Logging:
- **Position PID Controllers**: `PIDN` (North), `PIDE` (East), `PIDD` (Down), `PIDY` (Yaw)
- **Velocity PID Controllers**: `PIVN` (North), `PIVE` (East), `PIVD` (Down), `PIVY` (Yaw)

#### PID Log Data Format:
```cpp
struct log_PID {
    uint64_t time_us;     // Timestamp
    float target;         // Desired value  
    float actual;         // Achieved value
    float error;          // Error between target and actual
    float P;              // Proportional component
    float I;              // Integral component  
    float D;              // Derivative component
    float FF;             // Feed-forward component
    float DFF;            // Derivative feed-forward
    float Dmod;           // D-term modifier for limit cycling
    float SRate;          // Slew rate limiting
    uint32_t Flags;       // PID state flags
};
```

### Navigation Telemetry Streams

#### Real-Time Navigation Status:
- **Position accuracy**: GPS HDOP, satellite count, fix type
- **Navigation mode**: Active flight mode and state
- **Target vs actual**: Real-time position and velocity comparison
- **Control authority**: Scaling factors and saturation status

#### Mission Progress Telemetry:
- **Waypoint status**: Current waypoint index and completion
- **Distance to target**: Range and bearing to next waypoint
- **ETA calculation**: Estimated time to waypoint arrival
- **Mission completion**: Overall progress percentage

---

# Configuration Parameters

## Navigation Control Parameters

### Position Control Tuning:

| Parameter | Description | Default Range | Units |
|-----------|-------------|---------------|-------|
| `LOIT_SPEED` | Maximum horizontal speed in loiter mode | 0.1-20.0 | m/s |
| `LOIT_BRK_ACCEL` | Loiter braking acceleration | 0.1-10.0 | m/s² |
| `LOIT_BRK_JERK` | Loiter braking jerk limit | 1.0-50.0 | m/s³ |
| `LOIT_BRK_DELAY` | Braking start delay time | 0.1-2.0 | seconds |

### Velocity Limits:

| Parameter | Description | Default Range | Units |
|-----------|-------------|---------------|-------|
| `max_vel_xy` | Maximum horizontal velocity | 1.0-50.0 | m/s |
| `max_vel_z` | Maximum vertical velocity | 0.5-20.0 | m/s |
| `max_vel_yaw` | Maximum yaw rate | 0.1-5.0 | rad/s |

### PID Controller Parameters:

#### Position Controllers:
- `PSC_POSXY_P`: Horizontal position P gain
- `PSC_POSZ_P`: Vertical position P gain  
- `PSC_POSYAW_P`: Yaw position P gain

#### Velocity Controllers:
- `PSC_VELXY_P/I/D`: Horizontal velocity PID gains
- `PSC_VELZ_P/I/D`: Vertical velocity PID gains
- `PSC_VELYAW_P/I/D`: Yaw rate PID gains

### Safety and Limits:

| Parameter | Description | Default | Units |
|-----------|-------------|---------|-------|
| `pid_dz` | Position controller deadzone | 0.1 | meters |
| `dis_mask` | Axis disable bitmask | 0 | bitmask |
| `WP_RADIUS` | Waypoint acceptance radius | 2.0 | meters |
| `WP_SPEED` | Waypoint approach speed | 5.0 | m/s |

---

# Integration Examples

## Ground Control Station Integration

### MAVLink Navigation Commands

```cpp
/**
 * @brief Process MAVLink navigation commands
 * 
 * @details Navigation commands received via MAVLink protocol:
 *          - MAV_CMD_NAV_WAYPOINT: Set target position
 *          - MAV_CMD_NAV_LOITER_UNLIM: Enable position hold
 *          - MAV_CMD_NAV_RETURN_TO_LAUNCH: Execute RTL
 *          - MAV_CMD_CONDITION_YAW: Set target heading
 * 
 * @note Commands are validated for safety before execution
 *       and logged for mission audit trail.
 */
```

### Mission Planning Integration:

```cpp
// Example mission upload and execution
void execute_mission_waypoint(const mavlink_mission_item_t& waypoint) {
    Vector3f target_pos;
    target_pos.x = waypoint.x;  // Latitude converted to NED
    target_pos.y = waypoint.y;  // Longitude converted to NED  
    target_pos.z = waypoint.z;  // Altitude converted to NED
    
    float target_yaw = radians(waypoint.param4);  // Yaw in radians
    Vector4b axes_enabled(false, false, false, false);  // All axes enabled
    
    // Execute navigation command
    loiter_controller.run(target_pos, target_yaw, axes_enabled);
}
```

## Companion Computer Integration

### ROS 2 Integration Example:

```cpp
/**
 * @brief ROS 2 navigation interface implementation
 * 
 * @details Integration with ROS 2 navigation stack through DDS middleware:
 *          - Subscribe to geometry_msgs/PoseStamped for position commands
 *          - Publish nav_msgs/Odometry for current position
 *          - Service calls for mission planning and execution
 * 
 * @note Requires Micro-XRCE-DDS client for ROS 2 communication
 */
```

### External Navigation Algorithm Integration:

```cpp
// Integration with external path planning
void integrate_external_navigator(const PathPlanner& planner) {
    // Get current state
    Vector3f current_pos = blimp.pos_ned;
    Vector3f current_vel = blimp.vel_ned_filtd;
    
    // Query external planner for next target
    Vector3f next_target = planner.get_next_waypoint(current_pos, current_vel);
    
    // Execute navigation command
    float current_yaw = blimp.ahrs.get_yaw_rad();
    Vector4b no_disable(false, false, false, false);
    loiter_controller.run(next_target, current_yaw, no_disable);
}
```

---

# Troubleshooting and Performance Tuning

## Common Navigation Issues

### GPS-Related Problems:

1. **Poor GPS lock**: 
   - **Symptoms**: Position drift, waypoint overshoot
   - **Solutions**: Check satellite count, HDOP values, antenna placement
   - **Monitoring**: GPS status messages, position accuracy telemetry

2. **GPS timeout/loss**:
   - **Symptoms**: Sudden position hold, mode switching to LAND
   - **Solutions**: Verify GPS wiring, check for interference, enable GPS failsafe
   - **Recovery**: Dead reckoning mode activation, RTL to last known position

### Control Loop Tuning:

#### Position Controller Tuning:
```cpp
/**
 * @brief Position PID tuning guidelines
 * 
 * @details Tuning sequence for optimal position control:
 *          1. Set P gain for initial response (start low: 0.5-2.0)
 *          2. Add I gain for steady-state accuracy (0.1-0.5)  
 *          3. Add D gain for overshoot reduction (0.01-0.1)
 *          4. Verify no oscillations during position hold
 * 
 * @note Monitor PID logs (PIDN, PIDE, PIDD) for tuning validation
 *       and ensure stable tracking without overshooting targets.
 */
```

#### Velocity Controller Tuning:
```cpp
/**
 * @brief Velocity PID tuning guidelines
 * 
 * @details Inner loop tuning for responsive velocity control:
 *          1. Increase P gain until slight oscillation appears
 *          2. Reduce P gain by 20% for stability margin
 *          3. Add I gain for disturbance rejection (wind compensation)
 *          4. Add D gain for improved transient response
 * 
 * @note Velocity controllers should be tuned after position
 *       controllers for optimal cascaded control performance.
 */
```

### Performance Optimization:

#### Scaling Factor Analysis:
- **Monitor BSC logs**: Check for consistent scaling factor values
- **Actuator saturation**: Values <1.0 indicate motor saturation
- **Control authority**: Adjust velocity limits if scaling frequently active

#### Navigation Accuracy Improvement:
- **GPS precision**: Enable RTK corrections for centimeter accuracy
- **Sensor fusion**: Verify EKF health and sensor integration
- **Environmental factors**: Account for wind disturbance and air density

---

# Safety Considerations

## Navigation Safety Systems

### Failsafe Integration:

```cpp
/**
 * @brief Navigation failsafe integration points
 * 
 * @details Multiple failsafe systems interact with navigation:
 *          - GPS failsafe: RTL on GPS signal loss
 *          - GCS failsafe: Continue mission or RTL on telemetry loss
 *          - Battery failsafe: Emergency landing with position hold
 *          - Geofence failsafe: Automatic boundary enforcement
 * 
 * @note All failsafes can override normal navigation commands
 *       and force specific flight modes for vehicle recovery.
 */
```

### Position Accuracy Validation:

#### GPS Health Monitoring:
- **Satellite count**: Minimum 6 satellites for navigation
- **HDOP monitoring**: <2.0 for position control, <1.0 for precision
- **Position variance**: EKF covariance monitoring for accuracy assessment
- **Velocity consistency**: Cross-validation between GPS and IMU velocity

#### Navigation Boundary Enforcement:
- **Maximum altitude**: Configurable ceiling for regulatory compliance
- **Horizontal limits**: Geofence boundary with automatic RTL
- **Speed limits**: Maximum velocity constraints for safety
- **Emergency stops**: Immediate position hold on critical failures

---

# API Reference Summary

## Key Classes and Methods:

### Vector4b Class:
- `Vector4b()` - Default constructor 
- `Vector4b(bool, bool, bool, bool)` - Axis-specific constructor
- `operator &&()` - Logical AND combination
- `operator ||()` - Logical OR combination

### Loiter Class:
- `Loiter(uint16_t loop_rate)` - Constructor with loop rate
- `run(Vector3f&, float&, Vector4b)` - Position-based control
- `run_vel(Vector3f&, float&, Vector4b)` - Velocity-based control

### Home Position Management:
- `set_home_to_current_location(bool)` - Set home to GPS location
- `set_home(const Location&, bool)` - Set home to specific location
- `update_home_from_EKF()` - Automatic home position updates

## Navigation Coordinate Systems:
- **NED Frame**: North-East-Down navigation reference
- **Body Frame**: Vehicle-relative coordinate system
- **Coordinate Transforms**: `rotate_NE_to_BF()` conversion

## Integration Points:
- **MAVLink Commands**: Mission planning and waypoint navigation
- **PID Controllers**: Cascaded position and velocity control
- **EKF Integration**: Robust state estimation and sensor fusion
- **Logging System**: Comprehensive navigation data recording

---

**Source Files**: 
- `Blimp/Loiter.h` - Class definitions and interfaces
- `Blimp/Loiter.cpp` - Navigation control implementation  
- `Blimp/commands.cpp` - Home position and GPS integration
- `Blimp/Log.cpp` - Navigation data logging and telemetry

**Related Documentation**:
- ArduPilot EKF Documentation - Extended Kalman Filter integration
- MAVLink Protocol Specification - Mission planning commands
- PID Controller Tuning Guide - Control loop optimization
- GPS Integration Manual - Sensor fusion and accuracy requirements