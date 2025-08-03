# ArduSub Submarine Autopilot

## Overview

ArduSub is a comprehensive submarine autopilot system built on the ArduPilot platform, providing advanced underwater navigation, control, and safety systems for remotely operated vehicles (ROVs) and autonomous underwater vehicles (AUVs). The system supports full 6-degree-of-freedom control with specialized algorithms for underwater operations including buoyancy control, leak detection, and depth-based navigation.

ArduSub enables both manual and autonomous underwater operations with sophisticated failsafe mechanisms designed specifically for the unique challenges of underwater environments. The system integrates with ground control stations, supports complex mission planning, and provides real-time telemetry for comprehensive underwater vehicle management.

**Key Capabilities:**
- Full 6DOF attitude and position control for underwater vehicles
- Depth-based navigation with barometric and external depth sensors  
- Specialized underwater flight modes including Surface, Depth Hold, and Position Hold
- Comprehensive leak detection and emergency surface procedures
- Advanced buoyancy and trim control systems
- Integration with sonar, cameras, and underwater sensor suites

**Source:** ArduSub/Sub.h, ArduSub/Sub.cpp

## Architecture

ArduSub follows a modular architecture built on the ArduPilot AP_Vehicle base class, with specialized components for underwater operations:

```mermaid
classDiagram
    AP_Vehicle <|-- Sub
    Sub --> AC_AttitudeControl_Sub
    Sub --> AP_Motors6DOF
    Sub --> AP_InertialNav
    Sub --> AC_PosControl
    Sub --> AP_LeakDetector
    Sub --> Mode
    
    Mode <|-- ModeManual
    Mode <|-- ModeStabilize  
    Mode <|-- ModeAlthold
    Mode <|-- ModeGuided
    Mode <|-- ModePoshold
    Mode <|-- ModeAuto
    Mode <|-- ModeSurface
    Mode <|-- ModeSurftrak
    
    AC_AttitudeControl_Sub --> AP_Motors6DOF
    AC_PosControl --> AC_AttitudeControl_Sub
    AP_InertialNav --> AP_AHRS
    
    class Sub {
        +AP_Motors6DOF motors
        +AP_LeakDetector leak_detector
        +AC_AttitudeControl_Sub attitude_control  
        +AC_PosControl pos_control
        +AP_InertialNav inertial_nav
        +failsafe_struct failsafe
        +sensor_health_struct sensor_health
    }
```

### Core Components

#### Vehicle Control System
The Sub class serves as the central orchestrator, inheriting from AP_Vehicle and managing all underwater-specific subsystems:

- **6DOF Motor Control**: Specialized motor mixing for thruster-based propulsion systems
- **Attitude Control**: Underwater-optimized attitude estimation and control algorithms  
- **Position Control**: 3D position hold and navigation adapted for underwater dynamics
- **Depth Management**: Integrated depth sensor processing and buoyancy control

**Source:** ArduSub/Sub.h:103-662

#### Sensor Integration Framework  
ArduSub integrates multiple sensor types essential for underwater operations:
- **Depth Sensors**: External pressure sensors for accurate depth measurement
- **Leak Detection**: Multi-zone leak sensor monitoring with configurable responses
- **Inertial Navigation**: IMU-based navigation with underwater-specific filtering
- **Optical Systems**: Camera and light integration for underwater imaging

#### Communication Architecture
- **MAVLink Protocol**: Standard telemetry and command interface with ground control stations
- **Joystick Integration**: Direct joystick input processing for manual control modes  
- **Tether Management**: Optimized communication over tethered connections
- **Underwater Positioning**: Integration with acoustic positioning systems

**Source:** ArduSub/Sub.h:190-250

## Flight Modes

ArduSub provides specialized flight modes optimized for underwater vehicle operations:

```mermaid
stateDiagram-v2
    [*] --> Manual
    Manual --> Stabilize : Pilot Input
    Stabilize --> AltHold : Depth Control
    AltHold --> Poshold : Position Lock
    Poshold --> Guided : GCS Command
    Guided --> Auto : Mission Mode
    Auto --> Surface : Emergency/Complete
    Surface --> Manual : Pilot Override
    
    AltHold --> Surftrak : Bottom Tracking
    Surftrak --> AltHold : Range Lost
    
    state Auto {
        [*] --> Auto_WP
        Auto_WP --> Auto_Circle
        Auto_Circle --> Auto_Loiter
        Auto_Loiter --> Auto_NavGuided
    }
    
    note right of Surface
        Emergency ascent mode
        Maintains horizontal position
        Surfaces at controlled rate
    end note
```

### Manual Control Modes

#### MANUAL Mode
**Purpose**: Direct pass-through control with no stabilization assistance
- **Control**: Raw pilot input directly controls motor outputs
- **Use Case**: Emergency control, system testing, manual thruster checking
- **Requirements**: No sensors required beyond basic motor control
- **Safety**: Pilot maintains full responsibility for vehicle stability

```cpp
/**
 * @brief Manual mode provides direct pilot control without stabilization
 * @details Raw joystick inputs are passed directly to motor mixing system
 * @note No attitude, depth, or position stabilization is provided
 * @warning Requires experienced pilot for safe operation
 */
class ModeManual : public Mode {
    virtual void run() override;
    bool requires_GPS() const override { return false; }
    bool requires_altitude() const override { return false; }
};
```

**Source:** ArduSub/mode.h:124-142

#### STABILIZE Mode  
**Purpose**: Attitude stabilization with manual depth/throttle control
- **Control**: Pilot controls desired attitude angles, system maintains stability
- **Stabilization**: Full attitude control on roll, pitch, and yaw axes
- **Depth Control**: Manual throttle control for vertical movement
- **Applications**: Standard underwater operations, general piloting

#### ACRO Mode
**Purpose**: Manual angular rate control for advanced maneuvering  
- **Control**: Direct control of angular rates rather than angles
- **Response**: Immediate angular velocity response to pilot input
- **Use Case**: Advanced piloting, aerobatic maneuvers, precise positioning
- **Skill Level**: Requires experienced pilot for safe operation

**Source:** ArduSub/mode.h:145-165

### Automatic Control Modes

#### ALT_HOLD (Depth Hold) Mode
**Purpose**: Automatic depth control with manual horizontal positioning
- **Depth Control**: Maintains target depth using barometric or external depth sensors
- **Horizontal Control**: Pilot maintains manual control of forward/lateral movement  
- **Depth Sensor**: Requires functioning depth sensor (barometer or external)
- **Applications**: Inspection work, photography, general underwater operations

```cpp
/**
 * @brief Altitude hold mode maintains target depth automatically
 * @details Uses barometric pressure or external depth sensor for depth control
 * @param target_depth_cm Desired depth in centimeters below surface
 * @return true if depth control active, false if sensor failure
 * @note Requires functioning depth sensor for operation
 * @warning Falls back to MANUAL mode on depth sensor failure
 */
class ModeAlthold : public Mode {
    void control_depth();
    bool requires_altitude() const override { return true; }
};
```

**Source:** ArduSub/mode.h:191-215

#### POSHOLD (Position Hold) Mode  
**Purpose**: Automatic 3D position hold with pilot override capability
- **Position Control**: Maintains GPS position and depth automatically
- **Pilot Override**: Manual input temporarily overrides automatic positioning
- **Return Behavior**: Returns to original position when pilot input ceases
- **Requirements**: GPS lock and depth sensor for full 3D positioning

#### SURFTRAK (Surface Tracking) Mode
**Purpose**: Maintains constant distance from seafloor using rangefinder
- **Rangefinder Control**: Uses downward-facing rangefinder for altitude reference
- **Bottom Following**: Automatically adjusts depth to maintain constant seafloor distance
- **Applications**: Seafloor mapping, inspection, biological surveys
- **Sensor Requirements**: Functioning rangefinder sensor pointing downward

```cpp
/**
 * @brief Surface tracking mode maintains constant distance from bottom
 * @details Uses rangefinder to maintain specified distance from seafloor
 * @param target_range_cm Desired distance from bottom in centimeters  
 * @return true if rangefinder tracking active
 * @note Requires functioning downward-facing rangefinder
 * @warning Falls back to ALT_HOLD if rangefinder fails
 */
class ModeSurftrak : public ModeAlthold {
    float get_rangefinder_target_cm() const;
    bool set_rangefinder_target_cm(float target_cm);
private:
    void control_range();
    float rangefinder_target_cm;
};
```

**Source:** ArduSub/mode.h:218-248

### Autonomous Navigation Modes

#### GUIDED Mode
**Purpose**: Ground control station directed navigation and positioning
- **GCS Control**: Accepts position and velocity commands from ground control
- **Real-time Commands**: Immediate response to navigation commands  
- **Mission Integration**: Can be used within automated mission sequences
- **Command Types**: Position, velocity, and attitude command support

#### AUTO Mode  
**Purpose**: Fully autonomous mission execution using waypoint navigation
- **Mission Planning**: Executes pre-programmed mission sequences
- **Waypoint Navigation**: 3D waypoint navigation with depth control
- **Mission Commands**: Supports complex mission logic and conditional commands
- **Applications**: Autonomous surveys, inspection routes, research missions

```cpp
/**
 * @brief Auto mode executes pre-programmed mission sequences
 * @details Navigates through 3D waypoints with full autonomous control
 * @param mission_item Current mission command being executed
 * @return true if mission command successful
 * @note Requires GPS and depth sensor for 3D navigation
 * @warning Mission safety validation performed before execution
 */
class ModeAuto : public ModeGuided {
    void auto_wp_run();
    void auto_circle_run(); 
    void auto_loiter_run();
    bool requires_GPS() const override { return true; }
};
```

**Source:** ArduSub/mode.h:304-341

#### CIRCLE Mode
**Purpose**: Automatic circular navigation around a specified center point
- **Circular Flight**: Maintains circular path around designated center
- **Radius Control**: Configurable circle radius and rotation direction
- **Applications**: Site inspection, monitoring, circular survey patterns

### Emergency and Maintenance Modes

#### SURFACE Mode
**Purpose**: Emergency ascent to surface with controlled rate
- **Emergency Ascent**: Automatically surfaces vehicle at safe rate
- **Horizontal Control**: Pilot maintains lateral positioning during ascent  
- **Safety Priority**: Prioritizes reaching surface over horizontal positioning
- **Activation**: Can be triggered manually or by failsafe systems

```cpp
/**
 * @brief Surface mode provides emergency ascent to water surface
 * @details Automatically ascends at controlled rate while maintaining horizontal control
 * @param ascent_rate_cms Ascent rate in centimeters per second
 * @note Does not require GPS - can operate with attitude control only
 * @warning Used for emergency situations and mission completion
 */
class ModeSurface : public Mode {
    virtual void run() override;
    bool requires_GPS() const override { return false; }
    bool is_autopilot() const override { return true; }
};
```

**Source:** ArduSub/mode.h:394-414

#### MOTOR_DETECT Mode
**Purpose**: Automatic motor orientation detection and configuration
- **Thruster Testing**: Systematically tests each thruster for proper operation
- **Orientation Detection**: Determines correct motor rotation directions
- **Configuration**: Automatically configures motor parameters
- **Setup Process**: Used during initial vehicle setup and maintenance

**Source:** ArduSub/mode.h:417-437

## Safety Systems

ArduSub implements comprehensive safety systems designed for the unique hazards of underwater operations:

```mermaid
flowchart TD
    A[Safety Monitor] --> B{Leak Detection}
    A --> C{Pressure Monitor}  
    A --> D{Temperature Monitor}
    A --> E{Depth Sensor Health}
    A --> F{EKF Health}
    A --> G{Pilot Input Monitor}
    A --> H{Battery Monitor}
    
    B -->|Leak Detected| I[Surface Mode]
    C -->|Over Pressure| J[Warning + Log]
    D -->|Over Temperature| K[Warning + Log] 
    E -->|Sensor Failure| L[Manual Mode]
    F -->|EKF Failure| M[Disarm Vehicle]
    G -->|Input Lost| N[Neutral Controls]
    H -->|Low Battery| O[Surface/Disarm]
    
    I --> P[Emergency Ascent]
    L --> Q[Pilot Control]
    M --> R[Safe State]
    N --> S[Hold Position]
    O --> T[Surface Operation]
    
    style A fill:#e1f5fe
    style I fill:#ffebee
    style L fill:#fff3e0
    style M fill:#ffebee
```

### Leak Detection System

The leak detection system provides critical water ingress monitoring with immediate response capabilities:

```cpp
/**
 * @brief Monitor for water leak detection and trigger emergency response
 * @details Continuously monitors leak detector sensors and initiates surface mode
 * @param leak_status Current leak detector status from AP_LeakDetector
 * @note Triggers immediate surface mode when leak detected
 * @warning Critical safety system - always enabled when armed
 */
void Sub::failsafe_leak_check() {
    bool status = leak_detector.get_status();
    
    if (status == false || g.failsafe_leak == FS_LEAK_DISABLED) {
        failsafe.leak = false;
        return;
    }
    
    // Leak detected - trigger emergency surface
    if (!failsafe.leak && g.failsafe_leak == FS_LEAK_SURFACE) {
        set_mode(Mode::Number::SURFACE, ModeReason::LEAK_FAILSAFE);
    }
}
```

**Key Features:**
- **Immediate Detection**: Real-time monitoring of multiple leak sensor zones
- **Emergency Response**: Automatic switch to SURFACE mode when leak detected
- **User Configuration**: Configurable response actions (warn, surface, disarm)
- **Redundancy**: Supports multiple leak detector locations for comprehensive coverage

**Source:** ArduSub/failsafe.cpp:264-300

### Internal Pressure and Temperature Monitoring

Critical environmental monitoring for sealed electronics enclosures:

```cpp
/**
 * @brief Monitor internal enclosure pressure for water ingress  
 * @details Checks barometric pressure against maximum safe threshold
 * @param pressure_max Maximum safe internal pressure in millibars
 * @note Triggers warnings when internal pressure exceeds safe limits
 * @warning High internal pressure may indicate hull breach or seal failure
 */
void Sub::failsafe_internal_pressure_check() {
    if (barometer.get_pressure(0) < g.failsafe_pressure_max) {
        failsafe.internal_pressure = false;
        return;
    }
    
    // Critical pressure exceeded for 2+ seconds
    if (AP_HAL::millis() > last_pressure_good_ms + 2000) {
        failsafe.internal_pressure = true;
        gcs().send_text(MAV_SEVERITY_WARNING, "Internal pressure critical!");
    }
}
```

**Monitoring Features:**
- **Pressure Monitoring**: Continuous internal pressure measurement  
- **Temperature Monitoring**: Electronics enclosure temperature tracking
- **Threshold Alerts**: Configurable warning and critical thresholds
- **Trend Analysis**: Monitors pressure/temperature trends for early warning

**Source:** ArduSub/failsafe.cpp:202-261

### Depth Sensor Failsafe System

Essential depth sensor monitoring for underwater navigation safety:

```cpp
/**
 * @brief Monitor depth sensor health and trigger appropriate failsafe actions
 * @details Ensures depth sensor functionality for altitude-dependent flight modes  
 * @param sensor_health Current depth sensor health status
 * @note Switches to MANUAL mode if depth sensor fails in depth-dependent modes
 * @warning Critical for ALT_HOLD, SURFACE, and GPS-based navigation modes
 */
void Sub::failsafe_sensors_check() {
    if (!ap.depth_sensor_present || sensor_health.depth) {
        failsafe.sensor_health = false;
        return;
    }
    
    failsafe.sensor_health = true;
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Depth sensor error!");
    
    // Switch to manual control for safety
    if (control_mode == Mode::Number::ALT_HOLD || 
        control_mode == Mode::Number::SURFACE || 
        sub.flightmode->requires_GPS()) {
        set_mode(Mode::Number::MANUAL, ModeReason::BAD_DEPTH);
    }
}
```

**Safety Features:**
- **Sensor Health Monitoring**: Continuous depth sensor status validation
- **Mode Protection**: Prevents depth-dependent modes without functioning sensor
- **Graceful Degradation**: Automatic fallback to manual control
- **Error Logging**: Comprehensive error tracking and reporting

**Source:** ArduSub/failsafe.cpp:67-98

### EKF (Extended Kalman Filter) Failsafe

Navigation filter health monitoring for position estimation safety:

```cpp
/**
 * @brief Monitor Extended Kalman Filter health for navigation safety
 * @details Validates EKF variance thresholds and triggers failsafe on bad estimation
 * @param vel_variance Velocity estimation variance from EKF
 * @param pos_variance Position estimation variance from EKF  
 * @note Disarms vehicle if EKF variance exceeds safe thresholds
 * @warning Critical for all GPS-dependent and position-hold operations
 */
void Sub::failsafe_ekf_check() {
    float vel_variance, pos_variance;
    ahrs.get_variances(vel_variance, pos_variance, /* ... */);
    
    if (vel_variance < g.fs_ekf_thresh && pos_variance < g.fs_ekf_thresh) {
        failsafe.ekf = false;
        return;
    }
    
    // EKF bad for 2+ seconds triggers failsafe
    if (AP_HAL::millis() > last_ekf_good_ms + 2000) {
        failsafe.ekf = true;
        if (g.fs_ekf_action == FS_EKF_ACTION_DISARM) {
            arming.disarm(AP_Arming::Method::EKFFAILSAFE);
        }
    }
}
```

**Source:** ArduSub/failsafe.cpp:100-150

### Pilot Input Failsafe

Monitoring for pilot control connectivity and input validation:

```cpp
/**
 * @brief Monitor pilot input connectivity for manual control safety
 * @details Ensures pilot maintains control connectivity during manual operations
 * @param timeout_ms Maximum time without pilot input before failsafe activation
 * @note Sets neutral controls and optionally disarms on pilot input loss
 * @warning Critical for tethered operations and joystick connectivity
 */
void Sub::failsafe_pilot_input_check() {
    if (AP_HAL::millis() < failsafe.last_pilot_input_ms + g.failsafe_pilot_input_timeout * 1000.0f) {
        failsafe.pilot_input = false;
        return;
    }
    
    failsafe.pilot_input = true;
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Lost manual control");
    set_neutral_controls();
    
    if (g.failsafe_pilot_input == FS_PILOT_INPUT_DISARM) {
        arming.disarm(AP_Arming::Method::PILOT_INPUT_FAILSAFE);
    }
}
```

**Source:** ArduSub/failsafe.cpp:171-197

### Battery Failsafe System

Multi-level battery protection with configurable emergency responses:

```cpp
/**
 * @brief Handle battery failsafe conditions with appropriate emergency actions
 * @details Provides multiple response levels based on battery criticality
 * @param type_str Battery type identifier for logging and telemetry
 * @param action Configured failsafe action level (warn, surface, disarm)
 * @note Automatically surfaces vehicle or disarms based on configuration  
 * @warning Essential for preventing underwater vehicle loss due to power failure
 */
void Sub::handle_battery_failsafe(const char* type_str, const int8_t action) {
    switch((Failsafe_Action)action) {
        case Failsafe_Action_Surface:
            set_mode(Mode::Number::SURFACE, ModeReason::BATTERY_FAILSAFE);
            break;
        case Failsafe_Action_Disarm:
            arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
            break;
        case Failsafe_Action_Warn:
            // Continue operation with warnings
            break;
    }
}
```

**Failsafe Action Priorities:**
1. **Disarm**: Immediate motor shutdown for critical battery levels
2. **Surface**: Emergency ascent for low battery conditions  
3. **Warn**: Alert messages for early battery warnings
4. **None**: Monitoring only with no automatic action

**Source:** ArduSub/failsafe.cpp:153-168

## Configuration Guide

### Basic Vehicle Setup

#### Motor Configuration
ArduSub uses the AP_Motors6DOF library for full 6-degree-of-freedom thruster control:

**Thruster Layout Parameters:**
```cpp
// Motor configuration for standard ROV thruster layout
FRAME_CONFIG = 0  // BlueROV2 configuration
MOT_1_DIRECTION = 1   // Forward starboard thruster
MOT_2_DIRECTION = -1  // Forward port thruster  
MOT_3_DIRECTION = 1   // Vertical starboard thruster
MOT_4_DIRECTION = -1  // Vertical port thruster
MOT_5_DIRECTION = 1   // Aft starboard thruster
MOT_6_DIRECTION = -1  // Aft port thruster
```

#### Depth Sensor Setup
Configure external depth sensor for accurate underwater altitude measurement:

```cpp
// Barometer configuration for depth sensing
BARO_EXT_BUS = 1        // External I2C bus for depth sensor
BARO_PROBE_EXT = 768    // Probe for MS5837 depth sensor
SUB_BARO_USE_EXT = 1    // Use external barometer for depth
```

#### Leak Detector Configuration  
Setup leak detection sensors for critical safety monitoring:

```cpp
// Leak detector configuration
LEAK1_PIN = 27          // GPIO pin for primary leak detector
LEAK1_LOGIC = 0         // Logic level for leak detection (0=low, 1=high)
LEAK_FAILSAFE = 1       // Enable leak failsafe (0=disabled, 1=surface)
```

### Flight Mode Configuration

#### Mode Switch Setup
Configure RC input channels for flight mode selection:

```cpp
// Flight mode configuration
FLTMODE_CH = 5          // RC channel for mode selection
FLTMODE1 = 0           // Manual mode
FLTMODE2 = 2           // Stabilize mode  
FLTMODE3 = 3           // Alt Hold mode
FLTMODE4 = 4           // Guided mode
FLTMODE5 = 16          // Position Hold mode
FLTMODE6 = 9           // Surface mode
```

#### Joystick Integration
Setup joystick controls for manual operation:

```cpp
// Joystick button functions
BTN0_FUNCTION = 1      // Arm/Disarm toggle
BTN1_FUNCTION = 2      // Mode switch
BTN2_FUNCTION = 3      // Mount tilt up
BTN3_FUNCTION = 4      // Mount tilt down
BTN4_FUNCTION = 5      // Camera trigger
BTN5_FUNCTION = 6      // Lights 1 toggle
```

### Safety System Configuration

#### Failsafe Parameters
Configure comprehensive failsafe behavior for underwater operations:

```cpp
// Battery failsafe configuration  
BATT_LOW_VOLT = 14.0    // Low battery voltage threshold
BATT_CRT_VOLT = 13.0    // Critical battery voltage threshold
BATT_LOW_ACT = 2        // Low battery action (0=none, 1=warn, 2=surface, 3=disarm)
BATT_CRT_ACT = 3        // Critical battery action

// Pilot input failsafe
FS_PILOT_INPUT = 1      // Enable pilot input failsafe
FS_PILOT_TIMEOUT = 5    // Pilot input timeout in seconds

// EKF failsafe configuration
FS_EKF_ACTION = 1       // EKF failsafe action (0=disabled, 1=warn, 2=disarm)
FS_EKF_THRESH = 0.8     // EKF variance threshold
```

#### Environmental Monitoring
Configure pressure and temperature monitoring for sealed enclosures:

```cpp
// Internal pressure monitoring
FS_PRESS_ENABLE = 1     // Enable pressure failsafe
FS_PRESS_MAX = 1050     // Maximum safe internal pressure (mbar)

// Temperature monitoring  
FS_TEMP_ENABLE = 1      // Enable temperature failsafe
FS_TEMP_MAX = 62        // Maximum safe temperature (°C)
```

## Integration Examples

### Ground Control Station Integration

#### Mission Planner Setup
Configure Mission Planner for ArduSub operations:

```cpp
/**
 * @brief Configure Mission Planner for submarine operations
 * @details Setup telemetry parameters and HUD display for underwater use
 * @note Requires MAVLink connection via tether or acoustic modem
 */
// Telemetry configuration
SR0_POSITION = 2        // Position update rate (Hz)  
SR0_ATTITUDE = 10       // Attitude update rate (Hz)
SR0_RC_CHAN = 2         // RC channel update rate (Hz)
SR0_EXTRA1 = 4          // Attitude/mode update rate (Hz)
SR0_EXTRA2 = 4          // VFR_HUD update rate (Hz)  
SR0_EXTRA3 = 2          // AHRS, HWSTATUS, SYSTEM_TIME rate (Hz)
```

#### QGroundControl Configuration
Setup QGroundControl for underwater vehicle operations:

```json
{
  "vehicle_type": "submarine",
  "telemetry_rates": {
    "position": 2,
    "attitude": 10, 
    "battery": 1,
    "depth": 5
  },
  "display_options": {
    "depth_primary": true,
    "altitude_reference": "surface",
    "compass_underwater": true
  }
}
```

### Companion Computer Integration

#### ROS2 Integration Example
Interface ArduSub with ROS2 for advanced autonomy:

```cpp
/**
 * @brief ROS2 integration example for autonomous underwater navigation  
 * @details Demonstrates mission planning and sensor integration via DDS
 * @param waypoint_topic ROS2 topic for mission waypoint updates
 * @param sensor_topic ROS2 topic for external sensor data
 * @note Requires Micro-XRCE-DDS bridge configuration
 */
// ROS2 bridge configuration
DDS_ENABLE = 1          // Enable DDS interface
DDS_PORT = 2019         // UDP port for DDS communication
DDS_IP = "192.168.1.100" // Companion computer IP address

// Topic configuration  
DDS_TOPIC_GPS = 1       // Publish GPS data to ROS2
DDS_TOPIC_BATTERY = 1   // Publish battery status
DDS_TOPIC_ATTITUDE = 1  // Publish attitude data
```

Example ROS2 node for mission control:

```python
#!/usr/bin/env python3
"""
ArduSub ROS2 Mission Controller
Demonstrates autonomous mission execution with external sensor integration
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import FluidPressure
from mavros_msgs.msg import OverrideRCIn

class SubMissionController(Node):
    def __init__(self):
        super().__init__('sub_mission_controller')
        
        # Publishers for vehicle control
        self.rc_override_pub = self.create_publisher(
            OverrideRCIn, '/mavros/rc/override', 10)
        
        # Subscribers for sensor data  
        self.pressure_sub = self.create_subscription(
            FluidPressure, '/mavros/imu/static_pressure',
            self.pressure_callback, 10)
    
    def pressure_callback(self, msg):
        """Process depth sensor data for mission planning"""
        depth_m = (msg.fluid_pressure - 101325) / (1000 * 9.81)
        self.get_logger().info(f'Current depth: {depth_m:.2f}m')
```

### Sensor Integration Examples

#### Camera and Gimbal Integration
Configure camera systems for underwater imaging:

```cpp
/**
 * @brief Configure camera gimbal for underwater operations
 * @details Setup servo-based gimbal control for underwater imaging
 * @param tilt_servo Servo channel for camera tilt control
 * @param trigger_channel Digital output for camera trigger
 * @note Supports both servo gimbals and direct camera control
 */
// Camera mount configuration
MNT_TYPE = 1            // Servo gimbal mount type
MNT_RC_IN_TILT = 8      // RC input channel for tilt control  
MNT_ANGMIN_TIL = -4500  // Minimum tilt angle (0.01 degrees)
MNT_ANGMAX_TIL = 4500   // Maximum tilt angle (0.01 degrees)

// Camera trigger setup
CAM_TRIGG_TYPE = 1      // Servo trigger type
CAM_SERVO_ON = 1300     // PWM value for camera trigger on
CAM_SERVO_OFF = 1100    // PWM value for camera trigger off
```

#### Sonar Integration
Configure forward-looking sonar for navigation and obstacle avoidance:

```cpp
/**
 * @brief Configure sonar sensors for underwater navigation
 * @details Setup rangefinder sensors for obstacle avoidance and bottom tracking
 * @param rngfnd_type Rangefinder sensor type (sonar, laser, etc.)
 * @param orientation Sensor mounting orientation
 * @note Supports multiple rangefinder sensors for comprehensive coverage
 */
// Forward-looking sonar configuration
RNGFND1_TYPE = 1        // Analog sonar sensor
RNGFND1_PIN = 14        // ADC pin for sonar input
RNGFND1_SCALING = 2.04  // Voltage to distance scaling factor
RNGFND1_MAX_CM = 1000   // Maximum reliable range (cm)
RNGFND1_MIN_CM = 20     // Minimum reliable range (cm)
RNGFND1_ORIENT = 0      // Forward-facing orientation

// Downward-looking sonar for bottom tracking
RNGFND2_TYPE = 1        // Analog sonar sensor  
RNGFND2_ORIENT = 25     // Downward-facing orientation
RNGFND2_MAX_CM = 5000   // Maximum depth measurement
```

## Navigation Algorithms

### Underwater Position Control

ArduSub implements specialized position control algorithms adapted for underwater vehicle dynamics:

```mermaid
flowchart TD
    A[Position Reference] --> B[3D Position Controller]
    B --> C[Velocity Controller]
    C --> D[Attitude Controller]
    D --> E[Motor Mixing]
    E --> F[6DOF Thruster Output]
    
    G[GPS/DVL Input] --> H[Position Estimator]
    I[IMU Data] --> H
    J[Depth Sensor] --> H
    K[Compass] --> H
    
    H --> L[EKF State Estimation]
    L --> M[Position Feedback]
    M --> B
    
    N[Buoyancy Model] --> O[Vertical Force Compensation]
    O --> C
    
    P[Current Estimation] --> Q[Disturbance Rejection]
    Q --> C
    
    style B fill:#e1f5fe
    style H fill:#f3e5f5
    style E fill:#e8f5e8
```

#### Position Hold Algorithm
```cpp
/**
 * @brief Maintain 3D position using integrated position and attitude control
 * @details Implements cascaded control loops for stable underwater positioning
 * @param target_position Desired position in NED coordinate frame
 * @param target_velocity Desired velocity for smooth transitions
 * @note Compensates for underwater currents and buoyancy effects
 * @warning Requires functioning GPS/DVL and depth sensor for accurate control
 */
void AC_PosControl::update_pos_controller() {
    // Calculate position error
    Vector3f pos_error = target_pos - current_pos;
    
    // Apply position P controller  
    Vector3f vel_target = pos_error * gain_pos_p;
    
    // Limit maximum velocity
    vel_target.limit_length(max_velocity_cms);
    
    // Update velocity controller
    update_vel_controller(vel_target);
}

/**
 * @brief Velocity controller with acceleration limiting
 * @details Converts desired velocity to acceleration commands with smooth limiting
 * @param target_velocity Desired velocity vector in cm/s
 * @note Includes current estimation and compensation for underwater dynamics
 */
void AC_PosControl::update_vel_controller(const Vector3f& target_velocity) {
    // Calculate velocity error
    Vector3f vel_error = target_velocity - current_velocity;
    
    // Apply velocity PI controller
    Vector3f accel_target = vel_error * gain_vel_p + vel_error_integral * gain_vel_i;
    
    // Limit acceleration for smooth control
    accel_target.limit_length(max_acceleration_cms2);
    
    // Convert to attitude targets
    attitude_control->set_throttle_out(accel_target.z, true, 0.0f);
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(
        accel_target.y, accel_target.x, target_yaw_rate);
}
```

**Source:** libraries/AC_PosControl/AC_PosControl.cpp

### Depth Control System

Specialized depth control algorithms for precise underwater altitude management:

```cpp
/**
 * @brief Precise depth control using barometric and external depth sensors
 * @details Maintains target depth with compensation for water density and pressure
 * @param target_depth_cm Target depth below surface in centimeters  
 * @param max_climb_rate_cms Maximum ascent/descent rate in cm/s
 * @note Uses sensor fusion between barometer and external depth sensor
 * @warning Critical for maintaining safe operating depth
 */
void ModeAlthold::control_depth() {
    float target_climb_rate = 0.0f;
    
    // Get pilot input for depth adjustment
    float pilot_climb_rate = get_pilot_desired_climb_rate(channel_throttle->get_control_in());
    
    if (fabsf(pilot_climb_rate) > 10.0f) {
        // Pilot actively controlling depth
        target_climb_rate = pilot_climb_rate;
        // Update target depth based on pilot input
        pos_control->set_pos_target_z_from_climb_rate_cm(target_climb_rate, true);
    } else {
        // Hold current depth
        target_climb_rate = pos_control->get_pos_target_z_cm() - inertial_nav.get_position_z_up_cm();
        target_climb_rate = constrain_float(target_climb_rate, -max_climb_rate, max_climb_rate);
    }
    
    // Update position controller
    pos_control->set_pos_target_z_from_climb_rate_cm(target_climb_rate, false);
    pos_control->update_z_controller();
}
```

**Key Features:**
- **Sensor Fusion**: Combines barometric pressure and external depth sensors
- **Pilot Override**: Smooth transition between automatic and manual depth control
- **Rate Limiting**: Configurable ascent/descent rate limits for safety
- **Pressure Compensation**: Accounts for water density variations with depth

**Source:** ArduSub/mode.cpp (AltHold mode implementation)

### Buoyancy and Trim Control

ArduSub implements sophisticated buoyancy management for neutral underwater operation:

```cpp
/**
 * @brief Automatic buoyancy and trim compensation system
 * @details Maintains neutral buoyancy and level trim through thruster control
 * @param buoyancy_offset Current buoyancy offset from neutral (positive = heavy)
 * @param trim_offset Current trim offset in pitch/roll axes  
 * @note Continuously adapts to payload changes and battery consumption
 * @warning Essential for efficient underwater operation and battery conservation
 */
void Sub::update_buoyancy_control() {
    // Calculate current buoyancy state from vertical acceleration
    float vertical_accel = ins.get_accel().z;
    float buoyancy_error = vertical_accel - GRAVITY_MSS;
    
    // Low-pass filter buoyancy measurement
    buoyancy_offset = buoyancy_offset * 0.95f + buoyancy_error * 0.05f;
    
    // Apply buoyancy compensation to vertical thrusters
    float buoyancy_compensation = buoyancy_offset * buoyancy_gain;
    motors.set_buoyancy_compensation(buoyancy_compensation);
    
    // Trim compensation for pitch/roll balance
    Vector3f angular_accel = ins.get_gyro();
    trim_offset.x = trim_offset.x * 0.98f + angular_accel.x * 0.02f;
    trim_offset.y = trim_offset.y * 0.98f + angular_accel.y * 0.02f;
    
    motors.set_trim_compensation(trim_offset);
}
```

### Current Estimation and Compensation

Advanced current estimation for improved position holding in underwater currents:

```mermaid
sequenceDiagram
    participant GPS as GPS/DVL
    participant EKF as Extended Kalman Filter  
    participant EST as Current Estimator
    participant POS as Position Controller
    participant MOT as Motor Controller
    
    GPS->>EKF: Position/Velocity Data
    EKF->>EST: Vehicle State Estimate
    EST->>EST: Calculate Current Vector
    EST->>POS: Current Compensation
    POS->>POS: Adjust Control Output
    POS->>MOT: Compensated Motor Commands
    MOT->>GPS: Vehicle Movement (with current)
    
    Note over EST: Current = GPS_velocity - IMU_velocity
    Note over POS: Feed-forward current rejection
```

```cpp
/**
 * @brief Estimate and compensate for underwater current effects
 * @details Uses GPS/DVL and IMU data to estimate current velocity and direction
 * @param gps_velocity Ground-referenced velocity from GPS/DVL
 * @param imu_velocity Body-referenced velocity from IMU integration
 * @return current_estimate Estimated current vector in NED frame
 * @note Provides feed-forward compensation for improved position hold
 * @warning Requires accurate GPS/DVL data for reliable current estimation
 */
Vector3f Sub::estimate_current_velocity() {
    // Get velocity measurements from different sources
    Vector3f gps_velocity = gps.velocity();
    Vector3f imu_velocity = ahrs.get_velocity_NED();
    
    // Current estimate is difference between ground and body velocities
    Vector3f current_raw = gps_velocity - imu_velocity;
    
    // Apply low-pass filtering to smooth estimate
    current_estimate = current_estimate * 0.95f + current_raw * 0.05f;
    
    // Validate estimate reliability
    if (gps.status() >= AP_GPS::GPS_OK_FIX_3D && 
        gps.num_sats() >= 6 && 
        gps.get_hdop() < 200) {
        current_estimate_valid = true;
    } else {
        current_estimate_valid = false;
        current_estimate.zero(); // Reset estimate if GPS unreliable
    }
    
    return current_estimate;
}

/**
 * @brief Apply current compensation to position control commands  
 * @details Provides feed-forward compensation for estimated current effects
 * @param control_input Original position control command
 * @return compensated_input Control command with current compensation applied
 */
Vector3f Sub::apply_current_compensation(const Vector3f& control_input) {
    if (!current_estimate_valid) {
        return control_input; // No compensation if estimate invalid
    }
    
    // Apply feed-forward compensation proportional to current strength
    Vector3f compensation = current_estimate * current_compensation_gain;
    
    // Limit compensation to prevent instability
    compensation.limit_length(max_current_compensation);
    
    return control_input + compensation;
}
```

**Current Estimation Features:**
- **Multi-sensor Fusion**: Combines GPS/DVL and IMU velocity measurements
- **Adaptive Filtering**: Low-pass filtering with validation checks
- **Feed-forward Compensation**: Proactive current rejection for improved performance  
- **Reliability Monitoring**: Validates estimate quality based on sensor health

## Testing and Validation

### Software-in-the-Loop (SITL) Testing

ArduSub supports comprehensive SITL testing for safe development and validation:

```bash
# Start ArduSub SITL simulation
./Tools/autotest/sim_vehicle.py -v ArduSub -f vectored --console --map

# Configure simulated underwater environment
param set SIM_BARO_DELAY 5     # Simulate depth sensor delay
param set SIM_WIND_SPD 0.5     # Simulate underwater current
param set SIM_WIND_DIR 180     # Current direction

# Test leak detection failsafe
param set SIM_LEAK_RATE 1      # Simulate leak detection
```

### Hardware-in-the-Loop (HIL) Testing

Configure HIL testing for hardware validation:

```cpp
// HIL configuration parameters
SIM_BARO_DELAY = 5      // Depth sensor delay simulation
SIM_GPS_DELAY = 200     // GPS delay simulation  
SIM_MAG_DELAY = 5       // Compass delay simulation
SIM_CURRENT = 0.5       // Simulated underwater current (m/s)
SIM_LEAK_RATE = 0       // Leak detection simulation (0=no leak)
```

### Pool Testing Procedures

Safe testing procedures for initial vehicle testing:

1. **Pre-Pool Checklist:**
   - Verify all electronics sealed and tested
   - Confirm leak detector functionality
   - Test emergency surface capability
   - Validate joystick controls in all modes

2. **Progressive Testing:**
   - Start in MANUAL mode for basic control validation
   - Progress to STABILIZE mode for attitude control testing
   - Test ALT_HOLD mode for depth control validation
   - Validate SURFACE mode for emergency procedures

3. **Safety Protocols:**
   - Maintain constant pilot oversight
   - Test all failsafe systems before operation
   - Ensure emergency recovery procedures are established
   - Validate tether management and communication

## Troubleshooting Guide

### Common Issues and Solutions

#### Depth Control Problems
**Symptom**: Vehicle cannot maintain depth or drifts vertically
**Causes**: 
- Depth sensor calibration issues
- Buoyancy imbalance 
- Depth sensor failure

**Solutions**:
```cpp
// Recalibrate depth sensor at surface
param set SUB_BARO_SURF_PRESS 101325  // Reset surface pressure reference
// Check depth sensor health
status barometer
// Adjust buoyancy compensation
param set MOT_BAT_VOLT_MIN 10.0  // Minimum battery voltage for buoyancy calculation
```

#### Position Hold Drift
**Symptom**: Vehicle drifts in POSHOLD mode despite GPS lock
**Causes**:
- GPS accuracy insufficient  
- Current compensation not configured
- EKF filter issues

**Solutions**:
```cpp
// Check GPS status and accuracy
status gps
// Enable current estimation
param set POSITION_EST_MODE 1
// Tune position controller gains
param set PSC_POSXY_P 1.0
param set PSC_VELXY_P 5.0
```

#### Leak Detection False Positives
**Symptom**: Leak failsafe triggering without actual leak
**Causes**:
- Sensor contamination
- Incorrect logic level configuration
- Electronic interference

**Solutions**:
```cpp
// Check leak detector logic level
param set LEAK1_LOGIC 0    // Set appropriate logic level
// Adjust sensor sensitivity  
param set LEAK_FAILSAFE 0  // Temporarily disable for testing
// Clean sensor contacts and verify operation
```

### System Health Monitoring

Monitor critical system parameters for underwater operations:

```cpp
// Key parameters to monitor during operation
BATT_VOLT       // Battery voltage - critical for underwater recovery
PRESS_ABS       // Absolute pressure - for depth calculation  
LEAK_STATUS     // Leak detector status - safety critical
EKF_STATUS      // Navigation filter health
GPS_STATUS      // Position reference health
TEMP_BOARD      // Electronics temperature
```

## Advanced Features

### Scripting Integration

ArduSub supports Lua scripting for custom behaviors:

```lua
-- Example: Automatic depth survey script
function depth_survey()
    local current_depth = ahrs:get_position():down() * -0.01  -- Convert to meters
    local target_depth = 10.0  -- 10 meter survey depth
    
    if math.abs(current_depth - target_depth) > 0.5 then
        -- Adjust depth to target
        local depth_error = target_depth - current_depth
        local climb_rate = constrain(depth_error * 50, -100, 100)  -- cm/s
        pos_control:set_pos_target_z_from_climb_rate_cm(climb_rate, false)
    end
    
    return depth_survey, 1000  -- Run every 1 second
end

return depth_survey()
```

### Custom Mission Commands

ArduSub supports specialized mission commands for underwater operations:

```cpp
// NAV_UNDERWATER_WAYPOINT - Navigate to underwater waypoint with depth
// DO_SET_CAM_TRIGG_DIST - Trigger camera at distance intervals
// DO_CHANGE_SPEED - Modify vehicle speed for different survey requirements
// DO_SET_SERVO - Control auxiliary equipment (lights, cameras, sensors)
```

---

**Note**: This documentation covers ArduSub version 4.5 and later. For the most current information and updates, refer to the official ArduPilot documentation at [ardupilot.org/dev](https://ardupilot.org/dev).

**Safety Warning**: ArduSub is designed for experienced operators. Always conduct thorough testing in controlled environments before operational deployment. Ensure all safety systems are functional and emergency procedures are established before underwater operations.