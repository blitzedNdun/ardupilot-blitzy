# ArduPilot Rover Module

## Overview

The ArduPilot Rover module provides comprehensive ground vehicle autopilot functionality supporting rovers, boats, submarines, balance bots, and sailboats. Built on the unified ArduPilot platform architecture, it delivers autonomous navigation, advanced failsafe systems, and multi-mode operation for diverse ground and marine vehicle applications.

**Key Capabilities:**
- **Multi-Vehicle Support**: Rovers, boats, balance bots, sailboats, and underwater vehicles
- **Autonomous Navigation**: Waypoint-based missions with advanced path planning and obstacle avoidance
- **Advanced Sailboat Support**: Wind-aware navigation, tacking algorithms, and motor-sail hybrid operation
- **Comprehensive Safety Systems**: Multi-layer failsafes, crash detection, and emergency recovery procedures
- **Real-time Control**: Deterministic steering and throttle control with configurable loop rates up to 400Hz
- **Sensor Fusion**: Integration with GPS, IMU, compass, rangefinders, wheel encoders, and optical flow

The Rover module extends the AP_Vehicle base class, implementing ground vehicle-specific control algorithms while leveraging the shared ArduPilot ecosystem for sensor integration, communication protocols, and safety systems.

## Architecture

### System Architecture Overview

```mermaid
graph TB
    subgraph "Rover Vehicle Class"
        A[Rover::AP_Vehicle]
        A --> B[Mode Management]
        A --> C[Sensor Integration]
        A --> D[Safety Systems]
        A --> E[Communication Interface]
    end
    
    subgraph "Core Control Systems"
        F[AR_AttitudeControl<br/>Steering & Throttle Control]
        G[AR_WPNav_OA<br/>Waypoint Navigation & Object Avoidance]
        H[AP_MotorsUGV<br/>Motor Control & Mixing]
        I[Sailboat<br/>Wind-Aware Navigation]
    end
    
    subgraph "Navigation & Estimation"
        J[AP_AHRS<br/>Attitude & Heading Reference]
        K[AP_NavEKF2/3<br/>Extended Kalman Filter]
        L[AP_GPS<br/>GNSS Navigation]
        M[AP_WheelEncoder<br/>Odometry Integration]
    end
    
    subgraph "Safety & Monitoring"
        N[AP_Arming_Rover<br/>Pre-flight Checks]
        O[Failsafe Systems<br/>Radio, GPS, Battery, Crash]
        P[AP_Fence<br/>Geofencing]
        Q[EKF Monitoring<br/>Navigation Health]
    end
    
    A --> F
    A --> G
    A --> H
    A --> I
    
    F --> J
    G --> K
    H --> L
    I --> M
    
    A --> N
    A --> O
    A --> P
    A --> Q
```

### Mode Class Hierarchy

The Rover architecture implements a comprehensive mode system supporting manual control, assisted navigation, and fully autonomous operation:

```mermaid
classDiagram
    class Mode {
        <<abstract>>
        +Number mode_number()
        +const char* name4()
        +void update()
        +bool is_autopilot_mode()
        +bool in_guided_mode()
        +bool allows_arming()
        +float get_distance_to_destination()
        +bool get_desired_location()
        +bool set_desired_location()
        #get_pilot_desired_steering_and_throttle()
        #navigate_to_waypoint()
        #calc_steering_from_turn_rate()
        #calc_throttle()
    }
    
    class ModeManual {
        +update()
        +has_manual_input() true
        +attitude_stabilized() false
        +requires_position() false
    }
    
    class ModeAcro {
        +update()
        +has_manual_input() true
        +requires_velocity() varies by frame
        +handle_tack_request()
    }
    
    class ModeSteering {
        +update()
        +has_manual_input() true
        +requires_position() false
        +get_desired_lat_accel()
    }
    
    class ModeHold {
        +update()
        +attitude_stabilized() false
        +requires_position() false
        +requires_velocity() false
    }
    
    class ModeLoiter {
        +update()
        +is_autopilot_mode() true
        +wp_bearing()
        +get_desired_location()
    }
    
    class ModeGuided {
        +update()
        +is_autopilot_mode() true
        +in_guided_mode() true
        +set_desired_heading_and_speed()
        +set_steering_and_throttle()
        +start_loiter()
        -SubMode _guided_mode
        -limit guidance_limits
    }
    
    class ModeAuto {
        +update()
        +is_autopilot_mode() true
        +in_guided_mode() varies by submode
        +calc_throttle()
        +start_RTL()
        +nav_script_time()
        +AP_Mission mission
        -SubMode _submode
        -guided_target
    }
    
    class ModeRTL {
        +update()
        +is_autopilot_mode() true
        +allows_arming() false
        +reached_destination()
        +set_desired_speed()
    }
    
    class ModeSmartRTL {
        +update()
        +is_autopilot_mode() true
        +allows_arming() false
        +save_position()
        -SmartRTLState smart_rtl_state
    }
    
    class ModeCircle {
        +update()
        +is_autopilot_mode() true
        +set_center()
        +get_angle_total_rad()
        +AP_Float radius
        +AP_Float speed
        +AP_Int8 direction
    }
    
    class ModeFollow {
        +update()
        +is_autopilot_mode() true
        +wp_bearing()
        +get_distance_to_destination()
        +set_desired_speed()
    }
    
    class ModeDock {
        +update()
        +is_autopilot_mode() true
        +apply_slowdown()
        +calc_dock_pos_rel_vehicle_NE()
        +AP_Float speed
        +AP_Float desired_dir
    }
    
    Mode <|-- ModeManual
    Mode <|-- ModeAcro
    Mode <|-- ModeSteering
    Mode <|-- ModeHold
    Mode <|-- ModeLoiter
    Mode <|-- ModeGuided
    Mode <|-- ModeAuto
    Mode <|-- ModeRTL
    Mode <|-- ModeSmartRTL
    Mode <|-- ModeCircle
    Mode <|-- ModeFollow
    Mode <|-- ModeDock
```

### Data Flow Architecture

```mermaid
flowchart TD
    subgraph "Sensor Input Layer"
        A[GPS Receiver<br/>Position & Velocity]
        B[IMU Sensors<br/>Attitude & Motion]
        C[Compass<br/>Magnetic Heading]
        D[Wheel Encoders<br/>Odometry Data]
        E[Range Finders<br/>Obstacle Detection]
        F[Wind Sensor<br/>Sailboat Navigation]
    end
    
    subgraph "State Estimation"
        G[AP_NavEKF2/3<br/>Sensor Fusion]
        H[AP_AHRS<br/>Attitude Reference]
        I[Position Estimation<br/>Global & Local Frames]
    end
    
    subgraph "Control Processing"
        J[Mode Processing<br/>Flight Mode Logic]
        K[Navigation Controller<br/>Path Planning]
        L[Attitude Controller<br/>Steering Commands]
        M[Speed Controller<br/>Throttle Commands]
    end
    
    subgraph "Output Generation"
        N[Motor Mixing<br/>AP_MotorsUGV]
        O[Servo Outputs<br/>PWM/DShot Signals]
        P[Sailboat Controls<br/>Mainsail & Rudder]
    end
    
    subgraph "Safety Monitoring"
        Q[Failsafe Detection<br/>Radio, GPS, Battery]
        R[Crash Detection<br/>Acceleration Monitoring]
        S[EKF Health Check<br/>Navigation Integrity]
    end
    
    A --> G
    B --> G
    C --> G
    D --> G
    E --> I
    F --> I
    
    G --> H
    H --> I
    
    I --> J
    J --> K
    K --> L
    L --> M
    
    M --> N
    N --> O
    N --> P
    
    G --> Q
    I --> R
    H --> S
    
    Q --> J
    R --> J
    S --> J
```

## Key Components

### Core Vehicle Class (Rover.h, Rover.cpp)

The main Rover class extends AP_Vehicle and orchestrates all subsystems:

**Primary Responsibilities:**
- **System Initialization**: Hardware setup, sensor calibration, parameter loading
- **Mode Management**: Flight mode transitions and state machine control
- **Main Control Loop**: Real-time scheduling of control, navigation, and safety tasks
- **Inter-system Communication**: Coordination between subsystems and external interfaces

**Key Methods:**
```cpp
class Rover : public AP_Vehicle {
    // System lifecycle
    void init_ardupilot() override;           // Complete system initialization
    void update_ahrs_flyforward();           // AHRS flyforward state management
    
    // Mode management
    bool set_mode(Mode &new_mode, ModeReason reason);  // Safe mode transitions
    uint8_t get_mode() const override;       // Current mode reporting
    
    // Vehicle state
    bool get_wp_distance_m(float &distance) const override;  // Waypoint distance
    bool get_wp_bearing_deg(float &bearing) const override;  // Navigation bearing
    
    // Safety systems
    void failsafe_check();                   // Multi-system failsafe monitoring
    void crash_check();                      // Collision detection
    void ekf_check();                        // Navigation health monitoring
};
```

### Navigation System (AR_WPNav_OA)

Advanced waypoint navigation with integrated object avoidance:

**Capabilities:**
- **3D Waypoint Navigation**: Precise GPS-based path following with configurable accuracy
- **Object Avoidance**: Real-time obstacle detection and path replanning using proximity sensors
- **Speed Optimization**: Dynamic speed control based on path curvature and obstacles
- **Terrain Following**: Altitude control using barometric and rangefinder data

**Integration Points:**
- Uses AR_AttitudeControl for steering commands
- Integrates with AP_Proximity for obstacle detection  
- Coordinates with mission system for waypoint sequencing

### Motor Control (AP_MotorsUGV)

Unified ground vehicle motor control supporting diverse drive configurations:

**Supported Configurations:**
- **Skid Steering**: Tank-style steering with differential motor control
- **Regular Steering**: Ackermann steering with separate throttle and steering servos
- **Omni Directional**: Holonomic control for omniwheels and mecanum configurations
- **Balance Bot**: Self-balancing control with pitch stabilization
- **Sailboat**: Wind-powered propulsion with motor assist capability

**Key Features:**
```cpp
class AP_MotorsUGV {
    // Motor configuration
    void setup_motors();                     // Initialize motor layout
    void set_steering(float steering);       // Steering input (-1 to +1)
    void set_throttle(float throttle);       // Throttle input (-1 to +1)
    void set_lateral(float lateral);         // Lateral movement (omni vehicles)
    
    // Output generation
    void output();                           // Generate motor commands
    void output_regular();                   // Ackermann steering output
    void output_skid_steering();             // Differential steering output
    void output_omni();                      // Omnidirectional output
    
    // Safety features
    void set_limits_from_input();            // Apply input constraints
    bool limit_throttle_lower() const;       // Throttle limiting status
};
```

### Sailboat Navigation (sailboat.h, sailboat.cpp)

Specialized wind-aware navigation system for sailing vessels:

**Advanced Sailing Features:**
- **Tacking Algorithm**: Automatic upwind navigation through zigzag patterns
- **Wind Vector Processing**: Real-time wind speed and direction integration
- **Velocity Made Good**: Optimization of course efficiency toward destination
- **Motor-Sail Hybrid**: Intelligent motor assist in low wind conditions

**Sailing-Specific Parameters:**
```cpp
class Sailboat {
    // Wind navigation
    bool use_indirect_route(float desired_heading_cd) const;  // Upwind routing
    float calc_heading(float desired_heading_cd);             // Tacking calculation
    float get_VMG() const;                                   // Velocity Made Good
    
    // Tacking control
    void handle_tack_request_auto();         // Autonomous tacking
    void handle_tack_request_acro();         // Manual tack initiation
    bool tacking() const;                    // Tacking state query
    
    // Motor integration
    void set_motor_state(UseMotor state);    // Motor assist control
    void get_throttle_and_set_mainsail();    // Hybrid propulsion
};
```

### Safety Systems

#### Arming System (AP_Arming_Rover)

Comprehensive pre-flight safety validation:

**Pre-Arm Checks:**
- **Hardware Verification**: Motor outputs, servo functionality, power system status
- **Sensor Validation**: GPS lock quality, IMU calibration, compass health
- **Configuration Checks**: Parameter consistency, mission validity, RC calibration
- **Environmental Assessment**: Battery voltage, EKF navigation health

#### Failsafe Framework

Multi-layer protection against system failures:

```mermaid
stateDiagram-v2
    [*] --> Normal: All Systems Healthy
    
    Normal --> RadioFailsafe: RC Signal Lost > 3s
    Normal --> GPSFailsafe: GPS Lock Lost > 5s  
    Normal --> BatteryFailsafe: Voltage < Threshold
    Normal --> CrashFailsafe: High G-Force Detected
    Normal --> EKFFailsafe: Navigation Variance High
    
    RadioFailsafe --> Hold: FS_ACTION = HOLD
    RadioFailsafe --> RTL: FS_ACTION = RTL
    RadioFailsafe --> SmartRTL: FS_ACTION = SMART_RTL
    
    GPSFailsafe --> Hold: Continue Current Mode
    GPSFailsafe --> DeadReckoning: Use Wheel Encoders
    
    BatteryFailsafe --> RTL: Return To Launch
    BatteryFailsafe --> Land: Emergency Stop
    
    CrashFailsafe --> Hold: Stop All Motors
    CrashFailsafe --> Disarm: Complete Shutdown
    
    EKFFailsafe --> Hold: Stop Navigation
    EKFFailsafe --> ReportOnly: Continue With Warning
    
    Hold --> Normal: Conditions Resolved
    RTL --> Normal: Manual Recovery
    SmartRTL --> Normal: Manual Recovery
    DeadReckoning --> Normal: GPS Restored
    Land --> [*]: Mission Complete
    Disarm --> [*]: System Shutdown
```

**Failsafe Configuration Parameters:**
- `FS_ACTION`: Primary failsafe response (Hold, RTL, SmartRTL, Terminate)
- `FS_TIMEOUT`: RC signal loss timeout (default 3.0 seconds)
- `FS_THR_ENABLE`: Throttle failsafe enable/disable
- `FS_GCS_ENABLE`: Ground control station communication monitoring
- `FS_CRASH_CHECK`: Crash detection sensitivity and response
- `FS_EKF_ACTION`: EKF failure response (Disable, Hold, Report Only)

## Integration Guide

### Vehicle Configuration

#### Frame Type Selection

Configure the vehicle frame using the `FRAME_CLASS` parameter:

```cpp
// Frame class definitions (defines.h)
enum frame_class {
    FRAME_UNDEFINED = 0,    // Default - auto-detect
    FRAME_ROVER = 1,        // Ground rover with wheels
    FRAME_BOAT = 2,         // Surface vessel (boat/ship)
    FRAME_BALANCEBOT = 3,   // Self-balancing robot
};
```

**Configuration Examples:**

**Standard Rover Configuration:**
```
FRAME_CLASS = 1          # Rover frame type
MOT_PWM_TYPE = 0         # Standard PWM output  
CRUISE_SPEED = 2.0       # Cruise speed (m/s)
CRUISE_THROTTLE = 50     # Cruise throttle (%)
WP_RADIUS = 2.0          # Waypoint radius (m)
TURN_MAX_G = 0.6         # Maximum turning G-force
```

**Boat Configuration:**
```  
FRAME_CLASS = 2          # Boat frame type
CRUISE_SPEED = 1.5       # Slower cruise for marine
WP_RADIUS = 5.0          # Larger waypoint radius
SAIL_ENABLE = 1          # Enable sailboat features (if applicable)
```

**Balance Bot Configuration:**
```
FRAME_CLASS = 3          # Balance bot frame
BAL_PITCH_MAX = 0.3      # Maximum pitch angle (radians)
CRUISE_SPEED = 1.0       # Conservative speed
```

#### Motor and Servo Configuration

Configure motor outputs using the SRV_Channel system:

```
# Skid steering rover
SERVO1_FUNCTION = 73     # Throttle Left
SERVO3_FUNCTION = 74     # Throttle Right

# Ackermann steering rover  
SERVO1_FUNCTION = 26     # Ground Steering
SERVO3_FUNCTION = 70     # Throttle

# Sailboat configuration
SERVO1_FUNCTION = 26     # Rudder
SERVO3_FUNCTION = 70     # Motor Throttle  
SERVO4_FUNCTION = 89     # Mainsail
```

### MAVLink Integration

#### Ground Control Station Interface

The Rover module implements comprehensive MAVLink 2.0 support for integration with ground control stations:

**Key Message Types:**
- `HEARTBEAT`: System status and current flight mode
- `GLOBAL_POSITION_INT`: Current position and velocity
- `NAV_CONTROLLER_OUTPUT`: Navigation status and cross-track error
- `RC_CHANNELS_RAW`: Manual control inputs
- `SERVO_OUTPUT_RAW`: Motor and servo outputs
- `MISSION_ITEM_INT`: Waypoint mission commands
- `PARAM_VALUE`: Configuration parameter access

**Mission Planning Integration:**
```cpp
// Mission command processing (mode.cpp)
bool ModeAuto::start_command(const AP_Mission::Mission_Command& cmd) {
    switch(cmd.id) {
        case MAV_CMD_NAV_WAYPOINT:
            return do_nav_wp(cmd, true);
        case MAV_CMD_NAV_RETURN_TO_LAUNCH:
            do_RTL();
            return true;
        case MAV_CMD_NAV_LOITER_UNLIM:
            return start_loiter();
        case MAV_CMD_DO_CHANGE_SPEED:
            do_change_speed(cmd);
            return true;
    }
}
```

#### Companion Computer Integration

**ROS 2 Integration via DDS:**
```cpp
// DDS topic publishing for ROS 2 integration
void publish_nav_status() {
    nav_msgs::Odometry odom;
    odom.header.stamp = get_time_stamp();
    odom.pose.pose.position.x = current_loc.lng * 1e-7;
    odom.pose.pose.position.y = current_loc.lat * 1e-7;
    odom.twist.twist.linear.x = ground_speed;
    publish_odometry(odom);
}
```

### Sensor Integration Examples

#### GPS Configuration

```
GPS_TYPE = 1             # Auto-detect GPS
GPS_TYPE2 = 1            # Dual GPS setup  
GPS_AUTO_SWITCH = 1      # Automatic GPS switching
EK3_SRC1_POSXY = 3       # Use GPS for position
EK3_SRC1_VELXY = 3       # Use GPS for velocity
```

#### IMU and Compass Setup

```
INS_ACCEL_FILTER = 10    # Accelerometer filter (Hz)
INS_GYRO_FILTER = 20     # Gyroscope filter (Hz)
COMPASS_AUTODEC = 1      # Auto magnetic declination
COMPASS_CAL_FIT = 16     # Compass calibration fitness
```

#### Rangefinder Integration

```
RNGFND1_TYPE = 1         # Analog rangefinder
RNGFND1_PIN = 14         # Analog pin
RNGFND1_SCALING = 3.3    # Voltage scaling
RNGFND1_MAX_CM = 500     # Maximum range (cm)
AVOID_ENABLE = 7         # Enable avoidance (all directions)
```

### External System Integration

#### Offboard Control Interface 

**MAVLink Offboard Commands:**
```cpp  
// Guided mode external control (ModeGuided)
void ModeGuided::set_desired_heading_and_speed(float yaw_angle_cd, float target_speed) {
    _guided_mode = SubMode::HeadingAndSpeed;
    _desired_yaw_rate_cds = 0.0f;
    _desired_speed = target_speed;
    // Set target heading for navigation controller
    navigate_to_waypoint();
}

void ModeGuided::set_steering_and_throttle(float steering, float throttle) {
    _guided_mode = SubMode::SteeringAndThrottle;
    _strthr_steering = constrain_float(steering, -1.0f, 1.0f);
    _strthr_throttle = constrain_float(throttle, -1.0f, 1.0f);
    _have_strthr = true;
    _strthr_time_ms = millis();
}
```

## Configuration Parameters

### Essential Navigation Parameters

| Parameter | Description | Range | Default | Notes |
|-----------|-------------|-------|---------|--------|
| `CRUISE_SPEED` | Target speed for autonomous modes | 0.1-20 m/s | 2.0 | Adjust based on vehicle capability |
| `CRUISE_THROTTLE` | Throttle to achieve cruise speed | 1-100% | 50 | Auto-learned during operation |
| `WP_RADIUS` | Waypoint acceptance radius | 0.1-100 m | 2.0 | Larger for boats, smaller for precise rovers |
| `WP_SPEED` | Maximum speed for waypoint navigation | 0.1-20 m/s | 0 | 0 = use CRUISE_SPEED |
| `TURN_MAX_G` | Maximum lateral G-force for turns | 0.1-10 | 0.6 | Higher for aggressive turning |
| `WP_OVERSHOOT` | Waypoint overshoot distance | 0.1-10 m | 2.0 | Prevents cutting corners |

### Vehicle-Specific Parameters  

#### Rover Parameters
```
FRAME_CLASS = 1          # Ground rover
MOT_PWM_TYPE = 0         # Standard PWM
MOT_PWM_FREQ = 50        # PWM frequency (Hz)
ATC_STR_RAT_P = 0.2      # Steering rate P gain
ATC_STR_RAT_I = 0.2      # Steering rate I gain  
ATC_STR_RAT_D = 0.0      # Steering rate D gain
ATC_STR_RAT_IMAX = 1.0   # Steering rate integrator max
```

#### Boat Parameters
```
FRAME_CLASS = 2          # Boat configuration
CRUISE_SPEED = 1.5       # Conservative marine speed
WP_RADIUS = 5.0          # Larger acceptance radius
TURN_MAX_G = 0.3         # Gentle marine turns
```

#### Sailboat Parameters
```
SAIL_ENABLE = 1          # Enable sailing functionality
SAIL_ANGLE_MIN = 10      # Minimum sail angle (degrees)
SAIL_ANGLE_MAX = 80      # Maximum sail angle (degrees)
SAIL_ANGLE_IDEAL = 25    # Ideal sailing angle (degrees)
WNDVN_SPEED_FILT = 0.1   # Wind speed filter
SAIL_XTRACK_MAX = 100    # Maximum crosstrack for tacking (m)
```

#### Balance Bot Parameters  
```
FRAME_CLASS = 3          # Balance bot configuration
BAL_PITCH_MAX = 0.3      # Maximum pitch angle (radians)
PSC_VEL_P = 0.1          # Velocity controller P gain
PSC_VEL_I = 0.3          # Velocity controller I gain
PSC_VEL_D = 0.0          # Velocity controller D gain
```

### Failsafe Configuration

| Parameter | Description | Options | Default | Safety Notes |
|-----------|-------------|---------|---------|--------------|
| `FS_ACTION` | Primary failsafe action | 0=None, 1=RTL, 2=Hold, 3=SmartRTL, 4=SmartRTL+Hold, 5=Terminate | 2 | Hold is safest for most scenarios |
| `FS_TIMEOUT` | RC failsafe timeout | 0.1-30 s | 3.0 | Balance responsiveness vs false triggers |
| `FS_THR_ENABLE` | Throttle failsafe mode | 0=Disabled, 1=Enabled, 2=Continue Mission | 1 | Essential for safe operation |
| `FS_THR_VALUE` | Throttle failsafe PWM value | 900-2100 | 910 | Set below minimum normal throttle |
| `FS_GCS_ENABLE` | GCS heartbeat monitoring | 0=Disabled, 1=Enabled, 2=Continue Mission | 0 | Enable for telemetry-critical operations |
| `FS_CRASH_CHECK` | Crash detection sensitivity | 0=Disabled, 1=Hold, 2=Hold+Disarm | 0 | Tune based on vehicle dynamics |
| `FS_EKF_ACTION` | EKF failsafe response | 0=Disabled, 1=Hold, 2=Report Only | 1 | Critical for navigation safety |
| `FS_EKF_THRESH` | EKF error threshold | 0.1-2.0 | 0.8 | Lower = more sensitive |

### Advanced Configuration

#### Precision Navigation
```
EK3_SRC1_POSXY = 3       # GPS position source
EK3_SRC1_POSZ = 1        # Barometer altitude source  
EK3_SRC1_VELXY = 3       # GPS velocity source
EK3_SRC1_VELZ = 3        # GPS vertical velocity
EK3_SRC1_YAW = 1         # Compass heading source
GPS_AUTO_SWITCH = 1      # Automatic GPS receiver switching
```

#### Object Avoidance
```
AVOID_ENABLE = 7         # Enable all avoidance (1+2+4)
AVOID_MARGIN = 2.0       # Avoidance safety margin (m)
AVOID_BEHAVE = 0         # Avoidance behavior (stop)
PRX_TYPE = 8             # Proximity sensor type
PRX_ORIENT = 0           # Sensor orientation
```

## Safety Systems

### Multi-Layer Safety Architecture

The Rover module implements comprehensive safety systems designed to prevent accidents and ensure safe operation across diverse ground vehicle applications.

#### Crash Detection System

**Implementation Details:**
```cpp
// crash_check.cpp - Collision detection and response
void Rover::crash_check() {
    static uint16_t crash_counter;
    static uint32_t last_crash_check_ms;
    
    // Check for high G-force impacts
    const Vector3f &accel = ins.get_accel();
    float impact_accel = accel.length();
    
    if (impact_accel > g.fs_crash_accel_thresh) {
        crash_counter++;
        if (crash_counter >= CRASH_CHECK_TRIGGER_SEC * scheduler.get_loop_rate_hz()) {
            // Crash detected - trigger failsafe
            failsafe_trigger(FAILSAFE_EVENT_CRASH, "Crash", true);
        }
    } else {
        crash_counter = 0;
    }
}
```

**Crash Detection Parameters:**
- `FS_CRASH_CHECK`: Enable/disable crash detection (0=Off, 1=Hold, 2=Hold+Disarm)
- Accelerometer threshold monitoring for impact detection
- Consecutive trigger requirement to prevent false positives
- Automatic motor shutdown and emergency stop capability

#### EKF Health Monitoring

**Navigation Integrity Assurance:**
```cpp
// ekf_check.cpp - Extended Kalman Filter health monitoring
void Rover::ekf_check() {
    // Check navigation filter variance
    float posVar, hgtVar, hgtInnovVar;
    Vector3f magVar;
    Vector2f offset;
    
    AP::ahrs_navekf().get_variances(velVar, posVar, hgtVar, magVar, tasVar, offset);
    
    if (posVar > g.fs_ekf_thresh) {
        if (!failsafe.ekf) {
            failsafe_ekf_event();
        }
    } else {
        if (failsafe.ekf) {
            failsafe_ekf_off_event();
        }  
    }
}
```

**EKF Safety Features:**
- Continuous monitoring of position and velocity variance
- Automatic degradation to safe modes when navigation uncertain
- Integration with GPS health checks
- Compass consistency validation

#### Battery Protection System

**Multi-Stage Battery Monitoring:**

```mermaid
stateDiagram-v2
    [*] --> Normal: Battery > Low Threshold
    
    Normal --> LowBattery: Voltage < BATT_LOW_VOLT
    LowBattery --> CriticalBattery: Voltage < BATT_CRT_VOLT
    CriticalBattery --> EmergencyShutdown: Voltage < BATT_FS_VOLT
    
    Normal --> CapacityLow: mAh < BATT_LOW_MAH  
    CapacityLow --> CapacityCritical: mAh < BATT_CRT_MAH
    
    LowBattery --> RTL: FS_BATT_ENABLE = 1
    CriticalBattery --> Land: FS_BATT_ENABLE = 2
    CapacityLow --> RTL: Remaining Capacity Low
    CapacityCritical --> Land: Critical Capacity
    
    RTL --> Normal: Battery Recovered
    Land --> [*]: Mission Complete
    EmergencyShutdown --> [*]: System Shutdown
```

**Battery Configuration:**
```
BATT_MONITOR = 4         # Voltage and current monitoring
BATT_VOLT_PIN = 2        # Battery voltage ADC pin
BATT_CURR_PIN = 3        # Battery current ADC pin
BATT_VOLT_MULT = 10.1    # Voltage multiplier
BATT_AMP_PERVLT = 17.0   # Current sensor scaling
BATT_LOW_VOLT = 10.5     # Low battery warning (V)
BATT_CRT_VOLT = 10.0     # Critical battery failsafe (V)
BATT_FS_VOLT = 9.5       # Emergency shutdown voltage (V)
```

### Geofencing Integration

**Boundary Enforcement System:**
```cpp
// fence.cpp - Geofence monitoring and enforcement
void Rover::fence_check() {
    uint8_t new_breaches = fence.check();
    
    if (new_breaches) {
        // Fence breach detected
        if (!fence.enabled() || !fence.get_breach_action()) {
            return;  // Fencing disabled or no action configured
        }
        
        switch (fence.get_breach_action()) {
            case AC_FENCE_ACTION_RTL_AND_LAND:
                set_mode(mode_rtl, ModeReason::FENCE_BREACHED);
                break;
            case AC_FENCE_ACTION_GUIDED:
                set_mode(mode_guided, ModeReason::FENCE_BREACHED);
                break;
        }
    }
}
```

**Fence Configuration:**
- Circular and polygon boundary support
- Altitude limits for aerial-capable vehicles
- Inclusion and exclusion zones
- Automatic return-to-launch on breach
- Real-time boundary status reporting

### Emergency Recovery Procedures

#### Smart Return-to-Launch (SmartRTL)

**Path Recording and Playback:**
```cpp
// ModeSmartRTL - Intelligent return path using recorded waypoints
void ModeSmartRTL::save_position() {
    if (!g2.smart_rtl.is_active()) {
        return;
    }
    
    // Record current position for return path
    Location current_pos;
    if (ahrs.get_position(current_pos)) {
        g2.smart_rtl.update(current_pos, rover.have_position);
    }
}
```

**SmartRTL Features:**
- Automatic path recording during mission
- Obstacle-aware return route
- Fallback to regular RTL if path unavailable
- Memory-efficient waypoint storage
- Safe landing site selection

#### Emergency Stop Procedures

**Immediate Threat Response:**
1. **Motor Cut-off**: Instant motor shutdown for collision avoidance
2. **Brake Engagement**: Electronic or physical brake activation
3. **Emergency Beacon**: Distress signal transmission via telemetry
4. **Status Recording**: Critical event logging for incident analysis

## Testing

### Unit Testing Framework

The Rover module integrates with the ArduPilot comprehensive testing framework:

**Test Structure:**
```
tests/
├── test_rover_mode.cpp          # Mode transition testing
├── test_rover_navigation.cpp    # Navigation algorithm validation  
├── test_rover_failsafe.cpp      # Failsafe system verification
└── test_rover_sailboat.cpp      # Sailboat-specific functionality
```

**Key Test Categories:**

#### Mode Transition Testing
```cpp
// Example unit test for mode transitions
TEST(RoverModeTest, SafeTransitions) {
    // Test valid mode transitions
    EXPECT_TRUE(rover.set_mode(rover.mode_manual, ModeReason::RC_COMMAND));
    EXPECT_TRUE(rover.set_mode(rover.mode_guided, ModeReason::GCS_COMMAND));
    
    // Test invalid transitions
    EXPECT_FALSE(rover.set_mode(rover.mode_rtl, ModeReason::UNKNOWN));
}
```

#### Navigation Accuracy Testing
```cpp
TEST(RoverNavigationTest, WaypointAccuracy) {
    // Set test waypoint
    Location target = Location(35.0, -120.0, 100, Location::AltFrame::ABOVE_HOME);
    
    // Simulate navigation to waypoint
    rover.mode_guided.set_desired_location(target);
    
    // Verify arrival detection
    EXPECT_TRUE(rover.mode_guided.reached_destination());
    EXPECT_LT(rover.mode_guided.get_distance_to_destination(), WP_RADIUS);
}
```

### Software-in-the-Loop (SITL) Testing  

**SITL Configuration for Rover:**
```bash
# Start SITL with rover configuration
./Tools/autotest/sim_vehicle.py -v Rover -f rover --console

# Start SITL with boat configuration  
./Tools/autotest/sim_vehicle.py -v Rover -f rover-boat --console

# Start SITL with sailboat configuration
./Tools/autotest/sim_vehicle.py -v Rover -f sailboat --console
```

**Automated Test Scenarios:**
```python
# Example autotest scenario (Tools/autotest/rover.py)
def test_mission_navigation(self):
    """Test basic mission navigation"""
    self.load_mission("rover-mission.txt")
    self.change_mode("AUTO")
    self.arm_vehicle()
    
    # Monitor mission progress
    self.wait_waypoint(1, 5, max_dist=WP_RADIUS)
    self.wait_waypoint(5, 5, max_dist=WP_RADIUS)
    
    # Verify mission completion
    self.wait_mode("HOLD")
    self.disarm_vehicle()
```

### Hardware-in-the-Loop (HIL) Testing

**Physical Test Procedures:**

#### Vehicle Preparation
1. **Hardware Verification**: Motor function, servo response, sensor calibration
2. **Parameter Loading**: Vehicle-specific configuration upload
3. **Pre-flight Checks**: All arming checks must pass
4. **Safety Setup**: Emergency stop procedures, observer assignment

#### Test Execution
1. **Manual Mode Testing**: Basic vehicle control and responsiveness  
2. **Assisted Mode Testing**: Steering and speed assist functionality
3. **Autonomous Navigation**: Waypoint following accuracy
4. **Failsafe Validation**: Controlled failsafe trigger testing
5. **Emergency Procedures**: Recovery system verification

### Performance Validation

**Key Performance Indicators:**

| Metric | Target | Measurement Method | Acceptance Criteria |
|--------|--------|-------------------|-------------------|
| **Navigation Accuracy** | ±2m CEP | GPS position logging | 95% of waypoints within radius |
| **Control Loop Timing** | 50Hz nominal | Scheduler performance monitoring | <2ms loop time variation |
| **Failsafe Response** | <3s detection | Automated trigger testing | Consistent emergency response |
| **Battery Efficiency** | Mission-dependent | Power consumption analysis | Within 10% of predicted |
| **Communication Latency** | <100ms | MAVLink message timing | Real-time telemetry updates |

### Field Testing Guidelines

**Safety Protocols:**
- Designated test area with appropriate clearances
- Emergency stop capability always available  
- Multiple observers for situational awareness
- Progressive testing from simple to complex scenarios
- Comprehensive pre-flight briefing and post-test analysis

**Test Progression:**
1. **Stationary Testing**: Parameter validation, sensor checks
2. **Low-Speed Manual**: Basic control verification
3. **Autonomous Navigation**: Simple waypoint missions
4. **Advanced Features**: Object avoidance, complex missions
5. **Stress Testing**: Failsafe scenarios, edge cases

## Common Issues and Troubleshooting

### Navigation Issues

**GPS Lock Problems:**
```
# Symptoms: Poor navigation, EKF errors, position drift
# Diagnostics:
- Check GPS satellite count (>6 recommended)
- Verify HDOP values (<2.0 for good accuracy)
- Inspect GPS antenna placement and orientation

# Solutions:
GPS_AUTO_SWITCH = 1      # Enable dual GPS switching
EK3_SRC1_POSXY = 3       # Ensure GPS position source
GPS_MIN_DGPS = 100       # Minimum GPS accuracy required
```

**EKF Navigation Health:**
```
# Symptoms: "Bad AHRS" error, erratic vehicle behavior
# Diagnostics:
- Monitor EKF variance values in ground station
- Check compass calibration and interference
- Verify accelerometer/gyroscope functionality

# Solutions:  
EK3_SRC1_YAW = 1         # Use compass for heading
COMPASS_CAL_FIT = 16     # Ensure good compass calibration
INS_ACCEL_FILTER = 20    # Accelerometer filtering
```

### Control System Issues

**Poor Steering Response:**
```
# Symptoms: Sluggish turns, overshoot, oscillation
# Tuning Approach:
ATC_STR_RAT_P = 0.2      # Start conservative, increase for responsiveness
ATC_STR_RAT_I = 0.2      # Reduce if oscillating
ATC_STR_RAT_D = 0.0      # Usually not needed for rovers
ATC_STR_RAT_IMAX = 1.0   # Limit integrator windup
```

**Speed Control Problems:**  
```
# Symptoms: Speed overshoot, poor cruise performance
# Parameter Adjustment:
CRUISE_SPEED = 2.0       # Set achievable cruise speed
CRUISE_THROTTLE = 50     # Auto-learned, may need initial guess
ATC_SPEED_P = 2.0        # Increase for better speed tracking
ATC_SPEED_I = 2.0        # Helps with steady-state error
```

### Failsafe System Issues

**False Failsafe Triggers:**
```
# Radio Failsafe:
FS_TIMEOUT = 5.0         # Increase timeout for noisy RF environments
FS_THR_VALUE = 910       # Ensure below minimum normal RC value

# EKF Failsafe:  
FS_EKF_THRESH = 1.0      # Increase threshold if too sensitive
FS_EKF_ACTION = 2        # Change to "Report Only" for testing
```

**Mission Execution Problems:**
```
# Mission Upload Issues:
- Verify waypoint coordinate format (decimal degrees)
- Check mission item sequence and types
- Ensure adequate waypoint separation (>WP_RADIUS)
- Validate altitude values for terrain following

# Auto Mode Problems:
WP_RADIUS = 2.0          # Adjust for vehicle precision
WP_OVERSHOOT = 2.0       # Prevent corner cutting
AUTO_OPTIONS = 0         # Default mission options
```

### Vehicle-Specific Troubleshooting

#### Sailboat Issues
```
# Poor Tacking Performance:
SAIL_ANGLE_MIN = 10      # Minimum sail angle
SAIL_ANGLE_MAX = 80      # Maximum sail angle  
SAIL_XTRACK_MAX = 100    # Crosstrack limit for tacking

# Wind Sensor Problems:
WNDVN_TYPE = 2           # Modern Wind Sensor type
WNDVN_CAL = 1            # Enable wind sensor calibration
```

#### Balance Bot Issues
```
# Stability Problems:
BAL_PITCH_MAX = 0.3      # Reduce maximum pitch angle
PSC_VEL_P = 0.1          # Conservative velocity control
PSC_VEL_I = 0.3          # Integral term for steady state
```

#### Boat Configuration Issues
```
# Poor Marine Performance:  
TURN_MAX_G = 0.3         # Gentle turns for marine vehicles
WP_RADIUS = 5.0          # Larger acceptance radius
CRUISE_SPEED = 1.5       # Conservative marine speeds
```

This comprehensive documentation provides complete coverage of the ArduPilot Rover module architecture, configuration, and operation. The module represents a sophisticated ground vehicle autopilot system capable of supporting diverse applications from simple rovers to advanced sailboat navigation, all built on the robust ArduPilot platform foundation.

**Source References:**
- `Rover/Rover.h` - Main vehicle class definition and system architecture
- `Rover/mode.h` - Complete mode class hierarchy and navigation interfaces  
- `Rover/Parameters.h` - Configuration parameter definitions and ranges
- `Rover/defines.h` - System constants, enums, and failsafe definitions
- `Rover/sailboat.h` - Sailboat-specific navigation and control algorithms
- ArduPilot Technical Specification Sections 1.2, 2.1, 4.1, 5.1, 6.1 - Cross-referenced architecture and implementation documentation