# ArduSub Underwater Operations Guide

## Overview

ArduSub is the submarine variant of the ArduPilot autopilot system, specifically designed for underwater remotely operated vehicles (ROVs) and autonomous underwater vehicles (AUVs). This comprehensive guide covers submarine-specific operational procedures, environmental considerations, and safety protocols unique to underwater operations.

**Source:** Analysis of ArduSub implementation files including `Sub.h`, `Sub.cpp`, `surface_bottom_detector.cpp`, `sensors.cpp`, `joystick.cpp`, and `inertia.cpp`

## Architecture Overview

ArduSub extends the core ArduPilot architecture with submarine-specific capabilities:

```mermaid
graph TB
    subgraph "ArduSub Core Systems"
        A[Sub Class - Main Controller]
        B[AP_Motors6DOF - 6-Axis Control]
        C[Surface/Bottom Detector]
        D[Leak Detection System]
        E[Pressure Monitoring]
        F[Joystick Integration]
    end
    
    subgraph "Underwater-Specific Sensors"
        G[Water Pressure Sensor]
        H[Leak Detectors]
        I[Internal Pressure Monitor]
        J[Downward Rangefinder]
    end
    
    subgraph "Control Systems"
        K[6DOF Attitude Control]
        L[Depth Control]
        M[Buoyancy Management]
        N[Emergency Surfacing]
    end
    
    A --> B
    A --> C
    A --> D
    A --> E
    A --> F
    
    G --> C
    H --> D
    I --> E
    J --> C
    
    B --> K
    A --> L
    A --> M
    A --> N
```

## 6-Degree-of-Freedom Control System

### Overview

Unlike aerial or terrestrial vehicles, submarines operate with full 6-degree-of-freedom (6DOF) movement capabilities, allowing independent control of all six axes of motion:

**Rotational Axes:**
- **Roll**: Rotation around the longitudinal (front-to-back) axis
- **Pitch**: Rotation around the lateral (side-to-side) axis  
- **Yaw**: Rotation around the vertical axis

**Translational Axes:**
- **Surge**: Forward/backward linear movement
- **Sway**: Left/right lateral movement
- **Heave**: Up/down vertical movement

### Motor Configuration

ArduSub utilizes the `AP_Motors6DOF` class to manage thruster control:

```cpp
// Source: ArduSub/Sub.h:275
AP_Motors6DOF motors;
```

**Key Features:**
- **Independent Thruster Control**: Each thruster can be controlled independently for precise maneuvering
- **Motor Mixing**: Converts pilot input or autopilot commands into individual thruster outputs
- **Thrust Vectoring**: Supports various thruster configurations including vectored thrusters
- **Motor Limit Detection**: Monitors thrust limits to detect surface/bottom contact

### Control Modes

ArduSub supports multiple control paradigms:

#### Attitude Mode (roll_pitch_flag = true)
- Direct control of roll and pitch angles
- Used for precision operations requiring specific vehicle orientation
- Forward/lateral movement controlled separately

#### Maneuver Mode (roll_pitch_flag = false) 
- Direct control of forward/lateral translation
- Vehicle maintains level attitude automatically
- Preferred mode for general ROV operations

```cpp
// Source: ArduSub/joystick.cpp:91-130
// attitude mode:
if (roll_pitch_flag == 1) {
    // adjust roll/pitch trim with joystick input instead of forward/lateral
    pitchTrim = -x * rpyScale;
    rollTrim  =  y * rpyScale;
}

// maneuver mode:
if (roll_pitch_flag == 0) {
    // adjust forward and lateral with joystick input instead of roll and pitch
    RC_Channels::set_override(4, constrain_int16((xTot)*rpyScale+rpyCenter,1100,1900), tnow); // forward for ROV
    RC_Channels::set_override(5, constrain_int16((yTot)*rpyScale+rpyCenter,1100,1900), tnow); // lateral for ROV
}
```

## Surface and Bottom Detection Systems

### Algorithm Architecture

ArduSub implements sophisticated surface and bottom detection algorithms with debouncing logic to prevent rapid state changes that could affect vehicle stability.

**Source Implementation:** `ArduSub/surface_bottom_detector.cpp`

### Detection Methods

#### Method 1: External Pressure Sensor (Preferred)
When a water pressure sensor is available (`ap.depth_sensor_present` is true):

```cpp
// Source: ArduSub/surface_bottom_detector.cpp:27-48
if (ap.depth_sensor_present && sensor_health.depth) {
    current_depth = barometer.get_altitude(); // cm
    
    // Surface detection with hysteresis
    if (ap.at_surface) {
        set_surfaced(current_depth > g.surface_depth*0.01 - 0.05); // 5cm buffer
    } else {
        set_surfaced(current_depth > g.surface_depth*0.01);
    }
    
    // Bottom detection using motor limits and velocity
    if (motors.limit.throttle_lower && vel_stationary) {
        if (bottom_detector_count < ((float)BOTTOM_DETECTOR_TRIGGER_SEC)*MAIN_LOOP_RATE) {
            bottom_detector_count++;
        } else {
            set_bottomed(true);
        }
    }
}
```

**Surface Detection Logic:**
- Uses absolute depth measurement from external pressure sensor
- Implements 5cm hysteresis buffer to prevent oscillation
- Configurable surface depth threshold via `g.surface_depth` parameter

**Bottom Detection Logic:**
- Requires motor thrust at lower limit (`motors.limit.throttle_lower`)
- Requires vertical velocity near zero (`vel_stationary`)
- Uses counter-based debouncing with configurable trigger time

#### Method 2: Motor Limit Detection (Fallback)
When no external pressure sensor is available:

```cpp
// Source: ArduSub/surface_bottom_detector.cpp:51-77
else if (vel_stationary) {
    if (motors.limit.throttle_upper) {
        // Surface detection - thrust limit reached trying to surface
        if (surface_detector_count < ((float)SURFACE_DETECTOR_TRIGGER_SEC)*MAIN_LOOP_RATE) {
            surface_detector_count++;
        } else {
            set_surfaced(true);
        }
    } else if (motors.limit.throttle_lower) {
        // Bottom detection - thrust limit reached trying to descend
        if (bottom_detector_count < ((float)BOTTOM_DETECTOR_TRIGGER_SEC)*MAIN_LOOP_RATE) {
            bottom_detector_count++;
        } else {
            set_bottomed(true);
        }
    }
}
```

### Debouncing and State Management

#### Velocity Stabilization Check
```cpp
// Source: ArduSub/surface_bottom_detector.cpp:21-25
Vector3f velocity;
UNUSED_RESULT(ahrs.get_velocity_NED(velocity));

// check that we are not moving up or down
bool vel_stationary = velocity.z > -0.05 && velocity.z < 0.05;
```

Detection only occurs when vertical velocity is within ±5cm/s to ensure the vehicle has settled.

#### State Change Logging
```cpp
// Source: ArduSub/surface_bottom_detector.cpp:92-96, 110-114
if (ap.at_surface) {
    LOGGER_WRITE_EVENT(LogEvent::SURFACED);
} else {
    LOGGER_WRITE_EVENT(LogEvent::NOT_SURFACED);
}

if (ap.at_bottom) {
    LOGGER_WRITE_EVENT(LogEvent::BOTTOMED);
} else {
    LOGGER_WRITE_EVENT(LogEvent::NOT_BOTTOMED);
}
```

All surface and bottom detection events are logged for post-mission analysis.

## Underwater Sensor Integration

### Water Pressure Sensors

ArduSub uses external barometric pressure sensors calibrated for underwater depth measurement.

**Source Implementation:** `ArduSub/sensors.cpp:4-16`

```cpp
void Sub::read_barometer()
{
    barometer.update();
    // If we are reading a positive altitude, the sensor needs calibration
    // Even a few meters above the water we should have no significant depth reading
    if(barometer.get_altitude() > 0) {
        barometer.update_calibration();
    }

    if (ap.depth_sensor_present) {
        sensor_health.depth = barometer.healthy(depth_sensor_idx);
    }
}
```

**Key Features:**
- **Automatic Calibration**: Sensors self-calibrate when detecting positive altitude
- **Health Monitoring**: Continuous sensor health assessment
- **Reference Frame**: Depth measurements referenced from water surface
- **Sensor Index**: Support for multiple pressure sensors with configurable primary sensor

### Leak Detection System

ArduSub implements comprehensive leak detection with multiple monitoring points and configurable response actions.

**Source Implementation:** `ArduSub/Sub.h:154, 244`

```cpp
AP_LeakDetector leak_detector;

// Failsafe structure includes leak detection
struct {
    uint8_t leak                 : 1; // true if leak recently detected
    uint8_t internal_pressure    : 1; // true if internal pressure is over threshold
    uint8_t internal_temperature : 1; // true if temperature is over threshold
} failsafe;
```

#### Leak Detection Features

**Multi-Point Monitoring:**
- External leak detectors at critical vehicle locations
- Internal pressure monitoring for sealed compartments
- Temperature monitoring for thermal protection

**Failsafe Integration:**
- Leak detection triggers failsafe actions (warn, surface, disarm)
- Configurable response based on leak severity
- Integration with emergency surfacing procedures

#### Leak Detection Parameters

| Parameter | Purpose | Default Range |
|-----------|---------|---------------|
| `LEAK_FAILSAFE` | Failsafe action on leak detection | 0=None, 1=Warn, 2=Surface |
| `LEAK_LOGIC` | Detection logic (normally closed/open) | 0=NC, 1=NO |
| `LEAK_PIN` | Hardware pin assignment | Platform specific |

### Rangefinder Integration

Downward-facing rangefinders provide bottom-relative navigation capability.

**Source Implementation:** `ArduSub/sensors.cpp:18-78`

```cpp
void Sub::init_rangefinder()
{
    rangefinder.set_log_rfnd_bit(MASK_LOG_CTUN);
    rangefinder.init(ROTATION_PITCH_270);  // Downward facing
    rangefinder_state.alt_filt.set_cutoff_frequency(RANGEFINDER_WPNAV_FILT_HZ);
    rangefinder_state.enabled = rangefinder.has_orientation(ROTATION_PITCH_270);
}
```

**Features:**
- **Tilt Compensation**: Automatic correction for vehicle attitude
- **Terrain Following**: Integration with waypoint navigation for bottom-relative missions
- **Health Monitoring**: Signal quality assessment and timeout protection
- **Filtering**: Low-pass filtering for stable measurements in turbulent conditions

```cpp
// Tilt compensation algorithm
#if RANGEFINDER_TILT_CORRECTION
temp_alt_m = temp_alt_m * MAX(0.707f, ahrs.get_rotation_body_to_ned().c.z);
#endif
```

## ROV Joystick Control Integration

### Joystick Architecture

ArduSub provides comprehensive joystick integration optimized for ROV operations with support for complex button functions and multi-axis control.

**Source Implementation:** `ArduSub/joystick.cpp`

### Control Mapping

#### Primary Control Axes
```cpp
// Source: ArduSub/Sub.h:141-146
RC_Channel *channel_roll;     // Roll attitude control
RC_Channel *channel_pitch;    // Pitch attitude control  
RC_Channel *channel_throttle; // Vertical thrust (heave)
RC_Channel *channel_yaw;      // Yaw rotation
RC_Channel *channel_forward;  // Forward thrust (surge)
RC_Channel *channel_lateral;  // Lateral thrust (sway)
```

#### Input Scaling and Gain Control
```cpp
// Source: ArduSub/joystick.cpp:58-61
float rpyScale = 0.4*gain; // Scale -1000-1000 to -400-400 with gain
float throttleScale = 0.8*gain*g.throttle_gain; // Scale 0-1000 to 0-800 times gain
int16_t rpyCenter = 1500;
int16_t throttleBase = 1500-500*throttleScale;
```

### Button Function System

ArduSub supports 32 programmable button functions through the `JSButton` system:

#### Flight Mode Control
- `k_mode_manual` - Direct thruster control
- `k_mode_stabilize` - Attitude stabilization
- `k_mode_depth_hold` - Depth holding with manual horizontal control
- `k_mode_auto` - Autonomous mission execution
- `k_mode_guided` - External guidance control
- `k_mode_poshold` - Position and depth holding
- `k_mode_surftrak` - Bottom-relative altitude control

#### Camera and Lighting Control
```cpp
// Source: ArduSub/joystick.cpp:196-280
case JSButton::button_function_t::k_mount_tilt_up:
    cam_tilt = 1900;
    break;
case JSButton::button_function_t::k_lights1_cycle:
    // Cycling light control with configurable steps
    uint16_t step = 1000.0 / g.lights_steps;
    lights1 = constrain_float(lights1 + step, 0.0, 1000.0);
    SRV_Channels::set_output_scaled(SRV_Channel::k_lights1, lights1);
    break;
```

#### Advanced Features
- **Shift Button Support**: Modifier key functionality for expanded button mapping
- **Input Hold Protection**: Prevents unintended movement during mode changes
- **Trim Controls**: Fine adjustment of control neutral positions
- **Gain Adjustment**: Real-time sensitivity modification

### Input Hold System

The input hold system prevents dangerous vehicle movement during operational transitions:

```cpp
// Source: ArduSub/joystick.cpp:103-113
if (!controls_reset_since_input_hold) {
    zTot = zTrim + 500; // 500 is neutral for throttle
    yTot = yTrim;
    xTot = xTrim;
    // if all 3 axes return to neutral, than we're ready to accept input again
    controls_reset_since_input_hold = (abs(z - 500) < 50) && (abs(y) < 50) && (abs(x) < 50);
} else {
    zTot = z + zTrim;
    yTot = y + yTrim;
    xTot = x + xTrim;
}
```

**Safety Features:**
- Requires operator to return controls to neutral before accepting input
- Prevents sudden movements during arming/disarming
- Configurable deadband for neutral position detection

## Underwater-Specific Flight Modes

### Manual Mode
- **Purpose**: Direct thruster control without any stabilization
- **Use Case**: Precision operations requiring maximum pilot control
- **Characteristics**: No automated corrections, full pilot authority

### Stabilize Mode  
- **Purpose**: Attitude stabilization with manual depth control
- **Use Case**: General ROV operations with stable platform
- **Characteristics**: Automatic roll/pitch leveling, manual thrust control

### Depth Hold (Alt Hold) Mode
- **Purpose**: Automatic depth maintenance with manual horizontal control
- **Use Case**: Operations requiring consistent depth
- **Characteristics**: PID depth control, manual surge/sway control

### Position Hold Mode
- **Purpose**: Automatic position and depth maintenance
- **Use Case**: Stationary operations or as a safe hover mode
- **Characteristics**: Full position stabilization using GPS or optical positioning

### Surface Tracking (Surftrak) Mode
- **Purpose**: Maintains constant altitude above seafloor using rangefinder
- **Use Case**: Bottom inspection and terrain following
- **Characteristics**: Bottom-relative altitude control

**Source Reference:** ArduSub flight mode implementations in mode-specific files

### Auto Mode
- **Purpose**: Autonomous execution of predefined mission waypoints
- **Use Case**: Survey missions and programmed operations
- **Characteristics**: Full autonomous navigation with failsafe monitoring

## Underwater Environmental Considerations

### Buoyancy Management

Underwater vehicles face unique buoyancy challenges that affect control algorithms:

#### Neutral Buoyancy Importance
- **Target**: Achieve near-neutral buoyancy for energy efficiency
- **Impact**: Reduces vertical thrust requirements and extends mission duration
- **Tuning**: Ballast adjustment affects control responsiveness

#### Density Variations
- **Salinity Changes**: Affects buoyancy as vehicle moves between water types
- **Temperature Layers**: Thermal layers cause buoyancy shifts
- **Depth Effects**: Water compression affects vehicle buoyancy at depth

### Current and Flow Effects

#### Current Compensation
```cpp
// Source: ArduSub/inertia.cpp:21-25
// get velocity, altitude is always absolute frame, referenced from
// water's surface
climb_rate = inertial_nav.get_velocity_z_up_cms();
```

**Navigation Considerations:**
- Water current affects dead reckoning accuracy
- GPS unavailable underwater - reliance on inertial navigation
- Current compensation through ground speed vs water speed differentiation

#### Operational Limitations
- **Visibility**: Reduced in turbid water affects optical sensors
- **Communication**: Limited to tethered systems or acoustic modems
- **Power**: Battery performance affected by temperature and pressure

### Pressure Environment Effects

#### Depth Limitations
- **Structural**: Vehicle pressure rating determines maximum depth
- **Sensor Performance**: Some sensors degrade with pressure
- **Sealing**: Critical importance of watertight integrity

#### Pressure Compensation
- **Internal Pressure**: Monitor sealed compartments for leaks
- **Sensor Calibration**: Account for pressure effects on measurements
- **Depth Sensors**: Require periodic calibration for accuracy

## Safety Procedures and Emergency Operations

### Emergency Surfacing Procedures

ArduSub implements multiple emergency surfacing mechanisms for critical situations:

#### Automatic Emergency Surfacing
Triggered by critical failsafe conditions:
- Leak detection above threshold
- Internal pressure exceeding limits
- Battery critical voltage
- Loss of communication with safety pilot

```cpp
// Source: ArduSub/Sub.h:598-603
enum Failsafe_Action {
    Failsafe_Action_None    = 0,
    Failsafe_Action_Warn    = 1,
    Failsafe_Action_Disarm  = 2,
    Failsafe_Action_Surface = 3
};
```

#### Manual Emergency Procedures
1. **Emergency Ascent Button**: Dedicated joystick button for immediate surface command
2. **Mode Switch**: Manual switch to Surface mode for controlled ascent  
3. **Disarm**: Emergency motor shutdown if vehicle control is lost

### Depth Limit Management

#### Maximum Depth Enforcement
- **Software Limits**: Configurable depth ceiling prevents over-depth
- **Geofence Integration**: 3D boundaries including depth constraints
- **Pressure Monitoring**: Hardware protection against structural limits

#### Ascent Rate Limiting
- **Safety Stops**: Configurable decompression stops for deep operations
- **Rate Control**: Maximum ascent rate limiting to prevent rapid pressure changes
- **Buoyancy Compensation**: Gradual ballast adjustment during ascent

### Leak Response Protocols

#### Detection Stages
1. **Early Warning**: Minor leak detection with continued operation
2. **Active Leak**: Immediate surface command with mission abort
3. **Critical Leak**: Emergency blow ballast and emergency ascent

#### Response Actions
```cpp
// Source: ArduSub/Sub.h:244, 568
uint8_t leak : 1; // true if leak recently detected

void failsafe_leak_check();
```

**Automated Response:**
- Surface mode activation
- Mission abort with return to launch
- Ballast tank emergency blow (if equipped)
- Alert transmission to surface control

### Communication Loss Procedures

#### Failsafe Hierarchy
1. **Continue Mission**: Complete current mission segment
2. **Return to Launch**: Navigate to predetermined recovery point
3. **Surface and Wait**: Emergency surface with position hold
4. **Emergency Ascent**: Immediate ascent if all else fails

#### Tether Management (ROV Operations)
- **Tether Tension Monitoring**: Prevent over-stress on communication cable
- **Auto-Return**: Automatic return on tether limit reached
- **Manual Recovery**: Pilot-controlled recovery procedures

## Parameter Configuration for Underwater Operations

### Core Underwater Parameters

#### Surface Detection Parameters
| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| `SURFACE_DEPTH` | Depth threshold for surface detection (cm) | -20 | -100 to 0 |
| `SURFACE_DETECTOR_TRIGGER_SEC` | Time to confirm surface contact | 1.0 | 0.1 to 10.0 |
| `BOTTOM_DETECTOR_TRIGGER_SEC` | Time to confirm bottom contact | 1.0 | 0.1 to 10.0 |

#### Pressure and Leak Parameters  
| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| `BARO_EXT_CNT` | External barometer count | 0 | 0 to 2 |
| `LEAK_FAILSAFE` | Leak detection failsafe action | 1 | 0 to 3 |
| `LEAK_LOGIC` | Leak detector logic (NC/NO) | 0 | 0 to 1 |

#### Joystick and Control Parameters
| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|  
| `JS_GAIN_DEFAULT` | Default joystick sensitivity | 0.8 | 0.1 to 1.0 |
| `JS_GAIN_MAX` | Maximum joystick gain | 1.0 | 0.1 to 1.0 |
| `JS_GAIN_MIN` | Minimum joystick gain | 0.4 | 0.1 to 1.0 |
| `JS_LIGHTS_STEPS` | Light control step count | 8 | 2 to 16 |

### Motor and Control Parameters

#### 6DOF Motor Configuration
| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| `MOT_1_DIRECTION` | Motor 1 direction | 1 | -1 to 1 |
| `MOT_FWD_ADD` | Forward motor addition factor | 0.0 | -2.0 to 2.0 |
| `MOT_LAT_ADD` | Lateral motor addition factor | 0.0 | -2.0 to 2.0 |
| `MOT_THST_EXPO` | Thrust curve exponential factor | 0.5 | 0.0 to 1.0 |

#### Attitude Control Parameters
| Parameter | Description | Default | Range |  
|-----------|-------------|---------|-------|
| `ATC_RAT_RLL_P` | Roll rate controller P gain | 0.135 | 0.01 to 0.5 |
| `ATC_RAT_PIT_P` | Pitch rate controller P gain | 0.135 | 0.01 to 0.5 |
| `ATC_RAT_YAW_P` | Yaw rate controller P gain | 0.18 | 0.01 to 0.5 |

### Navigation and Positioning Parameters

#### Position Control Parameters
| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| `PSC_POSXY_P` | Horizontal position controller P gain | 1.0 | 0.5 to 2.0 |
| `PSC_POSZ_P` | Vertical position controller P gain | 1.0 | 0.5 to 2.0 |
| `PSC_VELXY_P` | Horizontal velocity controller P gain | 2.0 | 1.0 to 8.0 |
| `PSC_VELZ_P` | Vertical velocity controller P gain | 5.0 | 1.0 to 8.0 |

#### Rangefinder Parameters
| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| `RNGFND1_TYPE` | Rangefinder type | 0 | 0 to 25 |
| `RNGFND1_ORIENT` | Rangefinder orientation | 25 | 0 to 39 |
| `RNGFND1_MAX_CM` | Maximum rangefinder distance | 1000 | 5 to 10000 |
| `RNGFND1_MIN_CM` | Minimum rangefinder distance | 20 | 1 to 200 |

## Mission Planning and Autonomous Operations

### Underwater Mission Considerations

#### Waypoint Planning
- **3D Navigation**: Full XYZ coordinate specification required
- **Depth References**: Choose between absolute depth or bottom-relative
- **Current Compensation**: Account for water current in mission timing
- **Safety Margins**: Adequate clearance from seafloor and obstacles

#### Mission Commands
ArduSub supports standard ArduPilot mission commands with underwater-specific adaptations:

| Command | Underwater Application | Special Considerations |
|---------|----------------------|----------------------|
| `WAYPOINT` | 3D navigation point | Include depth coordinate |
| `LOITER_UNLIMITED` | Station keeping | Uses position hold mode |
| `RETURN_TO_LAUNCH` | Emergency surface | Automatic ascent to surface |
| `LAND` | Bottom landing | Controlled descent to seafloor |
| `DO_SET_SERVO` | Actuator control | Manipulator/sampling operations |

### Bottom-Relative Missions

Using rangefinder for terrain-following missions:

#### Surftrak Mode Integration
- **Constant Altitude**: Maintain fixed height above seafloor
- **Terrain Following**: Navigate while following bottom contours
- **Obstacle Avoidance**: Automatic altitude adjustment over obstacles

#### Mission Planning Guidelines
1. **Survey Altitude**: Typical 2-5 meters above bottom for imaging
2. **Ascent/Descent Rates**: Gradual altitude changes for stability
3. **Recovery Points**: Designated areas for mission abort scenarios

### Autonomous Safety Features

#### Geofencing
- **3D Boundaries**: Include depth limits in geofence definition
- **Recovery Actions**: Surface, RTL, or position hold on boundary breach
- **Dynamic Adjustment**: Real-time fence modification based on conditions

#### Failsafe Integration
- **Mission Abort**: Automatic return to surface on critical failures
- **Communication Loss**: Continue mission or surface based on configuration
- **Low Battery**: Graduated response from warning to emergency surface

## Maintenance and Troubleshooting

### Pre-Dive Checklist

#### System Checks
1. **Pressure Test**: Verify all seals and pressure boundaries
2. **Leak Test**: Check all leak detection systems functionality
3. **Sensor Calibration**: Calibrate depth sensors and compass
4. **Motor Test**: Verify all thrusters respond correctly
5. **Communication Test**: Confirm tether or wireless communication
6. **Battery Check**: Verify battery capacity and connection integrity
7. **Ballast Verification**: Confirm proper trim and buoyancy

#### Software Checks
1. **Parameter Verification**: Confirm all parameters are set correctly
2. **Mission Upload**: Verify waypoints and mission commands
3. **Failsafe Testing**: Test emergency procedures and responses
4. **Log Initialization**: Ensure logging system is ready

### Common Issues and Solutions

#### Surface Detection Problems
**Symptom**: Vehicle doesn't detect surface properly
**Causes**: 
- Incorrect surface depth parameter
- Pressure sensor calibration issues
- Sensor mounting problems

**Solutions**:
- Recalibrate pressure sensor at surface
- Verify `SURFACE_DEPTH` parameter setting
- Check sensor health status in logs

#### Bottom Detection Issues
**Symptom**: Vehicle doesn't detect seafloor contact
**Causes**:
- Insufficient motor thrust limits
- Velocity not settling to zero
- Soft bottom material

**Solutions**:
- Increase debounce time (`BOTTOM_DETECTOR_TRIGGER_SEC`)
- Check motor limit detection in logs
- Verify velocity estimates are stable

#### Joystick Control Problems
**Symptom**: Erratic or unresponsive joystick control
**Causes**:
- Input hold system engaged
- Incorrect gain settings
- Button mapping conflicts

**Solutions**:
- Reset joystick to neutral position
- Adjust gain parameters (`JS_GAIN_*`)
- Verify button function assignments

### Log Analysis for Underwater Operations

#### Key Log Messages
- **SURF**: Surface detection events
- **BOTT**: Bottom detection events  
- **LEAK**: Leak detection alerts
- **PRES**: Pressure sensor readings
- **BARO**: Barometric pressure/depth data
- **RCOU**: Motor output verification

#### Diagnostic Procedures
1. **Depth Control Analysis**: Check BARO messages for depth stability
2. **Motor Performance**: Verify RCOU outputs match commanded values
3. **Navigation Accuracy**: Compare GPS and inertial navigation when surfaced
4. **Sensor Health**: Monitor sensor status flags in STAT messages

### Performance Optimization

#### Control Tuning for Underwater Operations
- **Heavier Damping**: Underwater operations benefit from higher damping
- **Slower Response**: Reduce aggressiveness for smoother operations  
- **Buoyancy Compensation**: Account for variable buoyancy in control gains

#### Power Management
- **Thruster Efficiency**: Optimize motor parameters for underwater operation
- **Light Management**: Balance illumination needs with power consumption
- **Mission Planning**: Optimize routes for minimum power consumption

## Conclusion

ArduSub provides a comprehensive platform for underwater vehicle operations with sophisticated environmental adaptation, safety systems, and operational flexibility. The 6-degree-of-freedom control system, combined with underwater-specific sensors and failsafe mechanisms, enables safe and effective ROV and AUV operations.

Key strengths of the ArduSub implementation include:

- **Robust Environmental Adaptation**: Purpose-built for underwater physics and challenges
- **Comprehensive Safety Systems**: Multi-layer protection with emergency recovery procedures  
- **Flexible Control Options**: Support for manual ROV operations and autonomous missions
- **Advanced Sensor Integration**: Specialized sensors for underwater navigation and safety
- **Proven Architecture**: Built on the mature ArduPilot platform with extensive field testing

Successful underwater operations require careful attention to the unique aspects of the aquatic environment, proper parameter configuration, and adherence to safety procedures. This documentation provides the foundation for safe and effective ArduSub operations across the full spectrum of underwater vehicle applications.

---

**Source References:**
- `ArduSub/Sub.h` - Main submarine class definition and system architecture
- `ArduSub/Sub.cpp` - Core implementation and task scheduling
- `ArduSub/surface_bottom_detector.cpp` - Surface/bottom detection algorithms
- `ArduSub/sensors.cpp` - Underwater sensor integration and calibration
- `ArduSub/joystick.cpp` - ROV joystick control and button mapping
- `ArduSub/inertia.cpp` - Underwater inertial navigation adaptation

For additional technical details, refer to the complete ArduSub source code and the broader ArduPilot documentation ecosystem.