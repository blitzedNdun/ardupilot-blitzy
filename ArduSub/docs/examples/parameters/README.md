# ArduSub Parameter Configuration Examples

## Overview

This guide provides comprehensive examples and documentation for configuring ArduSub parameters across different operational scenarios. ArduSub's parameter system enables precise control over underwater vehicle behavior, safety systems, and operational characteristics through over 200 configurable parameters.

**⚠️ SAFETY WARNING**: Parameter modifications can significantly impact vehicle safety and performance. Always test parameter changes in controlled environments before operational use. Improper configuration may result in vehicle loss, damage to equipment, or unsafe operation.

## Architecture

ArduSub parameters are organized into several key categories following the hierarchical structure defined in `ArduSub/Parameters.cpp` and `ArduSub/Parameters.h`:

```mermaid
graph TB
    subgraph "ArduSub Parameter Architecture"
        A[Vehicle Configuration] --> B[Safety & Failsafe Systems]
        A --> C[Control & Navigation]
        A --> D[Hardware Interface]
        A --> E[User Interface]
        
        B --> B1[Leak Detection<br/>FS_LEAK_ENABLE]
        B --> B2[GCS Communication<br/>FS_GCS_ENABLE]
        B --> B3[Internal Pressure<br/>FS_PRESS_ENABLE]
        B --> B4[Temperature Monitoring<br/>FS_TEMP_ENABLE]
        
        C --> C1[Flight Modes<br/>FLTMODE1-6]
        C --> C2[Pilot Control<br/>PILOT_SPEED_*]
        C --> C3[Navigation<br/>WP_YAW_BEHAVIOR]
        
        D --> D1[Frame Configuration<br/>FRAME_CONFIG]
        D --> D2[Motor Control<br/>MOT_PWM_*]
        D --> D3[Sensor Interface<br/>BARO, GPS, INS]
        
        E --> E1[Joystick Control<br/>JS_GAIN_*]
        E --> E2[Button Mapping<br/>BTN0_-BTN31_]
        E --> E3[LED Control<br/>JS_LIGHTS_STEPS]
    end
```

## Key Parameter Categories

### 1. Vehicle Configuration Parameters

#### Frame Configuration (FRAME_CONFIG)
**Purpose**: Defines the physical configuration and motor layout of the underwater vehicle.

```cpp
// Source: ArduSub/Parameters.cpp:352-356
// @Param: FRAME_CONFIG
// @DisplayName: Frame configuration
// @Description: Set this parameter according to your vehicle/motor configuration
// @Values: 0:BlueROV1, 1:Vectored, 2:Vectored_6DOF, 3:Vectored_6DOF_90, 4:SimpleROV-3, 5:SimpleROV-4, 6:SimpleROV-5, 7:Custom
GSCALAR(frame_configuration, "FRAME_CONFIG", AP_Motors6DOF::SUB_FRAME_VECTORED),
```

**Configuration Examples:**

| Frame Type | FRAME_CONFIG Value | Description | Recommended Use |
|------------|-------------------|-------------|-----------------|
| **BlueROV1** | 0 | Legacy BlueROV1 configuration | Educational, basic operations |
| **Vectored** | 1 | Standard 6-thruster vectored frame | General purpose ROV operations |
| **Vectored_6DOF** | 2 | Full 6-degree-of-freedom control | Precision inspection, research |
| **Vectored_6DOF_90** | 3 | 6DOF with 90° thruster orientation | Specialized industrial applications |
| **Custom** | 7 | User-defined motor mixing | Advanced custom configurations |

#### Surface Depth Reference (SURFACE_DEPTH)
**Purpose**: Establishes the depth sensor reading that indicates the vehicle is at the surface.

```cpp
// Source: ArduSub/Parameters.cpp:27-33
// @Param: SURFACE_DEPTH
// @Description: The depth the external pressure sensor will read when the vehicle is considered at the surface (in centimeters)
// @Units: cm
// @Range: -100 0
GSCALAR(surface_depth, "SURFACE_DEPTH", SURFACE_DEPTH_DEFAULT),
```

**Configuration Guidelines:**
- **Default Value**: -10.0 cm (configured in `config.h:19`)
- **Typical Range**: -20 to 0 cm
- **Calibration Process**: Place vehicle at water surface and record pressure sensor reading
- **Safety Consideration**: Incorrect surface depth affects all depth-based operations

### 2. Safety and Failsafe Systems

#### Ground Control Station Failsafe (FS_GCS_ENABLE)
**Purpose**: Defines automated response when communication with ground control station is lost.

```cpp
// Source: ArduSub/Parameters.cpp:64-68
// @Param: FS_GCS_ENABLE
// @DisplayName: Ground Station Failsafe Enable
// @Description: Controls what action to take when GCS heartbeat is lost.
// @Values: 0:Disabled,1:Warn only,2:Disarm,3:Enter depth hold mode,4:Enter surface mode
GSCALAR(failsafe_gcs, "FS_GCS_ENABLE", FS_GCS_DISARM),
```

**Configuration Examples:**

| Scenario | FS_GCS_ENABLE | FS_GCS_TIMEOUT | Rationale |
|----------|---------------|----------------|-----------|
| **Training Operations** | 1 (Warn only) | 10.0 seconds | Allow operator intervention |
| **Shallow Water Work** | 3 (Depth hold) | 5.0 seconds | Maintain position for recovery |
| **Deep Water Operations** | 4 (Surface mode) | 3.0 seconds | Emergency ascent to surface |
| **Competition/Demo** | 2 (Disarm) | 15.0 seconds | Immediate stop for safety |

#### Leak Detection Failsafe (FS_LEAK_ENABLE)
**Purpose**: Automated response to water ingress detection.

```cpp
// Source: ArduSub/Parameters.cpp:78-83
// @Param: FS_LEAK_ENABLE
// @DisplayName: Leak Failsafe Enable
// @Description: Controls what action to take if a leak is detected.
// @Values: 0:Disabled,1:Warn only,2:Enter surface mode
GSCALAR(failsafe_leak, "FS_LEAK_ENABLE", FS_LEAK_WARN_ONLY),
```

**⚠️ CRITICAL SAFETY**: Leak detection is essential for vehicle protection. Configure leak sensors properly and test failsafe response regularly.

**Best Practice Configuration:**
```
FS_LEAK_ENABLE = 2    # Immediate surface ascent
LEAK1_PIN = 27        # Hardware pin for leak sensor
```

#### Environmental Monitoring Failsafes

**Internal Pressure Monitoring:**
```cpp
// Source: ArduSub/Parameters.cpp:86-91, 167-172
// Controls internal pressure monitoring for electronics enclosure integrity
FS_PRESS_ENABLE = 0/1     # Enable pressure monitoring
FS_PRESS_MAX = 2000       # Maximum pressure threshold (Pa)
```

**Internal Temperature Monitoring:**
```cpp
// Source: ArduSub/Parameters.cpp:93-98, 174-179
// Protects electronics from overheating
FS_TEMP_ENABLE = 0/1      # Enable temperature monitoring  
FS_TEMP_MAX = 62          # Maximum temperature threshold (°C)
```

### 3. Flight Mode Configuration

#### Flight Mode Assignment (FLTMODE1-6)
**Purpose**: Maps RC channel positions to specific flight modes for operational control.

```cpp
// Source: ArduSub/Parameters.cpp:116-151
// Flight mode definitions with PWM ranges
// @Values: 0:Stabilize,1:Acro,2:AltHold,3:Auto,4:Guided,7:Circle,9:Surface,16:PosHold,19:Manual,20:Motor Detect,21:SurfTrak
```

**Standard Configuration Example:**
```
FLTMODE1 = 19    # Manual mode (PWM ≤ 1230)
FLTMODE2 = 19    # Manual mode (1230 < PWM ≤ 1360)  
FLTMODE3 = 0     # Stabilize mode (1360 < PWM ≤ 1490)
FLTMODE4 = 0     # Stabilize mode (1490 < PWM ≤ 1620)
FLTMODE5 = 9     # Surface mode (1620 < PWM ≤ 1749)
FLTMODE6 = 9     # Surface mode (PWM ≥ 1750)
FLTMODE_CH = 5   # Use channel 5 for mode switching
```

**Mission-Specific Configurations:**

| Mission Type | Mode 1-2 | Mode 3-4 | Mode 5-6 | Purpose |
|-------------|----------|----------|----------|---------|
| **Survey Operations** | Manual | AltHold | Auto | Manual control → depth hold → autonomous survey |
| **Inspection Work** | Manual | Stabilize | PosHold | Manual → assisted → position lock |
| **Training/Demo** | Manual | Stabilize | Surface | Basic progression with emergency surface |
| **Competition** | Acro | Stabilize | Manual | Performance modes for different skill levels |

### 4. Control and Navigation Parameters

#### Pilot Control Limits
**Purpose**: Defines maximum velocities and accelerations for pilot-controlled operations.

```cpp
// Source: ArduSub/Parameters.cpp:225-250
// Pilot velocity and acceleration limits for safe operation
GSCALAR(pilot_speed_up,   "PILOT_SPEED_UP",   PILOT_VELZ_MAX),      // Default: 500 cm/s
GSCALAR(pilot_speed_dn,   "PILOT_SPEED_DN",   0),                   // Configurable descent speed
GSCALAR(pilot_speed,      "PILOT_SPEED",      PILOT_SPEED_DEFAULT), // Default: 200 cm/s horizontal
GSCALAR(pilot_accel_z,    "PILOT_ACCEL_Z",    PILOT_ACCEL_Z_DEFAULT), // Default: 100 cm/s/s
```

**Configuration Guidelines:**

| Operation Type | PILOT_SPEED_UP | PILOT_SPEED_DN | PILOT_SPEED | PILOT_ACCEL_Z |
|----------------|----------------|----------------|-------------|---------------|
| **Training** | 100 cm/s | 100 cm/s | 100 cm/s | 50 cm/s/s |
| **Survey Work** | 200 cm/s | 150 cm/s | 150 cm/s | 75 cm/s/s |
| **Inspection** | 150 cm/s | 100 cm/s | 100 cm/s | 50 cm/s/s |
| **Racing/Demo** | 500 cm/s | 300 cm/s | 300 cm/s | 150 cm/s/s |

#### Waypoint Navigation Behavior (WP_YAW_BEHAVIOR)
**Purpose**: Controls vehicle orientation during autonomous missions.

```cpp
// Source: ArduSub/Parameters.cpp:218-223
// @Param: WP_YAW_BEHAVIOR
// @Description: Determines how the autopilot controls the yaw during missions and RTL
// @Values: 0:Never change yaw, 1:Face next waypoint, 2:Face next waypoint except RTL, 3:Face along GPS course, 4:Correct crosstrack error
GSCALAR(wp_yaw_behavior, "WP_YAW_BEHAVIOR", WP_YAW_BEHAVIOR_DEFAULT),
```

**Application Examples:**
- **WP_YAW_BEHAVIOR = 0**: Fixed orientation surveys, camera pointing
- **WP_YAW_BEHAVIOR = 1**: Navigation efficiency, forward-facing operations  
- **WP_YAW_BEHAVIOR = 4**: Precision track following, pipeline inspection

### 5. Joystick and User Interface Parameters

#### Joystick Gain Control
**Purpose**: Configures pilot input sensitivity and control responsiveness.

```cpp
// Source: ArduSub/Parameters.cpp:308-333
// Joystick gain system for adaptive pilot control sensitivity
GSCALAR(gain_default, "JS_GAIN_DEFAULT", 0.5),    // Boot-up gain setting
GSCALAR(maxGain, "JS_GAIN_MAX", 1.0),             // Maximum sensitivity
GSCALAR(minGain, "JS_GAIN_MIN", 0.25),            // Maximum sensitivity reduction
GSCALAR(numGainSettings, "JS_GAIN_STEPS", 4),     // Number of gain steps
GSCALAR(throttle_gain, "JS_THR_GAIN", 1.0f),      // Throttle channel gain scalar
```

**Operational Configuration Examples:**

| Scenario | JS_GAIN_DEFAULT | JS_GAIN_MAX | JS_GAIN_MIN | JS_GAIN_STEPS |
|----------|----------------|-------------|-------------|---------------|
| **Precision Work** | 0.3 | 0.6 | 0.1 | 6 |
| **Training** | 0.4 | 0.7 | 0.2 | 5 |
| **General Operations** | 0.5 | 1.0 | 0.25 | 4 |
| **Expert/Racing** | 0.8 | 1.0 | 0.5 | 3 |

#### Button Mapping Configuration
**Purpose**: Assigns functions to joystick buttons for operational control.

ArduSub supports 32 configurable joystick buttons (BTN0_ through BTN31_) with extensive function mapping capabilities defined in `libraries/AP_JSButton/AP_JSButton.cpp`.

**Common Button Assignments:**

| Button | Primary Function | Alternative Function | Emergency Function |
|--------|------------------|---------------------|-------------------|
| **BTN0** | Arm/Disarm | Mode Switch | Emergency Stop |
| **BTN1** | Lights Toggle | Lights Brightness | Lights Off |
| **BTN2** | Camera Tilt | Gimbal Control | Camera Reset |
| **BTN3** | Gain Adjustment | Sensitivity Control | Default Gain |
| **BTN4** | Flight Mode | Quick Mode Switch | Emergency Surface |

### 6. Hardware Interface Parameters

#### Motor and ESC Configuration

```cpp
// Source: ArduSub/Parameters.cpp:486-493
// ESC update rate configuration for motor control
// @Param: RC_SPEED
// @Description: This is the speed in Hertz that your ESCs will receive updates
// @Units: Hz
// @Range: 50 490
GSCALAR(rc_speed, "RC_SPEED", RC_SPEED_DEFAULT), // Default: 200Hz from config.h:26
```

**ESC Configuration Guidelines:**
- **Standard ESCs**: RC_SPEED = 50-200 Hz
- **High-Performance ESCs**: RC_SPEED = 200-490 Hz
- **BlueRobotics ESCs**: RC_SPEED = 200 Hz (recommended)

#### Acro Mode Parameters
**Purpose**: Configures advanced manual control characteristics for expert pilots.

```cpp
// Source: ArduSub/Parameters.cpp:495-537
// Advanced pilot control parameters for acro flight mode
GSCALAR(acro_rp_p, "ACRO_RP_P", ACRO_RP_P),                    // Default: 4.5
GSCALAR(acro_yaw_p, "ACRO_YAW_P", ACRO_YAW_P),                 // Default: 3.375
GSCALAR(acro_balance_roll, "ACRO_BAL_ROLL", ACRO_BALANCE_ROLL), // Default: 1.0
GSCALAR(acro_balance_pitch, "ACRO_BAL_PITCH", ACRO_BALANCE_PITCH), // Default: 1.0
GSCALAR(acro_trainer, "ACRO_TRAINER", ACRO_TRAINER_LIMITED),    // Training mode
GSCALAR(acro_expo, "ACRO_EXPO", ACRO_EXPO_DEFAULT),             // Default: 0.3
```

## Parameter Configuration Examples by Use Case

### Example 1: Educational/Training Configuration
**Scenario**: University marine robotics course with novice operators.

```ini
# Basic safety-first configuration for educational use
FRAME_CONFIG = 1          # Standard vectored frame
SURFACE_DEPTH = -15.0     # Conservative surface detection

# Conservative failsafe settings
FS_GCS_ENABLE = 1         # Warn only for learning
FS_GCS_TIMEOUT = 15.0     # Extended timeout for student operations
FS_LEAK_ENABLE = 2        # Immediate surface on leak
FS_PRESS_ENABLE = 1       # Monitor internal pressure
FS_TEMP_ENABLE = 1        # Monitor temperature

# Reduced control authority
PILOT_SPEED_UP = 100      # Slow ascent rate
PILOT_SPEED_DN = 75       # Very slow descent
PILOT_SPEED = 75          # Limited horizontal speed
PILOT_ACCEL_Z = 50        # Gentle acceleration

# Simple joystick configuration
JS_GAIN_DEFAULT = 0.3     # Low sensitivity
JS_GAIN_MAX = 0.6         # Limited maximum
JS_GAIN_MIN = 0.1         # Very gentle minimum
JS_GAIN_STEPS = 6         # Fine adjustment steps

# Basic flight modes
FLTMODE1 = 19             # Manual
FLTMODE2 = 19             # Manual
FLTMODE3 = 0              # Stabilize
FLTMODE4 = 0              # Stabilize  
FLTMODE5 = 9              # Surface
FLTMODE6 = 9              # Surface
```

### Example 2: Scientific Survey Operations
**Scenario**: Marine research institute conducting benthic surveys.

```ini
# Research-optimized configuration
FRAME_CONFIG = 2          # Full 6DOF control for precision
SURFACE_DEPTH = -10.0     # Standard surface reference

# Mission-critical failsafes
FS_GCS_ENABLE = 3         # Depth hold on comm loss
FS_GCS_TIMEOUT = 5.0      # Quick response
FS_LEAK_ENABLE = 2        # Emergency surface
FS_TERRAIN_ENAB = 1       # Hold position on terrain loss

# Survey-optimized control
PILOT_SPEED_UP = 150      # Moderate ascent
PILOT_SPEED_DN = 100      # Controlled descent
PILOT_SPEED = 100         # Precise horizontal movement
PILOT_ACCEL_Z = 75        # Smooth depth changes

# Precision joystick setup
JS_GAIN_DEFAULT = 0.4     # Balanced sensitivity
JS_GAIN_MAX = 0.8         # Good range
JS_GAIN_MIN = 0.2         # Fine control available
JS_GAIN_STEPS = 5         # Adequate adjustment

# Mission-capable flight modes
FLTMODE1 = 19             # Manual for positioning
FLTMODE2 = 0              # Stabilize for data collection
FLTMODE3 = 2              # AltHold for surveys
FLTMODE4 = 16             # PosHold for sampling
FLTMODE5 = 3              # Auto for transects
FLTMODE6 = 9              # Surface for recovery

# Navigation optimization
WP_YAW_BEHAVIOR = 1       # Face next waypoint
XTRACK_ANG_LIM = 30       # Moderate crosstrack correction
```

### Example 3: Industrial Inspection Configuration  
**Scenario**: Offshore infrastructure inspection in challenging conditions.

```ini
# Industrial-grade robust configuration
FRAME_CONFIG = 3          # Vectored_6DOF_90 for tight spaces
SURFACE_DEPTH = -5.0      # Precise surface detection

# Aggressive failsafe protection
FS_GCS_ENABLE = 4         # Immediate surface on comm loss
FS_GCS_TIMEOUT = 3.0      # Quick failsafe trigger
FS_LEAK_ENABLE = 2        # Emergency surface
FS_PRESS_ENABLE = 1       # Critical for depth operations
FS_PILOT_INPUT = 2        # Disarm on pilot timeout
FS_PILOT_TIMEOUT = 2.0    # Quick timeout

# Performance control settings
PILOT_SPEED_UP = 200      # Good response
PILOT_SPEED_DN = 150      # Controlled descent in currents
PILOT_SPEED = 150         # Adequate maneuvering speed
PILOT_ACCEL_Z = 100       # Responsive depth control

# Professional joystick setup
JS_GAIN_DEFAULT = 0.6     # Higher sensitivity for precision
JS_GAIN_MAX = 1.0         # Full range available
JS_GAIN_MIN = 0.3         # Still fine control
JS_GAIN_STEPS = 4         # Quick adjustment

# Inspection-optimized modes
FLTMODE1 = 19             # Manual for approach
FLTMODE2 = 0              # Stabilize for inspection
FLTMODE3 = 16             # PosHold for detailed work
FLTMODE4 = 2              # AltHold for vertical scans
FLTMODE5 = 4              # Guided for GPS navigation
FLTMODE6 = 9              # Surface for emergency

# Precision navigation
WP_YAW_BEHAVIOR = 4       # Correct crosstrack error
XTRACK_ANG_LIM = 20       # Tight path following
```

## Parameter Validation and Testing

### Pre-Deployment Checklist

Before operational use, validate parameter configuration through systematic testing:

#### 1. Surface Operations Test
```bash
# Verify surface detection and basic control
1. Deploy vehicle at surface
2. Confirm SURFACE_DEPTH reading matches actual conditions
3. Test all flight mode transitions
4. Verify joystick response and gain adjustment
5. Test emergency surface command
```

#### 2. Shallow Water Validation  
```bash
# Test depth control and basic maneuvers at 2-3 meter depth
1. Verify depth hold accuracy in AltHold mode
2. Test horizontal position hold in PosHold mode
3. Validate pilot speed limits in all axes
4. Confirm failsafe responses (simulated)
5. Test joystick button functions
```

#### 3. Deep Water Certification
```bash
# Full operational validation at maximum working depth
1. Complete mission execution in Auto mode  
2. Verify all failsafe scenarios
3. Test communication range limits
4. Validate navigation accuracy
5. Confirm emergency procedures
```

### Parameter Backup and Recovery

**⚠️ CRITICAL**: Always backup working parameter sets before modifications.

```bash
# Mission Planner parameter backup procedure:
1. Connect to vehicle via MAVLink
2. Full Parameter List → Save to File
3. Create dated backup: "ArduSub_Config_YYYY-MM-DD.param"
4. Document configuration purpose and test results
5. Store in version control system
```

## Advanced Configuration Topics

### 1. Custom Frame Configuration (FRAME_CONFIG = 7)
For specialized vehicle designs, configure custom motor mixing:

**Reference Implementation**: `libraries/AP_Motors/AP_Motors6DOF.cpp`
- Define motor positions and orientations
- Configure thrust vector mixing matrices  
- Validate control authority in all 6 degrees of freedom

### 2. Sensor Integration Parameters
ArduSub inherits comprehensive sensor support from ArduPilot libraries:

**Inertial Navigation**: `libraries/AP_NavEKF3/` 
- EK3_* parameters for sensor fusion
- IMU configuration via INS_* parameters
- Compass setup through COMPASS_* parameters

**Depth/Pressure Sensors**: `libraries/AP_Baro/`
- BARO_* parameters for pressure sensor configuration
- Multiple sensor support and redundancy

**Positioning Systems**: `libraries/AP_GPS/`
- GPS_* parameters for surface positioning
- Integration with underwater acoustic positioning

### 3. Mission Planning Integration
Mission parameters defined in `libraries/AP_Mission/`:

- MIS_* parameters for mission execution
- Waypoint navigation via WPNAV_* parameters
- Rally point configuration with RALLY_* parameters

## Safety Considerations and Warnings

### Critical Safety Parameters

**⚠️ NEVER MODIFY WITHOUT UNDERSTANDING**:
- `FS_LEAK_ENABLE`: Leak detection can prevent catastrophic flooding
- `FS_GCS_ENABLE`: Communication loss handling prevents vehicle loss
- `SURFACE_DEPTH`: Incorrect values affect all depth-based operations
- `PILOT_SPEED_*`: Excessive speeds can cause loss of control

### Environmental Hazards
- **Strong Currents**: Reduce pilot speeds, increase failsafe sensitivity
- **Poor Visibility**: Enable position hold modes, reduce speeds
- **Confined Spaces**: Use precision gain settings, enable obstacle avoidance
- **Deep Water**: Ensure robust communication, test emergency procedures

### Emergency Procedures
All ArduSub configurations should include:

1. **Emergency Surface**: Immediate ascent to surface (Flight Mode = Surface)
2. **Emergency Stop**: Motor disarm capability (Joystick button)
3. **Communication Backup**: Alternative communication methods
4. **Manual Override**: Ability to switch to manual control

## Integration with ArduPilot Ecosystem

### Ground Control Station Compatibility
ArduSub parameters integrate seamlessly with:

- **Mission Planner**: Full parameter editing and mission planning
- **QGroundControl**: Cross-platform operation and configuration
- **MAVProxy**: Command-line control and scripting
- **Custom GCS**: Via MAVLink parameter protocol

### Companion Computer Integration
Parameters support companion computer applications:

- **ROS/ROS2 Integration**: Via MAVLink and DDS bridges
- **Computer Vision**: Camera and gimbal control parameters
- **AI/Autonomous Behavior**: Integration with guided mode
- **Data Logging**: Enhanced logging via companion systems

## Troubleshooting Common Parameter Issues

### Issue: Vehicle Won't Arm
**Common Causes**:
- ARMING_CHECK failures (check via ground station)
- Improper SURFACE_DEPTH configuration
- Failsafe conditions active
- RC calibration issues

**Solutions**:
```bash
1. Check pre-arm status in ground station
2. Verify SURFACE_DEPTH matches current conditions
3. Disable non-critical arming checks temporarily: ARMING_CHECK = 0
4. Recalibrate RC inputs and verify FLTMODE_CH
```

### Issue: Poor Control Response
**Common Causes**:
- JS_GAIN_* settings too low
- PILOT_SPEED_* limits too restrictive
- Motor mixing issues (FRAME_CONFIG)
- RC_SPEED too low for ESCs

**Solutions**:
```bash
1. Increase JS_GAIN_DEFAULT and JS_GAIN_MAX
2. Verify PILOT_SPEED_* settings match operational requirements
3. Confirm FRAME_CONFIG matches physical vehicle
4. Increase RC_SPEED for high-performance ESCs
```

### Issue: Unexpected Failsafe Activation
**Common Causes**:
- FS_GCS_TIMEOUT too aggressive
- Intermittent communication issues
- Environmental sensor false triggers
- Power system voltage drops

**Solutions**:
```bash
1. Increase FS_GCS_TIMEOUT for operational environment
2. Check communication link quality and range
3. Verify sensor mounting and calibration
4. Monitor battery voltage under load
```

## Documentation References

### Source Code Documentation
- **Primary Parameters**: `ArduSub/Parameters.cpp` - Complete parameter definitions with @Param tags
- **Parameter Header**: `ArduSub/Parameters.h` - Parameter structure and enumeration
- **Configuration Defaults**: `ArduSub/config.h` - Default values and compile-time configuration
- **Motor Control**: `libraries/AP_Motors/AP_Motors6DOF.cpp` - Frame configuration implementation
- **Joystick Interface**: `libraries/AP_JSButton/AP_JSButton.cpp` - Button mapping functions

### Related Documentation
- **ArduSub User Manual**: Comprehensive operational guidance
- **ArduPilot Parameter Reference**: Complete parameter documentation
- **Mission Planning Guide**: Autonomous operation setup
- **Hardware Integration Guide**: Sensor and actuator configuration

### Community Resources
- **ArduPilot Forums**: Community support and configuration sharing
- **GitHub Issues**: Bug reports and feature requests
- **Development Wiki**: Advanced configuration topics
- **Third-Party Tools**: Additional configuration utilities

---

**Document Version**: 1.0  
**Last Updated**: March 2025  
**Blitzy Documentation Team**

*This documentation is generated as part of the comprehensive ArduPilot documentation initiative to improve code readability, developer onboarding, and maintainability while preserving all existing functionality and development workflows.*