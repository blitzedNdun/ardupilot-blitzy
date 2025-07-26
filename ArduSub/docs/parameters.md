# ArduSub Parameter Reference

## Overview

This document provides a comprehensive reference for all ArduSub parameters, specifically tailored for submarine and ROV operations. ArduSub parameters control every aspect of underwater vehicle behavior, from basic motor control to advanced navigation algorithms. This guide covers submarine-specific configurations, underwater sensor calibration, safety thresholds, and operational limits.

**⚠️ SAFETY WARNING:** Incorrect parameter settings can result in loss of vehicle control, property damage, or injury. Always test parameter changes in a controlled environment before operational deployment. Underwater vehicles operate in environments where recovery may be difficult or impossible.

## Parameter Organization

ArduSub parameters are organized into logical groups for easier configuration management:

- **Core Vehicle Parameters**: Basic vehicle configuration and behavior
- **Flight Mode Parameters**: Control behavior in different operating modes  
- **Safety and Failsafe Parameters**: Critical safety systems and emergency responses
- **Motor and Actuator Parameters**: Thruster control and 6DOF movement configuration
- **Sensor Parameters**: Underwater sensor calibration and configuration
- **Navigation Parameters**: Waypoint navigation and position control
- **Joystick and Input Parameters**: Manual control configuration
- **Communication Parameters**: Telemetry and ground station settings

## Parameter Version Compatibility

ArduSub uses parameter schema versioning to maintain compatibility across firmware updates:

- **Current Format Version**: 1 (as defined by `k_format_version` in Parameters.h)
- **Automatic Migration**: Parameters are automatically converted during firmware upgrades
- **Backup Restoration**: Previous parameter sets can be restored if compatibility issues arise
- **Default Fallback**: Missing or corrupted parameters are replaced with safe default values

### Parameter Migration Procedures

When upgrading firmware:
1. **Export Current Parameters**: Save current configuration using ground control station
2. **Perform Firmware Update**: Flash new firmware version
3. **Verify Migration**: Check that parameters loaded correctly after update
4. **Restore if Needed**: Import saved parameters if automatic migration fails
5. **Recalibrate Sensors**: Some updates may require sensor recalibration

---

## Core Vehicle Parameters

### SURFACE_DEPTH
**Parameter Name**: `SURFACE_DEPTH`  
**Type**: Float  
**Units**: Centimeters  
**Range**: -100 to 0 cm  
**Default**: -10.0 cm  
**User Level**: Standard

**Description**: Defines the depth reading at which the vehicle is considered to be at the surface. This parameter is critical for surface detection algorithms and automatic surface behavior.

**Underwater Context**: 
- Set to account for pressure sensor accuracy and water surface conditions
- Negative values indicate depth below theoretical surface
- Wave height and sensor mounting location affect optimal setting
- Used by surface mode for automatic depth holding

**Safety Implications**:
- Incorrect setting may prevent proper surface detection
- Too deep setting (-50cm) may cause vehicle to remain submerged when surfacing
- Too shallow setting (-5cm) may cause false surface detection in rough seas

**Configuration Examples**:
- **Calm conditions**: -10.0 cm (default)
- **Wave height 10-20cm**: -15.0 cm  
- **Rough seas**: -25.0 cm
- **Precision operations**: -5.0 cm

### FRAME_CONFIG
**Parameter Name**: `FRAME_CONFIG`  
**Type**: Integer  
**Range**: 0-7  
**Default**: 1 (Vectored)  
**User Level**: Standard  
**Reboot Required**: Yes

**Description**: Configures the vehicle frame type and motor layout for proper thrust mixing and control authority distribution.

**Frame Configuration Options**:
- **0**: BlueROV1 - Legacy 6-thruster configuration
- **1**: Vectored - Standard 6-thruster vectored configuration  
- **2**: Vectored_6DOF - Full 6-degree-of-freedom control
- **3**: Vectored_6DOF_90 - 6DOF with 90-degree rotated thrusters
- **4**: SimpleROV-3 - Three-thruster configuration
- **5**: SimpleROV-4 - Four-thruster configuration  
- **6**: SimpleROV-5 - Five-thruster configuration
- **7**: Custom - User-defined configuration

**Underwater Configuration Guide**:
- **Vectored (1)**: Best for general underwater operations, provides good control authority in all axes
- **Vectored_6DOF (2)**: Required for precision work requiring full 6DOF control
- **SimpleROV-4 (5)**: Cost-effective option with reduced control authority
- **Custom (7)**: For specialized vehicle designs with unique thruster arrangements

**Safety Considerations**:
- Incorrect frame configuration can result in unpredictable vehicle behavior
- Always verify motor direction after changing frame configuration
- Test in shallow water before deep operations
- Some configurations may have limited control authority in certain axes

---

## Flight Mode Parameters

### FLTMODE1-6
**Parameter Names**: `FLTMODE1`, `FLTMODE2`, `FLTMODE3`, `FLTMODE4`, `FLTMODE5`, `FLTMODE6`  
**Type**: Integer  
**Range**: 0-21  
**User Level**: Standard

**Description**: Configures the flight modes available through the flight mode channel. Each parameter corresponds to a PWM range on the flight mode channel.

**Available Flight Modes**:
- **0**: Stabilize - Manual control with attitude stabilization
- **1**: Acro - Manual control without stabilization
- **2**: AltHold - Maintains depth automatically
- **3**: Auto - Executes programmed missions
- **4**: Guided - External navigation computer control
- **7**: Circle - Maintains circular pattern
- **9**: Surface - Automatically surfaces and maintains surface position
- **16**: PosHold - Maintains position and depth
- **19**: Manual - Direct motor control without stabilization
- **20**: Motor Detect - Motor direction and thrust testing
- **21**: SurfTrak - Surface tracking with rangefinder

**Recommended Configuration for Underwater Operations**:
- **FLTMODE1**: Manual (19) - Emergency manual control
- **FLTMODE2**: Stabilize (0) - Normal piloted operations  
- **FLTMODE3**: AltHold (2) - Depth holding for work tasks
- **FLTMODE4**: PosHold (16) - Position holding for precision work
- **FLTMODE5**: Surface (9) - Emergency surface mode
- **FLTMODE6**: Auto (3) - Autonomous mission execution

**PWM Ranges**:
- **FLTMODE1**: PWM ≤ 1230
- **FLTMODE2**: 1230 < PWM ≤ 1360
- **FLTMODE3**: 1360 < PWM ≤ 1490
- **FLTMODE4**: 1490 < PWM ≤ 1620
- **FLTMODE5**: 1620 < PWM ≤ 1749
- **FLTMODE6**: PWM ≥ 1750

### FLTMODE_CH
**Parameter Name**: `FLTMODE_CH`  
**Type**: Integer  
**Range**: 0, 5-15  
**Default**: 0 (Disabled)  
**User Level**: Advanced

**Description**: Selects which RC channel controls flight mode switching. Set to 0 to disable RC-based mode switching.

**Underwater Configuration**:
- **Channel 5**: Standard configuration for many RC systems
- **Channel 6**: Alternative if channel 5 is used for other functions
- **Disabled (0)**: For vehicles using only joystick/ground station control

---

## Safety and Failsafe Parameters

### Ground Station Failsafe

#### FS_GCS_ENABLE
**Parameter Name**: `FS_GCS_ENABLE`  
**Type**: Integer  
**Range**: 0-4  
**Default**: 2 (Disarm)  
**User Level**: Standard

**Description**: Controls the action taken when ground control station heartbeat is lost.

**Options**:
- **0**: Disabled - No action taken on GCS loss
- **1**: Warn only - Log warning but continue operation
- **2**: Disarm - Immediately disarm motors (default)
- **3**: Enter depth hold mode - Maintain current depth
- **4**: Enter surface mode - Surface and hold position

**Underwater Safety Considerations**:
- **Disarm (2)**: Safest option but may cause vehicle to sink
- **Depth Hold (3)**: Maintains position but requires good depth sensors
- **Surface (4)**: Ensures vehicle recovery but may interrupt mission
- Consider mission criticality and recovery options when selecting

#### FS_GCS_TIMEOUT  
**Parameter Name**: `FS_GCS_TIMEOUT`  
**Type**: Float  
**Units**: Seconds  
**Range**: 1-60 seconds  
**Default**: 5.0 seconds  
**User Level**: Standard

**Description**: Time delay before GCS failsafe is triggered after loss of heartbeat.

**Underwater Configuration**:
- **Short missions (< 30 min)**: 5-10 seconds for quick response
- **Long missions (> 1 hour)**: 15-30 seconds to prevent false triggers
- **Deep operations**: 10-15 seconds balance between safety and false triggers
- **Surface operations**: 5 seconds for immediate response

### Leak Detection Failsafe

#### FS_LEAK_ENABLE
**Parameter Name**: `FS_LEAK_ENABLE`  
**Type**: Integer  
**Range**: 0-2  
**Default**: 1 (Warn only)  
**User Level**: Standard

**Description**: Controls action taken when water leak is detected inside vehicle.

**Options**:
- **0**: Disabled - No leak detection
- **1**: Warn only - Alert operator but continue operation
- **2**: Enter surface mode - Immediately surface vehicle

**Critical Safety Notes**:
- **Always enable leak detection** for underwater operations
- **Surface mode (2)** recommended for most operations to prevent water damage
- **Warn only (1)** only for vehicles with waterproof electronics compartments
- Test leak detection system before each dive

### Battery Failsafe

Battery failsafe parameters are managed through the `BATT` parameter group. Key safety thresholds:

**Critical Parameters**:
- `BATT_LOW_VOLT`: Voltage threshold for low battery warning
- `BATT_CRT_VOLT`: Critical voltage triggering emergency surface
- `BATT_LOW_MAH`: Capacity threshold for low battery warning
- `BATT_CRT_MAH`: Critical capacity triggering emergency action

**Underwater Battery Management**:
- Set conservative thresholds accounting for cold water effects
- Monitor voltage under load during ascent/descent
- Plan missions with 30% battery reserve minimum
- Consider depth-dependent power consumption

### Pressure and Temperature Failsafes

#### FS_PRESS_ENABLE / FS_PRESS_MAX
**Parameter Names**: `FS_PRESS_ENABLE`, `FS_PRESS_MAX`  
**Types**: Integer, Integer  
**Default Enable**: 0 (Disabled)  
**Default Max**: 105000 Pa (1.05 atmospheres)  
**User Level**: Standard

**Description**: Monitors internal pressure to detect housing integrity issues.

**Configuration for Depth Operations**:
- **Shallow (< 30m)**: 110000 Pa threshold
- **Medium (30-100m)**: 120000 Pa threshold  
- **Deep (> 100m)**: 130000 Pa threshold
- Always enable for sealed electronics enclosures

#### FS_TEMP_ENABLE / FS_TEMP_MAX
**Parameter Names**: `FS_TEMP_ENABLE`, `FS_TEMP_MAX`  
**Types**: Integer, Integer  
**Default Enable**: 0 (Disabled)  
**Default Max**: 62°C  
**User Level**: Standard

**Description**: Monitors internal temperature to prevent electronics overheating.

**Thermal Management**:
- **Standard operations**: 60°C maximum
- **Extended operations**: 55°C maximum
- **High-power systems**: 50°C maximum
- Monitor ambient water temperature effects

### EKF Failsafe

#### FS_EKF_ACTION / FS_EKF_THRESH
**Parameter Names**: `FS_EKF_ACTION`, `FS_EKF_THRESH`  
**Types**: Integer, Float  
**Default Action**: 0 (Disabled)  
**Default Threshold**: 0.8  
**User Level**: Advanced

**Description**: Monitors Extended Kalman Filter health for navigation integrity.

**EKF Threshold Settings**:
- **Strict (0.6)**: High-precision operations
- **Default (0.8)**: Normal operations
- **Relaxed (1.0)**: Challenging environments

**Actions**:
- **Disabled (0)**: No EKF monitoring
- **Warn only (1)**: Alert operator of navigation issues
- **Disarm (2)**: Emergency stop on navigation failure

### Pilot Input Failsafe

#### FS_PILOT_INPUT / FS_PILOT_TIMEOUT
**Parameter Names**: `FS_PILOT_INPUT`, `FS_PILOT_TIMEOUT`  
**Types**: Integer, Float  
**Default**: 2 (Disarm), 3.0 seconds  
**User Level**: Standard

**Description**: Triggers safety action when no pilot input received within timeout period.

**Configuration for Different Operations**:
- **Continuous piloting**: 3-5 seconds timeout
- **Survey operations**: 10-15 seconds timeout
- **Autonomous missions**: Disable (0) or warn only (1)

---

## Motor and Actuator Parameters

### ESC and Motor Control

#### RC_SPEED
**Parameter Name**: `RC_SPEED`  
**Type**: Integer  
**Units**: Hz  
**Range**: 50-490 Hz  
**Default**: 200 Hz  
**User Level**: Advanced

**Description**: Sets the PWM update frequency for motor ESCs.

**ESC Compatibility**:
- **Standard ESCs**: 50-200 Hz
- **High-performance ESCs**: 200-400 Hz
- **Digital ESCs**: 400-490 Hz
- **Underwater thrusters**: Typically 50-200 Hz optimal

**Configuration Guidelines**:
- Higher frequencies provide better response but may cause ESC heating
- Match to ESC manufacturer specifications
- Test thoroughly before deep operations
- Monitor ESC temperature during operation

### Motor Configuration (MOT_ Parameters)

Motor parameters are managed through the `MOT_` parameter group in the AP_Motors library:

#### Key Motor Parameters:
- **MOT_PWM_MIN**: Minimum PWM value (typically 1100μs)
- **MOT_PWM_MAX**: Maximum PWM value (typically 1900μs)  
- **MOT_THST_HOVER**: Hover throttle percentage (0.5 for neutral buoyancy)
- **MOT_SPIN_MIN**: Minimum motor spin when armed
- **MOT_SPIN_MAX**: Motor spin at maximum throttle

**Underwater Motor Tuning**:
1. **Neutral Buoyancy Setup**: Ensure MOT_THST_HOVER = 0.5
2. **Thruster Calibration**: Calibrate ESCs in air before water testing
3. **Power Scaling**: Account for reduced power underwater
4. **Direction Verification**: Use Motor Test mode to verify directions

### 6DOF Control Configuration

ArduSub supports full 6-degree-of-freedom control for precision underwater operations:

**Control Axes**:
- **Surge**: Forward/backward movement
- **Sway**: Left/right movement  
- **Heave**: Up/down movement
- **Roll**: Rotation around longitudinal axis
- **Pitch**: Rotation around lateral axis
- **Yaw**: Rotation around vertical axis

**Frame Configurations for 6DOF**:
- **Vectored_6DOF (2)**: Standard 8-thruster configuration
- **Vectored_6DOF_90 (3)**: Rotated thruster arrangement
- Requires proper motor mixing matrix configuration

### Actuator Control (G2 Parameters)

#### ACTUATOR Parameters
The actuator system provides additional control outputs for manipulators, lights, and other devices:

- **ACTUATOR_INCREMENT**: Step size for manual actuator control
- **ACTUATOR_MAX/MIN**: Output range limits
- **ACTUATOR_SPEED**: Rate of change for actuator movements

**Typical Actuator Assignments**:
- **Actuator 1**: Camera tilt
- **Actuator 2**: Lights intensity
- **Actuator 3**: Gripper/manipulator
- **Actuator 4**: Sample collection device
- **Actuator 5**: Additional lighting
- **Actuator 6**: Custom payload control

---

## Sensor Parameters

### Inertial Measurement Unit (INS)

The INS parameters control accelerometer and gyroscope configuration:

#### Key INS Parameters:
- **INS_GYRO_CAL**: Gyroscope calibration at startup (disabled for subs)
- **INS_ACCEL_CAL**: Accelerometer calibration method
- **INS_STILL_THRESH**: Motion detection threshold for calibration

**Underwater IMU Considerations**:
- Disable automatic gyro calibration (INS_GYR_CAL = 0)
- Perform calibration on surface before diving
- Account for thermal variations in underwater environment
- Monitor for magnetic interference from thrusters

### Barometer/Depth Sensor (BARO)

Barometer parameters control depth sensing underwater:

#### Critical Depth Sensing Parameters:
- **BARO_PROBE_EXT**: Enable external barometer probing
- **BARO_ALT_OFFSET**: Altitude offset for depth calculations
- **BARO_OPTIONS**: Advanced barometer options

**Depth Sensor Calibration**:
1. **Surface Calibration**: Calibrate at surface before each dive
2. **Pressure Offset**: Account for atmospheric pressure variations
3. **Temperature Compensation**: Enable for deep operations
4. **Multiple Sensors**: Use redundant depth sensors for safety

### Compass Configuration

#### COMPASS Parameters:
- **COMPASS_OFFS_MAX**: Maximum compass offset (increased to 1000 for subs)
- **COMPASS_CAL_FIT**: Calibration fitness threshold
- **COMPASS_OPTIONS**: Advanced compass configuration options

**Underwater Compass Calibration**:
- Perform calibration away from metal structures
- Account for thruster magnetic interference
- Use external compass if possible
- Regularly verify compass accuracy against known headings

### GPS Configuration

While GPS is not available underwater, surface GPS parameters are important:

#### GPS Parameters:
- **GPS_TYPE**: GPS receiver type
- **GPS_AUTO_SWITCH**: Automatic GPS switching
- **GPS_MIN_DGPS**: Minimum differential GPS satellites

**Surface GPS Strategy**:
- Enable GPS only for surface operations
- Use GPS for initial position reference
- Configure automatic GPS switching for redundancy
- Set conservative accuracy thresholds

### Rangefinder Configuration

#### RNGFND_SQ_MIN
**Parameter Name**: `RNGFND_SQ_MIN`  
**Type**: Integer  
**Range**: 0-100  
**Default**: 90  
**User Level**: Advanced

**Description**: Minimum signal quality percentage for rangefinder readings to be considered valid.

**Underwater Rangefinder Types**:
- **Sonar**: Typically 80-90% signal quality threshold
- **Laser**: Not suitable for underwater use
- **Acoustic**: 70-85% threshold depending on water conditions

#### SURFTRAK_DEPTH
**Parameter Name**: `SURFTRAK_DEPTH`  
**Type**: Float  
**Units**: Centimeters  
**Range**: -500 to 0 cm  
**Default**: -50.0 cm  
**User Level**: Standard

**Description**: Minimum depth for SurfTrak mode engagement. Vehicle will maintain this depth below the surface using rangefinder data.

**SurfTrak Configuration**:
- **Calm water**: -30 cm for close surface tracking
- **Moderate waves**: -50 cm (default) for stability
- **Rough conditions**: -100 cm for safety
- Requires downward-facing rangefinder

### Leak Detection Configuration

#### LEAK Parameters:
Leak detection parameters are in the `LEAK1_` parameter group:

- **LEAK1_PIN**: GPIO pin for leak detector
- **LEAK1_LOGIC**: Logic level for leak detection (0=low, 1=high)

**Leak Detector Setup**:
1. **Sensor Placement**: Install in lowest point of enclosure
2. **Pin Configuration**: Verify GPIO pin assignment
3. **Logic Level**: Match sensor output type
4. **Testing**: Test detection before each mission

---

## Navigation and Control Parameters

### Pilot Control Limits

#### PILOT_SPEED_UP / PILOT_SPEED_DN
**Parameter Names**: `PILOT_SPEED_UP`, `PILOT_SPEED_DN`  
**Type**: Integer  
**Units**: cm/s  
**Range**: 20-500 cm/s  
**Defaults**: 100 cm/s (up), 0 cm/s (down - uses up value)  
**User Level**: Standard

**Description**: Maximum vertical velocities the pilot can command in depth-controlled modes.

**Speed Configuration by Operation Type**:
- **Survey operations**: 50-100 cm/s for smooth motion
- **Inspection tasks**: 25-50 cm/s for precision control
- **Transit operations**: 100-200 cm/s for efficiency
- **Emergency ascent**: 200-500 cm/s maximum

#### PILOT_SPEED
**Parameter Name**: `PILOT_SPEED`  
**Type**: Integer  
**Units**: cm/s  
**Range**: 10-500 cm/s  
**Default**: 200 cm/s  
**User Level**: Standard

**Description**: Maximum horizontal velocity the pilot can command.

**Horizontal Speed Considerations**:
- **Precision work**: 50-100 cm/s
- **General navigation**: 100-200 cm/s
- **Survey lines**: 150-300 cm/s
- Account for thruster efficiency at different speeds

#### PILOT_ACCEL_Z
**Parameter Name**: `PILOT_ACCEL_Z`  
**Type**: Integer  
**Units**: cm/s²  
**Range**: 50-500 cm/s²  
**Default**: 100 cm/s²  
**User Level**: Standard

**Description**: Vertical acceleration limit when pilot controls altitude.

**Acceleration Tuning**:
- **Smooth operations**: 50-100 cm/s²
- **Responsive control**: 100-200 cm/s²
- **Emergency response**: 200-500 cm/s²
- Balance responsiveness with stability

### Attitude Control Limits

#### ANGLE_MAX
**Parameter Name**: `ANGLE_MAX`  
**Type**: Integer  
**Units**: Centidegrees  
**Range**: 1000-8000 cdeg  
**Default**: 4500 cdeg (45°)  
**User Level**: Advanced

**Description**: Maximum lean angle allowed in all flight modes.

**Angle Limits by Operation**:
- **Stable operations**: 3000 cdeg (30°)
- **Normal operations**: 4500 cdeg (45°) - default
- **Aggressive flying**: 6000 cdeg (60°)
- **Acrobatic**: 8000 cdeg (80°)

**Underwater Considerations**:
- Large angles may affect depth control
- Consider water flow effects on tilted vehicle
- Ensure adequate control authority at maximum angle

### Waypoint Navigation

#### WP_YAW_BEHAVIOR
**Parameter Name**: `WP_YAW_BEHAVIOR`  
**Type**: Integer  
**Range**: 0-4  
**Default**: 4 (Correct crosstrack error)  
**User Level**: Standard

**Description**: Controls how autopilot manages yaw during missions and RTL.

**Yaw Behavior Options**:
- **0**: Never change yaw - maintain current heading
- **1**: Face next waypoint - point toward destination
- **2**: Face next waypoint except RTL - normal missions only
- **3**: Face along GPS course - align with ground track
- **4**: Correct crosstrack error - adjust for current drift

**Underwater Mission Considerations**:
- **Survey missions**: Use option 4 for straight lines
- **Inspection missions**: Use option 1 to face targets
- **Current handling**: Option 4 recommended for strong currents

#### XTRACK_ANG_LIM
**Parameter Name**: `XTRACK_ANG_LIM`  
**Type**: Integer  
**Units**: Degrees  
**Range**: 10-90°  
**Default**: 45°  
**User Level**: Standard

**Description**: Maximum angle between current track and desired heading during waypoint navigation.

**Crosstrack Configuration**:
- **Calm conditions**: 30-45° for efficient navigation
- **Strong currents**: 60-90° for current compensation
- **Precision surveys**: 20-30° for accurate tracking

### Position Control Tuning

Position control parameters are in the `PSC` (Position Control) parameter group:

#### Key PSC Parameters:
- **PSC_VELXY_P**: Horizontal velocity P gain
- **PSC_VELZ_P**: Vertical velocity P gain  
- **PSC_ACCZ_P/I/D**: Vertical acceleration PID gains
- **PSC_JERK_Z**: Vertical jerk limit

**Underwater Position Tuning**:
1. **Start with defaults**: PSC_VELXY_P = 6.0 for underwater
2. **Tune for stability**: Reduce gains if oscillations occur
3. **Account for buoyancy**: Vertical gains may need adjustment
4. **Test in current**: Verify performance in flowing water

### Attitude Control Tuning

Attitude control parameters are in the `ATC` parameter group:

#### Key ATC Parameters:
- **ATC_RATE_RP_MAX**: Maximum roll/pitch rate
- **ATC_RATE_Y_MAX**: Maximum yaw rate (180°/s default for subs)
- **ATC_ACCEL_Y_MAX**: Yaw acceleration limit (110000°/s² for subs)

**Attitude Control for Underwater**:
- Higher yaw rates (180°/s) accommodate underwater maneuvers
- Increased yaw acceleration for quick direction changes
- Balance responsiveness with stability in water

---

## Joystick and Input Parameters

### Joystick Gain Control

#### JS_GAIN_DEFAULT / JS_GAIN_MIN / JS_GAIN_MAX
**Parameter Names**: `JS_GAIN_DEFAULT`, `JS_GAIN_MIN`, `JS_GAIN_MAX`  
**Type**: Float  
**Ranges**: 0.1-1.0, 0.1-0.8, 0.2-1.0  
**Defaults**: 0.5, 0.25, 1.0  
**User Level**: Standard

**Description**: Controls joystick sensitivity scaling for pilot inputs.

**Gain Configuration by Experience Level**:
- **Beginner pilots**: Default 0.3, Range 0.2-0.6
- **Intermediate pilots**: Default 0.5, Range 0.3-0.8
- **Expert pilots**: Default 0.7, Range 0.4-1.0

**Operational Gain Settings**:
- **Precision work**: Lower gains (0.2-0.4)
- **General operations**: Medium gains (0.5-0.7)
- **Emergency situations**: Higher gains (0.8-1.0)

#### JS_GAIN_STEPS
**Parameter Name**: `JS_GAIN_STEPS`  
**Type**: Integer  
**Range**: 1-10  
**Default**: 4  
**User Level**: Standard

**Description**: Number of discrete gain steps between minimum and maximum values.

**Step Configuration**:
- **Simple control**: 2-3 steps (low/medium/high)
- **Fine adjustment**: 4-6 steps (default)
- **Precision tuning**: 8-10 steps for experienced pilots

### Joystick Button Configuration

ArduSub supports 32 joystick buttons (BTN0_ through BTN31_) with configurable functions:

#### Common Button Assignments:
- **BTN0_**: Arm/Disarm
- **BTN1_**: Increase gain
- **BTN2_**: Decrease gain
- **BTN3_**: Lights toggle
- **BTN4_**: Camera tilt up
- **BTN5_**: Camera tilt down
- **BTN6_**: Mode change
- **BTN7_**: Manual stabilize toggle

#### Button Function Categories:
- **Safety Functions**: Arm/disarm, emergency surface
- **Flight Modes**: Mode switching, stabilization toggle
- **Camera Control**: Tilt, zoom, record
- **Lights**: On/off, brightness adjustment
- **Gain Control**: Sensitivity adjustment
- **Custom Functions**: Application-specific controls

### Throttle and Control Response

#### THR_DZ
**Parameter Name**: `THR_DZ`  
**Type**: Integer  
**Units**: PWM microseconds  
**Range**: 0-300μs  
**Default**: 100μs  
**User Level**: Standard

**Description**: Throttle deadzone around neutral position for depth control modes.

**Deadzone Configuration**:
- **Precise control**: 50-75μs for experienced pilots
- **Standard control**: 100μs (default) for normal operations
- **Stable control**: 150-200μs for beginners or rough conditions

#### JS_THR_GAIN
**Parameter Name**: `JS_THR_GAIN`  
**Type**: Float  
**Range**: 0.5-4.0  
**Default**: 1.0  
**User Level**: Standard

**Description**: Scalar multiplier for throttle channel gain, scaled with current joystick gain.

**Throttle Gain Applications**:
- **Deep operations**: 1.5-2.0 for increased authority
- **Surface operations**: 0.8-1.2 for gentle control
- **Precision work**: 0.5-0.8 for fine adjustments
- **Emergency response**: 2.0-4.0 for maximum authority

### RC Channel Mapping

ArduSub uses the `RCMAP_` parameters to define control channel assignments:

#### Standard RC Mapping for Submarines:
- **RCMAP_ROLL**: Channel 2 (default)
- **RCMAP_PITCH**: Channel 1 (default)  
- **RCMAP_THROTTLE**: Channel 3
- **RCMAP_YAW**: Channel 4
- **RCMAP_FORWARD**: Channel 5 (submarine-specific)
- **RCMAP_LATERAL**: Channel 6 (submarine-specific)

**6DOF Control Mapping**:
- Forward/backward motion on separate channel
- Lateral (strafe) motion on separate channel
- Allows independent control of all movement axes
- Essential for precision underwater maneuvering

---

## Communication and Telemetry Parameters

### MAVLink Configuration

MAVLink parameters are in the `MAV` parameter group:

#### Key MAVLink Parameters:
- **MAV_SYSID**: System ID for this vehicle (1-255)
- **MAV_GCS_SYSID**: Ground control system ID
- **MAV_TYPE**: Vehicle type (12 for submarine)

**System ID Configuration**:
- Use unique system IDs for each vehicle in fleet
- Coordinate with ground control station settings
- Standard range: 1-10 for individual vehicles

### Serial Communication

Serial port configuration through `SERIAL_` parameters:

#### Common Serial Assignments:
- **SERIAL0**: Console (USB)
- **SERIAL1**: Telemetry radio
- **SERIAL2**: Companion computer
- **SERIAL3**: Additional sensors

**Underwater Communication Considerations**:
- Use appropriate baud rates for cable length
- Consider electromagnetic interference
- Implement error checking for critical data
- Plan redundant communication paths

### Logging Configuration

#### LOG_BITMASK
**Parameter Name**: `LOG_BITMASK`  
**Type**: Integer (bitmask)  
**Default**: Comprehensive logging enabled  
**User Level**: Standard

**Description**: Selects which data types to log during operation.

**Logging Categories**:
- **ATTITUDE_FAST/MED**: Vehicle orientation data
- **GPS**: Position information (surface only)
- **PM**: Performance monitoring
- **CTUN**: Control tuning data
- **NTUN**: Navigation tuning data
- **RCIN/RCOUT**: Input/output channels
- **IMU**: Inertial measurement data
- **CURRENT**: Power consumption
- **COMPASS**: Heading information

**Underwater Logging Strategy**:
- Enable comprehensive logging for accident investigation
- Monitor storage space on long missions
- Prioritize critical data if storage limited
- Include motor battery data for power analysis

---

## Advanced Configuration Examples

### Configuration for Different Vehicle Types

#### Commercial ROV Configuration
```
# Frame and basic setup
FRAME_CONFIG = 2        # Vectored_6DOF for full control
SURFACE_DEPTH = -15.0   # Account for wave action

# Conservative safety settings  
FS_GCS_ENABLE = 4       # Surface on GCS loss
FS_LEAK_ENABLE = 2      # Surface on leak detection
FS_PILOT_TIMEOUT = 10.0 # Longer timeout for operations

# Professional control settings
JS_GAIN_DEFAULT = 0.4   # Lower gain for precision
PILOT_SPEED = 150       # Moderate speed for safety
ANGLE_MAX = 3000        # Limited lean angle

# Enhanced logging
LOG_BITMASK = 0xFFFF    # Log everything for analysis
```

#### Research ROV Configuration  
```
# High precision setup
FRAME_CONFIG = 2        # Full 6DOF control
SURFACE_DEPTH = -10.0   # Precise surface detection

# Research-appropriate safety
FS_GCS_ENABLE = 3       # Depth hold on GCS loss
FS_PILOT_TIMEOUT = 15.0 # Longer autonomous periods

# Precision control
JS_GAIN_DEFAULT = 0.3   # Very precise control
PILOT_SPEED = 100       # Slow for detailed work
PILOT_ACCEL_Z = 50      # Gentle accelerations

# Scientific data logging
LOG_BITMASK = 0xFFFF    # Complete data logging
```

#### Training ROV Configuration
```
# Simple, safe setup
FRAME_CONFIG = 1        # Standard vectored
SURFACE_DEPTH = -20.0   # Conservative surface detection

# Training safety settings
FS_GCS_ENABLE = 4       # Always surface on problems
FS_PILOT_TIMEOUT = 5.0  # Quick failsafe response
ANGLE_MAX = 2000        # Very limited lean angles

# Beginner-friendly controls
JS_GAIN_DEFAULT = 0.5   # Moderate responsiveness  
JS_GAIN_MIN = 0.2       # Lower minimum gain
PILOT_SPEED = 100       # Limited speed
THR_DZ = 150            # Larger deadzone
```

### Mission-Specific Configurations

#### Underwater Survey Mission
```
# Navigation optimized for surveys
WP_YAW_BEHAVIOR = 4     # Correct for crosstrack
XTRACK_ANG_LIM = 30     # Tight course following
PILOT_SPEED = 200       # Efficient transit speed

# Survey-appropriate logging
LOG_BITMASK = 0x1E7F    # Focus on navigation data
```

#### Inspection Mission
```
# Precision maneuvering setup
JS_GAIN_DEFAULT = 0.3   # Low gain for precision
PILOT_SPEED = 75        # Slow for detailed inspection
ANGLE_MAX = 6000        # Allow maneuvering around obstacles

# Enhanced sensor logging
LOG_BITMASK = 0xFFFF    # Complete sensor data
```

#### Deep Water Operations (>100m)
```
# Deep water safety configuration
FS_PRESS_ENABLE = 1     # Monitor pressure
FS_PRESS_MAX = 130000   # Higher pressure threshold
FS_TEMP_ENABLE = 1      # Monitor temperature

# Conservative operation
PILOT_SPEED = 150       # Reduced speed for safety
JS_GAIN_MAX = 0.8       # Limited maximum gain

# Enhanced monitoring
LOG_BITMASK = 0xFFFF    # Complete logging for analysis
```

### Sensor Calibration Procedures

#### IMU Calibration for Underwater Vehicles

1. **Pre-Calibration Setup**:
   - Ensure vehicle is dry and clean
   - Remove all ferromagnetic objects from area
   - Perform calibration on stable, level surface

2. **Accelerometer Calibration**:
   - Use 6-position calibration method
   - Each axis aligned with gravity vector
   - Ensure ±1g accuracy on all axes
   - Verify temperature compensation

3. **Gyroscope Calibration**:
   - Perform stationary calibration
   - Allow 5-minute warm-up period
   - Verify zero-rate bias < 0.1°/s
   - Check consistency across temperature range

4. **Post-Calibration Verification**:
   - Test attitude accuracy with known references
   - Verify stability in water before diving
   - Monitor for drift during operations

#### Compass Calibration Underwater

1. **Environment Preparation**:
   - Calibrate away from metal structures
   - Turn off unnecessary electronics
   - Ensure thrusters are not powered

2. **Calibration Procedure**:
   - Perform large motor calibration if available
   - Execute smooth, complete rotations
   - Cover all orientations (sphere calibration)
   - Verify offsets within acceptable limits

3. **Underwater Verification**:
   - Compare compass heading to known references
   - Test accuracy while thrusters operating
   - Monitor for interference patterns
   - Record calibration quality metrics

#### Depth Sensor Calibration

1. **Surface Calibration**:
   - Calibrate at known surface pressure
   - Account for weather-related pressure changes
   - Set SURFACE_DEPTH parameter appropriately
   - Verify pressure sensor health

2. **Depth Verification**:
   - Test at known depth references
   - Compare with independent depth measurements
   - Verify linearity across depth range
   - Check for temperature effects

3. **Operational Validation**:
   - Monitor depth accuracy during missions
   - Verify surface detection reliability
   - Test emergency surface capability
   - Document depth sensor performance

---

## Troubleshooting and Parameter Recovery

### Common Parameter Issues

#### Symptom: Vehicle Won't Arm
**Possible Parameter Issues**:
- Failsafe parameters too restrictive
- Sensor calibration parameters incorrect
- Safety check parameters failed

**Diagnostic Steps**:
1. Check arming check failures in ground station
2. Verify sensor calibration status
3. Review failsafe parameter settings
4. Test individual sensor health

#### Symptom: Poor Control Response
**Possible Parameter Issues**:
- Joystick gain settings too low/high
- Attitude control gains need tuning
- Motor mixing parameters incorrect
- Frame configuration mismatch

**Diagnostic Steps**:
1. Verify frame configuration matches hardware
2. Test motor directions and outputs
3. Adjust joystick gain parameters
4. Review attitude control tuning

#### Symptom: Unexpected Failsafe Activation
**Possible Parameter Issues**:
- Failsafe timeouts too short
- Sensor thresholds too strict  
- Communication parameters incorrect

**Diagnostic Steps**:
1. Review failsafe trigger logs
2. Adjust timeout parameters
3. Verify sensor health and thresholds
4. Test communication reliability

### Parameter Backup and Recovery

#### Regular Backup Procedures
1. **Export Parameters**: Save complete parameter set monthly
2. **Document Changes**: Log all parameter modifications
3. **Version Control**: Maintain parameter files with firmware versions
4. **Validate Backups**: Test parameter restoration procedures

#### Emergency Recovery Steps
1. **Factory Reset**: Load default parameters if corruption detected
2. **Partial Restore**: Import specific parameter groups if needed
3. **Manual Configuration**: Set critical parameters manually if needed
4. **Sensor Recalibration**: Recalibrate sensors after parameter recovery

#### Parameter Validation Checklist
- [ ] All critical safety parameters set appropriately
- [ ] Sensor calibration parameters loaded correctly
- [ ] Motor configuration matches vehicle hardware
- [ ] Failsafe parameters configured for mission type
- [ ] Joystick and input parameters tested
- [ ] Communication parameters verified
- [ ] Logging parameters enabled for mission requirements

---

## Safety Reminders and Best Practices

### Pre-Mission Parameter Verification

1. **Safety Parameters**: Verify all failsafe settings appropriate for mission
2. **Vehicle Configuration**: Confirm frame config matches hardware
3. **Sensor Health**: Check all sensor calibration status
4. **Control Limits**: Verify speed and angle limits appropriate
5. **Communication**: Test all telemetry and control links
6. **Emergency Procedures**: Verify emergency surface capability

### Parameter Change Protocol

1. **Documentation**: Record all parameter changes with rationale
2. **Testing**: Test changes in safe environment before operations
3. **Backup**: Save parameter set before making changes
4. **Validation**: Verify system behavior after changes
5. **Communication**: Inform team members of parameter changes

### Operational Safety Guidelines

- Never modify critical safety parameters during operations
- Always test parameter changes in shallow water first
- Maintain current parameter backups for quick recovery
- Monitor system performance for parameter-related issues
- Use conservative settings for unfamiliar environments

### Emergency Parameter Settings

For emergency situations, these parameter settings prioritize safety:

```
# Emergency surface configuration
FS_GCS_ENABLE = 4       # Surface immediately
FS_LEAK_ENABLE = 2      # Surface on any leak
FS_PILOT_TIMEOUT = 3.0  # Quick failsafe response
SURFACE_MAX_THR = 1.0   # Full power for surfacing

# Conservative control limits
ANGLE_MAX = 2000        # Limited lean angles  
PILOT_SPEED = 100       # Reduced speed
JS_GAIN_MAX = 0.6       # Limited gain range
```

---

## Conclusion

This comprehensive parameter reference provides the foundation for safe and effective ArduSub operations. Understanding these parameters and their interactions is crucial for successful underwater missions. Always prioritize safety through appropriate parameter configuration and thorough testing.

For additional support:
- Consult ArduPilot documentation at ardupilot.org
- Join the ArduPilot community forums
- Review vehicle-specific configuration guides
- Participate in training programs for advanced operations

Remember: Parameter configuration is critical for underwater vehicle safety. When in doubt, choose conservative settings and test thoroughly in controlled environments before operational deployment.

---

*This document covers ArduSub parameter version 1 and is compatible with ArduPilot 4.7 and later versions. Always verify parameter availability and ranges with your specific firmware version.*