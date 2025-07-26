# ArduCopter Parameter System API Documentation

## Overview

The ArduCopter parameter system provides a comprehensive configuration framework for autonomous multirotor flight control. This document covers the complete parameter architecture, including the primary `Parameters` class and extended `ParametersG2` class, parameter storage mechanisms, validation systems, and operational constraints.

The parameter system manages over 200 configurable parameters across flight control, navigation, safety, and subsystem settings, providing persistent storage with schema versioning and automatic migration capabilities.

## Architecture Overview

ArduCopter implements a dual-tier parameter architecture optimized for embedded systems with limited EEPROM storage:

```mermaid
classDiagram
    class Parameters {
        +uint16_t k_format_version
        +AP_Float throttle_filt
        +AP_Int16 rtl_altitude
        +AP_Int8 flight_mode1
        +setup_object_defaults()
        +check_format_version()
    }
    
    class ParametersG2 {
        +AP_Float wp_navalt_min
        +AP_Int8 frame_class
        +RC_Channels_Copter rc_channels
        +configure_dynamic_flight()
    }
    
    class AP_Param {
        +save()
        +load()
        +find()
        +set_value()
    }
    
    Parameters --|> AP_Param : extends
    ParametersG2 --|> AP_Param : extends
    Parameters --> ParametersG2 : contains
```

### Parameter Storage Layout

| Parameter Block | Storage Size | Purpose | Migration Support |
|----------------|-------------|---------|------------------|
| **Parameters** | Primary 16KB | Core flight parameters | Full version migration |
| **ParametersG2** | Extended 8KB | Advanced features | Selective migration |
| **Group Objects** | Variable | Library-specific settings | Object-level migration |

## Parameter Categories

### Flight Control Parameters

#### Pilot Input Configuration

**PILOT_THR_FILT** - Throttle Filter Cutoff
- **Type**: `AP_Float`
- **Units**: Hz
- **Range**: 0-10 Hz
- **Default**: 0 (disabled)
- **Description**: Throttle filter cutoff frequency active when altitude control is inactive. Set to 0 to disable filtering.
- **Safety Notes**: Values above 5Hz may introduce lag in manual throttle response

**PILOT_TKOFF_ALT** - Pilot Takeoff Altitude  
- **Type**: `AP_Float`
- **Units**: cm
- **Range**: 0-1000 cm
- **Default**: Platform-specific (typically 250cm)
- **Description**: Target altitude for altitude control modes when takeoff is triggered with throttle stick
- **Safety Critical**: ⚠️ Values above 500cm may exceed safe takeoff altitude for enclosed spaces

**PILOT_THR_BHV** - Throttle Stick Behavior
- **Type**: `AP_Int16` (Bitmask)
- **Bitmask Values**:
  - Bit 0: Feedback from mid stick (for sprung throttles)
  - Bit 1: High throttle cancels landing
  - Bit 2: Disarm on land detection
- **Default**: 0
- **Description**: Configures throttle stick behavior for different transmitter types
- **Configuration Example**:
  ```
  PILOT_THR_BHV = 1  // Enable mid-stick feedback for sprung throttle TX
  ```

#### Vertical Speed Control

**PILOT_SPEED_UP** - Maximum Ascending Velocity
- **Type**: `AP_Int16`
- **Units**: cm/s
- **Range**: 50-500 cm/s
- **Default**: 250 cm/s
- **Description**: Maximum vertical ascending velocity pilot may request
- **Performance Impact**: Higher values increase battery consumption and stress on motors

**PILOT_SPEED_DN** - Maximum Descending Velocity (ParametersG2)
- **Type**: `AP_Int16`
- **Units**: cm/s  
- **Range**: 0-500 cm/s
- **Default**: 0 (uses PILOT_SPEED_UP value)
- **Description**: Maximum vertical descending velocity pilot may request

**PILOT_ACCEL_Z** - Vertical Acceleration
- **Type**: `AP_Int16`
- **Units**: cm/s²
- **Range**: 50-500 cm/s²
- **Default**: Platform-specific
- **Description**: Vertical acceleration when pilot controls altitude
- **Tuning Notes**: Higher values provide more aggressive altitude response but may cause oscillations

### Return-to-Launch (RTL) Parameters

#### RTL Altitude Management

**RTL_ALT** - RTL Altitude
- **Type**: `AP_Int32`
- **Units**: cm
- **Range**: 30-300000 cm
- **Default**: 1500 cm
- **Description**: Minimum altitude above home for RTL. Vehicle returns at current altitude if flying higher.
- **Safety Critical**: ⚠️ Must be set above highest obstacles in flight area

**RTL_ALT_FINAL** - RTL Final Altitude
- **Type**: `AP_Int16`
- **Units**: cm
- **Range**: 0-1000 cm
- **Default**: 0 (land)
- **Description**: Final altitude after RTL completion. Set to 0 to land.

**RTL_CLIMB_MIN** - RTL Minimum Climb
- **Type**: `AP_Int16`
- **Units**: cm
- **Range**: 0-3000 cm
- **Default**: 500 cm
- **Description**: Initial climb distance during RTL initiation
- **Safety Notes**: Ensures obstacle clearance during RTL start

#### RTL Navigation Behavior

**RTL_SPEED** - RTL Horizontal Speed
- **Type**: `AP_Int16`
- **Units**: cm/s
- **Range**: 0-2000 cm/s
- **Default**: 0 (uses WPNAV_SPEED)
- **Description**: Horizontal speed during RTL flight. Zero uses waypoint navigation speed.

**RTL_CONE_SLOPE** - RTL Cone Slope
- **Type**: `AP_Float`
- **Range**: 0.5-10.0
- **Default**: 1.0
- **Values**: 0=Disabled, 1=Shallow, 3=Steep
- **Description**: Defines cone above home determining maximum climb requirements

**RTL_LOIT_TIME** - RTL Loiter Time
- **Type**: `AP_Int32`
- **Units**: ms
- **Range**: 0-60000 ms
- **Default**: 5000 ms
- **Description**: Loiter time above home before final descent

**RTL_ALT_TYPE** - RTL Altitude Type
- **Type**: `AP_Enum<ModeRTL::RTLAltType>`
- **Values**: 0=Relative to Home, 1=Terrain Following
- **Default**: 0
- **Description**: RTL altitude reference type. Set to 1 for terrain following with rangefinder or terrain database.

### Flight Mode Configuration

#### Mode Selection Parameters

**FLTMODE1-6** - Flight Mode Switch Positions
- **Type**: `AP_Int8`
- **Range**: 0-28 (flight mode numbers)
- **Values**: 
  - 0: Stabilize, 1: Acro, 2: AltHold, 3: Auto, 4: Guided
  - 5: Loiter, 6: RTL, 7: Circle, 9: Land, 11: Drift
  - 13: Sport, 14: Flip, 15: AutoTune, 16: PosHold, 17: Brake
  - 18: Throw, 19: Avoid_ADSB, 20: Guided_NoGPS, 21: Smart_RTL
  - 22: FlowHold, 23: Follow, 24: ZigZag, 25: SystemID
  - 26: Heli_Autorotate, 27: Auto RTL, 28: Turtle
- **Description**: Flight modes assigned to RC switch positions
- **Configuration Example**:
  ```
  FLTMODE1 = 0   // Stabilize
  FLTMODE2 = 2   // AltHold  
  FLTMODE3 = 5   // Loiter
  FLTMODE4 = 3   // Auto
  FLTMODE5 = 6   // RTL
  FLTMODE6 = 9   // Land
  ```

**FLTMODE_CH** - Flight Mode Channel
- **Type**: `AP_Int8`
- **Range**: 0,5-15 (RC channel numbers)
- **Default**: 5 (Channel 5)
- **Description**: RC channel used for flight mode selection
- **Values**: 0=Disabled, 5-15=Channel number

**INITIAL_MODE** - Initial Flight Mode
- **Type**: `AP_Int8`
- **Range**: 0-26
- **Default**: 0 (Stabilize)
- **Description**: Flight mode to start in on boot. Useful for autonomous operations without RC.
- **Safety Notes**: Use with caution - ensure safe mode for boot conditions

#### Simple Mode Configuration

**SIMPLE** - Simple Mode Bitmask
- **Type**: `AP_Int8` (Bitmask)
- **Range**: 0-63
- **Bitmask**: Bits 0-5 correspond to flight mode switch positions
- **Description**: Enables simple heading mode for selected flight mode positions

**SUPER_SIMPLE** - Super Simple Mode
- **Type**: `AP_Int8` (Bitmask)
- **Range**: 0-63
- **Bitmask**: Bits 0-5 correspond to flight mode switch positions
- **Description**: Enables super simple mode where controls are relative to home direction

### Failsafe System Parameters

#### Ground Control Station Failsafe

**FS_GCS_ENABLE** - GCS Failsafe Enable
- **Type**: `AP_Int8`
- **Values**:
  - 0: Disabled/NoAction
  - 1: RTL
  - 3: SmartRTL or RTL
  - 4: SmartRTL or Land
  - 5: Land
  - 6: Auto DO_LAND_START or RTL
  - 7: Brake or Land
- **Default**: 0 (Disabled)
- **Description**: Action when GCS connection lost for ≥5 seconds
- **Safety Critical**: ⚠️ Essential for autonomous missions beyond visual range

**FS_GCS_TIMEOUT** - GCS Failsafe Timeout (ParametersG2)
- **Type**: `AP_Float`
- **Units**: seconds
- **Range**: 2-120 seconds
- **Default**: 5 seconds
- **Description**: Timeout before triggering GCS failsafe

#### Radio Control Failsafe

**FS_THR_ENABLE** - Throttle Failsafe Enable
- **Type**: `AP_Int8`
- **Values**:
  - 0: Disabled
  - 1: Enabled always RTL
  - 3: Enabled always Land
  - 4: Enabled always SmartRTL or RTL
  - 5: Enabled always SmartRTL or Land
  - 6: Enabled Auto DO_LAND_START or RTL
  - 7: Enabled always Brake or Land
- **Default**: 1 (RTL)
- **Description**: RC signal loss failsafe behavior
- **Safety Critical**: ⚠️ Must be properly configured and tested before first flight

**FS_THR_VALUE** - Throttle Failsafe Value
- **Type**: `AP_Int16`
- **Units**: PWM microseconds
- **Range**: 910-1100 µs
- **Default**: 975 µs
- **Description**: RC throttle PWM value below which failsafe triggers
- **Configuration Notes**: Set 50µs below lowest expected throttle value

#### Extended Kalman Filter Failsafe

**FS_EKF_ACTION** - EKF Failsafe Action
- **Type**: `AP_Int8`
- **Values**:
  - 0: Report only
  - 1: Switch to Land mode if position required
  - 2: Switch to AltHold mode if position required  
  - 3: Switch to Land mode from all modes
- **Default**: 1
- **Description**: Action when EKF variance exceeds threshold

**FS_EKF_THRESH** - EKF Failsafe Variance Threshold
- **Type**: `AP_Float`
- **Range**: 0.6-1.0
- **Values**: 0.6=Strict, 0.8=Default, 1.0=Relaxed
- **Default**: 0.8
- **Description**: Maximum acceptable compass, velocity, position and height variances
- **Safety Notes**: Lower values provide earlier warning but may cause false alarms

**FS_EKF_FILT_HZ** - EKF Variance Filter Cutoff (ParametersG2)
- **Type**: `AP_Float`
- **Units**: Hz
- **Description**: Low-pass filter cutoff frequency for EKF variance monitoring

#### Additional Failsafe Options

**FS_CRASH_CHECK** - Crash Check Enable
- **Type**: `AP_Int8`
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 1
- **Description**: Enables automatic crash detection and motor disarm
- **Safety Feature**: Prevents runaway motors after crash

**FS_VIBE_ENABLE** - Vibration Failsafe (ParametersG2)
- **Type**: `AP_Int8`
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 1
- **Description**: Enables modified altitude estimation during high vibrations

**FS_OPTIONS** - Failsafe Options Bitmask (ParametersG2)
- **Type**: `AP_Int32` (Bitmask)
- **Bitmask Values**:
  - Bit 0: Continue in Auto on RC failsafe
  - Bit 1: Continue in Auto on GCS failsafe
  - Bit 2: Continue in Guided on RC failsafe
  - Bit 3: Continue if landing on any failsafe
  - Bit 4: Continue in pilot controlled modes on GCS failsafe
  - Bit 5: Release gripper on failsafe
- **Description**: Additional failsafe behavior options

### Landing Parameters

**LAND_SPEED** - Landing Descent Speed
- **Type**: `AP_Int16`
- **Units**: cm/s
- **Range**: 30-200 cm/s
- **Default**: 50 cm/s
- **Description**: Descent speed for final stage of landing
- **Safety Notes**: Higher speeds may cause hard landings

**LAND_SPEED_HIGH** - Initial Landing Speed
- **Type**: `AP_Int16`
- **Units**: cm/s
- **Range**: 0-500 cm/s
- **Default**: 0 (uses WPNAV_SPEED_DN)
- **Description**: Descent speed for first stage of landing

**LAND_ALT_LOW** - Land Altitude Low (ParametersG2)
- **Type**: `AP_Int16`
- **Units**: cm
- **Range**: 100-10000 cm
- **Default**: 1000 cm
- **Description**: Altitude at which vehicle slows to LAND_SPEED

**LAND_REPOSITION** - Land Repositioning
- **Type**: `AP_Int8`
- **Values**: 0=No repositioning, 1=Repositioning
- **Default**: Platform-specific
- **Description**: Allows pilot input during landing phases

### Frame and Motor Configuration

**FRAME_TYPE** - Frame Type Configuration
- **Type**: `AP_Int8`
- **Values**:
  - 0: Plus (+), 1: X, 2: V, 3: H, 4: V-Tail, 5: A-Tail
  - 10: Y6B, 11: Y6F, 12: BetaFlightX, 13: DJIX
  - 14: ClockwiseX, 15: I, 18: BetaFlightXReversed, 19: Y4
- **Default**: Platform-specific (0 for multicopters)
- **Description**: Motor mixing configuration for multicopters
- **Safety Critical**: ⚠️ Incorrect setting will cause uncontrollable flight
- **Reboot Required**: Yes

**FRAME_CLASS** - Frame Class (ParametersG2)
- **Type**: `AP_Int8`
- **Values**: 0=Undefined, 1=Quad, 2=Hexa, 3=Octa, 4=OctaQuad, 5=Y6, 6=Heli, 7=Tri, 8=SingleCopter, 9=CoaxCopter, 10=BiCopter, 11=Heli_Dual, 12=DodecaHexa, 13=HeliQuad, 14=Deca, 15=Scripting Matrix, 16=6DoF Scripting, 17=Dynamic Scripting Matrix
- **Description**: Vehicle frame class determining motor/servo layout

**RC_SPEED** - ESC Update Speed
- **Type**: `AP_Int16`
- **Units**: Hz
- **Range**: 50-490 Hz
- **Default**: 490 Hz
- **Description**: Update rate for ESC PWM signals
- **Performance Notes**: Higher rates improve response but increase CPU load

### Advanced Flight Options

**ANGLE_MAX** - Maximum Lean Angle
- **Type**: `AP_Int16`
- **Units**: centidegrees
- **Range**: 1000-8000 cdeg (10-80 degrees)
- **Default**: 4500 cdeg (45 degrees)
- **Description**: Maximum lean angle in all flight modes
- **Safety Critical**: ⚠️ Values above 6000 cdeg may cause loss of control

**WP_YAW_BEHAVIOR** - Waypoint Yaw Behavior
- **Type**: `AP_Int8`
- **Values**:
  - 0: Never change yaw
  - 1: Face next waypoint
  - 2: Face next waypoint except RTL
  - 3: Face along GPS course
- **Default**: 1
- **Description**: Autopilot yaw control during missions and RTL

**DISARM_DELAY** - Auto Disarm Delay
- **Type**: `AP_Int8`
- **Units**: seconds
- **Range**: 0-127 seconds
- **Default**: 10 seconds
- **Description**: Delay before automatic disarm after landing detection. Zero disables auto disarm.

## ParametersG2 Extended Configuration

The ParametersG2 class provides extended parameter storage for advanced features and newer functionality:

### Advanced Navigation

**WP_NAVALT_MIN** - Waypoint Navigation Minimum Altitude
- **Type**: `AP_Float`
- **Units**: meters
- **Description**: Altitude at which navigation control starts during takeoff

### RC Channel Configuration

**RC_CHANNELS** - RC Channel Configuration
- **Type**: `RC_Channels_Copter`
- **Description**: Comprehensive RC input configuration including channel mapping, auxiliary functions, and failsafe settings

### Servo Control

**SERVO_CHANNELS** - Servo Channel Configuration  
- **Type**: `SRV_Channels`
- **Description**: Servo output configuration and range management

### Advanced Mode Options

**AUTO_OPTIONS** - Auto Mode Options (Bitmask)
- **Bit 0**: Allow Arming - Permits arming in Auto mode
- **Bit 1**: Allow Takeoff Without Raising Throttle
- **Bit 2**: Ignore pilot yaw - Disables pilot yaw override
- **Bit 7**: Allow weathervaning - Enables wind alignment

**GUIDED_OPTIONS** - Guided Mode Options (Bitmask)
- **Bit 0**: Allow Arming from Transmitter
- **Bit 2**: Ignore pilot yaw
- **Bit 3**: SetAttitudeTarget interprets Thrust As Thrust
- **Bit 4**: Do not stabilize PositionXY
- **Bit 5**: Do not stabilize VelocityXY
- **Bit 6**: Waypoint navigation for position targets
- **Bit 7**: Allow weathervaning

**RTL_OPTIONS** - RTL Mode Options (Bitmask)
- **Bit 2**: Ignore pilot yaw - Disables pilot yaw control during RTL

**FLIGHT_OPTIONS** - General Flight Options (Bitmask)
- **Bit 0**: Disable thrust loss check
- **Bit 1**: Disable yaw imbalance warning
- **Bit 2**: Release gripper on thrust loss

### Acro Mode Configuration

**ACRO_OPTIONS** - Acro Mode Options (Bitmask)
- **Bit 0**: Air-mode - Enables ATC_THR_MIX_MAN at all times
- **Bit 1**: Rate Loop Only - Disables angle stabilization

**ACRO_THR_MID** - Acro Throttle Mid Point
- **Type**: `AP_Float`
- **Range**: 0.0-1.0
- **Description**: Throttle mid point for acro mode

### Tuning Parameters

**TUNE_MIN/MAX** - Transmitter Tuning Range
- **Type**: `AP_Float`
- **Description**: Minimum and maximum values for real-time parameter tuning via RC transmitter

### Takeoff Configuration

**TAKEOFF_THROTTLE_SLEW_TIME** - Throttle Ramp Time
- **Type**: `AP_Float`
- **Units**: seconds
- **Description**: Throttle ramp time during takeoff

**TAKEOFF_THROTTLE_MAX** - Maximum Takeoff Throttle
- **Type**: `AP_Float`
- **Range**: 0.0-1.0
- **Description**: Maximum throttle during takeoff phase

**TAKEOFF_RPM_MIN/MAX** - Takeoff RPM Limits
- **Type**: `AP_Int16`
- **Units**: RPM
- **Description**: ESC RPM limits during takeoff (requires ESC telemetry)

## Parameter Storage and Migration

### Storage Architecture

The parameter system uses a hierarchical storage approach optimized for embedded systems:

```mermaid
graph TB
    subgraph "Parameter Storage Layout"
        A[EEPROM Header<br/>Magic + Version] --> B[Primary Parameters<br/>16KB Block]
        B --> C[Parameters G2<br/>8KB Block]
        C --> D[Group Objects<br/>Variable Size]
        D --> E[Backup Parameters<br/>16KB Block]
    end
    
    subgraph "Access Patterns"
        F[Boot Time Load] --> G[Runtime Access]
        G --> H[Periodic Save]
        H --> I[Power-down Flush]
    end
    
    B --> F
    C --> F
    D --> F
```

### Version Management

**FORMAT_VERSION** - EEPROM Format Version
- **Type**: `AP_Int16`
- **Current Version**: 120
- **Description**: Incremented when parameter layout changes incompatibly
- **Migration**: Automatic conversion during firmware updates

### Parameter Validation

Parameters undergo multiple validation stages:

1. **Type Validation**: Ensures parameter type matches declaration
2. **Range Validation**: Checks values against defined min/max limits
3. **Consistency Validation**: Verifies related parameter compatibility
4. **Safety Validation**: Applies safety-critical parameter constraints

### Migration Process

When firmware detects a parameter format version mismatch:

1. **Backup Current Parameters**: Save existing configuration
2. **Load Default Values**: Initialize new parameter structure
3. **Migrate Compatible Parameters**: Transfer values with same keys
4. **Apply Conversion Rules**: Transform changed parameter formats
5. **Validate Result**: Ensure migrated configuration is safe
6. **Update Version**: Set new format version number

## Parameter Access Patterns

### Runtime Modification Constraints

| Parameter Category | Runtime Modification | Reboot Required | Safety Constraints |
|-------------------|---------------------|-----------------|-------------------|
| **Flight Control** | Allowed when disarmed | No | Pre-arm checks |
| **Motor Configuration** | Allowed when disarmed | Yes | Critical safety validation |
| **Failsafe Settings** | Allowed always | No | Immediate validation |
| **Navigation** | Allowed when disarmed | No | Range and consistency checks |
| **Logging** | Allowed always | No | Storage space validation |
| **Frame Type** | Allowed when disarmed | Yes | Complete motor reconfiguration |

### Parameter Groups

Parameters are organized into logical groups for efficient access:

| Group Prefix | Description | Library | Key Parameters |
|-------------|-------------|---------|----------------|
| **PILOT_** | Pilot input configuration | Core | THR_FILT, SPEED_UP, ACCEL_Z |
| **RTL_** | Return-to-Launch settings | Core | ALT, SPEED, CONE_SLOPE |
| **FS_** | Failsafe configuration | Core | GCS_ENABLE, THR_ENABLE, EKF_ACTION |
| **FLTMODE** | Flight mode selection | Core | 1-6, _CH, INITIAL_MODE |
| **LAND_** | Landing behavior | Core | SPEED, ALT_LOW, REPOSITION |
| **ARMING_** | Pre-flight checks | AP_Arming | CHECK, REQUIRE, OPTIONS |
| **BATT_** | Battery monitoring | AP_BattMonitor | CAPACITY, LOW_VOLT, CRIT_VOLT |
| **COMPASS_** | Magnetometer settings | AP_Compass | AUTO_ROT, CAL_FIT, ORIENT |

## Safety-Critical Parameter Documentation

### Pre-Flight Parameter Validation

The following parameters undergo mandatory validation during pre-arm checks:

#### Critical Safety Parameters

**FRAME_TYPE / FRAME_CLASS**
- **Safety Impact**: Incorrect motor mixing causes immediate loss of control
- **Validation**: Must match actual vehicle configuration
- **Test Procedure**: Verify motor spin direction and control response before first flight

**ANGLE_MAX**
- **Safety Impact**: Excessive angles may cause unrecoverable attitudes
- **Validation**: Limited to 80 degrees maximum
- **Recommended**: 45 degrees for new pilots, 60 degrees for experienced

**FS_THR_VALUE**
- **Safety Impact**: Incorrect setting prevents failsafe activation
- **Validation**: Must be below normal throttle range
- **Test Procedure**: Verify failsafe triggers with transmitter off

#### Navigation Safety Parameters

**RTL_ALT**
- **Safety Impact**: Insufficient altitude causes obstacle collisions during RTL
- **Validation**: Must exceed highest obstacle by minimum 10 meters
- **Site Survey**: Required for each new flight location

**GPS_HDOP_GOOD**
- **Safety Impact**: Poor GPS accuracy affects all position-dependent modes
- **Validation**: Typically 200 (2.0 HDOP) for safe navigation
- **Weather Impact**: May need adjustment for atmospheric conditions

#### Motor and ESC Parameters

**RC_SPEED**
- **Safety Impact**: Incorrect ESC update rates may cause motor synchronization issues
- **Validation**: Must match ESC capabilities
- **Compatibility**: Verify with ESC documentation before modification

### Emergency Parameter Reset

In case of parameter corruption or unsafe configuration:

1. **Parameter Reset Procedure**:
   ```
   PARAM_RESET_NO_REBOOT = 1  // Reset all parameters to defaults
   ```

2. **Selective Reset**:
   ```
   FRAME_TYPE = -1  // Reset to auto-detect
   ```

3. **Format Reset**:
   ```
   FORMAT_VERSION = 0  // Force complete parameter reload
   ```

## Configuration Examples

### Basic Multirotor Setup

```bash
# Frame Configuration
FRAME_TYPE = 1          # X configuration
FRAME_CLASS = 1         # Quadcopter

# Flight Modes (Conservative)
FLTMODE1 = 0           # Stabilize
FLTMODE2 = 2           # AltHold
FLTMODE3 = 5           # Loiter
FLTMODE4 = 6           # RTL
FLTMODE5 = 9           # Land
FLTMODE6 = 15          # AutoTune

# Safety Configuration
FS_THR_ENABLE = 1      # RC failsafe -> RTL
FS_GCS_ENABLE = 1      # GCS failsafe -> RTL
RTL_ALT = 2000         # 20m RTL altitude
ANGLE_MAX = 4500       # 45 degree max lean
```

### Advanced Autonomous Configuration

```bash
# Extended Navigation
AUTO_OPTIONS = 3       # Allow arming + no throttle takeoff
GUIDED_OPTIONS = 64    # Waypoint navigation
RTL_OPTIONS = 4        # Ignore pilot yaw

# Performance Tuning
PILOT_SPEED_UP = 400   # 4m/s climb rate
PILOT_SPEED_DN = 300   # 3m/s descent rate
RC_SPEED = 400         # 400Hz ESC updates

# Failsafe Options
FS_OPTIONS = 3         # Continue mission on comm loss
FS_EKF_THRESH = 0.6    # Strict EKF monitoring
```

### Competition/Sport Configuration

```bash
# Aggressive Flight Envelope
ANGLE_MAX = 6000       # 60 degree max lean
PILOT_SPEED_UP = 500   # Maximum climb rate
PILOT_ACCEL_Z = 500    # Maximum vertical acceleration

# Acro Mode Setup
ACRO_OPTIONS = 1       # Enable air-mode
ACRO_THR_MID = 0.5     # Mid-point throttle

# Reduced Safety Margins
FS_EKF_THRESH = 1.0    # Relaxed EKF limits
DISARM_DELAY = 0       # Immediate disarm capability
```

## Best Practices

### Parameter Modification Workflow

1. **Pre-Modification Backup**:
   - Export current parameter file via ground control station
   - Document changes with rationale and expected impact

2. **Incremental Changes**:
   - Modify related parameters in groups
   - Test each group before proceeding to next

3. **Validation Testing**:
   - Perform pre-arm checks after each change
   - Verify parameter persistence across power cycles
   - Test failsafe behavior with new settings

4. **Flight Testing Protocol**:
   - Start with conservative flight envelope
   - Gradually expand operational limits
   - Monitor parameter interaction effects

### Parameter Tuning Guidelines

1. **Safety First**:
   - Never modify safety-critical parameters during flight
   - Always test parameter changes in safe environment
   - Maintain known-good configuration backup

2. **Systematic Approach**:
   - Understand parameter interdependencies
   - Document baseline performance before changes
   - Change one parameter group at a time

3. **Performance Monitoring**:
   - Use telemetry to monitor parameter effects
   - Log parameter changes in flight logs
   - Correlate parameter changes with performance metrics

### Common Parameter Issues

| Issue | Symptoms | Common Cause | Solution |
|-------|----------|--------------|----------|
| **Oscillations** | Visible vibrations, poor attitude hold | ANGLE_MAX too high, poor tuning | Reduce max angles, retune PIDs |
| **Poor RTL** | Doesn't return home, crashes | RTL_ALT too low, incorrect RTL_SPEED | Increase altitude, verify speed settings |
| **Failsafe Failures** | No failsafe response | Incorrect FS_THR_VALUE | Verify RC failsafe values with transmitter |
| **Motor Issues** | Wrong spin direction, poor control | Incorrect FRAME_TYPE | Verify frame configuration matches hardware |

## Parameter System Integration

### Ground Control Station Integration

The parameter system integrates with ground control stations through MAVLink parameter protocol:

- **Parameter List**: Complete parameter enumeration with metadata
- **Parameter Get/Set**: Individual parameter access
- **Parameter File Transfer**: Bulk parameter backup/restore
- **Parameter Validation**: Real-time range and type checking

### Mission Planning Integration

Mission-critical parameters affect autonomous flight behavior:

- **Navigation Parameters**: Waypoint speeds, altitude constraints
- **Safety Parameters**: Failsafe behaviors, geofence settings  
- **Performance Parameters**: Climb rates, turn speeds

### Logging Integration

Parameter changes are automatically logged for analysis:

- **Parameter Change Events**: Logged with timestamp and new values
- **Parameter List Snapshots**: Complete parameter state at flight start
- **Validation Failures**: Logged with error descriptions

## Conclusion

The ArduCopter parameter system provides comprehensive configuration control for autonomous multirotor operations. Proper understanding and configuration of these parameters is essential for safe and effective flight operations.

Key considerations for parameter management:

- **Safety First**: Always prioritize safety-critical parameter validation
- **Systematic Approach**: Make incremental changes with thorough testing
- **Documentation**: Maintain records of parameter changes and rationale
- **Backup Strategy**: Always maintain known-good configurations
- **Integration Awareness**: Consider parameter interdependencies and system integration effects

For additional information, consult the ArduCopter documentation wiki and engage with the community forums for specific configuration guidance.

---

*This documentation covers ArduCopter parameter system as implemented in the current codebase. Parameter availability and behavior may vary based on compile-time options and hardware platform.*