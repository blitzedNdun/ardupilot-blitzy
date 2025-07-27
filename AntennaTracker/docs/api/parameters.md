# AntennaTracker Parameter System API

## Overview

The AntennaTracker parameter system provides comprehensive configuration management for antenna tracking systems, enabling precise control of servo movements, target tracking behavior, and system safety features. The system supports automatic target tracking, manual control, and scan modes with configurable PID controllers for both pitch and yaw axes.

**Source: AntennaTracker/Parameters.h, AntennaTracker/Parameters.cpp**

## Parameters Class Architecture

### Class Definition

```cpp
class Parameters {
public:
    static const uint16_t k_format_version = 1;
    
    // Core parameter members
    AP_Int16 format_version;
    AP_Int16 sysid_target;
    AP_Float yaw_slew_time;
    AP_Float pitch_slew_time;
    // ... (35+ configurable parameters)
    
    // PID Controllers
    AC_PID pidPitch2Srv;
    AC_PID pidYaw2Srv;
};
```

### Key Features

- **EEPROM Persistence**: All parameters stored in non-volatile memory with checksums
- **Schema Versioning**: Automatic parameter migration via `k_format_version`
- **Type Safety**: Strongly typed parameters with automatic validation
- **Range Checking**: Built-in parameter validation prevents invalid configurations
- **Hot Updates**: Most parameters can be modified during operation

## EEPROM Schema and Versioning

### Format Version Management

**Critical Safety Note**: The `k_format_version` parameter controls EEPROM compatibility and should only be changed when parameter meanings change or enum values are modified.

```cpp
/**
 * Schema Version Control
 * 
 * Current Version: 1
 * 
 * Change this value ONLY when:
 * 1. Existing parameter meanings change
 * 2. k_param_* enum values change
 * 
 * DO NOT change for new parameter additions
 * Changes force ALL users to reload parameters
 */
static const uint16_t k_format_version = 1;
```

### Parameter Key Mapping

The system uses compile-time generated keys for efficient parameter access:

| Key Range | Purpose | Parameters |
|-----------|---------|------------|
| 0-99 | Core System | Format version, system ID, deprecated items |
| 100-199 | Communication | GCS configuration, serial settings |
| 200-299 | Control System | Servo configuration, PID controllers |
| 220-254 | Mission Data | Waypoints, commands, special functions |

### Migration Process

When `k_format_version` changes, the system automatically:
1. Detects incompatible EEPROM data
2. Resets parameters to factory defaults
3. Preserves critical settings where possible
4. Logs migration events for troubleshooting

## Core System Parameters

### System Identification

#### SYSID_TARGET
- **Type**: `AP_Int16`
- **Range**: 1-255
- **Default**: 0 (auto-detect)
- **Units**: None
- **Description**: MAVLink system identifier of the target vehicle being tracked. Set to 0 for automatic detection or match the target vehicle's `MAV_SYSID` parameter.
- **Safety Impact**: **CRITICAL** - Incorrect setting prevents target acquisition
- **Tuning Guide**: Use 0 for single-vehicle operations; set specific ID for multi-vehicle environments

#### FORMAT_VERSION
- **Type**: `AP_Int16`
- **Range**: Read-only
- **Default**: 1
- **Description**: EEPROM schema version for parameter compatibility checking
- **Safety Impact**: **CRITICAL** - Controls parameter migration behavior
- **Warning**: ⚠️ **Never modify manually** - Changes force complete parameter reset

## Servo Control Parameters

### Movement Rate Control

#### YAW_SLEW_TIME
- **Type**: `AP_Float`
- **Range**: 0-20 seconds
- **Default**: 2.0
- **Units**: seconds
- **Description**: Time required for yaw servo to complete full 360° rotation. Limits maximum servo speed to prevent mechanical stress and improve tracking smoothness.
- **Safety Impact**: **HIGH** - Too low values may damage servos or cause oscillations
- **Tuning Guide**: 
  - Start with 2.0 seconds for standard servos
  - Increase for heavy/slow servos or to reduce mechanical wear
  - Set to 0 for unlimited speed (use with caution)
- **Example**: `2.0` = 180°/second maximum yaw rate

#### PITCH_SLEW_TIME
- **Type**: `AP_Float` 
- **Range**: 0-20 seconds
- **Default**: 2.0
- **Units**: seconds
- **Description**: Time required for pitch servo to complete full range movement. Controls maximum pitch servo speed for smooth tracking and mechanical protection.
- **Safety Impact**: **HIGH** - Excessive speed may cause servo damage or tracking instability
- **Tuning Guide**:
  - Match to yaw slew time for coordinated movement
  - Increase for precision applications requiring smooth motion
  - Consider mechanical load and servo specifications

#### MIN_REVERSE_TIME
- **Type**: `AP_Float`
- **Range**: 0-20 seconds  
- **Default**: 1.0
- **Units**: seconds
- **Description**: Minimum time to apply yaw reversal when reaching servo limits. Ensures complete mechanical reversal for trackers with significant lag or backlash.
- **Safety Impact**: **MEDIUM** - Insufficient time may cause incomplete reversals
- **Tuning Guide**: Increase for systems with mechanical backlash or slow response

### Servo Type Configuration

#### SERVO_PITCH_TYPE
- **Type**: `AP_Int8`
- **Values**: 
  - `0`: Position servo (standard PWM position control)
  - `1`: On/Off servo (discrete movement commands)
  - `2`: Continuous rotation servo
- **Default**: 0 (Position)
- **Description**: Defines the pitch servo control method and movement characteristics
- **Safety Impact**: **CRITICAL** - Incorrect setting prevents proper pitch control
- **Configuration Examples**:
  - **Position**: Standard hobby servos with 0-180° range
  - **On/Off**: Relay-controlled motor systems
  - **Continuous**: Modified servos for unlimited rotation

#### SERVO_YAW_TYPE
- **Type**: `AP_Int8`
- **Values**: Same as SERVO_PITCH_TYPE
- **Default**: 0 (Position)
- **Description**: Defines the yaw servo control method and movement characteristics
- **Safety Impact**: **CRITICAL** - Must match actual servo hardware configuration

### On/Off Servo Parameters

#### ONOFF_YAW_RATE
- **Type**: `AP_Float`
- **Range**: 0-50 deg/s
- **Default**: 9.0
- **Units**: degrees/second
- **Description**: Rotation rate for on/off yaw servos. Only applicable when `SERVO_YAW_TYPE = 1`
- **Tuning Guide**: Match to actual mechanical system capabilities

#### ONOFF_PITCH_RATE  
- **Type**: `AP_Float`
- **Range**: 0-50 deg/s
- **Default**: 1.0
- **Units**: degrees/second
- **Description**: Movement rate for on/off pitch servos
- **Note**: Lower default reflects typical pitch system limitations

#### ONOFF_YAW_MINT
- **Type**: `AP_Float`
- **Range**: 0-2 seconds
- **Default**: 0.1
- **Units**: seconds
- **Description**: Minimum activation time for yaw on/off servos to ensure reliable movement
- **Tuning Guide**: Increase for slow-responding mechanical systems

#### ONOFF_PITCH_MINT
- **Type**: `AP_Float`
- **Range**: 0-2 seconds  
- **Default**: 0.1
- **Units**: seconds
- **Description**: Minimum activation time for pitch on/off servos

## Position and Navigation Parameters

### Home Position Configuration

#### START_LATITUDE
- **Type**: `AP_Float`
- **Range**: -90 to 90 degrees
- **Default**: 0.0
- **Units**: degrees
- **Description**: Initial tracker latitude before GPS lock acquisition. Enables operation without GPS or provides fallback position for stationary installations.
- **Safety Impact**: **HIGH** - Incorrect position affects tracking accuracy until GPS lock
- **Configuration**: Set to actual tracker location in decimal degrees
- **Example**: `37.123456` (Silicon Valley)

#### START_LONGITUDE  
- **Type**: `AP_Float`
- **Range**: -180 to 180 degrees
- **Default**: 0.0  
- **Units**: degrees
- **Description**: Initial tracker longitude before GPS lock acquisition
- **Safety Impact**: **HIGH** - Must be paired with correct START_LATITUDE
- **Example**: `-122.123456` (Silicon Valley)

### Tracking Constraints

#### DISTANCE_MIN
- **Type**: `AP_Int16`
- **Range**: 0-100 meters
- **Default**: 5
- **Units**: meters  
- **Description**: Minimum distance to target before tracking begins. Prevents erratic behavior when target is very close to tracker.
- **Safety Impact**: **MEDIUM** - Too low may cause servo oscillations
- **Tuning Guide**: Increase for high-gain servo systems or crowded environments

#### YAW_RANGE
- **Type**: `AP_Int16`
- **Range**: 0-360 degrees
- **Default**: 360
- **Units**: degrees
- **Description**: Total yaw movement range available to tracker. Set to less than 360° for mechanically limited systems.
- **Safety Impact**: **HIGH** - Must not exceed mechanical limits
- **Examples**:
  - `360`: Full rotation capability
  - `180`: Limited rotation (±90° from center)
  - `90`: Restricted movement range

### Altitude Source

#### ALT_SOURCE
- **Type**: `AP_Int8`
- **Values**:
  - `0`: Barometer (tracker altitude)
  - `1`: GPS (tracker altitude)  
  - `2`: GPS vehicle only (assume same altitude)
- **Default**: 0 (Barometer)
- **Description**: Source of altitude information for elevation angle calculations
- **Safety Impact**: **MEDIUM** - Affects tracking accuracy in mountainous terrain
- **Tuning Guide**: Use GPS for accurate absolute altitude, barometer for relative changes

## Pitch Angle Limits

#### PITCH_MIN
- **Type**: `AP_Int16`
- **Range**: -90 to 0 degrees
- **Default**: -90
- **Units**: degrees
- **Description**: Minimum (most downward) pitch angle limit
- **Safety Impact**: **CRITICAL** - Must respect mechanical servo limits
- **Warning**: ⚠️ Exceeding mechanical limits can damage servos

#### PITCH_MAX
- **Type**: `AP_Int16`
- **Range**: 0 to 90 degrees  
- **Default**: 90
- **Units**: degrees
- **Description**: Maximum (most upward) pitch angle limit
- **Safety Impact**: **CRITICAL** - Must respect mechanical servo limits

## Trim and Calibration Parameters

### Axis Trim Values

#### YAW_TRIM
- **Type**: `AP_Float`
- **Range**: -10 to 10 degrees
- **Default**: 0.0
- **Units**: degrees
- **Description**: Yaw offset adjustment for compass calibration errors or mechanical misalignment
- **Safety Impact**: **LOW** - Compensates for minor errors
- **Tuning Guide**: Adjust if tracker consistently points slightly off-target

#### PITCH_TRIM
- **Type**: `AP_Float`
- **Range**: -10 to 10 degrees
- **Default**: 0.0
- **Units**: degrees  
- **Description**: Pitch offset adjustment for barometer calibration errors or mechanical misalignment
- **Safety Impact**: **LOW** - Compensates for systematic elevation errors

### System Timing

#### STARTUP_DELAY
- **Type**: `AP_Float`
- **Range**: 0-10 seconds
- **Default**: 0.0
- **Units**: seconds
- **Description**: Delay before first servo movement from trim position on startup. Allows servos to stabilize and prevents initial movement glitches.
- **Tuning Guide**: Increase for slow-initializing servo systems

## Scan Mode Parameters

### Scan Speed Control

#### SCAN_SPEED_YAW
- **Type**: `AP_Int16`
- **Range**: 0-100 deg/s
- **Default**: 2
- **Units**: degrees/second
- **Description**: Yaw rotation speed during SCAN mode operation for target search
- **Safety Impact**: **LOW** - Higher speeds reduce search time but may miss targets
- **Tuning Guide**: Balance between search speed and target detection reliability

#### SCAN_SPEED_PIT
- **Type**: `AP_Int16`
- **Range**: 0-100 deg/s
- **Default**: 5
- **Units**: degrees/second
- **Description**: Pitch movement speed during SCAN mode operation
- **Note**: Higher default reflects typical scan pattern requirements

## Communication Parameters

### MAVLink Configuration

#### MAV_UPDATE_RATE
- **Type**: `AP_Int8`
- **Range**: 1-10 Hz
- **Default**: 1
- **Units**: Hz
- **Description**: Rate at which MAVLink position and barometric data is processed
- **Safety Impact**: **MEDIUM** - Higher rates improve tracking responsiveness but increase CPU load
- **Tuning Guide**: Increase for fast-moving targets, decrease for bandwidth-limited links

## Mode and Safety Parameters

### Operating Mode

#### INITIAL_MODE
- **Type**: `AP_Int8`
- **Values**:
  - `0`: MANUAL (manual control via RC)
  - `1`: STOP (servos hold position)
  - `2`: SCAN (search pattern)
  - `10`: AUTO (automatic target tracking)
- **Default**: 10 (AUTO)
- **Description**: Mode automatically selected after system initialization
- **Safety Impact**: **HIGH** - Determines initial behavior
- **Configuration**: Set based on intended primary use case

#### SAFE_DISARM_PWM
- **Type**: `AP_Int8`
- **Values**:
  - `0`: Zero PWM output when disarmed
  - `1`: Trim PWM output when disarmed
- **Default**: 0
- **Description**: Servo output behavior when system is disarmed or in stop mode
- **Safety Impact**: **MEDIUM** - Affects servo power consumption and mechanical stress

#### AUTO_OPTIONS
- **Type**: `AP_Int8`
- **Bitmask**:
  - `Bit 0`: Scan for unknown target
- **Default**: 0
- **Description**: Configuration options for AUTO mode behavior
- **Safety Impact**: **LOW** - Modifies target acquisition behavior

## PID Controller Configuration

### Pitch Axis Controller (PITCH2SRV)

The pitch PID controller converts desired pitch angles into servo PWM commands for precise elevation tracking.

**Default Gains**: P=0.2, I=0.0, D=0.05, FF=0.02, IMAX=4000

#### Core PID Parameters

#### PITCH2SRV_P
- **Type**: `AP_Float`
- **Range**: 0.0-3.0
- **Default**: 0.2  
- **Increment**: 0.01
- **Units**: None
- **Description**: Proportional gain converting pitch angle error to servo output. Higher values increase response speed but may cause oscillations.
- **Safety Impact**: **HIGH** - Excessive values cause dangerous oscillations
- **Tuning Process**:
  1. Start with 0.1
  2. Increase until oscillations begin
  3. Reduce by 25-50%
  4. Test with actual tracking scenarios

#### PITCH2SRV_I
- **Type**: `AP_Float`
- **Range**: 0.0-3.0
- **Default**: 0.0
- **Increment**: 0.01
- **Description**: Integral gain correcting long-term pitch angle errors. Eliminates steady-state tracking errors.
- **Safety Impact**: **MEDIUM** - High values may cause windup and instability
- **Tuning Guide**: 
  - Start with 0.0
  - Add small amounts (0.01-0.05) if steady-state errors persist
  - Monitor for integral windup

#### PITCH2SRV_D
- **Type**: `AP_Float`
- **Range**: 0.001-0.1
- **Default**: 0.05
- **Increment**: 0.001
- **Description**: Derivative gain providing damping and improving stability. Opposes rapid changes in pitch error.
- **Safety Impact**: **MEDIUM** - Too high amplifies noise, too low reduces damping
- **Tuning Guide**: Adjust to minimize overshoot and oscillations

#### PITCH2SRV_IMAX
- **Type**: `AP_Float`  
- **Range**: 0-4000
- **Default**: 4000
- **Units**: d% (decidegrees percent)
- **Description**: Maximum servo output contribution from integral term. Prevents integral windup.
- **Safety Impact**: **MEDIUM** - Limits integral authority
- **Tuning Guide**: Set to 25-50% of maximum servo throw

#### Advanced Pitch Controller Parameters

#### PITCH2SRV_FF
- **Type**: `AP_Float`
- **Range**: 0-0.5
- **Default**: 0.02
- **Description**: Feedforward gain for improved tracking performance
- **Tuning Guide**: Increase for faster response, decrease if overshoot occurs

#### PITCH2SRV_FLTT, PITCH2SRV_FLTE, PITCH2SRV_FLTD
- **Type**: `AP_Float`
- **Range**: 1-100 Hz
- **Units**: Hz
- **Description**: Low-pass filter frequencies for target, error, and derivative signals
- **Purpose**: Reduce noise and improve stability
- **Tuning Guide**: Lower frequencies for noisy systems

#### PITCH2SRV_SMAX
- **Type**: `AP_Float` 
- **Range**: 0-200
- **Units**: deg/s
- **Description**: Slew rate limit for combined P and D terms
- **Safety Impact**: **HIGH** - Prevents excessive servo speeds
- **Tuning Guide**: Set to 25% of maximum servo slew rate

### Yaw Axis Controller (YAW2SRV)

The yaw PID controller manages horizontal tracking with identical structure to pitch controller.

**Default Gains**: P=0.2, I=0.0, D=0.05, FF=0.02, IMAX=4000

#### YAW2SRV_P through YAW2SRV_NEF
Parameters follow identical structure to PITCH2SRV with same ranges and descriptions. Tuning procedures are identical but consider:

- **Yaw dynamics**: Typically faster than pitch due to lower mechanical loads
- **Backlash compensation**: May require different I-gain settings
- **Continuous rotation**: For 360° yaw systems, ensure smooth transitions through zero

### PID Tuning Workflow

#### Step-by-Step Tuning Process

1. **Preparation**
   - Ensure mechanical system is properly calibrated
   - Verify servo endpoints and trim settings
   - Test manual mode operation

2. **P-Gain Tuning**
   - Start with P=0.1 for both axes
   - Increase gradually until oscillations appear
   - Back off 25-50% from oscillation threshold
   - Test with slow and fast target movements

3. **D-Gain Tuning**  
   - Start with default D=0.05
   - Increase if overshoot is excessive
   - Decrease if system becomes too aggressive or noisy
   - Monitor for high-frequency oscillations

4. **I-Gain Tuning**
   - Start with I=0.0
   - Add small increments (0.01) only if steady-state errors persist
   - Monitor for integral windup during rapid maneuvers
   - Verify IMAX limits are appropriate

5. **Advanced Parameter Tuning**
   - Adjust filter frequencies for noise rejection
   - Set slew rate limits for servo protection
   - Tune feedforward for improved response

#### Troubleshooting Guide

| Problem | Symptoms | Solution |
|---------|----------|----------|
| **Oscillations** | Rapid back-and-forth movement | Reduce P gain, increase D gain |
| **Slow Response** | Delayed tracking, large lag | Increase P gain, check slew limits |
| **Steady-State Error** | Consistent pointing offset | Add small I gain, check trim values |
| **Overshoot** | Target overshoot on direction changes | Increase D gain, reduce P gain |
| **Noisy Movement** | Jittery servo behavior | Reduce D gain, lower filter frequencies |

## Debug and Analysis Parameters

### PID Tuning Support

#### GCS_PID_MASK
- **Type**: `AP_Int16`
- **Bitmask**:
  - `Bit 0`: Pitch controller tuning messages
  - `Bit 1`: Yaw controller tuning messages
- **Default**: 0 (disabled)
- **Description**: Enables MAVLink PID tuning messages for ground station analysis
- **Usage**: Essential for PID tuning and performance optimization

### Logging Configuration

#### LOG_BITMASK
- **Type**: `AP_Int32`
- **Bitmask**:
  - `0`: ATTITUDE
  - `1`: GPS  
  - `2`: RCIN
  - `3`: IMU
  - `4`: RCOUT
  - `5`: COMPASS
  - `6`: BATTERY
- **Description**: Controls which data types are logged to storage
- **Performance Impact**: Higher logging rates may affect real-time performance on limited hardware

## Parameter Validation and Safety

### Built-in Validation

The parameter system includes automatic validation:

- **Range Checking**: All parameters validated against min/max values
- **Type Safety**: Strong typing prevents invalid data types  
- **Dependency Validation**: Related parameters checked for consistency
- **Default Fallback**: Invalid parameters reset to safe defaults

### Safety Warnings

⚠️ **CRITICAL PARAMETERS** - Incorrect settings may cause hardware damage:
- **PITCH_MIN/PITCH_MAX**: Must respect servo mechanical limits
- **YAW_RANGE**: Must not exceed mechanical rotation capability  
- **SERVO_PITCH_TYPE/SERVO_YAW_TYPE**: Must match actual hardware configuration
- **SYSID_TARGET**: Incorrect setting prevents target tracking

⚠️ **HIGH-IMPACT PARAMETERS** - Affect tracking performance and reliability:
- **Slew time parameters**: Balance speed vs. mechanical stress
- **PID gains**: Improper tuning causes oscillations or poor tracking
- **Position parameters**: Incorrect location affects tracking accuracy

### Parameter Backup and Recovery

**Recommended Practice**:
1. **Backup Parameters**: Save working configurations to files
2. **Document Changes**: Record parameter modifications and reasons
3. **Test Incrementally**: Make small adjustments and verify behavior
4. **Monitor Performance**: Use logging and telemetry to validate changes

## Integration Examples

### Basic Tracking Setup
```
# Essential parameters for basic operation
SYSID_TARGET = 1              # Track vehicle with MAV_SYSID=1
START_LATITUDE = 37.123456    # Tracker location
START_LONGITUDE = -122.123456
SERVO_PITCH_TYPE = 0          # Position servos
SERVO_YAW_TYPE = 0
INITIAL_MODE = 10             # Start in AUTO mode

# Conservative servo settings
YAW_SLEW_TIME = 3.0          # Gentle movements
PITCH_SLEW_TIME = 3.0
DISTANCE_MIN = 10            # Minimum 10m tracking distance
```

### High-Performance Configuration
```
# Aggressive tracking for racing applications
YAW_SLEW_TIME = 0.5          # Fast servo movement
PITCH_SLEW_TIME = 0.5
PITCH2SRV_P = 0.5            # Higher P gains
YAW2SRV_P = 0.5
PITCH2SRV_D = 0.1            # Increased damping
YAW2SRV_D = 0.1
MAV_UPDATE_RATE = 5          # 5Hz MAVLink updates
```

### Scan Mode Setup
```
# Optimized for target search
INITIAL_MODE = 2             # Start in SCAN mode
SCAN_SPEED_YAW = 10         # 10°/s yaw scan
SCAN_SPEED_PIT = 5          # 5°/s pitch scan
AUTO_OPTIONS = 1            # Enable scan in AUTO mode
```

This comprehensive parameter documentation provides the foundation for configuring, tuning, and troubleshooting AntennaTracker systems across diverse applications and hardware configurations.

## References

**Source Files**:
- `AntennaTracker/Parameters.h` - Parameter class definition and structure
- `AntennaTracker/Parameters.cpp` - Parameter definitions with @Param documentation tags
- `libraries/AC_PID/AC_PID.cpp` - PID controller implementation
- `libraries/AP_Param/AP_Param.cpp` - Parameter system core functionality

**Related Documentation**:
- AntennaTracker/docs/api/tracker_class.md - Main tracker class documentation
- ArduPilot Parameter Documentation - System-wide parameter handling
- AC_PID Library Documentation - Advanced PID controller features