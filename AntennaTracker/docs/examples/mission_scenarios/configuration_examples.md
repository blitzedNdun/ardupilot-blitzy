# AntennaTracker Configuration Examples

This document provides comprehensive parameter configuration examples for various AntennaTracker deployment scenarios. Each configuration is designed to optimize tracking performance, ensure safety, and provide reliable operation across different hardware platforms and antenna types.

## Table of Contents

1. [Safety-Critical Parameters](#safety-critical-parameters)
2. [Basic Configuration Examples](#basic-configuration-examples)
3. [Hardware-Specific Configurations](#hardware-specific-configurations)
4. [Servo Calibration Examples](#servo-calibration-examples)
5. [PID Tuning Configurations](#pid-tuning-configurations)
6. [Failsafe Configuration Examples](#failsafe-configuration-examples)
7. [Parameter Validation Procedures](#parameter-validation-procedures)

## Safety-Critical Parameters

### Critical Safety Ranges and Validation

The following parameters require careful validation to ensure safe antenna tracker operation:

#### Mechanical Range Limits
```bash
# WARNING: Exceeding these limits may cause mechanical damage
PITCH_MIN     -90      # Absolute minimum: -90 degrees (pointing straight down)
PITCH_MAX      90      # Absolute maximum: 90 degrees (pointing straight up)
YAW_RANGE     360      # Total yaw range in degrees (0-360)

# SAFETY NOTE: Always verify mechanical limits before setting these parameters
# Test servo movement manually at low power before full operation
```

#### Servo Speed Limits
```bash
# WARNING: Excessive slew rates may cause servo damage or tracking instability
YAW_SLEW_TIME    2.0   # Time for full yaw rotation (0-20 seconds)
PITCH_SLEW_TIME  2.0   # Time for full pitch rotation (0-20 seconds)

# SAFETY NOTE: Values below 1.0 second may cause servo overheating
# Start with conservative values and reduce gradually while monitoring servo temperature
```

#### Distance Safety Parameters
```bash
# CRITICAL: Prevents tracking of targets that are too close
DISTANCE_MIN     5     # Minimum tracking distance in meters (0-100)

# SAFETY IMPLICATION: Tracking very close targets may cause:
# - Rapid servo movements that could damage mechanical components
# - Loss of GPS accuracy affecting tracking precision
# - Potential collision if tracker is vehicle-mounted
```

## Basic Configuration Examples

### Standard Ground Station Tracker

This configuration is suitable for fixed ground installations tracking aircraft or UAVs:

```bash
# Basic Operation Parameters
INITIAL_MODE      10    # AUTO mode - begin tracking immediately
SYSID_TARGET       1    # Track vehicle with MAVLink system ID 1 (0 = auto-detect)
MAV_UPDATE_RATE    4    # Update rate from vehicle (1-10 Hz)

# Position Configuration
START_LATITUDE   40.7128    # Initial latitude (New York example)
START_LONGITUDE -74.0060    # Initial longitude (set to your location)
ALT_SOURCE            0     # Use barometer for altitude reference

# Servo Configuration
SERVO_YAW_TYPE        0     # Position servo type
SERVO_PITCH_TYPE      0     # Position servo type
STARTUP_DELAY         1.0   # 1 second delay before first movement

# Range and Speed Limits
YAW_RANGE           360     # Full rotation capability
PITCH_MIN           -10     # Limit downward pointing (horizon safety)
PITCH_MAX            90     # Allow full upward pointing
YAW_SLEW_TIME         3     # Conservative speed for accuracy
PITCH_SLEW_TIME       2     # Faster pitch response

# Trim Adjustments (fine-tuning after installation)
YAW_TRIM              0     # Compass alignment correction (-10 to +10 degrees)
PITCH_TRIM            0     # Barometer/altitude correction (-10 to +10 degrees)
```

### Mobile Vehicle Tracker

Configuration for antenna trackers mounted on moving vehicles:

```bash
# Vehicle Operation Parameters
INITIAL_MODE      10    # AUTO mode for continuous tracking
SYSID_TARGET       0    # Auto-detect target (multiple vehicle environments)
MAV_UPDATE_RATE    5    # Higher update rate for mobile operations

# Dynamic Position Handling
ALT_SOURCE         2    # GPS vehicle only (ignore tracker barometer)
DISTANCE_MIN      10    # Larger safety margin for mobile operations

# Servo Configuration for Mobile Environment
SERVO_YAW_TYPE     0    # Position servo (most common for vehicle mount)
SERVO_PITCH_TYPE   0    # Position servo
STARTUP_DELAY      2.0  # Longer delay for vehicle startup sequence

# Conservative Mechanical Limits for Mobile Use
YAW_RANGE        270    # Reduced range to avoid mechanical interference
PITCH_MIN        -45    # Limited downward range (vehicle body clearance)
PITCH_MAX         60    # Reduced upward range (aerodynamic considerations)

# Slower Movement for Stability
YAW_SLEW_TIME      4    # Slower for stability on moving platform
PITCH_SLEW_TIME    3    # Slower for mechanical protection
MIN_REVERSE_TIME   2    # Longer reverse time for mobile stability
```

## Hardware-Specific Configurations

### HS-645MG Servo Configuration

High-torque servo configuration for heavy antenna systems:

```bash
# Servo Range Calibration (Source: AntennaTracker/servos.cpp)
# For HS-645MG servos driving 2:1 geared antenna system:

# RC Channel 1 (Yaw) Configuration
RC1_MIN      680     # Minimum PWM for full counter-clockwise
RC1_MAX     2380     # Maximum PWM for full clockwise  
RC1_TRIM    1530     # Center position PWM
RC1_REV       -1     # Reverse if large PWM drives counter-clockwise

# RC Channel 2 (Pitch) Configuration  
RC2_MIN      640     # Minimum PWM for full downward tilt
RC2_MAX     2540     # Maximum PWM for full upward tilt
RC2_TRIM    1590     # Center position (horizon)
RC2_REV       -1     # Reverse if increasing PWM points down

# WARNING: These values are specific to HS-645MG servos
# Always verify servo movement direction and range before operation
# Incorrect values may cause mechanical damage or tracking errors
```

### Continuous Rotation Servo Setup

Configuration for continuous rotation servos (360-degree yaw capability):

```bash
# Servo Type Configuration
SERVO_YAW_TYPE       2    # Continuous rotation servo
SERVO_PITCH_TYPE     0    # Standard position servo for pitch

# Continuous Rotation Parameters
YAW_RANGE          360    # Full rotation capability
ONOFF_YAW_RATE      10    # Rotation rate in degrees/second
ONOFF_YAW_MINT     0.2    # Minimum movement time (prevents jitter)

# Position Servo for Pitch
PITCH_MIN          -90    # Full downward range
PITCH_MAX           90    # Full upward range
ONOFF_PITCH_RATE     2    # Conservative pitch rate
ONOFF_PITCH_MINT   0.15   # Minimum pitch movement time

# SAFETY NOTE: Continuous rotation servos require careful calibration
# Test rotation limits to prevent cable tangling or mechanical interference
```

### On/Off Servo Configuration

Binary servo control for simple tracking systems:

```bash
# Servo Control Types
SERVO_YAW_TYPE       1    # On/Off control
SERVO_PITCH_TYPE     1    # On/Off control

# Movement Parameters
ONOFF_YAW_RATE       9.0  # Degrees per second yaw rate
ONOFF_PITCH_RATE     1.0  # Degrees per second pitch rate
ONOFF_YAW_MINT       0.1  # Minimum yaw movement time
ONOFF_PITCH_MINT     0.1  # Minimum pitch movement time

# Range Configuration
YAW_RANGE          180    # Limited range for on/off systems
PITCH_MIN          -45    # Conservative pitch limits
PITCH_MAX           45    # Conservative pitch limits

# SAFETY WARNING: On/off servos provide less precise control
# Use only for applications where precise tracking is not critical
# Monitor servo heating as on/off control can cause continuous movement
```

## Servo Calibration Examples

### Step-by-Step Servo Calibration Procedure

#### Phase 1: Safety Preparation
```bash
# 1. Power down system and manually verify servo range
# 2. Check for mechanical obstructions or cable interference
# 3. Set conservative parameters for initial testing

SERVO_YAW_TYPE      0    # Position servo
SERVO_PITCH_TYPE    0    # Position servo
YAW_SLEW_TIME      10    # Very slow for testing
PITCH_SLEW_TIME    10    # Very slow for testing
```

#### Phase 2: Range Calibration
```bash
# 3. Set RC channel limits (example for standard servo)
RC1_MIN     1000    # Start conservative
RC1_MAX     2000    # Start conservative  
RC2_MIN     1000    # Start conservative
RC2_MAX     2000    # Start conservative

# 4. Gradually extend range while monitoring mechanical limits
# Increase RC1_MIN/MAX and RC2_MIN/MAX until full mechanical range achieved
# NEVER exceed mechanical limits - damage will result
```

#### Phase 3: Direction Verification
```bash
# 5. Test servo direction and set reversal if needed
RC1_REV      1      # Normal direction first
RC2_REV      1      # Normal direction first

# If yaw moves opposite to expected direction:
RC1_REV     -1      # Reverse yaw servo

# If pitch moves opposite to expected direction:  
RC2_REV     -1      # Reverse pitch servo
```

#### Phase 4: Performance Tuning
```bash
# 6. Optimize movement speed after mechanical setup complete
YAW_SLEW_TIME       3    # Faster but safe
PITCH_SLEW_TIME     2    # Faster but safe

# 7. Final range verification
YAW_RANGE         360    # Or actual mechanical limit
PITCH_MIN         -90    # Or actual mechanical limit
PITCH_MAX          90    # Or actual mechanical limit
```

## PID Tuning Configurations

### Conservative PID Settings (Recommended Starting Point)

```bash
# Pitch PID Controller (PITCH2SRV_*)
PITCH2SRV_P      0.100   # Proportional gain - start low
PITCH2SRV_I      0.020   # Integral gain - minimal for stability  
PITCH2SRV_D      0.000   # Derivative gain - start at zero
PITCH2SRV_IMAX   4000    # Integral limit - prevent windup
PITCH2SRV_FF     0.000   # Feed-forward - typically not needed

# Yaw PID Controller (YAW2SRV_*)  
YAW2SRV_P        0.100   # Proportional gain - start low
YAW2SRV_I        0.020   # Integral gain - minimal for stability
YAW2SRV_D        0.000   # Derivative gain - start at zero  
YAW2SRV_IMAX     4000    # Integral limit - prevent windup
YAW2SRV_FF       0.000   # Feed-forward - typically not needed

# SAFETY NOTE: Always start with low PID gains
# High gains can cause servo oscillation, overheating, or mechanical damage
```

### High-Performance PID Tuning

For systems requiring precise tracking with minimal lag:

```bash
# Pitch PID Controller - Tuned for Performance
PITCH2SRV_P      0.300   # Higher P gain for responsiveness
PITCH2SRV_I      0.050   # Moderate I gain to eliminate steady-state error
PITCH2SRV_D      0.010   # Small D gain to reduce overshoot
PITCH2SRV_IMAX   2000    # Lower integral limit for stability
PITCH2SRV_FF     0.020   # Small feed-forward for faster response

# Yaw PID Controller - Tuned for Performance  
YAW2SRV_P        0.250   # Higher P gain for responsiveness
YAW2SRV_I        0.040   # Moderate I gain 
YAW2SRV_D        0.008   # Small D gain to reduce overshoot
YAW2SRV_IMAX     2000    # Lower integral limit for stability
YAW2SRV_FF       0.015   # Small feed-forward for faster response

# Filter Settings for High Performance
PITCH2SRV_FLTT    20     # Target filter frequency (Hz)
PITCH2SRV_FLTE    50     # Error filter frequency (Hz)  
PITCH2SRV_FLTD    30     # Derivative filter frequency (Hz)

YAW2SRV_FLTT      15     # Target filter frequency (Hz)
YAW2SRV_FLTE      40     # Error filter frequency (Hz)
YAW2SRV_FLTD      25     # Derivative filter frequency (Hz)

# WARNING: High-performance tuning requires careful testing
# Monitor for servo heating, oscillation, or mechanical stress
# Reduce gains if any instability is observed
```

### PID Tuning Procedure

#### Step 1: Establish Baseline
```bash
# Reset all PID values to conservative baseline
PITCH2SRV_P      0.050   # Very low P gain
PITCH2SRV_I      0.000   # No integral action initially
PITCH2SRV_D      0.000   # No derivative action initially

YAW2SRV_P        0.050   # Very low P gain  
YAW2SRV_I        0.000   # No integral action initially
YAW2SRV_D        0.000   # No derivative action initially
```

#### Step 2: Tune Proportional Gain
```bash
# Gradually increase P gain until system responds well to step inputs
# Symptoms of excessive P gain:
# - Servo oscillation around target
# - Overshoot of target position
# - Mechanical vibration or noise

# Typical final P values: 0.1 to 0.5
# Heavy antennas may require lower values
# Light antennas may allow higher values
```

#### Step 3: Add Integral Action
```bash
# Add small amount of integral gain to eliminate steady-state error
# Start with I = P/10 and adjust as needed
# Symptoms of excessive I gain:
# - Slow oscillation around target
# - System becomes unstable after steady tracking
# - Windup during large tracking movements

# Set IMAX to prevent integral windup
# Typical IMAX values: 2000-4000 (servo output units)
```

#### Step 4: Add Derivative Action (If Required)
```bash
# Add derivative gain only if system overshoots target
# Start with D = P/20 and adjust carefully
# Symptoms of excessive D gain:
# - High-frequency oscillation
# - Servo heating due to rapid movements
# - System becomes sensitive to noise

# Note: Many antenna trackers work well with D = 0
```

## Failsafe Configuration Examples

### Basic Failsafe Configuration

```bash
# Target Loss Handling
SYSID_TARGET       1     # Specific vehicle ID (0 = any vehicle)
INITIAL_MODE      10     # AUTO mode - tracks when target available

# Timeout Configuration  
# (Failsafe behavior controlled by INITIAL_MODE and tracking timeout)
# Default timeout: 5 seconds without position updates

# Position Safety Limits
DISTANCE_MIN       5     # Don't track targets closer than 5m
PITCH_MIN        -10     # Limit downward pointing for safety
PITCH_MAX         85     # Limit upward pointing (leave margin for errors)

# FAILSAFE BEHAVIOR:
# - When target lost: Tracker stops moving, maintains last position
# - When target regained: Tracking resumes automatically
# - No aggressive movements during failsafe conditions
```

### Advanced Failsafe Configuration

```bash
# Multi-Vehicle Environment Failsafe
SYSID_TARGET       0     # Auto-detect (track any valid vehicle)
AUTO_OPTIONS       1     # Scan for unknown target when none detected

# Scan Mode Parameters for Target Search
SCAN_SPEED_YAW     2     # Conservative scan speed (deg/s)
SCAN_SPEED_PIT     1     # Slow pitch scan for thorough search

# Mechanical Protection During Failsafe
YAW_SLEW_TIME      5     # Slower movement during scan mode
PITCH_SLEW_TIME    4     # Slower movement during scan mode
MIN_REVERSE_TIME   3     # Longer reverse time for scan stability

# Safe Position During Initialization
START_LATITUDE   40.7128  # Known safe position coordinates
START_LONGITUDE -74.0060  # (Replace with your location)
STARTUP_DELAY      3.0    # Longer delay for system stabilization

# ADVANCED FAILSAFE BEHAVIOR:
# - Target loss: Enter scan mode to search for targets
# - Multiple targets: Track strongest signal or closest target
# - System startup: Move to safe position before beginning operations
# - Communication loss: Maintain current position (no wild movements)
```

### Emergency Stop Configuration

```bash
# Emergency Mode Configuration
INITIAL_MODE       1     # STOP mode (servo hold position)
SAFE_DISARM_PWM    1     # Output trim PWM when disarmed/stopped

# Servo Safety During Emergency
YAW_SLEW_TIME     20     # Very slow movement only
PITCH_SLEW_TIME   20     # Very slow movement only
STARTUP_DELAY     10     # Long delay before any movement

# Mechanical Limits for Emergency Operation
YAW_RANGE        180     # Reduced range to prevent damage
PITCH_MIN          0     # No downward pointing during emergency
PITCH_MAX         45     # Limited upward range

# EMERGENCY STOP BEHAVIOR:
# - Tracker holds current position
# - No automatic tracking movements
# - Servo outputs remain at trim/safe positions
# - Manual mode changes required to resume operation
```

## Parameter Validation Procedures

### Pre-Flight Parameter Validation Checklist

#### Critical Safety Parameters
```bash
# 1. Verify mechanical range limits
# WARNING: Incorrect limits can cause mechanical damage
echo "Checking mechanical limits..."
echo "PITCH_MIN: $PITCH_MIN (must be >= -90)"
echo "PITCH_MAX: $PITCH_MAX (must be <= 90)"  
echo "YAW_RANGE: $YAW_RANGE (must be <= 360)"

# Validation ranges:
# PITCH_MIN: -90 to 0 degrees (negative values point down)
# PITCH_MAX: 0 to 90 degrees (positive values point up)  
# YAW_RANGE: 0 to 360 degrees (total rotation capability)
```

#### Servo Configuration Validation
```bash
# 2. Verify servo PWM ranges
echo "Checking servo PWM configuration..."
echo "RC1_MIN: $RC1_MIN (typical range: 600-1400)"
echo "RC1_MAX: $RC1_MAX (typical range: 1600-2400)"
echo "RC2_MIN: $RC2_MIN (typical range: 600-1400)"  
echo "RC2_MAX: $RC2_MAX (typical range: 1600-2400)"

# WARNING: Values outside typical ranges may indicate:
# - Incorrect servo type selection
# - Mechanical binding or obstruction
# - Servo specification mismatch
```

#### PID Parameter Safety Check
```bash
# 3. Verify PID parameters are within safe ranges
echo "Checking PID parameter safety..."
echo "PITCH2SRV_P: $PITCH2SRV_P (recommend: 0.05-0.5)"
echo "YAW2SRV_P: $YAW2SRV_P (recommend: 0.05-0.5)"
echo "PITCH2SRV_IMAX: $PITCH2SRV_IMAX (recommend: 1000-4000)"
echo "YAW2SRV_IMAX: $YAW2SRV_IMAX (recommend: 1000-4000)"

# WARNING: Excessive PID gains can cause:
# - Servo oscillation and overheating
# - Mechanical stress and wear
# - Tracking instability
```

### Parameter Consistency Validation

#### Servo Type and Configuration Consistency
```bash
# Validate servo type matches configuration parameters
if [ "$SERVO_YAW_TYPE" -eq 0 ]; then
    echo "Position yaw servo - verify RC1_MIN/MAX set correctly"
elif [ "$SERVO_YAW_TYPE" -eq 1 ]; then  
    echo "On/off yaw servo - verify ONOFF_YAW_RATE and ONOFF_YAW_MINT"
elif [ "$SERVO_YAW_TYPE" -eq 2 ]; then
    echo "Continuous rotation yaw servo - verify YAW_RANGE = 360"
fi

if [ "$SERVO_PITCH_TYPE" -eq 0 ]; then
    echo "Position pitch servo - verify RC2_MIN/MAX set correctly"
elif [ "$SERVO_PITCH_TYPE" -eq 1 ]; then
    echo "On/off pitch servo - verify ONOFF_PITCH_RATE and ONOFF_PITCH_MINT"  
elif [ "$SERVO_PITCH_TYPE" -eq 2 ]; then
    echo "Continuous rotation pitch servo - unusual configuration"
fi
```

#### Tracking Parameter Validation  
```bash
# Validate tracking parameters make sense together
if [ "$DISTANCE_MIN" -gt 100 ]; then
    echo "WARNING: DISTANCE_MIN very large - may prevent tracking"
fi

if [ "$MAV_UPDATE_RATE" -gt 10 ]; then
    echo "WARNING: MAV_UPDATE_RATE > 10 Hz may overload system"
fi

if [ "$SYSID_TARGET" -eq 0 ]; then
    echo "Auto-detect mode - ensure only one target vehicle active"
fi
```

### Operational Validation Tests

#### Servo Movement Test
```bash
# Test servo movement in all directions
echo "Testing servo movement - verify no mechanical binding"
echo "1. Test yaw servo through full range"
echo "2. Test pitch servo through full range"  
echo "3. Verify no cable interference or mechanical obstruction"
echo "4. Check servo temperature after movement test"
```

#### Tracking Accuracy Test
```bash
# Test tracking accuracy with known target positions
echo "Tracking accuracy validation:"
echo "1. Place target at known position relative to tracker"
echo "2. Verify tracker points correctly at target"
echo "3. Move target to different positions and verify tracking"
echo "4. Check tracking accuracy within acceptable tolerance"
```

#### Failsafe Behavior Test
```bash
# Test failsafe behavior
echo "Failsafe behavior validation:"
echo "1. Simulate target loss - verify tracker behavior"
echo "2. Test communication interruption - verify safe operation"
echo "3. Validate scan mode operation if configured"
echo "4. Test emergency stop mode if configured"
```

## Safety Warnings and Critical Notes

### ⚠️ CRITICAL SAFETY WARNINGS

1. **Mechanical Limits**: Never exceed the mechanical range of your antenna system. Incorrect PITCH_MIN, PITCH_MAX, or YAW_RANGE parameters can cause immediate mechanical damage.

2. **Servo Heating**: Monitor servo temperature during operation. Excessive PID gains, continuous movement, or mechanical binding can cause servo overheating and failure.

3. **Power Requirements**: Ensure adequate power supply for servo operation. Voltage drops during high-torque movements can cause system resets or servo damage.

4. **RF Safety**: When tracking active transmitters, be aware of RF exposure limits and antenna pointing direction relative to personnel.

5. **Weather Protection**: Protect antenna tracker electronics from moisture, temperature extremes, and physical damage. Use appropriate enclosures for outdoor installations.

### 📋 PRE-OPERATION CHECKLIST

- [ ] Verify all mechanical range limits set correctly
- [ ] Test servo movement manually at low power
- [ ] Confirm servo direction matches expected movement
- [ ] Validate PID gains start at conservative values
- [ ] Test failsafe behavior before operational use
- [ ] Check power supply capacity and voltage stability
- [ ] Verify target vehicle MAVLink system ID configuration
- [ ] Test tracking accuracy with known reference positions

### 🔧 MAINTENANCE REQUIREMENTS

- **Daily**: Check servo temperature and mechanical operation
- **Weekly**: Verify tracking accuracy and parameter settings
- **Monthly**: Inspect mechanical components for wear or damage
- **Quarterly**: Review and update failsafe configurations
- **Annually**: Complete servo calibration and PID re-tuning

---

**Note**: This documentation is based on AntennaTracker firmware analysis and represents comprehensive parameter configurations for safe and effective operation. Always refer to the latest firmware documentation and perform thorough testing before operational deployment.

**Reference Source Files**:
- `AntennaTracker/Parameters.cpp` - Complete parameter definitions with @Param documentation
- `AntennaTracker/servos.cpp` - Servo control implementation and calibration guidance
- `AntennaTracker/config.h` - Default values and safety constants