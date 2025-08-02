# ArduPilot Attitude Control Tuning Guide

## Overview

This comprehensive guide provides detailed instructions for tuning ArduPilot's attitude control system across all supported vehicle types. The attitude control system is the foundation of stable flight, managing the vehicle's orientation through a cascaded control architecture with inner-loop rate control and outer-loop angle control.

**Safety Warning**: Improper tuning can result in vehicle loss or injury. Always test new parameter values in a safe environment using SITL simulation or with appropriate safety precautions. Start with conservative values and make incremental changes.

## Table of Contents

1. [Control System Architecture](#control-system-architecture)
2. [Parameter Reference](#parameter-reference)
3. [Vehicle-Specific Tuning](#vehicle-specific-tuning)
4. [Step-by-Step Tuning Procedures](#step-by-step-tuning-procedures)
5. [Parameter Interactions and Dependencies](#parameter-interactions-and-dependencies)
6. [Troubleshooting Common Issues](#troubleshooting-common-issues)
7. [Performance Optimization](#performance-optimization)
8. [Safety Considerations](#safety-considerations)

## Control System Architecture

ArduPilot uses a cascaded control architecture with three main layers:

### Control Loop Hierarchy

```
Pilot Input / Autonomous Commands
         ↓
   Angle Controllers (Outer Loop)
    ATC_ANG_RLL_P, ATC_ANG_PIT_P, ATC_ANG_YAW_P
         ↓
   Rate Controllers (Inner Loop)
    ATC_RAT_RLL_PID, ATC_RAT_PIT_PID, ATC_RAT_YAW_PID
         ↓
   Motor Mixing / Servo Output
```

### Update Frequencies

- **Rate Control Loop**: 400-8000Hz (typically 400-1000Hz)
- **Angle Control Loop**: 50-400Hz
- **Position Control Loop**: 50-100Hz (when enabled)

## Parameter Reference

### Core Attitude Control Parameters

#### Angle Controller Parameters

| Parameter | Description | Range | Default | Units | Safety Notes |
|-----------|-------------|-------|---------|-------|--------------|
| `ATC_ANG_RLL_P` | Roll axis angle controller P gain | 3.0-12.0 | 4.5 | - | Higher values increase responsiveness but may cause oscillation |
| `ATC_ANG_PIT_P` | Pitch axis angle controller P gain | 3.0-12.0 | 4.5 | - | Should typically match roll gain for symmetric response |
| `ATC_ANG_YAW_P` | Yaw axis angle controller P gain | 3.0-12.0 | 4.5 | - | Lower values often needed for yaw to prevent overshoot |

**Critical Safety Range**: Never exceed 15.0 for angle P gains as this can cause uncontrollable oscillations.

#### Rate Controller Parameters (Multirotor)

| Parameter | Description | Range | Default | Units | Safety Notes |
|-----------|-------------|-------|---------|-------|--------------|
| `ATC_RAT_RLL_P` | Roll rate controller P gain | 0.01-0.5 | 0.135 | - | Primary tuning parameter for roll response |
| `ATC_RAT_RLL_I` | Roll rate controller I gain | 0.01-2.0 | 0.135 | - | Corrects long-term rate errors |
| `ATC_RAT_RLL_D` | Roll rate controller D gain | 0.0-0.05 | 0.0036 | - | Dampens oscillations, use sparingly |
| `ATC_RAT_RLL_FF` | Roll rate feedforward gain | 0.0-0.5 | 0.0 | - | Improves tracking performance |
| `ATC_RAT_RLL_IMAX` | Roll rate I term maximum | 0.0-1.0 | 0.5 | - | Limits maximum I term output |

#### Angular Velocity Limits

| Parameter | Description | Range | Default | Units | Safety Notes |
|-----------|-------------|-------|---------|-------|--------------|
| `ATC_RATE_R_MAX` | Maximum roll angular velocity | 0-1080 | 0 (disabled) | deg/s | Limits aggressive maneuvers |
| `ATC_RATE_P_MAX` | Maximum pitch angular velocity | 0-1080 | 0 (disabled) | deg/s | Vehicle-dependent safe limits |
| `ATC_RATE_Y_MAX` | Maximum yaw angular velocity | 0-1080 | 0 (disabled) | deg/s | Prevents rapid yaw movements |

#### Acceleration Limits

| Parameter | Description | Range | Default | Units | Safety Notes |
|-----------|-------------|-------|---------|-------|--------------|
| `ATC_ACCEL_R_MAX` | Maximum roll acceleration | 0-180000 | 110000 | cdeg/s/s | Affects aggressiveness of roll response |
| `ATC_ACCEL_P_MAX` | Maximum pitch acceleration | 0-180000 | 110000 | cdeg/s/s | Should match roll for symmetric handling |
| `ATC_ACCEL_Y_MAX` | Maximum yaw acceleration | 0-72000 | 27000 | cdeg/s/s | Lower than roll/pitch for stability |

#### Input Filtering and Response

| Parameter | Description | Range | Default | Units | Safety Notes |
|-----------|-------------|-------|---------|-------|--------------|
| `ATC_INPUT_TC` | Attitude input time constant | 0.0-1.0 | 0.15 | s | Lower = sharper response, higher = softer |
| `ATC_SLEW_YAW` | Yaw target slew rate limit | 500-18000 | 6000 | cdeg/s | Limits rapid yaw target changes |

#### Landing Mode Gain Reduction

| Parameter | Description | Range | Default | Units | Safety Notes |
|-----------|-------------|-------|---------|-------|--------------|
| `ATC_LAND_R_MULT` | Landed roll gain multiplier | 0.25-1.0 | 1.0 | - | Reduces ground oscillations when landed |
| `ATC_LAND_P_MULT` | Landed pitch gain multiplier | 0.25-1.0 | 1.0 | - | Prevents prop wash effects on ground |
| `ATC_LAND_Y_MULT` | Landed yaw gain multiplier | 0.25-1.0 | 1.0 | - | Reduces yaw authority when landed |

#### Advanced Filtering Parameters

| Parameter | Description | Range | Default | Units | Safety Notes |
|-----------|-------------|-------|---------|-------|--------------|
| `ATC_RAT_RLL_FLTT` | Roll rate target filter frequency | 5-100 | 20 | Hz | Lower values smooth control inputs |
| `ATC_RAT_RLL_FLTE` | Roll rate error filter frequency | 0-100 | 2 | Hz | Filters sensor noise in error calculation |
| `ATC_RAT_RLL_FLTD` | Roll rate derivative filter frequency | 5-100 | 20 | Hz | Essential for stable D term operation |

## Vehicle-Specific Tuning

### Multirotor (Copter) Tuning

**Typical Parameter Ranges for Different Frame Sizes:**

#### Small Frames (< 250mm)
- **Angle P Gains**: 6.0-10.0
- **Rate P Gains**: 0.08-0.15
- **Rate I Gains**: 0.08-0.15
- **Rate D Gains**: 0.002-0.008
- **Angular Velocity Limits**: 600-1080 deg/s

#### Medium Frames (250-550mm)
- **Angle P Gains**: 4.5-8.0
- **Rate P Gains**: 0.10-0.20
- **Rate I Gains**: 0.10-0.20
- **Rate D Gains**: 0.003-0.012
- **Angular Velocity Limits**: 360-720 deg/s

#### Large Frames (> 550mm)
- **Angle P Gains**: 3.0-6.0
- **Rate P Gains**: 0.15-0.35
- **Rate I Gains**: 0.15-0.35
- **Rate D Gains**: 0.008-0.025
- **Angular Velocity Limits**: 180-450 deg/s

### Fixed-Wing (Plane) Tuning

Fixed-wing aircraft use different default values optimized for their flight characteristics:

#### Key Differences from Multirotor:
- **Input Time Constant**: 0.2s (softer response)
- **Angle Limit Minimum**: 5.0 degrees
- **Lower acceleration limits**: More gradual control responses

#### Typical Parameter Ranges:
- **Angle P Gains**: 3.0-8.0
- **Roll/Pitch Balance**: Often asymmetric due to aerodynamic effects
- **Yaw Authority**: Significantly reduced compared to multirotor

### Rover Tuning

Ground vehicles require specialized tuning for terrain interaction:

#### Key Considerations:
- **Reduced pitch authority**: Limited by ground contact
- **Yaw emphasis**: Primary steering control
- **Terrain adaptation**: Parameters may need adjustment for different surfaces

### Submarine (Sub) Tuning

Underwater vehicles have unique requirements:

#### Parameter Modifications:
- **Range Extensions**: ATC_ANG_*_P ranges 0.0-12.0 (allows zero gain)
- **Reduced Yaw Range**: ATC_ANG_YAW_P limited to 0.0-6.0
- **Buoyancy Considerations**: Vertical control differs significantly from air vehicles

## Step-by-Step Tuning Procedures

### Initial Setup and Safety Checks

#### Pre-Tuning Checklist

1. **Vehicle Preparation**
   - Ensure proper weight and balance
   - Verify all sensors are calibrated
   - Check motor/servo operation
   - Confirm safe flight area

2. **Parameter Backup**
   ```
   # Save current parameters before tuning
   Ground Control Station → Full Parameter List → Save to File
   ```

3. **SITL Testing** (Recommended)
   ```bash
   # Test parameter changes in simulation first
   sim_vehicle.py -v ArduCopter --console --map
   ```

#### Initial Parameter Assessment

**Step 1: Review Current Settings**
- Check if parameters are at default values
- Identify any previous tuning attempts
- Note any non-standard frame configurations

**Step 2: Set Conservative Starting Values**
```
# Conservative starting points for multirotor
ATC_ANG_RLL_P = 3.5
ATC_ANG_PIT_P = 3.5  
ATC_ANG_YAW_P = 3.5
ATC_RAT_RLL_P = 0.10
ATC_RAT_RLL_I = 0.10
ATC_RAT_RLL_D = 0.003
```

### Angle Controller Tuning (Outer Loop)

#### Phase 1: Basic Angle Response

**Step 1: Test Basic Stability**
1. Arm vehicle in STABILIZE mode
2. Apply gentle roll/pitch inputs
3. Observe vehicle response and recovery
4. Look for oscillations or sluggish response

**Step 2: Tune Roll Angle P Gain**
1. Start with `ATC_ANG_RLL_P = 3.5`
2. Increase in increments of 0.5
3. Test response to input changes
4. Stop increasing when:
   - Response becomes snappy and precise
   - No oscillations occur
   - Vehicle holds attitude accurately

**Warning**: If oscillations develop, immediately reduce the gain by 1.0-2.0 points.

**Step 3: Tune Pitch Angle P Gain**
1. Repeat process for `ATC_ANG_PIT_P`
2. Often matches roll gain for symmetric vehicles
3. May differ for asymmetric frames or payload configurations

**Step 4: Tune Yaw Angle P Gain**
1. Set `ATC_ANG_YAW_P` 10-20% lower than roll/pitch initially
2. Test yaw response to pilot input
3. Increase until response is crisp without overshoot

#### Phase 2: Response Refinement

**Step 1: Input Time Constant Adjustment**
1. Default `ATC_INPUT_TC = 0.15` provides medium response
2. For sharper response: Reduce to 0.10-0.05
3. For smoother response: Increase to 0.20-0.30
4. Match to pilot preference and vehicle capability

**Step 2: Angular Velocity Limits**
```
# Set reasonable limits based on frame size
# Small frame example:
ATC_RATE_R_MAX = 720
ATC_RATE_P_MAX = 720  
ATC_RATE_Y_MAX = 360
```

### Rate Controller Tuning (Inner Loop)

#### Phase 1: Roll Axis Rate Tuning

**Step 1: Initial P Gain Setup**
1. Start with conservative value: `ATC_RAT_RLL_P = 0.10`
2. Perform quick roll inputs in ACRO mode (if confident) or STABILIZE
3. Increase P gain in 0.02 increments
4. Look for:
   - Crisp response to rate commands
   - No high-frequency oscillations
   - Good rate tracking

**Step 2: Add Integral Gain**
1. Set `ATC_RAT_RLL_I = ATC_RAT_RLL_P` (1:1 ratio initially)
2. Test hover performance and wind rejection
3. Adjust if vehicle drifts or has poor disturbance rejection
4. Typical range: 0.5x to 2.0x the P gain

**Step 3: Derivative Gain Tuning**
1. Start with `ATC_RAT_RLL_D = 0.0`
2. Add D gain only if needed for damping
3. Typical values: 0.003-0.012 for most vehicles
4. Monitor for:
   - Reduced oscillations
   - Improved response smoothness
   - No high-frequency noise amplification

**Warning**: Excessive D gain can amplify sensor noise and cause erratic behavior.

#### Phase 2: Pitch and Yaw Rate Tuning

**Step 1: Copy Roll Settings to Pitch**
```
ATC_RAT_PIT_P = ATC_RAT_RLL_P
ATC_RAT_PIT_I = ATC_RAT_RLL_I  
ATC_RAT_PIT_D = ATC_RAT_RLL_D
```

**Step 2: Adjust for Frame Asymmetry**
- Pitch may need different gains for asymmetric frames
- Account for CG location effects
- Consider aerodynamic differences

**Step 3: Yaw Rate Controller**
```
# Yaw typically needs higher gains
ATC_RAT_YAW_P = 1.5-3.0x roll P gain
ATC_RAT_YAW_I = Match P gain initially
ATC_RAT_YAW_D = Usually zero or very small
```

#### Phase 3: Advanced Rate Tuning

**Step 1: Feedforward Tuning**
1. Set `ATC_RAT_RLL_FF = 0.0` initially
2. Add feedforward for improved tracking (0.05-0.15 typical)
3. Test aggressive maneuvers
4. Increase until response is immediate without overshoot

**Step 2: Filter Adjustment**
```
# Typical filter settings
ATC_RAT_RLL_FLTT = 20   # Target filter
ATC_RAT_RLL_FLTE = 2    # Error filter  
ATC_RAT_RLL_FLTD = 20   # Derivative filter
```

**Step 3: I-term Limiting**
```
# Prevent I-term windup
ATC_RAT_RLL_IMAX = 0.5  # 50% maximum authority
```

### Autotune Process

ArduPilot includes an automatic tuning feature that can assist with rate controller tuning:

#### Autotune Setup
1. **Prerequisites**:
   - Vehicle must be stable in STABILIZE mode
   - Good GPS lock for position hold
   - Calm wind conditions (< 5 m/s)
   - Adequate battery for 10-15 minute flight

2. **Autotune Execution**:
   ```
   # Enable autotune mode
   Flight Mode → AUTOTUNE
   
   # Initiate tuning sequence
   Channel 7/8 → High position (if configured)
   ```

3. **Autotune Process**:
   - System performs automated oscillation tests
   - Tests each axis independently
   - Automatically adjusts P, I, and D gains
   - Provides audio feedback on progress

#### Autotune Limitations
- May not work well for all frame types
- Requires stable baseline tuning
- Cannot tune angle controllers (only rate controllers)
- Results may need manual refinement

## Parameter Interactions and Dependencies

### Attitude-Position Control Integration

The attitude control system interacts closely with position control parameters:

#### Vertical Position Control Chain
```
Position Error → PSC_POSZ_P → Velocity Target
Velocity Error → PSC_VELZ_PID → Acceleration Target  
Acceleration Error → PSC_ACCZ_PID → Throttle Output
```

#### Horizontal Position Control Chain
```
Position Error → PSC_POSXY_P → Velocity Target
Velocity Error → PSC_VELXY_PID → Angle Target
Angle Error → ATC_ANG_*_P → Rate Target
Rate Error → ATC_RAT_*_PID → Motor Output
```

### Critical Parameter Dependencies

#### Frame Type Dependencies
| Frame Parameter | Affected Tuning | Considerations |
|----------------|-----------------|----------------|
| `FRAME_TYPE` | All rate gains | Different mixing affects control authority |
| `FRAME_CLASS` | Angle limits | Tricopter, helicopter have unique requirements |
| Motor count | Rate gain scaling | More motors = lower individual motor authority |

#### Sensor Dependencies
| Sensor Parameter | Attitude Impact | Tuning Implications |
|-----------------|----------------|-------------------|
| `IMU_ACCEL_CUTOFF` | Rate controller noise | Lower cutoff may require reduced D gains |
| `IMU_GYRO_CUTOFF` | Angular rate feedback | Affects rate controller stability |
| `AHRS_TRIM_*` | Level reference | Must be set correctly before attitude tuning |

#### Motor/ESC Dependencies
| Motor Parameter | Control Impact | Safety Considerations |
|----------------|----------------|---------------------|
| `MOT_THST_EXPO` | Throttle linearity | Affects vertical control coupling |
| `MOT_SPIN_MIN/MAX` | Control authority | Impacts maximum achievable rates |
| `MOT_PWM_TYPE` | Update rate | DShot enables higher rate control loops |

### Control Loop Coupling Effects

#### Angle-Rate Coupling
- Higher angle P gains demand higher rate controller performance
- Rate controller limitations constrain maximum useful angle gains
- Angle limits affect rate controller saturation behavior

#### Axis Coupling
- Roll-pitch coupling through vehicle dynamics
- Yaw-thrust coupling in multirotor configurations
- Asymmetric loading creates cross-axis effects

## Troubleshooting Common Issues

### Oscillation Problems

#### High-Frequency Oscillations (>5Hz)

**Symptoms:**
- Rapid, small amplitude oscillations
- Visible vibration in vehicle
- High motor temperature
- Poor battery efficiency

**Likely Causes:**
1. **Excessive Rate D Gain**
   - Solution: Reduce `ATC_RAT_*_D` by 50%
   - May need improved vibration damping

2. **Sensor Noise**
   - Check IMU mounting and vibration isolation
   - Verify `INS_ACCEL_FILTER` and `INS_GYRO_FILTER` settings
   - Consider lowering `ATC_RAT_*_FLTD` frequency

3. **Mechanical Issues**
   - Loose props, motor mounts, or frame components
   - Unbalanced propellers
   - Worn bearings or bent motor shafts

**Troubleshooting Steps:**
1. Disable D gains temporarily: `ATC_RAT_*_D = 0`
2. If oscillations stop, gradually re-add D gain
3. If oscillations persist, check mechanical issues
4. Review motor/ESC timing and filtering

#### Medium-Frequency Oscillations (1-5Hz)

**Symptoms:**
- Visible slow oscillations
- Vehicle "bounces" around target attitude
- May worsen with aggressive flying

**Likely Causes:**
1. **Excessive Rate P Gain**
   - Solution: Reduce `ATC_RAT_*_P` by 20-30%
   - Re-tune I gain to match

2. **Insufficient Rate I Gain**
   - Solution: Increase `ATC_RAT_*_I` 
   - Ensure I gain approximately equals P gain

3. **Angle-Rate Gain Mismatch**
   - Very high angle P with low rate gains
   - Solution: Balance angle and rate controller capabilities

**Troubleshooting Steps:**
1. Reduce rate P gains by 25%
2. Test stability and response
3. Adjust angle P gains if needed
4. Re-optimize I gains

#### Low-Frequency Oscillations (<1Hz)

**Symptoms:**
- Slow, large amplitude oscillations
- Vehicle "wallows" in attitude
- Poor disturbance rejection

**Likely Causes:**
1. **Excessive Angle P Gain**
   - Solution: Reduce `ATC_ANG_*_P` by 1-2 points
   - Check if rate controllers can handle demands

2. **Rate Controller Saturation**
   - Angle controller demands exceed rate capability
   - Solution: Increase rate gains or reduce angle gains

3. **Feedforward Issues**
   - Excessive or insufficient feedforward
   - Solution: Adjust `ATC_RAT_*_FF` values

### Response Issues

#### Sluggish Response

**Symptoms:**
- Slow response to pilot input
- Poor tracking of commanded attitudes
- Feels "mushy" or unresponsive

**Likely Causes:**
1. **Low Gains**
   - All controller gains too conservative
   - Solution: Systematically increase gains

2. **Filtering Issues**
   - Excessive input filtering
   - Solution: Reduce `ATC_INPUT_TC` or increase filter frequencies

3. **Control Authority Limits**
   - Motor/servo limits reached
   - Solution: Check `MOT_*` parameters or servo limits

**Troubleshooting Steps:**
1. Increase angle P gains by 1-2 points
2. Test response improvement
3. Increase rate P gains proportionally
4. Verify no control saturation occurs

#### Overshoot and Oscillation

**Symptoms:**
- Vehicle overshoots target attitude
- May oscillate after large input changes
- Aggressive response followed by instability

**Likely Causes:**
1. **Excessive Feedforward**
   - Solution: Reduce `ATC_RAT_*_FF` gains

2. **Insufficient Damping**
   - Needs more D gain or filtering
   - Solution: Add small amount of D gain

3. **I-term Windup**
   - Solution: Reduce `ATC_RAT_*_IMAX` values

### Vehicle-Specific Issues

#### Multirotor Issues

**Toilet Bowl Effect:**
- Vehicle slowly spirals outward in position hold
- Usually indicates compass calibration issues
- May require different yaw tuning approach

**Twitchy in Wind:**
- Excessive response to wind gusts
- Solution: Reduce angle P gains or increase input filtering

**Poor Altitude Hold:**
- Check position control parameters
- Verify thrust curve settings (`MOT_THST_EXPO`)

#### Fixed-Wing Issues

**Wing Rock:**
- Continuous rolling oscillation
- Usually from excessive roll rate P gain
- May indicate asymmetric lift or CG issues

**Poor Tracking:**
- Aircraft doesn't follow commanded path well
- Check L1 navigation parameters
- May need angle controller adjustments

### Diagnostic Tools

#### Log Analysis

**Key Log Messages for Attitude Tuning:**
- `ATT`: Attitude estimates and targets
- `RATE`: Rate controller performance  
- `PIQR`, `PIQP`, `PIQY`: PID controller internals
- `RCOU`: Motor/servo outputs
- `VIBE`: Vibration levels

**Analysis Techniques:**
1. **Plot attitude tracking**: Compare desired vs actual angles
2. **Rate controller analysis**: Check for saturation or oscillation
3. **PID component analysis**: Identify dominant control terms
4. **Vibration correlation**: Link oscillations to mechanical issues

#### Real-Time Monitoring

**Ground Control Station Tools:**
- Real-time parameter adjustment
- Flight data plotting and monitoring
- Tuning sliders for live adjustment

**Telemetry Monitoring:**
```
# Key parameters to monitor during tuning
ATT.Roll/Pitch/Yaw - Attitude tracking
RATE.R/P/Y - Rate controller performance  
RCOU.C1-C8 - Motor output levels
VIBE.VibeX/Y/Z - Vibration levels
```

## Performance Optimization

### Advanced Tuning Techniques

#### Notch Filtering

For vehicles with persistent vibration issues:

**Setup Process:**
1. **Enable FFT analysis**: `FFT_ENABLE = 1`
2. **Identify problem frequencies**: Review `FFT` log messages
3. **Configure notch filters**: 
   ```
   INS_NOTCH_ENABLE = 1
   INS_NOTCH_FREQ = [identified frequency]
   INS_NOTCH_BW = 20  # Start with 20Hz bandwidth
   ```

#### Rate Feedforward Optimization

For competition or precision applications:

**Tuning Process:**
1. Achieve good basic PID tuning first
2. Add feedforward gradually:
   ```
   ATC_RAT_RLL_FF = 0.05  # Start small
   ATC_RAT_PIT_FF = 0.05
   ATC_RAT_YAW_FF = 0.0   # Usually not needed
   ```
3. Increase until tracking improves without overshoot
4. Typical range: 0.05-0.20 for most vehicles

#### Slew Rate Limiting

For very powerful vehicles that can exceed safe rates:

**Implementation:**
```
ATC_RAT_RLL_SMAX = 150  # Limit slew rate to 150 deg/s/s
ATC_RAT_PIT_SMAX = 150
ATC_RAT_YAW_SMAX = 100
```

**Benefits:**
- Prevents control system from commanding impossible rates
- Reduces actuator stress
- Improves overall system stability

### Competition Tuning

#### Racing Configuration

**Optimizations for Racing:**
1. **Aggressive Gains**:
   ```
   ATC_ANG_RLL_P = 8.0-12.0
   ATC_RAT_RLL_P = 0.15-0.25
   ATC_RAT_RLL_D = 0.008-0.015
   ```

2. **Sharp Response**:
   ```
   ATC_INPUT_TC = 0.05-0.08
   ATC_RATE_R_MAX = 1080
   ATC_RATE_P_MAX = 1080
   ```

3. **High Update Rates**:
   - Configure for 1-8kHz rate loops if hardware supports
   - Use DShot ESC protocol for best performance

#### Precision Applications

**Optimizations for Smooth Video/Mapping:**
1. **Smooth Response**:
   ```
   ATC_INPUT_TC = 0.20-0.30
   ATC_ANG_RLL_P = 3.0-5.0
   ```

2. **Heavy Filtering**:
   ```
   ATC_RAT_RLL_FLTT = 10-15
   ATC_RAT_RLL_FLTE = 5-10
   ```

3. **Conservative Limits**:
   ```
   ATC_RATE_R_MAX = 180-360
   ATC_ACCEL_R_MAX = 72000-108000
   ```

### Hardware-Specific Optimizations

#### High-Performance Hardware

**For Premium Flight Controllers:**
- Enable high-rate loops (2-8kHz)
- Use multiple IMUs with EKF
- Configure advanced filtering options

#### Resource-Constrained Hardware

**For Basic Flight Controllers:**
- Lower loop rates (400Hz) to reduce CPU load
- Simplified filtering
- Conservative gain values to ensure stability

## Safety Considerations

### Pre-Flight Safety Checks

#### Parameter Validation Checklist

**Critical Parameter Ranges:**
- [ ] All angle P gains between 1.0-15.0
- [ ] All rate P gains between 0.01-0.5  
- [ ] All rate I gains between 0.01-2.0
- [ ] All rate D gains between 0.0-0.05
- [ ] Angular velocity limits reasonable for vehicle type
- [ ] Acceleration limits appropriate for frame strength

#### Tuning Environment Safety

**Safe Testing Conditions:**
- [ ] Adequate space (minimum 30m radius for multirotor)
- [ ] Calm wind conditions (< 5 m/s)
- [ ] Emergency landing area available
- [ ] Safety pilot standing by
- [ ] Kill switch or failsafe configured

#### Progressive Testing Protocol

**Step-by-Step Safety Approach:**
1. **SITL Testing**: Test all parameter changes in simulation first
2. **Ground Testing**: Check basic stability while connected to power
3. **Hover Testing**: Short, low altitude hover tests
4. **Limited Maneuvers**: Gradual increase in test aggressiveness
5. **Full Validation**: Complete flight envelope testing

### Emergency Procedures

#### Oscillation Emergency Response

**If vehicle begins oscillating during flight:**
1. **Immediate**: Switch to STABILIZE mode (if not already)
2. **Reduce Control Inputs**: Minimize stick movements
3. **Land Immediately**: Perform emergency landing
4. **Do Not**: Attempt to continue flying or test other modes

#### Parameter Recovery

**If bad parameters cause instability:**
1. **Emergency Landing**: Land immediately using minimal control inputs
2. **Parameter Reset**: Load previously saved good parameters
3. **Systematic Recovery**: Identify which parameter change caused issue
4. **Documentation**: Record problem parameters to avoid repetition

### Failsafe Integration

#### Attitude Control Failsafes

**Automatic Protection Systems:**
- **Rate Loop Monitoring**: System detects excessive error
- **Angle Limit Protection**: Prevents extreme attitudes in some modes
- **Motor Saturation Detection**: Reduces demands when motors saturate

#### Integration with Vehicle Failsafes

**Coordinate with Other Systems:**
- Radio failsafe configuration
- Battery failsafe settings  
- GPS failsafe parameters
- Geofence integration

### Regulatory Compliance

#### Certification Considerations

**For Commercial Operations:**
- Document all parameter changes
- Maintain flight test records
- Follow manufacturer recommendations
- Consider insurance requirements

#### Operational Limitations

**Parameter-Imposed Limits:**
- Maximum angular rates may be limited by regulations
- Some aggressive tuning may not be suitable for commercial use
- Consider environmental impact of parameter choices

## Appendices

### Appendix A: Default Parameter Values by Vehicle Type

#### Multirotor Defaults
```
# Copter/TradHeli Defaults
ATC_ANG_RLL_P = 4.5
ATC_ANG_PIT_P = 4.5
ATC_ANG_YAW_P = 4.5
ATC_INPUT_TC = 0.15
ATC_ACCEL_R_MAX = 110000
ATC_ACCEL_P_MAX = 110000
ATC_ACCEL_Y_MAX = 27000
```

#### Fixed-Wing Defaults
```
# Plane Defaults
ATC_INPUT_TC = 0.2
ATC_ANGLE_LIMIT_MIN = 5.0
# More conservative response for aerodynamic stability
```

#### Submarine Defaults
```
# Sub Defaults - Extended ranges
ATC_ANG_RLL_P = 0.0-12.0  # Allows zero gain
ATC_ANG_YAW_P = 0.0-6.0   # Reduced yaw range
```

### Appendix B: Common Parameter Combinations

#### Quick Start Templates

**Small Racing Quad (< 250mm):**
```
ATC_ANG_RLL_P = 8.0
ATC_ANG_PIT_P = 8.0
ATC_ANG_YAW_P = 6.0
ATC_RAT_RLL_P = 0.12
ATC_RAT_RLL_I = 0.12
ATC_RAT_RLL_D = 0.005
ATC_INPUT_TC = 0.08
```

**Large Camera Platform (> 1000mm):**
```
ATC_ANG_RLL_P = 3.5
ATC_ANG_PIT_P = 3.5
ATC_ANG_YAW_P = 3.0
ATC_RAT_RLL_P = 0.25
ATC_RAT_RLL_I = 0.25
ATC_RAT_RLL_D = 0.015
ATC_INPUT_TC = 0.25
```

### Appendix C: Troubleshooting Quick Reference

#### Symptom-Solution Quick Guide

| Symptom | Likely Cause | Quick Fix |
|---------|--------------|-----------|
| High-frequency buzzing | Rate D too high | Reduce `ATC_RAT_*_D` by 50% |
| Slow oscillations | Rate P too high | Reduce `ATC_RAT_*_P` by 25% |
| Sluggish response | Gains too low | Increase angle and rate P gains |
| Overshoot | Feedforward too high | Reduce `ATC_RAT_*_FF` |
| Toilet bowl | Compass issues | Recalibrate compass, check for interference |
| Ground oscillations | Gains too high on ground | Reduce `ATC_LAND_*_MULT` parameters |

### Appendix D: Log Analysis Examples

#### Identifying Oscillation Sources

**Using Mission Planner:**
1. Load .bin log file
2. Plot `ATT.DesRoll` vs `ATT.Roll`
3. Look for oscillations or poor tracking
4. Cross-reference with `RCOU` motor outputs

**Key Indicators:**
- Consistent offset = I gain too low
- Oscillations = P or D gain issues  
- Overshoot = Feedforward or filtering issues

### Appendix E: Advanced Concepts

#### Control Theory Background

**PID Controller Fundamentals:**
- **P (Proportional)**: Immediate response to error
- **I (Integral)**: Corrects steady-state error
- **D (Derivative)**: Dampens oscillations

**Cascaded Control Benefits:**
- Inner rate loop provides stability
- Outer angle loop provides tracking
- Separation of concerns improves tuning

#### Mathematical Relationships

**Angle-Rate Relationship:**
```
Rate_Target = ATC_ANG_*_P × (Angle_Target - Angle_Actual)
```

**Rate Controller Output:**
```
Motor_Output = P×Error + I×∫Error + D×(dError/dt) + FF×Target
```

---

## Conclusion

This comprehensive tuning guide provides the foundation for achieving optimal attitude control performance across all ArduPilot-supported vehicle types. Remember that tuning is an iterative process requiring patience, systematic testing, and attention to safety.

**Key Takeaways:**
1. Always prioritize safety over performance
2. Make incremental changes and test thoroughly
3. Document all parameter changes
4. Use simulation and log analysis tools
5. Understand the relationships between parameters

For additional support, consult the ArduPilot community forums, documentation, and consider working with experienced tuning professionals for critical applications.

**Version**: 1.0  
**Last Updated**: 2024  
**Compatibility**: ArduPilot 4.0+

---

*This document is part of the ArduPilot open-source autopilot project. For the latest updates and additional resources, visit [ardupilot.org](https://ardupilot.org).*