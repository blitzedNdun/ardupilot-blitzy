# ArduPlane Configuration and Parameter Guide

## Table of Contents

1. [Overview](#overview)
2. [Parameter Categories](#parameter-categories)
3. [Flight Control Parameters](#flight-control-parameters)
4. [Navigation and Waypoint Parameters](#navigation-and-waypoint-parameters)
5. [Takeoff and Landing Parameters](#takeoff-and-landing-parameters)
6. [Safety and Failsafe Parameters](#safety-and-failsafe-parameters)
7. [Throttle and Power Management](#throttle-and-power-management)
8. [Airspeed and Performance Tuning](#airspeed-and-performance-tuning)
9. [Aircraft Configuration Examples](#aircraft-configuration-examples)
10. [Tuning Procedures](#tuning-procedures)
11. [Troubleshooting Guide](#troubleshooting-guide)

## Overview

ArduPlane provides comprehensive configuration options through hundreds of parameters that control every aspect of fixed-wing autopilot operation. This guide documents the complete parameter set with detailed descriptions, safety considerations, and tuning procedures for different aircraft configurations.

### Parameter Format and Storage

Parameters are stored persistently in EEPROM/Flash memory with the following characteristics:
- **Format Version**: Parameters use schema version 13 (k_format_version)
- **Storage Method**: Binary format with CRC16 checksums for integrity
- **Backup Strategy**: Dual-block redundancy with automatic corruption recovery
- **Access Methods**: Ground control station, MAVLink protocol, or direct serial interface

### Safety Warning

⚠️ **CRITICAL SAFETY NOTICE**: Incorrect parameter values can result in:
- Loss of vehicle control and crashes
- Structural damage from excessive control deflections  
- Unpredictable failsafe behavior in emergencies
- Navigation failures and flyaways
- Power system damage from improper settings

**Always validate parameter changes in simulation before field deployment.**

## Parameter Categories

ArduPlane parameters are organized into logical categories for easier management:

### Core Flight Control
- **Attitude Control**: Roll, pitch, yaw stabilization and limits
- **Control Mixing**: Elevon, v-tail, differential thrust configurations
- **Servo Configuration**: Output ranges, reversing, trim settings

### Navigation Systems  
- **Waypoint Navigation**: Turn radius, completion criteria, altitude management
- **Terrain Following**: Ground-relative altitude control and lookahead
- **Return-to-Launch**: Emergency navigation and landing patterns

### Safety Systems
- **Failsafe Configuration**: Radio loss, battery low, GPS failure responses
- **Flight Envelope Protection**: Stall prevention, structural limits
- **Geofencing**: Boundary definition and breach responses

### Vehicle Configuration
- **Airframe Setup**: Aircraft type, control surface configuration
- **Sensor Calibration**: IMU, compass, airspeed sensor parameters
- **Power Management**: Battery monitoring, throttle limits, efficiency

## Flight Control Parameters

### Attitude Control Limits

#### ROLL_LIMIT_DEG
- **Description**: Maximum bank angle in automatic flight modes
- **Range**: 0-89 degrees
- **Default**: 45 degrees
- **Safety Range**: 15-60 degrees for most aircraft
- **Impact**: Controls turn rate and structural loads

*Safety Considerations*:
- Values >60° can cause excessive structural stress
- Values <15° result in very slow turns and poor wind penetration
- Should not exceed aircraft design load factor limits

#### PITCH_LIMIT_MAX_DEG  
- **Description**: Maximum nose-up pitch angle in automatic modes
- **Range**: 0-89 degrees
- **Default**: 20 degrees
- **Safety Range**: 10-30 degrees for typical aircraft
- **Impact**: Affects climb performance and stall margin

#### PITCH_LIMIT_MIN_DEG
- **Description**: Maximum nose-down pitch angle (negative values)
- **Range**: -89 to 0 degrees  
- **Default**: -25 degrees
- **Safety Range**: -45 to -10 degrees
- **Impact**: Controls dive angle and structural stress

*Configuration Notes*:
- Symmetric limits (±20°) work well for most trainers
- Aerobatic aircraft can use larger limits (±45°)
- Gliders may need asymmetric limits (+15°/-5°) for thermal soaring

### Control Surface Mixing

#### ELEVON_OUTPUT
- **Description**: Enable elevon mixing for flying wings
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 0 (Disabled)
- **Configuration**: Required for delta-wing and flying-wing aircraft

#### VTAIL_OUTPUT  
- **Description**: Enable V-tail mixing for ruddervator aircraft
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 0 (Disabled)
- **Configuration**: Required for V-tail aircraft configurations

#### KFF_RDDRMIX
- **Description**: Rudder mixing during aileron movement for adverse yaw compensation
- **Range**: 0-1.0
- **Default**: 0.5
- **Tuning**: Increase if nose yaws away from desired roll direction

*Tuning Procedure*:
1. Start with default value (0.5)
2. Perform coordinated turns in FBWA mode
3. Increase if aircraft yaws opposite to roll direction
4. Decrease if aircraft yaws excessively into turns
5. Optimal value produces coordinated turns with minimal yaw

### Stick Mixing Configuration

#### STICK_MIXING
- **Description**: Manual control input mixing in automatic modes
- **Values**: 
  - 0: Disabled (full autopilot control)
  - 1: FBW style with pitch control
  - 3: VTOL yaw only (quadplane)
  - 4: FBW style without pitch control
- **Default**: 1 (FBW style)
- **Safety**: Mode 1 lacks envelope protection

*Safety Warning*: FBW-A pitch control (mode 1) does not provide stall or overspeed protection. Prolonged pitch inputs can result in dangerous flight conditions. Use mode 4 for safer manual override capability.

## Navigation and Waypoint Parameters

### Waypoint Navigation

#### WP_RADIUS
- **Description**: Waypoint completion radius for navigation accuracy
- **Range**: 1-32767 meters
- **Default**: 90 meters
- **Typical Range**: 30-200 meters based on aircraft size and mission requirements

*Tuning Guidelines*:
- **Small Aircraft** (<2m wingspan): 30-60 meters
- **Medium Aircraft** (2-4m wingspan): 60-120 meters  
- **Large Aircraft** (>4m wingspan): 120-300 meters
- **Precision Missions**: Use smaller values (15-30m) with reduced airspeeds

#### WP_MAX_RADIUS
- **Description**: Maximum distance to waypoint before requiring loiter approach
- **Range**: 0-32767 meters
- **Default**: 0 (use finish line logic)
- **Use Case**: Critical applications requiring guaranteed waypoint approach

#### WP_LOITER_RAD
- **Description**: Loiter circle radius around waypoints
- **Range**: -32767 to 32767 meters
- **Default**: 60 meters
- **Sign Convention**: Negative values = counter-clockwise, positive = clockwise

*Aircraft-Specific Recommendations*:
- **Trainers**: 60-120 meters for comfortable circling
- **Gliders**: 200-500 meters for thermal exploitation
- **Racing Aircraft**: 30-60 meters for tight patterns
- **Survey Aircraft**: Match camera footprint requirements

### Return-to-Launch Configuration

#### RTL_ALTITUDE
- **Description**: Return-to-launch altitude above home point
- **Range**: 0-32767 meters
- **Units**: Meters above home
- **Safety Minimum**: 50 meters above highest obstacle

#### RTL_AUTOLAND
- **Description**: Automatic landing after RTL completion
- **Values**: 
  - 0: Loiter at RTL altitude
  - 1: Automatic landing approach
  - 2: Go around if landing not configured
- **Default**: 0 (Loiter)

### Terrain Following

#### TERRAIN_FOLLOW
- **Description**: Enable terrain-relative altitude control in various modes
- **Bitmask Values**:
  - 0: Enable all modes
  - 1: FBWB mode
  - 2: CRUISE mode  
  - 3: AUTO mode
  - 4: RTL mode
  - 5: ADSB avoidance
  - 6: GUIDED mode
  - 7: LOITER mode
  - 8: CIRCLE mode
  - 9: QRTL mode
  - 10: QLand mode
  - 11: Qloiter mode
  - 12: AUTOLAND mode

#### TERRAIN_LOOKAHD
- **Description**: Terrain following lookahead distance
- **Range**: 0-10000 meters
- **Default**: 2000 meters
- **Purpose**: Ensures aircraft stays above upcoming terrain features

*Safety Configuration*:
- Minimum 500m lookahead for high-speed aircraft
- Increase for mountainous terrain (2000-5000m)
- Shorter distances for low, slow flight (500-1000m)

## Takeoff and Landing Parameters

### Takeoff Configuration

#### TKOFF_THR_MINSPD
- **Description**: Minimum GPS groundspeed to enable throttle during auto-takeoff
- **Range**: 0-30 m/s
- **Default**: 0 m/s
- **Safety Minimum**: 4 m/s for pusher propellers to prevent premature start

*Configuration by Launch Method*:
- **Hand Launch**: 4-6 m/s minimum for safety
- **Catapult Launch**: 8-12 m/s for reliable detection
- **Runway Takeoff**: 0-2 m/s for immediate throttle application
- **Bungee Launch**: 6-10 m/s based on bungee energy

#### TKOFF_THR_MINACC
- **Description**: Minimum forward acceleration before arming speed check
- **Range**: 0-30 m/s²
- **Default**: 0 m/s²
- **Hand Launch Setting**: 15 m/s² for shake-to-arm detection

#### TKOFF_THR_DELAY
- **Description**: Delay in 0.1-second increments before throttle activation
- **Range**: 0-127 (0-12.7 seconds)
- **Default**: 2 (0.2 seconds)
- **Safety Minimum**: 2 (0.2s) for pusher props, 30 (3.0s) for bungee launches

#### TKOFF_TDRAG_ELEV
- **Description**: Elevator deflection during initial takeoff phase for taildragger aircraft
- **Range**: -100 to 100%
- **Default**: 0%
- **Taildragger Setting**: 100% (full up elevator)
- **Tricycle Setting**: 0% or -20 to -30% for nosewheel contact

#### TKOFF_ROTATE_SPD
- **Description**: Airspeed at which aircraft rotates to climb attitude
- **Range**: 0-30 m/s
- **Default**: 0 m/s
- **Typical Setting**: 1.2 × stall speed for safe rotation

*Takeoff Configuration Examples*:

**Hand Launch (Pusher Prop)**:
```
TKOFF_THR_MINSPD = 4.0
TKOFF_THR_MINACC = 15.0  
TKOFF_THR_DELAY = 2
TKOFF_ROTATE_SPD = 0
```

**Runway Takeoff (Taildragger)**:
```
TKOFF_THR_MINSPD = 0
TKOFF_THR_MINACC = 0
TKOFF_THR_DELAY = 0
TKOFF_TDRAG_ELEV = 100
TKOFF_TDRAG_SPD1 = 12.0
TKOFF_ROTATE_SPD = 15.0
```

### Throttle Configuration

#### TKOFF_THR_MAX
- **Description**: Maximum throttle percentage during takeoff
- **Range**: 0-100%
- **Default**: 0 (use THR_MAX)
- **Purpose**: Allows different throttle limits for takeoff vs cruise

#### TKOFF_THR_MIN
- **Description**: Minimum throttle percentage during takeoff when TKOFF_OPTIONS bit 0 is set
- **Range**: 0-100%
- **Default**: 0%
- **Use Case**: Ensures adequate power for takeoff acceleration

#### TKOFF_OPTIONS
- **Description**: Takeoff behavior options bitmask
- **Bit 0**: When set, allows TECS to operate between THR_MIN/TKOFF_THR_MIN and THR_MAX/TKOFF_THR_MAX
- **Default**: 0
- **Requirement**: Airspeed sensor must be present and functional

## Safety and Failsafe Parameters

### Radio Failsafe Configuration

#### THR_FS_ENABLED
- **Description**: Throttle failsafe enable/disable
- **Values**:
  - 0: Disabled
  - 1: Enabled  
  - 2: Enabled without RC failsafe
- **Default**: 1 (Enabled)

#### THR_FS_VALUE
- **Description**: PWM value indicating throttle failsafe condition
- **Range**: 800-2200 microseconds
- **Default**: 950 microseconds
- **Typical Setting**: 50-100µs below normal minimum throttle

#### FS_TIMEOUT_SHORT
- **Description**: Short failsafe timeout period
- **Range**: 0.5-120 seconds
- **Default**: 1.5 seconds
- **Purpose**: Time before short failsafe actions trigger

#### FS_TIMEOUT_LONG  
- **Description**: Long failsafe timeout period
- **Range**: 0.5-120 seconds
- **Default**: 20 seconds
- **Purpose**: Time before long failsafe actions trigger

#### FS_ACTION_SHORT
- **Description**: Action to take on short failsafe
- **Values**:
  - 0: Continue mission
  - 1: RTL (Return to Launch)
  - 2: Land immediately
  - 3: FBWA mode
  - 4: Parachute (if equipped)
- **Default**: 1 (RTL)

#### FS_ACTION_LONG
- **Description**: Action to take on long failsafe  
- **Values**: Same as FS_ACTION_SHORT
- **Default**: 2 (Land)

*Failsafe Configuration Examples*:

**Conservative (Training Aircraft)**:
```
THR_FS_ENABLED = 1
FS_TIMEOUT_SHORT = 1.5
FS_TIMEOUT_LONG = 5.0
FS_ACTION_SHORT = 1  # RTL
FS_ACTION_LONG = 2   # Land
```

**Aggressive (Racing/Aerobatic)**:
```
THR_FS_ENABLED = 1
FS_TIMEOUT_SHORT = 3.0
FS_TIMEOUT_LONG = 15.0  
FS_ACTION_SHORT = 3  # FBWA
FS_ACTION_LONG = 1   # RTL
```

### Ground Control Station Failsafe

#### GCS_HEARTBEAT_FS_ENABLED
- **Description**: Enable GCS heartbeat monitoring
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 0 (Disabled)
- **Timeout**: 5 seconds (fixed)

### Battery Protection

Battery failsafe parameters are managed by the AP_BattMonitor library but trigger ArduPlane failsafe actions:

- **Low Battery Warning**: Configurable voltage/capacity thresholds
- **Critical Battery Action**: Automatic RTL or emergency landing
- **Battery Monitoring**: Current, voltage, and remaining capacity

### Crash Detection

#### CRASH_DETECT_ENABLE
- **Description**: Enable crash detection based on impact acceleration
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 1 (Enabled)

#### CRASH_ACCEL_THRESH
- **Description**: Acceleration threshold for crash detection
- **Range**: 0-127 m/s²
- **Default**: 25 m/s²
- **Tuning**: Increase for rough terrain, decrease for sensitive detection

## Throttle and Power Management

### Basic Throttle Settings

#### THR_MIN
- **Description**: Minimum throttle percentage in automatic modes
- **Range**: -100 to 100%
- **Default**: 0%
- **Negative Values**: Enable reverse thrust if hardware supports it

#### THR_MAX
- **Description**: Maximum throttle percentage in automatic modes  
- **Range**: 0-100%
- **Default**: 75%
- **Typical Range**: 75-100% based on power requirements

#### THR_CRUISE
- **Description**: Throttle percentage for cruise flight
- **Range**: 0-100%
- **Default**: 45%
- **Tuning**: Set to maintain level flight at cruise airspeed

#### THR_SLEWRATE
- **Description**: Maximum throttle change rate
- **Range**: 0-127 %/second
- **Default**: 100 %/second
- **Purpose**: Smooth throttle transitions and engine protection

*Power Management Examples*:

**Electric Aircraft**:
```
THR_MIN = 0
THR_MAX = 100
THR_CRUISE = 60
THR_SLEWRATE = 100
```

**Gas Engine**:
```
THR_MIN = 8
THR_MAX = 85  
THR_CRUISE = 45
THR_SLEWRATE = 50
```

### Advanced Throttle Features

#### THR_SUPP_MAN
- **Description**: Use manual throttle when suppressed in auto modes
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 0 (Disabled)
- **Use Case**: Petrol engines requiring idle throttle maintenance

#### THR_PASS_STAB
- **Description**: Pass manual throttle in stabilize mode
- **Values**: 0=Disabled, 1=Enabled  
- **Default**: 0 (Disabled)
- **Purpose**: Full manual control in stabilize mode

#### USE_REV_THRUST
- **Description**: Bitmask controlling reverse thrust usage by flight mode
- **Default**: 2 (AUTO_LAND only)
- **Common Values**: 
  - 1: All auto modes
  - 2: Landing only
  - 0: Manual mode only

### Throttle Nudging

#### THR_NUDGE
- **Description**: Throttle adjustment from RC transmitter in auto modes
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 1 (Enabled)
- **Range**: ±20% throttle adjustment via RC input

## Airspeed and Performance Tuning

### Airspeed Configuration

#### AIRSPEED_MIN
- **Description**: Minimum commanded airspeed in automatic modes
- **Range**: 5-100 m/s
- **Default**: 12 m/s
- **Safety Setting**: 1.2 × stall speed minimum

#### AIRSPEED_MAX  
- **Description**: Maximum commanded airspeed in automatic modes
- **Range**: 5-100 m/s
- **Default**: 20 m/s
- **Safety Setting**: <90% of never-exceed speed (VNE)

#### AIRSPEED_CRUISE
- **Description**: Target cruise airspeed for automatic throttle control
- **Range**: 5-100 m/s
- **Default**: 15 m/s
- **Optimization**: Best lift-to-drag ratio speed for efficiency

#### AIRSPEED_STALL
- **Description**: Stall speed for envelope protection calculations
- **Range**: 5-75 m/s
- **Default**: 0 (use AIRSPEED_MIN)
- **Setting**: Actual stall speed from flight testing

*Airspeed Configuration by Aircraft Type*:

**Trainer Aircraft (Cessna-style)**:
```
AIRSPEED_MIN = 12    # 1.2 × 10 m/s stall
AIRSPEED_CRUISE = 18 # Best efficiency  
AIRSPEED_MAX = 25    # Structural limit
AIRSPEED_STALL = 10  # Actual stall speed
```

**Glider**:
```
AIRSPEED_MIN = 15    # Minimum sink rate
AIRSPEED_CRUISE = 22 # Best L/D ratio
AIRSPEED_MAX = 35    # Rough air speed
AIRSPEED_STALL = 12  # Clean stall
```

**Racing Aircraft**:
```
AIRSPEED_MIN = 20    # High wing loading
AIRSPEED_CRUISE = 35 # Speed optimized
AIRSPEED_MAX = 50    # Performance limit  
AIRSPEED_STALL = 16  # High stall speed
```

### Performance Optimization

#### SCALING_SPEED
- **Description**: Airspeed for control surface effectiveness scaling
- **Range**: 0-100 m/s
- **Default**: 15 m/s
- **Purpose**: Compensates for reduced control effectiveness at low speeds

#### MIN_GNDSPEED
- **Description**: Minimum groundspeed target for navigation
- **Range**: 0-100 m/s  
- **Default**: 0 m/s (disabled)
- **Use Case**: Ensures progress in strong headwinds

### Climb Rate Control

#### FBWB_CLIMB_RATE
- **Description**: Climb/descent rate in FBWB and CRUISE modes
- **Range**: 1-10 m/s
- **Default**: 2.0 m/s  
- **Tuning**: Match aircraft climb performance

#### KFF_THR2PTCH
- **Description**: Pitch compensation for throttle changes
- **Range**: -5 to 5 degrees
- **Default**: 0 degrees
- **Tuning**: Add nose-up pitch for increased throttle

### Stall Prevention

#### STALL_PREVENTION
- **Description**: Enable automatic stall prevention
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 1 (Enabled)
- **Function**: Limits bank angle at low airspeeds

*Stall Prevention Logic*:
- Monitors current airspeed vs AIRSPEED_MIN
- Reduces maximum bank angle as airspeed decreases
- Prevents aerodynamic stall in turns
- Requires accurate airspeed sensor

## Aircraft Configuration Examples

This section provides complete parameter sets for common aircraft configurations. These examples serve as starting points that should be adjusted based on specific aircraft characteristics and flight testing results.

### Trainer Aircraft Configuration

**Aircraft Type**: High-wing trainer (Cessna 172 style)
**Characteristics**: Stable, forgiving, beginner-friendly

```
# Basic Flight Limits
ROLL_LIMIT_DEG = 35
PITCH_LIMIT_MAX_DEG = 20  
PITCH_LIMIT_MIN_DEG = -20

# Airspeed Settings
AIRSPEED_MIN = 12
AIRSPEED_CRUISE = 18
AIRSPEED_MAX = 25
AIRSPEED_STALL = 10

# Throttle Configuration  
THR_MIN = 0
THR_MAX = 85
THR_CRUISE = 45
THR_SLEWRATE = 50

# Navigation
WP_RADIUS = 90
WP_LOITER_RAD = 120
RTL_ALTITUDE = 100

# Takeoff (Hand Launch)
TKOFF_THR_MINSPD = 4.0
TKOFF_THR_MINACC = 15.0
TKOFF_THR_DELAY = 2
TKOFF_ROTATE_SPD = 0

# Safety - Conservative
FS_TIMEOUT_SHORT = 1.5
FS_ACTION_SHORT = 1  # RTL
FS_ACTION_LONG = 2   # Land
STALL_PREVENTION = 1
```

### Aerobatic Aircraft Configuration

**Aircraft Type**: Low-wing aerobatic aircraft
**Characteristics**: High performance, aggressive maneuvering

```
# Flight Limits - Aerobatic
ROLL_LIMIT_DEG = 60
PITCH_LIMIT_MAX_DEG = 45
PITCH_LIMIT_MIN_DEG = -45

# Airspeed Settings - Performance
AIRSPEED_MIN = 20
AIRSPEED_CRUISE = 35  
AIRSPEED_MAX = 50
AIRSPEED_STALL = 16

# Throttle - Full Power Available
THR_MIN = 0
THR_MAX = 100
THR_CRUISE = 65
THR_SLEWRATE = 100

# Navigation - Tight Patterns
WP_RADIUS = 60
WP_LOITER_RAD = 80
RTL_ALTITUDE = 150

# Takeoff (Runway)
TKOFF_THR_MINSPD = 0
TKOFF_THR_MINACC = 0
TKOFF_THR_DELAY = 0
TKOFF_ROTATE_SPD = 18

# Safety - Less Conservative  
FS_TIMEOUT_SHORT = 3.0
FS_ACTION_SHORT = 3  # FBWA
FS_ACTION_LONG = 1   # RTL
STALL_PREVENTION = 1
```

### Glider Configuration

**Aircraft Type**: Sailplane/glider
**Characteristics**: High aspect ratio, optimized for soaring

```
# Flight Limits - Optimized for Thermal Soaring
ROLL_LIMIT_DEG = 45
PITCH_LIMIT_MAX_DEG = 15
PITCH_LIMIT_MIN_DEG = -5

# Airspeed Settings - Soaring Optimized
AIRSPEED_MIN = 15    # Min sink speed
AIRSPEED_CRUISE = 22 # Best L/D  
AIRSPEED_MAX = 35    # Rough air
AIRSPEED_STALL = 12

# Throttle - Electric Self-Launch
THR_MIN = 0
THR_MAX = 100
THR_CRUISE = 80  # Climb power
THR_SLEWRATE = 30

# Navigation - Large Patterns
WP_RADIUS = 150
WP_LOITER_RAD = 300  # Thermal exploitation
RTL_ALTITUDE = 200

# Takeoff (Self-Launch)
TKOFF_THR_MINSPD = 0
TKOFF_THR_MINACC = 0
TKOFF_THR_DELAY = 0
TKOFF_ROTATE_SPD = 16

# Terrain Following - Enabled
TERRAIN_FOLLOW = 1
TERRAIN_LOOKAHD = 2000

# Safety
FS_TIMEOUT_SHORT = 2.0
FS_ACTION_SHORT = 1  # RTL
FS_ACTION_LONG = 2   # Land
STALL_PREVENTION = 1
```

### Flying Wing Configuration

**Aircraft Type**: Delta wing or flying wing
**Characteristics**: No vertical stabilizer, elevon control

```
# Flight Limits - Stable Platform
ROLL_LIMIT_DEG = 40
PITCH_LIMIT_MAX_DEG = 25
PITCH_LIMIT_MIN_DEG = -15

# Control Mixing - CRITICAL
ELEVON_OUTPUT = 1    # Enable elevon mixing
KFF_RDDRMIX = 0      # No rudder (flying wing)

# Airspeed Settings
AIRSPEED_MIN = 14
AIRSPEED_CRUISE = 20
AIRSPEED_MAX = 30
AIRSPEED_STALL = 11

# Throttle Configuration
THR_MIN = 0
THR_MAX = 90
THR_CRUISE = 50
THR_SLEWRATE = 75

# Navigation - Account for no rudder
WP_RADIUS = 100
WP_LOITER_RAD = 150
RTL_ALTITUDE = 120

# Takeoff (Hand Launch - Pusher)
TKOFF_THR_MINSPD = 5.0
TKOFF_THR_MINACC = 15.0
TKOFF_THR_DELAY = 3    # Extra delay for safety
TKOFF_ROTATE_SPD = 0

# Safety - Standard
FS_TIMEOUT_SHORT = 1.5
FS_ACTION_SHORT = 1
FS_ACTION_LONG = 2
STALL_PREVENTION = 1
```

### Survey/Mapping Aircraft Configuration

**Aircraft Type**: Long-endurance survey platform
**Characteristics**: Stable, efficient, payload carrying

```
# Flight Limits - Stability Priority
ROLL_LIMIT_DEG = 25   # Gentle turns for camera
PITCH_LIMIT_MAX_DEG = 15
PITCH_LIMIT_MIN_DEG = -10

# Airspeed Settings - Efficiency Focus
AIRSPEED_MIN = 13
AIRSPEED_CRUISE = 16  # Maximum endurance speed
AIRSPEED_MAX = 22
AIRSPEED_STALL = 11

# Throttle - Conservative
THR_MIN = 0
THR_MAX = 80
THR_CRUISE = 40
THR_SLEWRATE = 40

# Navigation - Precision Required
WP_RADIUS = 30        # Tight waypoint tolerance
WP_LOITER_RAD = 100
RTL_ALTITUDE = 80

# Takeoff (Runway)
TKOFF_THR_MINSPD = 0
TKOFF_THR_MINACC = 0
TKOFF_THR_DELAY = 0
TKOFF_ROTATE_SPD = 14

# Terrain Following for Survey
TERRAIN_FOLLOW = 3    # AUTO mode only
TERRAIN_LOOKAHD = 1000

# Safety - Mission Priority
FS_TIMEOUT_SHORT = 5.0  # Continue mission briefly
FS_ACTION_SHORT = 0     # Continue
FS_ACTION_LONG = 1      # RTL
STALL_PREVENTION = 1
```

## Tuning Procedures

### Initial Setup Sequence

1. **Vehicle Configuration**
   - Set correct airframe type (FRAME_CLASS)
   - Configure control surface mixing (ELEVON_OUTPUT, VTAIL_OUTPUT)
   - Set servo output ranges and reversing

2. **Sensor Calibration**
   - Calibrate accelerometers (level surface)
   - Calibrate compass (away from metal objects)
   - Configure airspeed sensor (if equipped)
   - Set up GPS and wait for 3D fix

3. **Control Surface Testing**
   - Verify correct servo movement directions
   - Check control surface travel limits
   - Test manual mode operation
   - Verify failsafe positions

4. **Basic Parameter Setup**
   - Set appropriate airspeed limits
   - Configure throttle ranges
   - Set roll/pitch angle limits
   - Configure takeoff parameters for launch method

### Flight Control Tuning

#### Roll Axis Tuning

**Objective**: Achieve crisp roll response without oscillation

1. **Initial Settings**:
   ```
   ROLL_RATE_P = 0.1
   ROLL_RATE_I = 0.1  
   ROLL_RATE_D = 0.004
   ROLL_RATE_FF = 0.0
   ```

2. **Tuning Process**:
   - Start with P gain adjustment in FBWA mode
   - Increase P until slight oscillation appears
   - Reduce P by 20-30%
   - Add I gain to eliminate steady-state error
   - Add D gain to reduce overshoot
   - Fine-tune FF for immediate response

3. **Signs of Poor Tuning**:
   - **Oscillation**: Reduce P gain
   - **Sluggish Response**: Increase P gain
   - **Steady Error**: Increase I gain
   - **Overshoot**: Increase D gain

#### Pitch Axis Tuning

**Objective**: Stable altitude control without porpoising

1. **Initial Settings**:
   ```
   PITCH_RATE_P = 0.08
   PITCH_RATE_I = 0.08
   PITCH_RATE_D = 0.003
   PITCH_RATE_FF = 0.0
   ```

2. **Tuning Process**:
   - Similar to roll axis but typically needs lower gains
   - Test in FBWA mode with elevator stick inputs
   - Ensure aircraft doesn't porpoise in level flight
   - Check altitude hold performance in FBWB

3. **Altitude Control**:
   - Tune pitch rate control first
   - Verify TECS tuning for climb/descent
   - Check airspeed-altitude coupling

#### Yaw Axis Tuning (if applicable)

**For aircraft with rudder control**:

1. **Initial Settings**:
   ```
   YAW_RATE_P = 0.1
   YAW_RATE_I = 0.05
   YAW_RATE_D = 0.0
   ```

2. **Coordinate Turn Tuning**:
   - Adjust KFF_RDDRMIX for coordinated turns
   - Test in various airspeeds and bank angles
   - Minimize sideslip in steady turns

### Transmitter Tuning Feature

ArduPlane supports real-time parameter tuning via RC transmitter:

#### TUNE_PARAM Configuration

Select tuning parameter or parameter set:
- **Single Parameters**: Values 1-100 for individual PID gains
- **Parameter Sets**: Values >100 for related parameter groups

Common tuning sets:
- **101**: Rate Roll/Pitch combined tuning
- **102**: Rate Roll only  
- **103**: Rate Pitch only
- **104**: Rate Yaw only
- **105**: Angle Roll/Pitch combined

#### Tuning Procedure with RC

1. **Setup**:
   ```
   TUNE_PARAM = 101  # Rate Roll/Pitch set
   TUNE_CHAN = 6     # RC channel 6
   TUNE_RANGE = 2.0  # ±100% adjustment range
   ```

2. **Flight Testing**:
   - Take off in MANUAL mode
   - Switch to FBWA for tuning
   - Adjust tuning knob while flying
   - Observe aircraft response
   - Land when satisfied with tune

3. **Parameter Saving**:
   - Values are temporary during flight
   - Use "Write Params" in ground station
   - Or set TUNE_SAVE = 1 for automatic saving

### TECS (Total Energy Control System) Tuning

TECS manages the coupling between airspeed and altitude control:

#### Basic TECS Parameters

```
TECS_CLMB_MAX = 5.0    # Maximum climb rate (m/s)
TECS_SINK_MIN = 2.0    # Maximum sink rate (m/s)  
TECS_TIME_CONST = 5.0  # Time constant for speed/height response
TECS_THR_DAMP = 0.5    # Throttle damping
TECS_INTEG_GAIN = 0.1  # Integrator gain
```

#### TECS Tuning Process

1. **Time Constant**:
   - Start with 5.0 seconds
   - Increase for sluggish aircraft (gliders: 8-10s)
   - Decrease for responsive aircraft (aerobatic: 3-4s)

2. **Climb/Sink Rates**:
   - Set TECS_CLMB_MAX to aircraft maximum climb rate
   - Set TECS_SINK_MIN to comfortable descent rate
   - Test with altitude changes in AUTO mode

3. **Throttle Response**:
   - Adjust TECS_THR_DAMP to prevent throttle oscillation
   - Higher values for electric motors
   - Lower values for gas engines with slower response

### Navigation Tuning

#### L1 Navigation Controller

The L1 controller manages waypoint navigation and loiter performance:

```
NAVL1_PERIOD = 25      # L1 period for navigation responsiveness
NAVL1_DAMPING = 0.75   # L1 damping ratio
```

**Tuning Guidelines**:
- **NAVL1_PERIOD**: Lower values = tighter turns, higher values = gentler turns
- **Small Aircraft**: 15-20 seconds
- **Large Aircraft**: 25-35 seconds  
- **NAVL1_DAMPING**: 0.7-0.8 for most aircraft

#### Waypoint Navigation Testing

1. **Simple Square Pattern**:
   - Create 1km square waypoint pattern
   - Fly in AUTO mode
   - Observe turn radius and waypoint tracking

2. **Turn Performance**:
   - Check if aircraft overshoots waypoints
   - Adjust WP_RADIUS if needed
   - Verify clean turn execution

3. **Loiter Testing**:
   - Test LOITER mode for circular flight
   - Adjust WP_LOITER_RAD for desired circle size
   - Check for clean entry and stable circling

## Troubleshooting Guide

### Common Configuration Issues

#### Problem: Aircraft Oscillates in Roll

**Symptoms**: 
- Rapid wing rocking in FBWA or AUTO modes
- High-frequency oscillation visible on logs
- Difficulty maintaining level flight

**Diagnosis**:
- Check ROLL_RATE_P parameter (likely too high)
- Verify control surface mechanical setup
- Check for servo backlash or binding

**Solutions**:
1. Reduce ROLL_RATE_P by 20-30%
2. Check servo arm length and throw
3. Verify clean control surface movement
4. Consider reducing ROLL_RATE_D if still oscillating

#### Problem: Aircraft Won't Maintain Altitude

**Symptoms**:
- Constant climbing or descending in FBWB/AUTO
- Altitude hunting behavior
- Poor altitude tracking in missions

**Diagnosis**:
- Check airspeed sensor calibration
- Verify TECS parameter settings
- Check for pitch trim issues
- Examine throttle response

**Solutions**:
1. Calibrate airspeed sensor at zero airspeed
2. Adjust TECS_TIME_CONST for aircraft type
3. Set proper pitch trim (PITCH_TRIM_DEG)
4. Verify THR_CRUISE setting for level flight

#### Problem: Poor Waypoint Tracking

**Symptoms**:
- Aircraft cuts corners on waypoints
- Wide turns between waypoints  
- Missing waypoints entirely

**Diagnosis**:
- Check WP_RADIUS setting
- Verify L1 navigation parameters
- Examine aircraft turn performance
- Check GPS accuracy

**Solutions**:
1. Increase WP_RADIUS for looser waypoint criteria
2. Adjust NAVL1_PERIOD for navigation responsiveness
3. Verify GPS HDOP <2.0 for good navigation
4. Check for magnetic interference affecting compass

#### Problem: Takeoff Issues

**Symptoms**:
- Throttle not activating on takeoff
- Premature throttle activation
- Poor takeoff climb performance

**Diagnosis**:
- Check takeoff parameter configuration
- Verify launch method settings
- Examine throttle and pitch limits

**Solutions**:

**Hand Launch Issues**:
1. Set TKOFF_THR_MINSPD = 4-6 m/s
2. Set TKOFF_THR_MINACC = 15 m/s²
3. Ensure TKOFF_THR_DELAY ≥ 2 (0.2 seconds)

**Runway Takeoff Issues**:
1. Set TKOFF_THR_MINSPD = 0
2. Configure TKOFF_ROTATE_SPD appropriately
3. For taildraggers, set TKOFF_TDRAG_ELEV = 100

#### Problem: Failsafe Not Working

**Symptoms**:
- Aircraft continues flying when RC turned off
- No response to throttle failsafe
- Unexpected failsafe activation

**Diagnosis**:
- Check THR_FS_ENABLED setting
- Verify THR_FS_VALUE calibration
- Examine RC receiver setup
- Check failsafe timeout values

**Solutions**:
1. Enable throttle failsafe: THR_FS_ENABLED = 1
2. Set THR_FS_VALUE to RC receiver failsafe output
3. Calibrate radio with proper failsafe values
4. Test failsafe operation on ground

### Log Analysis for Troubleshooting

#### Essential Log Messages

**ATT (Attitude)**:
- Roll, pitch, yaw angles and rates
- Compare desired vs actual values
- Look for oscillations or tracking errors

**RCOU (RC Output)**:
- Servo/motor output values
- Check for proper range and movement
- Verify outputs match stick inputs

**GPS**:
- Position accuracy (HDOP)
- Satellite count and signal strength
- Velocity and course information

**TECS**:
- Airspeed and altitude control
- Energy height and energy error
- Throttle and pitch demands

#### Common Log Analysis Patterns

**Roll Oscillation**:
- ATT.Roll shows high-frequency oscillation
- RCOU.C1 (aileron) shows rapid movement
- Solution: Reduce ROLL_RATE_P

**Altitude Hunting**:
- TECS.Alt shows constant up/down movement
- TECS.E shows energy error oscillation
- Solution: Increase TECS_TIME_CONST

**Poor GPS Navigation**:
- GPS.HDop >2.0 consistently
- GPS.NSats <6 satellites
- Solution: Check GPS antenna and interference

### Parameter Reset and Recovery

#### Full Parameter Reset

**When Needed**:
- Completely corrupted parameters
- Major configuration change
- Starting fresh configuration

**Procedure**:
1. Back up current parameters (optional)
2. Use ground station "Reset to Default" function
3. Or set FORMAT_VERSION to 0 and reboot
4. Recalibrate all sensors
5. Reconfigure all basic parameters

#### Partial Parameter Reset

**Flight Control Only**:
```
# Reset PID values to defaults
ROLL_RATE_P = 0.1
ROLL_RATE_I = 0.1
ROLL_RATE_D = 0.004
PITCH_RATE_P = 0.08
PITCH_RATE_I = 0.08  
PITCH_RATE_D = 0.003
```

**Navigation Only**:
```
# Reset navigation parameters
WP_RADIUS = 90
NAVL1_PERIOD = 25
NAVL1_DAMPING = 0.75
```

### Hardware-Related Issues

#### Servo Problems

**Symptoms**: Erratic control surface movement, binding, or no response

**Checks**:
1. Verify servo power supply voltage
2. Check for mechanical binding in linkages
3. Test servo response with direct PWM commands
4. Examine servo output ranges (SERVOn_MIN/MAX)

#### Airspeed Sensor Issues

**Symptoms**: Poor altitude control, unrealistic airspeed readings

**Diagnosis**:
1. Check ARSPD_TUBE_ORDER for pitot tube connection
2. Verify ARSPD_OFFSET calibration at zero airspeed
3. Test sensor response to manual air flow
4. Check for blockages in pitot/static ports

#### Power System Problems

**Symptoms**: Brownouts, servo glitches, unexpected failsafes

**Solutions**:
1. Use adequate battery capacity for flight duration
2. Ensure proper power distribution to servos
3. Check for voltage drops under load
4. Consider separate servo power supply for high-current servos

### Flight Testing Guidelines

#### Ground Testing Checklist

Before first flight with new parameters:

1. **Control Surface Check**:
   - ✓ All surfaces move in correct direction
   - ✓ Full travel available without binding
   - ✓ Failsafe positions are safe
   - ✓ Trim positions are neutral

2. **Parameter Verification**:
   - ✓ Airspeed limits are appropriate
   - ✓ Throttle limits prevent damage
   - ✓ Angle limits within aircraft capability
   - ✓ Failsafe actions are appropriate

3. **Sensor Check**:
   - ✓ GPS has 3D fix with good HDOP
   - ✓ Compass heading is accurate
   - ✓ Airspeed sensor reads zero when stationary
   - ✓ IMU calibration is current

#### Progressive Flight Testing

**Phase 1: Manual Mode**
- Verify basic aircraft control
- Check control surface authority
- Assess handling characteristics
- Confirm center of gravity

**Phase 2: FBWA Mode**  
- Test attitude stabilization
- Check control response
- Verify angle limits
- Test stall recovery

**Phase 3: FBWB Mode**
- Test altitude control
- Verify airspeed control
- Check climb/descent rates
- Test throttle authority

**Phase 4: AUTO Mode**
- Simple waypoint navigation
- Test waypoint completion
- Verify altitude changes
- Check mission execution

#### Test Flight Safety

**Safety Protocols**:
- Always maintain visual contact
- Have experienced pilot ready for manual takeover
- Test new parameters in good weather conditions
- Start with conservative settings and gradually optimize
- Keep detailed log of all parameter changes and results

**Emergency Procedures**:
- Know how to switch to MANUAL mode quickly
- Understand failsafe behavior before flight
- Have predetermined emergency landing areas
- Carry backup flight plans for different scenarios

---

## Summary

This comprehensive configuration guide provides the foundation for successful ArduPlane operation across a wide variety of aircraft types and mission requirements. Proper parameter configuration is essential for safe, reliable autonomous flight.

**Key Takeaways**:

1. **Safety First**: Always prioritize safety margins in parameter settings
2. **Incremental Tuning**: Make small parameter changes and test thoroughly
3. **Documentation**: Keep detailed records of parameter changes and flight results
4. **Mission-Specific**: Adjust parameters based on specific mission requirements
5. **Continuous Improvement**: Regularly review and optimize parameters based on flight experience

**Additional Resources**:
- ArduPilot Official Documentation: https://ardupilot.org/plane/
- Parameter Reference: https://ardupilot.org/plane/docs/parameters.html
- Community Forum: https://discuss.ardupilot.org/
- Flight Logging Analysis: https://logs.ardupilot.org/

For specific aircraft configurations not covered in this guide, use the principles and procedures outlined here as a starting point, adapting parameters based on your aircraft's unique characteristics and flight testing results.

Remember: **When in doubt, be conservative with parameter settings and seek guidance from experienced ArduPilot users or developers.**