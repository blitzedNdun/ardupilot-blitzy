# Rover Parameter Configuration and Tuning Guide

## Overview

The ArduPilot Rover parameter system provides comprehensive configuration control for autonomous ground, surface, and amphibious vehicles. This guide covers all Rover parameters, their default values, configuration procedures, and vehicle-specific settings with safety considerations and migration procedures.

**Source Code References:**
- Primary parameter definitions: `Rover/Parameters.cpp`
- Parameter structure definitions: `Rover/Parameters.h`
- System configuration: `Rover/config.h`
- Core definitions: `Rover/defines.h`

## Parameter System Architecture

The Rover parameter system is organized into two main groups as defined in `Rover/Parameters.cpp`:

### Primary Parameter Group (Parameters Class)
The main parameter group contains core vehicle configuration parameters including basic operation, failsafe settings, driving modes, and essential control parameters.

### Secondary Parameter Group (ParametersG2 Class)
The G2 parameter group contains advanced features, extended functionality, and newer parameters to avoid exceeding the 256 top-level parameter limit.

**Parameter Format Version:** The current parameter format version is **16** as defined in `Parameters.h:32`. This version number increments when incompatible changes are made to the parameter layout.

## Core System Parameters

### Format and Logging Parameters

#### FORMAT_VERSION
**Source:** `Parameters.cpp:14`
- **Description:** EEPROM format version number incremented when changes are made to parameter storage format
- **Default:** 1
- **User Level:** Advanced
- **Range:** Read-only system parameter
- **Safety Impact:** Critical for parameter compatibility across firmware versions

#### LOG_BITMASK  
**Source:** `Parameters.cpp:21`
- **Description:** Bitmap controlling which log types are enabled in onboard logger
- **Default:** `DEFAULT_LOG_BITMASK` (0xFFFF from `config.h:44`)
- **User Level:** Advanced
- **Bitmask Values:**
  - 0: Fast Attitude
  - 1: Medium Attitude  
  - 2: GPS
  - 3: System Performance
  - 4: Throttle
  - 5: Navigation Tuning
  - 7: IMU
  - 8: Mission Commands
  - 9: Battery Monitor
  - 10: Rangefinder
  - 11: Compass
  - 12: Camera
  - 13: Steering
  - 14: RC Input-Output
  - 19: Raw IMU
  - 20: Video Stabilization
  - 21: Optical Flow
- **Configuration:** For microSD-equipped boards, enabling all basic log types (65535) is recommended
- **Performance Impact:** Higher logging rates may affect system performance on slower processors

### Vehicle Operation Parameters

#### INITIAL_MODE
**Source:** `Parameters.cpp:34`
- **Description:** Driving mode to start in on boot, useful for autonomous operation without receiver
- **Default:** Manual mode (Mode::Number::MANUAL)
- **User Level:** Advanced
- **Valid Values:** Same as MODE1-MODE6 parameter values
- **Safety Consideration:** Setting to autonomous modes requires careful failsafe configuration
- **Use Cases:** 
  - Autonomous startup with AUTO_TRIGGER_PIN
  - Remote deployment scenarios
  - Integration with AUTO_KICKSTART functionality

#### AUTO_TRIGGER_PIN
**Source:** `Parameters.cpp:54`
- **Description:** Pin number to enable throttle in auto mode as a safety interlock
- **Default:** -1 (Disabled)
- **User Level:** Standard
- **Values:**
  - -1: Disabled
  - 0-8: APM TriggerPin0-8
  - 50-55: AUX1-AUX6
- **Safety Impact:** **CRITICAL** - Provides hardware safety switch for autonomous operation
- **Configuration:** Pin held low enables motor operation; release stops motors
- **Recommended:** Always configure when using INITIAL_MODE in autonomous modes

#### AUTO_KICKSTART
**Source:** `Parameters.cpp:63`
- **Description:** X-axis acceleration threshold to trigger motor start in auto mode
- **Default:** 0.0 m/s²
- **User Level:** Standard
- **Range:** 0-20 m/s²
- **Units:** m/s²
- **Increment:** 0.1
- **Safety Impact:** Prevents unwanted movement; 0 = immediate start when mode engaged
- **Recommended Values:**
  - Normal operation: 0.5-1.0 m/s²
  - High-security applications: 2.0+ m/s²

### Speed and Throttle Control

#### CRUISE_SPEED
**Source:** `Parameters.cpp:72`
- **Description:** Target speed for autonomous missions and navigation
- **Default:** `CRUISE_SPEED` (2 m/s from `config.h:42`)
- **User Level:** Standard
- **Range:** 0-100 m/s
- **Units:** m/s
- **Increment:** 0.1
- **Safety Impact:** **HIGH** - Affects mission execution speed and collision avoidance timing
- **Vehicle-Specific Recommendations:**
  - **Rovers:** 1-5 m/s depending on terrain and obstacles
  - **Boats:** 2-10 m/s based on hull design and conditions
  - **Balance Bots:** 0.5-2 m/s for stability

#### CRUISE_THROTTLE
**Source:** `Parameters.cpp:82`
- **Description:** Base throttle percentage estimate for achieving CRUISE_SPEED
- **Default:** 50%
- **User Level:** Standard
- **Range:** 0-100%
- **Units:** %
- **Increment:** 1
- **Tuning Process:**
  1. Set to estimated value based on vehicle weight and motor characteristics
  2. Monitor actual throttle usage during missions
  3. Adjust to match typical cruise throttle requirement
- **Performance Impact:** Incorrect values cause speed oscillations and inefficient operation

### Pilot Input Configuration

#### PILOT_STEER_TYPE
**Source:** `Parameters.cpp:89`
- **Description:** Pilot RC input interpretation method
- **Default:** 0 (Default)
- **User Level:** Standard
- **Values:**
  - 0: Default - Standard steering input
  - 1: Two Paddles Input - Left/right paddle configuration
  - 2: Direction reversed when backing up
  - 3: Direction unchanged when backing up
- **Vehicle-Specific Applications:**
  - **Tank-style vehicles:** Option 1 for dual track control
  - **Boats with reverse:** Options 2/3 for intuitive backing maneuvers

## Failsafe System Parameters

### Critical Safety Parameters

#### FS_ACTION
**Source:** `Parameters.cpp:96`
- **Description:** Action to take when failsafe condition occurs
- **Default:** Hold (2)
- **User Level:** Standard
- **Values:**
  - 0: Nothing - Continue current operation
  - 1: RTL - Return to Launch
  - 2: Hold - Stop and maintain position
  - 3: SmartRTL or RTL - Intelligent return path
  - 4: SmartRTL or Hold - Intelligent return or stop
  - 5: Terminate - Emergency stop
  - 6: Loiter or Hold - Circle or stop
- **Safety Impact:** **CRITICAL** - Determines vehicle behavior during emergencies
- **Recommended Settings:**
  - **Open areas:** RTL (1) or SmartRTL or RTL (3)
  - **Confined spaces:** Hold (2) or SmartRTL or Hold (4)
  - **Emergency situations:** Terminate (5) - USE WITH CAUTION

#### FS_TIMEOUT
**Source:** `Parameters.cpp:105`
- **Description:** Time in seconds failsafe condition must persist before action triggered
- **Default:** 1.5 seconds
- **User Level:** Standard
- **Range:** 1-100 seconds
- **Units:** seconds
- **Increment:** 0.5
- **Safety Consideration:** Balance between false triggers and rapid response
- **Recommended Values:**
  - **RC Failsafe:** 1.5-3.0 seconds
  - **GCS Failsafe:** 5-15 seconds
  - **Critical systems:** 1.0-2.0 seconds

#### FS_THR_ENABLE
**Source:** `Parameters.cpp:112`
- **Description:** Throttle failsafe activation method
- **Default:** `FS_THR_ENABLED` (platform dependent)
- **User Level:** Standard
- **Values:**
  - 0: Disabled
  - 1: Enabled
  - 2: Enabled Continue with Mission in Auto
- **Safety Impact:** **CRITICAL** - Primary RC loss detection method
- **Configuration:** Requires proper RC transmitter failsafe setup

#### FS_THR_VALUE
**Source:** `Parameters.cpp:120`
- **Description:** PWM threshold below which throttle failsafe triggers
- **Default:** 910 µs
- **User Level:** Standard
- **Range:** 910-1100 µs
- **Safety Configuration:**
  1. Set RC transmitter failsafe to output <900 µs on throttle channel
  2. Verify FS_THR_VALUE is above transmitted failsafe value
  3. Test failsafe activation by turning off transmitter

#### FS_GCS_ENABLE
**Source:** `Parameters.cpp:127`
- **Description:** Ground Control Station telemetry failsafe
- **Default:** `FS_GCS_DISABLED` (0)
- **User Level:** Standard
- **Values:**
  - 0: Disabled
  - 1: Enabled
  - 2: Enabled Continue with Mission in Auto
- **Safety Consideration:** Enable for missions beyond visual range
- **Timeout:** Controlled by G2.FS_GCS_TIMEOUT parameter (default 5 seconds)

### Advanced Failsafe Parameters

#### FS_CRASH_CHECK
**Source:** `Parameters.cpp:134`
- **Description:** Crash detection and response system
- **Default:** `FS_CRASH_DISABLE` (0)
- **User Level:** Standard
- **Values:**
  - 0: Disabled
  - 1: Hold - Stop vehicle on crash detection
  - 2: HoldAndDisarm - Stop and disarm on crash
- **Detection Method:** Based on attitude angles exceeding G2.CRASH_ANGLE threshold
- **Recommended:** Enable for high-speed or autonomous operations

#### FS_EKF_ACTION
**Source:** `Parameters.cpp:141`
- **Description:** Extended Kalman Filter failsafe response
- **Default:** `FS_EKF_HOLD` (1)
- **User Level:** Advanced
- **Values:**
  - 0: Disabled
  - 1: Hold - Stop on EKF failure
  - 2: ReportOnly - Log but continue operation
- **Safety Impact:** **HIGH** - Navigation system integrity monitoring
- **Threshold:** Controlled by FS_EKF_THRESH parameter

#### FS_EKF_THRESH
**Source:** `Parameters.cpp:148`
- **Description:** EKF variance threshold for failsafe trigger
- **Default:** 0.8
- **User Level:** Advanced
- **Values:**
  - 0.6: Strict - More sensitive detection
  - 0.8: Default - Balanced sensitivity
  - 1.0: Relaxed - Less sensitive detection
- **Tuning:** Lower values trigger failsafe more readily

## Flight Mode Configuration

### Mode Selection Parameters

#### MODE_CH
**Source:** `Parameters.cpp:154`
- **Description:** RC Channel for driving mode control
- **Default:** `MODE_CHANNEL` (8 from `config.h:22`)
- **User Level:** Advanced
- **Valid Channels:** 5, 6, 7, or 8 only (enforced by `config.h:24-28`)
- **Configuration:** Map to RC transmitter 3-position or 6-position switch

#### MODE1 through MODE6
**Source:** `Parameters.cpp:161-192`
- **Description:** Driving modes for each switch position
- **Default:** Manual (0) for all positions
- **User Level:** Standard
- **Switch Position Mappings:**
  - MODE1: 910-1230 µs and >2049 µs
  - MODE2: 1231-1360 µs
  - MODE3: 1361-1490 µs
  - MODE4: 1491-1620 µs
  - MODE5: 1621-1749 µs
  - MODE6: 1750-2049 µs

**Available Modes:**
- 0: Manual - Direct pilot control
- 1: Acro - Rate-controlled steering
- 3: Steering - Heading-hold steering
- 4: Hold - Stop and maintain position
- 5: Loiter - Circle current position
- 6: Follow - Follow target beacon
- 7: Simple - Simplified control relative to launch heading
- 8: Dock - Autonomous docking (if enabled)
- 9: Circle - Circle around point
- 10: Auto - Execute stored mission
- 11: RTL - Return to Launch
- 12: SmartRTL - Intelligent return path
- 15: Guided - Accept external navigation commands

**Recommended Mode Configurations:**

**Basic Setup:**
- MODE1: Manual (0)
- MODE2: Hold (4)
- MODE3: Auto (10)

**Advanced Setup:**
- MODE1: Manual (0)
- MODE2: Acro (1)
- MODE3: Steering (3)
- MODE4: Hold (4)
- MODE5: Auto (10)
- MODE6: RTL (11)

## G2 Advanced Parameters

### Vehicle Frame Configuration

#### G2.FRAME_CLASS
**Source:** `Parameters.cpp:430`
- **Description:** Vehicle frame class selection
- **Default:** 1 (Rover)
- **User Level:** Standard
- **Values:**
  - 0: Undefined
  - 1: Rover - Standard ground vehicle
  - 2: Boat - Surface water vehicle
  - 3: BalanceBot - Self-balancing robot
- **Impact:** Affects control algorithms, default parameters, and available features
- **Reboot Required:** Parameter change requires system restart

#### G2.FRAME_TYPE
**Source:** `Parameters.cpp:476`
- **Description:** Detailed frame type for specialized configurations
- **Default:** 0 (Undefined)
- **User Level:** Standard
- **Reboot Required:** True
- **Values:**
  - 0: Undefined - Standard configuration
  - 1: Omni3 - Three-wheeled omnidirectional
  - 2: OmniX - X-configuration omnidirectional
  - 3: OmniPlus - Plus-configuration omnidirectional
  - 4: Omni3Mecanum - Three-wheeled mecanum

### Balance Bot Parameters

#### G2.BAL_PITCH_MAX
**Source:** `Parameters.cpp:453`
- **Description:** Maximum pitch angle at 100% throttle for balance bots
- **Default:** 10 degrees
- **User Level:** Standard
- **Range:** 0-15 degrees
- **Units:** degrees
- **Increment:** 0.1
- **Safety Impact:** **HIGH** - Excessive values can cause instability
- **Tuning:** Start low and increase gradually while testing stability

#### G2.BAL_PITCH_TRIM
**Source:** `Parameters.cpp:542`
- **Description:** Balance bot pitch trim for center of mass offset
- **Default:** 0 degrees
- **User Level:** Standard
- **Range:** -2 to 2 degrees
- **Units:** degrees
- **Increment:** 0.1
- **Purpose:** Compensate for uneven weight distribution

### Navigation and Control Parameters

#### G2.TURN_RADIUS
**Source:** `Parameters.cpp:399`
- **Description:** Vehicle turn radius at low speeds
- **Default:** 0.9 meters
- **User Level:** Standard
- **Range:** 0-10 meters
- **Units:** meters
- **Increment:** 0.1
- **Impact:** Lower values enable tighter turns in steering mode
- **Vehicle-Specific Tuning:**
  - **Small rovers:** 0.3-1.0m
  - **Large vehicles:** 2.0-5.0m
  - **Boats:** 3.0-10.0m depending on hull design

#### G2.ACRO_TURN_RATE
**Source:** `Parameters.cpp:408`
- **Description:** Maximum turn rate in Acro mode
- **Default:** 180 degrees/second
- **User Level:** Standard
- **Range:** 0-360 degrees/second
- **Units:** deg/s
- **Increment:** 1
- **Safety Consideration:** High values may cause instability

#### G2.RTL_SPEED
**Source:** `Parameters.cpp:423`
- **Description:** Default speed for Return-to-Launch operations
- **Default:** 0.0 (use WP_SPEED or CRUISE_SPEED)
- **User Level:** Standard
- **Range:** 0-100 m/s
- **Units:** m/s
- **Increment:** 0.1
- **Configuration:** Set to 0 to use standard navigation speeds

### Loiter Parameters

#### G2.LOIT_TYPE
**Source:** `Parameters.cpp:483`
- **Description:** Loiter behavior when moving to target point
- **Default:** 0 (Forward or reverse to target)
- **User Level:** Standard
- **Values:**
  - 0: Forward or reverse to target point
  - 1: Always face bow towards target point
  - 2: Always face stern towards target point
- **Vehicle Applications:**
  - **Boats:** Option 1 for bow-first positioning
  - **Work vehicles:** Option 2 for equipment positioning

#### G2.LOIT_RADIUS
**Source:** `Parameters.cpp:516`
- **Description:** Radius within which vehicle drifts at target position
- **Default:** 2 meters
- **User Level:** Standard
- **Range:** 0-20 meters
- **Units:** meters
- **Increment:** 1
- **Purpose:** Defines acceptable position accuracy in loiter mode

#### G2.LOIT_SPEED_GAIN
**Source:** `Parameters.cpp:582`
- **Description:** Aggressiveness of drift correction in loiter mode
- **Default:** 0.5
- **User Level:** Advanced
- **Range:** 0-5
- **Increment:** 0.01
- **Tuning:** Higher values = faster correction, may cause oscillation

### Speed Control Parameters

#### G2.SPEED_MAX
**Source:** `Parameters.cpp:574`
- **Description:** Maximum vehicle speed at full throttle
- **Default:** 0.0 (auto-estimate from CRUISE_SPEED and CRUISE_THROTTLE)
- **User Level:** Advanced
- **Range:** 0-30 m/s
- **Units:** m/s
- **Increment:** 0.1
- **Configuration:** Leave at 0 for automatic estimation or set measured maximum speed

### Advanced Options

#### G2.STICK_MIXING
**Source:** `Parameters.cpp:551`
- **Description:** Pilot steering input mixing in autonomous modes
- **Default:** 0 (Disabled)
- **User Level:** Advanced
- **Values:**
  - 0: Disabled - No pilot override in auto modes
  - 1: Enabled - Pilot input added to autonomous control
- **Safety Consideration:** Enable for maintaining pilot override capability

#### G2.MANUAL_OPTIONS
**Source:** `Parameters.cpp:613`
- **Description:** Manual mode behavioral options
- **Default:** 0
- **User Level:** Advanced
- **Bitmask:** 0: Enable steering speed scaling
- **Feature:** Reduces steering sensitivity at higher speeds

#### G2.MANUAL_STR_EXPO
**Source:** `Parameters.cpp:627`
- **Description:** Manual steering exponential curve
- **Default:** 0 (Disabled)
- **User Level:** Advanced
- **Range:** -0.5 to 0.95
- **Values:**
  - 0: Disabled
  - 0.1: Very Low
  - 0.2: Low
  - 0.3: Medium
  - 0.4: High
  - 0.5: Very High
- **Effect:** Higher values make steering less sensitive around center

### Guided Mode Options

#### G2.GUID_OPTIONS
**Source:** `Parameters.cpp:606`
- **Description:** Guided mode behavior options
- **Default:** 0
- **User Level:** Advanced
- **Bitmask:** 6: SCurves used for navigation
- **Feature:** Enables smooth curved paths in guided mode

### Mission Parameters

#### G2.MIS_DONE_BEHAVE
**Source:** `Parameters.cpp:531`
- **Description:** Behavior after mission completion
- **Default:** 0 (Hold in Auto Mode)
- **User Level:** Standard
- **Values:**
  - 0: Hold in Auto Mode
  - 1: Loiter in Auto Mode
  - 2: Acro Mode
  - 3: Manual Mode
- **Safety Consideration:** Choose based on operational requirements and safety needs

### Failsafe Options

#### G2.FS_OPTIONS
**Source:** `Parameters.cpp:589`
- **Description:** Additional failsafe behavior options
- **Default:** 0
- **User Level:** Advanced
- **Bitmask:** 0: Failsafe enabled in Hold mode
- **Impact:** Allows failsafe triggers even when in Hold mode

#### G2.FS_GCS_TIMEOUT
**Source:** `Parameters.cpp:636`
- **Description:** Ground Control Station failsafe timeout
- **Default:** 5 seconds
- **User Level:** Standard
- **Range:** 2-120 seconds
- **Units:** seconds
- **Increment:** 1
- **Configuration:** Balance between communication reliability and response time

### Crash Protection

#### G2.CRASH_ANGLE
**Source:** `Parameters.cpp:462`
- **Description:** Pitch/Roll angle limit for crash detection
- **Default:** 0 (Disabled)
- **User Level:** Standard
- **Range:** 0-60 degrees
- **Units:** degrees
- **Increment:** 1
- **Safety Impact:** **HIGH** - Set to 0 to disable crash checking
- **Recommended Values:**
  - **Normal rovers:** 30-45 degrees
  - **Balance bots:** Default 30 degrees (set automatically)
  - **Boats:** 15-25 degrees

## Vehicle-Specific Configuration Examples

### Standard Rover Configuration

**Frame Setup:**
```
G2.FRAME_CLASS = 1  # Rover
G2.FRAME_TYPE = 0   # Standard
```

**Basic Parameters:**
```
CRUISE_SPEED = 3.0        # 3 m/s cruise speed
CRUISE_THROTTLE = 60      # 60% throttle estimate
G2.TURN_RADIUS = 1.5      # 1.5m turning radius
G2.SPEED_MAX = 8.0        # 8 m/s maximum speed
```

**Safety Configuration:**
```
FS_ACTION = 2             # Hold on failsafe
FS_TIMEOUT = 2.0          # 2 second timeout
FS_THR_ENABLE = 1         # Enable throttle failsafe
FS_GCS_ENABLE = 1         # Enable GCS failsafe
G2.CRASH_ANGLE = 35       # 35 degree crash detection
```

### Boat Configuration

**Frame Setup:**
```
G2.FRAME_CLASS = 2  # Boat
G2.FRAME_TYPE = 0   # Standard
```

**Marine-Specific Parameters:**
```
CRUISE_SPEED = 5.0        # 5 m/s cruise speed
G2.TURN_RADIUS = 8.0      # 8m turning radius for hull
G2.LOIT_TYPE = 1          # Always face bow forward
G2.LOIT_RADIUS = 5        # 5m loiter radius
G2.CRASH_ANGLE = 20       # 20 degree roll limit
```

**Navigation Tuning:**
```
G2.LOIT_SPEED_GAIN = 0.3  # Gentle loiter correction
G2.RTL_SPEED = 3.0        # Conservative RTL speed
```

### Balance Bot Configuration

**Frame Setup:**
```
G2.FRAME_CLASS = 3  # BalanceBot
G2.FRAME_TYPE = 0   # Standard
```

**Balance-Specific Parameters:**
```
G2.BAL_PITCH_MAX = 8.0    # 8 degree max pitch
G2.BAL_PITCH_TRIM = 0.0   # No trim (adjust as needed)
CRUISE_SPEED = 1.0        # 1 m/s conservative speed
G2.TURN_RADIUS = 0.3      # Tight turning
G2.CRASH_ANGLE = 30       # Auto-set crash detection
```

**Control Tuning:**
```
G2.ACRO_TURN_RATE = 90    # Conservative turn rate
G2.MANUAL_STR_EXPO = 0.2  # Light steering expo
```

### Sailboat Configuration

**Frame Setup:**
```
G2.FRAME_CLASS = 2  # Boat (sailboat uses boat class)
G2.FRAME_TYPE = 0   # Standard
```

**Sailboat-Specific Libraries:**
The G2.sailboat parameter group (Parameters.cpp:559) provides comprehensive sailboat control including:
- Wind vane integration (G2.windvane)
- Sail angle control
- Heel angle limiting
- No-go zone configuration
- Tacking behavior

*Note: Detailed sailboat configuration requires separate documentation due to complexity*

## Parameter Migration and Conversion

### Conversion Table Overview

The Rover parameter system includes an automatic conversion system for handling parameter name changes and system upgrades. The conversion table is defined in `Parameters.cpp:721-765`.

### Major Parameter Migrations

#### Battery Parameter Migration
Legacy battery parameters are automatically converted to the new BATT_ parameter system:

```cpp
// Source: Parameters.cpp:722-727
{ k_param_battery_monitoring, 0, AP_PARAM_INT8,  "BATT_MONITOR" },
{ k_param_battery_volt_pin,   0, AP_PARAM_INT8,  "BATT_VOLT_PIN" },
{ k_param_battery_curr_pin,   0, AP_PARAM_INT8,  "BATT_CURR_PIN" },
{ k_param_volt_div_ratio,     0, AP_PARAM_FLOAT, "BATT_VOLT_MULT" },
{ k_param_curr_amp_per_volt,  0, AP_PARAM_FLOAT, "BATT_AMP_PERVOLT" },
{ k_param_pack_capacity,      0, AP_PARAM_INT32, "BATT_CAPACITY" },
```

#### Serial Parameter Migration
Serial baud rate parameters are converted to the centralized serial manager:

```cpp
// Source: Parameters.cpp:728-730
{ k_param_serial0_baud, 0, AP_PARAM_INT16, "SERIAL0_BAUD" },
{ k_param_serial1_baud, 0, AP_PARAM_INT16, "SERIAL1_BAUD" },
{ k_param_serial2_baud, 0, AP_PARAM_INT16, "SERIAL2_BAUD" },
```

#### Motor Parameter Migration
Motor throttle limits are moved to the motor library:

```cpp
// Source: Parameters.cpp:731-732
{ k_param_throttle_min_old, 0, AP_PARAM_INT8, "MOT_THR_MIN" },
{ k_param_throttle_max_old, 0, AP_PARAM_INT8, "MOT_THR_MAX" },
```

#### Navigation Parameter Migration
Waypoint navigation parameters are migrated to the new navigation system:

```cpp
// Source: Parameters.cpp:734-737
{ k_param_waypoint_radius_old, 0, AP_PARAM_FLOAT, "WP_RADIUS" },
{ k_param_g2, 299, AP_PARAM_INT16, "WP_PIVOT_ANGLE" },
{ k_param_g2, 363, AP_PARAM_INT16, "WP_PIVOT_RATE" },
{ k_param_g2, 491, AP_PARAM_FLOAT, "WP_PIVOT_DELAY" },
```

#### Sailboat Parameter Migration
Legacy sailboat parameters are converted to the new sailboat subsystem:

```cpp
// Source: Parameters.cpp:738-742
{ k_param_g2, 32, AP_PARAM_FLOAT, "SAIL_ANGLE_MIN" },
{ k_param_g2, 33, AP_PARAM_FLOAT, "SAIL_ANGLE_MAX" },
{ k_param_g2, 34, AP_PARAM_FLOAT, "SAIL_ANGLE_IDEAL" },
{ k_param_g2, 35, AP_PARAM_FLOAT, "SAIL_HEEL_MAX" },
{ k_param_g2, 36, AP_PARAM_FLOAT, "SAIL_NO_GO_ANGLE" },
```

### G2 Object Conversions

Recent firmware versions include G2 object conversions for major subsystems:

```cpp
// Source: Parameters.cpp:836-861
#if AP_AIRSPEED_ENABLED
    { &airspeed, airspeed.var_info, 37 },
#endif
#if AP_AIS_ENABLED
    { &ais, ais.var_info, 50 },
#endif
#if AP_FENCE_ENABLED
    { &fence, fence.var_info, 17 },
#endif
// Additional conversions for stats, scripting, gripper
```

### Manual Migration Procedures

#### Pre-Upgrade Backup
1. Connect to vehicle with ground control station
2. Go to Config/Tuning → Full Parameters
3. Save current parameters to file: `Save Params`
4. Keep backup file for rollback if needed

#### Post-Upgrade Verification
1. After firmware upgrade, check parameter values
2. Verify critical safety parameters (failsafe settings)
3. Test all configured modes before flight
4. Verify motor directions and control responses

#### Troubleshooting Migration Issues
1. **Parameters reset to defaults:** Restore from backup file
2. **Some parameters missing:** Check conversion table for new names
3. **Unexpected behavior:** Compare old vs new parameter values
4. **Performance changes:** Re-tune control parameters if needed

## Safety-Critical Parameter Guidelines

### Mandatory Safety Checks

Before operating any Rover vehicle, verify these critical parameters:

#### Failsafe System Verification
1. **FS_THR_ENABLE = 1** (Enabled)
2. **FS_THR_VALUE < 950** (Below normal RC range)
3. **FS_ACTION** set to appropriate response (1=RTL, 2=Hold)
4. **FS_TIMEOUT** set to reasonable value (1.5-3.0 seconds)

#### Mode Configuration Safety
1. **MODE1** should always be Manual (0) for emergency control
2. At least one mode should be Hold (4) for immediate stop
3. Avoid setting all modes to autonomous for safety

#### Speed and Control Limits
1. **CRUISE_SPEED** appropriate for vehicle and environment
2. **G2.SPEED_MAX** set to safe maximum (or 0 for auto-estimate)
3. **G2.CRASH_ANGLE** configured for vehicle type (0 to disable)

### Vehicle-Specific Safety Requirements

#### Rover Safety Parameters
- **G2.CRASH_ANGLE:** 30-45 degrees recommended
- **CRUISE_SPEED:** Start conservative, increase gradually
- **FS_ACTION:** RTL (1) for open areas, Hold (2) for confined spaces

#### Boat Safety Parameters  
- **G2.CRASH_ANGLE:** 15-25 degrees (boats can heel significantly)
- **G2.LOIT_RADIUS:** Larger values (5-10m) account for momentum
- **FS_ACTION:** Hold (2) often preferred to prevent grounding

#### Balance Bot Safety Parameters
- **G2.BAL_PITCH_MAX:** Start at 5 degrees, increase carefully
- **G2.CRASH_ANGLE:** Auto-set to 30 degrees
- **CRUISE_SPEED:** Conservative values (0.5-2.0 m/s)

### Parameter Range Safety Limits

#### Critical Safety Ranges
- **FS_TIMEOUT:** Minimum 1.0 second (prevents false triggers)
- **FS_THR_VALUE:** 910-950 µs (below normal RC range)
- **G2.BAL_PITCH_MAX:** Maximum 15 degrees (prevents instability)
- **G2.CRASH_ANGLE:** Maximum 60 degrees (reasonable tilt limit)

#### Performance Safety Limits
- **CRUISE_SPEED:** Vehicle-appropriate maximum
- **G2.ACRO_TURN_RATE:** Maximum 360 deg/s
- **G2.TURN_RADIUS:** Minimum 0.1m (prevents control issues)

## Parameter Tuning Procedures

### Initial Setup Sequence

1. **Vehicle Identification**
   - Set G2.FRAME_CLASS correctly
   - Set G2.FRAME_TYPE if using specialized configuration
   - Reboot after frame changes

2. **Basic Speed Calibration**
   - Set conservative CRUISE_SPEED
   - Estimate CRUISE_THROTTLE based on vehicle
   - Test in manual mode and adjust

3. **Safety System Configuration**
   - Configure all failsafe parameters
   - Test failsafe activation (RC off, GCS disconnect)
   - Verify proper failsafe behavior

4. **Mode Setup**
   - Configure mode switch positions
   - Test each mode thoroughly
   - Ensure Manual mode always accessible

5. **Navigation Tuning**
   - Set appropriate G2.TURN_RADIUS
   - Configure loiter parameters if used
   - Test waypoint navigation

### Performance Optimization

#### Speed Control Tuning
1. Monitor actual vs target speed in missions
2. Adjust CRUISE_THROTTLE to minimize speed error
3. Set G2.SPEED_MAX to measured maximum (optional)
4. Fine-tune using throttle and navigation PID parameters

#### Steering Response Tuning
1. Test steering response in Acro mode
2. Adjust G2.ACRO_TURN_RATE for desired responsiveness  
3. Tune steering PID parameters for stability
4. Optimize G2.TURN_RADIUS for path following

#### Vehicle-Specific Optimizations
- **Rovers:** Focus on traction limits and roll stability
- **Boats:** Account for hydrodynamic forces and momentum
- **Balance Bots:** Prioritize stability over performance

## Troubleshooting Common Parameter Issues

### Parameter Not Saving
**Symptoms:** Parameter changes revert after reboot
**Causes:** 
- EEPROM corruption
- Invalid parameter value
- Insufficient storage space

**Solutions:**
1. Perform parameter reset and reconfigure
2. Check parameter value ranges
3. Update firmware to clear storage issues

### Failsafe Not Triggering
**Symptoms:** Vehicle continues operation when it should failsafe
**Causes:**
- FS_THR_VALUE set incorrectly
- RC transmitter not configured for failsafe
- FS_TIMEOUT too long

**Solutions:**
1. Verify RC transmitter failsafe setup
2. Check FS_THR_VALUE with RC calibration
3. Test failsafe activation systematically

### Unexpected Mode Changes
**Symptoms:** Vehicle changes modes unexpectedly
**Causes:**
- MODE_CH interference or incorrect channel
- Mode switch positions overlapping
- RC signal noise

**Solutions:**
1. Verify MODE_CH assignment
2. Check RC calibration and switch positions  
3. Inspect RC wiring and connections

### Poor Navigation Performance
**Symptoms:** Vehicle overshoots waypoints or follows poor paths
**Causes:**
- Incorrect CRUISE_SPEED or CRUISE_THROTTLE
- G2.TURN_RADIUS too large/small
- Navigation PID parameters need tuning

**Solutions:**
1. Calibrate speed parameters first
2. Adjust turn radius for vehicle dynamics
3. Tune navigation PID controllers

## Advanced Configuration Topics

### Multi-Vehicle Operations
- Ensure unique MAV_SYSID for each vehicle
- Consider coordinated failsafe actions
- Configure appropriate communication channels

### Integration with External Systems
- Configure appropriate serial protocols
- Set up companion computer communication
- Configure external sensor integration

### Custom Frame Configurations
- Use G2.FRAME_TYPE for specialized setups
- Consider custom motor mixing requirements
- Validate control authority for unusual configurations

### Environmental Adaptations
- Adjust parameters for temperature effects
- Consider altitude effects for performance
- Account for seasonal operational changes

## Conclusion

The ArduPilot Rover parameter system provides comprehensive control over vehicle behavior across diverse platforms and applications. Proper configuration requires understanding the parameter relationships, safety implications, and vehicle-specific requirements.

**Key Configuration Principles:**
1. **Safety First:** Always configure failsafe systems before operation
2. **Incremental Tuning:** Start conservative and optimize gradually  
3. **Systematic Testing:** Verify each parameter change thoroughly
4. **Documentation:** Keep records of configuration changes and rationale

**For Further Information:**
- Rover flight mode documentation
- Hardware-specific configuration guides  
- PID tuning procedures for attitude and navigation control
- Mission planning and execution documentation

**Parameter Reference Sources:**
- `Rover/Parameters.cpp` - Complete parameter definitions with @Param documentation
- `Rover/Parameters.h` - Parameter structure and type definitions
- `Rover/config.h` - System configuration defaults
- `Rover/defines.h` - System constants and enumerations

This configuration guide provides the foundation for safe and effective Rover operation across all supported vehicle types and applications.