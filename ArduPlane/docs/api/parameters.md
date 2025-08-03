# ArduPlane Parameter API Reference

## Overview

This comprehensive reference documents all ArduPlane-specific configuration parameters, providing detailed safety information, tuning guidance, and operational context for fixed-wing aircraft autopilot systems. Parameters control every aspect of flight behavior from basic stabilization to advanced autonomous operations.

**⚠️ SAFETY WARNING**: Many parameters directly affect flight safety. Always test parameter changes in simulation or on the ground with propeller removed before flight. Incorrect parameter values can cause crashes, flyaways, or loss of control.

## Parameter Backup and Restoration

### Backup Procedures

Before making any parameter changes, always create a backup:

1. **Ground Control Station Backup**:
   ```
   Mission Planner: CONFIG → Full Parameter List → Save to File
   QGroundControl: Vehicle Setup → Parameters → Tools → Save to File
   MAVProxy: param save /path/to/backup.parm
   ```

2. **Command Line Backup**:
   ```bash
   # Save all parameters
   mavproxy.py --master=/dev/ttyUSB0 --cmd="param save backup_YYYY-MM-DD.parm"
   ```

### Restoration Procedures

To restore parameters from backup:

1. **Complete Parameter Reset** (if needed):
   ```
   IMPORTANT: Only use if vehicle is completely misconfigured
   param set FORMAT_VERSION 0  # Forces parameter reset on next boot
   Reboot autopilot
   ```

2. **Selective Parameter Restore**:
   ```
   Load parameter file in GCS and compare with current values
   Upload only the parameters you want to change
   ```

### Parameter Safety Guidelines

- **Test in SITL First**: Always validate parameter changes in simulation
- **Backup Before Changes**: Save parameters before any modifications
- **Incremental Changes**: Make small adjustments and test between changes
- **Monitor Performance**: Watch for oscillations, excessive control surface movement, or instability
- **Document Changes**: Keep notes of what parameters were changed and why

---

## Flight Control Parameters

### Attitude Control Parameters

#### PTCH_TRIM_DEG - Pitch Trim Offset
- **Range**: -45 to 45 degrees
- **Default**: 0.0
- **Units**: degrees
- **Safety Critical**: ⚠️ HIGH

**Description**: Sets the pitch angle offset for level flight. This parameter compensates for aircraft center of gravity (CG) variations and control surface trim requirements.

**Safety Implications**:
- **Safe Range**: ±5 degrees for most aircraft
- **Critical Range**: Beyond ±10 degrees may indicate CG problems or control surface issues
- **Warning**: Large values (>15°) can cause stall or dive conditions

**Tuning Guide**:
1. **Initial Setup**: Set to 0 and perform ground-level calibration
2. **Flight Test**: In FBWA mode, observe if aircraft climbs or dives in level flight
3. **Adjustment**: If aircraft dives, increase PTCH_TRIM_DEG; if climbs, decrease
4. **Fine Tuning**: Make 1-2 degree adjustments until aircraft maintains level flight

**Related Parameters**:
- `STAB_PITCH_DOWN`: Pitch down in low throttle conditions
- `ALT_OFFSET`: Global altitude offset
- [Flight Modes API](flight_modes.md#stabilization-modes)

#### STAB_PITCH_DOWN - Low Throttle Pitch Down Trim
- **Range**: 0 to 15 degrees
- **Default**: 2.0
- **Units**: degrees
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Degrees of down pitch added when throttle is below TRIM_THROTTLE in FBWA and AUTOTUNE modes. Prevents stalls during gliding or landing approaches.

**Safety Implications**:
- **Recommended Range**: 2-5 degrees for most aircraft
- **Zero Risk**: Setting to 0 disables feature but may cause stalls in glides
- **High Risk**: Values >10 degrees can cause excessive dive in engine-out situations

**Tuning Examples**:
- **Gliders**: 0-1 degrees (rely on pilot technique)
- **Training Aircraft**: 2-3 degrees (moderate stall protection)
- **High Performance**: 3-5 degrees (aggressive stall prevention)

#### LEVEL_ROLL_LIMIT - Level Flight Roll Limit
- **Range**: 0 to 45 degrees
- **Default**: 5
- **Units**: degrees
- **Safety Critical**: ⚠️ HIGH

**Description**: Maximum bank angle during takeoff (below 5m AGL) and landing flare. Prevents wing strikes and maintains directional control.

**Safety Implications**:
- **Critical Threshold**: Must be less than aircraft's maximum safe bank angle near ground
- **Runway Safety**: Prevents wing or tip strikes during ground operations
- **Wind Handling**: Allows enough authority for crosswind corrections

**Aircraft-Specific Recommendations**:
- **High-wing trainers**: 5-8 degrees
- **Low-wing sport aircraft**: 3-5 degrees
- **Large wingspan aircraft**: 2-3 degrees
- **Aerobatic aircraft**: 8-12 degrees

---

## Navigation Parameters

### Waypoint Navigation

#### WP_RADIUS - Waypoint Radius
- **Range**: 1 to 32767 meters
- **Default**: 90 meters
- **Units**: meters
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Defines the maximum distance from a waypoint that indicates waypoint completion. Aircraft will begin turning to next waypoint when crossing finish line perpendicular to flight path.

**Safety Implications**:
- **Small Values**: May cause looping if turn radius exceeds waypoint radius
- **Large Values**: May cause overshooting of intended flight path
- **Terrain Clearance**: Must consider obstacles near waypoints

**Sizing Guidelines**:
```
WP_RADIUS ≥ (Airspeed² / (9.81 × tan(max_bank_angle))) × 1.5

Example for 15 m/s airspeed, 45° bank:
WP_RADIUS ≥ (15² / (9.81 × tan(45°))) × 1.5 = 34 meters
```

**Aircraft Type Recommendations**:
- **Small trainers**: 30-60 meters
- **Medium aircraft**: 60-120 meters
- **Large/fast aircraft**: 120-300 meters
- **Racing/aerobatic**: 20-50 meters

#### WP_LOITER_RAD - Waypoint Loiter Radius  
- **Range**: -32767 to 32767 meters
- **Default**: 60 meters
- **Units**: meters
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Loiter circle radius. Negative values create counter-clockwise turns, positive creates clockwise turns.

**Safety Considerations**:
- **Minimum Radius**: Must exceed aircraft minimum turn radius
- **Airspace**: Consider airspace restrictions and other traffic
- **Wind Effect**: Loiter radius effectively decreases in strong winds

**Direction Selection Guide**:
- **Positive (Clockwise)**: Standard for most operations
- **Negative (Counter-clockwise)**: Use for:
  - Maintaining visual contact from observer position
  - Traffic pattern compliance
  - Obstacle avoidance considerations

#### RTL_ALTITUDE - Return to Launch Altitude
- **Range**: -1 to 32767 meters
- **Default**: 100 meters
- **Units**: meters above home
- **Safety Critical**: ⚠️ HIGH

**Description**: Target altitude for RTL mode. Value of -1 maintains current altitude.

**Safety Critical Settings**:
- **Minimum Safe**: Must clear all obstacles between aircraft and home
- **Terrain Clearance**: Add 50-100m above highest terrain
- **Airspace Compliance**: Respect altitude restrictions
- **Power Considerations**: Balance safety vs battery consumption

**Regional Considerations**:
- **Flat terrain**: 100-150 meters typical
- **Mountainous terrain**: 300-500 meters or higher
- **Urban areas**: Consider building heights + safety margin
- **Restricted airspace**: Comply with maximum altitudes

#### CRUISE_ALT_FLOOR - Minimum FBWB/Cruise Altitude
- **Range**: 0 to 32767 meters
- **Default**: 0 (disabled)
- **Units**: meters above home
- **Safety Critical**: ⚠️ HIGH

**Description**: Minimum altitude enforced in FBWB and CRUISE modes. Aircraft will not descend below this altitude and will climb if below.

**Safety Applications**:
- **Terrain Avoidance**: Prevents controlled flight into terrain
- **Obstacle Clearance**: Maintains safe altitude above obstacles
- **Regulatory Compliance**: Ensures minimum flight altitudes

**Setting Guidelines**:
- **Disabled (0)**: Only for experienced pilots in safe areas
- **Terrain Following**: Set 50-100m above terrain
- **Urban Operations**: Consider obstacle heights
- **Training**: Set conservative altitude for student pilots

---

## Airspeed Parameters

### Airspeed Control System

#### AIRSPEED_CRUISE - Target Cruise Airspeed
- **Range**: 5 to 100 m/s
- **Default**: 12 m/s
- **Units**: m/s (indicated airspeed)
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Target cruise airspeed in automatic throttle modes. This is the primary airspeed reference for autonomous flight.

**Safety Implications**:
- **Stall Safety**: Must be significantly above stall speed (typically 1.3-1.5 × Vs)
- **Efficiency**: Balance between speed and fuel consumption
- **Structural Limits**: Must not exceed aircraft design limits

**Calculation Method**:
```
AIRSPEED_CRUISE = 1.3 × Best_Glide_Speed

Or for training aircraft:
AIRSPEED_CRUISE = 1.4 × Stall_Speed_Clean
```

**Aircraft Examples**:
- **Cessna 172 equivalent**: 25-30 m/s (50-58 kts)
- **Motor glider**: 15-20 m/s (30-39 kts)  
- **Sport aircraft**: 30-40 m/s (58-78 kts)
- **Trainer**: 20-25 m/s (39-49 kts)

#### AIRSPEED_MIN - Minimum Airspeed
- **Range**: 5 to 100 m/s
- **Default**: 10 m/s
- **Units**: m/s (indicated airspeed)
- **Safety Critical**: ⚠️ CRITICAL

**Description**: Minimum airspeed enforced in automatic throttle modes. Critical safety parameter preventing stalls.

**Safety Critical Settings**:
- **Absolute Minimum**: 1.2 × Vs (stall speed)
- **Recommended**: 1.3 × Vs for safety margin
- **Training Aircraft**: 1.4 × Vs for additional safety

**Stall Speed Relationships**:
```
If Vs = 8 m/s (clean stall):
- Absolute minimum: 10 m/s (1.25 × Vs)
- Recommended: 11 m/s (1.3 × Vs)
- Training: 12 m/s (1.5 × Vs)
```

**Configuration Warnings**:
- ⚠️ **CRITICAL**: Setting below 1.2 × Vs risks stall/spin
- ⚠️ **ERROR**: Must be less than AIRSPEED_CRUISE
- ⚠️ **WARNING**: Gap between MIN and CRUISE should be >5 m/s

#### AIRSPEED_MAX - Maximum Airspeed
- **Range**: 5 to 100 m/s
- **Default**: 20 m/s
- **Units**: m/s (indicated airspeed)
- **Safety Critical**: ⚠️ HIGH

**Description**: Maximum airspeed enforced in automatic throttle modes. Prevents structural damage and loss of control.

**Safety Implications**:
- **Structural Protection**: Must not exceed aircraft Vne (never exceed speed)
- **Control Authority**: High speeds may reduce control effectiveness
- **Safety Margin**: Set 10-20% below actual aircraft limits

**Speed Limit Guidelines**:
- **Training Aircraft**: 0.8 × Vne
- **Aerobatic Aircraft**: 0.9 × Vne  
- **Experimental**: Conservative until tested
- **Gliders**: Respect manufacturer limitations

#### AIRSPEED_STALL - Stall Airspeed
- **Range**: 5 to 75 m/s
- **Default**: 0 (uses AIRSPEED_MIN)
- **Units**: m/s (indicated airspeed)
- **Safety Critical**: ⚠️ CRITICAL

**Description**: Aircraft stall speed used for stall prevention and landing calculations. If set to 0, AIRSPEED_MIN is used instead.

**Critical Safety Function**:
- **Stall Prevention**: Enables roll limiting at low airspeeds
- **Landing Performance**: Used for final approach speed calculations
- **Bank Angle Limiting**: Prevents accelerated stalls in turns

**Determination Methods**:
1. **Flight Test**: Determine actual stall speed in clean configuration
2. **Manufacturer Data**: Use published stall speeds
3. **Conservative Estimate**: Add 10% safety margin to published data

**Bank Angle vs Stall Speed**:
```
Stall speed increases with bank angle:
Vs_bank = Vs_level × √(1/cos(bank_angle))

30° bank: Vs increases by 7%
45° bank: Vs increases by 19%
60° bank: Vs increases by 41%
```

---

## Throttle Parameters

### Throttle Control System

#### THR_MIN - Minimum Throttle
- **Range**: -100 to 100%
- **Default**: 0%
- **Units**: percent
- **Safety Critical**: ⚠️ HIGH

**Description**: Minimum throttle percentage in all modes except MANUAL. Negative values enable reverse thrust if hardware supports it.

**Safety Implications**:
- **Engine Protection**: Prevents engine from stopping in flight
- **Reverse Thrust**: Negative values enable braking capability
- **Idle Power**: Maintains engine at safe idle power

**Configuration Examples**:
- **Electric Aircraft**: 0-5% (motor controllers handle idle)
- **Gas Engines**: 5-15% (maintain idle RPM)
- **Reverse Thrust Capable**: -30 to 0% (allows braking)
- **Turbine Engines**: 15-25% (prevent flameout)

#### THR_MAX - Maximum Throttle  
- **Range**: 0 to 100%
- **Default**: 75%
- **Units**: percent
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Maximum throttle percentage in all modes except MANUAL. Limits power to prevent structural damage or loss of control.

**Safety Considerations**:
- **Structural Protection**: Prevent excessive airspeeds
- **Power Management**: Balance performance vs safety
- **Battery Protection**: Limit current draw in electric aircraft

**Recommended Settings**:
- **Training Aircraft**: 60-75% (safe power limit)
- **Sport Aircraft**: 80-90% (higher performance)
- **Electric Racing**: 100% (maximum performance)
- **Long Endurance**: 50-70% (extend flight time)

#### THR_SLEWRATE - Throttle Slew Rate
- **Range**: 0 to 127 %/s
- **Default**: 100 %/s
- **Units**: percent per second
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Maximum rate of throttle change per second. Lower values provide smoother throttle response but slower acceleration.

**Applications**:
- **Engine Protection**: Prevent rapid throttle changes that could damage engine
- **Smooth Flight**: Reduce passenger discomfort
- **Fuel Efficiency**: Optimize fuel consumption patterns

**Engine-Specific Settings**:
- **Electric Motors**: 100-127 %/s (fast response)
- **Gas Engines**: 50-100 %/s (moderate response)
- **Turbine Engines**: 20-50 %/s (slow response)
- **Large Displacement**: 30-70 %/s (prevent backfiring)

---

## Takeoff Parameters

### Automatic Takeoff System

#### TKOFF_THR_MINSPD - Takeoff Minimum Ground Speed
- **Range**: 0 to 30 m/s
- **Default**: 0 m/s
- **Units**: m/s
- **Safety Critical**: ⚠️ HIGH

**Description**: Minimum GPS ground speed required before throttle un-suppression in auto-takeoff. Critical safety parameter for catapult and hand launches.

**Safety Applications**:
- **Hand Launch Protection**: Prevents motor start while in thrower's hands
- **Catapult Integration**: Motor starts only after aircraft leaves catapult
- **Abort Protection**: Prevents motor start during aborted takeoffs

**Launch Type Settings**:
- **Ground Roll**: 0 m/s (throttle active immediately)
- **Hand Launch**: 4-6 m/s (safe clearance speed)
- **Catapult**: 8-12 m/s (catapult exit speed)
- **Bungee Launch**: 6-10 m/s (release detection speed)

#### TKOFF_THR_MINACC - Takeoff Minimum Acceleration
- **Range**: 0 to 30 m/s²
- **Default**: 0 m/s²
- **Units**: m/s²
- **Safety Critical**: ⚠️ HIGH

**Description**: Minimum forward acceleration before enabling ground speed check. Essential for hand launch safety.

**Safety Function**:
- **Hand Launch**: Detects forward motion before enabling throttle
- **Shake Protection**: Prevents GPS noise from triggering throttle
- **Launch Detection**: Distinguishes between handling and launch

**Launch Configuration**:
- **Ground Roll**: 0 m/s² (disabled)
- **Hand Launch**: 12-18 m/s² (typical throwing acceleration)
- **Bungee Launch**: 8-15 m/s² (bungee acceleration)
- **Catapult**: 20-40 m/s² (catapult acceleration)

#### TKOFF_THR_DELAY - Takeoff Throttle Delay
- **Range**: 0 to 127 deciseconds (0.1s units)
- **Default**: 2 (0.2 seconds)
- **Units**: deciseconds
- **Safety Critical**: ⚠️ CRITICAL

**Description**: Delay between acceleration detection and throttle activation. Critical safety parameter for hand launches.

**Safety Requirements**:
- **Hand Launch Minimum**: 2 deciseconds (0.2s) absolute minimum
- **Pusher Propeller**: 3-5 deciseconds (thrower safety)
- **Bungee Launch**: 10-30 deciseconds (release timing)

**Launch Safety Timing**:
```
Hand Launch Sequence:
1. Detect acceleration (TKOFF_THR_MINACC)
2. Wait for delay (TKOFF_THR_DELAY)  
3. Check ground speed (TKOFF_THR_MINSPD)
4. Activate throttle

Total delay = TKOFF_THR_DELAY + GPS_lag (≈0.5s)
```

#### TKOFF_ROTATE_SPD - Takeoff Rotation Speed
- **Range**: 0 to 30 m/s
- **Default**: 0 m/s (immediate)
- **Units**: m/s
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Airspeed at which aircraft transitions from ground run to climb attitude. Zero means immediate climb attitude.

**Safety Implications**:
- **Ground Control**: Maintains runway control until sufficient airspeed
- **Stall Prevention**: Prevents premature rotation below flying speed
- **Runway Safety**: Keeps aircraft on ground until safe to fly

**Aircraft-Specific Settings**:
- **Taildragger**: 0.9 × stall speed (maintain tail control)
- **Tricycle Gear**: 1.1 × stall speed (positive climb capability)
- **Short Runway**: 1.0 × stall speed (quick rotation)
- **Long Runway**: 1.2 × stall speed (stable climb)

---

## Landing Parameters

### Automatic Landing System

#### RTL_AUTOLAND - RTL Auto Land
- **Values**: 0=Disable, 1=HOME then land, 2=Direct to landing, 3=GoAround only, 4=Return path landing
- **Default**: 0 (Disabled)
- **Safety Critical**: ⚠️ HIGH

**Description**: Automatically execute landing sequence after reaching RTL location using DO_LAND_START mission items.

**Safety Implications**:
- **Mission Dependency**: Requires properly configured DO_LAND_START sequences
- **Runway Alignment**: Landing pattern must be correctly oriented
- **Go-Around**: Mode 3 allows abort without changing RTL behavior

**Configuration Requirements**:
- **Landing Pattern**: Must have DO_LAND_START mission items
- **Approach Direction**: Consider wind and obstacles
- **Abort Procedures**: Plan for go-around scenarios

**Mode Selection Guide**:
- **Mode 0**: Manual landing required (safest for beginners)
- **Mode 1**: Standard RTL then automatic landing
- **Mode 2**: Direct to landing (emergency scenarios)
- **Mode 3**: Go-around capability only
- **Mode 4**: Return path landing (complex missions)

---

## Failsafe Parameters

### Radio Control Failsafe

#### FS_ACTION_SHORT - Short Failsafe Action
- **Range**: 0 to 4
- **Default**: 0 (Circle)
- **Values**: 0=Circle, 1=RTL, 2=Land, 3=Glide, 4=Parachute
- **Safety Critical**: ⚠️ CRITICAL

**Description**: Action taken when short-term RC loss is detected (FS_TIMEOUT_SHORT duration).

**Safety Strategy Selection**:
- **Circle**: Safe for most situations, maintains altitude
- **RTL**: Best if home is clear and safe
- **Land**: Emergency landing at current location
- **Glide**: No throttle, controlled descent
- **Parachute**: Last resort for unrecoverable situations

#### FS_ACTION_LONG - Long Failsafe Action  
- **Range**: 0 to 4
- **Default**: 1 (RTL)
- **Values**: 0=Circle, 1=RTL, 2=Land, 3=Glide, 4=Parachute
- **Safety Critical**: ⚠️ CRITICAL

**Description**: Action taken when long-term RC loss is detected (FS_TIMEOUT_LONG duration).

**Progressive Failsafe Strategy**:
```
Typical Configuration:
FS_ACTION_SHORT = 0 (Circle) - Wait for RC recovery
FS_ACTION_LONG = 1 (RTL) - Return home if RC not recovered
```

#### FS_TIMEOUT_SHORT - Short Failsafe Timeout
- **Range**: 0.5 to 10.0 seconds
- **Default**: 1.5 seconds
- **Units**: seconds
- **Safety Critical**: ⚠️ HIGH

**Description**: Time before short failsafe action is triggered after RC signal loss.

**Timing Considerations**:
- **Too Short**: False triggers from brief signal loss
- **Too Long**: Delayed response to actual RC failure
- **Radio Dependent**: Different radios have different signal patterns

**Recommended Settings**:
- **2.4GHz Systems**: 1.5-2.0 seconds
- **Long Range Systems**: 2.0-3.0 seconds  
- **Crowded RF Environment**: 2.5-3.5 seconds
- **Competition Flying**: 1.0-1.5 seconds

#### FS_TIMEOUT_LONG - Long Failsafe Timeout
- **Range**: 5 to 60 seconds
- **Default**: 20 seconds
- **Units**: seconds
- **Safety Critical**: ⚠️ HIGH

**Description**: Total time before long failsafe action is triggered after RC signal loss.

**Strategy Planning**:
- **Local Flying**: 10-15 seconds (quick RTL)
- **Long Range**: 20-30 seconds (allow for signal recovery)
- **Autonomous Missions**: 30-60 seconds (mission may be more important)

#### GCS_HEARTBEAT_FS_ENABLED - GCS Failsafe Enable
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 0 (Disabled)
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Enables failsafe when ground control station heartbeat is lost.

**Usage Scenarios**:
- **Telemetry Dependent**: Enable when GCS is primary control method
- **Autonomous Missions**: Usually disabled (mission continues without GCS)
- **Competition**: Disabled (focus on RC failsafe)
- **Training**: Enabled (additional safety layer)

---

## Flight Mode Parameters

### Flight Mode Configuration

#### FLTMODE_CH - Flight Mode Channel
- **Range**: 1 to 16
- **Default**: 8
- **Safety Critical**: ⚠️ HIGH

**Description**: RC input channel used for flight mode selection. Critical for manual flight mode changes.

**Safety Implications**:
- **Channel Selection**: Must be dedicated channel not used for other functions
- **Switch Quality**: Use reliable switch with clear positions
- **Fail Position**: Configure switch fail position to safe mode (MANUAL or FBWA)

#### Flight Mode Assignments (FLTMODE1-6)
- **Range**: 0 to 25 (mode numbers)
- **Default**: Various
- **Safety Critical**: ⚠️ HIGH

**Description**: Flight modes assigned to each switch position.

**Safety-First Mode Configuration**:
```
Recommended Training Setup:
FLTMODE1 = 0  (MANUAL) - Full manual control
FLTMODE2 = 2  (FBWA) - Stabilized flight
FLTMODE3 = 5  (FBWB) - Altitude hold
FLTMODE4 = 10 (AUTO) - Autonomous flight
FLTMODE5 = 11 (RTL) - Return to launch
FLTMODE6 = 0  (MANUAL) - Emergency manual
```

**Mode Selection Principles**:
- **Position 1**: Always MANUAL (emergency mode)
- **Position 6**: MANUAL or RTL (safe backup)
- **Progressive Complexity**: Arrange modes from simple to complex
- **Emergency Access**: Ensure RTL is easily accessible

---

## Control Surface Parameters

### Servo and Control Configuration

#### MIXING_GAIN - Mixing Gain
- **Range**: 0.5 to 1.2
- **Default**: 0.5
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Gain for V-tail and elevon output mixers. Higher values provide more throw but can cause saturation.

**Safety Implications**:
- **Saturation Risk**: Values >1.0 may cause control authority loss
- **Control Authority**: Lower values reduce maximum deflection
- **Mixed Surfaces**: Critical for V-tail and flying wing aircraft

**Aircraft-Specific Settings**:
- **V-tail Aircraft**: 0.7-1.0 (balance authority vs saturation)
- **Flying Wings**: 0.6-0.8 (prevent elevon saturation)
- **Delta Wings**: 0.7-0.9 (maintain control authority)
- **Standard Aircraft**: N/A (not applicable)

#### RUDDER_ONLY - Rudder Only Aircraft
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 0 (Disabled)
- **Safety Critical**: ⚠️ HIGH

**Description**: Enables rudder-only flight control for aircraft without ailerons.

**Configuration Requirements**:
- **KFF_RDDRMIX**: Set to 1.0
- **YAW2SRV_DAMP**: Set to 0.5 (starting point)
- **RCMAP_YAW**: Map roll stick to rudder channel
- **Ground Steering**: Automatically disabled

**Safety Considerations**:
- **Limited Control**: Reduced control authority compared to aileron aircraft
- **Speed Sensitivity**: Control effectiveness varies greatly with airspeed
- **Weather Limits**: More sensitive to wind and turbulence

---

## Advanced Configuration Parameters

### Performance Optimization

#### STALL_PREVENTION - Stall Prevention Enable
- **Values**: 0=Disabled, 1=Enabled
- **Default**: 1 (Enabled)
- **Safety Critical**: ⚠️ HIGH

**Description**: Enables roll limiting at low airspeeds to prevent stalls in turns.

**Safety Function**:
- **Accelerated Stall Protection**: Reduces bank angle as speed decreases
- **Load Factor Limiting**: Prevents excessive G-forces in turns
- **Airspeed Dependency**: Requires accurate AIRSPEED_MIN setting

**Requirements**:
- **Airspeed Sensor**: Essential for proper operation
- **Calibration**: AIRSPEED_MIN must be accurately set
- **Synthetic Airspeed**: Uses wind estimate if no sensor (less accurate)

#### SCALING_SPEED - Speed Scaling Reference
- **Range**: 0 to 50 m/s
- **Default**: 15 m/s
- **Units**: m/s
- **Safety Critical**: ⚠️ MEDIUM

**Description**: Reference airspeed for PID gain scaling. All PID gains are scaled relative to this speed.

**Critical Impact**: Changing this value affects ALL PID parameters proportionally.

**Tuning Relationship**:
```
Effective_Gain = Base_Gain × (Current_Airspeed / SCALING_SPEED)

Example:
If SCALING_SPEED = 15 m/s and current airspeed = 30 m/s:
Effective_Gain = Base_Gain × 2.0
```

**Setting Guidelines**:
- **Typical Cruise Speed**: Use normal cruise airspeed
- **PID Tuning Speed**: Speed at which PIDs were originally tuned
- **Consistency**: Maintain same value throughout aircraft lifetime

---

## Parameter Cross-References

### Related Documentation

- **[Plane API](Plane.md)**: Core ArduPlane class interfaces and methods
- **[Flight Modes API](flight_modes.md)**: Detailed flight mode implementations and transitions
- **[Safety Systems API](safety_systems.md)**: Comprehensive failsafe and safety system documentation

### Parameter Dependencies

#### Navigation Parameter Relationships
```
AIRSPEED_CRUISE → SCALING_SPEED (should be similar)
WP_RADIUS → AIRSPEED_CRUISE (higher speed needs larger radius)
RTL_ALTITUDE → CRUISE_ALT_FLOOR (RTL should be higher)
```

#### Safety Parameter Relationships  
```
AIRSPEED_MIN < AIRSPEED_CRUISE < AIRSPEED_MAX
AIRSPEED_STALL < AIRSPEED_MIN (when not zero)
FS_TIMEOUT_SHORT < FS_TIMEOUT_LONG
```

#### Control Parameter Relationships
```
THR_MIN < THR_MAX
TKOFF_THR_MIN ≥ THR_MIN (when enabled)
FLAP_1_SPEED ≥ FLAP_2_SPEED
```

---

## Parameter Validation and Testing

### Pre-Flight Parameter Validation

Before each flight, verify critical parameters:

1. **Airspeed Parameters**:
   ```
   ✓ AIRSPEED_MIN > stall speed
   ✓ AIRSPEED_CRUISE > AIRSPEED_MIN + 5 m/s
   ✓ AIRSPEED_MAX > AIRSPEED_CRUISE + 5 m/s
   ```

2. **Failsafe Configuration**:
   ```
   ✓ FS_ACTION_SHORT and FS_ACTION_LONG configured
   ✓ FS_TIMEOUT values appropriate for your radio
   ✓ Flight modes include MANUAL and RTL
   ```

3. **Navigation Safety**:
   ```
   ✓ RTL_ALTITUDE clears all obstacles
   ✓ WP_RADIUS appropriate for aircraft turn radius
   ✓ CRUISE_ALT_FLOOR set if terrain avoidance needed
   ```

### Parameter Testing Procedures

1. **Ground Testing**:
   - Verify control surface directions and travel
   - Test failsafe actions (motors disarmed)
   - Validate flight mode switches

2. **SITL Validation**:
   - Test complete missions in simulator
   - Verify failsafe behaviors
   - Validate performance parameters

3. **Flight Testing**:
   - Start with conservative settings
   - Test one parameter change at a time
   - Monitor performance and adjust incrementally

---

## Emergency Procedures

### Parameter Emergency Recovery

If aircraft becomes uncontrollable due to parameter issues:

1. **Immediate Actions**:
   - Switch to MANUAL mode
   - Land as soon as safely possible
   - Do not attempt parameter changes in flight

2. **Post-Flight Recovery**:
   - Connect to ground station
   - Load last known good parameter backup
   - Analyze logs to identify problematic changes

3. **Parameter Reset** (last resort):
   ```
   PARAM_RESET_NO_DEFAULT = 1  # Reset to firmware defaults
   Reboot autopilot
   ```

### Critical Parameter Monitoring

Monitor these parameters during flight for signs of problems:

- **Excessive Control Surface Activity**: Check PID gains
- **Airspeed Hunting**: Verify airspeed sensor and TECS tuning
- **Altitude Deviations**: Check TECS and navigation parameters
- **Erratic Behavior**: Verify sensor calibration parameters

---

## Parameter Update History

When updating parameters, maintain a change log:

```
Date: 2024-01-15
Aircraft: Test Plane #1
Changes:
- AIRSPEED_CRUISE: 12 → 15 m/s (increase cruise speed)
- WP_RADIUS: 90 → 120 m (reduce turn tightness)
Reason: Improve mission efficiency
Test Results: Successful, smoother waypoint navigation
```

This comprehensive parameter reference provides the foundation for safe and effective ArduPlane configuration. Always prioritize safety when making parameter changes, and maintain detailed records of all modifications.

**Remember**: Parameters directly affect flight safety. When in doubt, consult the ArduPlane community forums, use simulation testing, and make conservative adjustments.