# AP_Motors Library Parameter Reference

## Overview

This document provides comprehensive documentation for all MOT_* and H_* parameters used by the AP_Motors library. These parameters control motor output, thrust linearization, battery compensation, safety features, and vehicle-specific motor configurations across all supported vehicle types.

**Critical Safety Note**: Motor parameters directly affect vehicle flight characteristics and safety. Incorrect configuration can result in loss of control, crashes, or injury. Always test parameters in safe environments and follow proper tuning procedures.

## Parameter Categories

### Multicopter Motor Parameters (MOT_*)
- **Motor Output Control**: PWM limits, spin thresholds, and output characteristics
- **Thrust Linearization**: Exponential curves and thrust-to-throttle mapping
- **Battery Compensation**: Voltage and current-based throttle adjustments
- **Safety Systems**: Arming conditions, spooling behavior, and emergency responses
- **Slew Rate Limiting**: Output change rate controls for smooth operation

### Helicopter Motor Parameters (H_*)
- **Collective Control**: Pitch angle ranges and thrust mapping
- **Swashplate Configuration**: Cyclic limits and servo setup
- **Rotor Speed Control**: Main rotor management (see H_RSC_* parameters)
- **Autorotation**: Emergency procedures and safety responses

### Submarine/ROV Motor Parameters (MOT_*)
- **Motor Direction**: Individual motor rotation control for 6DOF movement
- **Coupling Compensation**: Hydrodynamic interaction corrections

---

## Multicopter Parameters (MOT_*)

### Motor Output Configuration

#### MOT_PWM_TYPE
**Motor Output PWM Type Selection**

- **Range**: 0-9 (integer values only)
- **Default**: 0 (Normal PWM)
- **Units**: N/A (enumeration)
- **Vehicle Types**: All multicopters
- **Restart Required**: Yes

**Description**: Selects the output PWM protocol for motor ESCs. This fundamental parameter determines how the flight controller communicates with electronic speed controllers and must match ESC capabilities.

**Values**:
- `0`: Normal PWM (50Hz, 1000-2000μs pulse width)
- `1`: OneShot125 (3.9kHz, 125-250μs pulse width)
- `2`: OneShot42 (11.6kHz, 42-84μs pulse width) 
- `3`: Brushed motor support (direct PWM to motor)
- `4`: DShot150 (150kbit/s digital protocol)
- `5`: DShot300 (300kbit/s digital protocol)
- `6`: DShot600 (600kbit/s digital protocol)
- `7`: DShot1200 (1.2Mbit/s digital protocol)
- `8`: PWMRange (custom range mapping)
- `9`: PWMAngle (angle-based servo control)

**Safety Implications**:
- **Critical**: Incorrect protocol selection can cause motor malfunction or no response
- **Warning**: DShot protocols require compatible ESCs; verify hardware support
- **Caution**: Protocol changes require complete motor configuration validation

**Configuration Dependencies**:
- Must match ESC protocol capabilities
- DShot protocols automatically set MOT_PWM_MIN=1000 and MOT_PWM_MAX=2000
- Brushed mode requires brushed motor controllers

**Validation Rules**:
- Pre-arm check verifies protocol compatibility with detected ESCs
- Invalid protocol prevents arming with error message

**Example Configurations**:
```
# Modern racing quadcopter with DShot ESCs
MOT_PWM_TYPE = 6  # DShot600 for high update rates

# Traditional aerial photography platform
MOT_PWM_TYPE = 0  # Normal PWM for reliability

# High-performance competition copter  
MOT_PWM_TYPE = 7  # DShot1200 for maximum responsiveness
```

#### MOT_PWM_MIN
**Minimum PWM Output Value**

- **Range**: 0-2000 μs
- **Default**: 1000 μs
- **Units**: PWM microseconds
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Sets the minimum PWM pulse width sent to motor ESCs. This value represents zero thrust output and is critical for proper ESC calibration and motor startup behavior.

**Safety Implications**:
- **Critical**: Value too low may prevent ESC initialization
- **Warning**: Must be below MOT_PWM_MAX to prevent configuration errors
- **Caution**: Incorrect values can cause unpredictable motor behavior

**Configuration Guidelines**:
- Standard ESCs: 1000μs (recommended)
- High-performance ESCs: May support 990-1010μs range
- Brushed motors: Typically 1000μs for zero output
- Custom ESCs: Consult manufacturer specifications

**Parameter Interdependencies**:
- Must be less than `MOT_PWM_MAX`
- Works with `MOT_SPIN_ARM` for armed motor speed
- Affects `MOT_SPIN_MIN` thrust threshold calculations

**Pre-arm Validation**:
```cpp
// Validation check from arming_checks()
if (_pwm_min < 1 || _pwm_min >= _pwm_max) {
    return false; // "Check MOT_PWM_MIN and MOT_PWM_MAX"
}
```

#### MOT_PWM_MAX  
**Maximum PWM Output Value**

- **Range**: 0-2000 μs
- **Default**: 2000 μs
- **Units**: PWM microseconds
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Sets the maximum PWM pulse width sent to motor ESCs, representing full thrust output. Critical for defining the complete throttle range and ensuring motors reach full power.

**Safety Implications**:
- **Critical**: Value too low limits maximum thrust and climb rate
- **Warning**: Must be above MOT_PWM_MIN to prevent configuration errors
- **Caution**: Excessive values may overdrive ESCs causing damage

**Configuration Guidelines**:
- Standard ESCs: 2000μs (recommended)
- Some ESCs support extended range: 1900-2100μs
- Racing ESCs: May use 1900μs for symmetrical range
- Verify ESC specifications before modification

### Motor Spinning Thresholds

#### MOT_SPIN_ARM
**Motor Spin When Armed**

- **Range**: 0.0-1.0 (normalized thrust)
- **Default**: 0.1
- **Units**: Normalized throttle (0=min, 1=max output range)
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Motor output level when armed but not receiving thrust commands. Provides immediate motor response for safety and control responsiveness while minimizing power consumption.

**Safety Implications**:
- **Critical**: Must be below MOT_SPIN_MIN to prevent thrust generation
- **Warning**: Too high causes unwanted thrust when armed
- **Caution**: Too low may cause delayed motor response in emergencies

**Recommended Values**:
- **Standard multicopters**: 0.1 (10% of output range)
- **Large vehicles**: 0.05-0.08 (slower motor response acceptable)
- **Racing vehicles**: 0.15-0.2 (faster response required)

**Parameter Validation**:
```cpp
// Pre-arm check ensures proper relationship
if (_spin_arm > thr_lin.get_spin_min()) {
    return false; // "MOT_SPIN_ARM > MOT_SPIN_MIN"
}
```

**Configuration Example**:
```
# Conservative setup for aerial photography
MOT_SPIN_ARM = 0.05  # Minimal armed spinning

# Racing configuration for rapid response  
MOT_SPIN_ARM = 0.20  # Higher armed spinning for instant throttle response
```

#### MOT_SPIN_MIN
**Minimum Thrust Generation Point**

- **Range**: 0.0-1.0 (normalized thrust)
- **Default**: 0.15
- **Units**: Normalized throttle (0=min, 1=max output range)
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: The throttle point where motors begin generating meaningful thrust. Critical for thrust linearization and ensuring smooth takeoff characteristics.

**Safety Implications**:
- **Critical**: Too high reduces available thrust range and climb performance
- **Warning**: Must be above MOT_SPIN_ARM to prevent configuration conflicts
- **Caution**: Incorrect values affect altitude hold and throttle response

**Tuning Guidelines**:
1. Start with default value (0.15)
2. Gradually increase if motors cut out during rapid throttle reductions
3. Decrease if excessive throttle is needed for hover
4. Monitor thrust linearity during configuration

**Physical Interpretation**:
- Below this point: Motors spin but generate minimal thrust
- At this point: Noticeable thrust begins, vehicle may lift off
- Above this point: Linear relationship between throttle and thrust

**Pre-arm Validation**:
```cpp
// Maximum allowed value for safety
if (thr_lin.get_spin_min() > 0.3) {
    return false; // "MOT_SPIN_MIN too high %.2f > 0.3"
}
```

#### MOT_SPIN_MAX
**Maximum Effective Thrust Point**

- **Range**: 0.0-1.0 (normalized thrust)
- **Default**: 0.95
- **Units**: Normalized throttle (0=min, 1=max output range)
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: The throttle point where thrust saturates. Prevents over-driving motors while maintaining control authority for attitude corrections at full throttle.

**Safety Implications**:
- **Critical**: Too low limits maximum climb rate and emergency power
- **Warning**: Too high (1.0) eliminates attitude control headroom at full throttle
- **Caution**: Affects auto-takeoff and emergency climb capabilities

**Recommended Settings**:
- **Standard operations**: 0.95 (5% headroom for attitude control)
- **High-performance racing**: 0.98 (maximum power with minimal headroom)
- **Heavy-lift applications**: 0.90 (extra headroom for stability)

**Configuration Considerations**:
- Reserve headroom allows attitude control even at maximum vertical thrust
- Lower values provide more aggressive attitude authority
- Must be coordinated with MOT_YAW_HEADROOM for yaw control

### Battery Compensation System

#### MOT_BAT_VOLT_MAX
**Battery Voltage Compensation Maximum**

- **Range**: 6-53 V
- **Default**: 0 (disabled)
- **Units**: Volts
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Upper voltage limit for battery compensation. Above this voltage, no additional thrust scaling occurs. Prevents over-compensation with fully charged or high-voltage batteries.

**Safety Implications**:
- **Critical**: Incorrect values can cause sudden thrust changes during flight
- **Warning**: Must be coordinated with MOT_BAT_VOLT_MIN
- **Caution**: Cell count changes require parameter updates

**Configuration Method**:
```
# For 4S LiPo battery (4.2V per cell when fully charged)
MOT_BAT_VOLT_MAX = 16.8  # 4 × 4.2V

# For 6S LiPo battery  
MOT_BAT_VOLT_MAX = 25.2  # 6 × 4.2V

# Disable battery compensation
MOT_BAT_VOLT_MAX = 0
```

**Parameter Relationships**:
- Must be greater than `MOT_BAT_VOLT_MIN`
- Typically set to cell_count × 4.2V for LiPo batteries
- Works with `MOT_BAT_IDX` to select battery monitor

#### MOT_BAT_VOLT_MIN
**Battery Voltage Compensation Minimum**

- **Range**: 6-42 V
- **Default**: 0 (disabled)
- **Units**: Volts
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Lower voltage limit for battery compensation. Below this voltage, no additional thrust scaling occurs. Prevents excessive compensation with depleted batteries.

**Safety Implications**:
- **Critical**: Too low allows over-compensation with weak batteries
- **Warning**: Too high disables compensation during normal operation
- **Caution**: Must trigger battery failsafe before reaching damaging levels

**Recommended Settings**:
```
# For 4S LiPo battery (3.3V per cell minimum safe voltage)
MOT_BAT_VOLT_MIN = 13.2  # 4 × 3.3V

# For 6S LiPo battery
MOT_BAT_VOLT_MIN = 19.8  # 6 × 3.3V
```

**Implementation Details**:
- Compensation factor = nominal_voltage / current_voltage
- Only active when MOT_BAT_VOLT_MAX > MOT_BAT_VOLT_MIN > 0
- Filtered to prevent rapid thrust changes from voltage noise

#### MOT_BAT_CURR_MAX
**Maximum Battery Current Limit**

- **Range**: 0-200 A
- **Default**: 0 (disabled)
- **Units**: Amperes
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Limits maximum throttle output to prevent battery current from exceeding this value. Protects battery and power system from over-current conditions.

**Safety Implications**:
- **Critical**: Prevents battery damage and potential fire from over-current
- **Warning**: Too low limits climb performance and emergency power
- **Caution**: Must account for current spikes during rapid maneuvers

**Configuration Guidelines**:
1. Determine battery maximum safe discharge rate (C-rating)
2. Calculate: max_current = battery_capacity × C_rating
3. Set MOT_BAT_CURR_MAX to 80-90% of calculated value
4. Monitor actual current draw during aggressive flight

**Example Calculations**:
```
# 5000mAh battery with 25C rating
# Max safe current = 5.0Ah × 25C = 125A
# Conservative setting = 125A × 0.8 = 100A
MOT_BAT_CURR_MAX = 100

# High-performance setup (90% of maximum)
MOT_BAT_CURR_MAX = 112
```

#### MOT_BAT_CURR_TC
**Battery Current Limiting Time Constant**

- **Range**: 0-10 seconds
- **Default**: 5.0 seconds
- **Units**: Seconds
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Time constant for current limiting filter. Controls how quickly throttle is reduced when approaching current limits. Balances responsiveness with stability.

**Technical Implementation**:
- Lower values: Faster current limiting response, may cause oscillations
- Higher values: Slower response, may allow brief over-current conditions
- Uses exponential filter: `output = output + (dt/(dt+tc)) * (target - output)`

**Tuning Guidelines**:
- Start with default value (5.0s)
- Reduce if over-current events occur during testing
- Increase if throttle oscillations are observed
- Monitor current spikes during rapid throttle changes

### Thrust Linearization

#### MOT_THST_EXPO
**Thrust Curve Exponential Factor**

- **Range**: -1.0 to 1.0
- **Default**: 0.65 (multicopters), 0.0 (helicopters)
- **Units**: Exponential coefficient
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Shapes the relationship between throttle input and actual thrust output. Compensates for non-linear motor/propeller characteristics to provide more intuitive throttle response.

**Curve Characteristics**:
- **0.0**: Linear relationship (throttle = thrust)
- **0.5**: Moderate exponential curve (typical for most setups)
- **1.0**: Strong exponential curve (maximum non-linearity)
- **Negative values**: Inverse exponential (rarely used)

**Physical Interpretation**:
- Most motor/propeller combinations produce non-linear thrust
- Lower throttle positions generate less thrust than expected
- Exponential compensation provides more linear feel to pilot
- Improves altitude hold and throttle predictability

**Tuning Process**:
1. Start with default value (0.65)
2. Perform hover throttle learning
3. Test altitude hold performance in various conditions
4. Adjust based on throttle linearity during climbs/descents

**Mathematical Implementation**:
```cpp
// Thrust curve application (simplified)
float throttle_ratio = ((expo - 1.0) + sqrt((1.0 - expo)² + 4.0 * expo * thrust)) / (2.0 * expo);
```

#### MOT_THST_HOVER
**Throttle Hover Learning Value**

- **Range**: 0.125-0.6875
- **Default**: Variable by vehicle
- **Units**: Normalized throttle (0=min thrust, 1=max thrust)
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: The throttle level required to maintain hover. Automatically learned during flight or manually set based on vehicle characteristics. Critical for altitude hold and autonomous modes.

**Safety Implications**:
- **Critical**: Incorrect values cause altitude hold oscillations or departure
- **Warning**: Manual changes override automatic learning
- **Caution**: Payload changes require hover throttle re-learning

**Automatic Learning Process**:
1. Enable with MOT_HOVER_LEARN = 1 or 2
2. Fly in altitude-controlled modes (AltHold, Loiter, Auto)
3. System continuously updates based on actual hover requirements
4. Filtered to prevent erratic changes from wind or disturbances

**Manual Configuration**:
```
# Light racing quad (low hover throttle)
MOT_THST_HOVER = 0.25

# Heavy camera platform (high hover throttle)  
MOT_THST_HOVER = 0.45

# Standard multicopter
MOT_THST_HOVER = 0.35
```

**Parameter Persistence**:
- MOT_HOVER_LEARN = 0: Manual value, no learning
- MOT_HOVER_LEARN = 1: Learn during flight, reset on reboot
- MOT_HOVER_LEARN = 2: Learn and save to EEPROM

#### MOT_HOVER_LEARN
**Hover Throttle Learning Mode**

- **Range**: 0-2 (integer values)
- **Default**: 2 (Learn and Save)
- **Units**: Mode selection
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Controls automatic learning of hover throttle during flight. Enables adaptive throttle compensation for changing conditions, payload, or battery levels.

**Mode Details**:
- **0 (Disabled)**: Use fixed MOT_THST_HOVER value, no automatic adjustment
- **1 (Learn)**: Continuously adapt during flight, reset to default on reboot
- **2 (Learn and Save)**: Learn during flight and save to persistent storage

**Learning Algorithm**:
```cpp
// Simplified learning implementation
hover_throttle = hover_throttle + (dt/(dt + time_constant)) * (current_throttle - hover_throttle);
```

**Operational Considerations**:
- Learning only active in altitude-holding flight modes
- Requires GPS lock and stable flight conditions
- Filtered to prevent wind gusts from affecting learned value
- Saves automatically when disarming (mode 2)

### Motor Safety Systems

#### MOT_SAFE_DISARM
**PWM Output When Disarmed**

- **Range**: 0-1 (boolean)
- **Default**: 0 (PWM enabled while disarmed)
- **Units**: Boolean flag
- **Vehicle Types**: All multicopters  
- **Restart Required**: No

**Description**: Controls whether motor PWM outputs are completely disabled when the vehicle is disarmed. Provides additional safety by eliminating any motor output possibility.

**Safety Modes**:
- **0**: Motors receive minimum PWM when disarmed (traditional behavior)
- **1**: No PWM output when disarmed (enhanced safety)

**Safety Implications**:
- **Enhanced Safety**: Mode 1 prevents accidental motor spin from ESC glitches
- **ESC Compatibility**: Some ESCs require continuous signal to maintain calibration
- **Ground Testing**: Mode 1 may interfere with motor testing procedures

**Use Cases**:
```
# Maximum safety for transport/storage
MOT_SAFE_DISARM = 1

# ESC compatibility or traditional setup
MOT_SAFE_DISARM = 0
```

#### MOT_SAFE_TIME
**PWM Enable/Disable Transition Time**

- **Range**: 0-5 seconds
- **Default**: 1.0 seconds
- **Units**: Seconds
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Time delay for enabling/disabling motor PWM outputs during arming/disarming transitions. Provides gradual transition to prevent sudden motor activation.

**Implementation Details**:
- Gradual ramp-up of motor outputs over specified time
- Prevents sudden motor jumps during arming sequence
- Coordinates with MOT_SAFE_DISARM setting
- Built-in minimum time prevents instantaneous changes

**Tuning Considerations**:
- Longer times: Smoother transitions, delayed response
- Shorter times: Faster arming, potential for abrupt changes
- Balance safety with operational requirements

### Motor Output Rate Limiting

#### MOT_SLEW_UP_TIME
**Throttle Increase Rate Limiting**

- **Range**: 0-0.5 seconds
- **Default**: 0 (disabled)
- **Units**: Seconds for 0→100% transition
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Limits the rate at which motor output can increase, preventing sudden acceleration that might damage drivetrain components or cause loss of control.

**Safety Applications**:
- Protects gears and mechanical components from shock loads
- Reduces peak current draw during rapid throttle increases
- Improves passenger comfort in larger vehicles
- Prevents aggressive acceleration in sensitive applications

**Implementation**:
```cpp
// Maximum allowed change per timestep
float max_increase_per_dt = dt / slew_up_time;
actuator_output = min(target_output, current_output + max_increase_per_dt);
```

**Configuration Examples**:
```
# Gentle camera platform (2-second 0→100% transition)
MOT_SLEW_UP_TIME = 2.0

# Standard copter (0.1-second transition)
MOT_SLEW_UP_TIME = 0.1

# Racing quad (no limiting)
MOT_SLEW_UP_TIME = 0
```

#### MOT_SLEW_DN_TIME  
**Throttle Decrease Rate Limiting**

- **Range**: 0-0.5 seconds
- **Default**: 0 (disabled)
- **Units**: Seconds for 100%→0% transition
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Limits the rate at which motor output can decrease, providing controlled descent rates and preventing abrupt power reductions that could cause loss of altitude control.

**Safety Considerations**:
- Prevents rapid altitude loss from sudden throttle cuts
- Maintains rotor disc inflow during power reductions
- Allows time for pilot reaction during emergency situations
- May interfere with emergency stop procedures if set too high

**Interaction with Safety Systems**:
- Automatically disabled during emergency stop conditions
- May be overridden by battery failsafe actions
- Does not apply during disarming sequence

### Motor Spooling Control

#### MOT_SPOOL_TIME
**Motor Spool-Up Time**

- **Range**: 0.05-2.0 seconds
- **Default**: 0.5 seconds
- **Units**: Seconds
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Time required for motors to spin up from zero to minimum operational speed. Critical for smooth takeoffs and preventing damage to motor components.

**Physical Considerations**:
- Allows motor bearings to establish proper lubrication
- Permits ESC initialization and synchronization
- Enables gyroscopic stabilization to build up
- Protects motors from rapid acceleration damage

**Flight Mode Integration**:
- Automatically triggered during mode transitions to stabilizing modes
- Provides predictable takeoff characteristics
- Coordinates with altitude controller during auto-takeoff
- Prevents thrust commands during spool-up phase

**Tuning Guidelines**:
- Large motors: Increase to 1.0-2.0 seconds
- Small racing motors: Can reduce to 0.1-0.3 seconds
- Cold weather: May need increased time
- Monitor motor temperature during initial setup

#### MOT_SPOOL_TIM_DN
**Motor Spool-Down Time**

- **Range**: 0-2.0 seconds  
- **Default**: 0 (uses MOT_SPOOL_TIME)
- **Units**: Seconds
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Time for motors to spin down from minimum operational speed to zero. If set to 0, uses MOT_SPOOL_TIME for both directions.

**Operational Benefits**:
- Maintains attitude control authority during descent
- Provides smoother landing characteristics
- Allows for last-moment control corrections
- Reduces mechanical stress on motor components

**Configuration Strategy**:
```
# Symmetric spool timing
MOT_SPOOL_TIM_DN = 0  # Uses MOT_SPOOL_TIME

# Faster spool-down for quick landing
MOT_SPOOL_TIM_DN = 0.2

# Gentle spool-down for heavy vehicles  
MOT_SPOOL_TIM_DN = 1.0
```

### Advanced Motor Features

#### MOT_YAW_HEADROOM
**Yaw Control Authority Reservation**

- **Range**: 0-500 PWM units
- **Default**: 200 PWM units
- **Units**: PWM microseconds
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Reserves PWM range for yaw control authority even at maximum throttle. Ensures yaw responsiveness is maintained during high-power flight conditions.

**Technical Implementation**:
- Subtracts headroom from maximum available motor output
- Allows differential motor speeds for yaw control
- Prevents saturation of yaw mixing at full throttle
- Critical for maintaining control authority in all conditions

**Tuning Process**:
1. Start with default value (200μs)
2. Test yaw response at full throttle climb
3. Increase if yaw becomes sluggish at high throttle
4. Decrease if maximum climb rate is insufficient
5. Balance yaw authority against climb performance

#### MOT_BOOST_SCALE
**Booster Motor Scaling Factor**

- **Range**: 0-5.0
- **Default**: 0 (disabled)
- **Units**: Scaling multiplier
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Scaling factor for additional booster motor output relative to main throttle. Used for hybrid configurations with dedicated vertical thrust motors.

**Application Examples**:
- Tiltrotor aircraft with separate lift motors
- Heavy-lift platforms with supplemental thrust
- Hybrid configurations requiring thrust augmentation
- Specialized payload delivery systems

**Configuration**:
```
# Disable booster motor
MOT_BOOST_SCALE = 0

# Booster motor matches main throttle
MOT_BOOST_SCALE = 1.0  

# Booster motor provides 150% of main throttle
MOT_BOOST_SCALE = 1.5
```

#### MOT_OPTIONS
**Motor Configuration Options Bitmask**

- **Range**: 0-255 (bitmask)
- **Default**: 0
- **Units**: Bitmask flags
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Bitmask controlling various motor behavior options and special operating modes.

**Available Options**:
- **Bit 0**: Voltage compensation uses raw voltage instead of resting voltage estimate

**Bit 0 - Raw Voltage Compensation**:
- **0**: Use filtered resting voltage estimate (default, recommended)
- **1**: Use instantaneous raw battery voltage
- Raw voltage mode provides immediate response but may cause oscillations
- Resting voltage mode filters out transient voltage drops under load

#### MOT_BAT_IDX
**Battery Monitor Selection**

- **Range**: 0-1 (integer)
- **Default**: 0 (first battery)
- **Units**: Battery monitor index
- **Vehicle Types**: All multicopters
- **Restart Required**: No

**Description**: Selects which battery monitor to use for voltage and current compensation. Critical for multi-battery systems where different batteries power motors vs. electronics.

**Multi-Battery Configurations**:
- **0**: First battery monitor (primary battery)
- **1**: Second battery monitor (secondary battery)
- Should match the battery actually powering the motors
- Affects both voltage and current compensation algorithms

---

## Helicopter Parameters (H_*)

### Collective Control System

#### H_COL_MIN
**Minimum Collective Pitch PWM**

- **Range**: 1000-2000 μs
- **Default**: 1250 μs
- **Units**: PWM microseconds
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Minimum PWM value sent to collective pitch servo, corresponding to the most negative blade pitch angle. Critical for autorotation capability and precise collective control.

**Safety Implications**:
- **Critical**: Too high prevents sufficient negative pitch for autorotation
- **Warning**: Must provide adequate collective range for all flight conditions
- **Caution**: Coordinate with H_COL_ANG_MIN for proper blade pitch mapping

**Configuration Process**:
1. Mechanically set collective linkage for desired minimum blade pitch
2. Measure actual PWM value required
3. Set H_COL_MIN to measured value
4. Verify full collective range is achievable
5. Test autorotation entry procedures

#### H_COL_MAX  
**Maximum Collective Pitch PWM**

- **Range**: 1000-2000 μs
- **Default**: 1750 μs
- **Units**: PWM microseconds
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Maximum PWM value sent to collective pitch servo, corresponding to maximum positive blade pitch angle. Determines maximum thrust capability and climb performance.

**Configuration Requirements**:
- Must provide sufficient pitch for desired climb rate
- Should not exceed mechanical limits of swashplate
- Coordinate with rotor speed control for optimal efficiency
- Balance maximum pitch against cyclic authority

**Mechanical Considerations**:
- Verify swashplate geometry at maximum collective
- Ensure adequate servo throw and resolution
- Check for binding or interference throughout range
- Confirm blade pitch gauge accuracy

#### H_COL_ANG_MIN
**Minimum Collective Blade Pitch Angle**

- **Range**: -20 to 0 degrees
- **Default**: -10.0 degrees
- **Units**: Degrees
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Actual blade pitch angle corresponding to H_COL_MIN PWM setting. Required for thrust calculation and autorotation procedures.

**Safety Implications**:
- **Critical**: Must be measured accurately for proper operation
- **Warning**: Insufficient negative pitch compromises autorotation capability
- **Caution**: Default value requires user measurement and configuration

**Measurement Procedure**:
1. Set collective servo to H_COL_MIN position
2. Measure actual blade pitch angle with precision gauge
3. Enter measured value in H_COL_ANG_MIN
4. Verify measurement accuracy across multiple blades
5. Re-check after any mechanical adjustments

**Pre-arm Validation**:
```cpp
// System requires actual measured value, not default
if (is_equal(_collective_min_deg, AP_MOTORS_HELI_COLLECTIVE_MIN_DEG)) {
    return false; // "Set H_COL_ANG_MIN to measured min blade pitch in deg"
}
```

#### H_COL_ANG_MAX
**Maximum Collective Blade Pitch Angle**

- **Range**: 5-20 degrees
- **Default**: 15.0 degrees  
- **Units**: Degrees
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Actual blade pitch angle corresponding to H_COL_MAX PWM setting. Critical for accurate thrust calculations and performance predictions.

**Performance Implications**:
- Determines maximum available thrust
- Affects climb rate and payload capacity
- Influences power requirements and efficiency
- Must be balanced against rotor speed and engine power

**Configuration Validation**:
```cpp
// Requires actual measurement, prevents using default
if (is_equal(_collective_max_deg, AP_MOTORS_HELI_COLLECTIVE_MAX_DEG)) {
    return false; // "Set H_COL_ANG_MAX to measured max blade pitch in deg"
}
```

#### H_COL_ZERO_THRST
**Zero Thrust Collective Angle**

- **Range**: -5 to 0 degrees
- **Default**: 0.0 degrees
- **Units**: Degrees
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Blade pitch angle that produces zero net thrust. Varies based on airfoil characteristics and affects hover collective calculations.

**Airfoil Dependencies**:
- **Symmetric airfoils**: Typically 0 degrees
- **Cambered airfoils**: Usually negative (e.g., -2 to -4 degrees)
- **Flat bottom airfoils**: May require -1 to -3 degrees

**Hover Calculations**:
- Used as reference point for thrust calculations
- Affects collective hover learning algorithms
- Critical for accurate autorotation planning
- Influences collective-to-thrust mapping

#### H_COL_LAND_MIN
**Minimum Landing Collective Angle**

- **Range**: -5 to 0 degrees
- **Default**: -2.0 degrees
- **Units**: Degrees
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Minimum collective blade pitch used in altitude-controlled modes when landed. Prevents rotor stall while maintaining ground contact.

**Landing Safety**:
- Prevents excessive negative pitch that could cause rotor stall
- Maintains slight downward thrust for stable ground contact
- Used in AltHold and other altitude-controlled modes
- Allows controlled descent to landing

### Swashplate Configuration

#### H_CYC_MAX
**Maximum Cyclic Pitch Angle**

- **Range**: 0-4500 (representing ±45 degrees)
- **Default**: 4500 (±45 degrees maximum)
- **Units**: Centidegrees (4500 = 45.0 degrees)
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Maximum cyclic input that can be applied to the swashplate. Determines attitude control authority and aggressiveness of maneuvers.

**Control Authority Balance**:
- Higher values: More aggressive attitude control, potential for blade stall
- Lower values: Gentler control, reduced maneuverability
- Must be balanced against rotor disc loading and performance envelope
- Affects both autonomous and manual flight characteristics

**Typical Settings**:
```
# Conservative setup for aerial photography
H_CYC_MAX = 1000  # ±10 degrees

# Standard helicopter configuration  
H_CYC_MAX = 2000  # ±20 degrees

# Aggressive 3D aerobatic setup
H_CYC_MAX = 4500  # ±45 degrees (maximum)
```

#### H_YAW_SV_ANGLE (Tricopter Only)
**Yaw Servo Maximum Lean Angle**

- **Range**: 5-80 degrees
- **Default**: 30 degrees
- **Units**: Degrees
- **Vehicle Types**: Tricopter configurations only
- **Restart Required**: No

**Description**: Maximum angle the tail servo can deflect for yaw control in tricopter configurations. Determines yaw authority and response characteristics.

**Tricopter-Specific Considerations**:
- Only active for tricopter frame configurations
- Balances yaw authority against mechanical stress
- Affects yaw response speed and maximum rate
- Must not exceed servo or mechanical limits

### Servo and System Configuration

#### H_SV_MAN
**Manual Servo Control Mode**

- **Range**: 0-4 (integer modes)
- **Default**: 0 (Disabled - automatic flight control)
- **Units**: Mode selection
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Manual override mode for swashplate servos during setup and testing. **MUST BE SET TO 0 FOR FLIGHT OPERATIONS**.

**Mode Functions**:
- **0 (Disabled)**: Normal automatic flight control (REQUIRED FOR FLIGHT)
- **1 (Passthrough)**: Direct pilot input to swashplate (setup only)
- **2 (Max Collective)**: Fixed maximum collective position (testing)
- **3 (Zero Thrust)**: Fixed zero-thrust collective position (setup)
- **4 (Min Collective)**: Fixed minimum collective position (testing)

**Safety Requirements**:
```cpp
// Pre-arm check prevents flight in manual modes
if (_servo_mode != SERVO_CONTROL_MODE_AUTOMATED) {
    // Automatically reset to automatic mode when armed
    reset_flight_controls();
}
```

**Setup Applications**:
- Swashplate geometry verification
- Servo throw and centering
- Mechanical binding checks
- Linkage adjustment procedures

#### H_SV_TEST
**Boot-up Servo Test Cycles**

- **Range**: 0-10 cycles
- **Default**: 0 (disabled)
- **Units**: Number of test cycles
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Number of automatic servo movement cycles performed during startup for system verification. Helps identify servo or linkage problems before flight.

**Test Sequence**:
- Executes only when disarmed and during initial startup
- Cycles through full range of collective and cyclic motions
- Provides visual verification of swashplate operation
- Automatically disabled once vehicle is armed

**Diagnostic Benefits**:
- Identifies binding or restricted servo movement
- Verifies swashplate geometry and timing
- Confirms proper servo operation and power
- Helps detect mechanical wear or damage

### Hover Learning System

#### H_COL_HOVER
**Collective Hover Position**

- **Range**: 0.3-0.8 (normalized position)
- **Default**: 0.5
- **Units**: Normalized collective position (0=min, 1=max)
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Collective position required for hover flight. Automatically learned or manually set based on vehicle weight and rotor configuration.

**Learning Integration**:
- Works with H_HOVER_LEARN for automatic adaptation
- Continuously refined during altitude-holding flight modes
- Accounts for changing gross weight and center of gravity
- Used by altitude controller for initial thrust estimates

**Manual Tuning**:
1. Establish stable hover in manual mode
2. Note collective stick position required
3. Convert to normalized value (0.0-1.0)
4. Set H_COL_HOVER to measured value
5. Enable learning for automatic refinement

#### H_HOVER_LEARN
**Collective Hover Learning Mode**

- **Range**: 0-2 (integer modes)
- **Default**: 2 (Learn and Save)
- **Units**: Learning mode selection
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Enables automatic learning of hover collective during flight. Critical for adapting to changing weight, fuel consumption, and atmospheric conditions.

**Learning Modes**:
- **0 (Disabled)**: Use fixed H_COL_HOVER value
- **1 (Learn)**: Adapt during flight, reset on reboot
- **2 (Learn and Save)**: Learn and save to persistent storage

**Learning Algorithm Characteristics**:
- Only active during altitude-controlled flight modes
- Requires stable flight conditions for accurate learning
- Filtered to prevent disturbances from affecting learned value
- Adapts to gradual changes in vehicle characteristics

### Helicopter-Specific Options

#### H_OPTIONS
**Helicopter Control Options Bitmask**

- **Range**: 0-255 (bitmask)
- **Default**: 1 (Use Leaky Integrator)
- **Units**: Bitmask flags
- **Vehicle Types**: All helicopters
- **Restart Required**: No

**Description**: Configures helicopter-specific control behavior, particularly integrator management strategies for different flight phases.

**Available Options**:
- **Bit 0 (Use Leaky I)**: Integrator management strategy selection

**Integrator Management Strategies**:

**Traditional Leaky Integrator (Bit 0 = 1)**:
- Uses leaky integrator for ground speeds < 5 m/s
- Limits integrator buildup to ILMI value during slow flight
- Allows integrator buildup to ILMI when landed
- Compatible with ArduCopter 4.0 and earlier behavior

**Takeoff/Landing Based Management (Bit 0 = 0)**:  
- Sets integrator to zero when landed
- Allows unlimited integrator buildup (up to IMAX) when airborne
- Cleaner separation between ground and flight phases
- May provide better performance for experienced pilots

**Selection Guidelines**:
```
# Conservative setup, compatible with older tuning
H_OPTIONS = 1  # Use leaky integrator

# Modern setup for optimized performance
H_OPTIONS = 0  # Takeoff/landing based integrator management
```

---

## Submarine/ROV Parameters (MOT_*)

### Motor Direction Control

#### MOT_1_DIRECTION through MOT_12_DIRECTION
**Individual Motor Direction Control**

- **Range**: -1, 1 (reverse, normal)
- **Default**: 1 (normal rotation)
- **Units**: Direction multiplier
- **Vehicle Types**: Submarine/ROV configurations
- **Restart Required**: No

**Description**: Controls the rotation direction of individual motors without rewiring. Essential for 6DOF underwater vehicles where motors provide thrust in multiple axes.

**ROV Configuration Requirements**:
- Each thruster direction must be set according to frame configuration
- Incorrect directions cause inverted control responses
- Critical for proper 6DOF movement (forward/back, left/right, up/down, roll, pitch, yaw)
- Allows field correction of wiring mistakes

**Frame-Specific Setup**:
```
# BlueROV1 configuration example
MOT_1_DIRECTION = 1   # Forward thruster
MOT_2_DIRECTION = -1  # Forward thruster (reversed)
MOT_3_DIRECTION = 1   # Vertical thruster
# ... (continue for all motors per frame type)
```

**Validation Process**:
1. Enable motor test mode in ground control station
2. Test each motor individually
3. Verify direction matches expected movement
4. Adjust direction parameters as needed
5. Confirm all 6DOF movements work correctly

### Hydrodynamic Coupling Compensation

#### MOT_FV_CPLNG_K
**Forward/Vertical Coupling Factor**

- **Range**: 0.0-1.5
- **Default**: 1.0
- **Units**: Coupling coefficient
- **Vehicle Types**: Vectored ROV configurations
- **Restart Required**: No

**Description**: Compensates for hydrodynamic coupling between forward motion and vertical thrusters in vectored ROV configurations. Improves control precision during combined maneuvers.

**Hydrodynamic Effects**:
- Forward motion creates flow over vertical thrusters
- Reduces effective vertical thrust authority
- Causes pitch coupling during vertical maneuvers
- More pronounced in compact, high-speed ROV designs

**Tuning Process**:
1. Start with default value (1.0)
2. Test combined forward/vertical maneuvers
3. Increase if vertical authority is lost during forward motion
4. Decrease if excessive compensation causes instability
5. Fine-tune based on actual hydrodynamic testing

**Implementation Effect**:
- Automatically reduces rear vectored thruster output during forward motion
- Magnitude depends on throttle level and coupling factor
- Helps maintain predictable 6DOF control authority
- Most effective on VECTORED frame configurations

---

## Parameter Validation and Safety Checks

### Pre-arm Validation Rules

The AP_Motors library performs comprehensive parameter validation during the pre-arm sequence to prevent dangerous configurations:

```cpp
bool AP_MotorsMulticopter::arming_checks(size_t buflen, char *buffer) const
{
    // Spin relationship validation
    if (thr_lin.get_spin_min() > 0.3) {
        return false; // "MOT_SPIN_MIN too high"
    }
    
    if (_spin_arm > thr_lin.get_spin_min()) {
        return false; // "MOT_SPIN_ARM > MOT_SPIN_MIN"  
    }
    
    // PWM range validation
    if (!check_mot_pwm_params()) {
        return false; // "Check MOT_PWM_MIN and MOT_PWM_MAX"
    }
    
    return true;
}
```

### Critical Parameter Relationships

**Multicopter Spin Parameters**:
- MOT_SPIN_ARM < MOT_SPIN_MIN < MOT_SPIN_MAX
- MOT_SPIN_MIN ≤ 0.3 (safety limit)
- MOT_PWM_MIN < MOT_PWM_MAX

**Battery Compensation Parameters**:
- MOT_BAT_VOLT_MIN < MOT_BAT_VOLT_MAX (when enabled)
- Both voltage parameters must be 0 (disabled) or properly configured
- MOT_BAT_CURR_MAX coordinates with battery capacity and C-rating

**Helicopter Collective Parameters**:
- H_COL_MIN < H_COL_MAX
- H_COL_ANG_MIN < H_COL_ANG_MAX  
- Both angle parameters must be measured and set (not default values)
- H_COL_ZERO_THRST should be between min and max angles

### Parameter Migration and Firmware Updates

**Automatic Parameter Conversion**:
The AP_Motors library includes automatic parameter migration for firmware updates:

```cpp
// Example from helicopter parameter conversions
const AP_Param::ConversionInfo rsc_arot_conversion_info[] = {
    { 90, 108096, AP_PARAM_INT8,  "H_RSC_AROT_ENBL" },
    { 90, 104000, AP_PARAM_INT8,  "H_RSC_AROT_RAMP" },
    { 90, 112192, AP_PARAM_INT16, "H_RSC_AROT_IDLE" },
};
```

**Migration Considerations**:
- Parameter names may change between firmware versions
- Value ranges may be updated for safety or performance
- New parameters may be added with appropriate defaults
- Obsolete parameters are automatically removed

### Real-time Parameter Update Behavior

**Immediate Effect Parameters**:
- MOT_SPIN_ARM, MOT_SPIN_MIN, MOT_SPIN_MAX: Applied immediately
- MOT_THST_EXPO: Takes effect on next throttle calculation
- MOT_BAT_VOLT_MAX/MIN: Applied to next battery compensation cycle
- Most safety and output parameters: Immediate effect

**Restart Required Parameters**:
- MOT_PWM_TYPE: Requires reboot to change output protocol
- Some HAL-level configurations may require restart

**Persistent Storage**:
- Parameters marked with "Learn and Save" modes automatically save
- Manual parameter changes require explicit save operation
- Parameter backups recommended before major changes

---

## Troubleshooting Guide

### Common Configuration Issues

**Problem: Motors don't respond or respond erratically**
- Check MOT_PWM_TYPE matches ESC protocol
- Verify MOT_PWM_MIN/MAX are within ESC range
- Confirm motor direction settings (submarines)
- Validate servo output channel assignments

**Problem: Poor altitude hold or throttle response**
- Tune MOT_THST_EXPO for linear throttle feel
- Enable MOT_HOVER_LEARN for automatic adaptation
- Check battery compensation settings if voltage varies significantly
- Verify MOT_SPIN_MIN provides sufficient thrust authority

**Problem: Helicopter collective doesn't respond properly**
- Confirm H_COL_ANG_MIN/MAX are measured values, not defaults
- Check H_COL_MIN/MAX PWM values match servo requirements
- Verify H_SV_MAN is set to 0 for flight operations
- Validate collective range covers full pitch range

**Problem: Excessive current draw or battery protection activation**
- Configure MOT_BAT_CURR_MAX based on battery specifications
- Adjust MOT_BAT_CURR_TC for appropriate response time
- Check propeller selection and motor specifications
- Verify battery C-rating is adequate for application

### Parameter Reset Procedures

**Safe Parameter Reset Process**:
1. **Backup Current Parameters**: Save parameter file before changes
2. **Reset to Defaults**: Use ground control station reset function
3. **Reconfigure Critical Parameters**: Set vehicle-specific values
4. **Validate Configuration**: Run pre-arm checks and motor tests
5. **Flight Test**: Perform cautious flight testing with safety equipment

**Emergency Recovery**:
- Keep known-good parameter files for quick recovery
- Use parameter compare function to identify changes
- Reset individual parameter groups rather than full reset when possible
- Always test in safe environment after parameter changes

### Performance Optimization

**Multicopter Optimization Checklist**:
- [ ] MOT_THST_EXPO tuned for linear throttle response
- [ ] MOT_HOVER_LEARN enabled and stabilized
- [ ] Battery compensation configured for flight battery type
- [ ] Motor spin parameters optimized for frame and motor combination
- [ ] Slew rate limiting configured if needed for mechanical protection

**Helicopter Optimization Checklist**:
- [ ] All blade pitch angles measured and configured
- [ ] Collective hover learning enabled and functional
- [ ] Cyclic limits set for desired aggressiveness
- [ ] Integrator management strategy selected
- [ ] Rotor speed control properly configured

**ROV/Submarine Optimization Checklist**:
- [ ] All motor directions verified for correct 6DOF movement
- [ ] Hydrodynamic coupling compensation tuned if applicable
- [ ] Thruster allocation optimized for frame configuration
- [ ] Current limiting configured for underwater operations

---

## Advanced Configuration Examples

### High-Performance Racing Quadcopter
```
# Aggressive setup for racing applications
MOT_PWM_TYPE = 7        # DShot1200 for maximum update rate
MOT_SPIN_ARM = 0.20     # High armed spin for instant response
MOT_SPIN_MIN = 0.10     # Lower minimum for maximum thrust range
MOT_SPIN_MAX = 0.98     # Maximum power with minimal headroom
MOT_THST_EXPO = 0.5     # Moderate expo for racing performance
MOT_HOVER_LEARN = 1     # Learn but don't save (racing weight changes)
MOT_SLEW_UP_TIME = 0    # No slew limiting for maximum responsiveness
MOT_SLEW_DN_TIME = 0    # No slew limiting
```

### Aerial Photography Platform
```
# Smooth, stable setup for camera work
MOT_PWM_TYPE = 0        # Standard PWM for reliability
MOT_SPIN_ARM = 0.05     # Minimal armed spinning for safety
MOT_SPIN_MIN = 0.15     # Standard minimum thrust point
MOT_SPIN_MAX = 0.95     # Standard maximum with good headroom
MOT_THST_EXPO = 0.65    # Higher expo for smooth throttle feel
MOT_HOVER_LEARN = 2     # Learn and save for consistency
MOT_SLEW_UP_TIME = 0.5  # Gentle acceleration
MOT_SLEW_DN_TIME = 1.0  # Smooth deceleration
MOT_SAFE_DISARM = 1     # Enhanced safety when transporting
```

### Heavy-Lift Agricultural Drone
```
# Configuration for large payload operations
MOT_PWM_TYPE = 5        # DShot300 for reliable high-current operation
MOT_SPIN_MIN = 0.20     # Higher minimum for large motors
MOT_SPIN_MAX = 0.90     # Extra headroom for attitude authority
MOT_BAT_VOLT_MAX = 50.4 # 12S LiPo maximum voltage
MOT_BAT_VOLT_MIN = 39.6 # 12S LiPo minimum safe voltage  
MOT_BAT_CURR_MAX = 200  # High-capacity battery current limit
MOT_THST_HOVER = 0.65   # High hover throttle due to payload
MOT_HOVER_LEARN = 2     # Adapt to changing payload weight
MOT_SPOOL_TIME = 2.0    # Longer spool time for large motors
```

### Traditional Helicopter Setup
```
# Standard helicopter configuration
H_COL_MIN = 1100        # Minimum collective PWM (measured)
H_COL_MAX = 1900        # Maximum collective PWM (measured)
H_COL_ANG_MIN = -12.0   # Measured minimum blade pitch
H_COL_ANG_MAX = 18.0    # Measured maximum blade pitch  
H_COL_ZERO_THRST = -2.0 # Zero thrust angle for cambered blades
H_COL_HOVER = 0.5       # Initial hover collective estimate
H_HOVER_LEARN = 2       # Enable hover learning and saving
H_CYC_MAX = 2000        # ±20 degree cyclic authority
H_OPTIONS = 1           # Use traditional leaky integrator
H_SV_MAN = 0           # REQUIRED: Automatic control for flight
```

### BlueROV Underwater Configuration
```
# Standard BlueROV underwater vehicle setup
MOT_1_DIRECTION = 1     # Forward thruster (starboard)
MOT_2_DIRECTION = -1    # Forward thruster (port, reversed)
MOT_3_DIRECTION = 1     # Vertical thruster (front right)
MOT_4_DIRECTION = -1    # Vertical thruster (front left, reversed)
MOT_5_DIRECTION = -1    # Vertical thruster (rear, reversed)
MOT_6_DIRECTION = 1     # Lateral thruster
MOT_FV_CPLNG_K = 1.2    # Moderate coupling compensation
MOT_BAT_CURR_MAX = 30   # Limit for underwater operations
```

This comprehensive parameter documentation provides the foundation for safe and effective AP_Motors configuration across all supported vehicle types. Always prioritize safety during parameter changes and conduct thorough testing in controlled environments.