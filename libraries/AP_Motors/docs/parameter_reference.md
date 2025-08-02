# AP_Motors Parameter Reference

This document provides comprehensive parameter reference documentation for all AP_Motors parameters, including enhanced descriptions, safe ranges, tuning guidance, and configuration examples for different vehicle types and operational scenarios.

## Overview

The AP_Motors library provides a unified interface for motor control across different vehicle types in ArduPilot. This parameter reference covers configuration options for multicopters, helicopters, and other motor-driven vehicles, enabling precise control over motor behavior, thrust curves, battery compensation, and safety systems.

**Source Files Analyzed:**
- `libraries/AP_Motors/AP_MotorsMulticopter.cpp` - Multicopter motor parameters
- `libraries/AP_Motors/AP_MotorsHeli_Single.cpp` - Single helicopter motor parameters

---

## Multicopter Motor Parameters

### MOT_YAW_HEADROOM
**Display Name:** Yaw Headroom  
**Description:** Yaw control authority headroom used when prioritizing roll/pitch vs yaw (higher values mean yaw has lower priority than roll/pitch)  
**Units:** PWM  
**Range:** 0 - 500  
**Default:** 200  
**User Level:** Advanced  

**Safety Considerations:**
- Values below 50 may result in insufficient yaw authority during aggressive maneuvers
- Values above 400 may compromise roll/pitch stability in windy conditions
- Critical for maintaining control authority balance

**Tuning Guidance:**
- **Racing/Aggressive Flight:** 100-150 (prioritize roll/pitch responsiveness)
- **Aerial Photography:** 200-300 (balanced control for smooth footage)
- **Large/Heavy Multicopters:** 250-400 (ensure adequate yaw control)

**Configuration Examples:**
```
# High-performance racing quad
MOT_YAW_HEADROOM = 100

# Camera platform
MOT_YAW_HEADROOM = 250

# Large inspection drone
MOT_YAW_HEADROOM = 350
```

---

### MOT_THST_EXPO
**Display Name:** Thrust Curve Expo  
**Description:** Motor thrust curve exponent (0.0 for linear to 1.0 for second order curve)  
**Range:** -1.0 - 1.0  
**Default:** 0.65  
**User Level:** Advanced  

**Safety Considerations:**
- Incorrect values can lead to poor throttle response and unstable hovering
- Values outside -0.5 to 1.0 range may cause unpredictable thrust behavior
- Critical parameter affecting flight performance and efficiency

**Tuning Guidance:**
- **Linear ESCs/Motors:** 0.0-0.3 (minimal compensation needed)
- **Standard Motors:** 0.5-0.7 (most common range)
- **High-thrust Motors:** 0.7-1.0 (compensate for thrust saturation)

**Physical Background:**
Motor thrust typically follows a non-linear curve relative to PWM input. This parameter compensates for the motor/ESC combination's actual thrust curve to provide linear throttle response.

**Configuration Examples:**
```
# Linear response setup
MOT_THST_EXPO = 0.2

# Standard multicopter
MOT_THST_EXPO = 0.65

# High-thrust racing setup
MOT_THST_EXPO = 0.8
```

---

### MOT_SPIN_MAX
**Display Name:** Motor Spin maximum  
**Description:** Point at which the thrust saturates expressed as a number from 0 to 1 in the entire output range  
**Range:** 0.9 - 1.0  
**Default:** 0.95  
**User Level:** Standard  

**Safety Considerations:**
- Values above 0.98 may not provide sufficient control authority margin
- Too high values can lead to motor saturation and loss of control
- Must leave headroom for control mixing

**Tuning Guidance:**
- **High-performance ESCs:** 0.95-0.98 (maximize available thrust)
- **Standard ESCs:** 0.90-0.95 (conservative approach)
- **Old/questionable ESCs:** 0.85-0.90 (ensure reliability)

**Interaction Effects:**
- Works in conjunction with MOT_SPIN_MIN to define the usable thrust range
- Affects maximum climb rate and control authority
- Impacts battery life and motor thermal management

---

### MOT_SPIN_MIN
**Display Name:** Motor Spin minimum  
**Description:** Point at which the thrust starts expressed as a number from 0 to 1 in the entire output range  
**Range:** 0.0 - 0.3  
**Default:** 0.15  
**User Level:** Standard  

**Safety Considerations:**
- Too low values may cause motors to stop during flight
- Too high values reduce available thrust range
- Critical for maintaining motor synchronization

**Tuning Guidance:**
- **Responsive ESCs:** 0.10-0.15 (minimize thrust dead zone)
- **Standard Setup:** 0.15-0.20 (balanced approach)
- **Conservative Setup:** 0.20-0.25 (ensure motor reliability)

**ESC Compatibility:**
- **BLHeli ESCs:** Typically 0.10-0.15
- **SimonK ESCs:** Usually 0.15-0.20
- **DShot ESCs:** Often 0.08-0.12

---

### MOT_SPIN_ARM
**Display Name:** Motor Spin armed  
**Description:** Point at which the motors start to spin expressed as a number from 0 to 1 in the entire output range  
**Range:** 0.0 - 0.2  
**Default:** 0.10  
**User Level:** Standard  

**Safety Considerations:**
- Provides immediate motor response when armed
- Prevents motors from stopping unexpectedly
- Essential for maintaining flight readiness

**Operational Considerations:**
- Higher values increase safety margins but consume more power
- Lower values reduce current draw when armed but disarmed
- Affects pre-flight motor response testing

---

### MOT_PWM_TYPE
**Display Name:** PWM output type  
**Description:** This selects the output PWM type as regular PWM, OneShot, OneShot125, or DShot  
**Values:**
- 0: Normal
- 1: OneShot
- 2: OneShot125  
- 3: Brushed
- 4: DShot150
- 5: DShot300
- 6: DShot600
- 7: DShot1200
- 8: PWM Range
- 9: PWM Angle

**Default:** 0 (Normal)  
**User Level:** Standard  

**Selection Guidance:**
- **Normal PWM:** Universal compatibility, 50-490Hz update rates
- **OneShot125:** Improved response, requires compatible ESCs
- **DShot:** Digital protocol, telemetry capability, best performance
- **Brushed:** For brushed motor applications only

**ESC Compatibility Matrix:**
```
Protocol     | Update Rate | Latency | Telemetry | Compatibility
Normal PWM   | 50-490Hz   | High    | No        | Universal
OneShot125   | 1-8kHz     | Medium  | No        | Most modern ESCs
DShot600     | 1-8kHz     | Low     | Yes       | Modern ESCs only
```

---

### MOT_PWM_MIN
**Display Name:** PWM output minimum  
**Description:** This sets the min PWM output value in microseconds that will ever be output to the motors  
**Units:** PWM (microseconds)  
**Range:** 0 - 2000  
**Default:** 1000  
**User Level:** Standard  

**Safety Considerations:**
- Must match ESC minimum pulse width requirements
- Incorrect values can prevent motor operation
- Too low values may cause ESC programming mode activation

**ESC-Specific Settings:**
- **Standard ESCs:** 1000μs (most common)
- **Racing ESCs:** Sometimes 990-1010μs
- **Specific Models:** Check ESC documentation

---

### MOT_PWM_MAX
**Display Name:** PWM output maximum  
**Description:** This sets the max PWM value in microseconds that will ever be output to the motors  
**Units:** PWM (microseconds)  
**Range:** 0 - 2000  
**Default:** 2000  
**User Level:** Standard  

**Safety Considerations:**
- Must not exceed ESC maximum pulse width
- Higher values don't necessarily mean more thrust
- Verify ESC specifications before modification

**Performance Impact:**
- Affects maximum available thrust
- Can influence ESC timing and efficiency
- May impact motor thermal characteristics

---

### Battery Compensation Parameters

### MOT_BAT_VOLT_MAX
**Display Name:** Battery voltage compensation maximum voltage  
**Description:** Battery voltage compensation maximum voltage (voltage above this will have no additional scaling effect on thrust)  
**Units:** V  
**Range:** 0 - 35  
**Default:** 0 (Disabled)  
**User Level:** Advanced  

**Configuration Guidelines:**
- **3S LiPo:** 12.6V (4.2V × 3 cells)
- **4S LiPo:** 16.8V (4.2V × 4 cells)
- **6S LiPo:** 25.2V (4.2V × 6 cells)

**Safety Considerations:**
- Prevents over-compensation at high voltages
- Critical for consistent flight characteristics
- Must match actual battery configuration

---

### MOT_BAT_VOLT_MIN
**Display Name:** Battery voltage compensation minimum voltage  
**Description:** Battery voltage compensation minimum voltage (voltage below this will have no additional scaling effect on thrust)  
**Units:** V  
**Range:** 0 - 25  
**Default:** 0 (Disabled)  
**User Level:** Advanced  

**Configuration Guidelines:**
- **3S LiPo:** 9.9V (3.3V × 3 cells)
- **4S LiPo:** 13.2V (3.3V × 4 cells)
- **6S LiPo:** 19.8V (3.3V × 6 cells)

**Operational Impact:**
- Prevents under-compensation at low voltages
- Maintains flight performance as battery depletes
- Critical for landing phase characteristics

---

### MOT_BAT_CURR_MAX
**Display Name:** Motor Current Max  
**Description:** Maximum current over which motor throttle is scaled back to prevent battery damage  
**Units:** A  
**Range:** 0 - 200  
**Default:** 0 (Disabled)  
**User Level:** Standard  

**Safety Features:**
- Prevents battery over-discharge
- Protects power system components
- Maintains flight capability within power limits

**Configuration Guidelines:**
- Set to 80-90% of battery continuous discharge rating
- Consider power system losses and margins
- Account for multiple flight phases

---

### MOT_BAT_CURR_TC
**Display Name:** Motor Current Max Time Constant  
**Description:** Time constant used to limit the maximum current  
**Units:** s  
**Range:** 0 - 10  
**Default:** 5  
**User Level:** Advanced  

**Tuning Guidance:**
- **Aggressive Flying:** 2-3 seconds (quick response)
- **Smooth Flying:** 5-8 seconds (gradual response)
- **Heavy Lift:** 8-10 seconds (conservative approach)

---

### Advanced Configuration Parameters

### MOT_THST_HOVER
**Display Name:** Thrust Hover Value  
**Description:** Motor thrust needed to hover for a multi-copter  
**Range:** 0.2 - 0.8  
**Default:** 0.35  
**User Level:** Advanced  

**Automatic Learning:**
When MOT_HOVER_LEARN is enabled, this value is automatically updated based on actual flight data.

**Manual Tuning Guidelines:**
- **Light Racing Quad:** 0.20-0.30
- **Standard Multicopter:** 0.30-0.40
- **Heavy Camera Platform:** 0.40-0.60
- **Cargo/Delivery Drone:** 0.50-0.70

**Accuracy Impact:**
- Affects altitude hold precision
- Influences autonomous flight performance
- Critical for mission planning accuracy

---

### MOT_HOVER_LEARN
**Display Name:** Hover Value Learning  
**Description:** Enable/Disable automatic learning of hover throttle  
**Values:**
- 0: Disabled
- 1: Learn and Save
- 2: Learn Only (no save)

**Default:** 2 (Learn Only)  
**User Level:** Advanced  

**Learning Behavior:**
- Continuously updates MOT_THST_HOVER during flight
- Adapts to payload changes and environmental conditions
- Improves over time with flight experience

**Usage Recommendations:**
- **Testing/Tuning:** Mode 2 (Learn Only)
- **Operational:** Mode 1 (Learn and Save)
- **Competition/Racing:** Mode 0 (Disabled)

---

### MOT_SAFE_DISARM
**Display Name:** Motor PWM output disabled when disarmed  
**Description:** Disables motor PWM output when disarmed  
**Values:**
- 0: PWM enabled while disarmed
- 1: PWM disabled while disarmed

**Default:** 0  
**User Level:** Standard  

**Safety Considerations:**
- Mode 1 prevents accidental motor activation
- Mode 0 allows pre-flight motor testing
- Consider operational requirements and safety protocols

---

### Timing and Response Parameters

### MOT_SPOOL_TIME
**Display Name:** Spool up time  
**Description:** Time taken to spool up the motors from min to full throttle  
**Units:** s  
**Range:** 0.05 - 2  
**Default:** 0.5  
**User Level:** Advanced  

**Performance Implications:**
- Shorter times: Faster throttle response, potential instability
- Longer times: Smoother operation, delayed response

**Vehicle-Specific Recommendations:**
- **Racing Quads:** 0.1-0.2 seconds
- **Photography Platforms:** 0.5-1.0 seconds
- **Large Multicopters:** 1.0-2.0 seconds

---

### MOT_SLEW_UP_TIME
**Display Name:** Output slew time for increasing throttle  
**Description:** Time in seconds to slew output from zero to full  
**Units:** s  
**Range:** 0 - 0.5  
**Default:** 0  
**User Level:** Advanced  

**Usage Scenarios:**
- Prevents sudden thrust changes
- Reduces mechanical stress on airframe
- Improves passenger comfort in manned applications

---

### MOT_SLEW_DN_TIME
**Display Name:** Output slew time for decreasing throttle  
**Description:** Time in seconds to slew output from full to zero  
**Units:** s  
**Range:** 0 - 0.5  
**Default:** 0  
**User Level:** Advanced  

**Safety Features:**
- Prevents sudden thrust loss
- Allows controlled descent characteristics
- Important for emergency landing procedures

---

### MOT_SAFE_TIME
**Display Name:** Time taken to disable and enable the motor PWM output when disarmed and armed  
**Description:** Time taken to disable and enable the motor PWM output when disarmed and armed  
**Units:** s  
**Range:** 0 - 5  
**Default:** 1  
**User Level:** Advanced  

**System Integration:**
- Coordinates with arming/disarming sequence
- Allows ESC initialization time
- Prevents premature motor activation

---

## Helicopter Motor Parameters

*Note: These parameters apply specifically to single-rotor helicopter configurations*

### H_TAIL_TYPE
**Display Name:** Tail Type  
**Description:** Tail type selection for helicopter configurations  
**Values:**
- 0: Servo only
- 1: Servo with External Gyro
- 2: DirectDrive VarPitch
- 3: DirectDrive FixedPitch CW
- 4: DirectDrive FixedPitch CCW

**Default:** 0 (Servo only)  
**User Level:** Standard  

**Configuration Guidelines:**
- **Servo Only:** Traditional tail rotor with servo pitch control
- **External Gyro:** Uses external stabilization system
- **DDVP:** Variable pitch with direct motor drive
- **DDFP:** Fixed pitch with motor speed control for yaw

---

### H_GYR_GAIN
**Display Name:** External Gyro Gain  
**Description:** PWM in microseconds sent to external gyro when tail type is Servo w/ ExtGyro  
**Units:** PWM  
**Range:** 0 - 1000  
**Default:** 350  
**User Level:** Standard  

**Tuning Process:**
1. Start with manufacturer recommended value
2. Increase gain until oscillation begins
3. Reduce gain by 10-20% for stability margin
4. Test in various flight conditions

---

### H_FLYBAR_MODE
**Display Name:** Flybar Mode Selector  
**Description:** Flybar present or not. Affects attitude controller used during ACRO flight mode  
**Values:**
- 0: NoFlybar
- 1: Flybar

**Default:** 0 (NoFlybar)  
**User Level:** Standard  

**Impact on Flight Control:**
- Flybar helicopters require different control algorithms
- Affects ACRO mode behavior and responsiveness
- Critical for proper attitude control setup

---

### H_TAIL_SPEED
**Display Name:** DDVP Tail ESC speed  
**Description:** Direct drive, variable pitch tail ESC speed in percent output  
**Units:** %  
**Range:** 0 - 100  
**Default:** 50  
**User Level:** Standard  

**Optimization Guidelines:**
- Higher speeds: Better yaw authority, more power consumption
- Lower speeds: Reduced power draw, may limit yaw performance
- Optimize based on flight requirements and power budget

---

## Parameter Interaction Matrix

| Primary Parameter | Interacts With | Effect | Tuning Priority |
|------------------|----------------|--------|-----------------|
| MOT_THST_EXPO | MOT_THST_HOVER | Thrust linearity affects hover point | High |
| MOT_SPIN_MIN | MOT_SPIN_MAX | Defines usable thrust range | High |
| MOT_BAT_VOLT_MAX | MOT_BAT_VOLT_MIN | Battery compensation window | Medium |
| MOT_SPOOL_TIME | MOT_SLEW_UP_TIME | Motor startup characteristics | Medium |
| MOT_PWM_TYPE | MOT_PWM_MIN/MAX | Protocol compatibility | High |

---

## Vehicle-Specific Configuration Examples

### High-Performance Racing Quadcopter
```
MOT_PWM_TYPE = 5        # DShot300
MOT_THST_EXPO = 0.75    # Aggressive thrust curve
MOT_SPIN_MIN = 0.10     # Minimize dead zone
MOT_SPIN_MAX = 0.98     # Maximize available thrust
MOT_YAW_HEADROOM = 100  # Prioritize roll/pitch
MOT_SPOOL_TIME = 0.15   # Fast response
MOT_HOVER_LEARN = 0     # Disable learning for consistency
```

### Aerial Photography Platform
```
MOT_PWM_TYPE = 0        # Standard PWM for compatibility
MOT_THST_EXPO = 0.60    # Smooth thrust response
MOT_SPIN_MIN = 0.15     # Standard setting
MOT_SPIN_MAX = 0.95     # Conservative maximum
MOT_YAW_HEADROOM = 250  # Balanced control authority
MOT_SPOOL_TIME = 0.8    # Smooth transitions
MOT_HOVER_LEARN = 1     # Adapt to payload changes
MOT_SLEW_UP_TIME = 0.2  # Gentle acceleration
MOT_SLEW_DN_TIME = 0.3  # Controlled deceleration
```

### Heavy-Lift Inspection Drone
```
MOT_PWM_TYPE = 0        # Standard PWM for reliability
MOT_THST_EXPO = 0.65    # Standard thrust curve
MOT_SPIN_MIN = 0.20     # Conservative minimum
MOT_SPIN_MAX = 0.90     # Conservative maximum
MOT_YAW_HEADROOM = 400  # Strong yaw authority
MOT_SPOOL_TIME = 1.5    # Gradual spool-up
MOT_BAT_CURR_MAX = 80   # Protect high-capacity battery
MOT_BAT_CURR_TC = 8     # Conservative current limiting
MOT_HOVER_LEARN = 1     # Adapt to varying payloads
```

---

## Troubleshooting Guide

### Common Issues and Solutions

**Motor Not Spinning:**
1. Check MOT_PWM_MIN matches ESC requirements
2. Verify MOT_SPIN_MIN is above ESC startup threshold
3. Confirm MOT_PWM_TYPE compatibility with ESCs

**Poor Throttle Response:**
1. Adjust MOT_THST_EXPO for motor/ESC combination
2. Check MOT_SPOOL_TIME for responsiveness requirements
3. Verify battery compensation parameters

**Yaw Performance Issues:**
1. Adjust MOT_YAW_HEADROOM for control authority
2. Check motor mixing and frame configuration
3. Verify MOT_SPIN_MAX provides adequate range

**Battery Life Concerns:**
1. Configure MOT_BAT_CURR_MAX appropriately
2. Optimize MOT_THST_HOVER for efficiency
3. Enable MOT_HOVER_LEARN for adaptation

---

## Safety Warnings

⚠️ **Critical Safety Notes:**

1. **Never modify parameters during flight** - Always land and disarm before making changes
2. **Test parameter changes in safe environment** - Use controlled test flights after modifications
3. **Verify ESC compatibility** - Ensure MOT_PWM_TYPE matches your ESC capabilities
4. **Battery parameter importance** - Incorrect battery compensation can cause crashes
5. **Backup configurations** - Save working parameter sets before making changes
6. **Gradual adjustments** - Make small incremental changes and test thoroughly

---

## Advanced Topics

### Parameter Optimization Workflow

1. **Baseline Configuration**
   - Start with conservative default values
   - Verify basic motor operation
   - Confirm ESC compatibility

2. **Thrust Curve Optimization**
   - Adjust MOT_THST_EXPO for linear throttle feel
   - Optimize MOT_THST_HOVER for efficiency
   - Enable learning if appropriate

3. **Performance Tuning**
   - Adjust MOT_YAW_HEADROOM for control balance
   - Optimize MOT_SPIN_MIN/MAX for thrust range
   - Fine-tune timing parameters

4. **Safety and Reliability**
   - Configure battery compensation
   - Set appropriate current limits
   - Test failsafe behaviors

### Parameter Logging and Analysis

Use ArduPilot's logging system to monitor parameter effectiveness:
- Log RATE messages for control performance
- Monitor BATT messages for power system health
- Analyze MOTB messages for motor balance
- Review RCOU for actuator outputs

---

## References

- **ArduPilot Documentation:** https://ardupilot.org/
- **Parameter List:** Complete parameter documentation in Mission Planner
- **Community Forum:** https://discuss.ardupilot.org/
- **Source Code:** https://github.com/ArduPilot/ardupilot

**Document Version:** 1.0  
**Last Updated:** Based on ArduPilot master branch  
**Applicable Versions:** ArduPilot 4.0 and later  

---

*This parameter reference is generated from the ArduPilot source code and provides comprehensive documentation for safe and effective motor configuration. Always refer to the latest ArduPilot documentation for the most current information.*