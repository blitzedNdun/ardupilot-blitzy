# AP_Arming API Enumerations Reference

## Overview

This document provides comprehensive documentation for all enumerations, constants, and bitmasks used in the AP_Arming API. The AP_Arming system uses these enumerations to define safety check types, arming methods, configuration options, and operational requirements critical for flight safety.

**⚠️ SAFETY WARNING:** Many enumeration values directly affect flight safety systems. Improper configuration or bypassing safety checks can result in catastrophic vehicle failure, property damage, or injury. Always validate parameter changes in controlled environments before operational deployment.

## Table of Contents

- [Check Enumeration](#check-enumeration) - Safety check type bitmasks
- [Method Enumeration](#method-enumeration) - Arming/disarming trigger methods
- [Required Enumeration](#required-enumeration) - PWM arming requirements
- [RudderArming Enumeration](#rudderarming-enumeration) - Rudder-based arming options
- [Option Enumeration](#option-enumeration) - Configurable behavior flags
- [RequireLocation Enumeration](#requirelocation-enumeration) - Location-based requirements
- [Bitmask Usage Examples](#bitmask-usage-examples) - Code examples and patterns
- [Safety Considerations](#safety-considerations) - Critical safety information

---

## Check Enumeration

The `Check` enumeration defines bitmask values for the various safety checks performed during pre-arm validation and arming procedures. These checks ensure vehicle systems are functioning correctly and safely configured before flight operations.

### Definition

```cpp
enum class Check {
    ALL         = (1U << 0),   // 0x00000001
    BARO        = (1U << 1),   // 0x00000002
    COMPASS     = (1U << 2),   // 0x00000004
    GPS         = (1U << 3),   // 0x00000008
    INS         = (1U << 4),   // 0x00000010
    PARAMETERS  = (1U << 5),   // 0x00000020
    RC          = (1U << 6),   // 0x00000040
    VOLTAGE     = (1U << 7),   // 0x00000080
    BATTERY     = (1U << 8),   // 0x00000100
    AIRSPEED    = (1U << 9),   // 0x00000200
    LOGGING     = (1U << 10),  // 0x00000400
    SWITCH      = (1U << 11),  // 0x00000800
    GPS_CONFIG  = (1U << 12),  // 0x00001000
    SYSTEM      = (1U << 13),  // 0x00002000
    MISSION     = (1U << 14),  // 0x00004000
    RANGEFINDER = (1U << 15),  // 0x00008000
    CAMERA      = (1U << 16),  // 0x00010000
    AUX_AUTH    = (1U << 17),  // 0x00020000
    VISION      = (1U << 18),  // 0x00040000
    FFT         = (1U << 19),  // 0x00080000
    OSD         = (1U << 20),  // 0x00100000
};
```

### Check Values Documentation

| Check Type | Value | Safety Level | Description |
|------------|-------|--------------|-------------|
| **ALL** | `0x00000001` | **CRITICAL** | Meta-check representing all enabled safety checks. Used for enabling/disabling all checks simultaneously. **⚠️ WARNING:** Disabling ALL checks bypasses critical safety systems. |
| **BARO** | `0x00000002` | **HIGH** | Barometric pressure sensor validation. Checks sensor health, calibration status, and reasonable altitude readings. Required for altitude control and terrain following. |
| **COMPASS** | `0x00000004` | **CRITICAL** | Magnetometer/compass validation. Verifies calibration, magnetic field strength, and consistency with expected values. **⚠️ CRITICAL:** Essential for heading accuracy and navigation. |
| **GPS** | `0x00000008` | **HIGH** | GNSS receiver validation. Checks satellite lock, position dilution of precision (HDOP), and minimum satellite count. Required for autonomous navigation modes. |
| **INS** | `0x00000010` | **CRITICAL** | Inertial Navigation System validation. Verifies IMU health, calibration, vibration levels, and sensor consistency. **⚠️ CRITICAL:** Core to vehicle stability and control. |
| **PARAMETERS** | `0x00000020` | **HIGH** | Parameter validation and consistency checks. Ensures configuration parameters are within safe ranges and compatible with vehicle type and installed hardware. |
| **RC** | `0x00000040` | **HIGH** | Radio control system validation. Checks transmitter connection, channel calibration, and failsafe configuration. Essential for manual control authority. |
| **VOLTAGE** | `0x00000080` | **CRITICAL** | Power system voltage validation. Monitors battery voltage levels, power module health, and voltage sag characteristics. **⚠️ CRITICAL:** Prevents voltage-related failures. |
| **BATTERY** | `0x00000100` | **CRITICAL** | Battery capacity and health monitoring. Validates remaining capacity, current consumption, and battery temperature if available. **⚠️ CRITICAL:** Essential for flight time estimation. |
| **AIRSPEED** | `0x00000200` | **MEDIUM** | Airspeed sensor validation for fixed-wing aircraft. Checks sensor health, calibration, and reasonable airspeed readings. Required for airspeed-dependent flight modes. |
| **LOGGING** | `0x00000400` | **MEDIUM** | Data logging system validation. Ensures logging storage is available and functioning for flight data recording and analysis. |
| **SWITCH** | `0x00000800` | **HIGH** | Safety switch validation. Verifies hardware safety switch state and proper operation. Prevents accidental arming without explicit safety switch activation. |
| **GPS_CONFIG** | `0x00001000` | **MEDIUM** | GPS configuration validation. Checks GPS receiver configuration, update rates, and protocol settings for optimal performance. |
| **SYSTEM** | `0x00002000` | **HIGH** | General system health checks. Includes CPU load, memory usage, watchdog status, and other system-level health indicators. |
| **MISSION** | `0x00004000` | **MEDIUM** | Mission plan validation. Verifies mission waypoints, commands, and flight plan safety for autonomous operations. |
| **RANGEFINDER** | `0x00008000` | **MEDIUM** | Distance sensor validation. Checks rangefinder health, calibration, and reasonable distance readings for terrain following and obstacle avoidance. |
| **CAMERA** | `0x00010000` | **LOW** | Camera system validation. Verifies camera connectivity, configuration, and operation for photography/videography missions. |
| **AUX_AUTH** | `0x00020000` | **HIGH** | Auxiliary authorization validation. Checks external authorization systems and security tokens when enabled. Used for advanced security implementations. |
| **VISION** | `0x00040000` | **MEDIUM** | Visual navigation system validation. Verifies visual odometry, optical flow sensors, and computer vision systems when configured. |
| **FFT** | `0x00080000` | **LOW** | Fast Fourier Transform analysis validation. Checks vibration analysis systems and frequency domain processing for maintenance diagnostics. |
| **OSD** | `0x00100000` | **LOW** | On-Screen Display validation. Verifies OSD functionality and display elements for pilot situational awareness. |

### Safety Level Classifications

- **CRITICAL**: Failure of these checks indicates conditions that could lead to vehicle loss or injury
- **HIGH**: Important safety checks that should not be bypassed in normal operations
- **MEDIUM**: Operational checks that may be bypassed in specific circumstances with proper risk assessment
- **LOW**: Non-safety-critical checks that primarily affect operational features

---

## Method Enumeration

The `Method` enumeration defines the various ways a vehicle can be armed or disarmed, allowing the system to track the source of arming requests and apply appropriate validation and logging.

### Definition

```cpp
enum class Method {
    RUDDER = 0,                      // Manual rudder stick combination
    MAVLINK = 1,                     // Ground control station command
    AUXSWITCH = 2,                   // Auxiliary switch activation
    MOTORTEST = 3,                   // Motor test procedure
    SCRIPTING = 4,                   // Scripting system command
    TERMINATION = 5,                 // Flight termination system (disarm only)
    CPUFAILSAFE = 6,                 // CPU failsafe activation (disarm only)
    BATTERYFAILSAFE = 7,             // Battery failsafe trigger (disarm only)
    SOLOPAUSEWHENLANDED = 8,         // Solo pause when landed (disarm only)
    AFS = 9,                         // Advanced failsafe system (disarm only)
    ADSBCOLLISIONACTION = 10,        // ADS-B collision avoidance (disarm only)
    PARACHUTE_RELEASE = 11,          // Parachute deployment (disarm only)
    CRASH = 12,                      // Crash detection (disarm only)
    LANDED = 13,                     // Landing detection (disarm only)
    MISSIONEXIT = 14,                // Mission completion (disarm only)
    FENCEBREACH = 15,                // Geofence violation (disarm only)
    RADIOFAILSAFE = 16,              // Radio communication loss (disarm only)
    DISARMDELAY = 17,                // Automatic disarm timer (disarm only)
    GCSFAILSAFE = 18,                // Ground control station loss (disarm only)
    TERRRAINFAILSAFE = 19,           // Terrain following failure (disarm only)
    FAILSAFE_ACTION_TERMINATE = 20,  // General failsafe termination (disarm only)
    TERRAINFAILSAFE = 21,            // Terrain database failure (disarm only)
    MOTORDETECTDONE = 22,            // Motor detection complete (disarm only)
    BADFLOWOFCONTROL = 23,           // Control flow error (disarm only)
    EKFFAILSAFE = 24,                // Extended Kalman Filter failure (disarm only)
    GCS_FAILSAFE_SURFACEFAILED = 25, // Surface vehicle GCS failsafe (disarm only)
    GCS_FAILSAFE_HOLDFAILED = 26,    // Position hold failsafe (disarm only)
    TAKEOFFTIMEOUT = 27,             // Takeoff timeout (disarm only)
    AUTOLANDED = 28,                 // Automatic landing complete (disarm only)
    PILOT_INPUT_FAILSAFE = 29,       // Pilot input failsafe (disarm only)
    TOYMODELANDTHROTTLE = 30,        // Toy mode landing throttle (disarm only)
    TOYMODELANDFORCE = 31,           // Toy mode forced landing (disarm only)
    LANDING = 32,                    // Landing mode complete (disarm only)
    DEADRECKON_FAILSAFE = 33,        // Dead reckoning failure (disarm only)
    BLACKBOX = 34,                   // Black box recording mode
    DDS = 35,                        // DDS/ROS2 system command
    AUTO_ARM_ONCE = 36,              // One-time automatic arming
    TURTLE_MODE = 37,                // Turtle mode (inverted recovery)
    TOYMODE = 38,                    // Toy mode operation
    UNKNOWN = 100,                   // Unknown or unspecified method
};
```

### Method Categories

#### Arming Methods (Can Arm Vehicle)

| Method | ID | Description | Safety Considerations |
|--------|----|-----------|-----------------------|
| **RUDDER** | `0` | Traditional rudder stick arming sequence | **⚠️ SAFETY:** Ensure proper stick calibration and intentional input patterns |
| **MAVLINK** | `1` | Ground control station arming command | **✅ PREFERRED:** Supports message signing and authorization validation |
| **AUXSWITCH** | `2` | Dedicated auxiliary switch for arming | **✅ SAFE:** Physical switch provides clear operator intent |
| **MOTORTEST** | `3` | Motor test procedure arming | **⚠️ CAUTION:** Limited functionality, used for hardware validation only |
| **SCRIPTING** | `4` | Lua scripting system initiated arming | **⚠️ CAUTION:** Ensure script validation and safety interlocks |
| **BLACKBOX** | `34` | Black box data recording mode | **ℹ️ INFO:** Special mode for data collection and analysis |
| **DDS** | `35` | ROS2/DDS system command via micro-XRCE | **✅ SAFE:** Modern interface with structured command validation |
| **AUTO_ARM_ONCE** | `36` | Single automatic arming event | **⚠️ CAUTION:** Use only with comprehensive safety validation |
| **TURTLE_MODE** | `37` | Inverted recovery mode for multirotors | **⚠️ SPECIAL:** Emergency recovery mode with inverted motor operation |
| **TOYMODE** | `38` | Simplified operation for toy-grade vehicles | **ℹ️ INFO:** Reduced functionality mode for educational applications |
| **UNKNOWN** | `100` | Fallback for unidentified arming sources | **❌ ERROR:** Should not occur in normal operations |

#### Disarm-Only Methods (Failsafe Systems)

| Method | ID | Trigger Condition | Safety Response |
|--------|----|--------------------|-----------------|
| **TERMINATION** | `5` | Flight termination system activation | **🚨 EMERGENCY:** Immediate motor shutdown |
| **CPUFAILSAFE** | `6` | CPU overload or watchdog timeout | **🚨 CRITICAL:** System instability detected |
| **BATTERYFAILSAFE** | `7` | Critical battery voltage/capacity | **🚨 CRITICAL:** Immediate landing required |
| **CRASH** | `12` | Crash detection algorithm triggered | **🚨 EMERGENCY:** Impact or abnormal deceleration |
| **EKFFAILSAFE** | `24` | Navigation filter failure | **🚨 CRITICAL:** Position/attitude estimation invalid |
| **RADIOFAILSAFE** | `16` | Radio communication loss | **⚠️ FAILSAFE:** Loss of pilot control |
| **GCSFAILSAFE** | `18` | Ground control station communication loss | **⚠️ FAILSAFE:** Loss of telemetry/commands |
| **FENCEBREACH** | `15` | Geofence boundary violation | **⚠️ SAFETY:** Vehicle outside safe operating area |

**⚠️ IMPORTANT:** Disarm-only methods cannot be used to arm the vehicle and indicate automated safety responses to failure conditions.

---

## Required Enumeration

The `Required` enumeration defines PWM signal requirements for arming, controlling when and how the vehicle responds to arming requests based on throttle stick position.

### Definition

```cpp
enum class Required {
    NO                    = 0,  // No PWM requirement
    YES_MIN_PWM          = 1,  // Require minimum PWM signal
    YES_ZERO_PWM         = 2,  // Require zero/idle PWM signal
    YES_AUTO_ARM_MIN_PWM = 3,  // Auto-arm with minimum PWM
    YES_AUTO_ARM_ZERO_PWM = 4, // Auto-arm with zero/idle PWM
};
```

### Required Values Documentation

| Value | Arming Behavior | PWM Requirement | Safety Implications |
|-------|-----------------|-----------------|-------------------|
| **NO** | Manual arming only | No PWM constraints | **⚠️ CAUTION:** Vehicle can arm regardless of throttle position |
| **YES_MIN_PWM** | Manual arming with throttle check | Throttle must be at minimum position | **✅ SAFE:** Prevents arming with active throttle |
| **YES_ZERO_PWM** | Manual arming with zero throttle | Throttle must be at zero/idle position | **✅ SAFEST:** Strictest throttle position requirement |
| **YES_AUTO_ARM_MIN_PWM** | Automatic arming capability | Throttle at minimum for auto-arm | **⚠️ CAUTION:** Enables autonomous arming with safety checks |
| **YES_AUTO_ARM_ZERO_PWM** | Automatic arming capability | Throttle at zero for auto-arm | **⚠️ MODERATE:** Auto-arm with stricter throttle requirement |

### Usage Guidelines

- **Manual Operations**: Use `YES_ZERO_PWM` for maximum safety
- **Autonomous Missions**: Consider `YES_AUTO_ARM_ZERO_PWM` for hands-off operation
- **Emergency Situations**: `NO` may be appropriate for emergency recovery procedures
- **Testing**: `YES_MIN_PWM` provides moderate safety for development work

**⚠️ SAFETY WARNING:** Auto-arm modes should only be used with comprehensive mission validation and appropriate failsafe configuration.

---

## RudderArming Enumeration

The `RudderArming` enumeration configures rudder stick-based arming and disarming behavior for manual control interfaces.

### Definition

```cpp
enum class RudderArming {
    IS_DISABLED = 0,  // Rudder arming completely disabled
    ARMONLY     = 1,  // Rudder can arm only, not disarm
    ARMDISARM   = 2,  // Rudder can both arm and disarm
};
```

### RudderArming Values Documentation

| Value | Arming Capability | Disarming Capability | Security Level | Use Cases |
|-------|------------------|---------------------|----------------|-----------|
| **IS_DISABLED** | ❌ Disabled | ❌ Disabled | **🔒 HIGH** | Environments requiring strict access control, shared vehicles, training scenarios |
| **ARMONLY** | ✅ Enabled | ❌ Disabled | **🔒 MEDIUM** | Prevents accidental disarming while allowing traditional arming, good for training |
| **ARMDISARM** | ✅ Enabled | ✅ Enabled | **🔓 STANDARD** | Traditional RC airplane operation, experienced pilots, emergency situations |

### Rudder Arming Sequence

The rudder arming sequence typically requires:

1. **Throttle stick**: Full down (minimum PWM)
2. **Rudder stick**: Full right (maximum PWM) 
3. **Duration**: Hold for 1-3 seconds (configurable)
4. **Safety checks**: All enabled pre-arm checks must pass

**Disarming sequence** (when `ARMDISARM` enabled):
1. **Throttle stick**: Full down (minimum PWM)
2. **Rudder stick**: Full left (minimum PWM)
3. **Duration**: Hold for 1-3 seconds (configurable)

### Security Considerations

- **Shared Vehicles**: Use `IS_DISABLED` to prevent unauthorized arming
- **Training Environment**: Use `ARMONLY` to prevent accidental disarming
- **Emergency Access**: `ARMDISARM` provides backup control when other methods fail
- **Stick Calibration**: Ensure proper RC calibration to prevent false triggers

**⚠️ SAFETY NOTE:** Rudder arming bypasses ground control station authorization but still requires all safety checks to pass.

---

## Option Enumeration

The `Option` enumeration defines behavioral flags that modify arming system display and operational characteristics.

### Definition

```cpp
enum class Option : int32_t {
    DISABLE_PREARM_DISPLAY             = (1U << 0),  // 0x00000001
    DISABLE_STATUSTEXT_ON_STATE_CHANGE = (1U << 1),  // 0x00000002
};
```

### Option Flags Documentation

| Flag | Bit Position | Default | Description | Impact |
|------|--------------|---------|-------------|--------|
| **DISABLE_PREARM_DISPLAY** | `0` | **Disabled** | Suppresses pre-arm check failure messages from ground control station display | **⚠️ CAUTION:** Reduces pilot situational awareness |
| **DISABLE_STATUSTEXT_ON_STATE_CHANGE** | `1` | **Disabled** | Suppresses arm/disarm status text messages during state transitions | **ℹ️ INFO:** Reduces telemetry message traffic |

### Usage Examples

```cpp
// Check if pre-arm display is disabled
if (arming.option_enabled(AP_Arming::Option::DISABLE_PREARM_DISPLAY)) {
    // Skip pre-arm failure display logic
}

// Configure options using bitmask
uint32_t options = 0;
options |= uint32_t(AP_Arming::Option::DISABLE_PREARM_DISPLAY);
options |= uint32_t(AP_Arming::Option::DISABLE_STATUSTEXT_ON_STATE_CHANGE);
```

### Operational Impact

- **Telemetry Bandwidth**: Disabling status messages reduces radio bandwidth usage
- **Pilot Awareness**: Disabling displays may hide critical safety information
- **Autonomous Operations**: Options may be useful for reducing unnecessary messages during automated missions
- **Debug/Development**: Temporarily disabling messages can reduce log verbosity

**⚠️ SAFETY RECOMMENDATION:** Use option flags conservatively and ensure alternative methods for safety status communication.

---

## RequireLocation Enumeration

The `RequireLocation` enumeration specifies whether a valid GPS position is required before arming, ensuring location-based safety systems are operational.

### Definition

```cpp
enum class RequireLocation : uint8_t {
    NO  = 0,  // GPS location not required for arming
    YES = 1,  // Valid GPS location required for arming
};
```

### RequireLocation Values Documentation

| Value | GPS Requirement | Safety Level | Operational Impact |
|-------|----------------|--------------|-------------------|
| **NO** | ❌ Not Required | **⚠️ MODERATE** | Allows indoor operation, SITL simulation, GPS-denied environments |
| **YES** | ✅ Required | **🔒 HIGH** | Ensures position-dependent safety systems are active (geofence, RTL, terrain) |

### Safety Systems Dependent on GPS Location

When `RequireLocation::YES` is configured, the following safety systems require valid position data:

- **Return-to-Launch (RTL)**: Requires home position for emergency return
- **Geofencing**: Boundary enforcement needs position reference
- **Terrain Following**: Elevation data requires position for terrain database lookup
- **Mission Planning**: Waypoint navigation requires position context
- **Emergency Landing Sites**: Rally points and safe landing areas need position reference

### Use Case Guidelines

| Scenario | Recommended Setting | Rationale |
|----------|-------------------|-----------|
| **Outdoor Operations** | `YES` | Maximum safety with full position-based features |
| **Indoor Flight** | `NO` | GPS unavailable, rely on visual/optical positioning |
| **Simulation (SITL)** | `NO` | Simulated GPS may not be required for testing |
| **GPS-Denied Testing** | `NO` | Validate backup navigation systems |
| **Commercial Operations** | `YES` | Regulatory compliance and operational safety |

**⚠️ SAFETY CONSIDERATION:** Setting `RequireLocation::NO` disables critical position-based safety features. Ensure alternative safety measures are in place.

---

## Bitmask Usage Examples

This section provides practical examples of working with bitmask enumerations in the AP_Arming system.

### Check Bitmask Operations

```cpp
// Enable specific checks
uint32_t enabled_checks = 0;
enabled_checks |= uint32_t(AP_Arming::Check::GPS);
enabled_checks |= uint32_t(AP_Arming::Check::COMPASS);
enabled_checks |= uint32_t(AP_Arming::Check::BATTERY);

// Disable a specific check
enabled_checks &= ~uint32_t(AP_Arming::Check::AIRSPEED);

// Check if a specific check is enabled
if (enabled_checks & uint32_t(AP_Arming::Check::INS)) {
    // INS check is enabled
}

// Enable all safety-critical checks
uint32_t critical_checks = 
    uint32_t(AP_Arming::Check::INS) |
    uint32_t(AP_Arming::Check::COMPASS) |
    uint32_t(AP_Arming::Check::VOLTAGE) |
    uint32_t(AP_Arming::Check::BATTERY);
```

### Safe Configuration Examples

```cpp
// Conservative safety configuration for training
uint32_t training_config = 
    uint32_t(AP_Arming::Check::ALL) &           // Start with all checks
    ~uint32_t(AP_Arming::Check::MISSION) &     // Allow no mission
    ~uint32_t(AP_Arming::Check::AIRSPEED);     // May not have airspeed sensor

// Minimal checks for emergency recovery
uint32_t emergency_config = 
    uint32_t(AP_Arming::Check::INS) |          // Attitude control critical
    uint32_t(AP_Arming::Check::VOLTAGE) |      // Power system critical
    uint32_t(AP_Arming::Check::RC);            // Need manual control

// Production autonomous vehicle configuration
uint32_t autonomous_config = 
    uint32_t(AP_Arming::Check::ALL) &          // All checks enabled
    ~uint32_t(AP_Arming::Check::RC);           // May operate without RC
```

### Parameter Integration Example

```cpp
// Example parameter configuration
class VehicleArming : public AP_Arming {
public:
    void configure_for_mission() {
        // Require GPS for outdoor missions
        require_location.set(uint8_t(RequireLocation::YES));
        
        // Enable auto-arm for autonomous missions
        require.set(uint8_t(Required::YES_AUTO_ARM_ZERO_PWM));
        
        // Disable rudder arming for security
        _rudder_arming.set(uint8_t(RudderArming::IS_DISABLED));
        
        // Enable comprehensive checks
        checks_to_perform.set(
            uint32_t(Check::GPS) |
            uint32_t(Check::COMPASS) |
            uint32_t(Check::INS) |
            uint32_t(Check::BATTERY) |
            uint32_t(Check::MISSION)
        );
    }
};
```

---

## Safety Considerations

### Critical Safety Guidelines

1. **Never Bypass Safety Checks in Production**: Disabling safety checks should only be done in controlled test environments with appropriate safety measures.

2. **Validate Configuration Changes**: Always test parameter changes in simulation (SITL) before deploying to actual vehicles.

3. **Emergency Procedures**: Ensure emergency disarming methods remain available even when normal arming is restricted.

4. **Regular Safety Validation**: Periodically verify that safety systems are functioning correctly through ground testing.

5. **Documentation Requirements**: Document any safety check bypasses or non-standard configurations for operational safety and regulatory compliance.

### Failure Mode Analysis

| Component | Failure Mode | Safety Impact | Mitigation |
|-----------|--------------|---------------|------------|
| **GPS Check Bypass** | Navigation failure | **HIGH** | Ensure backup navigation systems active |
| **Compass Check Bypass** | Heading errors | **CRITICAL** | Validate compass manually before flight |
| **Battery Check Bypass** | Power system failure | **CRITICAL** | Manual battery monitoring essential |
| **RC Check Bypass** | Loss of manual control | **HIGH** | Ensure alternative control methods |
| **INS Check Bypass** | Attitude control failure | **CRITICAL** | Only for ground testing, never flight |

### Regulatory and Compliance Notes

- Commercial operations may require specific safety check configurations
- Some jurisdictions mandate certain safety systems for legal operation
- Always consult relevant aviation authorities for compliance requirements
- Document safety configuration decisions for audit purposes

**⚠️ FINAL WARNING:** The AP_Arming system is designed to prevent unsafe vehicle operation. Bypassing safety checks can result in vehicle loss, property damage, or injury. Always prioritize safety over operational convenience.

---

## References

- **Source Code**: `libraries/AP_Arming/AP_Arming.h`
- **Parameter Documentation**: [AP_Arming Parameters](parameters.md)
- **Class Reference**: [AP_Arming Class Documentation](class_reference.md)
- **Safety Checks**: [Safety Check Methods](safety_checks.md)
- **Usage Examples**: [API Usage Examples](usage_examples.md)

---

*Last Updated: [Generated from ArduPilot source code analysis]*
*ArduPilot Version: Latest development branch*
*Documentation Standard: Doxygen-compatible markdown with safety annotations*