# AP_Arming Parameter Reference

## Overview

The AP_Arming system manages the critical safety process of arming and disarming autonomous vehicles. This comprehensive parameter reference documents all configuration options for the arming system, including safety thresholds, check enable/disable settings, and behavioral options. All parameters directly impact flight safety and vehicle security.

> **⚠️ Safety Warning**: Improper configuration of arming parameters can result in dangerous vehicle behavior, including unexpected arming/disarming, inadequate safety checks, or inability to respond to emergency situations. Always test parameter changes in a safe environment before operational use.

## Parameter Categories

- [Arming Requirements](#arming-requirements) - Core arming behavior and PWM output configuration
- [Safety Check Configuration](#safety-check-configuration) - Individual safety check thresholds and enablement
- [Input Methods](#input-methods) - Manual arming input configuration  
- [Mission Requirements](#mission-requirements) - Required mission items and operational safety
- [System Options](#system-options) - Advanced behavioral modifications
- [Location Requirements](#location-requirements) - Position-based arming prerequisites

---

## Arming Requirements

### ARMING_REQUIRE

**Display Name**: Require Arming Motors  
**Parameter Type**: Enumerated (AP_Enum<Required>)  
**Default Value**: 1 (YES_MIN_PWM)  
**Vehicle Compatibility**: Plane, Rover  

#### Description

Controls the fundamental arming behavior and PWM output configuration when the vehicle is disarmed. This parameter determines whether arming is required and what PWM signals are sent to motor/throttle outputs in the disarmed state.

#### Safety Implications

- **Value 0 (Disabled)**: Immediate arming without checks - **EXTREME CAUTION REQUIRED**
  - Motors can start immediately upon mode selection
  - No safety validation performed
  - Should only be used in controlled environments or emergency situations
  
- **Value 1 (YES_MIN_PWM)**: **Recommended for most applications**
  - Sends minimum throttle PWM when disarmed (safer for most ESCs)
  - Maintains ESC connectivity and prevents timeout issues
  - Full safety check validation required before arming
  
- **Value 2 (YES_ZERO_PWM)**: No PWM signal when disarmed
  - Complete motor shutdown when disarmed
  - May cause ESC timeout or initialization issues
  - Use only with ESCs that handle zero PWM correctly

#### Vehicle-Specific Behavior

**Plane**: 
- Controls throttle channel PWM output behavior
- Integrates with ICE (Internal Combustion Engine) systems
- When ICE_OPTIONS includes "throttle while disarmed", motor receives THR_MIN regardless of this setting

**Rover**:
- **Value 3 (YES_AUTO_ARM_ONCE)**: Special auto-arm mode
  - Arms automatically once all checks pass
  - Only operates once per boot cycle
  - Requires reboot to reset auto-arm capability
  - Useful for automated deployment scenarios

#### Parameter Interactions

- **ARMING_CHECK**: Must be satisfied before arming when REQUIRE ≥ 1
- **THR_MIN**: Defines minimum PWM value sent when REQUIRE = 1
- **ICE_OPTIONS**: Overrides throttle behavior for internal combustion engines

#### Configuration Examples

```
# Standard safe configuration (recommended)
ARMING_REQUIRE = 1

# Emergency/test configuration (use with extreme caution)  
ARMING_REQUIRE = 0

# Rover auto-deployment configuration
ARMING_REQUIRE = 3  # Rover only
```

---

## Safety Check Configuration

### ARMING_CHECK

**Display Name**: Arm Checks to Perform (bitmask)  
**Parameter Type**: Bitmask (AP_Int32)  
**Default Value**: 1 (All checks enabled)  
**Range**: 0 - 1048575 (20-bit bitmask)  
**Vehicle Compatibility**: All vehicles  

#### Description

Comprehensive bitmask controlling which pre-flight safety checks must pass before the vehicle can be armed. Each bit represents a specific safety check category that validates critical systems before allowing motor start.

#### Safety Check Categories

| Bit | Value | Check Type | Critical Level | Safety Impact |
|-----|-------|------------|---------------|---------------|
| 0 | 1 | **All Checks** | CRITICAL | Enables all safety validations |
| 1 | 2 | **Barometer** | HIGH | Altitude control system integrity |
| 2 | 4 | **Compass** | HIGH | Navigation heading accuracy |
| 3 | 8 | **GPS Lock** | HIGH | Position navigation capability |
| 4 | 16 | **INS (IMU)** | CRITICAL | Attitude and motion sensing |
| 5 | 32 | **Parameters** | MEDIUM | Configuration validation |
| 6 | 64 | **RC Channels** | HIGH | Manual control availability |
| 7 | 128 | **Board Voltage** | CRITICAL | Power system stability |
| 8 | 256 | **Battery Level** | CRITICAL | Flight endurance validation |
| 9 | 512 | **Airspeed** | MEDIUM | Airspeed sensor validation (Plane) |
| 10 | 1024 | **Logging** | LOW | Data recording capability |
| 11 | 2048 | **Safety Switch** | HIGH | Hardware safety interlock |
| 12 | 4096 | **GPS Configuration** | MEDIUM | GPS receiver setup validation |
| 13 | 8192 | **System** | HIGH | General system health |
| 14 | 16384 | **Mission** | MEDIUM | Mission plan validation |
| 15 | 32768 | **Rangefinder** | LOW | Proximity sensor validation |
| 16 | 65536 | **Camera** | LOW | Camera system validation |
| 17 | 131072 | **AuxAuth** | MEDIUM | Auxiliary authorization |
| 18 | 262144 | **Vision** | LOW | Visual odometry validation |
| 19 | 524288 | **FFT** | LOW | Frequency analysis validation |
| 20 | 1048576 | **OSD** | LOW | On-screen display validation |

#### Critical Safety Warnings

> **⚠️ NEVER disable critical checks (INS, Board Voltage, Battery Level) in operational environments**

- **Disabling INS checks**: Can result in attitude control failure and crash
- **Disabling Battery checks**: May cause power loss during flight  
- **Disabling Board Voltage checks**: Risk of brown-out and system failure
- **Disabling GPS checks**: Loss of position control and navigation capability

#### Configuration Examples

```
# Standard safe configuration (all checks)
ARMING_CHECK = 1

# Minimal critical checks only (emergency use)
ARMING_CHECK = 400  # INS + Board Voltage + Battery (16 + 128 + 256)

# GPS navigation only (indoor testing)
ARMING_CHECK = 152  # INS + Board Voltage + Battery + RC (16 + 128 + 256 + 64)

# All checks except logging and camera
ARMING_CHECK = 983039  # All checks - (1024 + 65536) = 1048575 - 66560
```

#### Parameter Interactions

- **ARMING_REQUIRE**: Check validation only occurs when REQUIRE ≥ 1
- **ARMING_ACCTHRESH**: Controls IMU consistency threshold for INS checks
- **ARMING_MAGTHRESH**: Controls compass field strength validation

### ARMING_ACCTHRESH

**Display Name**: Accelerometer error threshold  
**Parameter Type**: Float (AP_Float)  
**Default Value**: 0.75 m/s²  
**Range**: 0.25 - 3.0 m/s²  
**Units**: m/s²  
**Vehicle Compatibility**: All vehicles  

#### Description

Defines the maximum acceptable difference between multiple accelerometer readings used to detect hardware failures or calibration errors in the Inertial Measurement Unit (IMU). Lower values provide stricter validation but may prevent arming with minor sensor variations.

#### Safety Implications

- **Too Low (< 0.5 m/s²)**: May prevent arming with functional but slightly inconsistent sensors
  - Risk of false positives blocking valid flights
  - Excessive sensitivity to temperature or vibration effects
  
- **Too High (> 2.0 m/s²)**: May allow arming with faulty accelerometers
  - Risk of attitude control instability
  - Potential for incorrect attitude estimation leading to crashes
  
- **Recommended Range**: 0.5 - 1.5 m/s² for most applications

#### Failure Detection Process

1. **Multi-IMU Comparison**: System compares readings from all available accelerometers
2. **Error Calculation**: Calculates RMS difference between sensor pairs
3. **Threshold Validation**: Rejects arming if any pair exceeds ACCTHRESH
4. **Temporal Validation**: Maintains consistency over multiple measurement cycles

#### Configuration Guidelines

**Vehicle Type Recommendations**:
- **Precision Aircraft**: 0.5 - 0.75 m/s² (stricter validation)
- **General Aviation**: 0.75 - 1.0 m/s² (balanced approach)  
- **Robust Platforms**: 1.0 - 1.5 m/s² (tolerant of variations)
- **Emergency Operations**: 1.5 - 2.0 m/s² (minimal validation)

#### Parameter Interactions

- **ARMING_CHECK bit 4 (INS)**: Must be enabled for this threshold to be applied
- **INS_ACC*_CALTEMP**: Temperature calibration affects accelerometer consistency
- **INS_USE_COUNT**: Number of IMUs affects comparison methodology

#### Configuration Examples

```
# High precision requirements
ARMING_ACCTHRESH = 0.5

# Standard configuration (default)
ARMING_ACCTHRESH = 0.75

# Relaxed for older hardware
ARMING_ACCTHRESH = 1.25
```

### ARMING_MAGTHRESH

**Display Name**: Compass magnetic field strength error threshold vs earth magnetic model  
**Parameter Type**: Integer (AP_Int16)  
**Default Value**: 100 mGauss  
**Range**: 0 - 500 mGauss  
**Units**: mGauss (milligauss)  
**Vehicle Compatibility**: All vehicles  

#### Description

Sets the maximum acceptable difference between measured compass magnetic field strength and the expected Earth magnetic field model. This check validates compass sensor integrity and detects magnetic interference that could compromise navigation accuracy.

#### Safety Implications

- **Magnetic Interference Detection**: Identifies nearby magnetic sources that affect navigation
- **Sensor Validation**: Detects compass hardware failures or calibration issues
- **Navigation Accuracy**: Ensures reliable heading information for autonomous flight

#### Field Strength Validation

**Expected Earth Field**: ~530 mGauss (varies by geographic location)
- **Minimum Acceptable**: 185 mGauss (35% of expected)
- **Maximum Acceptable**: 875 mGauss (165% of expected)
- **X/Y Axis Threshold**: Uses MAGTHRESH value directly
- **Z Axis Threshold**: Uses 2× MAGTHRESH value (more tolerant)

#### Common Magnetic Interference Sources

- **Aircraft Structure**: Steel components, electrical systems
- **Power Systems**: High-current wiring, battery packs
- **Electronics**: Motors, ESCs, power distribution boards
- **External Sources**: Vehicles, buildings, power lines

#### Configuration Guidelines

| Environment | Recommended Value | Rationale |
|-------------|------------------|-----------|
| **Clean Installation** | 50 - 100 mGauss | Minimal interference expected |
| **Standard Vehicle** | 100 - 150 mGauss | Moderate interference tolerance |
| **Challenging Environment** | 150 - 200 mGauss | High interference areas |
| **Disable Check** | 0 mGauss | Emergency use only |

#### Parameter Interactions

- **ARMING_CHECK bit 2 (Compass)**: Must be enabled for threshold validation
- **COMPASS_OFS_***: Calibration offsets affect field strength calculation
- **COMPASS_DIA_***: Diagonal correction matrices impact validation
- **COMPASS_AUTO**: Automatic compass selection based on field validation

#### Configuration Examples

```
# Strict magnetic environment validation
ARMING_MAGTHRESH = 75

# Standard configuration (default)
ARMING_MAGTHRESH = 100

# Tolerant for challenging installations
ARMING_MAGTHRESH = 175

# Disable magnetic field strength check (emergency only)
ARMING_MAGTHRESH = 0
```

---

## Input Methods

### ARMING_RUDDER

**Display Name**: Arming with Rudder enable/disable  
**Parameter Type**: Enumerated (AP_Int8)  
**Default Value**: 2 (ArmOrDisarm) for most vehicles, 1 (ArmingOnly) for Plane  
**Vehicle Compatibility**: Plane, Rover, Copter, Heli, Blimp  

#### Description

Configures rudder stick arming functionality, allowing pilots to arm/disarm the vehicle using rudder input on the RC transmitter. This provides an alternative to GCS-based arming for situations where reliable communication may not be available.

#### Arming Procedure Requirements

**Rudder Arming Conditions** (when enabled):
1. **Throttle Position**: Must be at zero ± deadzone (RCx_DZ)
2. **Rudder Input**: Right rudder for arming, left rudder for disarming  
3. **Hold Duration**: Maintain rudder position for configured time
4. **Safety Checks**: All enabled ARMING_CHECK validations must pass
5. **Mode Restrictions**: Vehicle-dependent mode limitations apply

#### Safety Considerations

**Value 0 (Disabled)**:
- **Safest Option**: Prevents accidental arming from RC input
- **GCS Required**: Arming only possible through ground control station
- **Emergency Risk**: No manual arming if GCS communication fails

**Value 1 (ArmingOnly)**:
- **Arm Only**: Rudder can arm but not disarm the vehicle
- **Disarm Safety**: Prevents accidental disarming during flight
- **Manual Override**: Requires GCS or other method for disarming

**Value 2 (ArmOrDisarm)**:
- **Full Control**: Complete arm/disarm capability via rudder
- **Convenience**: Pilot maintains full control without GCS dependency
- **Risk Factor**: Possible accidental disarming in flight if left rudder applied

#### Vehicle-Specific Restrictions

**ArduPlane**:
- **Default**: ArmingOnly (safer for fixed-wing operations)
- **Mode Restrictions**: Arming prevented in certain auto-throttle modes
- **Throttle Integration**: Works with fixed-wing throttle management

**ArduCopter/ArduRover**:
- **Default**: ArmOrDisarm (operational convenience)
- **Mode Safety**: Automatic restrictions in autonomous modes
- **Emergency Considerations**: Maintains manual override capability

#### Configuration Examples

```
# Maximum safety (GCS arming only)
ARMING_RUDDER = 0

# Arm via rudder, disarm via GCS (recommended for planes)
ARMING_RUDDER = 1

# Full rudder control (convenient for multirotors)
ARMING_RUDDER = 2
```

#### Parameter Interactions

- **RCx_DZ**: Defines throttle deadzone for arming validation
- **ARMING_CHECK**: All enabled checks must pass before rudder arming
- **Flight Mode**: Some modes prevent rudder arming for safety

---

## Mission Requirements

### ARMING_MIS_ITEMS

**Display Name**: Required mission items  
**Parameter Type**: Bitmask (AP_Int32)  
**Default Value**: 0 (No requirements)  
**Vehicle Compatibility**: All vehicles  

#### Description

Bitmask specifying which mission command types must be present in the loaded mission before the vehicle can be armed. This ensures critical mission elements are planned before autonomous operation begins.

#### Mission Item Requirements

| Bit | Value | Mission Item | Safety Purpose |
|-----|-------|--------------|----------------|
| 0 | 1 | **Land Command** | Ensures planned landing procedure |
| 1 | 2 | **VTOL Land** | Vertical landing for VTOL aircraft |
| 2 | 4 | **DO_LAND_START** | Landing approach sequence initiation |
| 3 | 8 | **Takeoff** | Planned takeoff procedure |
| 4 | 16 | **VTOL Takeoff** | Vertical takeoff for VTOL aircraft |
| 5 | 32 | **Rally Point** | Emergency alternate landing location |
| 6 | 64 | **Return to Launch** | Autonomous return capability |

#### Safety Implications

**Mission Validation Benefits**:
- **Operational Safety**: Ensures complete mission planning including emergency procedures
- **Autonomous Capability**: Validates that vehicle can complete full autonomous cycle
- **Emergency Preparedness**: Requires planning for abnormal situations and recovery

**Common Requirements**:
- **Survey Missions**: Typically require Land + Rally Point (33)
- **Transport Missions**: Require Takeoff + Land + RTL (73)  
- **VTOL Operations**: Require VTOL Takeoff + VTOL Land (18)

#### Configuration Examples

```
# No mission requirements (manual flight)
ARMING_MIS_ITEMS = 0

# Basic autonomous mission (takeoff, land, rally)
ARMING_MIS_ITEMS = 41  # Takeoff + Land + Rally (8 + 1 + 32)

# Complete autonomous capability
ARMING_MIS_ITEMS = 73  # Takeoff + Land + RTL (8 + 1 + 64)

# VTOL mission requirements  
ARMING_MIS_ITEMS = 19  # VTOL Takeoff + VTOL Land + Land (16 + 2 + 1)
```

#### Parameter Interactions

- **ARMING_CHECK bit 14 (Mission)**: Must be enabled for mission validation
- **Mission planning software**: Must support required command types
- **Vehicle capabilities**: Mission items must match vehicle type and configuration

---

## System Options

### ARMING_OPTIONS

**Display Name**: Arming options  
**Parameter Type**: Bitmask (AP_Int32)  
**Default Value**: 0 (No special options)  
**Vehicle Compatibility**: All vehicles  

#### Description

Bitmask controlling special arming system behaviors and user interface modifications. These options modify how the arming system interacts with operators and other systems.

#### Available Options

| Bit | Value | Option | Purpose | Safety Impact |
|-----|-------|--------|---------|---------------|
| 0 | 1 | **Disable prearm display** | Suppress prearm status messages | Reduced operator awareness |
| 1 | 2 | **Do not send status text on state change** | Suppress arm/disarm notifications | Reduced operational feedback |

#### Option Details

**Disable Prearm Display (Bit 0)**:
- **Purpose**: Reduces message traffic for systems with limited bandwidth
- **Safety Risk**: Operators may not receive critical safety warnings
- **Use Cases**: Automated systems, bandwidth-constrained telemetry
- **Recommendation**: Use only when alternative status monitoring exists

**Disable Status Text on State Change (Bit 1)**:
- **Purpose**: Prevents automatic status messages during arm/disarm events  
- **Safety Risk**: Reduced confirmation of arming state changes
- **Use Cases**: Custom status reporting, message filtering systems
- **Recommendation**: Ensure alternative state confirmation mechanisms

#### Configuration Examples

```
# Standard configuration (all status messages enabled)
ARMING_OPTIONS = 0

# Suppress prearm displays only
ARMING_OPTIONS = 1

# Suppress all automatic status messages
ARMING_OPTIONS = 3  # Both options enabled (1 + 2)
```

#### Parameter Interactions

- **GCS message filtering**: Affects which messages reach ground control station
- **Telemetry bandwidth**: May impact overall telemetry performance
- **Status monitoring**: Alternative monitoring may be required

### ARMING_CRSDP_IGN

**Display Name**: Disable CrashDump Arming check  
**Parameter Type**: Boolean (AP_Int8)  
**Default Value**: 0 (Crash dump check active)  
**Values**: 0 = Active, 1 = Deactivated  
**Vehicle Compatibility**: All vehicles (when crash dump feature enabled)  

#### Description

Controls whether the presence of crash dump data prevents vehicle arming. Crash dumps indicate previous critical software failures that resulted in automatic system reboots.

#### Critical Safety Warning

> **⚠️ EXTREME CAUTION**: Setting this parameter to 1 acknowledges that the vehicle has experienced a critical software failure and may be unsafe to operate.

#### Crash Dump Implications

**When Crash Dump Present**:
- **Indicates**: Previous critical software failure or system crash
- **Contains**: Diagnostic information about the failure
- **Safety Risk**: Underlying software issue may persist
- **Recommendation**: Contact ArduPilot support team for analysis

#### Usage Guidelines

**Value 0 (Recommended)**:
- **Default Behavior**: Prevents arming when crash dump exists
- **Safety Approach**: Forces investigation of system failures
- **Operational Impact**: May prevent flight until issue resolved

**Value 1 (Use with extreme caution)**:
- **Override**: Allows arming despite crash dump presence
- **Risk Acceptance**: Acknowledges potential for repeated failure
- **Documentation**: Requires full understanding of risks
- **Support**: Should involve ArduPilot development team consultation

#### Configuration Examples

```
# Safe default (recommended)
ARMING_CRSDP_IGN = 0

# Override crash dump check (emergency/development only)
ARMING_CRSDP_IGN = 1
```

#### Parameter Interactions

- **ARMING_CHECK**: Crash dump validation occurs regardless of other check settings
- **Log analysis tools**: Crash dump data provides diagnostic information
- **Support procedures**: ArduPilot team can analyze crash dump content

---

## Location Requirements

### ARMING_NEED_LOC

**Display Name**: Require vehicle location  
**Parameter Type**: Boolean (AP_Enum<RequireLocation>)  
**Default Value**: 0 (Location not required)  
**Vehicle Compatibility**: Copter, Rover  
**Availability**: Only shown on Copter and Rover platforms  

#### Description

Requires the vehicle to have an absolute position fix before allowing arming. This ensures the vehicle knows its location for navigation, Return-to-Launch functionality, and geofencing operations.

#### Safety Implications

**Location Requirements Benefits**:
- **Return-to-Launch**: Guarantees vehicle can navigate back to launch point
- **Geofencing**: Enables boundary enforcement and breach detection  
- **Navigation Accuracy**: Ensures position-based autonomous flight modes work correctly
- **Emergency Procedures**: Provides known reference point for emergency recovery

#### Location Validation Criteria

**Position Requirements**:
- **GPS Lock**: Valid 3D GPS position with adequate satellite count
- **Accuracy**: Position accuracy within acceptable thresholds
- **Home Position**: Successful home position recording
- **Coordinate System**: Valid lat/lon coordinates in WGS84 datum

#### Configuration Guidelines

**Value 0 (Location Not Required)**:
- **Use Cases**: Manual flight, indoor operations, GPS-denied environments
- **Limitations**: RTL and position-based modes may not function
- **Risk**: Vehicle may not return automatically if communication lost

**Value 1 (Require Location)**:
- **Use Cases**: Autonomous operations, outdoor navigation, safety-critical missions
- **Benefits**: Full navigation capability, emergency return functionality
- **Requirements**: GPS lock and home position before arming allowed

#### Vehicle-Specific Behavior

**ArduCopter**:
- **Position Hold**: Ensures Loiter and other position modes work correctly
- **RTL Capability**: Guarantees return-to-launch functionality
- **Failsafe Integration**: Enables GPS-based failsafe recovery

**ArduRover**:
- **Waypoint Navigation**: Ensures autonomous navigation capability
- **Geofencing**: Enables boundary monitoring and enforcement
- **Path Planning**: Supports complex mission execution

#### Configuration Examples

```
# Allow arming without GPS (manual flight only)
ARMING_NEED_LOC = 0

# Require GPS lock before arming (recommended for autonomous operations)
ARMING_NEED_LOC = 1
```

#### Parameter Interactions

- **ARMING_CHECK bit 3 (GPS)**: GPS checks must be enabled for location validation
- **GPS_TYPE**: GPS receiver must be configured and functional
- **EKF settings**: Navigation filter must achieve position solution
- **Home position**: Must be successfully recorded before arming

---

## Parameter Interaction Matrix

Understanding how arming parameters interact is crucial for safe and effective configuration:

| Primary Parameter | Affected By | Affects | Safety Impact |
|------------------|-------------|---------|---------------|
| **ARMING_REQUIRE** | None | PWM output, check validation | Critical |
| **ARMING_CHECK** | None | All safety validations | Critical |  
| **ARMING_ACCTHRESH** | ARMING_CHECK bit 4 | IMU validation | High |
| **ARMING_MAGTHRESH** | ARMING_CHECK bit 2 | Compass validation | High |
| **ARMING_RUDDER** | Flight mode, throttle position | Arming method availability | Medium |
| **ARMING_MIS_ITEMS** | ARMING_CHECK bit 14 | Mission validation | Medium |
| **ARMING_OPTIONS** | None | User interface behavior | Low |
| **ARMING_NEED_LOC** | ARMING_CHECK bit 3 | Location-based features | High |

## Safety Checklist

Before modifying any arming parameters:

- [ ] **Understand Safety Implications**: Review all safety warnings for the parameter
- [ ] **Test in Safe Environment**: Validate changes in controlled conditions
- [ ] **Document Changes**: Record parameter modifications and rationale
- [ ] **Verify Interactions**: Check how changes affect other safety systems
- [ ] **Emergency Procedures**: Ensure emergency disarm capability remains functional
- [ ] **Backup Configuration**: Save working parameter set before modifications
- [ ] **Operational Testing**: Validate all required flight modes still function

## Common Configuration Patterns

### Standard Safe Configuration
```
ARMING_REQUIRE = 1      # Standard PWM behavior
ARMING_CHECK = 1        # All safety checks enabled  
ARMING_ACCTHRESH = 0.75 # Default accelerometer threshold
ARMING_MAGTHRESH = 100  # Default compass threshold
ARMING_RUDDER = 1       # Arm-only via rudder (planes) or 2 (others)
ARMING_MIS_ITEMS = 0    # No mission requirements
ARMING_OPTIONS = 0      # All status messages enabled
ARMING_NEED_LOC = 1     # Require GPS (if available)
```

### Development/Testing Configuration  
```
ARMING_REQUIRE = 1      # Maintain motor control
ARMING_CHECK = 152      # Critical checks only (INS+Battery+Voltage+RC)
ARMING_ACCTHRESH = 1.25 # Relaxed for test hardware
ARMING_MAGTHRESH = 150  # Tolerant of interference
ARMING_RUDDER = 2       # Full rudder control
ARMING_MIS_ITEMS = 0    # No mission requirements
ARMING_OPTIONS = 1      # Suppress prearm displays
ARMING_NEED_LOC = 0     # Allow indoor testing
```

### Emergency/Recovery Configuration
```
ARMING_REQUIRE = 1      # Maintain some safety
ARMING_CHECK = 400      # Minimal critical checks (INS+Battery+Voltage)
ARMING_ACCTHRESH = 2.0  # Very relaxed threshold
ARMING_MAGTHRESH = 0    # Disable compass check
ARMING_RUDDER = 2       # Full manual control
ARMING_MIS_ITEMS = 0    # No mission requirements
ARMING_OPTIONS = 3      # Suppress all messages
ARMING_NEED_LOC = 0     # Allow without GPS
```

## Support and Documentation

- **ArduPilot Documentation**: [ardupilot.org/copter/docs/arming](https://ardupilot.org/copter/docs/arming)
- **Parameter Reference**: [ardupilot.org/copter/docs/parameters](https://ardupilot.org/copter/docs/parameters)
- **Community Support**: [discuss.ardupilot.org](https://discuss.ardupilot.org)
- **Issue Reporting**: [github.com/ArduPilot/ardupilot/issues](https://github.com/ArduPilot/ardupilot/issues)

---

*This documentation is part of the ArduPilot comprehensive documentation initiative. For the most current parameter information, always reference the latest firmware source code and official ArduPilot documentation.*