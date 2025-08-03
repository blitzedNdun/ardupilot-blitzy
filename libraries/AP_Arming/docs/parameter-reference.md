# AP_Arming Parameter Reference

## Overview

The AP_Arming subsystem provides comprehensive safety checks and arming control for autonomous vehicles. This parameter reference documents all configurable aspects of the arming system, including safety thresholds, check configurations, and regulatory compliance considerations.

**Critical Safety Notice**: The arming system is the primary safety gatekeeper for autonomous vehicle operations. Improper configuration of these parameters can result in vehicle crashes, property damage, or injury. Always understand the safety implications before modifying these parameters.

## System Architecture

The arming system performs multi-layered safety validation:

1. **Pre-arm Checks**: Comprehensive system validation before arming is permitted
2. **Arm Checks**: Final validation performed during the arming process
3. **Runtime Monitoring**: Continuous safety monitoring during armed operations
4. **Failsafe Integration**: Coordination with vehicle failsafe systems

Source: `/libraries/AP_Arming/AP_Arming.cpp`, `/libraries/AP_Arming/AP_Arming.h`

## Core Parameters

### ARMING_REQUIRE

**Description**: Controls fundamental arming behavior and motor output when disarmed.

**Parameter Details**:
- **Type**: Enumerated Integer
- **Default**: 1 (Yes - minimum PWM when disarmed)
- **Storage**: EEPROM persistent

**Vehicle-Specific Behavior**:

#### Fixed-Wing Aircraft (Plane)
| Value | Behavior | Safety Implications |
|-------|----------|-------------------|
| `0` | Disabled - arm immediately | **DANGER**: No safety checks, immediate arming |
| `1` | Minimum PWM when disarmed | **RECOMMENDED**: Maintains actuator position feedback |
| `2` | Zero PWM when disarmed | **CAUTION**: Loss of servo position feedback |

**Special Considerations**:
- ICE (Internal Combustion Engine) aircraft always receive THR_MIN when disarmed if ICE_OPTIONS throttle-while-disarmed is enabled
- Arming blocked until all mandatory checks and ARMING_CHECK items are satisfied

#### Ground Vehicles (Rover)
| Value | Behavior | Safety Implications |
|-------|----------|-------------------|
| `0` | No requirements - arm immediately | **DANGER**: Bypasses all safety checks |
| `1` | Standard arming with checks | **RECOMMENDED**: Full safety validation |
| `3` | Auto-arm once after checks pass | **CAUTION**: Automatic arming behavior |

**Critical Safety Notes**:
- Setting to `0` removes all safety protections - use only for testing
- Value `3` requires reboot when changing TO this setting
- Always verify proper actuator response after changing this parameter

**Regulatory Compliance**: Commercial operations typically require value `1` or `2` to maintain operational safety standards.

Source: `AP_Arming.cpp:116-125`

---

### ARMING_ACCTHRESH

**Description**: Accelerometer consistency threshold for detecting hardware failures or calibration errors.

**Parameter Details**:
- **Type**: Float
- **Units**: m/s/s (meters per second squared)
- **Range**: 0.25 - 3.0
- **Default**: 0.75
- **Precision**: 0.01 m/s/s

**Safety Implementation**:
The system compares accelerometer readings between multiple IMU units to detect:
- Hardware failures in accelerometer sensors
- Calibration errors between IMU units
- Mounting vibration or mechanical issues
- Temperature-dependent sensor drift

**Threshold Guidelines**:
| Threshold | Use Case | Risk Level |
|-----------|----------|------------|
| `0.25` | High-precision applications | **STRICT**: May cause false failures |
| `0.75` | **Standard operations** | **BALANCED**: Recommended default |
| `1.50` | Vibration-prone platforms | **PERMISSIVE**: Higher failure tolerance |
| `3.00` | Development/testing only | **DANGER**: May miss real failures |

**Tuning Considerations**:
- Lower values provide stricter safety but may cause false failures on vibration-prone vehicles
- Higher values may miss genuine accelerometer failures
- Consider vehicle dynamics and expected accelerations during operation
- Monitor IMU health during flight testing when adjusting this parameter

**Failure Symptoms**:
- Pre-arm failure: "Accelerometers inconsistent"
- Multiple IMU systems required for this check to function
- Check passes only when all accelerometers agree within threshold

**Safety Range Validation**: 
- Minimum: 0.25 m/s/s (prevents overly restrictive checking)
- Maximum: 3.0 m/s/s (prevents unsafe acceleration tolerance)
- System constant: `AP_ARMING_ACCEL_ERROR_THRESHOLD = 0.75f`

Source: `AP_Arming.cpp:129-135`, safety thresholds at line 78

---

### ARMING_RUDDER

**Description**: Configures rudder stick arming and disarming functionality.

**Parameter Details**:
- **Type**: Enumerated Integer  
- **Default**: Vehicle-dependent (Plane: 1, Others: 2)
- **Frame Compatibility**: Plane, Rover, Copter, Tricopter, Helicopter, Blimp

**Configuration Options**:
| Value | Mode | Arming | Disarming | Security Level |
|-------|------|--------|-----------|----------------|
| `0` | Disabled | ❌ | ❌ | **HIGHEST**: GCS/switch only |
| `1` | Arm Only | ✅ | ❌ | **HIGH**: Rudder arm, switch disarm |
| `2` | Arm/Disarm | ✅ | ✅ | **STANDARD**: Full rudder control |

**Vehicle-Specific Defaults**:
- **Fixed-Wing (Plane)**: Default `1` (Arm Only) - prevents accidental disarm during flight
- **All Other Vehicles**: Default `2` (Arm/Disarm) - full rudder control available

**Safety Requirements**:
- **Throttle Position**: Must be at zero ± deadzone (RCx_DZ parameter)
- **Mode Restrictions**: Certain flight modes prevent rudder arming for safety
- **Gesture Recognition**: Right rudder for arm, left rudder for disarm
- **Timeout Protection**: Gesture must be held for configured duration

**Security Implications**:
| Setting | Risk Level | Mitigation |
|---------|------------|------------|
| Disabled | **LOW** | Requires authenticated GCS commands or physical switch |
| Arm Only | **MEDIUM** | Prevents accidental disarm but allows unauthorized arming |
| Arm/Disarm | **HIGH** | Full control via RC input - ensure secure RC link |

**Operational Considerations**:
- Auto-throttle modes may prevent rudder arming for safety
- Consider disabling in high-security environments
- Test rudder arming/disarming during initial vehicle setup
- Ensure RC failsafe configuration is compatible with rudder arming

**Regulatory Compliance**: Some commercial operations prohibit rudder arming to prevent unauthorized activation.

Source: `AP_Arming.cpp:140-150`, defaults at lines 82-86

---

### ARMING_MIS_ITEMS

**Description**: Bitmask specifying required mission items that must be present for arming.

**Parameter Details**:
- **Type**: 32-bit Bitmask
- **Default**: 0 (no requirements)
- **Range**: 0 - 127 (bits 0-6 defined)

**Mission Item Requirements**:
| Bit | Value | Mission Item | Use Case |
|-----|-------|--------------|----------|
| 0 | 1 | Land | Fixed-wing landing sequences |
| 1 | 2 | VTOL Land | Vertical landing for VTOL aircraft |
| 2 | 4 | DO_LAND_START | Approach pattern initiation |
| 3 | 8 | Takeoff | Automated takeoff sequences |
| 4 | 16 | VTOL Takeoff | Vertical takeoff for VTOL aircraft |
| 5 | 32 | Rally Point | Emergency diversion points |
| 6 | 64 | RTL (Return to Launch) | Emergency return capability |

**Common Configurations**:
| Value | Required Items | Application |
|-------|----------------|-------------|
| `0` | None | **Manual flight operations** |
| `72` | GPS + Rally Point | **Basic autonomous operations** |
| `96` | Rally + RTL | **Emergency planning required** |
| `127` | All items | **Full autonomous mission planning** |

**Safety Implications**:
- Ensures emergency procedures are planned before flight
- Prevents autonomous operations without proper contingency planning
- Rally points provide emergency landing alternatives
- RTL capability ensures vehicle can return home automatically

**Mission Validation Process**:
1. Mission uploaded and stored in EEPROM
2. Mission parser validates all required items are present
3. Pre-arm check fails if any required items are missing
4. Mission items must be properly formatted and geographically valid

**Regulatory Considerations**:
- Commercial operations may require specific mission items (RTL, Rally Points)
- Beyond Visual Line of Sight (BVLOS) operations typically require comprehensive mission planning
- Emergency planning requirements vary by jurisdiction

Source: `AP_Arming.cpp:152-157`, validation in mission check functions

---

### ARMING_CHECK

**Description**: Primary bitmask controlling which safety checks are performed before arming.

**Parameter Details**:
- **Type**: 32-bit Bitmask
- **Default**: 1 (All checks enabled)
- **Range**: 0 - 1048575 (bits 0-19 defined)

**Safety Check Categories**:
| Bit | Value | Check | Critical Level | Description |
|-----|-------|-------|----------------|-------------|
| 0 | 1 | **All** | **CRITICAL** | Enables all other checks |
| 1 | 2 | Barometer | **HIGH** | Altitude sensor validation |
| 2 | 4 | Compass | **HIGH** | Magnetic heading accuracy |
| 3 | 8 | GPS Lock | **CRITICAL** | Position fix validation |
| 4 | 16 | INS | **CRITICAL** | Inertial sensor consistency |
| 5 | 32 | Parameters | **MEDIUM** | Configuration validation |
| 6 | 64 | RC Channels | **HIGH** | Radio control validation |
| 7 | 128 | Board Voltage | **HIGH** | Power system stability |
| 8 | 256 | Battery Level | **CRITICAL** | Power capacity validation |
| 9 | 512 | Airspeed* | **MEDIUM** | Airspeed sensor (planes only) |
| 10 | 1024 | Logging | **MEDIUM** | Data recording capability |
| 11 | 2048 | Safety Switch | **HIGH** | Hardware safety interlock |
| 12 | 4096 | GPS Config | **MEDIUM** | GPS configuration validation |
| 13 | 8192 | System | **HIGH** | General system health |
| 14 | 16384 | Mission | **MEDIUM** | Mission validity (if loaded) |
| 15 | 32768 | Rangefinder | **MEDIUM** | Distance sensor validation |
| 16 | 65536 | Camera | **LOW** | Camera system status |
| 17 | 131072 | Aux Auth | **HIGH** | External authorization |
| 18 | 262144 | Visual Odometry | **MEDIUM** | Visual navigation system |
| 19 | 524288 | FFT | **LOW** | Vibration analysis system |

*Airspeed check only available on Plane vehicles

**Critical Safety Guidelines**:

⚠️ **NEVER set to 0 except for controlled testing** - This removes ALL safety protections

**Recommended Configurations**:
| Use Case | Value | Checks Enabled | Risk Level |
|----------|-------|----------------|------------|
| **Production Operations** | `1` | All checks | **SAFEST** |
| **GPS-denied Operations** | `1017` | All except GPS lock | **MODERATE** |
| **Development Testing** | `72` | GPS + Battery only | **HIGH RISK** |
| **Emergency Override** | `256` | Battery only | **DANGEROUS** |

**Check Implementation Details**:

#### GPS Lock Check (Bit 3)
- Requires minimum 6 satellites for 3D fix
- HDOP (Horizontal Dilution of Precision) < 2.0
- Position accuracy better than 10 meters
- Validates GPS configuration parameters

#### INS Check (Bit 4) 
- Accelerometer consistency within ARMING_ACCTHRESH
- Gyroscope calibration and stability
- IMU temperature stabilization (if equipped with heater)
- Multi-IMU cross-validation

#### Battery Check (Bit 8)
- Voltage above minimum threshold (configurable in battery monitor)
- Current sensor validation (if equipped)
- Battery capacity estimation
- Power module communication

**Safety Override Procedures**:
When checks fail, the system provides detailed error messages. Override procedures:
1. **Identify root cause** - Never ignore persistent failures
2. **Fix underlying issue** - Replace faulty hardware or correct configuration
3. **Temporary bypass** - Only for controlled testing environments
4. **Document decisions** - Maintain flight operations log

**Regulatory Compliance**:
- Commercial operations typically require ALL checks enabled
- Some jurisdictions mandate specific safety checks
- Insurance requirements may specify minimum safety configurations
- Maintenance logs should document any check modifications

**Performance Impact**:
- All checks execute in <1 second on modern flight controllers
- Failed checks prevent arming but don't affect flight performance
- Checks run continuously, providing real-time health monitoring

Source: `AP_Arming.cpp:159-165`, Check enum definitions at lines 24-46

---

### ARMING_OPTIONS

**Description**: Advanced options for modifying arming system behavior and messaging.

**Parameter Details**:
- **Type**: 32-bit Bitmask
- **Default**: 0 (all options disabled)
- **Range**: 0 - 3 (bits 0-1 defined)

**Available Options**:
| Bit | Value | Option | Effect | Use Case |
|-----|-------|--------|--------|----------|
| 0 | 1 | Disable Prearm Display | Suppresses prearm status messages | Reduces telemetry traffic |
| 1 | 2 | Disable Statustext on State Change | Suppresses arm/disarm notifications | Silent operations |

**Option Details**:

#### Disable Prearm Display (Bit 0)
- **Purpose**: Reduces telemetry bandwidth usage
- **Effect**: Stops periodic prearm failure messages to ground control station
- **Safety Impact**: Operators lose automatic status updates
- **Recommended**: Only for bandwidth-constrained operations
- **Alternative**: Monitor arming status through other telemetry

#### Disable Statustext on State Change (Bit 1)  
- **Purpose**: Prevents arm/disarm notifications
- **Effect**: No "Armed" or "Disarmed" messages sent to GCS
- **Safety Impact**: Reduces situational awareness
- **Recommended**: Stealth operations or automated systems
- **Caution**: Ensure alternative state monitoring is available

**Configuration Examples**:
| Value | Configuration | When to Use |
|-------|---------------|-------------|
| `0` | **Default behavior** | Normal operations |
| `1` | Quiet prearm checks | Limited telemetry bandwidth |
| `2` | Silent state changes | Stealth operations |
| `3` | All options enabled | Minimal status messaging |

**Safety Considerations**:
- These options reduce operator awareness of system status
- Ensure alternative monitoring methods are available
- Consider impact on mission safety and crew coordination
- May affect ground control station alarm systems

**Integration with Ground Control Stations**:
- Mission Planner: May show fewer status updates
- QGroundControl: Reduced prearm feedback
- Custom GCS: May need alternative status polling

Source: `AP_Arming.cpp:167-172`, Option enum at lines 155-158

---

### ARMING_MAGTHRESH

**Description**: Magnetic field strength validation threshold compared to Earth's magnetic model.

**Parameter Details**:
- **Type**: 16-bit Integer
- **Units**: milliGauss (mGauss)
- **Range**: 0 - 500
- **Default**: 100
- **Disable**: Set to 0

**Magnetic Field Validation**:
The system validates compass readings against the International Geomagnetic Reference Field (IGRF) model:

**Expected Values**:
- **Nominal Field Strength**: 530 mGauss (global average)
- **Acceptable Range**: 185 - 875 mGauss (35% - 165% of nominal)
- **Validation Method**: X/Y axes use MAGTHRESH, Z axis uses 2×MAGTHRESH

**Threshold Guidelines**:
| Value | Sensitivity | Use Case | Risk Level |
|-------|-------------|----------|------------|
| `0` | **Disabled** | Testing/emergency | **HIGH** - No magnetic validation |
| `50` | **Very Strict** | Precision navigation | **LOW** - May cause false failures |
| `100` | **Standard** | Normal operations | **BALANCED** - Recommended |
| `200` | **Permissive** | Magnetic interference areas | **MEDIUM** - Reduced protection |
| `500` | **Very Loose** | Development only | **HIGH** - May miss real issues |

**Failure Conditions**:
The compass check fails when:
- Magnetic field strength deviates more than threshold from expected IGRF value
- Significant interference from nearby metal objects
- Compass calibration errors or hardware failures
- Operating at extreme latitudes where IGRF model accuracy decreases

**Geographic Considerations**:
| Location | Expected Strength | Recommended Threshold |
|----------|------------------|---------------------|
| **Equatorial Regions** | ~250 mGauss | 100 mGauss |
| **Mid Latitudes** | ~500 mGauss | 100 mGauss |
| **Polar Regions** | ~650 mGauss | 150 mGauss |
| **Magnetic Anomalies** | Variable | 200+ mGauss |

**Safety Implementation**:
- Detects compass interference before flight
- Validates compass calibration quality  
- Prevents navigation errors due to magnetic disturbances
- Cross-validates multiple compass units (if equipped)

**Troubleshooting Failed Checks**:
1. **Recalibrate Compass**: Perform full 3D calibration away from interference
2. **Check Environment**: Move away from vehicles, power lines, metal structures
3. **Verify Installation**: Ensure compass is properly mounted and oriented
4. **Update IGRF**: Ensure firmware has current magnetic model
5. **Consider Geography**: Adjust threshold for extreme latitudes

**System Constants**:
- `AP_ARMING_COMPASS_MAGFIELD_EXPECTED = 530` (nominal strength)
- `AP_ARMING_COMPASS_MAGFIELD_MIN = 185` (minimum acceptable)
- `AP_ARMING_COMPASS_MAGFIELD_MAX = 875` (maximum acceptable)
- `AP_ARMING_MAGFIELD_ERROR_THRESHOLD = 100` (default threshold)

Source: `AP_Arming.cpp:174-180`, constants at lines 74-76

---

### ARMING_CRSDP_IGN (Crashdump Ignore)

**Description**: Acknowledges crashdump data presence and allows arming despite critical software failures.

⚠️ **EXTREME CAUTION**: This parameter should only be modified by advanced users who fully understand the safety implications.

**Parameter Details**:
- **Type**: 8-bit Integer
- **Values**: 0 (Active check) or 1 (Ignore crashdump)
- **Default**: 0
- **Availability**: Only when `AP_ARMING_CRASHDUMP_ACK_ENABLED` is compiled

**Safety Critical Information**:
Crashdump data indicates the flight controller experienced a **critical software failure** resulting in emergency reboot. The presence of crashdump data means:
- The firmware crashed unexpectedly during operation
- System stability is compromised
- The vehicle may be unsafe to operate
- Diagnostic information is available for analysis

**When Crashdump Data is Present**:
1. **DO NOT FLY** until the cause is identified and resolved
2. **Contact ArduPilot Support** for crashdump analysis
3. **Document the failure** including conditions when crash occurred
4. **Update firmware** if a fix is available
5. **Replace hardware** if hardware failure is suspected

**Parameter Usage**:
| Value | Effect | Safety Level | When to Use |
|-------|--------|--------------|-------------|
| `0` | **Arming blocked** | **SAFE** | **ALWAYS** - Forces crash investigation |
| `1` | **Allows arming** | **DANGEROUS** | Only after expert analysis |

**Automatic Reset Behavior**:
- Parameter automatically resets to `0` when crashdump data is cleared
- Ensures users must acknowledge each new crash occurrence
- Prevents accidental override of crash detection

**Crashdump Analysis Process**:
1. **Extract crashdump data** using ground control station or log analysis tools
2. **Identify crash cause** - software bug, hardware failure, configuration error
3. **Implement resolution** - firmware update, hardware replacement, configuration fix
4. **Test resolution** in controlled environment
5. **Only then consider** setting parameter to 1 if absolutely necessary

**Legal and Insurance Implications**:
- Operating with known crashdump data may void insurance coverage
- Commercial operations may violate safety regulations
- Accident investigations will consider crashdump acknowledgment
- Documentation requirements may apply

**Development and Testing Exception**:
In controlled test environments only:
- Parameter may be set to 1 for crashdump reproduction testing
- Vehicle must not carry payloads or operate over populated areas
- Test flights should be minimal duration at safe altitudes
- Complete documentation of test rationale required

Source: `AP_Arming.cpp:182-189`, implementation at lines 250-261

---

### ARMING_NEED_LOC (Require Location)

**Description**: Requires absolute position fix before allowing vehicle arming.

**Parameter Details**:
- **Type**: Enumerated Integer
- **Values**: 0 (No requirement) or 1 (Require location)
- **Default**: 0 (vehicle-dependent)
- **Availability**: Copter, Helicopter, and Rover vehicles only

**Location Requirements**:
When enabled, the system requires:
- Valid GPS 3D position fix
- Position accuracy better than system threshold
- HDOP (Horizontal Dilution of Precision) within acceptable limits
- Stable position hold capability

**Vehicle-Specific Behavior**:
| Vehicle Type | Default | Rationale |
|--------------|---------|-----------|
| **Multirotors** | 0 | Can operate in GPS-denied environments |
| **Helicopters** | 0 | Manual flight capability without GPS |
| **Rovers** | 0 | May operate in indoor/GPS-denied areas |
| **Fixed-Wing** | N/A | Parameter not available |

**Configuration Options**:
| Value | Requirement | Use Case | Safety Level |
|-------|-------------|----------|--------------|
| `0` | **No location required** | Indoor flight, GPS-denied operations | **MEDIUM** |
| `1` | **Location required** | Outdoor autonomous operations | **HIGH** |

**Safety Benefits (When Enabled)**:
- **Return-to-Launch Capability**: Ensures vehicle can navigate home
- **Emergency Planning**: Guarantees known starting position for failsafes
- **Regulatory Compliance**: Meets requirements for tracked operations
- **Mission Safety**: Prevents autonomous flight without position reference

**Safety Risks (When Disabled)**:
- RTL (Return to Launch) may fail without known home position
- Emergency procedures may be compromised
- Position-based failsafes (geofence, altitude limits) may not function
- Autonomous navigation modes unavailable

**Operational Considerations**:
- **GPS Acquisition Time**: May delay operations in cold start conditions
- **Indoor Operations**: Must be disabled for indoor flight
- **Backup Navigation**: Consider alternative positioning systems (visual odometry, optical flow)
- **Failsafe Configuration**: Ensure appropriate non-GPS failsafe behaviors

**Integration with Other Systems**:
- **Geofencing**: Requires position for boundary enforcement
- **Mission Planning**: Waypoint navigation needs absolute position reference
- **Emergency Procedures**: RTL and rally point navigation require location
- **Logging**: Position data improves post-flight analysis

**GPS Quality Requirements**:
When location is required, the system validates:
- Minimum satellite count (typically 6 or more)
- Position accuracy (HDOP < 2.0)
- 3D fix status (not 2D)
- GPS configuration consistency

Source: `AP_Arming.cpp:191-198`, defaults at lines 100-106

---

## Safety Thresholds and Constants

### Critical System Thresholds

These constants define fundamental safety limits built into the arming system:

| Constant | Value | Purpose | Safety Implication |
|----------|-------|---------|-------------------|
| `AP_ARMING_COMPASS_MAGFIELD_EXPECTED` | 530 mGauss | Global average magnetic field | Baseline for compass validation |
| `AP_ARMING_COMPASS_MAGFIELD_MIN` | 185 mGauss | Minimum acceptable field (35%) | Prevents operation with severe interference |
| `AP_ARMING_COMPASS_MAGFIELD_MAX` | 875 mGauss | Maximum acceptable field (165%) | Detects local magnetic anomalies |
| `AP_ARMING_BOARD_VOLTAGE_MAX` | 5.8V | Maximum safe board voltage | Protects against power supply overcharge |
| `AP_ARMING_ACCEL_ERROR_THRESHOLD` | 0.75 m/s/s | Default accelerometer threshold | Balances sensitivity with false alarms |
| `AP_ARMING_MAGFIELD_ERROR_THRESHOLD` | 100 mGauss | Default magnetic field threshold | Standard compass validation |
| `AP_ARMING_AHRS_GPS_ERROR_MAX` | 10 meters | Maximum AHRS-GPS position difference | Detects navigation system divergence |

Source: `AP_Arming.cpp:74-80`

### Timing and Display Constants

| Constant | Value | Purpose |
|----------|-------|---------|
| `PREARM_DISPLAY_PERIOD` | 30 seconds | Frequency of prearm status messages |
| `ARMING_IMMEDIATE_REPORT_DELAY` | 4 seconds | Delay for immediate error reporting |

Source: `AP_Arming.cpp:108-110`, implementation at lines 236-241

---

## Check Categories and Bitmask Reference

### Complete Check Enumeration

The following table provides the complete mapping of check categories with their implementation details:

| Check Name | Bit Position | Hex Value | Implementation Function | Dependencies |
|------------|--------------|-----------|------------------------|--------------|
| ALL | 0 | 0x00000001 | N/A (enables all others) | None |
| BARO | 1 | 0x00000002 | `barometer_checks()` | AP_Baro |
| COMPASS | 2 | 0x00000004 | `compass_checks()` | AP_Compass |
| GPS | 3 | 0x00000008 | `gps_checks()` | AP_GPS |
| INS | 4 | 0x00000010 | `ins_checks()` | AP_InertialSensor |
| PARAMETERS | 5 | 0x00000020 | Parameter validation | AP_Param |
| RC | 6 | 0x00000040 | `rc_calibration_checks()` | RC_Channel |
| VOLTAGE | 7 | 0x00000080 | `board_voltage_checks()` | HAL voltage monitoring |
| BATTERY | 8 | 0x00000100 | `battery_checks()` | AP_BattMonitor |
| AIRSPEED | 9 | 0x00000200 | `airspeed_checks()` | AP_Airspeed (Plane only) |
| LOGGING | 10 | 0x00000400 | `logging_checks()` | AP_Logger |
| SWITCH | 11 | 0x00000800 | `hardware_safety_check()` | HAL safety switch |
| GPS_CONFIG | 12 | 0x00001000 | GPS configuration validation | AP_GPS |
| SYSTEM | 13 | 0x00002000 | `system_checks()` | Multiple subsystems |
| MISSION | 14 | 0x00004000 | `mission_checks()` | AP_Mission |
| RANGEFINDER | 15 | 0x00008000 | `rangefinder_checks()` | AP_RangeFinder |
| CAMERA | 16 | 0x00010000 | `camera_checks()` | AP_Camera |
| AUX_AUTH | 17 | 0x00020000 | `aux_auth_checks()` | External authorization |
| VISION | 18 | 0x00040000 | `visodom_checks()` | AP_VisualOdom |
| FFT | 19 | 0x00080000 | Vibration analysis | AP_GyroFFT |
| OSD | 20 | 0x00100000 | `osd_checks()` | AP_OSD |

Source: `AP_Arming.h:24-46`, implementations throughout `AP_Arming.cpp`

---

## Regulatory Compliance and Certification

### Commercial Operations Requirements

**United States (FAA Part 107)**:
- Recommended: `ARMING_CHECK = 1` (all checks enabled)
- Required: `ARMING_REQUIRE ≠ 0` (safety checks mandatory)
- Battery monitoring must be functional for commercial operations

**European Union (EASA)**:
- Similar requirements to FAA with additional focus on:
  - Comprehensive pre-flight checks
  - Position accuracy requirements
  - Emergency procedure validation

**International Civil Aviation Organization (ICAO)**:
- Standardized safety requirements for UAS operations
- Pre-flight system validation mandatory
- Position monitoring for beyond visual line of sight operations

### Insurance and Risk Management

**Key Requirements**:
- Documentation of all parameter modifications
- Maintenance logs for safety system changes
- Operator training on safety system operation
- Regular validation of safety system functionality

**Risk Assessment Factors**:
- Payload value and criticality
- Operating environment (urban, rural, over people)
- Pilot experience and certification level
- Vehicle complexity and automation level

---

## Parameter Migration and Version Compatibility

### Version History

**ArduPilot 4.0+**:
- Introduction of ARMING_OPTIONS parameter
- Enhanced crashdump detection and acknowledgment
- Improved battery monitoring integration

**ArduPilot 4.1+**:
- Additional safety checks for camera and OSD systems
- Enhanced GPS configuration validation
- Improved visual odometry integration

**ArduPilot 4.2+**:
- FFT-based vibration monitoring integration
- Enhanced auxiliary authorization framework
- Improved regulatory compliance features

### Migration Considerations

**Parameter Schema Changes**:
- The AP_Param system automatically handles parameter migration
- Default values may change between versions - verify after updates
- Some parameters may be renamed or relocated

**Backward Compatibility**:
- Older parameter files generally compatible with newer firmware
- New safety features enabled by default for enhanced safety
- Custom configurations preserved through migration process

**Upgrade Recommendations**:
1. **Document current configuration** before firmware updates
2. **Verify parameter values** after migration
3. **Test all safety systems** in controlled environment
4. **Update ground control station** to match firmware version

---

## Troubleshooting Common Issues

### Pre-arm Check Failures

**"Accelerometers inconsistent"**:
- Check ARMING_ACCTHRESH setting (default 0.75)
- Verify IMU calibration status
- Inspect for vehicle vibration issues
- Ensure IMU temperature stabilization

**"Compass not healthy"**:
- Recalibrate compass away from interference
- Check ARMING_MAGTHRESH setting (default 100)
- Verify compass installation and orientation
- Update magnetic declination for location

**"GPS lock"**:
- Ensure clear sky view for GPS antenna
- Wait for sufficient satellite acquisition
- Check GPS configuration parameters
- Verify ARMING_NEED_LOC setting if applicable

**"Battery"**:
- Verify battery voltage and capacity
- Check battery monitor calibration
- Ensure proper battery connector seating
- Validate power module functionality

### Parameter Configuration Issues

**Cannot modify parameters**:
- Ensure vehicle is disarmed
- Check parameter access permissions
- Verify ground control station connection
- Consider safety switch position

**Parameters reset to default**:
- Check for parameter corruption
- Verify EEPROM/storage functionality
- Document custom configurations for backup
- Consider firmware compatibility issues

### Arming Method Issues

**Rudder arming not working**:
- Verify ARMING_RUDDER setting (0=disabled, 1=arm only, 2=arm/disarm)
- Check throttle position (must be zero ± deadzone)
- Ensure appropriate flight mode for rudder arming
- Verify RC calibration and stick endpoints

**GCS arming failures**:
- Check MAVLink connection and message flow
- Verify ground control station compatibility
- Ensure no pre-arm check failures
- Check for safety switch requirements

---

## Best Practices and Recommendations

### Safety Configuration Guidelines

**Production Operations**:
- Always use `ARMING_CHECK = 1` (all checks enabled)
- Set `ARMING_REQUIRE ≠ 0` to enforce safety checks
- Configure appropriate `ARMING_MAGTHRESH` for operating environment
- Enable `ARMING_NEED_LOC` for outdoor autonomous operations

**Development and Testing**:
- Document any safety check modifications
- Use staged approach when modifying safety parameters
- Test in controlled environments before operational use
- Maintain separate parameter sets for testing and production

**Maintenance and Updates**:
- Regular verification of safety system functionality
- Documentation of all parameter changes
- Backup of working configurations before modifications
- Training on safety system operation for all operators

### Performance Optimization

**Telemetry Bandwidth**:
- Consider `ARMING_OPTIONS` bit 0 for bandwidth-limited operations
- Balance safety messaging with communication constraints
- Monitor telemetry traffic during operations

**Startup Time Optimization**:
- Understand GPS acquisition time impacts
- Pre-warm IMU systems when equipped with heaters
- Plan for weather and environmental factors affecting sensors

**Reliability Enhancement**:
- Regular calibration of all sensors
- Monitoring of safety system trends over time
- Proactive replacement of aging components
- Environmental protection of critical sensors

---

## Summary

The AP_Arming parameter system provides comprehensive safety control for autonomous vehicle operations. Proper configuration of these parameters is essential for safe, reliable, and compliant operations. Always prioritize safety over convenience, and thoroughly understand the implications of any parameter modifications.

For additional support and detailed technical discussions, consult the ArduPilot community forums and official documentation at ardupilot.org.

**Critical Reminder**: The safety of vehicle operations depends on proper configuration and maintenance of the arming system. When in doubt, consult with experienced ArduPilot users or professional support services.