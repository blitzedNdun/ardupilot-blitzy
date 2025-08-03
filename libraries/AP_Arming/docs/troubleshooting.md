# AP_Arming Troubleshooting Guide

## Overview

The ArduPilot arming system provides comprehensive pre-flight safety checks to ensure vehicle readiness before enabling motor output. This guide helps diagnose and resolve common arming failures, safety check issues, and system configuration problems.

The arming system performs over 20 different categories of checks, from basic hardware validation to complex sensor fusion verification. Understanding these checks and their failure modes is essential for maintaining safe and reliable autonomous vehicle operations.

**Key Components:**
- **Pre-arm Checks**: Comprehensive validation performed before arming is allowed
- **Arm Checks**: Final validation performed during the arming sequence
- **Mandatory Checks**: Critical safety checks that cannot be bypassed
- **Configurable Checks**: Optional checks that can be enabled/disabled via parameters

## Arming System Architecture

### Check Categories

The arming system evaluates the following check categories:

| Check Category | Description | Critical Level | Parameter Control |
|---------------|-------------|----------------|-------------------|
| `ALL` | Master enable/disable for all checks | Critical | `ARMING_CHECK` bit 0 |
| `BARO` | Barometer health and calibration | High | `ARMING_CHECK` bit 1 |
| `COMPASS` | Magnetometer calibration and consistency | Critical | `ARMING_CHECK` bit 2 |
| `GPS` | GPS lock quality and configuration | Critical | `ARMING_CHECK` bit 3 |
| `INS` | IMU sensor health and calibration | Critical | `ARMING_CHECK` bit 4 |
| `PARAMETERS` | Parameter validation and consistency | Medium | `ARMING_CHECK` bit 5 |
| `RC` | RC input calibration and configuration | High | `ARMING_CHECK` bit 6 |
| `VOLTAGE` | Board and servo voltage validation | High | `ARMING_CHECK` bit 7 |
| `BATTERY` | Battery capacity and voltage checks | Critical | `ARMING_CHECK` bit 8 |
| `AIRSPEED` | Airspeed sensor validation (planes) | Medium | `ARMING_CHECK` bit 9 |
| `LOGGING` | Data logging system readiness | Medium | `ARMING_CHECK` bit 10 |
| `SWITCH` | Hardware safety switch status | Critical | `ARMING_CHECK` bit 11 |
| `GPS_CONFIG` | GPS configuration and setup | High | `ARMING_CHECK` bit 12 |
| `SYSTEM` | Core system health and performance | Critical | `ARMING_CHECK` bit 13 |
| `MISSION` | Mission validation and required items | Medium | `ARMING_CHECK` bit 14 |
| `RANGEFINDER` | Rangefinder sensor validation | Low | `ARMING_CHECK` bit 15 |

### Arming Methods

The system supports multiple arming methods with different validation requirements:

- **Rudder Arming**: Traditional stick-based arming (configurable via `ARMING_RUDDER`)
- **MAVLink Arming**: Ground control station commanded arming
- **AUX Switch Arming**: Dedicated RC switch for arming
- **Motor Test**: Special mode for motor testing
- **Scripting**: Lua script initiated arming
- **DDS**: ROS2/DDS commanded arming

## Common Failure Scenarios

### 1. GPS-Related Failures

#### "GPS 1: Bad fix"

**Symptoms:**
- Unable to arm vehicle
- GPS status shows "No Fix" or "2D Fix"
- Ground control station displays GPS error

**Diagnostic Steps:**
1. Check GPS antenna placement and orientation
2. Verify clear sky view (no obstructions)
3. Monitor GPS satellite count (minimum 6 required)
4. Check GPS module power and connections
5. Verify GPS protocol configuration

**Resolution:**
```
1. Wait for GPS to acquire 3D fix (typically 30-60 seconds)
2. Move to area with better sky visibility
3. Check GPS_TYPE parameter configuration
4. Verify GPS module wiring and power supply
5. Check for GPS antenna damage or interference
```

**Parameter Configuration:**
- `GPS_TYPE`: Must match GPS module type
- `GPS_AUTO_SWITCH`: Enable automatic GPS switching if multiple modules
- `GPS_MIN_DGPS`: Minimum differential GPS quality required

#### "GPS positions differ by X.Xm"

**Symptoms:**
- Multiple GPS modules show position disagreement
- Arming blocked with position difference error

**Diagnostic Steps:**
1. Check individual GPS module health
2. Verify GPS antenna separation and placement
3. Monitor GPS accuracy (HDOP/VDOP values)
4. Check for local interference sources

**Resolution:**
```
1. Increase separation between GPS antennas (minimum 30cm)
2. Check GPS antenna mounting (avoid metal interference)
3. Verify GPS module firmware versions match
4. Consider disabling GPS blending if persistent issues
5. Check GPS_AUTO_SWITCH parameter settings
```

#### "AHRS: waiting for home"

**Symptoms:**
- GPS has good fix but home position not set
- Extended delay before arming possible

**Diagnostic Steps:**
1. Verify GPS provides valid position
2. Check AHRS initialization status
3. Monitor EKF convergence

**Resolution:**
```
1. Wait for AHRS to complete initialization (typically 10-30 seconds)
2. Ensure vehicle is stationary during initialization
3. Check EKF_TYPE parameter configuration
4. Verify compass calibration if EKF fails to converge
```

### 2. Compass/Magnetometer Failures

#### "Compass not healthy"

**Symptoms:**
- Compass fails health checks
- Heading information unreliable
- EKF navigation degraded

**Diagnostic Steps:**
1. Check compass module connections
2. Verify compass power supply
3. Monitor compass data for stuck values
4. Check for electromagnetic interference

**Resolution:**
```
1. Power cycle flight controller
2. Check I2C bus integrity and connections
3. Verify compass module orientation (COMPASS_ORIENT)
4. Move away from magnetic interference sources
5. Consider compass module replacement if hardware failure
```

#### "Compass offsets too high"

**Symptoms:**
- Compass calibration shows excessive offsets
- Navigation accuracy compromised

**Diagnostic Steps:**
1. Review compass calibration procedure
2. Check for nearby ferrous materials
3. Verify compass placement on vehicle
4. Monitor offset values during calibration

**Resolution:**
```
1. Recalibrate compass in interference-free environment
2. Relocate compass away from power wiring and motors
3. Use external compass on GPS/compass module
4. Check for loose ferrous components on vehicle
5. Verify compass is not mounted near high-current wiring
```

#### "Compasses inconsistent"

**Symptoms:**
- Multiple compasses show disagreement
- Navigation system cannot resolve heading

**Diagnostic Steps:**
1. Check individual compass health
2. Verify compass orientations match configuration
3. Monitor compass data for interference
4. Check compass priority settings

**Resolution:**
```
1. Recalibrate all compass modules simultaneously
2. Verify COMPASS_ORIENT parameters for each compass
3. Check compass placement and separation
4. Disable problematic compass modules if necessary
5. Update compass priority (COMPASS_PRIO1_ID, etc.)
```

### 3. IMU/Inertial Sensor Failures

#### "Gyros not healthy"

**Symptoms:**
- IMU fails health checks
- Vehicle attitude estimation unreliable
- Control system degraded

**Diagnostic Steps:**
1. Check IMU sensor connections
2. Verify IMU power supply stability
3. Monitor gyroscope data for anomalies
4. Check for excessive vibration

**Resolution:**
```
1. Power cycle flight controller
2. Check SPI bus connections for IMU
3. Verify vibration isolation mounting
4. Check for loose flight controller mounting
5. Consider IMU replacement if hardware failure
```

#### "3D Accel calibration needed"

**Symptoms:**
- Accelerometer calibration incomplete
- Attitude control may be degraded

**Diagnostic Steps:**
1. Review accelerometer calibration status
2. Check calibration parameter storage
3. Verify flight controller orientation

**Resolution:**
```
1. Perform complete accelerometer calibration
2. Ensure vehicle is level during calibration
3. Follow all calibration position steps carefully
4. Verify INS_ACCOFFS_* parameters are populated
5. Reboot flight controller after calibration
```

#### "Accels inconsistent"

**Symptoms:**
- Multiple accelerometers disagree
- Flight control may be unstable
- EKF warnings about sensor consistency

**Diagnostic Steps:**
1. Monitor individual accelerometer readings
2. Check for excessive vibration
3. Verify IMU mounting and orientation
4. Check accelerometer scaling factors

**Resolution:**
```
1. Improve vibration isolation
2. Check for loose IMU mounting screws
3. Recalibrate accelerometers
4. Verify vehicle frame rigidity
5. Consider disabling problematic IMU if multiple units available
```

#### "Gyros inconsistent"

**Symptoms:**
- Multiple gyroscopes show disagreement
- Rate control performance degraded

**Diagnostic Steps:**
1. Monitor gyroscope data consistency
2. Check for temperature effects
3. Verify IMU sample rates
4. Check for electronic interference

**Resolution:**
```
1. Allow IMU temperature stabilization
2. Check for nearby RF interference sources
3. Verify IMU sampling configuration
4. Perform gyroscope calibration if needed
5. Check IMU hardware for damage
```

#### "temperature cal running"

**Symptoms:**
- IMU temperature calibration in progress
- Arming blocked during calibration

**Diagnostic Steps:**
1. Monitor temperature calibration progress
2. Check IMU temperature range
3. Verify calibration completion

**Resolution:**
```
1. Wait for temperature calibration to complete (several minutes)
2. Ensure flight controller experiences temperature variation
3. Do not power cycle during calibration
4. Check INS_TCAL* parameters for progress
```

### 4. Battery/Power System Failures

#### "Battery X: Low voltage"

**Symptoms:**
- Battery voltage below configured threshold
- Power system warnings
- Potential flight time reduction

**Diagnostic Steps:**
1. Measure actual battery voltage
2. Check power module connections
3. Verify voltage divider calibration
4. Monitor current draw

**Resolution:**
```
1. Charge or replace battery
2. Verify BATT_VOLT_MULT calibration
3. Check power module wiring
4. Adjust BATT_LOW_VOLT threshold if appropriate
5. Inspect battery for damage or age-related degradation
```

#### "Battery X: Low capacity"

**Symptoms:**
- Estimated remaining capacity too low for flight
- Battery monitor shows insufficient charge

**Diagnostic Steps:**
1. Check battery charge level
2. Verify capacity monitoring calibration
3. Review flight time estimates
4. Monitor battery aging effects

**Resolution:**
```
1. Fully charge battery before flight
2. Calibrate BATT_CAPACITY parameter
3. Check BATT_AMP_PERVLT scaling
4. Consider battery replacement if capacity degraded
5. Adjust BATT_CRT_MAH threshold if needed
```

#### "Board (X.Xv) out of range"

**Symptoms:**
- Flight controller supply voltage outside acceptable range
- Potential system instability

**Diagnostic Steps:**
1. Measure 5V rail voltage
2. Check power supply regulation
3. Verify power module output
4. Monitor voltage under load

**Resolution:**
```
1. Check 5V power supply regulation
2. Verify power module connections
3. Check for loose power connectors
4. Measure voltage at flight controller input
5. Replace power module if voltage regulation poor
```

### 5. RC Control System Failures

#### "Radio failsafe on"

**Symptoms:**
- RC receiver indicates signal loss
- Throttle failsafe condition active
- Control inputs not responding

**Diagnostic Steps:**
1. Check RC transmitter power and range
2. Verify receiver binding and configuration
3. Monitor RC signal quality
4. Check antenna placement and orientation

**Resolution:**
```
1. Move closer to transmitter or improve antenna placement
2. Check transmitter battery level
3. Verify receiver binding and failsafe settings
4. Check for RF interference sources
5. Inspect receiver and transmitter antenna connections
```

#### "Roll/Pitch/Yaw (RCX) is not neutral"

**Symptoms:**
- RC stick not centered during arming attempt
- Control input detected when neutral expected

**Diagnostic Steps:**
1. Check physical stick positions
2. Verify RC calibration
3. Monitor RC input values
4. Check for control stick binding

**Resolution:**
```
1. Center all control sticks before arming
2. Recalibrate RC transmitter if trim settings changed
3. Check RC_X_TRIM parameters for correct neutral values
4. Verify mechanical stick return to center
5. Enable ARMING_SKIP_CHECK_RPY option if needed for testing
```

#### "RCX_MIN is greater than RCX_TRIM"

**Symptoms:**
- RC calibration parameters inconsistent
- Control range validation fails

**Diagnostic Steps:**
1. Review RC calibration values
2. Check parameter file integrity
3. Verify RC channel assignments

**Resolution:**
```
1. Perform complete RC calibration procedure
2. Verify RC_X_MIN < RC_X_TRIM < RC_X_MAX for all channels
3. Check for parameter corruption or manual editing errors
4. Reset RC parameters to defaults if corrupted
5. Use ground control station RC calibration wizard
```

### 6. Logging System Failures

#### "Logging failed"

**Symptoms:**
- Data logging system not operational
- Flight data recording unavailable

**Diagnostic Steps:**
1. Check SD card insertion and format
2. Verify logging configuration
3. Monitor storage space availability
4. Check logging backend health

**Resolution:**
```
1. Insert properly formatted SD card (FAT32)
2. Check SD card for corruption or damage
3. Verify LOG_BACKEND_TYPE parameter
4. Format SD card if file system corrupted
5. Replace SD card if hardware failure detected
```

#### "No SD card"

**Symptoms:**
- SD card not detected by logging system
- Log storage unavailable

**Diagnostic Steps:**
1. Verify SD card physical insertion
2. Check SD card compatibility
3. Test SD card in other devices
4. Inspect SD card slot connections

**Resolution:**
```
1. Firmly insert SD card until clicked in place
2. Use high-quality SD card (Class 10 or better)
3. Format SD card as FAT32 with 32KB clusters
4. Check SD card slot for debris or damage
5. Try alternative SD card to isolate problem
```

#### "Downloading logs"

**Symptoms:**
- Log download in progress prevents arming
- System protecting against corrupted downloads

**Diagnostic Steps:**
1. Check ground control station log download status
2. Verify MAVLink connection stability
3. Monitor download progress

**Resolution:**
```
1. Wait for log download to complete
2. Cancel log download if urgent flight needed
3. Ensure stable telemetry connection during downloads
4. Use faster telemetry link for large log files
```

### 7. System Performance Failures

#### "Main loop slow (XXXHz < XXXHz)"

**Symptoms:**
- Flight controller not meeting performance targets
- Control loop execution delayed
- Potential flight instability

**Diagnostic Steps:**
1. Monitor CPU usage and load
2. Check enabled features and modules
3. Verify scheduler configuration
4. Monitor task execution times

**Resolution:**
```
1. Disable non-essential features to reduce CPU load
2. Lower logging rates if excessive
3. Reduce EKF2/EKF3 update rates if configured too high
4. Check for infinite loops in custom scripts
5. Consider flight controller upgrade if insufficient processing power
```

#### "Param storage failed"

**Symptoms:**
- Parameter storage system not functioning
- Configuration changes not persistent
- EEPROM or flash storage errors

**Diagnostic Steps:**
1. Check parameter storage backend health
2. Verify flash memory integrity
3. Monitor storage wear levels
4. Check for storage corruption

**Resolution:**
```
1. Power cycle flight controller completely
2. Perform parameter reset to defaults if corruption detected
3. Check flight controller flash memory health
4. Reload parameter file from backup
5. Contact manufacturer if persistent storage hardware failure
```

#### "parameter storage full"

**Symptoms:**
- No space available for new parameters
- Parameter modifications rejected
- Storage capacity exceeded

**Diagnostic Steps:**
1. Check parameter count and storage usage
2. Review enabled features and modules
3. Identify unused or duplicate parameters

**Resolution:**
```
1. Remove unused optional parameters
2. Disable unnecessary features to free parameter space
3. Use parameter defaults where possible
4. Consider flight controller with larger parameter storage
```

## Troubleshooting Flowcharts

### GPS Troubleshooting Flowchart

```mermaid
flowchart TD
    A[GPS Arming Failure] --> B{GPS Module Detection}
    B -->|Not Detected| C[Check Physical Connections]
    B -->|Detected| D{GPS Fix Status}
    
    C --> C1[Verify Power Supply]
    C --> C2[Check UART/I2C Wiring]
    C --> C3[Confirm GPS_TYPE Parameter]
    
    D -->|No Fix| E[Environmental Factors]
    D -->|2D Fix| F[Wait for 3D Fix]
    D -->|3D Fix| G{Multiple GPS Check}
    
    E --> E1[Clear Sky View Required]
    E --> E2[Move Away from Interference]
    E --> E3[Check Antenna Placement]
    
    F --> F1[Ensure 6+ Satellites]
    F --> F2[Wait 60-120 seconds]
    F --> F3[Check HDOP < 2.0]
    
    G -->|Single GPS| H{Home Position Set}
    G -->|Multi GPS| I{GPS Consistency}
    
    I -->|Inconsistent| J[Check Antenna Separation]
    I -->|Consistent| H
    
    H -->|Not Set| K[Wait for AHRS Init]
    H -->|Set| L[GPS Checks Pass]
    
    J --> J1[Minimum 30cm Separation]
    J --> J2[Verify GPS_AUTO_SWITCH]
    J --> J3[Check Individual Module Health]
```

### Compass Troubleshooting Flowchart

```mermaid
flowchart TD
    A[Compass Arming Failure] --> B{Compass Detection}
    B -->|Not Detected| C[Check I2C Connection]
    B -->|Detected| D{Compass Health}
    
    C --> C1[Verify I2C Wiring]
    C --> C2[Check Power Supply]
    C --> C3[Scan for I2C Address Conflicts]
    
    D -->|Unhealthy| E[Power Cycle System]
    D -->|Healthy| F{Calibration Status}
    
    E --> E1[Check for Stuck Values]
    E --> E2[Verify Compass Module]
    E --> E3[Look for EM Interference]
    
    F -->|Not Calibrated| G[Perform Calibration]
    F -->|Calibrated| H{Offset Check}
    
    G --> G1[Use Interference-Free Area]
    G --> G2[Follow Complete Procedure]
    G --> G3[Avoid Metal Objects]
    
    H -->|Offsets Too High| I[Recalibrate Compass]
    H -->|Offsets OK| J{Consistency Check}
    
    I --> I1[Check Mounting Location]
    I --> I2[Move Away from Interference]
    I --> I3[Use External Compass]
    
    J -->|Multiple Compasses Inconsistent| K[Check Orientations]
    J -->|Consistent| L[Compass Checks Pass]
    
    K --> K1[Verify COMPASS_ORIENT Settings]
    K --> K2[Calibrate All Simultaneously]
    K --> K3[Check Mounting Alignment]
```

### IMU Troubleshooting Flowchart

```mermaid
flowchart TD
    A[IMU Arming Failure] --> B{IMU Detection}
    B -->|Not Detected| C[Check SPI Connection]
    B -->|Detected| D{Health Status}
    
    C --> C1[Verify SPI Bus Wiring]
    C --> C2[Check Power Supply]
    C --> C3[Inspect Physical Damage]
    
    D -->|Unhealthy| E[Hardware Diagnosis]
    D -->|Healthy| F{Calibration Status}
    
    E --> E1[Check for Stuck Readings]
    E --> E2[Power Cycle System]
    E --> E3[Test IMU Communication]
    
    F -->|Not Calibrated| G[Perform Calibration]
    F -->|Calibrated| H{Consistency Check}
    
    G --> G1[Level Surface Required]
    G --> G2[Follow Position Steps]
    G --> G3[Reboot After Calibration]
    
    H -->|Inconsistent Readings| I[Vibration Analysis]
    H -->|Consistent| J{Temperature Calibration}
    
    I --> I1[Check Vibration Isolation]
    I --> I2[Tighten Mounting Screws]
    I --> I3[Improve Frame Rigidity]
    
    J -->|Temp Cal Running| K[Wait for Completion]
    J -->|Temp Cal Complete| L[IMU Checks Pass]
    
    K --> K1[Allow Temperature Variation]
    K --> K2[Do Not Power Cycle]
    K --> K3[Monitor Progress]
```

### Battery System Troubleshooting Flowchart

```mermaid
flowchart TD
    A[Battery Arming Failure] --> B{Battery Detection}
    B -->|Not Detected| C[Check Power Module]
    B -->|Detected| D{Voltage Check}
    
    C --> C1[Verify Power Module Connections]
    C --> C2[Check BATT_MONITOR Setting]
    C --> C3[Test Power Module Output]
    
    D -->|Low Voltage| E[Battery Status]
    D -->|Voltage OK| F{Capacity Check}
    
    E --> E1[Charge Battery]
    E --> E2[Check Battery Health]
    E --> E3[Verify Voltage Calibration]
    
    F -->|Low Capacity| G[Capacity Analysis]
    F -->|Capacity OK| H{Current Monitoring}
    
    G --> G1[Fully Charge Battery]
    G --> G2[Check Battery Age]
    G --> G3[Calibrate Capacity Monitor]
    
    H -->|Current Issues| I[Current Sensor Check]
    H -->|Current OK| J[Battery Checks Pass]
    
    I --> I1[Verify BATT_AMP_PERVLT]
    I --> I2[Check Current Sensor Zero]
    I --> I3[Calibrate Current Scaling]
```

## Error Message Reference

### Critical Error Messages

| Error Message | Cause | Immediate Action | Long-term Resolution |
|---------------|-------|------------------|----------------------|
| "Hardware safety switch" | Safety switch not disarmed | Press safety switch | Check switch wiring and function |
| "Motors Emergency Stopped" | Emergency stop activated | Clear e-stop condition | Check e-stop switch configuration |
| "Gyros not healthy" | IMU gyroscope failure | Power cycle system | Replace flight controller |
| "GPS 1: Bad fix" | Insufficient GPS signal | Wait for signal acquisition | Improve antenna placement |
| "Compass not healthy" | Magnetometer failure | Check connections | Replace compass module |
| "Radio failsafe on" | RC signal lost | Move closer to transmitter | Check RF system integrity |
| "Logging failed" | SD card issues | Insert/format SD card | Replace damaged card |
| "Main loop slow" | CPU overload | Disable non-essential features | Upgrade flight controller |

### Warning Messages

| Error Message | Cause | Resolution Priority | Suggested Action |
|---------------|-------|-------------------|------------------|
| "Compass offsets too high" | Poor calibration/interference | High | Recalibrate in clean environment |
| "Accels inconsistent" | Vibration or mounting | High | Improve vibration isolation |
| "Check mag field" | Magnetic environment | Medium | Move to different location |
| "RC calibration needed" | RC setup incomplete | Medium | Complete RC calibration |
| "Board voltage out of range" | Power supply issue | High | Check power system regulation |
| "Battery capacity low" | Battery charge insufficient | High | Charge or replace battery |
| "AHRS: waiting for home" | Navigation initialization | Low | Wait for AHRS convergence |
| "Parameter storage full" | Too many parameters | Medium | Remove unused parameters |

### Informational Messages

| Error Message | Cause | Action Required | Notes |
|---------------|-------|----------------|-------|
| "Temperature cal running" | IMU calibration active | Wait for completion | Normal operation, do not interrupt |
| "Downloading logs" | Log transfer in progress | Wait or cancel download | Normal operation |
| "RC calibrating" | RC input calibration active | Complete calibration | User-initiated process |
| "Compass calibration running" | Compass cal in progress | Complete calibration | User-initiated process |

## Hardware-Specific Troubleshooting

### Flight Controller Platforms

#### Pixhawk Series (STM32-based)

**Common Issues:**
- I2C bus conflicts with multiple sensors
- SPI communication failures at high data rates
- USB power vs external power conflicts
- IOMCU communication timeouts

**Diagnostic Procedures:**
```
1. Check I2C device addresses for conflicts
2. Verify external power supply regulation
3. Test SPI sensor communication individually
4. Monitor IOMCU health status
5. Check for loose micro-connectors
```

**Resolution Steps:**
```
1. Use I2C splitter for multiple devices on same bus
2. Ensure clean 5V power supply (low ripple)
3. Replace damaged micro-connectors
4. Update IOMCU firmware if communication issues
5. Check for EMI interference near flight controller
```

#### CubeOrange/CubePilot

**Common Issues:**
- Carrier board power distribution
- IMU temperature calibration sensitivity
- Multiple GPS interference
- CAN bus termination problems

**Diagnostic Procedures:**
```
1. Check carrier board power rails
2. Monitor IMU temperature stability
3. Test GPS modules individually
4. Verify CAN bus termination resistance
```

#### Linux-based Controllers

**Common Issues:**
- Real-time performance limitations
- Device permission problems
- Network interface conflicts
- Storage filesystem corruption

**Diagnostic Procedures:**
```
1. Check CPU governor settings
2. Verify device permissions (/dev/ttyS*, /dev/spidev*)
3. Monitor real-time performance metrics
4. Check filesystem integrity
```

### Sensor-Specific Issues

#### GPS Modules

**u-blox Series:**
- Configuration message timeouts
- Firmware version compatibility
- RTCM correction processing
- Satellite constellation selection

**Resolution:**
```
1. Verify u-blox firmware version compatibility
2. Check GPS_TYPE parameter matches module
3. Ensure clean RTCM data for RTK operations
4. Configure GNSS constellation appropriately
```

#### Compass Modules

**HMC5883L/QMC5883L:**
- I2C address conflicts (0x1E)
- Sensitivity to power supply noise
- Temperature drift effects
- Magnetic interference susceptibility

**Resolution:**
```
1. Use external compass away from interference
2. Add power supply filtering
3. Enable temperature compensation
4. Increase separation from high-current circuits
```

#### IMU Sensors

**MPU6000/MPU9250/ICM20689:**
- SPI communication timing
- Vibration sensitivity
- Temperature calibration requirements
- Sample rate configuration

**Resolution:**
```
1. Verify SPI clock rates and timing
2. Improve mechanical vibration isolation
3. Complete temperature calibration cycle
4. Configure appropriate sample rates for vehicle dynamics
```

## Emergency Recovery Procedures

### Complete System Recovery

When multiple systems fail and normal troubleshooting is insufficient:

#### Emergency Parameter Reset
```
1. Connect via USB to ground control station
2. Load default parameters for vehicle type
3. Perform minimal sensor calibration (compass, accel)
4. Test basic functionality before flight
5. Gradually re-enable advanced features
```

#### Safe Mode Operation
```
1. Disable all non-essential arming checks
2. Use manual flight modes only
3. Reduce performance parameters for stability
4. Enable maximum logging for diagnosis
5. Plan short test flights with emergency procedures ready
```

#### Hardware Bypass Procedures
```
1. Use backup/redundant sensors where available
2. Disable failed sensor modules via parameters
3. Reduce sensor fusion complexity (EKF settings)
4. Enable hardware failsafe overrides if necessary
5. Document all bypassed systems for post-flight analysis
```

### Sensor Failsafe Configuration

#### GPS Failsafe Setup
```
# Enable GPS failsafe with appropriate actions
GPS_AUTO_SWITCH = 1    # Enable automatic GPS switching
FS_GPS_ENABLE = 1      # Enable GPS failsafe
FS_GPS_TIMEOUT = 5     # GPS timeout in seconds
FENCE_ENABLE = 1       # Enable geofence for backup navigation
```

#### Compass Failsafe Setup
```
# Configure compass failsafe and backup
COMPASS_AUTODEC = 1    # Enable automatic declination
COMPASS_LEARN = 0      # Disable learning with poor calibration
EK2_MAG_CAL = 3        # Enable compass calibration learning
COMPASS_USE = 1        # Primary compass enable
COMPASS_USE2 = 1       # Secondary compass enable
```

#### IMU Failsafe Setup
```
# Configure IMU redundancy and failsafe
INS_USE = 1            # Primary IMU enable
INS_USE2 = 1           # Secondary IMU enable
INS_USE3 = 0           # Tertiary IMU (if available)
EK2_IMU_MASK = 3       # Use primary and secondary IMUs
INS_ACCEL_FILTER = 10  # Accelerometer filtering
INS_GYRO_FILTER = 10   # Gyroscope filtering
```

## Preventive Maintenance

### Regular Inspection Schedule

#### Pre-Flight Checks (Every Flight)
- [ ] Visual inspection of all connections
- [ ] Battery voltage and capacity verification
- [ ] GPS satellite count and accuracy
- [ ] Compass heading accuracy check
- [ ] RC control response verification
- [ ] Safety systems functional test

#### Weekly Maintenance
- [ ] Parameter backup and verification
- [ ] Log file review and analysis
- [ ] Sensor calibration date review
- [ ] Vibration analysis from recent flights
- [ ] Power system voltage monitoring
- [ ] Firmware update availability check

#### Monthly Maintenance
- [ ] Complete sensor recalibration if needed
- [ ] Hardware connection inspection and cleaning
- [ ] SD card health check and replacement
- [ ] Performance trend analysis
- [ ] Safety system comprehensive test
- [ ] Emergency procedure review and practice

#### Quarterly Maintenance
- [ ] Complete system health assessment
- [ ] Hardware component wear inspection
- [ ] Backup system verification
- [ ] Documentation update and review
- [ ] Training refresh for troubleshooting procedures
- [ ] Emergency recovery procedure validation

### Calibration Maintenance

#### Accelerometer Calibration
**Frequency:** Every 6 months or after significant impact
**Procedure:**
1. Ensure level, stable surface
2. Complete all 6 orientations accurately
3. Verify calibration parameters populated
4. Test attitude accuracy after calibration
5. Reboot system to apply calibration

#### Compass Calibration
**Frequency:** Every 3 months or when offsets exceed limits
**Procedure:**
1. Choose interference-free environment
2. Rotate vehicle smoothly through all orientations
3. Verify offset values within acceptable range
4. Test heading accuracy in different orientations
5. Record calibration location and conditions

#### RC System Calibration
**Frequency:** After any transmitter changes or annually
**Procedure:**
1. Verify transmitter settings and model memory
2. Calibrate all control channels through full range
3. Test failsafe settings and response
4. Verify switch functions and positions
5. Document control mapping and settings

### Component Lifecycle Management

#### Battery Management
- Monitor capacity degradation over time
- Track charge cycle count
- Replace when capacity drops below 80%
- Maintain charging log with dates and capacities
- Store at appropriate temperature and charge level

#### Sensor Module Replacement Indicators
- **GPS**: Fix time increasing, accuracy degrading
- **Compass**: Calibration required frequently, large offsets
- **IMU**: Increasing noise, temperature sensitivity
- **Barometer**: Altitude drift, poor weather tracking

#### Storage Media Maintenance
- Replace SD cards annually or after 10,000 write cycles
- Monitor filesystem health and fragmentation
- Maintain backup of configuration files
- Test write/read performance periodically

## Diagnostic Tools and Log Analysis

### Ground Control Station Diagnostics

#### Mission Planner Tools
- **Pre-Flight Checklist**: Automated arming check validation
- **Parameter Comparison**: Compare current vs. known-good configurations
- **Log Analysis**: Automated flight log review and problem detection
- **Hardware Status**: Real-time sensor health monitoring
- **Calibration Wizards**: Step-by-step sensor calibration procedures

#### QGroundControl Tools
- **System Health**: Comprehensive system status overview
- **Parameter Editor**: Advanced parameter management and validation
- **Log Download**: Automated log retrieval and analysis
- **Sensor Calibration**: Guided calibration procedures
- **Flight Modes**: Mode configuration and testing

### Log Analysis Procedures

#### Critical Log Messages
```
# Search for these patterns in log files:
- "PreArm:" messages indicating check failures
- "EKF" messages showing navigation filter issues
- "IMU" messages indicating sensor problems
- "GPS" messages showing positioning issues
- "Compass" messages indicating magnetometer problems
- "Battery" messages showing power system issues
```

#### Performance Analysis
```
# Key parameters to monitor:
- Main loop execution time and consistency
- Sensor update rates and timing
- EKF innovation sequences and variances
- Motor output consistency and response
- Power consumption and voltage stability
- Temperature effects on sensor performance
```

#### Failure Pattern Recognition
```
# Common failure signatures:
- Gradually increasing sensor noise
- Periodic dropouts in data streams
- Temperature-correlated performance changes
- Vibration-induced sensor errors
- Power supply noise effects
- EMI interference patterns
```

### Automated Diagnostic Scripts

#### Python Log Analysis Example
```python
#!/usr/bin/env python3
"""
ArduPilot Log Analysis Script
Automated detection of common arming and system issues
"""

from pymavlink import mavutil
import sys

def analyze_prearm_failures(logfile):
    """Analyze log for PreArm check failures"""
    mlog = mavutil.mavlink_connection(logfile)
    
    prearm_failures = []
    
    while True:
        msg = mlog.recv_match(type='STATUSTEXT')
        if msg is None:
            break
            
        if 'PreArm:' in msg.text:
            prearm_failures.append({
                'timestamp': msg._timestamp,
                'message': msg.text
            })
    
    return prearm_failures

def check_sensor_health(logfile):
    """Analyze sensor health patterns"""
    mlog = mavutil.mavlink_connection(logfile)
    
    # Monitor GPS health
    gps_issues = []
    # Monitor IMU health  
    imu_issues = []
    # Monitor compass health
    compass_issues = []
    
    # Implementation details...
    
    return {
        'gps': gps_issues,
        'imu': imu_issues, 
        'compass': compass_issues
    }

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: analyze_log.py <logfile>")
        sys.exit(1)
        
    logfile = sys.argv[1]
    
    print("Analyzing ArduPilot log:", logfile)
    
    prearm_issues = analyze_prearm_failures(logfile)
    sensor_health = check_sensor_health(logfile)
    
    print(f"Found {len(prearm_issues)} PreArm failures")
    for issue in prearm_issues:
        print(f"  {issue['timestamp']}: {issue['message']}")
    
    print("\nSensor Health Summary:")
    for sensor, issues in sensor_health.items():
        print(f"  {sensor}: {len(issues)} issues detected")
```

#### Parameter Validation Script
```python
#!/usr/bin/env python3
"""
Parameter Validation Script
Check parameter file for common configuration issues
"""

def validate_arming_parameters(param_file):
    """Validate arming-related parameters"""
    issues = []
    
    with open(param_file, 'r') as f:
        params = {}
        for line in f:
            if ',' in line and not line.startswith('#'):
                name, value = line.strip().split(',')
                params[name] = float(value)
    
    # Check critical parameter relationships
    if 'GPS_TYPE' in params and params['GPS_TYPE'] == 0:
        issues.append("GPS_TYPE is 0 (disabled) - GPS checks will fail")
    
    if 'COMPASS_USE' in params and params['COMPASS_USE'] == 0:
        issues.append("COMPASS_USE is 0 - Compass checks will fail")
    
    # Check arming check configuration
    if 'ARMING_CHECK' in params:
        arming_check = int(params['ARMING_CHECK'])
        if arming_check == 0:
            issues.append("WARNING: All arming checks disabled")
        elif arming_check & 1 == 0:
            issues.append("INFO: All arming checks manually disabled")
    
    return issues

# Usage example
if __name__ == "__main__":
    issues = validate_arming_parameters("parameters.parm")
    for issue in issues:
        print(issue)
```

## Advanced Troubleshooting

### EKF Navigation Filter Issues

The Extended Kalman Filter (EKF) is critical for navigation and arming checks. EKF issues often manifest as arming failures:

#### EKF Variance Checks
```
# Monitor these EKF health indicators:
- Position variance (should be < 1000)
- Velocity variance (should be < 10)  
- Height variance (should be < 100)
- Compass variance (should be < 0.5)
- Terrain variance (should be < 100)
```

#### EKF Innovation Monitoring
```
# Watch for innovation sequence problems:
- GPS position innovations > 5m
- GPS velocity innovations > 2m/s
- Magnetometer innovations > 0.5
- Barometer innovations > 5m
- Accelerometer innovations > 3m/s²
```

#### EKF Configuration Troubleshooting
```
# Common EKF parameter adjustments:
EK2_ALT_SOURCE = 0     # Use baro for altitude (default)
EK2_GPS_TYPE = 3       # Use GPS for position and velocity
EK2_MAG_CAL = 3        # Learn compass offsets when airborne
EK2_WIND_P_NSE = 0.1   # Wind process noise
EK2_WIND_PSCALE = 0.5  # Wind estimation scale factor
```

### CAN Bus System Diagnostics

For systems using DroneCAN/UAVCAN devices:

#### CAN Bus Health Monitoring
```
# Check CAN bus statistics:
- Bus utilization percentage
- Error frame counts
- Node discovery status
- Message timing consistency
```

#### Common CAN Issues
```
# Typical problems and solutions:
1. Bus termination: Verify 120Ω resistors at both ends
2. Cable length: Maximum 1km at 125kbps, shorter at higher rates
3. Node addressing: Ensure unique node IDs
4. Power distribution: Verify power to all nodes
5. Ground loops: Ensure proper grounding practices
```

### Multi-Vehicle System Issues

For fleet operations or multi-vehicle systems:

#### System ID Conflicts
```
# Ensure unique MAVLink system IDs:
- Each vehicle must have unique SYSID_THISMAV
- Ground control stations should use SYSID 255
- Avoid system IDs 0 and 255 for vehicles
```

#### Communication Interference
```
# Prevent RF interference:
- Use different frequencies for each vehicle
- Implement proper antenna separation
- Configure MAVLink routing correctly
- Use appropriate transmission power levels
```

## Conclusion

This troubleshooting guide provides comprehensive diagnostic and resolution procedures for the ArduPilot arming system. Regular maintenance, proper understanding of error messages, and systematic troubleshooting approaches are essential for maintaining safe and reliable autonomous vehicle operations.

For additional support:
- ArduPilot Documentation: ardupilot.org/dev
- Community Forums: discuss.ardupilot.org
- Issue Tracking: github.com/ArduPilot/ardupilot/issues
- Professional Support: ardupilot.org/commercial-support

Remember that safety is paramount in autonomous vehicle operations. When in doubt, seek assistance from experienced operators or professional support services rather than bypassing critical safety systems.