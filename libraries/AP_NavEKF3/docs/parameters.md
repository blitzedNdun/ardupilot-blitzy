# ArduPilot EKF3 Parameter Reference

## Overview

The Extended Kalman Filter version 3 (EKF3) is ArduPilot's primary navigation system, providing precise state estimation by fusing data from multiple sensors including IMU, GPS, compass, barometer, rangefinder, and optical flow. This comprehensive parameter reference documents all EKF3 configuration parameters with enhanced descriptions, safety considerations, and vehicle-specific tuning guidance.

**Source:** `libraries/AP_NavEKF3/AP_NavEKF3.cpp`, `libraries/AP_NavEKF3/AP_NavEKF3.h`

## Parameter Categories

The EKF3 parameters are organized into the following categories:

1. [Core System Parameters](#core-system-parameters) - Enable/disable and core configuration
2. [Measurement Noise Parameters](#measurement-noise-parameters) - Sensor noise characteristics
3. [Innovation Gate Parameters](#innovation-gate-parameters) - Measurement acceptance thresholds
4. [State Process Noise Parameters](#state-process-noise-parameters) - Filter tuning parameters
5. [Sensor Source Configuration](#sensor-source-configuration) - Multi-sensor source selection
6. [Processing Options](#processing-options) - Advanced behavioral controls
7. [Vehicle-Specific Parameters](#vehicle-specific-parameters) - Platform-optimized settings

## Core System Parameters

### EK3_ENABLE - Enable EKF3

**Description:** This enables EKF3. Enabling EKF3 only makes the maths run, it does not mean it will be used for flight control. To use it for flight control set AHRS_EKF_TYPE=3. A reboot or restart will need to be performed after changing the value of EK3_ENABLE for it to take effect.

**Values:** 
- 0: Disabled
- 1: Enabled (Default)

**User Level:** Advanced  
**Reboot Required:** True

**Safety Considerations:**
- ⚠️ **CRITICAL:** Disabling EKF3 when AHRS_EKF_TYPE=3 will cause navigation failure
- Always verify backup navigation system is configured before disabling
- Requires reboot to take effect - plan accordingly for field operations

**Vehicle-Specific Recommendations:**
- **All Vehicles:** Keep enabled unless using legacy EKF2 or DCM for specific compatibility reasons
- **Mission-Critical Operations:** Enable multiple EKF cores with EK3_IMU_MASK for redundancy

### EK3_IMU_MASK - Bitmask of active IMUs

**Description:** 1 byte bitmap of IMUs to use in EKF3. A separate instance of EKF3 will be started for each IMU selected. Set to 1 to use the first IMU only (default), set to 2 to use the second IMU only, set to 3 to use the first and second IMU. Additional IMU's can be used up to a maximum of 6 if memory and processing resources permit.

**Bitmask Values:**
- Bit 0: FirstIMU
- Bit 1: SecondIMU  
- Bit 2: ThirdIMU
- Bit 3: FourthIMU
- Bit 4: FifthIMU
- Bit 5: SixthIMU

**Default Values by Vehicle:**
- Most hardware: 3 (First + Second IMU)
- Single IMU systems: 1

**User Level:** Advanced  
**Reboot Required:** True

**Safety Considerations:**
- ⚠️ **WARNING:** Multiple EKF cores increase computational load
- May cause insufficient memory on resource-constrained flight controllers
- Monitor CPU usage and memory consumption when enabling multiple cores
- EKF3 will fail to start if insufficient resources available

**Performance Impact:**
- Each additional IMU approximately doubles EKF computational requirements
- Recommended maximum: 3 cores on most flight controllers
- High-performance boards (H7, Linux) can typically handle more cores

**Vehicle-Specific Recommendations:**
- **Commercial Operations:** Use 3 (dual IMU) for redundancy
- **Experimental/Development:** Single IMU (1) for simpler debugging
- **High-Reliability Systems:** Up to 3 cores with sensor diversity

### EK3_PRIMARY - Primary core number

**Description:** The core number (index in IMU mask) that will be used as the primary EKF core on startup. While disarmed the EKF will force the use of this core. A value of 0 corresponds to the first IMU in EK3_IMU_MASK.

**Range:** 0-2  
**Increment:** 1  
**Default:** 0  
**User Level:** Advanced

**Safety Considerations:**
- Primary core selection affects which IMU is used during pre-arm checks
- Ensure selected core corresponds to a healthy, calibrated IMU
- Core switching logic will take over after arming based on health metrics

**Vehicle-Specific Recommendations:**
- **Standard Configuration:** 0 (use first available core)
- **Known IMU Issues:** Select specific healthy core
- **Testing/Validation:** Manually select cores for comparison testing

## Measurement Noise Parameters

These parameters define the expected noise characteristics of various sensors. Higher values reduce the weighting of that sensor's measurements in the filter, making the EKF less responsive to that sensor but more resistant to noise.

### GPS Measurement Noise

#### EK3_VELNE_M_NSE - GPS horizontal velocity measurement noise (m/s)

**Description:** This sets a lower limit on the speed accuracy reported by the GPS receiver that is used to set horizontal velocity observation noise. If the model of receiver used does not provide a speed accuracy estimate, then the parameter value will be used. Increasing it reduces the weighting of the GPS horizontal velocity measurements.

**Range:** 0.05-5.0 m/s  
**Increment:** 0.05 m/s  
**Units:** m/s  
**User Level:** Advanced

**Default Values by Vehicle:**
- **Copter/Heli:** 0.3 m/s - Higher agility requires more responsive GPS velocity tracking
- **Plane:** 0.5 m/s - Smoother flight profile allows slightly less aggressive tracking  
- **Rover:** 0.5 m/s - Ground vehicle dynamics similar to plane

**Safety Considerations:**
- Lower values make GPS velocity rejection more likely during aggressive maneuvers
- Higher values reduce precision in velocity control modes (Loiter, Position Hold)
- Critical for missions requiring precise velocity control (precision landing, formation flight)

**Tuning Guidelines:**
- **High-Quality GPS (RTK, multi-band):** 0.1-0.2 m/s
- **Standard GPS:** Use defaults above
- **Poor GPS Environment (urban, forest):** 0.8-1.5 m/s
- **High Dynamics/Racing:** 0.5-1.0 m/s to prevent GPS rejection

#### EK3_VELD_M_NSE - GPS vertical velocity measurement noise (m/s)

**Description:** This sets a lower limit on the speed accuracy reported by the GPS receiver that is used to set vertical velocity observation noise. If the model of receiver used does not provide a speed accuracy estimate, then the parameter value will be used. Increasing it reduces the weighting of the GPS vertical velocity measurements.

**Range:** 0.05-5.0 m/s  
**Increment:** 0.05 m/s  
**Units:** m/s  
**User Level:** Advanced

**Default Values by Vehicle:**
- **Copter/Heli:** 0.5 m/s
- **Plane:** 0.7 m/s - Less critical for fixed-wing vertical velocity
- **Rover:** 0.7 m/s

**Safety Considerations:**
- GPS vertical velocity is generally less accurate than horizontal
- Critical for altitude hold modes and terrain following
- Poor vertical GPS velocity can cause altitude oscillations

**Environmental Adjustments:**
- **Dense Urban/Canyon:** Increase to 1.0-2.0 m/s
- **Open Sky:** Can reduce to 0.3-0.4 m/s with good GPS
- **High Altitude Operations:** May need increase due to ionospheric effects

#### EK3_POSNE_M_NSE - GPS horizontal position measurement noise (m)

**Description:** This sets the GPS horizontal position observation noise. Increasing it reduces the weighting of GPS horizontal position measurements.

**Range:** 0.1-10.0 m  
**Increment:** 0.1 m  
**Units:** m  
**User Level:** Advanced

**Default Values by Vehicle:**
- **All Vehicles:** 0.5 m

**Safety Considerations:**
- Directly affects position hold accuracy and waypoint navigation precision
- Too low values can cause GPS glitch susceptibility
- Too high values reduce navigation accuracy

**GPS Quality Recommendations:**
- **RTK GPS:** 0.1-0.2 m
- **Standard GPS (clear sky):** 0.5 m (default)
- **Urban/Degraded GPS:** 1.0-2.0 m
- **Emergency/Backup Mode:** Up to 5.0 m

### Barometric Measurement Noise

#### EK3_ALT_M_NSE - Altitude measurement noise (m)

**Description:** This is the RMS value of noise in the altitude measurement. Increasing it reduces the weighting of the baro measurement and will make the filter respond more slowly to baro measurement errors, but will make it more sensitive to GPS and accelerometer errors. A larger value may be required when operating with EK3_SRCx_POSZ = 0.

**Range:** 0.1-100.0 m  
**Increment:** 0.1 m  
**Units:** m  
**User Level:** Advanced

**Default Values by Vehicle:**
- **Copter/Heli:** 2.0 m
- **Plane:** 3.0 m - Fixed-wing operations less sensitive to altitude precision
- **Rover:** 2.0 m

**Safety Considerations:**
- ⚠️ **CRITICAL:** Primary altitude reference for most flight modes
- Lower values increase susceptibility to barometric pressure changes
- Higher values reduce altitude hold precision

**Environmental Considerations:**
- **Weather Changes:** Increase to 3.0-5.0 m during frontal passages
- **Temperature Gradients:** May require 4.0-6.0 m in strong thermal conditions
- **Sea Level Operations:** Can use lower values (1.5-2.0 m)
- **High Altitude:** May need increase due to pressure sensitivity

### Magnetometer Measurement Noise

#### EK3_MAG_M_NSE - Magnetometer measurement noise (Gauss)

**Description:** This is the RMS value of noise in magnetometer measurements. Increasing it reduces the weighting on these measurements.

**Range:** 0.01-0.5 Gauss  
**Increment:** 0.01 Gauss  
**Units:** Gauss  
**User Level:** Advanced  
**Default:** 0.05 Gauss (all vehicles)

**Safety Considerations:**
- Affects yaw estimate accuracy and compass failover sensitivity
- Critical for compass-based navigation modes
- Impacts magnetic declination learning

**Environmental Adjustments:**
- **Electromagnetic Interference:** Increase to 0.1-0.2 Gauss
- **Clean Magnetic Environment:** Can reduce to 0.02-0.03 Gauss
- **Near Power Lines/Urban:** 0.15-0.3 Gauss
- **Vehicle Magnetic Interference:** 0.08-0.15 Gauss depending on calibration quality

## Innovation Gate Parameters

Innovation gates control how far a measurement can deviate from the EKF prediction before being rejected. Values represent percentage of standard deviations.

### EK3_VEL_I_GATE - GPS velocity innovation gate size

**Description:** This sets the percentage number of standard deviations applied to the GPS velocity measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.

**Range:** 100-1000 (%)  
**Increment:** 25  
**User Level:** Advanced

**Default Values by Vehicle:**
- **All Vehicles:** 500 (5 standard deviations)

**Special Behavior with EK3_GLITCH_RAD = 0:**
- If EK3_GLITCH_RAD is set to 0, velocity innovations will be clipped instead of rejected
- Recommended to reduce EK3_VEL_I_GATE to 300 in this configuration

**Safety Considerations:**
- Lower values (200-300) increase GPS rejection during legitimate maneuvers
- Higher values (800-1000) allow bad GPS data to corrupt navigation
- Critical for GPS glitch resistance

**Tuning Guidelines:**
- **High GPS Quality:** 300-400 for tighter control
- **Variable GPS Quality:** 500 (default) 
- **Poor GPS Environment:** 600-800
- **GPS Glitch-Prone Areas:** Consider EK3_GLITCH_RAD = 0 with gate = 300

### EK3_POS_I_GATE - GPS position measurement gate size

**Description:** This sets the percentage number of standard deviations applied to the GPS position measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.

**Range:** 100-1000 (%)  
**Increment:** 25  
**User Level:** Advanced  
**Default:** 500 (all vehicles)

**Safety Considerations:**
- Position gate rejections can cause immediate mode changes in GPS-dependent modes
- Too restrictive gates can cause GPS loss during rapid direction changes
- Too permissive gates allow position drift from GPS multipath

**Environmental Adjustments:**
- **Urban Canyon:** 600-800 to handle multipath
- **Open Field:** 300-400 for precision
- **High Dynamics:** 600-800 for racing/aerobatics
- **Precision Applications:** 300-400 with good GPS

### EK3_HGT_I_GATE - Height measurement gate size

**Description:** This sets the percentage number of standard deviations applied to the height measurement innovation consistency check. Decreasing it makes it more likely that good measurements will be rejected. Increasing it makes it more likely that bad measurements will be accepted.

**Range:** 100-1000 (%)  
**Increment:** 25  
**User Level:** Advanced  
**Default:** 500 (all vehicles)

**Safety Considerations:**
- Height gate rejections can cause altitude excursions
- Critical for terrain following and obstacle avoidance
- Affects altitude hold stability

**Special Considerations:**
- **Barometric Reference:** More sensitive to weather changes
- **GPS Reference:** Less sensitive but affected by satellite geometry
- **Rangefinder Reference:** Very sensitive to terrain variations

## State Process Noise Parameters

These parameters control how quickly the EKF adapts to changes in vehicle state and sensor biases. Higher values make adaptation faster but noisier.

### IMU Process Noise

#### EK3_GYRO_P_NSE - Rate gyro noise (rad/s)

**Description:** This control disturbance noise controls the growth of estimated error due to gyro measurement errors excluding bias. Increasing it makes the filter trust the gyro measurements less and other measurements more.

**Range:** 0.0001-0.1 rad/s  
**Increment:** 0.0001 rad/s  
**Units:** rad/s  
**User Level:** Advanced  
**Default:** 0.015 rad/s (all vehicles)

**Safety Considerations:**
- Fundamental to attitude estimation accuracy
- Affects vehicle stability and control response
- Critical for all flight modes

**Tuning Guidelines:**
- **High-Quality IMU:** 0.01-0.015 rad/s
- **Standard IMU:** 0.015-0.02 rad/s (default range)
- **High Vibration Environment:** 0.02-0.05 rad/s
- **Poor IMU Quality:** 0.05-0.1 rad/s

#### EK3_ACC_P_NSE - Accelerometer noise (m/s^2)

**Description:** This control disturbance noise controls the growth of estimated error due to accelerometer measurement errors excluding bias. Increasing it makes the filter trust the accelerometer measurements less and other measurements more.

**Range:** 0.01-1.0 m/s²  
**Increment:** 0.01 m/s²  
**Units:** m/s²  
**User Level:** Advanced  
**Default:** 0.35 m/s² (all vehicles)

**Safety Considerations:**
- Affects velocity and position estimation accuracy
- Critical for navigation in GPS-denied environments
- Impacts EKF convergence time

**Vibration-Based Tuning:**
- **Low Vibration (<0.5 m/s² RMS):** 0.2-0.3 m/s²
- **Moderate Vibration (0.5-1.5 m/s²):** 0.35-0.5 m/s² (default range)
- **High Vibration (>1.5 m/s²):** 0.6-1.0 m/s²
- **Excessive Vibration:** Address mechanically before increasing parameter

### Bias Process Noise

#### EK3_GBIAS_P_NSE - Rate gyro bias stability (rad/s/s)

**Description:** This state process noise controls growth of the gyro delta angle bias state error estimate. Increasing it makes rate gyro bias estimation faster and noisier.

**Range:** 0.00001-0.001 rad/s²  
**User Level:** Advanced  
**Units:** rad/s²  
**Default:** 0.001 rad/s² (all vehicles)

**Safety Considerations:**
- Gyro bias affects long-term attitude accuracy
- Critical for missions without external attitude references
- Impacts yaw drift in GPS-denied flight

**Tuning Considerations:**
- **Temperature-Stable Environment:** 0.0005-0.001 rad/s²
- **Temperature Cycling:** 0.001-0.002 rad/s²
- **Long Duration Flights:** May need higher values for adaptation
- **Precision Applications:** Lower values for stability

#### EK3_ABIAS_P_NSE - Accelerometer bias stability (m/s^3)

**Description:** This noise controls the growth of the vertical accelerometer delta velocity bias state error estimate. Increasing it makes accelerometer bias estimation faster and noisier.

**Range:** 0.00001-0.02 m/s³  
**User Level:** Advanced  
**Units:** m/s³  
**Default:** 0.02 m/s³ (all vehicles)

**Safety Considerations:**
- Affects vertical velocity and altitude estimation
- Critical for altitude hold accuracy
- Impacts landing detection and terrain following

## Sensor Source Configuration

### Multi-Source Selection

The EKF3 supports multiple sensor sources for each measurement type through the EK3_SRCx parameters. These parameters are defined in the AP_NavEKF_Source subsystem and include:

#### Position Sources (EK3_SRC1_POSXY, EK3_SRC2_POSXY, EK3_SRC3_POSXY)
- **0:** GPS
- **3:** ExternalNav  
- **4:** Wheel Encoders
- **6:** None

#### Velocity Sources (EK3_SRC1_VELXY, EK3_SRC2_VELXY, EK3_SRC3_VELXY)  
- **0:** GPS
- **2:** ExternalNav
- **5:** Wheel Encoders
- **6:** None

#### Height Sources (EK3_SRC1_POSZ, EK3_SRC2_POSZ, EK3_SRC3_POSZ)
- **0:** GPS
- **1:** Barometer
- **2:** Rangefinder  
- **3:** ExternalNav
- **6:** None

**Vehicle-Specific Source Recommendations:**

**Multicopters:**
- Primary: GPS (0) for position/velocity, Barometer (1) for height
- Secondary: ExternalNav (3) for indoor/precision applications
- Emergency: None (6) for attitude-only flight

**Fixed-Wing:**
- Primary: GPS (0) for all sources - less dependent on barometer
- Secondary: Barometer (1) for height in GPS-denied areas
- Consider ExternalNav (3) for autonomous landing systems

**Rovers:**
- Primary: GPS (0) and Wheel Encoders (4/5) combination
- Height less critical - GPS (0) or None (6)
- ExternalNav (3) for warehouse/indoor applications

## Processing Options

### EK3_OPTIONS - Optional EKF behaviour

**Description:** EKF optional behaviour bitmask controlling advanced features.

**Bitmask Values:**
- **Bit 0 (JammingExpected):** Changes EKF behavior for GPS jamming environments
- **Bit 1 (Manual Lane Switching):** ⚠️ **DANGEROUS** - Disables automatic lane switching

**User Level:** Advanced  
**Default:** 0

**Safety Considerations:**
- ⚠️ **WARNING:** Bit 1 (Manual Lane Switching) is extremely dangerous
- Manual lane switching disables all automatic health checks
- Use with extreme caution and comprehensive understanding of EKF behavior

**JammingExpected (Bit 0) Behavior:**
- Requires stricter GPS quality checks before resuming GPS use after loss
- Controlled by EK3_GPS_CHECK and EK3_CHECK_SCALE parameters
- Prevents bad position estimates during GPS recovery
- Recommended for military/contested environments

### EK3_MAG_CAL - Magnetometer default fusion mode

**Description:** This determines when the filter will use the 3-axis magnetometer fusion model versus simpler magnetic heading fusion.

**Values:**
- **0:** When flying (Plane default) - Heading fusion on ground, 3-axis in flight
- **1:** When maneuvering - 3-axis only during maneuvers
- **2:** Never (Rover default) - Always heading fusion  
- **3:** After first climb yaw reset (Copter default) - 3-axis after first field reset
- **4:** Always - Always 3-axis fusion
- **5:** Use external yaw sensor (Deprecated - use EK3_SRCn_YAW)
- **6:** External yaw sensor with compass fallback (Deprecated)

**User Level:** Advanced  
**Reboot Required:** True

**Safety Considerations:**
- Mode 2 (Never) makes compass calibration errors harder to detect
- Reduces Copter EKF failsafe sensitivity
- 3-axis fusion requires stable magnetic environment

**Vehicle-Specific Recommendations:**
- **Copters:** 3 (default) - Balances accuracy with robustness
- **Planes:** 0 (default) - Optimized for forward flight
- **Rovers:** 2 (default) - Ground vehicles have different magnetic interference
- **High EMI Environments:** 2 for all vehicle types

### EK3_GPS_CHECK - GPS preflight check

**Description:** 1 byte bitmap controlling which GPS preflight checks are performed.

**Bitmask Values:**
- **Bit 0:** NSats - Number of satellites
- **Bit 1:** HDoP - Horizontal Dilution of Precision  
- **Bit 2:** Speed error
- **Bit 3:** Position error
- **Bit 4:** Yaw error
- **Bit 5:** Position drift
- **Bit 6:** Vertical speed
- **Bit 7:** Horizontal speed

**User Level:** Advanced  
**Default:** 31 (bits 0-4 enabled)

**Preset Configurations:**
- **0:** Bypass all checks (emergency only)
- **3:** Basic checks (NSats + HDoP only)
- **31:** Rigorous checks allowing mobile platform launch
- **255:** All checks (most restrictive)

**Safety Considerations:**
- ⚠️ **WARNING:** Setting to 0 bypasses all GPS safety checks
- Use 0 only in emergency situations or for testing
- Higher values may prevent legitimate operations (e.g., ship launch)

## Vehicle-Specific Parameter Recommendations

### Multicopter/Helicopter Optimized Settings

**High Precision Applications (Photography, Inspection):**
```
EK3_VELNE_M_NSE = 0.2    # Tighter GPS velocity tracking
EK3_POSNE_M_NSE = 0.3    # Improved position hold
EK3_ALT_M_NSE = 1.5      # Precise altitude control
EK3_VEL_I_GATE = 400     # Stricter velocity gates
EK3_POS_I_GATE = 400     # Stricter position gates
```

**Racing/Aerobatic Configuration:**
```
EK3_VELNE_M_NSE = 0.8    # Allow GPS rejection during aggressive maneuvers
EK3_VELD_M_NSE = 1.0     # Relaxed vertical velocity tracking
EK3_VEL_I_GATE = 800     # Wider gates for high dynamics
EK3_POS_I_GATE = 800     # Prevent GPS loss during rapid direction changes
EK3_GYRO_P_NSE = 0.02    # Account for higher gyro stress
EK3_ACC_P_NSE = 0.5      # Handle acceleration spikes
```

### Fixed-Wing Optimized Settings

**Long-Range/Survey Configuration:**
```
EK3_VELNE_M_NSE = 0.4    # Smooth velocity tracking for cruise
EK3_POSNE_M_NSE = 0.4    # Precise waypoint navigation
EK3_ALT_M_NSE = 2.5      # Stable altitude hold
EK3_WIND_P_NSE = 0.15    # Enhanced wind estimation
EK3_MAG_CAL = 0          # Optimized for forward flight
```

**VTOL Configuration:**
```
EK3_VELNE_M_NSE = 0.4    # Compromise between hover and forward flight
EK3_VELD_M_NSE = 0.6     # Handle vertical flight modes
EK3_ALT_M_NSE = 2.0      # Stable in both flight regimes
EK3_MAG_CAL = 3          # Better for multirotor hover phases
```

### Rover Optimized Settings

**High-Speed Applications:**
```
EK3_VELNE_M_NSE = 0.6    # Handle rapid direction changes
EK3_POSNE_M_NSE = 0.8    # Accommodate wheel slip
EK3_MAG_CAL = 2          # Simple heading fusion
EK3_WENC_VERR = 0.2      # Wheel encoder integration
```

**Precision Navigation:**
```
EK3_VELNE_M_NSE = 0.3    # Tight velocity control
EK3_POSNE_M_NSE = 0.4    # Precise position tracking
EK3_GPS_CHECK = 31       # Thorough GPS validation
```

### Submarine Applications

**Underwater Navigation:**
```
EK3_POSNE_M_NSE = 2.0    # Limited GPS availability
EK3_VELNE_M_NSE = 1.0    # Rely more on dead reckoning
EK3_MAG_CAL = 2          # Magnetic environment challenges
EK3_NOAID_M_NSE = 5.0    # Extended GPS-denied operation
```

## Environmental Tuning Guidelines

### Urban/Canyon Operations
- Increase EK3_POSNE_M_NSE to 1.0-2.0 m
- Increase EK3_VELNE_M_NSE to 0.8-1.5 m/s  
- Widen innovation gates: VEL_I_GATE and POS_I_GATE to 600-800
- Consider EK3_GLITCH_RAD = 0 with reduced gate sizes

### High Electromagnetic Interference
- Increase EK3_MAG_M_NSE to 0.1-0.3 Gauss
- Set EK3_MAG_CAL = 2 (heading fusion only)
- Increase EK3_MAG_I_GATE to 400-600
- Consider external compass isolation

### High Vibration Environments  
- Increase EK3_GYRO_P_NSE to 0.02-0.05 rad/s
- Increase EK3_ACC_P_NSE to 0.5-1.0 m/s²
- Monitor IMU health and address vibration mechanically first
- Consider anti-vibration mounts and balancing

### Extreme Weather Operations
- Increase EK3_ALT_M_NSE to 3.0-6.0 m during pressure changes
- Adjust EK3_WIND_P_NSE to 0.3-0.5 for gusty conditions
- Increase HGT_I_GATE to 600-800 for barometric turbulence
- Monitor weather data for pressure change rates

## Safety Warnings and Critical Parameters

### ⚠️ CRITICAL SAFETY PARAMETERS

1. **EK3_ENABLE:** Must match AHRS_EKF_TYPE setting - navigation failure if mismatched
2. **EK3_IMU_MASK:** Insufficient memory can prevent EKF startup
3. **EK3_OPTIONS Bit 1:** Manual lane switching disables all safety checks
4. **EK3_GPS_CHECK = 0:** Bypasses all GPS safety validation

### 🔥 HIGH IMPACT PARAMETERS

1. **EK3_GLITCH_RAD:** Affects GPS glitch recovery behavior
2. **Innovation Gates:** Too restrictive causes sensor rejection, too permissive allows bad data
3. **EK3_MAG_CAL:** Affects compass failsafe sensitivity
4. **Process Noise Parameters:** Fundamental to filter stability and performance

### ⚡ PERFORMANCE CRITICAL PARAMETERS

1. **EK3_IMU_MASK:** Multiple cores significantly increase CPU load
2. **EK3_LOG_LEVEL:** Full logging impacts performance on slower hardware
3. **Sensor source selection:** Multiple redundant sources increase computation

## Parameter Migration Notes

### Changes from EKF2 to EKF3

**Removed Parameters:**
- `EK2_GPS_DELAY` → Now uses GPS library delays (GPS_DELAY, GPS_DELAY2)
- `EK2_GSCL_P_NSE` → Functionality removed
- `EK2_MAG_P_NSE` → Split into EK3_MAGE_P_NSE and EK3_MAGB_P_NSE

**New Parameters in EKF3:**
- `EK3_DRAG_BCOEF_X/Y` - Ballistic drag coefficients for wind estimation
- `EK3_DRAG_MCOEF` - Momentum drag coefficient for multicopters
- `EK3_GSF_*` - Gaussian Sum Filter yaw estimation
- `EK3_SRCx_*` - Multi-source sensor configuration

### Version 4.0+ Changes

**Deprecated Parameters:**
- `EK3_MAG_CAL` values 5 and 6 → Use EK3_SRCn_YAW instead
- Direct external yaw sensor configuration moved to source system

**Enhanced Features:**
- Improved multi-GPS support through source selection
- Enhanced wheel odometry integration
- Advanced visual odometry error modeling

### Migration Recommendations

1. **From EKF2:** Review all parameters - don't assume direct equivalence
2. **Update Procedures:** Test parameter changes in SITL before field deployment  
3. **Backup Configurations:** Save working parameter sets before major changes
4. **Gradual Migration:** Change one parameter category at a time
5. **Validation:** Compare performance before/after with logged data

## Troubleshooting Common Issues

### GPS Rejection Problems
**Symptoms:** Frequent "GPS Glitch" or "EKF Lane Switch" messages
**Solutions:**
- Increase EK3_VEL_I_GATE and EK3_POS_I_GATE to 600-800
- Increase GPS noise parameters (EK3_VELNE_M_NSE, EK3_POSNE_M_NSE)
- Consider EK3_GLITCH_RAD = 0 with reduced gates (300)

### Poor Altitude Hold
**Symptoms:** Vehicle drifts up/down in altitude hold modes
**Solutions:**
- Check barometer for proper ventilation and protection
- Increase EK3_ALT_M_NSE if experiencing weather-related pressure changes
- Verify EK3_HGT_I_GATE not too restrictive (try 600-800)

### Compass/Yaw Issues  
**Symptoms:** "Bad Compass Health" or poor heading hold
**Solutions:**
- Increase EK3_MAG_M_NSE for electromagnetic interference
- Change EK3_MAG_CAL to 2 (heading fusion) in problematic environments
- Check compass calibration and mounting orientation

### EKF Lane Switching
**Symptoms:** Frequent automatic switching between EKF cores
**Solutions:**
- Monitor XKF messages to identify failing core
- Address underlying sensor issues (vibration, interference, calibration)
- Adjust EK3_ERR_THRESH to reduce switching sensitivity
- Consider reducing number of active cores if one consistently fails

## Conclusion

The EKF3 parameter system provides extensive configurability for diverse applications and environments. Proper parameter tuning is critical for safe and reliable autonomous operation. Always test parameter changes thoroughly in simulation and controlled environments before field deployment.

For additional support:
- ArduPilot Wiki: https://ardupilot.org/copter/docs/common-apm-navigation-extended-kalman-filter-overview.html
- Community Forums: https://discuss.ardupilot.org/
- Developer Documentation: https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_NavEKF3

**Document Version:** 1.0  
**Last Updated:** 2024  
**Compatibility:** ArduPilot 4.0+

---
*This documentation is part of the ArduPilot comprehensive code documentation initiative, enhancing existing @Param tags with detailed descriptions, safety implications, and vehicle-specific tuning guidance.*