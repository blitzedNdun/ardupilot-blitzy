# ArduPilot EKF2 Parameter Reference

This document provides comprehensive documentation for all Extended Kalman Filter 2 (EKF2) tuning parameters. EKF2 is ArduPilot's primary inertial navigation system that fuses data from multiple sensors to provide accurate estimates of vehicle position, velocity, and attitude.

## Overview

The EKF2 system uses a 24-state Extended Kalman Filter to estimate vehicle navigation state by fusing measurements from:
- Inertial Measurement Units (IMU) - gyroscopes and accelerometers
- Global Navigation Satellite Systems (GPS/GNSS)
- Magnetometers (compass)
- Barometric pressure sensors
- Rangefinders
- Optical flow sensors
- Airspeed sensors
- External navigation systems

**⚠️ SAFETY WARNING:** Incorrect parameter tuning can lead to poor navigation performance, loss of vehicle control, or crashes. Always test parameter changes in controlled environments before operational use.

## Parameter Categories

- [System Control Parameters](#system-control-parameters)
- [GPS Measurement Parameters](#gps-measurement-parameters)
- [Height Measurement Parameters](#height-measurement-parameters)
- [Magnetometer Parameters](#magnetometer-parameters)
- [Airspeed Parameters](#airspeed-parameters)
- [Rangefinder Parameters](#rangefinder-parameters)
- [Optical Flow Parameters](#optical-flow-parameters)
- [Process Noise Parameters](#process-noise-parameters)
- [Innovation Gate Parameters](#innovation-gate-parameters)
- [Advanced Configuration](#advanced-configuration)

---

## System Control Parameters

### EK2_ENABLE

**Description:** Master enable/disable control for EKF2. When enabled, EKF2 algorithms run but may not be used for flight control unless AHRS_EKF_TYPE=2.

**@Param Tags:**
- @Values: 0:Disabled, 1:Enabled
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Enables or disables the EKF2 navigation filter. When set to 1, EKF2 will initialize and run its algorithms, consuming CPU resources and updating navigation estimates. However, the flight control system will only use EKF2 outputs if AHRS_EKF_TYPE is set to 2.

**Safety Considerations:**
- ⚠️ **CRITICAL:** Changing this parameter requires a reboot to take effect
- ⚠️ **WARNING:** Disabling EKF2 while AHRS_EKF_TYPE=2 will cause navigation failure
- Always verify AHRS_EKF_TYPE setting when changing this parameter

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** Enable (1) for advanced navigation capabilities
- **Plane:** Enable (1) for autonomous flight modes and improved navigation
- **Rover:** Enable (1) for GPS-denied navigation using wheel encoders or optical flow
- **Sub:** Enable (1) for underwater navigation with external positioning systems

**Tuning Guidance:**
Set to 1 during initial setup and configuration. Only disable for troubleshooting or when using alternative navigation systems.

**Default Values:**
- All vehicles: 0 (Disabled by default, user must explicitly enable)

---

### EK2_IMU_MASK

**Description:** Bitmask selecting which IMUs to use for EKF2 instances. Each bit corresponds to an IMU, allowing multiple independent EKF2 cores for redundancy.

**@Param Tags:**
- @Bitmask: 0:FirstIMU,1:SecondIMU,2:ThirdIMU,3:FourthIMU,4:FifthIMU,5:SixthIMU
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Controls which IMU sensors are used to create separate EKF2 filter instances. Each enabled IMU creates an independent EKF2 core that processes navigation data separately. The primary core is automatically selected based on health and consistency metrics.

**Safety Considerations:**
- ⚠️ **CRITICAL:** Requires sufficient memory and processing power for multiple cores
- ⚠️ **WARNING:** Too many cores can exceed system resources, causing EKF2 initialization failure
- Multiple cores provide redundancy but increase computational load

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** Use 3 (first two IMUs) for redundancy
- **Plane:** Use 3 (first two IMUs) for improved reliability during long flights
- **Rover:** Use 1 (first IMU only) unless redundancy is critical
- **Sub:** Use 3 (first two IMUs) for underwater navigation reliability

**Tuning Guidance:**
- Start with 3 (first two IMUs) for most applications
- Monitor CPU usage and memory consumption when using multiple cores
- Ensure IMUs are properly calibrated before enabling multiple cores

**Default Values:**
- All vehicles: 3 (First and Second IMU)

---

## GPS Measurement Parameters

### EK2_GPS_TYPE

**Description:** Controls how GPS velocity and position measurements are used in the navigation filter.

**@Param Tags:**
- @Values: 0:GPS 3D Vel and 2D Pos, 1:GPS 2D vel and 2D pos, 2:GPS 2D pos, 3:No GPS
- @User: Advanced

**Enhanced Description:**
Determines which GPS measurements are fused into the navigation filter:
- Mode 0: Uses 3D velocity (North, East, Down) and 2D position (North, East)
- Mode 1: Uses 2D velocity (North, East) and 2D position (North, East)
- Mode 2: Uses only 2D position (North, East)
- Mode 3: Disables GPS use entirely

**Safety Considerations:**
- ⚠️ **WARNING:** Mode 3 (No GPS) requires alternative position references (optical flow, external navigation)
- Mode 2 reduces navigation accuracy in environments with poor GPS vertical velocity
- Mode 1 useful when GPS vertical velocity is unreliable

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** Mode 0 for best performance, Mode 1 if vertical velocity is poor
- **Plane:** Mode 0 preferred, Mode 1 acceptable for most flights
- **Rover:** Mode 0 or 1 depending on terrain and GPS quality
- **Sub:** Mode 3 with external positioning systems

**Tuning Guidance:**
- Monitor GPS velocity accuracy in flight logs
- Switch to Mode 1 if GPS vertical velocity shows excessive noise
- Use Mode 2 only in GPS-challenging environments with good optical flow

**Default Values:**
- All vehicles: 0 (3D velocity and 2D position)

---

### EK2_VELNE_M_NSE

**Description:** GPS horizontal velocity measurement noise, representing the expected RMS error in GPS velocity measurements.

**@Param Tags:**
- @Range: 0.05 5.0
- @Increment: 0.05
- @User: Advanced
- @Units: m/s

**Enhanced Description:**
Sets the assumed noise level for GPS horizontal (North-East) velocity measurements. This parameter directly affects how much the filter trusts GPS velocity data relative to other sensors. Higher values make the filter less responsive to GPS velocity changes but more robust to GPS errors.

**Safety Considerations:**
- ⚠️ **WARNING:** Values too low (<0.1) can cause filter instability with noisy GPS
- ⚠️ **WARNING:** Values too high (>2.0) reduce navigation accuracy and responsiveness
- Monitor GPS velocity innovations to ensure appropriate setting

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 0.3 m/s (requires precise velocity control)
- **Plane:** 0.5 m/s (can tolerate more velocity uncertainty)
- **Rover:** 0.5 m/s (ground-based navigation)
- **Sub:** 0.7 m/s (underwater operations with external nav)

**Tuning Guidance:**
- Check GPS receiver specifications for velocity accuracy
- Monitor GPS velocity innovations in flight logs (should be <2x this value typically)
- Increase if GPS velocity shows excessive noise or multipath effects
- Decrease slightly if GPS is very accurate and stable

**Parameter Interactions:**
- Affects EK2_VEL_I_GATE: Innovation gates should be adjusted if noise is changed significantly
- Interacts with EK2_WIND_P_NSE: Higher GPS noise may require higher wind process noise

**Default Values:**
- Copter/Helicopter: 0.3 m/s
- Plane: 0.5 m/s
- Rover: 0.5 m/s

---

### EK2_VELD_M_NSE

**Description:** GPS vertical velocity measurement noise, representing the expected RMS error in GPS vertical velocity measurements.

**@Param Tags:**
- @Range: 0.05 5.0
- @Increment: 0.05
- @User: Advanced
- @Units: m/s

**Enhanced Description:**
Sets the assumed noise level for GPS vertical (Down) velocity measurements. GPS vertical velocity is typically less accurate than horizontal velocity due to geometric dilution of precision. This parameter should reflect the expected vertical velocity accuracy of your GPS receiver.

**Safety Considerations:**
- ⚠️ **WARNING:** GPS vertical velocity is often poor quality, especially in challenging environments
- ⚠️ **CAUTION:** Too low values can cause altitude control instability
- Consider disabling GPS vertical velocity (EK2_GPS_TYPE=1) if quality is poor

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 0.5 m/s (critical for altitude control)
- **Plane:** 0.7 m/s (less critical due to airspeed reference)
- **Rover:** 0.7 m/s (minimal impact on ground operations)
- **Sub:** 0.7 m/s (if GPS used at surface)

**Tuning Guidance:**
- GPS vertical velocity is typically 2-3x worse than horizontal velocity
- Monitor GPS velocity innovations for vertical axis
- Increase if seeing excessive vertical velocity innovations
- Consider switching to EK2_GPS_TYPE=1 if vertical velocity is unreliable

**Parameter Interactions:**
- Works with EK2_GPS_TYPE: Only used when GPS_TYPE=0
- Affects barometer fusion: Poor GPS vertical velocity increases reliance on barometer

**Default Values:**
- Copter/Helicopter: 0.5 m/s
- Plane: 0.7 m/s
- Rover: 0.7 m/s

---

### EK2_VEL_I_GATE

**Description:** Innovation gate for GPS velocity measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting GPS velocity measurements that are inconsistent with the filter's predictions. The innovation (difference between predicted and measured velocity) is compared against this gate. Values are expressed as a percentage, where 300 means 3 standard deviations.

**Safety Considerations:**
- ⚠️ **WARNING:** Gates too strict (<200) may reject good measurements in challenging environments
- ⚠️ **WARNING:** Gates too loose (>800) may accept poor quality measurements
- Monitor GPS velocity innovation ratios in flight logs

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 500 (balanced performance and robustness)
- **Plane:** 500 (standard setting for most applications)
- **Rover:** 500 (ground-based navigation)
- **Sub:** Not applicable (typically no GPS)

**Tuning Guidance:**
- Monitor velTestRatio in flight logs - should typically be <1.0
- Increase gate if good GPS measurements are being rejected
- Decrease gate if poor GPS measurements are being accepted
- Coordinate with GPS noise parameters (EK2_VELNE_M_NSE, EK2_VELD_M_NSE)

**Parameter Interactions:**
- Directly related to GPS velocity noise parameters
- Affects GPS velocity fusion frequency and filter responsiveness

**Default Values:**
- All vehicles: 500 (5 standard deviations)

---

### EK2_POSNE_M_NSE

**Description:** GPS horizontal position measurement noise, representing the expected RMS error in GPS position measurements.

**@Param Tags:**
- @Range: 0.1 10.0
- @Increment: 0.1
- @User: Advanced
- @Units: m

**Enhanced Description:**
Sets the assumed noise level for GPS horizontal position measurements. This value should reflect the expected accuracy of your GPS receiver in typical operating conditions. Higher values make the filter less responsive to GPS position changes but more robust to GPS multipath and errors.

**Safety Considerations:**
- ⚠️ **WARNING:** Values too low can cause position jumps with GPS multipath
- ⚠️ **WARNING:** Values too high reduce position accuracy and increase drift
- Consider environmental factors affecting GPS accuracy

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 1.0 m (requires precise positioning)
- **Plane:** 1.0 m (good positioning for autonomous flight)
- **Rover:** 1.0 m (ground-based navigation)
- **Sub:** Not applicable (typically no GPS)

**Tuning Guidance:**
- Check GPS receiver specifications for position accuracy
- Monitor GPS position innovations in flight logs
- Increase in areas with poor GPS reception or multipath
- RTK GPS may allow lower values (0.1-0.5m)
- Standard GPS typically requires 1.0-2.0m

**Parameter Interactions:**
- Affects EK2_POS_I_GATE: Innovation gates should match noise assumptions
- Interacts with EK2_GLITCH_RAD: Position glitch detection threshold

**Default Values:**
- All vehicles: 1.0 m

---

### EK2_POS_I_GATE

**Description:** Innovation gate for GPS position measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting GPS position measurements that are inconsistent with the filter's predictions. The innovation (difference between predicted and measured position) is compared against this gate. This helps reject GPS measurements affected by multipath or other errors.

**Safety Considerations:**
- ⚠️ **WARNING:** Too strict gates may cause GPS loss in challenging environments
- ⚠️ **WARNING:** Too loose gates may accept poor GPS positions, degrading navigation
- Monitor GPS position innovation ratios in flight logs

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 500 (balanced performance)
- **Plane:** 500 (suitable for most flight conditions)
- **Rover:** 500 (ground-based operation)
- **Sub:** Not applicable

**Tuning Guidance:**
- Monitor posTestRatio in flight logs - should typically be <1.0
- Increase if good GPS positions are being rejected
- Decrease if poor GPS positions are being accepted
- Coordinate with EK2_POSNE_M_NSE settings

**Parameter Interactions:**
- Directly related to GPS position noise parameter
- Affects GPS position fusion frequency and accuracy

**Default Values:**
- All vehicles: 500 (5 standard deviations)

---

### EK2_GLITCH_RAD

**Description:** GPS glitch detection radius - maximum allowed position discrepancy before resetting filter states to GPS.

**@Param Tags:**
- @Range: 10 100
- @Increment: 5
- @User: Advanced
- @Units: m

**Enhanced Description:**
Sets the maximum radial distance between filter-predicted position and GPS-measured position before the filter resets its position and velocity states to match GPS. This protects against long-term drift in GPS-denied environments but allows GPS to correct accumulated errors.

**Safety Considerations:**
- ⚠️ **CRITICAL:** Large glitch radius allows more position error accumulation
- ⚠️ **WARNING:** Small glitch radius may cause frequent resets in challenging GPS environments
- Monitor GPS glitch events in flight logs

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 25 m (tight positioning requirements)
- **Plane:** 25 m (acceptable for most missions)
- **Rover:** 25 m (ground navigation tolerance)
- **Sub:** Not applicable

**Tuning Guidance:**
- Increase in areas with poor GPS quality or frequent multipath
- Decrease for missions requiring high position accuracy
- Monitor filter reset events - frequent resets indicate issues
- Consider environmental factors and mission requirements

**Parameter Interactions:**
- Related to EK2_POSNE_M_NSE: Should be larger than expected GPS noise
- Affects position reset frequency and navigation continuity

**Default Values:**
- All vehicles: 25 m

---

### EK2_GPS_CHECK

**Description:** Bitmask controlling which GPS pre-flight checks are performed before using GPS for navigation.

**@Param Tags:**
- @Bitmask: 0:NSats,1:HDoP,2:speed error,3:position error,4:yaw error,5:pos drift,6:vert speed,7:horiz speed
- @User: Advanced

**Enhanced Description:**
Controls which GPS quality checks must pass before the filter uses GPS for navigation:
- Bit 0: Number of satellites (≥6 required)
- Bit 1: Horizontal Dilution of Precision (HDoP ≤2.5)
- Bit 2: Speed error/accuracy
- Bit 3: Position error/accuracy
- Bit 4: Yaw error consistency
- Bit 5: Position drift during static periods
- Bit 6: Vertical speed consistency
- Bit 7: Horizontal speed consistency

**Safety Considerations:**
- ⚠️ **WARNING:** Bypassing checks (set to 0) can allow poor GPS to degrade navigation
- ⚠️ **CAUTION:** Too strict checking may prevent GPS use in marginal conditions
- All checks (255) provides maximum safety but may be overly restrictive

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 31 (rigorous checks while allowing launch from moving platform)
- **Plane:** 31 (suitable for runway operations)
- **Rover:** 31 (appropriate for ground operations)
- **Sub:** 0 (typically no GPS use)

**Tuning Guidance:**
- Use 31 for most applications (checks 0-4)
- Use 255 for maximum safety in critical applications
- Use 3 for minimal checking (satellites and HDoP only)
- Use 0 only for testing or special circumstances

**Parameter Interactions:**
- Works with EK2_CHECK_SCALE to adjust threshold strictness
- Affects GPS availability and navigation initialization time

**Default Values:**
- All vehicles: 31

---

### EK2_CHECK_SCALE

**Description:** Scales the GPS accuracy thresholds used in pre-flight checks.

**@Param Tags:**
- @Range: 50 200
- @User: Advanced
- @Units: %

**Enhanced Description:**
Multiplier applied to GPS accuracy thresholds during pre-flight checks. 100% uses default thresholds, higher values make checks more permissive, lower values make checks stricter. This allows adaptation to different GPS receiver capabilities and environmental conditions.

**Safety Considerations:**
- ⚠️ **WARNING:** Values >150% may accept poor quality GPS
- ⚠️ **WARNING:** Values <75% may be overly restrictive for standard GPS receivers
- Monitor GPS check status and failures

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 100% (standard thresholds)
- **Plane:** 150% (slightly more permissive for fixed-wing operations)
- **Rover:** 100% (standard for ground operations)
- **Sub:** Not applicable

**Tuning Guidance:**
- Increase if good GPS is being rejected by pre-flight checks
- Decrease for critical missions requiring high GPS accuracy
- Monitor pre-flight check results in system messages

**Parameter Interactions:**
- Modifies thresholds used by EK2_GPS_CHECK
- Affects GPS availability for navigation

**Default Values:**
- Copter/Helicopter: 100%
- Plane: 150%
- Rover: 100%

---

## Height Measurement Parameters

### EK2_ALT_SOURCE

**Description:** Primary altitude sensor source for the EKF height estimation.

**@Param Tags:**
- @Values: 0:Use Baro, 1:Use Range Finder, 2:Use GPS, 3:Use Range Beacon
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Selects the primary sensor for height measurements. The barometer provides the best relative altitude accuracy, while GPS provides absolute altitude. Range finders and beacons can provide height above ground for specific applications.

**Safety Considerations:**
- ⚠️ **CRITICAL:** Range finder selection requires appropriate EK2_RNG_USE_HGT configuration
- ⚠️ **WARNING:** GPS altitude is less accurate than barometer for relative height
- ⚠️ **WARNING:** Range beacon requires proper beacon system configuration

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 0 (Barometer) for most applications, 1 (Range Finder) for precision landing
- **Plane:** 0 (Barometer) for normal flight, 2 (GPS) for long flights with pressure changes
- **Rover:** 0 (Barometer) or 2 (GPS) depending on application
- **Sub:** 2 (GPS) when at surface, 3 (Range Beacon) underwater

**Tuning Guidance:**
- Barometer provides best short-term accuracy
- GPS provides long-term stability but with more noise
- Range finder suitable for low-altitude precision operations
- Consider environmental factors affecting each sensor type

**Parameter Interactions:**
- Works with EK2_RNG_USE_HGT when range finder is selected
- Affects height innovation gating and noise parameters

**Default Values:**
- All vehicles: 0 (Barometer)

---

### EK2_ALT_M_NSE

**Description:** RMS noise value for the primary altitude measurement.

**@Param Tags:**
- @Range: 0.1 10.0
- @Increment: 0.1
- @User: Advanced
- @Units: m

**Enhanced Description:**
Sets the expected noise level for the primary altitude sensor (typically barometer). This affects how quickly the filter responds to altitude changes and how much it trusts the altitude sensor relative to other height sources.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values can cause altitude oscillations with barometer noise
- ⚠️ **WARNING:** Too high values reduce altitude accuracy and responsiveness
- Consider environmental factors affecting barometer accuracy

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 3.0 m (good balance for hover and climb performance)
- **Plane:** 3.0 m (suitable for flight operations)
- **Rover:** 3.0 m (adequate for ground navigation)
- **Sub:** 3.0 m (when using barometer near surface)

**Tuning Guidance:**
- Monitor altitude innovations in flight logs
- Increase if barometer shows excessive noise or pressure changes
- Decrease if barometer is very stable and accurate
- Consider weather conditions and operating environment

**Parameter Interactions:**
- Affects EK2_HGT_I_GATE: Innovation gates should match noise assumptions
- Influences height source selection and fusion frequency

**Default Values:**
- All vehicles: 3.0 m

---

### EK2_HGT_I_GATE

**Description:** Innovation gate for height measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting height measurements that are inconsistent with the filter's predictions. This helps reject erroneous altitude readings while allowing legitimate height changes.

**Safety Considerations:**
- ⚠️ **WARNING:** Too strict gates may reject valid height measurements during rapid altitude changes
- ⚠️ **WARNING:** Too loose gates may accept erroneous altitude readings
- Monitor height innovation ratios in flight logs

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 500 (allows for rapid altitude changes)
- **Plane:** 500 (suitable for normal flight operations)
- **Rover:** 500 (adequate for ground operations)
- **Sub:** 500 (when using altitude sensors)

**Tuning Guidance:**
- Monitor hgtTestRatio in flight logs - should typically be <1.0
- Increase if valid height measurements are being rejected
- Decrease if poor height measurements are being accepted
- Consider altitude change rates for your vehicle type

**Parameter Interactions:**
- Directly related to EK2_ALT_M_NSE altitude noise parameter
- Affects altitude fusion frequency and accuracy

**Default Values:**
- All vehicles: 500 (5 standard deviations)

---

### EK2_HGT_DELAY

**Description:** Time delay between height measurements and inertial measurements.

**@Param Tags:**
- @Range: 0 250
- @Increment: 10
- @User: Advanced
- @Units: ms
- @RebootRequired: True

**Enhanced Description:**
Compensates for the processing delay in height sensors relative to IMU measurements. Proper delay compensation is crucial for accurate height estimation, especially during dynamic maneuvers.

**Safety Considerations:**
- ⚠️ **CRITICAL:** Incorrect delay can cause height estimation errors during rapid altitude changes
- ⚠️ **WARNING:** Changes require reboot to take effect
- Verify delay values with sensor specifications

**Vehicle-Specific Recommendations:**
- **All vehicles:** 60 ms (typical for most barometer sensors)

**Tuning Guidance:**
- Consult sensor datasheets for processing delays
- Adjust if height tracking shows systematic lags during altitude changes
- Typical values: Barometer 60ms, GPS 200ms, Range finder 20ms

**Parameter Interactions:**
- Critical for accurate height fusion timing
- Affects height estimation accuracy during dynamic flight

**Default Values:**
- All vehicles: 60 ms

---

### EK2_RNG_USE_HGT

**Description:** Percentage of range finder maximum range below which range finder is used as primary height source.

**@Param Tags:**
- @Range: -1 70
- @Increment: 1
- @User: Advanced
- @Units: %

**Enhanced Description:**
When set to a positive value, the range finder becomes the primary height source when below this percentage of its maximum range. Set to -1 to disable range finder height fusion. This enables precision height control near the ground while using barometer at higher altitudes.

**Safety Considerations:**
- ⚠️ **WARNING:** Range finder switching can cause height steps if not properly tuned
- ⚠️ **WARNING:** Requires stable terrain for reliable operation
- ⚠️ **CAUTION:** Only works with EK2_ALT_SOURCE = 0 or 2

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 70% for precision landing, -1 for general flight
- **Plane:** -1 (typically not used)
- **Rover:** 70% for terrain following
- **Sub:** -1 (not applicable)

**Tuning Guidance:**
- Enable only when terrain is stable and suitable for range finder
- Monitor height source switching in flight logs
- Ensure range finder is properly calibrated and oriented
- Consider EK2_RNG_USE_SPD limitations

**Parameter Interactions:**
- Works with EK2_RNG_USE_SPD to limit range finder use by speed
- Requires EK2_ALT_SOURCE = 0 or 2 to function
- Affects EK2_TERR_GRAD terrain gradient assumptions

**Default Values:**
- All vehicles: -1 (Disabled)

---

### EK2_RNG_USE_SPD

**Description:** Maximum horizontal ground speed for using range finder as primary height source.

**@Param Tags:**
- @Range: 2.0 6.0
- @Increment: 0.5
- @User: Advanced
- @Units: m/s

**Enhanced Description:**
Limits range finder height fusion to low-speed operations. Above this ground speed, the system switches back to the primary altitude source to avoid issues with range finder accuracy during fast horizontal movement.

**Safety Considerations:**
- ⚠️ **WARNING:** Speed transitions can cause height jumps if sensors disagree
- ⚠️ **CAUTION:** Suitable only for precision operations near ground
- Monitor height source transitions

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 2.0 m/s (precision landing and low-speed flight)
- **Plane:** Not typically used
- **Rover:** 2.0 m/s (low-speed terrain following)
- **Sub:** Not applicable

**Tuning Guidance:**
- Set based on maximum speed for precision height operations
- Monitor height switching during speed changes
- Ensure smooth transitions between height sources

**Parameter Interactions:**
- Works with EK2_RNG_USE_HGT to enable range finder height
- Affects height source selection based on vehicle dynamics

**Default Values:**
- All vehicles: 2.0 m/s

---

## Magnetometer Parameters

### EK2_MAG_M_NSE

**Description:** RMS noise value for magnetometer measurements.

**@Param Tags:**
- @Range: 0.01 0.5
- @Increment: 0.01
- @User: Advanced
- @Units: Gauss

**Enhanced Description:**
Sets the expected noise level for magnetometer (compass) measurements. This parameter affects how much the filter trusts magnetometer readings for heading estimation and magnetic field learning.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values can cause heading instability in magnetically noisy environments
- ⚠️ **WARNING:** Too high values reduce heading accuracy and responsiveness
- Consider magnetic interference sources near vehicle

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.05 Gauss (suitable for most magnetometers)

**Tuning Guidance:**
- Check magnetometer specifications for noise characteristics
- Increase in magnetically noisy environments (urban areas, power lines)
- Decrease for very quiet magnetic environments
- Monitor magnetometer innovations in flight logs

**Parameter Interactions:**
- Affects EK2_MAG_I_GATE innovation gating
- Influences EK2_MAG_CAL fusion mode selection
- Related to EK2_MAGE_P_NSE and EK2_MAGB_P_NSE process noise

**Default Values:**
- All vehicles: 0.05 Gauss

---

### EK2_MAG_CAL

**Description:** Magnetometer fusion mode controlling when 3-axis magnetic field states are used versus simple heading fusion.

**@Param Tags:**
- @Values: 0:When flying,1:When manoeuvring,2:Never,3:After first climb yaw reset,4:Always
- @User: Advanced

**Enhanced Description:**
Controls the magnetometer fusion algorithm:
- 0: Heading fusion on ground, 3-axis fusion in flight
- 1: 3-axis fusion only during maneuvers
- 2: Heading fusion always (recommended for varying magnetic fields)
- 3: Heading fusion on ground, 3-axis after first in-air yaw reset (copter default)
- 4: 3-axis fusion always

**Safety Considerations:**
- ⚠️ **WARNING:** 3-axis fusion requires stable magnetic environment
- ⚠️ **WARNING:** Heading-only fusion reduces magnetic interference sensitivity
- ⚠️ **CRITICAL:** Mode 2 recommended for rovers and magnetically noisy environments

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 3 (after first climb yaw reset)
- **Plane:** 0 (when flying)
- **Rover:** 2 (never - heading only)
- **Sub:** 2 (never - heading only)

**Tuning Guidance:**
- Use mode 2 in urban areas or near metal structures
- Use mode 0 or 3 in magnetically clean environments
- Monitor magnetic field learning and yaw performance
- Consider external magnetic disturbances

**Parameter Interactions:**
- Affects magnetic field state learning (EK2_MAGE_P_NSE, EK2_MAGB_P_NSE)
- Influences yaw estimation accuracy and stability
- Works with EK2_MAG_MASK for core-specific overrides

**Default Values:**
- Copter/Helicopter: 3
- Plane: 0
- Rover: 2

---

### EK2_MAG_I_GATE

**Description:** Innovation gate for magnetometer measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting magnetometer measurements that are inconsistent with the filter's predictions. This helps reject compass readings affected by magnetic interference while allowing legitimate heading changes.

**Safety Considerations:**
- ⚠️ **WARNING:** Too strict gates may reject valid compass readings during rapid yaw changes
- ⚠️ **WARNING:** Too loose gates may accept magnetically interfered readings
- Monitor magnetometer innovation ratios

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 300 (allows for rapid yaw changes)
- **Plane:** 300 (suitable for normal flight operations)
- **Rover:** 300 (adequate for ground operations)
- **Sub:** 300 (when using compass)

**Tuning Guidance:**
- Monitor magTestRatio in flight logs - should typically be <1.0
- Increase if valid compass readings are being rejected
- Decrease if poor compass readings are being accepted
- Consider yaw change rates for your vehicle type

**Parameter Interactions:**
- Directly related to EK2_MAG_M_NSE magnetometer noise parameter
- Affects compass fusion frequency and heading accuracy

**Default Values:**
- All vehicles: 300 (3 standard deviations)

---

### EK2_MAGE_P_NSE

**Description:** Process noise for earth magnetic field state estimation.

**@Param Tags:**
- @Range: 0.00001 0.01
- @User: Advanced
- @Units: Gauss/s

**Enhanced Description:**
Controls how quickly the filter learns and adapts to changes in the earth's magnetic field. Higher values allow faster adaptation to magnetic field changes but may increase noise in magnetic field estimates.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values can cause magnetic field instability
- ⚠️ **WARNING:** Too low values prevent adaptation to magnetic field changes
- Consider magnetic declination changes and local magnetic anomalies

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.001 Gauss/s (default provides good balance)

**Tuning Guidance:**
- Increase if operating in areas with significant magnetic field variations
- Decrease for magnetically stable environments
- Monitor magnetic field learning convergence
- Consider geographic location and magnetic declination changes

**Parameter Interactions:**
- Works with EK2_MAG_CAL fusion mode selection
- Affects EK2_MAGB_P_NSE body magnetic field estimation
- Influences compass calibration and heading accuracy

**Default Values:**
- All vehicles: 0.001 Gauss/s

---

### EK2_MAGB_P_NSE

**Description:** Process noise for body magnetic field (magnetometer bias) state estimation.

**@Param Tags:**
- @Range: 0.00001 0.01
- @User: Advanced
- @Units: Gauss/s

**Enhanced Description:**
Controls how quickly the filter learns magnetometer bias changes. This accounts for magnetic fields generated by the vehicle itself, such as from motors, batteries, or metal structures.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values can cause compass calibration instability
- ⚠️ **WARNING:** Too low values prevent adaptation to vehicle magnetic field changes
- Monitor compass calibration stability

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.0001 Gauss/s (conservative default)

**Tuning Guidance:**
- Increase if vehicle magnetic signature changes significantly (e.g., payload changes)
- Decrease for magnetically stable vehicle configurations
- Monitor compass offset learning
- Consider vehicle modifications affecting magnetic field

**Parameter Interactions:**
- Works with EK2_MAGE_P_NSE earth magnetic field estimation
- Affects compass calibration and bias correction
- Influences heading accuracy and magnetic interference rejection

**Default Values:**
- All vehicles: 0.0001 Gauss/s

---

### EK2_YAW_M_NSE

**Description:** RMS noise value for yaw measurements from magnetometer.

**@Param Tags:**
- @Range: 0.05 1.0
- @Increment: 0.05
- @User: Advanced
- @Units: rad

**Enhanced Description:**
Sets the expected noise level for yaw (heading) measurements derived from the magnetometer. This affects how much the filter trusts compass-based heading information relative to other yaw sources.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values can cause heading instability in magnetically noisy environments
- ⚠️ **WARNING:** Too high values reduce heading accuracy and response
- Consider magnetic declination accuracy and local magnetic disturbances

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.5 rad (≈29 degrees, suitable for most applications)

**Tuning Guidance:**
- Increase in magnetically challenging environments
- Decrease with high-quality compass and stable magnetic environment
- Monitor yaw innovations and heading accuracy
- Consider magnetic declination uncertainty

**Parameter Interactions:**
- Affects EK2_YAW_I_GATE innovation gating
- Works with magnetometer fusion mode (EK2_MAG_CAL)
- Influences yaw estimation accuracy

**Default Values:**
- All vehicles: 0.5 rad

---

### EK2_YAW_I_GATE

**Description:** Innovation gate for yaw measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting yaw measurements that are inconsistent with the filter's predictions. This helps reject compass heading readings affected by magnetic interference.

**Safety Considerations:**
- ⚠️ **WARNING:** Too strict gates may reject valid heading measurements during rapid turns
- ⚠️ **WARNING:** Too loose gates may accept magnetically interfered headings
- Monitor yaw innovation ratios

**Vehicle-Specific Recommendations:**
- **All vehicles:** 300 (suitable for most applications)

**Tuning Guidance:**
- Monitor yawTestRatio in flight logs - should typically be <1.0
- Increase if valid heading measurements are being rejected
- Decrease if poor heading measurements are being accepted
- Consider turn rates and magnetic environment

**Parameter Interactions:**
- Directly related to EK2_YAW_M_NSE yaw noise parameter
- Affects heading fusion frequency and accuracy

**Default Values:**
- All vehicles: 300 (3 standard deviations)

---

### EK2_MAG_MASK

**Description:** Bitmask forcing specific EKF cores to use simple heading magnetometer fusion instead of 3-axis fusion.

**@Param Tags:**
- @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Allows specific EKF cores to use heading-only magnetometer fusion regardless of the EK2_MAG_CAL setting. This provides a backup for flight in magnetically challenging environments where 3-axis fusion may be unreliable.

**Safety Considerations:**
- ⚠️ **WARNING:** Using different fusion algorithms on different cores increases likelihood of core switches
- ⚠️ **CAUTION:** Heading-only fusion provides less magnetic interference rejection
- Consider for backup navigation in challenging magnetic environments

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0 (no override, use EK2_MAG_CAL setting)

**Tuning Guidance:**
- Use only in magnetically challenging environments as backup
- Monitor core switching behavior with different fusion modes
- Consider environmental magnetic conditions

**Parameter Interactions:**
- Overrides EK2_MAG_CAL for selected cores
- Affects core selection and switching behavior
- Influences navigation consistency across cores

**Default Values:**
- All vehicles: 0 (No override)

---

### EK2_MAG_EF_LIM

**Description:** Limit on difference between learned earth magnetic field and World Magnetic Model tables.

**@Param Tags:**
- @Range: 0 500
- @User: Advanced
- @Units: mGauss

**Enhanced Description:**
Limits how much the learned earth magnetic field can deviate from the World Magnetic Model (WMM) tables. This prevents the filter from learning incorrect magnetic field values due to local magnetic anomalies.

**Safety Considerations:**
- ⚠️ **WARNING:** Zero value disables WMM table use entirely
- ⚠️ **CAUTION:** Too restrictive limits may prevent adaptation to local magnetic conditions
- Consider local magnetic declination accuracy

**Vehicle-Specific Recommendations:**
- **All vehicles:** 50 mGauss (reasonable limit for most locations)

**Tuning Guidance:**
- Increase in areas with known magnetic anomalies
- Decrease for high magnetic field accuracy requirements
- Set to 0 to disable WMM comparison if tables are inaccurate
- Monitor magnetic field learning convergence

**Parameter Interactions:**
- Works with magnetic field learning (EK2_MAGE_P_NSE)
- Affects magnetic declination accuracy
- Influences compass calibration behavior

**Default Values:**
- All vehicles: 50 mGauss

---

## Airspeed Parameters

### EK2_EAS_M_NSE

**Description:** RMS noise value for equivalent airspeed measurements.

**@Param Tags:**
- @Range: 0.5 5.0
- @Increment: 0.1
- @User: Advanced
- @Units: m/s

**Enhanced Description:**
Sets the expected noise level for airspeed sensor measurements. This parameter affects how much the filter trusts airspeed readings for wind estimation and navigation, particularly important for fixed-wing aircraft.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values can cause instability with noisy airspeed sensors
- ⚠️ **WARNING:** Too high values reduce wind estimation accuracy
- ⚠️ **CRITICAL:** Airspeed accuracy is crucial for fixed-wing navigation

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 1.4 m/s (if airspeed sensor used)
- **Plane:** 1.4 m/s (critical for wind estimation)
- **Rover:** Not applicable
- **Sub:** Not applicable

**Tuning Guidance:**
- Check airspeed sensor specifications for accuracy
- Monitor airspeed innovations in flight logs
- Increase if airspeed shows excessive noise or calibration errors
- Consider environmental factors affecting airspeed accuracy

**Parameter Interactions:**
- Affects EK2_EAS_I_GATE innovation gating
- Influences wind estimation (EK2_WIND_P_NSE)
- Critical for fixed-wing dead reckoning navigation

**Default Values:**
- All vehicles: 1.4 m/s

---

### EK2_EAS_I_GATE

**Description:** Innovation gate for airspeed measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting airspeed measurements that are inconsistent with the filter's predictions. This helps reject erroneous airspeed readings while allowing legitimate airspeed changes.

**Safety Considerations:**
- ⚠️ **WARNING:** Too strict gates may reject valid airspeed measurements during rapid speed changes
- ⚠️ **WARNING:** Too loose gates may accept erroneous airspeed readings
- Monitor airspeed innovation ratios

**Vehicle-Specific Recommendations:**
- **Plane:** 400 (allows for normal flight maneuvers)
- **Copter/Helicopter:** 400 (if airspeed sensor used)
- **Rover/Sub:** Not applicable

**Tuning Guidance:**
- Monitor tasTestRatio in flight logs - should typically be <1.0
- Increase if valid airspeed measurements are being rejected
- Decrease if poor airspeed measurements are being accepted
- Consider flight envelope and typical airspeed changes

**Parameter Interactions:**
- Directly related to EK2_EAS_M_NSE airspeed noise parameter
- Affects airspeed fusion frequency and wind estimation

**Default Values:**
- All vehicles: 400 (4 standard deviations)

---

## Rangefinder Parameters

### EK2_RNG_M_NSE

**Description:** RMS noise value for rangefinder measurements.

**@Param Tags:**
- @Range: 0.1 10.0
- @Increment: 0.1
- @User: Advanced
- @Units: m

**Enhanced Description:**
Sets the expected noise level for rangefinder (distance sensor) measurements. This affects how much the filter trusts rangefinder readings for terrain height estimation and obstacle detection.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values can cause instability with noisy rangefinder readings
- ⚠️ **WARNING:** Too high values reduce terrain following accuracy
- Consider rangefinder accuracy specifications and terrain characteristics

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.5 m (suitable for most rangefinder applications)

**Tuning Guidance:**
- Check rangefinder specifications for accuracy and resolution
- Monitor rangefinder innovations in flight logs
- Increase over rough or irregular terrain
- Decrease for precision operations over smooth terrain

**Parameter Interactions:**
- Affects EK2_RNG_I_GATE innovation gating
- Works with EK2_RNG_USE_HGT for height source selection
- Influences terrain gradient estimation (EK2_TERR_GRAD)

**Default Values:**
- All vehicles: 0.5 m

---

### EK2_RNG_I_GATE

**Description:** Innovation gate for rangefinder measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting rangefinder measurements that are inconsistent with the filter's predictions. This helps reject erroneous range readings while allowing legitimate terrain height changes.

**Safety Considerations:**
- ⚠️ **WARNING:** Too strict gates may reject valid range measurements over irregular terrain
- ⚠️ **WARNING:** Too loose gates may accept erroneous range readings
- Monitor range innovation ratios

**Vehicle-Specific Recommendations:**
- **All vehicles:** 500 (allows for terrain variations)

**Tuning Guidance:**
- Monitor rngTestRatio in flight logs - should typically be <1.0
- Increase if valid range measurements are being rejected over irregular terrain
- Decrease if poor range measurements are being accepted
- Consider terrain characteristics and rangefinder mounting

**Parameter Interactions:**
- Directly related to EK2_RNG_M_NSE rangefinder noise parameter
- Affects rangefinder fusion frequency and terrain estimation

**Default Values:**
- All vehicles: 500 (5 standard deviations)

---

### EK2_TERR_GRAD

**Description:** Maximum terrain gradient assumed below the vehicle for rangefinder terrain estimation.

**@Param Tags:**
- @Range: 0 0.2
- @Increment: 0.01
- @User: Advanced

**Enhanced Description:**
Sets the maximum expected terrain slope for rangefinder-based terrain height estimation. This parameter affects how the filter interprets rangefinder measurements and estimates terrain height changes.

**Safety Considerations:**
- ⚠️ **WARNING:** Values too low may cause poor terrain tracking over slopes
- ⚠️ **WARNING:** Values too high may allow poor terrain estimates
- Consider typical terrain characteristics for your operating area

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.1 (10% grade, suitable for most terrain)

**Tuning Guidance:**
- Increase for operations over steep terrain
- Decrease for operations over very flat terrain
- Consider maximum expected terrain slopes in operating area
- Monitor terrain height estimation accuracy

**Parameter Interactions:**
- Works with rangefinder fusion (EK2_RNG_USE_HGT)
- Affects terrain height estimation algorithms
- Influences optical flow terrain estimation

**Default Values:**
- All vehicles: 0.1 (10% grade)

---

## Optical Flow Parameters

### EK2_FLOW_M_NSE

**Description:** RMS noise value for optical flow rate measurements.

**@Param Tags:**
- @Range: 0.05 1.0
- @Increment: 0.05
- @User: Advanced
- @Units: rad/s

**Enhanced Description:**
Sets the expected noise level for optical flow sensor measurements. Optical flow provides velocity information independent of GPS, useful for GPS-denied navigation and precision positioning.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values can cause instability with noisy optical flow
- ⚠️ **WARNING:** Too high values reduce optical flow navigation accuracy
- Optical flow requires appropriate lighting and surface texture

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 0.25 rad/s (indoor navigation and precision positioning)
- **Plane:** 0.15 rad/s (terrain following applications)
- **Rover:** 0.25 rad/s (visual odometry)
- **Sub:** Not typically applicable

**Tuning Guidance:**
- Check optical flow sensor specifications
- Monitor flow innovations in flight logs
- Increase over poor texture surfaces or in poor lighting
- Decrease with high-quality optical flow sensors

**Parameter Interactions:**
- Affects EK2_FLOW_I_GATE innovation gating
- Works with EK2_FLOW_USE for fusion mode selection
- Influences EK2_MAX_FLOW rate limiting

**Default Values:**
- Copter/Helicopter: 0.25 rad/s
- Plane: 0.15 rad/s
- Rover: 0.25 rad/s

---

### EK2_FLOW_I_GATE

**Description:** Innovation gate for optical flow measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting optical flow measurements that are inconsistent with the filter's predictions. This helps reject poor quality flow readings while allowing legitimate velocity changes.

**Safety Considerations:**
- ⚠️ **WARNING:** Too strict gates may reject valid flow measurements during rapid maneuvers
- ⚠️ **WARNING:** Too loose gates may accept poor quality flow readings
- Monitor optical flow innovation ratios

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 300 (allows for aggressive maneuvers)
- **Plane:** 500 (more conservative for fixed-wing)
- **Rover:** 300 (ground-based navigation)

**Tuning Guidance:**
- Monitor flowTestRatio in flight logs - should typically be <1.0
- Increase if valid flow measurements are being rejected
- Decrease if poor flow measurements are being accepted
- Consider vehicle dynamics and optical flow sensor quality

**Parameter Interactions:**
- Directly related to EK2_FLOW_M_NSE optical flow noise parameter
- Affects optical flow fusion frequency and navigation accuracy

**Default Values:**
- Copter/Helicopter: 300
- Plane: 500
- Rover: 300

---

### EK2_FLOW_DELAY

**Description:** Time delay between optical flow measurements and inertial measurements.

**@Param Tags:**
- @Range: 0 127
- @Increment: 10
- @User: Advanced
- @Units: ms
- @RebootRequired: True

**Enhanced Description:**
Compensates for the processing delay in optical flow sensors relative to IMU measurements. This includes the sensor's internal processing time but excludes the 100ms averaging period within the sensor.

**Safety Considerations:**
- ⚠️ **CRITICAL:** Incorrect delay can cause navigation errors during dynamic maneuvers
- ⚠️ **WARNING:** Changes require reboot to take effect
- Verify delay values with optical flow sensor specifications

**Vehicle-Specific Recommendations:**
- **All vehicles:** 10 ms (typical for most optical flow sensors)

**Tuning Guidance:**
- Consult optical flow sensor datasheets for processing delays
- Adjust if optical flow tracking shows systematic lags during maneuvers
- Consider sensor-specific processing characteristics

**Parameter Interactions:**
- Critical for accurate optical flow fusion timing
- Affects navigation accuracy during dynamic flight

**Default Values:**
- All vehicles: 10 ms

---

### EK2_MAX_FLOW

**Description:** Maximum optical flow rate magnitude that will be accepted by the filter.

**@Param Tags:**
- @Range: 1.0 4.0
- @Increment: 0.1
- @User: Advanced
- @Units: rad/s

**Enhanced Description:**
Sets the maximum optical flow rate that will be considered valid. Flow rates above this threshold are rejected as potentially erroneous, typically caused by poor lighting, insufficient texture, or sensor malfunctions.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values may reject valid flow during rapid maneuvers
- ⚠️ **WARNING:** Too high values may accept erroneous flow readings
- Consider maximum expected flow rates for your application

**Vehicle-Specific Recommendations:**
- **All vehicles:** 2.5 rad/s (suitable for most applications)

**Tuning Guidance:**
- Increase for applications with high angular velocity requirements
- Decrease for precision applications with expected low flow rates
- Monitor flow rate rejection in flight logs
- Consider vehicle dynamics and optical flow sensor capabilities

**Parameter Interactions:**
- Works with optical flow noise and gating parameters
- Affects optical flow data quality and fusion frequency

**Default Values:**
- All vehicles: 2.5 rad/s

---

### EK2_FLOW_USE

**Description:** Controls whether optical flow data is fused into the main navigation estimator and/or terrain estimator.

**@Param Tags:**
- @Values: 0:None,1:Navigation,2:Terrain
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Determines how optical flow measurements are used:
- 0: Optical flow disabled
- 1: Used for navigation (velocity estimation)
- 2: Used for terrain height estimation only

**Safety Considerations:**
- ⚠️ **WARNING:** Navigation use (1) requires appropriate tuning and validation
- ⚠️ **WARNING:** Changes require reboot to take effect
- Terrain use (2) provides height reference without affecting horizontal navigation

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 1 (navigation) for GPS-denied operations
- **Plane:** 2 (terrain) for terrain following
- **Rover:** 1 (navigation) for visual odometry
- **Sub:** Not typically applicable

**Tuning Guidance:**
- Start with terrain mode (2) for initial testing
- Advance to navigation mode (1) after thorough validation
- Ensure optical flow sensor is properly calibrated and oriented

**Parameter Interactions:**
- Affects how optical flow integrates with other navigation sensors
- Influences terrain height estimation accuracy

**Default Values:**
- Copter/Helicopter: 1
- Plane: 2
- Rover: 1

---

## Process Noise Parameters

### EK2_GYRO_P_NSE

**Description:** Gyroscope process noise controlling growth of angular rate error estimates.

**@Param Tags:**
- @Range: 0.0001 0.1
- @Increment: 0.0001
- @User: Advanced
- @Units: rad/s

**Enhanced Description:**
Controls how much the filter trusts gyroscope measurements versus other sensors for angular rate estimation. Higher values make the filter less trusting of gyroscope data, allowing other measurements to have more influence on attitude estimation.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values can cause attitude estimation instability
- ⚠️ **WARNING:** Too low values may not account for gyroscope errors adequately
- Consider gyroscope quality and calibration accuracy

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.03 rad/s (suitable for most MEMS gyroscopes)

**Tuning Guidance:**
- Increase if gyroscope shows significant noise or bias drift
- Decrease for high-quality gyroscopes with excellent stability
- Monitor attitude estimation performance and innovations
- Consider temperature effects on gyroscope performance

**Parameter Interactions:**
- Affects attitude control loop performance
- Influences gyroscope bias estimation (EK2_GBIAS_P_NSE)
- Works with accelerometer process noise (EK2_ACC_P_NSE)

**Default Values:**
- All vehicles: 0.03 rad/s

---

### EK2_ACC_P_NSE

**Description:** Accelerometer process noise controlling growth of velocity error estimates.

**@Param Tags:**
- @Range: 0.01 1.0
- @Increment: 0.01
- @User: Advanced
- @Units: m/s/s

**Enhanced Description:**
Controls how much the filter trusts accelerometer measurements versus other sensors for velocity estimation. Higher values make the filter less trusting of accelerometer data, allowing GPS and other velocity sources to have more influence.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values can reduce navigation accuracy during GPS outages
- ⚠️ **WARNING:** Too low values may not account for accelerometer errors
- Consider accelerometer quality and vibration environment

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.6 m/s² (suitable for most MEMS accelerometers)

**Tuning Guidance:**
- Increase in high-vibration environments or with poor accelerometer quality
- Decrease for low-vibration platforms with high-quality accelerometers
- Monitor velocity estimation performance during GPS outages
- Consider vehicle dynamics and expected acceleration levels

**Parameter Interactions:**
- Affects velocity estimation accuracy
- Influences accelerometer bias estimation (EK2_ABIAS_P_NSE)
- Works with gyroscope process noise (EK2_GYRO_P_NSE)

**Default Values:**
- All vehicles: 0.6 m/s²

---

### EK2_GBIAS_P_NSE

**Description:** Gyroscope bias process noise controlling growth of gyro bias state error estimates.

**@Param Tags:**
- @Range: 0.00001 0.001
- @User: Advanced
- @Units: rad/s/s

**Enhanced Description:**
Controls how quickly the filter learns and adapts to changes in gyroscope bias. Higher values allow faster bias learning but may increase noise in bias estimates. Gyroscope bias can change due to temperature, aging, or other factors.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values can cause gyroscope bias instability
- ⚠️ **WARNING:** Too low values prevent adaptation to bias changes
- Monitor gyroscope bias learning convergence

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.0001 rad/s² (conservative bias learning)

**Tuning Guidance:**
- Increase if gyroscope bias changes significantly with temperature or time
- Decrease for very stable gyroscopes with minimal bias drift
- Monitor gyroscope bias estimates and stability
- Consider operating temperature range and environment

**Parameter Interactions:**
- Works with gyroscope process noise (EK2_GYRO_P_NSE)
- Affects attitude estimation accuracy and stability
- Influences gyroscope calibration effectiveness

**Default Values:**
- All vehicles: 0.0001 rad/s²

---

### EK2_GSCL_P_NSE

**Description:** Gyroscope scale factor process noise controlling growth of gyro scale factor error estimates.

**@Param Tags:**
- @Range: 0.000001 0.001
- @User: Advanced
- @Units: Hz

**Enhanced Description:**
Controls how quickly the filter learns and adapts to changes in gyroscope scale factor errors. Scale factor errors affect the proportional relationship between actual angular rates and measured values.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values can cause scale factor instability
- ⚠️ **WARNING:** Too low values prevent adaptation to scale factor changes
- Scale factor errors are typically small but can accumulate over time

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.0005 Hz (conservative scale factor learning)

**Tuning Guidance:**
- Increase if gyroscope scale factors change significantly
- Decrease for very stable gyroscopes with consistent scale factors
- Monitor scale factor estimates and attitude performance
- Consider gyroscope specifications and calibration quality

**Parameter Interactions:**
- Works with gyroscope process noise and bias parameters
- Affects long-term attitude estimation accuracy
- Influences gyroscope calibration stability

**Default Values:**
- All vehicles: 0.0005 Hz

---

### EK2_ABIAS_P_NSE

**Description:** Accelerometer bias process noise controlling growth of accelerometer bias state error estimates.

**@Param Tags:**
- @Range: 0.00001 0.005
- @User: Advanced
- @Units: m/s/s/s

**Enhanced Description:**
Controls how quickly the filter learns and adapts to changes in accelerometer bias. Accelerometer bias can change due to temperature, vibration, or sensor aging, particularly affecting vertical velocity estimation.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values can cause accelerometer bias instability
- ⚠️ **WARNING:** Too low values prevent adaptation to bias changes
- Monitor accelerometer bias learning and velocity estimation

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.005 m/s³ (allows moderate bias learning)

**Tuning Guidance:**
- Increase if accelerometer bias changes significantly with temperature or vibration
- Decrease for very stable accelerometers with minimal bias drift
- Monitor accelerometer bias estimates and velocity performance
- Consider operating conditions and vibration environment

**Parameter Interactions:**
- Works with accelerometer process noise (EK2_ACC_P_NSE)
- Affects velocity estimation accuracy
- Influences accelerometer calibration effectiveness

**Default Values:**
- All vehicles: 0.005 m/s³

---

### EK2_WIND_P_NSE

**Description:** Wind velocity process noise controlling growth of wind state error estimates.

**@Param Tags:**
- @Range: 0.01 1.0
- @Increment: 0.1
- @User: Advanced
- @Units: m/s/s

**Enhanced Description:**
Controls how quickly the filter learns and adapts to changes in wind velocity. Higher values allow faster wind estimation but may increase noise in wind estimates. This parameter is particularly important for fixed-wing aircraft navigation.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values can cause wind estimation instability
- ⚠️ **WARNING:** Too low values prevent adaptation to wind changes
- ⚠️ **CRITICAL:** Wind estimation accuracy affects fixed-wing navigation significantly

**Vehicle-Specific Recommendations:**
- **Copter/Helicopter:** 0.1 m/s² (moderate wind adaptation)
- **Plane:** 0.1 m/s² (critical for navigation accuracy)
- **Rover:** 0.1 m/s² (minimal impact)
- **Sub:** 0.1 m/s² (current estimation underwater)

**Tuning Guidance:**
- Increase in areas with rapidly changing wind conditions
- Decrease in stable wind environments
- Monitor wind estimation convergence and accuracy
- Consider typical wind conditions and change rates

**Parameter Interactions:**
- Critical for airspeed sensor fusion (EK2_EAS_M_NSE)
- Affects GPS velocity fusion effectiveness
- Works with EK2_WIND_PSCALE for altitude-dependent wind changes

**Default Values:**
- All vehicles: 0.1 m/s²

---

### EK2_WIND_PSCALE

**Description:** Scale factor applied to wind process noise based on height rate to account for wind changes with altitude.

**@Param Tags:**
- @Range: 0.0 1.0
- @Increment: 0.1
- @User: Advanced

**Enhanced Description:**
Increases wind process noise proportionally to vertical velocity to account for wind speed and direction changes with altitude. This helps the filter adapt to wind variations encountered during climbs and descents.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high values may cause wind estimation instability during altitude changes
- ⚠️ **WARNING:** Too low values may not account for wind gradient effects
- Consider typical wind gradients in operating area

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0.5 (moderate altitude-dependent wind adaptation)

**Tuning Guidance:**
- Increase in areas with significant wind gradients (mountains, thermal activity)
- Decrease in areas with relatively uniform wind profiles
- Monitor wind estimation during altitude changes
- Consider meteorological conditions and terrain effects

**Parameter Interactions:**
- Works with basic wind process noise (EK2_WIND_P_NSE)
- Affects wind estimation during altitude changes
- Influences airspeed and GPS fusion during climbs/descents

**Default Values:**
- All vehicles: 0.5

---

## Advanced Configuration Parameters

### EK2_NOAID_M_NSE

**Description:** Position uncertainty used when operating without external position measurements.

**@Param Tags:**
- @Range: 0.5 50.0
- @User: Advanced
- @Units: m

**Enhanced Description:**
Sets the assumed position uncertainty when the filter operates without GPS or other external position references. This parameter affects how much the filter trusts IMU-only navigation versus attitude constraints from other sensors.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values can cause attitude errors to affect position estimates
- ⚠️ **WARNING:** Too high values may allow excessive position drift
- Critical for GPS-denied navigation performance

**Vehicle-Specific Recommendations:**
- **All vehicles:** 10.0 m (reasonable compromise for GPS-denied operation)

**Tuning Guidance:**
- Increase for longer GPS-denied operations
- Decrease for applications requiring tight position constraints
- Consider expected position drift rates without GPS
- Monitor navigation performance during GPS outages

**Parameter Interactions:**
- Affects attitude estimation sensitivity during GPS-denied operation
- Influences optical flow and other relative position source effectiveness
- Works with all navigation sensors during GPS outages

**Default Values:**
- All vehicles: 10.0 m

---

### EK2_TAU_OUTPUT

**Description:** Time constant of the output complementary filter in centi-seconds.

**@Param Tags:**
- @Range: 10 50
- @Increment: 5
- @User: Advanced
- @Units: cs

**Enhanced Description:**
Controls the time constant of the complementary filter used to smooth EKF outputs. Lower values provide faster response but may introduce more noise, while higher values provide smoother outputs with increased delay.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values may introduce noise in control systems
- ⚠️ **WARNING:** Too high values may introduce unacceptable delays
- Consider control system requirements and noise tolerance

**Vehicle-Specific Recommendations:**
- **All vehicles:** 25 cs (0.25 seconds, good balance of response and smoothing)

**Tuning Guidance:**
- Decrease for applications requiring fast response
- Increase for applications requiring smooth outputs
- Monitor control system performance and stability
- Consider vehicle dynamics and control loop frequencies

**Parameter Interactions:**
- Affects all EKF output smoothing
- Influences control system response and stability
- Works with all navigation outputs

**Default Values:**
- All vehicles: 25 cs

---

### EK2_HRT_FILT

**Description:** Crossover frequency of the complementary filter used to calculate height rate derivative.

**@Param Tags:**
- @Range: 0.1 30.0
- @Units: Hz

**Enhanced Description:**
Sets the frequency response of the height rate complementary filter that blends barometer and inertial height rate estimates. This affects the smoothness and responsiveness of vertical velocity outputs.

**Safety Considerations:**
- ⚠️ **WARNING:** Too high frequencies may introduce barometer noise
- ⚠️ **WARNING:** Too low frequencies may introduce lag in height rate estimates
- Consider altitude control requirements

**Vehicle-Specific Recommendations:**
- **All vehicles:** 2.0 Hz (suitable for most altitude control applications)

**Tuning Guidance:**
- Increase for faster height rate response requirements
- Decrease for smoother height rate outputs
- Monitor altitude control performance
- Consider barometer noise characteristics

**Parameter Interactions:**
- Affects height rate output smoothing
- Influences altitude control loop performance
- Works with barometer and inertial height estimates

**Default Values:**
- All vehicles: 2.0 Hz

---

### EK2_GSF_RUN_MASK

**Description:** Bitmask controlling which EKF cores run an independent EKF-GSF yaw estimator.

**@Param Tags:**
- @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Controls which EKF cores run the Gaussian Sum Filter (GSF) yaw estimator that provides backup yaw estimation independent of magnetometer data. The GSF uses IMU, GPS, and airspeed data to estimate yaw angle.

**Safety Considerations:**
- ⚠️ **WARNING:** GSF yaw estimator provides backup for magnetometer failures
- ⚠️ **WARNING:** Running GSF increases computational load
- ⚠️ **CRITICAL:** Essential for compass-less operation

**Vehicle-Specific Recommendations:**
- **All vehicles:** 3 (run on first two EKF cores for redundancy)

**Tuning Guidance:**
- Enable for critical applications where compass failure must be tolerated
- Consider computational load when enabling multiple cores
- Monitor GSF yaw estimator performance
- Essential for operations in magnetically challenging environments

**Parameter Interactions:**
- Works with EK2_GSF_USE_MASK for yaw reset functionality
- Affects EK2_GSF_RST_MAX reset count limits
- Provides backup for EK2_MAG_CAL magnetometer fusion

**Default Values:**
- All vehicles: 3 (First and Second EKF)

---

### EK2_GSF_USE_MASK

**Description:** Bitmask controlling which EKF cores can use EKF-GSF yaw estimator for yaw resets.

**@Param Tags:**
- @Bitmask: 0:FirstEKF,1:SecondEKF,2:ThirdEKF,3:FourthEKF,4:FifthEKF,5:SixthEKF
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Controls which EKF cores are allowed to reset their yaw estimates using the GSF yaw estimator output when magnetometer-based yaw estimation fails or becomes unreliable.

**Safety Considerations:**
- ⚠️ **WARNING:** Yaw resets can cause temporary navigation discontinuities
- ⚠️ **WARNING:** Essential for recovery from magnetometer failures
- Monitor yaw reset events and vehicle response

**Vehicle-Specific Recommendations:**
- **All vehicles:** 3 (allow resets on first two EKF cores)

**Tuning Guidance:**
- Enable for applications where magnetometer reliability is questionable
- Monitor yaw reset frequency and vehicle behavior
- Consider magnetic environment and compass quality
- Balance reset capability with navigation stability

**Parameter Interactions:**
- Requires EK2_GSF_RUN_MASK to enable GSF yaw estimator
- Limited by EK2_GSF_RST_MAX reset count
- Provides backup for magnetometer fusion failures

**Default Values:**
- All vehicles: 3 (First and Second EKF)

---

### EK2_GSF_RST_MAX

**Description:** Maximum number of yaw resets to EKF-GSF estimate allowed.

**@Param Tags:**
- @Range: 1 10
- @Increment: 1
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Limits the number of times each EKF core can reset its yaw estimate using the GSF yaw estimator. This prevents excessive yaw resets while allowing recovery from magnetometer issues.

**Safety Considerations:**
- ⚠️ **WARNING:** Too many resets may indicate persistent magnetometer problems
- ⚠️ **WARNING:** Too few resets may prevent recovery from magnetometer failures
- Monitor reset count and magnetometer health

**Vehicle-Specific Recommendations:**
- **All vehicles:** 2 (allows limited recovery attempts)

**Tuning Guidance:**
- Increase for applications with known magnetometer reliability issues
- Decrease for applications where yaw stability is critical
- Monitor actual reset usage and magnetometer performance
- Consider magnetic environment and mission duration

**Parameter Interactions:**
- Works with EK2_GSF_USE_MASK reset capability
- Requires EK2_GSF_RUN_MASK for GSF operation
- Limits recovery attempts from magnetometer failures

**Default Values:**
- All vehicles: 2

---

### EK2_OGN_HGT_MASK

**Description:** Bitmask controlling EKF reference height correction when non-GPS height sources are primary.

**@Param Tags:**
- @Bitmask: 0:Correct when using Baro height,1:Correct when using range finder height,2:Apply corrections to local position
- @User: Advanced
- @RebootRequired: True

**Enhanced Description:**
Controls when and how the EKF corrects the GPS reference height datum when using non-GPS primary height sources. This helps maintain consistent height references over time and compensates for sensor drift.

**Safety Considerations:**
- ⚠️ **WARNING:** Height datum corrections can affect altitude accuracy
- ⚠️ **WARNING:** Corrections require good GPS height quality
- Monitor height reference stability

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0 (no correction - maintains original behavior)

**Tuning Guidance:**
- Enable if long flights show height datum drift
- Monitor GPS height quality before enabling corrections
- Consider flight duration and height accuracy requirements
- Test correction behavior thoroughly before operational use

**Parameter Interactions:**
- Works with primary height source selection (EK2_ALT_SOURCE)
- Affects GPS height fusion and reference frame stability
- Influences altitude accuracy over long periods

**Default Values:**
- All vehicles: 0 (No correction)

---

### EK2_OPTIONS

**Description:** Bitmask for optional EKF behaviors and feature controls.

**@Param Tags:**
- @Bitmask: 0:DisableExternalNavigation
- @User: Advanced

**Enhanced Description:**
Controls optional EKF behaviors:
- Bit 0: Disables external navigation data fusion (vision systems, motion capture, etc.)

**Safety Considerations:**
- ⚠️ **WARNING:** Disabling external navigation prevents use of vision-based positioning
- ⚠️ **WARNING:** Consider implications for GPS-denied navigation capabilities
- External navigation can provide critical positioning in GPS-denied environments

**Vehicle-Specific Recommendations:**
- **All vehicles:** 0 (enable all features by default)

**Tuning Guidance:**
- Set bit 0 to disable external navigation if not used or causing issues
- Monitor external navigation performance before disabling
- Consider requirements for GPS-denied operation
- Test navigation performance with and without external sources

**Parameter Interactions:**
- Affects external navigation data fusion
- Influences GPS-denied navigation capabilities
- Works with external navigation sensor inputs

**Default Values:**
- All vehicles: 0 (All features enabled)

---

## Range Beacon Parameters

### EK2_BCN_M_NSE

**Description:** RMS noise value for range beacon measurements.

**@Param Tags:**
- @Range: 0.1 10.0
- @Increment: 0.1
- @User: Advanced
- @Units: m

**Enhanced Description:**
Sets the expected noise level for range beacon distance measurements. Range beacons provide position information for indoor navigation or GPS-denied environments by measuring distances to known beacon locations.

**Safety Considerations:**
- ⚠️ **WARNING:** Too low values can cause instability with noisy beacon measurements
- ⚠️ **WARNING:** Too high values reduce beacon navigation accuracy
- Beacon accuracy depends on installation and environment

**Vehicle-Specific Recommendations:**
- **All vehicles:** 1.0 m (suitable for most beacon systems)

**Tuning Guidance:**
- Check beacon system specifications for range accuracy
- Monitor beacon innovations in flight logs
- Increase in environments with beacon measurement interference
- Decrease for high-precision beacon systems

**Parameter Interactions:**
- Affects EK2_BCN_I_GTE innovation gating
- Works with beacon delay compensation (EK2_BCN_DELAY)
- Influences beacon-based position estimation accuracy

**Default Values:**
- All vehicles: 1.0 m

---

### EK2_BCN_I_GTE

**Description:** Innovation gate for range beacon measurements, expressed as a percentage of standard deviations.

**@Param Tags:**
- @Range: 100 1000
- @Increment: 25
- @User: Advanced

**Enhanced Description:**
Sets the threshold for rejecting range beacon measurements that are inconsistent with the filter's predictions. This helps reject erroneous beacon readings while allowing legitimate position changes.

**Safety Considerations:**
- ⚠️ **WARNING:** Too strict gates may reject valid beacon measurements during rapid position changes
- ⚠️ **WARNING:** Too loose gates may accept erroneous beacon readings
- Monitor beacon innovation ratios

**Vehicle-Specific Recommendations:**
- **All vehicles:** 500 (allows for moderate position changes)

**Tuning Guidance:**
- Monitor beacon innovation ratios in flight logs
- Increase if valid beacon measurements are being rejected
- Decrease if poor beacon measurements are being accepted
- Consider vehicle dynamics and beacon system characteristics

**Parameter Interactions:**
- Directly related to EK2_BCN_M_NSE beacon noise parameter
- Affects beacon fusion frequency and position accuracy

**Default Values:**
- All vehicles: 500 (5 standard deviations)

---

### EK2_BCN_DELAY

**Description:** Time delay between range beacon measurements and inertial measurements.

**@Param Tags:**
- @Range: 0 127
- @Increment: 10
- @User: Advanced
- @Units: ms
- @RebootRequired: True

**Enhanced Description:**
Compensates for the processing delay in range beacon systems relative to IMU measurements. This includes beacon system processing time and communication delays.

**Safety Considerations:**
- ⚠️ **CRITICAL:** Incorrect delay can cause position errors during dynamic maneuvers
- ⚠️ **WARNING:** Changes require reboot to take effect
- Verify delay values with beacon system specifications

**Vehicle-Specific Recommendations:**
- **All vehicles:** 50 ms (typical for most beacon systems)

**Tuning Guidance:**
- Consult beacon system documentation for processing delays
- Adjust if beacon-based position tracking shows systematic lags
- Consider communication protocol delays and beacon update rates

**Parameter Interactions:**
- Critical for accurate beacon fusion timing
- Affects position estimation accuracy during dynamic flight

**Default Values:**
- All vehicles: 50 ms

---

## Parameter Tuning Guidelines

### Initial Setup Procedure

1. **Start with default values** appropriate for your vehicle type
2. **Enable EK2_ENABLE = 1** and set AHRS_EKF_TYPE = 2
3. **Configure IMU mask** (EK2_IMU_MASK) based on available hardware
4. **Set GPS parameters** based on receiver specifications and environment
5. **Configure height source** (EK2_ALT_SOURCE) for your application
6. **Enable optional sensors** (optical flow, rangefinder, airspeed) as needed

### Tuning Process

1. **Monitor innovations** in flight logs - should typically be <2x noise parameters
2. **Check test ratios** - should typically be <1.0 for healthy measurements
3. **Adjust noise parameters** if innovations are consistently high or low
4. **Modify innovation gates** if good measurements are rejected or poor ones accepted
5. **Verify navigation performance** meets accuracy and responsiveness requirements

### Common Issues and Solutions

**High GPS innovations:**
- Increase EK2_POSNE_M_NSE, EK2_VELNE_M_NSE, or EK2_VELD_M_NSE
- Check GPS receiver quality and antenna installation
- Consider multipath and interference sources

**Poor altitude hold:**
- Adjust EK2_ALT_M_NSE based on barometer noise
- Check for pressure variations and weather effects
- Consider enabling range finder height (EK2_RNG_USE_HGT)

**Compass/heading issues:**
- Adjust EK2_MAG_CAL based on magnetic environment
- Increase EK2_MAG_M_NSE in magnetically noisy areas
- Enable EKF-GSF yaw estimator for backup heading

**Navigation drift without GPS:**
- Increase process noise parameters (EK2_GYRO_P_NSE, EK2_ACC_P_NSE)
- Adjust EK2_NOAID_M_NSE for expected drift characteristics
- Enable optical flow or other relative positioning sensors

### Safety Checklist

Before changing EKF2 parameters:
- [ ] Backup current parameter values
- [ ] Test changes in simulation or controlled environment
- [ ] Monitor navigation performance during initial flights
- [ ] Verify failsafe behavior with new settings
- [ ] Check parameter interactions and side effects

---

## Parameter Interaction Matrix

This matrix shows the primary relationships between EKF2 parameters:

| Parameter | Primary Interactions | Secondary Effects |
|-----------|---------------------|------------------|
| EK2_VELNE_M_NSE | EK2_VEL_I_GATE, EK2_WIND_P_NSE | GPS fusion quality, wind estimation |
| EK2_MAG_CAL | EK2_MAGE_P_NSE, EK2_MAGB_P_NSE | Heading accuracy, magnetic field learning |
| EK2_ALT_SOURCE | EK2_RNG_USE_HGT, EK2_HGT_I_GATE | Height estimation method, sensor switching |
| EK2_FLOW_USE | EK2_FLOW_M_NSE, EK2_MAX_FLOW | Navigation mode, optical flow integration |
| EK2_GSF_RUN_MASK | EK2_GSF_USE_MASK, EK2_GSF_RST_MAX | Backup yaw estimation, compass failure recovery |

---

## Troubleshooting Guide

### Navigation Performance Issues

**Poor Position Accuracy:**
- Check GPS quality and EK2_GPS_CHECK results
- Verify appropriate EK2_POSNE_M_NSE and EK2_POS_I_GATE settings
- Monitor position innovations and test ratios
- Consider environmental factors (multipath, interference)

**Altitude Drift:**
- Verify barometer calibration and EK2_ALT_M_NSE setting
- Check for pressure leaks or temperature effects
- Monitor height innovations and barometer health
- Consider range finder height (EK2_RNG_USE_HGT) for low altitude

**Heading/Yaw Issues:**
- Check compass calibration and magnetic environment
- Adjust EK2_MAG_CAL for magnetic field conditions
- Monitor magnetometer innovations and health
- Enable EKF-GSF for backup yaw estimation

**Filter Resets/Jumps:**
- Monitor EKF core switching and health scores
- Check sensor consistency and innovation ratios
- Verify appropriate noise and gate parameters
- Investigate sensor mounting and vibration issues

### Log Analysis

Key log messages for EKF2 analysis:
- **NKF1-5**: EKF innovations, test ratios, and state estimates
- **NKQ**: Quaternion attitude estimates
- **GSF**: GSF yaw estimator data
- **EKF health flags**: Core selection and fault indicators

Monitor these values:
- Innovation ratios should be <1.0 typically
- Test ratios indicate measurement rejection frequency
- Core switching indicates health or consistency issues
- Fault flags show specific sensor or algorithm problems

---

## Conclusion

This parameter reference provides comprehensive guidance for tuning EKF2 navigation performance across all vehicle types and applications. Proper parameter selection is critical for achieving optimal navigation accuracy, responsiveness, and robustness.

**Key Principles:**
- Start with vehicle-appropriate defaults
- Tune based on actual sensor performance and environment
- Monitor navigation performance through flight logs
- Test thoroughly in controlled conditions before operational use
- Consider parameter interactions and system-wide effects

For additional support and detailed technical discussions, refer to the ArduPilot community forums and developer documentation.

**Document Version:** 1.0  
**Last Updated:** 2024  
**Applies to:** ArduPilot EKF2 (all vehicle types)