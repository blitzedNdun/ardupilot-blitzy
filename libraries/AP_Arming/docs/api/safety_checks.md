# AP_Arming Safety Checks API Reference

## Overview

The AP_Arming safety check framework implements a comprehensive validation system ensuring vehicle safety before allowing armed state. This document provides detailed documentation for all safety check methods, their algorithms, failure modes, and recovery procedures.

**Source Files**: `libraries/AP_Arming/AP_Arming.cpp`, `libraries/AP_Arming/AP_Arming.h`

## Safety Architecture

The AP_Arming system implements a hierarchical safety check framework with **32+ distinct validation categories** covering hardware integrity, sensor health, configuration validation, and operational readiness.

```mermaid
graph TB
    subgraph "Safety Check Categories"
        HC[Hardware Checks]
        SC[Sensor Checks]
        CC[Configuration Checks]
        PC[Peripheral Checks]
        NC[Network/CAN Checks]
        EC[Emergency Checks]
    end
    
    subgraph "Hardware Validation"
        HC --> SW[Safety Switch]
        HC --> IO[IOMCU Health]
        HC --> VT[Voltage Thresholds]
        HC --> SR[Servo/Motor Outputs]
    end
    
    subgraph "Sensor Validation"
        SC --> IMU[Inertial Measurement]
        SC --> GPS[Global Positioning]
        SC --> MAG[Magnetic Compass]
        SC --> BAR[Barometric Pressure]
        SC --> RNG[Rangefinder Systems]
    end
    
    subgraph "System Integration"
        CC --> PAR[Parameter Validation]
        CC --> MIS[Mission Integrity]
        CC --> RC[RC Calibration]
        CC --> LOG[Logging System]
    end
```

## Core Safety Check Methods

### Pre-Flight Validation Framework

```cpp
/**
 * @brief Execute comprehensive pre-flight safety validation
 * 
 * @details Orchestrates execution of all enabled safety checks in hierarchical order,
 *          implementing fail-fast validation with immediate error reporting. Performs
 *          over 30 distinct validation categories covering hardware integrity, sensor
 *          health, configuration validation, and operational readiness.
 * 
 * @param[in] report Whether to generate status text messages for check failures
 * 
 * @return true if all enabled checks pass and vehicle is safe to arm
 * @return false if any critical check fails or safety conditions not met
 * 
 * @note Called continuously during disarmed state to provide real-time safety status
 * @warning Bypassing pre-arm checks can result in vehicle loss or injury
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:1614
 */
virtual bool pre_arm_checks(bool report);
```

**Check Execution Order**:
1. Hardware safety validation (safety switch, IOMCU, voltage)
2. Environmental sensors (IMU, compass, GPS, barometer)
3. System configuration (parameters, mission, RC calibration)
4. Peripheral devices (camera, OSD, mount, rangefinder)
5. Network and CAN bus validation
6. Emergency system verification

**Failure Response**: Any single check failure prevents arming with specific error messaging.

## Hardware Safety Checks

### Safety Switch Validation

```cpp
/**
 * @brief Validate hardware safety switch state and IOMCU health
 * 
 * @details Verifies safety switch is disengaged (allowing arming) and validates
 *          IOMCU communication when present. Safety switch provides physical
 *          interlock preventing accidental arming during handling.
 * 
 * @param[in] report Whether to display failure messages
 * 
 * @return true if safety switch allows arming and IOMCU is healthy
 * @return false if safety switch engaged or IOMCU communication failed
 * 
 * @warning Safety switch must be disengaged before arming is possible
 * @note Some flight controllers may not have physical safety switches
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:207
 */
bool hardware_safety_check(bool report);
```

**Safety Switch States**:
- **ENGAGED**: Physical safety enforced, arming blocked
- **DISENGAGED**: Arming permitted (other checks still apply)
- **NOT_PRESENT**: No safety switch configured

**IOMCU Validation**:
- Communication health between main processor and I/O coprocessor
- PWM output capability verification
- Safety relay status confirmation

**Failure Scenarios**:
- Safety switch physically engaged
- IOMCU communication timeout or failure
- Safety relay malfunction

### Board Voltage Verification

```cpp
/**
 * @brief Validate flight controller power supply voltages
 * 
 * @details Monitors main board voltage and servo rail voltage against configured
 *          thresholds to ensure adequate power for safe operation. Prevents arming
 *          during brownout conditions that could cause system instability.
 * 
 * @param[in] report Whether to display voltage readings and thresholds
 * 
 * @return true if all voltages within acceptable operating range
 * @return false if any voltage below minimum or above maximum thresholds
 * 
 * @note Default board voltage range: 4.3V - 5.8V
 * @warning Low voltage operation can cause erratic behavior and crashes
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:1019
 */
virtual bool board_voltage_checks(bool report);
```

**Voltage Monitoring**:
- **Board Voltage**: Main flight controller power (typically 5V rail)
- **Servo Voltage**: Actuator power supply (configurable threshold)
- **Voltage Ranges**: 
  - Minimum: `AP_BoardConfig::get_minimum_board_voltage()`
  - Maximum: `5.8V` (safety threshold)

**Critical Thresholds**:
- Board voltage below 4.3V typically indicates power supply issues
- Voltages above 5.8V may indicate regulator failure
- Servo voltage monitoring prevents actuator undervoltage

## Sensor Safety Checks

### Inertial Measurement Unit (IMU) Validation

```cpp
/**
 * @brief Comprehensive IMU sensor health and calibration validation
 * 
 * @details Validates accelerometer and gyroscope health, calibration status,
 *          consistency between multiple IMU units, and temperature stability.
 *          Implements 10-second consistency verification for multi-IMU systems.
 * 
 * @param[in] report Whether to display detailed IMU status information
 * 
 * @return true if all IMUs healthy, calibrated, and consistent
 * @return false if any IMU unhealthy, uncalibrated, or inconsistent
 * 
 * @note Accelerometer threshold: 0.75 m/s² consistency
 * @note Gyroscope threshold: 5.0 deg/s consistency  
 * @warning IMU failures can cause complete loss of attitude control
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:464
 */
bool ins_checks(bool report);
```

**IMU Health Criteria**:
- **Gyroscope Health**: All gyros reporting valid data
- **Accelerometer Health**: All accelerometers functional
- **Calibration Status**: 3D accelerometer calibration completed
- **Consistency Check**: Multi-IMU agreement within thresholds

**Consistency Validation**:
```cpp
bool ins_accels_consistent(const AP_InertialSensor &ins);
bool ins_gyros_consistent(const AP_InertialSensor &ins);
```

**Safety Thresholds**:
- **Accelerometer Consistency**: `0.75 m/s²` maximum deviation
- **Gyroscope Consistency**: `5.0 deg/s` maximum deviation
- **Verification Period**: 10 seconds continuous consistency required

**Failure Modes**:
- Individual sensor hardware failure
- Calibration corruption or incomplete calibration
- Excessive vibration causing inconsistent readings
- Temperature calibration in progress

### GPS Navigation System Validation

```cpp
/**
 * @brief Validate GPS receiver health and positioning accuracy
 * 
 * @details Verifies GPS lock quality, satellite count, horizontal dilution
 *          of precision (HDOP), and positioning accuracy. Ensures reliable
 *          navigation capability for autonomous flight operations.
 * 
 * @param[in] report Whether to display GPS status and accuracy metrics
 * 
 * @return true if GPS lock acquired with sufficient accuracy
 * @return false if GPS unhealthy, insufficient satellites, or poor accuracy
 * 
 * @note Minimum satellites: 6 for 3D lock
 * @note Maximum HDOP: 2.0 for navigation use
 * @warning GPS failures prevent autonomous navigation modes
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:694
 */
virtual bool gps_checks(bool report);
```

**GPS Health Criteria**:
- **Satellite Count**: Minimum 6 satellites for 3D positioning
- **HDOP Threshold**: Less than 2.0 for navigation accuracy
- **Fix Type**: 3D fix or better (RTK preferred when available)
- **Velocity Accuracy**: Valid velocity measurements for navigation

**Multi-GPS Configuration**:
- Primary GPS health verification
- Secondary GPS validation when configured
- GPS blending configuration verification
- RTK base station connectivity (when applicable)

**Failure Scenarios**:
- Insufficient satellite visibility (urban canyons, indoor operation)
- Atmospheric interference degrading signal quality
- GPS receiver hardware malfunction
- Configuration errors in multi-GPS setups

### Compass (Magnetometer) Validation

```cpp
/**
 * @brief Validate magnetic compass health and calibration quality
 * 
 * @details Verifies compass calibration status, magnetic field strength,
 *          offset magnitudes, and interference detection. Critical for
 *          heading estimation and navigation accuracy.
 * 
 * @param[in] report Whether to display compass status and field measurements
 * 
 * @return true if compass healthy, calibrated, and interference-free
 * @return false if compass unhealthy, uncalibrated, or excessive interference
 * 
 * @note Expected magnetic field: 530 milligauss (varies by location)
 * @note Valid range: 185-875 milligauss (0.35-1.65 * expected)
 * @warning Compass failures cause navigation errors and potential flyaways
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:543
 */
bool compass_checks(bool report);
```

**Compass Health Parameters**:
- **Magnetic Field Strength**: 185-875 milligauss acceptable range
- **Offset Magnitude**: Must be within reasonable bounds
- **Calibration Status**: 3D compass calibration completed
- **Interference Detection**: No excessive local magnetic disturbance

**Critical Thresholds**:
```cpp
#define AP_ARMING_COMPASS_MAGFIELD_EXPECTED 530  // milligauss
#define AP_ARMING_COMPASS_MAGFIELD_MIN  185      // 0.35 * 530 milligauss  
#define AP_ARMING_COMPASS_MAGFIELD_MAX  875      // 1.65 * 530 milligauss
```

**Failure Analysis**:
- **Field Strength Anomalies**: Indicate local magnetic interference
- **Large Offsets**: Suggest nearby ferrous materials or poor calibration
- **Calibration Corruption**: May require recalibration in clean environment

### Barometric Pressure Sensor Validation

```cpp
/**
 * @brief Validate barometric pressure sensor health and stability
 * 
 * @details Verifies barometer functionality, pressure reading stability,
 *          and temperature compensation. Essential for altitude control
 *          and vertical navigation accuracy.
 * 
 * @param[in] report Whether to display barometer status and readings
 * 
 * @return true if barometer healthy and providing stable readings
 * @return false if barometer unhealthy or readings unstable
 * 
 * @note Pressure stability critical for altitude hold performance
 * @warning Barometer failures affect altitude control and landing safety
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:365
 */
virtual bool barometer_checks(bool report);
```

**Barometer Validation**:
- **Sensor Health**: Hardware reporting valid measurements
- **Pressure Stability**: Readings within expected variation
- **Temperature Compensation**: Proper environmental correction
- **Multi-Barometer Consistency**: Agreement between multiple sensors

## Mission and Navigation Safety Checks

### Mission Integrity Validation

```cpp
/**
 * @brief Validate mission plan completeness and safety requirements
 * 
 * @details Verifies loaded mission contains required items (takeoff, landing,
 *          return-to-launch), validates waypoint parameters, and ensures
 *          mission compatibility with current vehicle configuration.
 * 
 * @param[in] report Whether to display mission validation details
 * 
 * @return true if mission valid and contains all required elements
 * @return false if mission incomplete, invalid, or contains safety violations
 * 
 * @note Required items configurable via ARMING_MIS_ITEMS parameter
 * @warning Invalid missions can result in unpredictable autonomous behavior
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:870
 */
bool mission_checks(bool report);
```

**Mission Validation Elements**:
- **Required Mission Items**: Configurable set of mandatory waypoint types
  - `MAV_CMD_NAV_TAKEOFF`: Autonomous takeoff command
  - `MAV_CMD_NAV_LAND`: Landing waypoint
  - `MAV_CMD_NAV_RETURN_TO_LAUNCH`: Emergency return capability
  - `MAV_CMD_DO_LAND_START`: Landing sequence initialization
- **Rally Point Verification**: Proximity to suitable emergency landing sites
- **Mission Storage**: Successful loading from persistent storage

**Safety Requirements**:
- Mission must contain takeoff command for autonomous operation
- Landing waypoint required for complete autonomous missions
- Rally points within operational range for emergency procedures

### Terrain Database Validation

```cpp
/**
 * @brief Validate terrain database availability and integrity
 * 
 * @details Ensures terrain elevation data available for missions requiring
 *          terrain-relative navigation or terrain-following flight modes.
 *          Validates database completeness for planned mission area.
 * 
 * @param[in] report Whether to display terrain database status
 * 
 * @return true if terrain data available and complete for mission area
 * @return false if terrain database missing, incomplete, or corrupted
 * 
 * @note Required only for missions using terrain-relative altitudes
 * @warning Missing terrain data prevents terrain-following operations
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:1182
 */
bool terrain_checks(bool report) const;
```

**Terrain Requirements**:
- Database availability for mission-specified areas
- Elevation data accuracy and currency
- Memory allocation success for terrain operations
- Compatible with mission terrain-relative commands

### Geofence Boundary Validation

```cpp
/**
 * @brief Validate geofence configuration and boundary definitions
 * 
 * @details Verifies geofence boundaries properly configured, fence parameters
 *          valid, and current position within allowable operational area.
 *          Ensures containment system operational before flight.
 * 
 * @param[in] report Whether to display geofence status and violations
 * 
 * @return true if geofence properly configured and position compliant
 * @return false if geofence misconfigured or current position outside bounds
 * 
 * @warning Geofence failures may result in immediate flight termination
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:229
 */
bool fence_checks(bool report);
```

**Geofence Validation**:
- Boundary polygon validity and closure
- Maximum altitude and radius constraints
- Current vehicle position within defined boundaries
- Fence action configuration (RTL, land, terminate)

## Peripheral Device Safety Checks

### Camera System Validation

```cpp
/**
 * @brief Validate camera system configuration and operational status
 * 
 * @details Verifies camera trigger mechanisms, gimbal control interfaces,
 *          and RunCam protocol communication. Ensures imaging systems
 *          properly configured for mission requirements.
 * 
 * @param[in] display_failure Whether to show camera validation errors
 * 
 * @return true if camera systems properly configured and responsive
 * @return false if camera configuration invalid or communication failed
 * 
 * @note Covers both traditional camera triggers and RunCam protocol devices
 * @warning Camera failures may impact mission objectives but not flight safety
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:235
 */
bool camera_checks(bool display_failure);
```

**Camera Validation Elements**:
- Camera trigger channel configuration
- Gimbal control interface verification
- RunCam protocol communication health
- Camera parameter consistency

### On-Screen Display (OSD) Validation

```cpp
/**
 * @brief Validate on-screen display system configuration and operation
 * 
 * @details Verifies OSD hardware detection, font loading, and display
 *          element configuration. Ensures pilot has access to critical
 *          flight information during FPV operations.
 * 
 * @param[in] display_failure Whether to show OSD validation errors  
 * 
 * @return true if OSD system operational and properly configured
 * @return false if OSD hardware missing or configuration invalid
 * 
 * @note OSD failures affect situational awareness but not flight safety
 * @warning Missing OSD reduces pilot situational awareness in FPV flight
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:238
 */
bool osd_checks(bool display_failure) const;
```

**OSD Health Verification**:
- Hardware detection and initialization
- Font table loading and validity
- Display element configuration
- Video signal compatibility

### Mount and Gimbal Validation

```cpp
/**
 * @brief Validate camera mount and gimbal system configuration
 * 
 * @details Verifies gimbal control parameters, servo configurations,
 *          and mount communication protocols. Ensures camera stabilization
 *          and control systems operational for imaging missions.
 * 
 * @param[in] display_failure Whether to show mount validation errors
 * 
 * @return true if mount systems properly configured and operational
 * @return false if mount configuration invalid or communication failed
 * 
 * @warning Mount failures may impact imaging quality but not flight safety
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:239
 */
bool mount_checks(bool display_failure) const;
```

**Mount System Validation**:
- Gimbal control channel assignments
- Servo position limits and trim settings
- Communication protocol configuration
- Mount type compatibility with vehicle

## CAN Bus Device Safety Checks

### DroneCAN Network Validation

```cpp
/**
 * @brief Validate DroneCAN bus health and device connectivity
 * 
 * @details Verifies CAN bus communication, node enumeration, and device
 *          health status. Ensures distributed avionics systems properly
 *          integrated and operational.
 * 
 * @param[in] report Whether to display CAN bus status and device errors
 * 
 * @return true if CAN bus operational and all devices responding
 * @return false if CAN bus errors or critical devices offline
 * 
 * @note Covers DroneCAN (UAVCAN v0), PiccoloCAN, and KDECAN protocols
 * @warning CAN bus failures may affect ESCs, sensors, and actuators
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:259
 */
bool can_checks(bool report);
```

**CAN Bus Validation**:
- Bus communication integrity
- Node enumeration completion
- ESC health and parameter synchronization
- Sensor node health monitoring

### ESC and Motor Validation

```cpp
/**
 * @brief Validate electronic speed controller configuration and health
 * 
 * @details Verifies ESC communication protocols, motor parameter consistency,
 *          and actuator response validation. Includes DShot, PWM, and CAN
 *          protocol ESC validation.
 * 
 * @param[in] report Whether to display ESC status and motor information
 * 
 * @return true if all ESCs responding and properly configured
 * @return false if ESC communication failed or configuration invalid
 * 
 * @warning ESC failures result in loss of motor control and potential crash
 * 
 * Source: Multiple locations in AP_Arming.cpp
 */
bool fettec_checks(bool display_failure) const;
```

**ESC Health Monitoring**:
- Communication protocol verification (DShot, PWM, CAN)
- ESC firmware compatibility
- Motor parameter synchronization
- Temperature and current monitoring

## Emergency System Safety Checks

### Emergency Stop Validation

```cpp
/**
 * @brief Validate emergency stop system configuration and status
 * 
 * @details Verifies emergency stop switch configuration, motor emergency
 *          stop capability, and safety system override mechanisms. Ensures
 *          immediate motor shutdown capability available.
 * 
 * @param[in] display_failure Whether to show emergency stop system errors
 * 
 * @return true if emergency stop system properly configured and operational  
 * @return false if emergency stop configuration invalid or system failed
 * 
 * @warning Emergency stop system critical for preventing injury during ground operations
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:1590
 */
bool estop_checks(bool display_failure);
```

**Emergency Stop Elements**:
- Emergency stop switch configuration and position
- Motor emergency stop capability verification
- Safety override mechanism validation
- Emergency stop RC channel assignment

### Auxiliary Authorization Validation

```cpp
/**
 * @brief Validate auxiliary authorization systems and security checks
 * 
 * @details Verifies external authorization systems (companion computers,
 *          security modules) have granted permission for arming. Implements
 *          multi-factor authentication for enhanced security.
 * 
 * @param[in] display_failure Whether to show authorization errors
 * 
 * @return true if all auxiliary authorization systems approve arming
 * @return false if any authorization system denies arming permission
 * 
 * @note Supports up to 3 concurrent auxiliary authorization systems
 * @warning Bypassing authorization may violate security policies
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:242
 */
bool aux_auth_checks(bool display_failure);
```

**Authorization Framework**:
- External authorization system validation
- Multi-factor authentication support
- Security policy compliance verification
- Authorization timeout and renewal

## Advanced Safety Checks

### Visual Odometry System Validation

```cpp
/**
 * @brief Validate visual odometry and optical flow sensor systems
 * 
 * @details Verifies visual-inertial navigation sensors, optical flow
 *          cameras, and computer vision positioning systems. Essential
 *          for GPS-denied navigation capabilities.
 * 
 * @param[in] report Whether to display visual odometry status
 * 
 * @return true if visual navigation systems healthy and calibrated
 * @return false if visual sensors failed or calibration invalid
 * 
 * @note Critical for indoor flight and GPS-denied operations
 * @warning Visual navigation failures prevent GPS-denied flight modes
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:270
 */
bool visodom_checks(bool report) const;
```

**Visual Navigation Validation**:
- Optical flow sensor health and calibration
- Visual-inertial odometry system status
- Camera calibration and image quality
- Position estimation accuracy validation

### Proximity Sensor Validation

```cpp
/**
 * @brief Validate proximity sensors and obstacle detection systems
 * 
 * @details Verifies lidar, sonar, and radar proximity sensors used for
 *          collision avoidance and object detection. Ensures obstacle
 *          avoidance systems operational before flight.
 * 
 * @param[in] report Whether to display proximity sensor status
 * 
 * @return true if proximity sensors healthy and properly configured
 * @return false if proximity sensors failed or misconfigured
 * 
 * @note Supports multiple proximity sensor types and configurations
 * @warning Proximity sensor failures reduce collision avoidance capability
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:264
 */
virtual bool proximity_checks(bool report) const;
```

**Proximity System Validation**:
- Multi-directional sensor coverage verification
- Sensor range and accuracy validation
- Obstacle detection algorithm functionality
- Integration with collision avoidance systems

### Scripting System Validation

```cpp
/**
 * @brief Validate Lua scripting engine and loaded scripts
 * 
 * @details Verifies scripting engine initialization, script loading,
 *          and runtime environment health. Ensures custom behaviors
 *          and automation scripts operational.
 * 
 * @param[in] report Whether to display scripting system errors
 * 
 * @return true if scripting system healthy and scripts loaded successfully
 * @return false if scripting engine failed or script errors detected
 * 
 * @note Scripting failures handled in system_checks() method
 * @warning Script failures may disable custom flight behaviors
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:1101
 */
// Validated within system_checks() method
```

**Scripting Validation Elements**:
- Lua engine initialization status
- Script compilation and loading verification
- Runtime environment health monitoring
- Memory usage and resource validation

## Failure Mode Analysis and Recovery

### Hardware Failure Scenarios

| Failure Type | Detection Method | Recovery Procedure | Safety Impact |
|--------------|------------------|-------------------|---------------|
| **Safety Switch Stuck** | Hardware state monitoring | Manual switch exercise, bypass if allowed | Prevents arming until resolved |
| **IOMCU Communication Loss** | Heartbeat timeout | System restart, failsafe to direct PWM | May lose safety features |
| **Voltage Dropout** | Continuous voltage monitoring | Power system diagnosis, battery replacement | Critical - immediate attention required |
| **Servo Rail Failure** | Servo voltage monitoring | External power verification, wiring check | May affect control authority |

### Sensor Failure Recovery

| Sensor System | Failure Indicators | Automatic Recovery | Manual Recovery |
|---------------|-------------------|-------------------|-----------------|
| **IMU Failure** | Health flags, consistency checks | Switch to backup IMU | Restart system, check mounting |
| **GPS Loss** | Fix quality, satellite count | Switch to secondary GPS | Move to open area, check antenna |
| **Compass Interference** | Field strength, consistency | Use GPS heading | Remove interference source |
| **Barometer Fault** | Health status, reading validity | Switch to backup barometer | Check static port, restart |

### Configuration Error Recovery

| Configuration Issue | Detection Method | Resolution Steps | Prevention |
|--------------------|------------------|------------------|------------|
| **Invalid Parameters** | Range validation, consistency | Reset to defaults, reload configuration | Parameter validation tools |
| **Mission Corruption** | Mission validation | Reload mission, verify waypoints | Mission planning validation |
| **RC Calibration Error** | Calibration range checks | Recalibrate transmitter | Follow calibration procedures |
| **Log System Full** | Storage capacity checks | Clear logs, increase storage | Regular log maintenance |

## Safety Check Configuration

### Check Enable/Disable Control

The ARMING_CHECK parameter provides bitmask control over individual safety checks:

```cpp
enum class Check {
    ALL         = (1U << 0),   // Enable all safety checks
    BARO        = (1U << 1),   // Barometric pressure validation
    COMPASS     = (1U << 2),   // Magnetic compass validation  
    GPS         = (1U << 3),   // GPS receiver validation
    INS         = (1U << 4),   // Inertial navigation validation
    PARAMETERS  = (1U << 5),   // Parameter consistency validation
    RC          = (1U << 6),   // RC transmitter validation
    VOLTAGE     = (1U << 7),   // Power supply validation
    BATTERY     = (1U << 8),   // Battery health validation
    AIRSPEED    = (1U << 9),   // Airspeed sensor validation
    LOGGING     = (1U << 10),  // Data logging validation
    SWITCH      = (1U << 11),  // Safety switch validation
    GPS_CONFIG  = (1U << 12),  // GPS configuration validation
    SYSTEM      = (1U << 13),  // System health validation
    MISSION     = (1U << 14),  // Mission integrity validation
    RANGEFINDER = (1U << 15),  // Rangefinder validation
    CAMERA      = (1U << 16),  // Camera system validation
    AUX_AUTH    = (1U << 17),  // Auxiliary authorization
    VISION      = (1U << 18),  // Visual navigation validation
    FFT         = (1U << 19),  // Gyro FFT validation
    OSD         = (1U << 20),  // On-screen display validation
};
```

### Safety Threshold Parameters

| Parameter | Default Value | Valid Range | Safety Significance |
|-----------|---------------|-------------|-------------------|
| `ARMING_ACCTHRESH` | 0.75 m/s² | 0.25-3.0 | Accelerometer consistency threshold |
| `ARMING_MAGTHRESH` | 100 milligauss | 50-500 | Compass field strength tolerance |
| `ARMING_VOLT_MIN` | 4.3V | 3.0-6.0V | Minimum board voltage threshold |
| `ARMING_VOLT_MAX` | 5.8V | 5.0-6.5V | Maximum board voltage threshold |

**⚠️ WARNING**: Disabling safety checks or relaxing thresholds can result in vehicle loss, property damage, or injury. Only modify safety parameters after thorough testing and validation.

## Mandatory Safety Checks

Certain safety checks cannot be bypassed even when `ARMING_CHECK=0`:

```cpp
/**
 * @brief Execute mandatory safety checks that cannot be bypassed
 * 
 * @details Implements critical safety validations that remain active even
 *          when arming checks are disabled or forced arming is attempted.
 *          These checks protect against fundamental safety violations.
 * 
 * @param[in] report Whether to display mandatory check failures
 * 
 * @return true if all mandatory safety requirements satisfied
 * @return false if any critical safety violation detected
 * 
 * @warning These checks cannot be bypassed under any circumstances
 * 
 * Source: libraries/AP_Arming/AP_Arming.cpp:1786
 */
virtual bool mandatory_checks(bool report);
```

**Mandatory Validations**:
- OpenDroneID compliance (when required)
- RC calibration status (prevents control system corruption)
- Serial protocol configuration (prevents communication failures)
- Emergency stop system validation
- Critical parameter range validation

## Integration with Failsafe Systems

The safety check framework integrates closely with ArduPilot's failsafe systems:

### Pre-Arm Integration
- Safety checks prevent arming when conditions unsafe
- Continuous monitoring during disarmed state
- Real-time status reporting to ground control stations

### Runtime Monitoring  
- Subset of checks continue during flight
- Automatic disarming on critical failures
- Integration with emergency landing procedures

### Emergency Response
- Safety check failures can trigger immediate disarming
- Integration with parachute deployment systems
- Coordination with geofence and return-to-launch systems

## Development and Testing Guidelines

### Adding Custom Safety Checks

When implementing vehicle-specific safety checks:

1. **Override Base Methods**: Extend `pre_arm_checks()` in vehicle-specific subclass
2. **Error Reporting**: Use `check_failed()` method for consistent error messaging
3. **Check Gating**: Respect `check_enabled()` for user configuration
4. **Failure Handling**: Implement appropriate recovery procedures

Example implementation:
```cpp
bool VehicleSpecific_Arming::pre_arm_checks(bool report) {
    bool result = AP_Arming::pre_arm_checks(report);
    
    // Add vehicle-specific checks
    result &= custom_safety_check(report);
    
    return result;
}
```

### Testing Safety Checks

Comprehensive testing should validate:
- **Positive Cases**: All checks pass under normal conditions
- **Negative Cases**: Each check properly detects failure conditions  
- **Recovery Procedures**: Failure recovery mechanisms function correctly
- **Integration**: Interaction with other systems works properly

### Documentation Requirements

Safety check documentation must include:
- Detailed algorithm descriptions
- Failure mode analysis
- Recovery procedures
- Safety implications and warnings
- Parameter configuration guidance

## Related Documentation

- [Class Reference](class_reference.md) - Complete AP_Arming API documentation
- [Enumerations](enumerations.md) - Check types and arming method definitions
- [Parameters](parameters.md) - Safety threshold and configuration parameters
- [Usage Examples](usage_examples.md) - Integration patterns and code examples

## Safety Warnings

**🚨 CRITICAL SAFETY NOTICE**: 

- **Never bypass safety checks in production vehicles** without thorough testing and risk assessment
- **Validate all parameter changes** before deployment to operational vehicles  
- **Implement comprehensive testing** for any custom safety check modifications
- **Maintain safety margins** appropriate for operational environment and mission requirements
- **Follow regulatory requirements** for commercial operations and restricted airspace

**The AP_Arming safety check framework is designed to prevent accidents and ensure safe vehicle operation. Circumventing or disabling safety mechanisms can result in vehicle loss, property damage, or serious injury.**

---

**Source**: ArduPilot AP_Arming Library Documentation  
**Version**: Current Development Branch  
**Last Updated**: Documentation Generation Date  
**Maintainer**: ArduPilot Development Team