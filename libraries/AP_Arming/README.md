# AP_Arming Library

## Overview

The AP_Arming library is ArduPilot's comprehensive pre-flight safety check architecture and arming system, serving as the primary safety interlock for autonomous vehicle operations. This safety-critical module ensures vehicle readiness before enabling motor control by performing over 32 categories of system validation checks across hardware, sensors, configuration, and operational parameters.

### Safety Philosophy

ArduPilot follows a **safety-first design approach** where no vehicle can arm until all critical systems are verified as operational. The AP_Arming module implements this philosophy through:

- **Multi-layer validation**: Hardware, sensor, configuration, and operational readiness checks
- **Configurable safety levels**: Vehicle operators can adjust safety requirements based on operational needs
- **Comprehensive error reporting**: Clear diagnostic messages for troubleshooting arming failures
- **Emergency override capabilities**: Controlled mechanisms for bypassing checks in extreme situations
- **Audit trail**: Complete logging of all arming/disarming events with method tracking

The system is designed to prevent the most common causes of vehicle crashes:
- Sensor calibration failures leading to navigation errors
- Configuration mistakes resulting in unsafe flight modes
- Hardware malfunctions causing loss of control
- Mission planning errors creating dangerous flight paths

### Key Features

| Feature Category | Implementation | Safety Benefit |
|-----------------|----------------|----------------|
| **Hardware Validation** | Safety switch, IOMCU, servo/motor outputs, power system | Prevents arming with hardware failures |
| **Sensor Verification** | IMU, GPS, compass, barometer, airspeed calibration | Ensures navigation accuracy and stability |
| **Configuration Checks** | Parameter validation, RC calibration, flight mode setup | Prevents configuration-induced failures |
| **Mission Validation** | Waypoint integrity, rally points, geofence compliance | Ensures mission safety and completeness |
| **System Health** | Battery status, logging availability, communication links | Maintains operational capability throughout flight |

### Integration Points

The AP_Arming system integrates with all major ArduPilot subsystems:

```mermaid
graph TB
    subgraph "AP_Arming Core"
        AC[Arming Controller]
        PC[Pre-arm Checks]
        MC[Mandatory Checks]
        EM[Emergency Methods]
    end
    
    subgraph "Hardware Systems"
        HS[Safety Switch]
        IO[IOMCU Interface]
        PW[Power System]
        SV[Servo/Motor Outputs]
    end
    
    subgraph "Navigation Systems"
        IMU[Inertial Sensors]
        GPS[GNSS Receivers]
        COMP[Compass/Magnetometer]
        BARO[Barometric Pressure]
        AS[Airspeed Sensors]
    end
    
    subgraph "Mission Systems"
        MP[Mission Planner]
        RP[Rally Points]
        GF[Geofence System]
        WP[Waypoint Navigation]
    end
    
    subgraph "Communication Systems"
        RC[RC Receiver]
        GCS[Ground Control Station]
        TEL[Telemetry Systems]
        LOG[Data Logging]
    end
    
    AC --> PC
    PC --> MC
    MC --> EM
    
    PC --> HS
    PC --> IO
    PC --> PW
    PC --> SV
    
    PC --> IMU
    PC --> GPS
    PC --> COMP
    PC --> BARO
    PC --> AS
    
    PC --> MP
    PC --> RP
    PC --> GF
    PC --> WP
    
    PC --> RC
    PC --> GCS
    PC --> TEL
    PC --> LOG
```

## Architecture

### Class Structure

The AP_Arming system is implemented as a singleton class with vehicle-specific extensions:

```cpp
/**
 * @brief Core arming system providing comprehensive pre-flight safety validation
 * 
 * @details Implements multi-layer safety checks across hardware, sensors, configuration,
 *          and operational parameters. Supports multiple arming methods including RC
 *          transmitter, MAVLink commands, auxiliary switches, and emergency procedures.
 */
class AP_Arming {
public:
    // Arming check categories - each represents a critical safety domain
    enum class Check {
        ALL         = (1U << 0),   ///< Enable all available checks
        BARO        = (1U << 1),   ///< Barometric pressure sensor validation
        COMPASS     = (1U << 2),   ///< Magnetometer calibration and consistency
        GPS         = (1U << 3),   ///< GNSS receiver lock and accuracy
        INS         = (1U << 4),   ///< Inertial measurement unit health
        PARAMETERS  = (1U << 5),   ///< Configuration parameter validation
        RC          = (1U << 6),   ///< Radio control system calibration
        VOLTAGE     = (1U << 7),   ///< Board power supply validation
        BATTERY     = (1U << 8),   ///< Battery capacity and voltage checks
        AIRSPEED    = (1U << 9),   ///< Airspeed sensor calibration (planes)
        LOGGING     = (1U << 10),  ///< Data logging system availability
        SWITCH      = (1U << 11),  ///< Hardware safety switch status
        GPS_CONFIG  = (1U << 12),  ///< GPS configuration and protocol validation
        SYSTEM      = (1U << 13),  ///< General system health and resources
        MISSION     = (1U << 14),  ///< Mission planning and waypoint validation
        RANGEFINDER = (1U << 15),  ///< Distance sensor calibration and health
        CAMERA      = (1U << 16),  ///< Camera and gimbal system validation
        AUX_AUTH    = (1U << 17),  ///< Auxiliary authentication systems
        VISION      = (1U << 18),  ///< Visual odometry and SLAM systems
        FFT         = (1U << 19),  ///< Fast Fourier Transform noise analysis
        OSD         = (1U << 20),  ///< On-screen display system validation
    };
    
    // Arming methods - tracks how arming was initiated for audit purposes
    enum class Method {
        RUDDER       = 0,   ///< RC transmitter rudder gesture
        MAVLINK      = 1,   ///< Ground control station command
        AUXSWITCH    = 2,   ///< Auxiliary RC switch
        MOTORTEST    = 3,   ///< Motor test procedure
        SCRIPTING    = 4,   ///< Lua script command
        // ... additional methods for disarm-only scenarios
    };
};
```

### State Machine Architecture

The arming system implements a comprehensive state machine managing vehicle safety states:

```mermaid
stateDiagram-v2
    [*] --> Disarmed: System Boot
    
    Disarmed --> PreArmChecks: Arming Request
    PreArmChecks --> CheckProgress: Validate Systems
    
    CheckProgress --> Hardware: Check Category
    CheckProgress --> Sensors: Check Category  
    CheckProgress --> Configuration: Check Category
    CheckProgress --> Mission: Check Category
    CheckProgress --> System: Check Category
    
    Hardware --> ChecksFailed: Hardware Error
    Sensors --> ChecksFailed: Sensor Error
    Configuration --> ChecksFailed: Config Error
    Mission --> ChecksFailed: Mission Error
    System --> ChecksFailed: System Error
    
    Hardware --> MandatoryChecks: Hardware OK
    Sensors --> MandatoryChecks: Sensors OK
    Configuration --> MandatoryChecks: Config OK
    Mission --> MandatoryChecks: Mission OK
    System --> MandatoryChecks: System OK
    
    MandatoryChecks --> ChecksFailed: Critical Failure
    MandatoryChecks --> Armed: All Checks Pass
    
    ChecksFailed --> Disarmed: Display Errors
    Armed --> Disarmed: Disarm Command
    Armed --> Disarmed: Emergency Disarm
    Armed --> Disarmed: Automatic Disarm
    
    note right of PreArmChecks
        Comprehensive validation of:
        - Hardware safety switches
        - Sensor calibration status
        - Parameter configuration
        - Mission waypoint integrity
        - System resource availability
    end note
    
    note right of MandatoryChecks
        Critical checks that cannot
        be bypassed even if 
        ARMING_CHECK = 0:
        - Power system stability
        - Communication integrity
        - Safety switch compliance
    end note
```

### Check Execution Flow

The safety check system implements a prioritized validation sequence:

```mermaid
flowchart TD
    A[Arming Request Received] --> B[Initialize Check Context]
    B --> C[Load Check Configuration]
    C --> D[Begin Sequential Validation]
    
    D --> E{Hardware Checks}
    E -->|Pass| F{Sensor Checks}
    E -->|Fail| G[Report Hardware Errors]
    
    F -->|Pass| H{Configuration Checks}
    F -->|Fail| I[Report Sensor Errors]
    
    H -->|Pass| J{Mission Checks}
    H -->|Fail| K[Report Config Errors]
    
    J -->|Pass| L{System Checks}
    J -->|Fail| M[Report Mission Errors]
    
    L -->|Pass| N[Mandatory Checks]
    L -->|Fail| O[Report System Errors]
    
    N --> P{All Mandatory Pass?}
    P -->|Yes| Q[Vehicle Armed Successfully]
    P -->|No| R[Critical Failure - Cannot Arm]
    
    G --> S[Display Error Messages]
    I --> S
    K --> S
    M --> S
    O --> S
    R --> S
    
    S --> T[Update Arming Status]
    T --> U[Log Arming Event]
    
    Q --> V[Enable Motor Control]
    V --> W[Start Armed State Monitoring]
```

## Safety Check Categories

### Hardware Validation Checks

#### Safety Switch (Check::SWITCH)
**Purpose**: Ensures hardware safety switch is in the correct position before allowing motor control.

**Validation Criteria**:
- Safety switch must be in "ARMED" position for systems equipped with hardware switches
- IOMCU communication validated for flight controllers with separate I/O processors
- Emergency stop (E-Stop) functionality verified for ground vehicles

**Implementation** (`hardware_safety_check()`):
```cpp
/**
 * @brief Validates hardware safety interlock systems
 * @param report Enable error message reporting to ground control station
 * @return true if hardware safety systems are properly configured
 * 
 * @details Checks safety switch position, IOMCU communication status,
 *          and emergency stop functionality where applicable.
 */
```

**Common Failures**:
- Safety switch stuck in "SAFE" position
- IOMCU communication timeout
- E-Stop circuit malfunction

#### Power System (Check::VOLTAGE)
**Purpose**: Validates electrical power system stability and voltage levels.

**Validation Criteria**:
- Board voltage within acceptable range (typically 4.5V - 5.8V)
- Power supply noise levels below threshold
- Voltage regulator stability confirmed

**Common Failures**:
- Insufficient power supply capacity
- Voltage regulator instability
- Power connector issues

#### Servo/Motor Outputs (Check::SYSTEM)
**Purpose**: Ensures actuator control systems are properly configured and responsive.

**Validation Criteria**:
- All required output channels configured
- PWM signal generation functional
- ESC communication protocols operational (PWM/DShot/CAN)

### Sensor Validation Checks

#### Inertial Measurement Unit (Check::INS)
**Purpose**: Critical validation of motion sensing for flight control stability.

**Validation Criteria**:
- **Accelerometer Consistency**: Multiple accelerometers agree within threshold (default 0.75 m/s²)
- **Gyroscope Consistency**: Multiple gyroscopes agree within specified tolerance  
- **Calibration Status**: All IMUs properly calibrated with valid offsets
- **Temperature Stability**: IMU heating systems operational (if equipped)
- **Update Rate Validation**: Sensor data rates meet flight control requirements (≥400Hz)

**Implementation Details**:
```cpp
/**
 * @brief Comprehensive IMU health and calibration validation
 * @param report Enable diagnostic message reporting
 * @return true if all IMU systems meet safety requirements
 * 
 * @warning Critical for flight safety - IMU failures can cause immediate loss of control
 * @note Validates accelerometer/gyroscope consistency across multiple sensor instances
 */
virtual bool ins_checks(bool report);
```

**Safety Implications**:
- IMU failures can cause immediate loss of attitude control
- Inconsistent sensors lead to oscillations and instability
- Poor calibration results in drift and navigation errors

#### GPS/GNSS System (Check::GPS)
**Purpose**: Ensures position and navigation accuracy for autonomous operations.

**Validation Criteria**:
- **Fix Quality**: 3D GPS fix with minimum 6 satellites visible
- **Accuracy**: Horizontal dilution of precision (HDOP) < 2.0
- **Consistency**: Multiple GPS receivers agree within 50 meters
- **Health Status**: GPS receivers reporting healthy status and acceptable update rates
- **AHRS Integration**: GPS position agrees with AHRS estimate within 10 meters

**RTK GPS Enhancements**:
- RTK correction data reception and processing
- Fixed RTK solution for centimeter-level accuracy
- Base station communication link validation

#### Compass/Magnetometer (Check::COMPASS)
**Purpose**: Validates magnetic heading reference for navigation and control.

**Validation Criteria**:
- **Calibration Status**: Compass offsets properly configured and within limits
- **Field Strength**: Magnetic field strength within expected range (185-875 milligauss)
- **Consistency**: Multiple compasses agree in orientation
- **Earth Model Comparison**: Measured field matches WMM earth model (±100 mGauss)
- **Interference Detection**: No significant magnetic interference detected

**Common Issues**:
- Metal interference from vehicle structure
- Electronic interference from power systems
- Poor calibration in magnetically contaminated environment
- Compass mounting orientation errors

#### Barometric Pressure (Check::BARO)
**Purpose**: Altitude reference validation for vertical navigation and control.

**Validation Criteria**:
- Barometer sensors responding with valid pressure readings
- Multiple barometer consistency checks
- Reasonable altitude estimates compared to GPS
- Temperature compensation functional

#### Airspeed Sensor (Check::AIRSPEED - Planes Only)
**Purpose**: Validates airspeed measurement critical for fixed-wing flight envelope protection.

**Validation Criteria**:
- Airspeed sensor reporting valid data
- Sensor calibration and offset validation
- Pitot tube blockage detection
- Reasonable airspeed readings for current conditions

### Configuration Validation Checks

#### Parameter Validation (Check::PARAMETERS)
**Purpose**: Ensures all critical flight parameters are properly configured for safe operation.

**Validation Areas**:
- **Vehicle-Specific Parameters**: Frame type, motor configuration, control gains
- **Safety Parameters**: Failsafe thresholds, geofence boundaries, emergency procedures
- **Navigation Parameters**: Waypoint navigation settings, home position requirements
- **Sensor Parameters**: Calibration values, mounting orientations, scaling factors

**Parameter Safety Ranges**:
- Control gain limits to prevent instability
- Speed and acceleration limits within vehicle capabilities
- Battery and power system protection thresholds
- Communication timeout and retry configurations

#### RC Transmitter (Check::RC)
**Purpose**: Validates radio control system calibration and functionality.

**Validation Criteria**:
- **Channel Mapping**: All required control channels properly mapped
- **Calibration Range**: Full stick travel captured in calibration (1000-2000µs typical)
- **Deadzone Configuration**: Proper center deadzone settings to prevent control jitter
- **Failsafe Configuration**: RC failsafe values set for safe vehicle behavior
- **Transmitter Health**: Signal quality and update rate within acceptable limits

**Vehicle-Specific Requirements**:
- **Multirotors**: Roll, pitch, yaw, throttle + flight mode switching
- **Fixed-Wing**: Aileron, elevator, rudder, throttle + mode/autopilot controls
- **Ground Vehicles**: Steering, throttle + mode switching

#### Mission Planning (Check::MISSION)
**Purpose**: Validates autonomous mission parameters and waypoint sequences.

**Validation Criteria**:
- **Required Mission Items**: Vehicle-specific mandatory waypoints (takeoff, landing, rally points)
- **Waypoint Validity**: All coordinates within reasonable geographic bounds
- **Mission Completeness**: Logical mission sequence with proper termination
- **Geofence Compliance**: All waypoints within configured flight boundaries
- **Altitude Validation**: Waypoint altitudes within vehicle performance envelope

**Mission Item Requirements** (configurable via `ARMING_MIS_ITEMS` parameter):
- Land waypoints for autonomous landing capability  
- VTOL land items for vertical takeoff/landing aircraft
- DO_LAND_START commands for approach procedure initialization
- Takeoff waypoints for autonomous departure
- Rally points for emergency return locations
- Return-to-launch (RTL) capability validation

### System Health Checks

#### Battery System (Check::BATTERY)
**Purpose**: Critical power system validation to prevent power-loss emergencies.

**Validation Criteria**:
- **Voltage Levels**: Battery voltage above minimum threshold for safe operation
- **Capacity Monitoring**: Sufficient remaining capacity for planned mission duration
- **Current Consumption**: Power system operating within design limits
- **Cell Balance**: Individual cell voltages within acceptable range (LiPo batteries)
- **Temperature Monitoring**: Battery temperature within safe operating range

**Failsafe Integration**:
- Low battery voltage triggers return-to-launch
- Critical battery level forces immediate landing
- Battery failure detection enables emergency procedures

#### Data Logging (Check::LOGGING)
**Purpose**: Ensures flight data recording capability for post-flight analysis and incident investigation.

**Validation Criteria**:
- Logging storage media available (SD card, dataflash memory)
- Sufficient storage space for planned flight duration
- Logging system initialization successful
- Log file creation and writing capability verified

**Regulatory Compliance**: Many commercial operations require comprehensive flight data logging for safety and regulatory compliance.

#### Communication Systems (Check::SYSTEM)
**Purpose**: Validates communication links essential for safe operation and emergency response.

**Validation Areas**:
- **Ground Control Station**: MAVLink telemetry link operational
- **RC Transmitter**: Radio control signal quality and latency
- **CAN Bus Systems**: DroneCAN/UAVCAN device communication
- **Serial Protocols**: GPS, telemetry radio, companion computer interfaces

### Advanced Safety Checks

#### Geofence System (Check::SYSTEM)
**Purpose**: Validates flight boundary enforcement systems.

**Validation Criteria**:
- Geofence configuration loaded and valid
- Boundary definitions within reasonable geographic limits
- Fence action configuration appropriate for vehicle type
- Polygon fence point validation and closure

#### Terrain Database (Vehicle-Specific)
**Purpose**: Ensures terrain awareness capability for safe navigation.

**Validation Criteria**:
- Terrain database availability for mission area
- Terrain data currency and resolution adequate
- Terrain following system functionality
- Ground clearance safety margins configured

#### Visual Odometry (Check::VISION)
**Purpose**: Validates computer vision systems for GPS-denied navigation.

**Validation Criteria**:
- Visual odometry sensor initialization
- Camera calibration and functionality
- SLAM system convergence and accuracy
- Integration with navigation filter

## Parameter Configuration

### Core Arming Parameters

The AP_Arming system provides extensive parameter customization for different operational requirements:

#### ARMING_REQUIRE Parameter
**Purpose**: Fundamental arming requirement configuration
- **0 (Disabled)**: No arming requirements - immediate motor control (DANGEROUS)
- **1 (Yes, minimum PWM)**: Full safety checks with minimum throttle output when disarmed
- **2 (Yes, zero PWM)**: Full safety checks with no output when disarmed
- **3 (Auto-arm once)**: Automatic arming after successful pre-arm validation (Rover only)

#### ARMING_CHECK Parameter (Bitmask)
**Purpose**: Selective enabling/disabling of specific safety check categories

| Bit | Check Category | Description | Recommended |
|-----|---------------|-------------|-------------|
| 0 | ALL | Enable all available checks | ✓ Yes |
| 1 | BARO | Barometric pressure sensor validation | ✓ Yes |
| 2 | COMPASS | Magnetometer calibration and consistency | ✓ Yes |
| 3 | GPS | GNSS lock and accuracy requirements | ✓ Yes |
| 4 | INS | Inertial measurement unit health | ✓ Yes |
| 5 | PARAMETERS | Configuration parameter validation | ✓ Yes |
| 6 | RC | Radio control calibration | ✓ Yes |
| 7 | VOLTAGE | Board power supply validation | ✓ Yes |
| 8 | BATTERY | Battery level and health | ✓ Yes |
| 9 | AIRSPEED | Airspeed sensor (planes only) | ✓ Yes |
| 10 | LOGGING | Data logging availability | Recommended |
| 11 | SWITCH | Hardware safety switch | ✓ Yes |
| 12 | GPS_CONFIG | GPS configuration validation | ✓ Yes |
| 13 | SYSTEM | General system health | ✓ Yes |
| 14 | MISSION | Mission planning validation | Recommended |
| 15 | RANGEFINDER | Distance sensor health | Optional |
| 16 | CAMERA | Camera/gimbal systems | Optional |
| 17 | AUX_AUTH | Auxiliary authentication | Optional |
| 18 | VISION | Visual odometry systems | Optional |
| 19 | FFT | Noise analysis systems | Optional |
| 20 | OSD | On-screen display | Optional |

**Example Configurations**:
```
ARMING_CHECK = 1     # All checks enabled (safest, recommended)
ARMING_CHECK = 0     # All checks disabled (DANGEROUS, emergency only)
ARMING_CHECK = 72    # GPS lock (8) + RC channels (64) only
ARMING_CHECK = 319   # All basic checks except optional systems
```

#### ARMING_ACCTHRESH Parameter
**Purpose**: Accelerometer consistency threshold for multi-IMU systems
- **Range**: 0.25 - 3.0 m/s²
- **Default**: 0.75 m/s²
- **Lower values**: Stricter consistency requirements, harder to pass
- **Higher values**: More tolerant of IMU differences, easier to pass

#### ARMING_RUDDER Parameter
**Purpose**: Rudder-based arming control configuration
- **0 (Disabled)**: No rudder arming capability
- **1 (Arming Only)**: Right rudder arms, no disarm capability  
- **2 (Arm or Disarm)**: Right rudder arms, left rudder disarms

**Safety Note**: Rudder arming only functions with throttle at zero position ± deadzone.

#### ARMING_MIS_ITEMS Parameter (Bitmask)
**Purpose**: Required mission items for autonomous operations

| Bit | Mission Item | Vehicle Types | Safety Purpose |
|-----|--------------|---------------|----------------|
| 0 | Land | All | Autonomous landing capability |
| 1 | VTOL Land | VTOL aircraft | Vertical landing procedure |
| 2 | DO_LAND_START | Fixed-wing | Landing approach initialization |
| 3 | Takeoff | All | Autonomous departure capability |
| 4 | VTOL Takeoff | VTOL aircraft | Vertical takeoff procedure |
| 5 | Rally Point | All | Emergency return locations |
| 6 | RTL | All | Return-to-launch capability |

#### ARMING_OPTIONS Parameter (Bitmask)
**Purpose**: Advanced arming behavior modification
- **Bit 0**: Disable pre-arm display messages
- **Bit 1**: Suppress status text on arming state changes

### Safety Threshold Configuration

#### ARMING_MAGTHRESH Parameter
**Purpose**: Compass magnetic field strength validation threshold
- **Range**: 0 - 500 milligauss
- **Default**: 100 milligauss
- **Function**: Maximum allowed deviation from earth magnetic model
- **0**: Disables magnetic field strength checking

#### Battery Protection Parameters
Battery safety thresholds are configured through the `BATT_*` parameter group:
- `BATT_LOW_VOLT`: Voltage threshold for low battery warning
- `BATT_CRT_VOLT`: Critical voltage forcing emergency landing
- `BATT_LOW_MAH`: Capacity threshold for low battery warning
- `BATT_CRT_MAH`: Critical capacity forcing emergency procedures

### Vehicle-Specific Parameter Considerations

#### Multi-rotor Aircraft (Copter)
- Strict compass calibration requirements due to attitude control dependency
- Battery safety critical due to immediate crash risk on power loss
- GPS accuracy important for position hold and return-to-launch

#### Fixed-Wing Aircraft (Plane)
- Airspeed sensor validation essential for stall prevention
- Less strict GPS requirements for some flight modes
- Compass offsets more tolerant due to forward flight dynamics

#### Ground Vehicles (Rover)
- GPS accuracy critical for autonomous navigation
- Battery safety less critical due to controlled stop capability
- Terrain database important for obstacle avoidance

## Integration Guide

### Vehicle-Specific Implementation

The AP_Arming system provides a base implementation that individual vehicle types extend with specific safety requirements:

#### ArduCopter Integration
**File**: `ArduCopter/AP_Arming.cpp`

**Copter-Specific Safety Checks**:
```cpp
/**
 * @brief Copter-specific pre-arm validation extending base AP_Arming checks
 * @param report Enable diagnostic message output
 * @return true if all copter-specific safety requirements met
 * 
 * @details Adds multi-rotor specific validations:
 *          - Motor configuration and ESC response validation
 *          - Thrust-to-weight ratio adequacy checks  
 *          - Multi-rotor specific compass calibration requirements
 *          - Attitude control system readiness validation
 */
bool AP_Arming_Copter::pre_arm_checks(bool report) override;
```

**Critical Copter Considerations**:
- Immediate crash risk on power loss requires strict battery monitoring
- Attitude control dependency makes IMU health absolutely critical
- Motor failure detection and emergency landing procedures
- Precision hover capability verification for GPS-denied environments

#### ArduPlane Integration  
**File**: `ArduPlane/AP_Arming.cpp`

**Plane-Specific Safety Checks**:
```cpp
/**
 * @brief Fixed-wing aircraft pre-arm validation with aerodynamic considerations
 * @param report Enable diagnostic message output
 * @return true if all plane-specific safety requirements met
 * 
 * @details Validates fixed-wing specific systems:
 *          - Airspeed sensor calibration and functionality
 *          - Control surface deflection and response testing
 *          - Stall prevention system configuration
 *          - Automatic landing system readiness
 */
bool AP_Arming_Plane::pre_arm_checks(bool report) override;
```

**Key Plane Safety Features**:
- Airspeed sensor validation prevents stall conditions
- Control surface testing ensures aerodynamic control authority
- Takeoff and landing system validation for autonomous operations
- Energy management system configuration verification

#### ArduRover Integration
**File**: `Rover/AP_Arming.cpp`

**Ground Vehicle Safety Validations**:
- Steering system calibration and response testing
- Speed governor and safety limit configuration  
- Obstacle avoidance system readiness
- Emergency stop system functionality

#### ArduSub Integration
**File**: `ArduSub/AP_Arming.cpp`

**Underwater Vehicle Considerations**:
- Pressure sensor validation for depth control
- Buoyancy control system configuration
- Water leak detection system functionality
- Emergency surface procedure validation

### Custom Arming Check Implementation

Developers can extend the arming system with custom safety checks:

```cpp
/**
 * @brief Example custom arming check implementation
 * @param report Enable error message reporting
 * @return true if custom safety requirements satisfied
 */
bool AP_Arming_Custom::custom_safety_check(bool report) {
    // Implement custom safety validation logic
    if (!custom_system_healthy()) {
        check_failed(Check::SYSTEM, report, "Custom system not ready");
        return false;
    }
    
    // Additional safety validations...
    return true;
}

// Override pre_arm_checks to include custom validation
bool AP_Arming_Custom::pre_arm_checks(bool report) {
    // Call base class implementation first
    if (!AP_Arming::pre_arm_checks(report)) {
        return false;
    }
    
    // Add custom checks
    return custom_safety_check(report);
}
```

### Parameter Integration

Custom parameters can be added to the arming system:

```cpp
// Add custom parameters to var_info array
const AP_Param::GroupInfo AP_Arming_Custom::var_info[] = {
    // Inherit base parameters
    AP_NESTEDGROUPINFO(AP_Arming, 0),
    
    // Add custom parameters
    AP_GROUPINFO("CUSTOM_THRESH", 1, AP_Arming_Custom, custom_threshold, 50.0f),
    AP_GROUPEND
};
```

### Emergency Override Implementation

Safety-critical situations may require emergency arming capability:

```cpp
/**
 * @brief Emergency arming bypass for critical situations
 * @param method Arming method being used
 * @return true if emergency conditions warrant safety bypass
 * 
 * @warning Use only in extreme emergencies - bypasses critical safety checks
 * @note All emergency arming events are logged for post-incident analysis
 */
bool AP_Arming::emergency_arm_override(Method method) {
    // Validate emergency conditions
    if (method != Method::EMERGENCY_OVERRIDE) {
        return false;
    }
    
    // Log emergency arming event
    Log_Write_Emergency_Arm(method);
    
    // Perform minimal critical checks only
    return minimal_safety_validation();
}
```

## Arming Methods and Procedures

### Standard Arming Methods

#### RC Transmitter (Rudder) Arming
**Procedure**: 
1. Throttle stick to minimum position
2. Rudder stick to full right position for 2-3 seconds
3. Vehicle performs pre-arm checks
4. Motors arm if all checks pass

**Configuration**:
- Enabled via `ARMING_RUDDER` parameter
- Requires throttle at zero ± deadzone
- Can be configured for arm-only or arm/disarm functionality

**Safety Features**:
- Automatic timeout if held too long
- Disabled in certain flight modes for safety
- Requires proper RC calibration

#### Ground Control Station (MAVLink) Arming
**Procedure**:
1. GCS sends MAV_CMD_COMPONENT_ARM_DISARM command
2. Vehicle validates command authenticity and source
3. Pre-arm checks executed
4. Acknowledgment sent to GCS

**Implementation**:
```cpp
/**
 * @brief Process MAVLink arming command from ground control station
 * @param packet MAVLink command packet containing arming request
 * @return MAV_RESULT indicating success/failure with reason code
 */
MAV_RESULT handle_command_component_arm_disarm(const mavlink_command_long_t &packet);
```

#### Auxiliary Switch Arming
**Purpose**: Hardware switch-based arming for rapid deployment scenarios

**Configuration**:
- Assigned to any available RC channel via `RCx_OPTION` parameter
- Supports momentary or latching switch behavior
- Can be combined with other arming methods

### Emergency Disarming Methods

The arming system provides multiple emergency disarm triggers for safety:

```mermaid
flowchart TD
    A[Armed Vehicle] --> B{Emergency Condition}
    
    B -->|Battery Critical| C[Battery Failsafe Disarm]
    B -->|Crash Detected| D[Crash Detection Disarm]
    B -->|CPU Overload| E[CPU Failsafe Disarm]
    B -->|EKF Failure| F[Navigation Failsafe Disarm]
    B -->|Radio Lost| G[Radio Failsafe Action]
    B -->|Fence Breach| H[Geofence Violation Response]
    B -->|Pilot Command| I[Manual Disarm Request]
    B -->|GCS Command| J[Ground Station Disarm]
    B -->|Mission Complete| K[Automatic Mission Disarm]
    B -->|Parachute Deploy| L[Parachute Deployment Disarm]
    
    C --> M[Emergency Landing Sequence]
    D --> N[Immediate Motor Cutoff]
    E --> N
    F --> O[Controlled Emergency Landing]
    G --> P[Execute RC Failsafe Action]
    H --> Q[Fence Breach Response]
    I --> R[Normal Disarm Procedure]
    J --> R
    K --> S[Mission Complete Landing]
    L --> N
```

### Advanced Arming Procedures

#### Auxiliary Authentication (Check::AUX_AUTH)
**Purpose**: Multi-factor authentication for high-security applications

**Implementation**:
- Supports up to 3 auxiliary authentication sources
- Lua scripting integration for custom authentication logic
- Biometric or external device validation capability

```cpp
/**
 * @brief Auxiliary authentication system for enhanced security
 * @param auth_id Unique identifier for authentication source
 * @param auth_data Authentication data payload
 * @return true if authentication successful
 */
bool set_aux_auth_passed(uint8_t auth_id);
void set_aux_auth_failed(uint8_t auth_id, const char* fail_msg);
```

#### Scripted Arming Control
**Purpose**: Lua script-based custom arming logic

**Capabilities**:
- Custom pre-arm check implementation
- Environmental condition validation
- Mission-specific safety requirements
- Integration with external systems

## Troubleshooting Guide

### Common Arming Check Failures

#### "PreArm: Compass not healthy"
**Symptoms**: Compass health check failure, inconsistent magnetic readings

**Troubleshooting Steps**:
1. **Check Compass Calibration**:
   - Perform compass calibration in open area away from metal objects
   - Ensure 360-degree rotation in all axes during calibration
   - Verify calibration completion and parameter storage

2. **Validate Mounting Orientation**:
   - Confirm `COMPASS_ORIENT` parameter matches physical installation
   - Check for compass mounting misalignment
   - Verify external compass connection integrity

3. **Eliminate Magnetic Interference**:
   - Move away from metal structures, power lines, vehicles
   - Check for internal interference from power cables, motors
   - Test compass readings at different locations

4. **Advanced Diagnostics**:
   - Enable compass logging and analyze magnetic field data
   - Check for consistent readings across multiple compass instances
   - Compare measured field strength with WMM earth model

#### "PreArm: GPS Lock" / "PreArm: Bad GPS fix"
**Symptoms**: GPS system not achieving adequate fix quality

**Troubleshooting Steps**:
1. **Verify GPS Reception**:
   - Ensure clear sky view with minimal obstructions
   - Check GPS antenna placement and orientation
   - Validate GPS connector and cable integrity

2. **GPS Configuration Validation**:
   - Confirm correct GPS protocol configuration (`GPS_TYPE`)
   - Verify baud rate settings match GPS receiver
   - Check for GPS firmware updates

3. **Fix Quality Requirements**:
   - Wait for adequate satellite count (minimum 6 visible)
   - Monitor HDOP values - should be < 2.0 for good accuracy
   - Consider RTK corrections for precision applications

4. **Multi-GPS Consistency**:
   - For dual GPS systems, ensure both receivers achieve good fix
   - Check GPS position agreement within 50 meters
   - Validate GPS/AHRS position correlation

#### "PreArm: Accelerometers inconsistent"
**Symptoms**: Multiple accelerometers reporting different readings

**Troubleshooting Steps**:
1. **IMU Calibration**:
   - Perform complete accelerometer calibration
   - Ensure vehicle is level and stable during calibration
   - Repeat calibration if inconsistency persists

2. **Vibration Analysis**:
   - Check vehicle mounting for excessive vibration
   - Analyze IMU clipping and vibration levels in logs
   - Improve vibration isolation if needed

3. **Hardware Validation**:
   - Test individual IMU health through diagnostic tools
   - Check for IMU hardware failures or damage
   - Consider sensor replacement if consistently failing

4. **Threshold Adjustment**:
   - Temporarily increase `ARMING_ACCTHRESH` to isolate issue
   - Determine if threshold adjustment is appropriate for platform
   - Return to default threshold after hardware issues resolved

#### "PreArm: Battery warning"
**Symptoms**: Battery system not meeting safety requirements

**Troubleshooting Steps**:
1. **Battery Voltage Validation**:
   - Measure actual battery voltage with multimeter
   - Compare with reported voltage in ground station
   - Calibrate voltage sensing if discrepancy exists

2. **Battery Configuration**:
   - Verify `BATT_MONITOR` type matches hardware setup
   - Check battery cell count configuration
   - Validate voltage divider and current sensor settings

3. **Safety Threshold Review**:
   - Review `BATT_LOW_VOLT` and `BATT_CRT_VOLT` settings
   - Ensure thresholds appropriate for battery chemistry
   - Consider battery degradation and age factors

4. **Power System Health**:
   - Check battery connector integrity and resistance
   - Test battery under load conditions
   - Monitor battery internal resistance and health metrics

### Advanced Diagnostic Procedures

#### Parameter Validation Failures
**Issue**: Configuration parameters outside safe ranges or conflicting settings

**Resolution Steps**:
1. **Parameter Audit**:
   - Use parameter comparison tools to validate configuration
   - Check for parameters outside documented ranges
   - Identify conflicting parameter combinations

2. **Default Reset Procedure**:
   - Reset problematic parameter groups to defaults
   - Reconfigure incrementally to identify issues
   - Document all parameter changes for repeatability

3. **Vehicle-Specific Validation**:
   - Ensure parameters appropriate for specific vehicle configuration
   - Validate frame type and motor configuration consistency
   - Check control gain values for stability

#### Mission Planning Failures
**Issue**: Mission waypoints or configuration not meeting safety requirements

**Resolution Steps**:
1. **Mission Validation**:
   - Check all waypoints within reasonable geographic bounds
   - Verify altitude settings within vehicle performance envelope
   - Ensure proper mission sequence and termination

2. **Required Item Verification**:
   - Validate presence of required mission items per `ARMING_MIS_ITEMS`
   - Check takeoff, landing, and rally point configurations
   - Ensure RTL capability properly configured

3. **Geofence Integration**:
   - Verify all mission waypoints within geofence boundaries
   - Check fence action configuration compatibility
   - Test fence breach response procedures

### Regulatory Compliance Considerations

#### Commercial UAV Operations
**Requirements**: Enhanced safety validation for commercial operations

**Implementation**:
1. **Mandatory Check Enforcement**:
   - Ensure `ARMING_CHECK = 1` (all checks enabled)
   - Validate all safety-critical systems before each flight
   - Maintain comprehensive pre-flight inspection procedures

2. **Documentation Requirements**:
   - Log all arming check results and any failures
   - Maintain records of parameter configurations
   - Document any emergency override usage

3. **Pilot Training Compliance**:
   - Ensure pilots understand all arming check meanings
   - Train on proper troubleshooting procedures
   - Establish clear go/no-go decision criteria

#### Safety Management Systems
**Integration**: Arming system integration with SMS frameworks

**Implementation**:
1. **Risk Assessment Integration**:
   - Map arming check failures to operational risks
   - Establish failure trend monitoring
   - Implement predictive maintenance based on check patterns

2. **Incident Investigation Support**:
   - Comprehensive logging of all arming/disarming events
   - Method tracking for post-incident analysis
   - Integration with overall flight data recording

## Emergency Procedures

### Emergency Disarming Scenarios

#### Immediate Disarm Situations
**Triggers**: Critical safety events requiring immediate motor cutoff

**Automatic Disarm Conditions**:
- Crash detection activation
- CPU failsafe due to processor overload
- Critical battery level with no landing capability
- Parachute deployment activation
- Emergency termination command

**Implementation**:
```cpp
/**
 * @brief Emergency disarm with immediate motor cutoff
 * @param method Disarm trigger method for logging
 * @param reason Human-readable disarm reason
 * 
 * @warning Immediately cuts motor power - vehicle will fall
 * @note Used only when continued powered flight is more dangerous than crash
 */
void emergency_disarm(Method method, const char* reason);
```

#### Controlled Emergency Landing
**Triggers**: Serious but not immediately critical failures

**Managed Disarm Conditions**:
- EKF navigation failure with backup systems available
- Single GPS loss in dual-GPS configuration
- Radio failsafe with sufficient battery for emergency procedures
- Geofence breach requiring return to safe area

### Safety Override Procedures

#### Emergency Arming Override
**Purpose**: Enable arming in extreme emergency situations despite check failures

**Authorization Requirements**:
- Physical access to vehicle required (no remote override)
- Manual safety switch override sequence
- Emergency code authentication

**Procedure**:
1. Set `ARMING_CHECK = 0` to disable all non-mandatory checks
2. Use forced arming method with emergency authentication
3. All emergency arming events logged with full context
4. Mandatory checks still enforced (power, communications)

**Risk Mitigation**:
- Emergency override expires after single flight
- Comprehensive logging for post-event analysis
- Automatic parameter reset to safe values after emergency

#### Safety Parameter Recovery
**Purpose**: Restore safe parameter values after emergency modifications

**Implementation**:
```cpp
/**
 * @brief Restore safety-critical parameters to known-good values
 * @return true if parameter restoration successful
 * 
 * @details Resets all safety-critical parameters to defaults:
 *          - ARMING_CHECK back to full validation
 *          - Safety threshold values to conservative settings
 *          - Failsafe actions to safest available options
 */
bool restore_safety_parameters();
```

### Integration with Vehicle Failsafe Systems

#### Multi-Layer Safety Architecture
The arming system integrates with comprehensive vehicle failsafe mechanisms:

```mermaid
graph TB
    subgraph "Safety Layer 1: Pre-Flight"
        A[AP_Arming Pre-Flight Checks]
        B[Hardware Safety Validation]
        C[Configuration Verification]
    end
    
    subgraph "Safety Layer 2: Runtime Monitoring"
        D[Battery Failsafe]
        E[GPS Failsafe]
        F[Radio Failsafe]
        G[EKF Failsafe]
    end
    
    subgraph "Safety Layer 3: Emergency Response"
        H[Return to Launch]
        I[Emergency Landing]
        J[Position Hold]
        K[Motor Cutoff]
    end
    
    subgraph "Safety Layer 4: Physical Protection"
        L[Parachute Deployment]
        M[Geofence Enforcement]
        N[Collision Avoidance]
    end
    
    A --> D
    B --> E
    C --> F
    
    D --> H
    E --> I
    F --> J
    G --> K
    
    H --> L
    I --> M
    J --> N
```

This comprehensive safety architecture ensures multiple layers of protection throughout the entire flight envelope, with the AP_Arming system serving as the critical first line of defense through thorough pre-flight validation.

---

**Source Code References**:
- `libraries/AP_Arming/AP_Arming.h` - Core arming system interface and check enumeration
- `libraries/AP_Arming/AP_Arming.cpp` - Main implementation with all safety check methods
- `libraries/AP_Arming/AP_Arming_config.h` - Compile-time configuration options
- Vehicle-specific implementations in `ArduCopter/`, `ArduPlane/`, `Rover/`, `ArduSub/`

**Related Documentation**:
- ArduPilot Wiki: [Pre-Arm Safety Checks](https://ardupilot.org/copter/docs/prearm_safety_check.html)
- Parameter Reference: [ARMING Parameters](https://ardupilot.org/copter/docs/parameters.html#arming-parameters)
- Safety Guidelines: [Vehicle Safety Features](https://ardupilot.org/dev/docs/safety-features.html)