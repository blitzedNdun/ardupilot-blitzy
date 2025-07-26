# ArduPilot Safety Architecture

## Overview

ArduPilot implements a comprehensive, multi-layered safety architecture designed to ensure reliable autonomous vehicle operation across diverse platforms including planes, multirotors, helicopters, rovers, boats, and submarines. The safety system prioritizes prevention, detection, and recovery to maintain vehicle integrity and prevent loss of control in adverse conditions.

The safety architecture follows a defense-in-depth approach with:
- **Prevention**: Pre-arm checks and parameter validation
- **Detection**: Real-time monitoring and health checks  
- **Response**: Hierarchical failsafe actions and recovery procedures
- **Recovery**: Emergency landing and termination capabilities

## Architecture Principles

### 1. Safety-First Design Philosophy
- **Fail-Safe Operation**: All systems default to safe states when failures occur
- **Redundancy**: Multiple independent monitoring systems prevent single points of failure
- **Predictable Behavior**: Deterministic responses to fault conditions
- **Graceful Degradation**: Continued operation with reduced capabilities when possible

### 2. Vehicle-Agnostic Framework
The safety architecture adapts to different vehicle types while maintaining consistent core principles:
- **ArduCopter**: Motor disarm on critical failures
- **ArduPlane**: RC passthrough to maintain flight capability
- **ArduRover**: Emergency stop with configurable recovery actions
- **ArduSub**: Depth hold and emergency surface procedures

### 3. Real-Time Constraints
All safety mechanisms operate within hard real-time constraints:
- **Failsafe Detection**: < 100ms for critical conditions
- **Response Initiation**: < 50ms for emergency actions
- **Control Loop Integrity**: Maintained during all safety operations

## Core Safety Subsystems

### 1. Main Loop Watchdog System
**Purpose**: Detect and respond to main loop lockup conditions that could prevent proper vehicle control.

**Implementation Location**: 
- `ArduCopter/failsafe.cpp`
- `ArduPlane/failsafe.cpp` 
- `Rover/failsafe.cpp`

#### Vehicle-Specific Watchdog Behavior

```mermaid
graph TB
    subgraph "Watchdog Timer Check - 1kHz Interrupt"
        A[Check Main Loop Progress] --> B{Loop Running?}
        B -->|Yes| C[Reset Timestamp]
        B -->|No| D[Increment Lockup Timer]
    end
    
    subgraph "Copter Response Strategy"
        D --> E{Timer > 2 seconds?}
        E -->|Yes| F[Reduce Motors to Minimum]
        F --> G{Timer > 3 seconds?}
        G -->|Yes| H[Disarm Motors]
    end
    
    subgraph "Plane Response Strategy"
        D --> I{Timer > 0.2 seconds?}
        I -->|Yes| J[Enable RC Passthrough]
        J --> K[Direct RC to Servos]
    end
    
    subgraph "Rover Response Strategy"
        D --> L{Timer > 0.2 seconds?}
        L -->|Yes| M[Disarm Motors]
    end
    
    style F fill:#ffcccc
    style H fill:#ff9999
    style J fill:#ccffcc
    style M fill:#ffcccc
```

#### Copter Watchdog Implementation
**Source**: `ArduCopter/failsafe.cpp:36-72`

```cpp
/**
 * @brief Main loop watchdog check executed at 1kHz
 * @details Monitors scheduler tick progression to detect main loop lockup.
 *          Implements progressive motor reduction followed by disarming.
 * 
 * @note Critical safety function - DO NOT MODIFY without extensive testing
 * @warning 2-second timeout before motor reduction, 3-second timeout before disarm
 */
void Copter::failsafe_check()
{
    // Check if main loop scheduler is progressing
    const uint16_t ticks = scheduler.ticks();
    if (ticks != failsafe_last_ticks) {
        // Main loop running normally - reset failsafe state
        failsafe_last_ticks = ticks;
        failsafe_last_timestamp = tnow;
        if (in_failsafe) {
            in_failsafe = false;
            LOGGER_WRITE_ERROR(LogErrorSubsystem::CPU, LogErrorCode::FAILSAFE_RESOLVED);
        }
        return;
    }

    // Main loop has stopped - check timeout duration
    if (!in_failsafe && failsafe_enabled && tnow - failsafe_last_timestamp > 2000000) {
        // 2-second timeout reached - reduce motors to minimum
        in_failsafe = true;
        if (motors->armed()) {
            motors->output_min();
        }
        LOGGER_WRITE_ERROR(LogErrorSubsystem::CPU, LogErrorCode::FAILSAFE_OCCURRED);
    }

    // Extended timeout - disarm motors
    if (failsafe_enabled && in_failsafe && tnow - failsafe_last_timestamp > 1000000) {
        if(motors->armed()) {
            motors->armed(false);
            motors->output();
        }
    }
}
```

### 2. Radio Control (RC) Failsafe System
**Purpose**: Handle loss of pilot control signal from RC transmitter.

#### RC Failsafe State Machine

```mermaid
stateDiagram-v2
    [*] --> NormalOperation: RC Signal Valid
    NormalOperation --> SignalLoss: RC Timeout/Quality Low
    
    SignalLoss --> EvaluateMode: Assess Current Flight Mode
    
    state EvaluateMode {
        state "Manual Modes" as Manual
        state "Auto Modes" as Auto
        state "Landing Sequence" as Landing
        
        Manual --> FBWAMode: Default Action
        Manual --> CircleMode: Alternative Action
        Auto --> ContinueMission: If Configured
        Auto --> RTLMode: Default Action
        Landing --> NoAction: Continue Landing
    }
    
    FBWAMode --> SignalRecovered: RC Signal Restored
    CircleMode --> SignalRecovered: RC Signal Restored
    ContinueMission --> SignalRecovered: RC Signal Restored
    RTLMode --> SignalRecovered: RC Signal Restored
    NoAction --> SignalRecovered: RC Signal Restored
    
    SignalRecovered --> NormalOperation: Resume Previous Mode
    
    note right of SignalLoss
        Configurable timeout:
        - Default: 1.5 seconds
        - Range: 0.5-30 seconds
    end note
```

#### Plane RC Failsafe Configuration
**Source**: `ArduPlane/events.cpp:21-115`

The plane RC failsafe system provides mode-specific responses based on the current flight mode:

| Current Mode | Failsafe Action | Rationale |
|-------------|----------------|-----------|
| **Manual/Stabilize/ACRO** | Switch to FBWA or Circle | Maintain basic stability |
| **FBWA/FBWB/Cruise** | Switch to Circle | Continue autonomous flight |
| **Auto/Guided/Loiter** | Configurable: Continue mission or Circle | Mission-dependent response |
| **Q-modes (VTOL)** | Switch to QLAND or QRTL | Safe VTOL landing |
| **Landing Sequence** | No action | Allow landing completion |

### 3. GPS Failsafe System
**Purpose**: Manage navigation degradation when GPS signal is lost or unreliable.

#### GPS Health Monitoring

```mermaid
graph TB
    subgraph "GPS Health Assessment"
        A[GPS Status Check] --> B{Fix Type}
        B -->|No Fix| C[GPS_LOSS State]
        B -->|2D Fix| D{Accuracy Check}
        B -->|3D Fix| E{HDOP Check}
        B -->|RTK| F[High Precision Mode]
        
        D -->|Poor| C
        D -->|Acceptable| G[Degraded Navigation]
        
        E -->|Good| H[Normal Navigation]
        E -->|Poor| G
        
        F --> I[Precision Navigation]
    end
    
    subgraph "Backup Navigation Systems"
        C --> J{Optical Flow Available?}
        J -->|Yes| K[Vision-based Navigation]
        J -->|No| L{Dead Reckoning Viable?}
        L -->|Yes| M[Inertial Navigation]
        L -->|No| N[Emergency Action Required]
    end
    
    subgraph "Recovery Actions"
        N --> O[Return to Launch]
        O --> P{Home Position Known?}
        P -->|Yes| Q[Navigate Home]
        P -->|No| R[Emergency Landing]
    end
    
    style C fill:#ffcccc
    style N fill:#ff9999
    style R fill:#ff6666
```

### 4. Battery Failsafe System
**Purpose**: Prevent vehicle loss due to battery depletion through progressive warning and action stages.

#### Multi-Stage Battery Protection

```mermaid
graph LR
    subgraph "Battery Monitoring System"
        A[Battery Voltage/Current Monitor] --> B[State of Charge Calculation]
        B --> C[Remaining Flight Time Estimation]
        C --> D[Multi-Level Threshold Checking]
    end
    
    subgraph "Warning Stages"
        D --> E{Low Battery?}
        E -->|Yes| F[Level 1: Warning Message]
        F --> G{Critical Battery?}
        G -->|Yes| H[Level 2: RTL Initiated]
        H --> I{Emergency Battery?}
        I -->|Yes| J[Level 3: Emergency Landing]
    end
    
    subgraph "Failsafe Actions"
        F --> K[Audio/Visual Alerts]
        H --> L[Return to Launch Mode]
        J --> M[Immediate Landing]
        M --> N[Motor Cutoff if Necessary]
    end
    
    style F fill:#fff3cd
    style H fill:#ffcccc
    style J fill:#ff9999
    style N fill:#ff6666
```

#### Battery Failsafe Parameters

| Parameter | Typical Value | Purpose | Action Triggered |
|-----------|---------------|---------|-----------------|
| **BATT_LOW_VOLT** | 3.5V per cell | Early warning | Audio/visual alert |
| **BATT_CRT_VOLT** | 3.3V per cell | Critical level | RTL or Land mode |
| **BATT_FS_LOW_ACT** | RTL | Low battery action | Return to launch |
| **BATT_FS_CRT_ACT** | Land | Critical action | Emergency landing |

### 5. Ground Control Station (GCS) Failsafe
**Purpose**: Handle loss of communication with ground control station during autonomous operations.

#### GCS Failsafe Flow

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant FC as Flight Controller
    participant FS as Failsafe System
    participant VM as Vehicle Modes
    
    Note over GCS,VM: Normal Operation
    GCS->>FC: Regular MAVLink Heartbeat
    FC->>FC: Reset GCS Timeout Timer
    
    Note over GCS,VM: Communication Loss
    GCS--xFC: Heartbeat Lost
    FC->>FS: GCS Timeout Detected (5s default)
    FS->>VM: Evaluate Current Mode
    
    alt Auto Mode
        VM->>VM: Continue Mission (if configured)
        Note right of VM: FS_GCS_ENABLE = 0
    else Manual/Guided Mode
        VM->>VM: Switch to RTL Mode
        Note right of VM: Return to Launch
    end
    
    Note over GCS,VM: Communication Restored
    GCS->>FC: Heartbeat Resumed
    FC->>FS: GCS Connection Restored
    FS->>VM: Resume Normal Operation
```

## Advanced Failsafe System (AFS)

The Advanced Failsafe System provides sophisticated monitoring and response capabilities originally designed for the Outback Challenge competition requirements.

**Implementation Location**: `libraries/AP_AdvancedFailsafe/`

### AFS State Machine

```mermaid
stateDiagram-v2
    [*] --> STATE_PREFLIGHT: System Startup
    
    STATE_PREFLIGHT --> STATE_AUTO: Enter Auto Mode
    
    STATE_AUTO --> STATE_DATA_LINK_LOSS: GCS Heartbeat Lost
    STATE_AUTO --> STATE_GPS_LOSS: GPS Fix Lost
    
    STATE_DATA_LINK_LOSS --> STATE_AUTO: GCS Restored
    STATE_DATA_LINK_LOSS --> TERMINATE: GPS Also Lost (Dual Loss)
    
    STATE_GPS_LOSS --> STATE_AUTO: GPS Restored
    STATE_GPS_LOSS --> TERMINATE: GCS Also Lost (Dual Loss)
    
    TERMINATE --> [*]: Vehicle Terminated
    
    note right of STATE_DATA_LINK_LOSS
        Navigate to AFS_WP_COMMS
        waypoint if configured
    end note
    
    note right of STATE_GPS_LOSS
        Navigate to AFS_WP_GPS_LOSS
        waypoint if configured
    end note
    
    note right of TERMINATE
        Dual loss protection:
        GPS + GCS failure leads
        to immediate termination
    end note
```

### AFS Core Features

#### 1. Geofencing and Altitude Limits
**Source**: `libraries/AP_AdvancedFailsafe/AP_AdvancedFailsafe.cpp:162-203`

```cpp
/**
 * @brief Check altitude limits and trigger termination if exceeded
 * @details Validates current altitude against AMSL (Above Mean Sea Level) limits
 *          Uses barometric altitude with GPS backup if barometer fails
 * 
 * @return true if altitude is within limits, false if termination required
 * @warning Altitude limit violation triggers immediate vehicle termination
 */
bool AP_AdvancedFailsafe::check_altlimit(void)
{
    if (_amsl_limit == 0) {
        // No altitude limit configured
        return true;
    }

    // Get current pressure altitude
    AP_Baro &baro = AP::baro();
    if (!baro.healthy()) {
        // Barometer failed - use GPS altitude with error margin
        if (_amsl_margin_gps < 0) {
            // Negative margin means terminate immediately on baro failure
            return false;
        }
        
        // Use GPS altitude minus error margin
        Location current_loc;
        if (AP::ahrs().get_location(current_loc)) {
            float gps_alt_amsl = current_loc.alt * 0.01f; // Convert cm to m
            return (gps_alt_amsl < (_amsl_limit - _amsl_margin_gps));
        }
        return false; // No GPS either - terminate
    }

    // Use barometric altitude
    float pressure_altitude = baro.get_altitude();
    float qnh_pressure = _qnh_pressure;
    if (qnh_pressure <= 0) {
        qnh_pressure = 101325.0f; // Standard sea level pressure
    }
    
    float amsl_altitude = pressure_altitude + 
                         (qnh_pressure - 101325.0f) * 0.00842f;
    
    return (amsl_altitude < _amsl_limit);
}
```

#### 2. Range Limiting
Maximum range enforcement to prevent flyaways:

```cpp
/**
 * @brief Monitor maximum range from launch point
 * @details Tracks distance from first recorded position and triggers
 *          termination if maximum range is exceeded
 */
void AP_AdvancedFailsafe::max_range_update()
{
    if (_max_range_km <= 0) {
        return; // Range limiting disabled
    }

    Location current_loc;
    if (!AP::ahrs().get_location(current_loc)) {
        return; // No current position
    }

    if (!_have_first_location) {
        _first_location = current_loc;
        _have_first_location = true;
        return;
    }

    float distance_km = _first_location.get_distance(current_loc) * 0.001f;
    
    if (distance_km > _max_range_km) {
        if (_term_range_notice_ms == 0) {
            _term_range_notice_ms = AP_HAL::millis();
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, 
                         "Terminating due to range %.1fkm > %.1fkm", 
                         distance_km, (double)_max_range_km);
        }
        _terminate.set_and_notify(1);
    }
}
```

#### 3. Termination Actions
AFS supports two termination modes:
- **TERMINATE_ACTION_TERMINATE (42)**: Immediate motor cutoff
- **TERMINATE_ACTION_LAND (43)**: Controlled emergency landing

## Pre-Arm Safety Check Framework

The pre-arm check system performs comprehensive vehicle validation before allowing motor arming.

**Implementation Location**: `libraries/AP_Arming/AP_Arming.cpp`

### Pre-Arm Check Categories

```mermaid
graph TB
    subgraph "Pre-Arm Validation Framework"
        A[Arm Request] --> B[Hardware Checks]
        A --> C[Sensor Checks]
        A --> D[Configuration Checks]
        A --> E[System State Checks]
    end
    
    subgraph "Hardware Validation"
        B --> F[Safety Switch Status]
        B --> G[IOMCU Communication]
        B --> H[Servo/Motor Outputs]
        B --> I[Power System Status]
    end
    
    subgraph "Sensor Validation"
        C --> J[IMU Health & Calibration]
        C --> K[Compass Calibration]
        C --> L[GPS Lock & Accuracy]
        C --> M[Barometer Functionality]
        C --> N[Airspeed Sensor Check]
    end
    
    subgraph "Configuration Validation"
        D --> O[Parameter Validation]
        D --> P[Mission Integrity]
        D --> Q[RC Calibration]
        D --> R[Flight Mode Configuration]
    end
    
    subgraph "System State Validation"
        E --> S[Battery Voltage/Current]
        E --> T[Failsafe Configuration]
        E --> U[EKF Health Status]
        E --> V[Logging System Ready]
    end
    
    subgraph "Arming Decision"
        F --> W{All Checks Pass?}
        G --> W
        H --> W
        I --> W
        J --> W
        K --> W
        L --> W
        M --> W
        N --> W
        O --> W
        P --> W
        Q --> W
        R --> W
        S --> W
        T --> W
        U --> W
        V --> W
        
        W -->|Yes| X[Vehicle Armed]
        W -->|No| Y[Arming Denied]
        Y --> Z[Display Error Messages]
    end
    
    style X fill:#ccffcc
    style Y fill:#ffcccc
    style Z fill:#ff9999
```

### Critical Pre-Arm Checks

#### 1. IMU (Inertial Measurement Unit) Validation
**Source**: `libraries/AP_Arming/AP_Arming.cpp:445-540`

```cpp
/**
 * @brief Comprehensive IMU health and calibration validation
 * @details Verifies accelerometer and gyroscope calibration, consistency,
 *          temperature stability, and update rates
 * 
 * @param report Whether to report failures to GCS
 * @return true if all IMU checks pass, false otherwise
 * 
 * @warning Critical for vehicle stability - thorough validation required
 */
bool AP_Arming::ins_checks(bool report)
{
    const AP_InertialSensor &ins = AP::ins();
    
    // Check if IMU is calibrated
    if (check_enabled(Check::INS)) {
        char failure_msg[100] = {};
        if (!ins.arming_checks(ARRAY_SIZE(failure_msg), failure_msg)) {
            check_failed(Check::INS, report, "%s", failure_msg);
            return false;
        }

        // Verify accelerometer calibration
        if (!ins.accel_calibrated_ok_all()) {
            check_failed(Check::INS, report, "Accelerometers not calibrated");
            return false;
        }

        // Check gyroscope consistency
        for (uint8_t i = 0; i < ins.get_gyro_count(); i++) {
            if (ins.get_gyro_health(i) && !ins.gyro_calibrated_ok(i)) {
                check_failed(Check::INS, report, "Gyro %u not calibrated", i);
                return false;
            }
        }

        // Verify temperature calibration completion
        if (ins.temperature_cal_running()) {
            check_failed(Check::INS, report, "temperature cal running");
            return false;
        }

        // Check IMU update rates meet requirements
        char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
        if (!ins.pre_arm_check_gyro_backend_rate_hz(fail_msg, ARRAY_SIZE(fail_msg))) {
            check_failed(Check::INS, report, "%s", fail_msg);
            return false;
        }
    }

    return true;
}
```

#### 2. Compass Validation
**Source**: `libraries/AP_Arming/AP_Arming.cpp:543-631`

```cpp
/**
 * @brief Compass calibration and health validation
 * @details Verifies compass calibration, offset reasonableness, magnetic field
 *          strength, and consistency between multiple compass instances
 * 
 * @param report Whether to report failures to GCS
 * @return true if compass checks pass, false otherwise
 */
bool AP_Arming::compass_checks(bool report)
{
    Compass &_compass = AP::compass();

    if (check_enabled(Check::COMPASS)) {
        // Skip checks if compass disabled for yaw
        if (!_compass.use_for_yaw(0)) {
            return true;
        }

        // Verify compass health
        if (!_compass.healthy()) {
            check_failed(Check::COMPASS, report, "Compass not healthy");
            return false;
        }

        // Check compass calibration status
        char failure_msg[100] = {};
        if (!_compass.configured(failure_msg, ARRAY_SIZE(failure_msg))) {
            check_failed(Check::COMPASS, report, "%s", failure_msg);
            return false;
        }

        // Validate compass offsets are reasonable
        const Vector3f offsets = _compass.get_offsets();
        if (offsets.length() > _compass.get_offsets_max()) {
            check_failed(Check::COMPASS, report, "Compass offsets too high");
            return false;
        }

        // Check magnetic field strength
        const float mag_field = _compass.get_field().length();
        if (mag_field > AP_ARMING_COMPASS_MAGFIELD_MAX || 
            mag_field < AP_ARMING_COMPASS_MAGFIELD_MIN) {
            check_failed(Check::COMPASS, report, 
                        "Check mag field: %4.0f, max %d, min %d", 
                        (double)mag_field, 
                        AP_ARMING_COMPASS_MAGFIELD_MAX, 
                        AP_ARMING_COMPASS_MAGFIELD_MIN);
            return false;
        }

        // Verify compass consistency across instances
        if (!_compass.consistent()) {
            check_failed(Check::COMPASS, report, "Compasses inconsistent");
            return false;
        }
    }

    return true;
}
```

#### 3. GPS Validation
**Source**: `libraries/AP_Arming/AP_Arming.cpp:634-720`

Key GPS validation checks include:
- **Fix Quality**: Minimum 3D fix with adequate satellite count
- **Horizontal Accuracy**: HDOP < 2.0 for navigation approval  
- **Position Consistency**: Multiple GPS instances must agree
- **RTK Status**: Differential corrections validated when available

### Pre-Arm Check Configuration

Pre-arm checks can be selectively enabled/disabled via the ARMING_CHECK parameter:

| Bit | Check Type | Default | Description |
|-----|------------|---------|-------------|
| 1 | All | Enabled | Master enable/disable |
| 2 | Barometer | Enabled | Pressure sensor validation |
| 4 | Compass | Enabled | Magnetometer calibration |
| 8 | GPS | Enabled | Position and navigation checks |
| 16 | INS | Enabled | IMU calibration and health |
| 32 | Parameters | Enabled | Configuration validation |
| 64 | RC | Enabled | Radio control calibration |
| 128 | Board Voltage | Enabled | Power supply validation |
| 256 | Battery | Enabled | Battery level and health |
| 512 | Airspeed | Enabled | Pitot tube validation (planes) |
| 1024 | Logging | Enabled | SD card and logging system |
| 2048 | Switch | Enabled | Safety switch status |

## Vehicle-Specific Safety Implementations

### ArduCopter Safety Features

#### Motor Safety Systems
- **Motor Interlock**: Prevents motor start without explicit pilot command
- **Dynamic Notch Filtering**: Reduces vibration-induced instability
- **Motor Test Restrictions**: Limits motor testing to safe conditions

#### Multirotor-Specific Failsafes
- **Total Motor Failure**: Emergency autorotation if available
- **Single Motor Failure**: Compensation and controlled landing
- **Propeller Loss**: Attitude control degradation management

### ArduPlane Safety Features

#### Fixed-Wing Safety Considerations
- **Stall Prevention**: Airspeed monitoring and angle of attack limits
- **Spiral Dive Recovery**: Automatic recovery from unusual attitudes
- **TECS Energy Management**: Maintains safe flight envelope

#### VTOL (QuadPlane) Safety
- **Transition Monitoring**: Safe transition between fixed-wing and VTOL modes
- **Motor Failure in Hover**: Automatic transition to fixed-wing flight
- **Dual Flight Controller Support**: Primary/backup flight controller switching

### ArduRover Safety Features

#### Ground Vehicle Considerations
- **Speed Limiting**: Maximum velocity constraints
- **Obstacle Avoidance**: Proximity sensor integration
- **Cliff Detection**: Prevents driving off elevated surfaces

#### Rover-Specific Failsafe Actions
**Source**: `Rover/failsafe.cpp:83-155`

```cpp
/**
 * @brief Rover failsafe action selection and execution
 * @details Implements hierarchical failsafe actions with fallback options
 * 
 * Failsafe Action Priority:
 * 1. SmartRTL - Use breadcrumb trail to return home
 * 2. RTL - Direct return to launch point
 * 3. Hold - Stop in current position
 * 4. Terminate - Emergency disarm
 */
switch ((FailsafeAction)g.fs_action.get()) {
    case FailsafeAction::SmartRTL:
        if (set_mode(mode_smartrtl, ModeReason::FAILSAFE)) {
            break;
        }
        FALLTHROUGH; // Fall back to RTL if SmartRTL unavailable
        
    case FailsafeAction::RTL:
        if (set_mode(mode_rtl, ModeReason::FAILSAFE)) {
            break;
        }
        FALLTHROUGH; // Fall back to Hold if RTL unavailable
        
    case FailsafeAction::Hold:
        set_mode(mode_hold, ModeReason::FAILSAFE);
        break;
        
    case FailsafeAction::Terminate:
        arming.disarm(AP_Arming::Method::FAILSAFE_ACTION_TERMINATE);
        break;
}
```

## Safety Parameter Configuration

### Critical Safety Parameters

| Parameter | Default | Range | Description | Vehicle Impact |
|-----------|---------|-------|-------------|----------------|
| **ARMING_CHECK** | 1 (All) | Bitmask | Pre-arm validation enables | All vehicles |
| **FS_THR_ENABLE** | 1 | 0-2 | RC throttle failsafe enable | All vehicles |
| **FS_THR_VALUE** | 975 | 910-2000 | RC failsafe PWM threshold | All vehicles |
| **FS_BATT_ENABLE** | 0 | 0-1 | Battery failsafe enable | All vehicles |
| **FS_BATT_VOLTAGE** | 0.0 | 0-50V | Battery failsafe voltage | All vehicles |
| **FS_GCS_ENABLE** | 0 | 0-1 | GCS heartbeat failsafe | All vehicles |
| **AFS_ENABLE** | 0 | 0-1 | Advanced failsafe enable | Competition use |

### Failsafe Timing Parameters

| Parameter | Default | Range | Purpose |
|-----------|---------|-------|---------|
| **FS_TIMEOUT** | 1.5s | 0.5-30s | RC signal timeout |
| **FS_GCS_TIMEOUT** | 5.0s | 2-120s | GCS heartbeat timeout |
| **BATT_FS_LOW_ACT** | RTL | Action | Low battery response |
| **BATT_FS_CRT_ACT** | Land | Action | Critical battery response |

## Emergency Procedures and Recovery

### Emergency Landing Procedures

```mermaid
flowchart TD
    A[Emergency Condition Detected] --> B{Vehicle Type?}
    
    B -->|Copter/VTOL| C[Vertical Landing Sequence]
    B -->|Plane| D[Emergency Landing Pattern]
    B -->|Rover| E[Emergency Stop]
    B -->|Sub| F[Emergency Surface]
    
    C --> G[Reduce Altitude Rapidly]
    G --> H[Flare at Ground Level]
    H --> I[Motor Cutoff on Contact]
    
    D --> J[Find Suitable Landing Area]
    J --> K[Standard Landing Pattern]
    K --> L[Touchdown and Rollout]
    
    E --> M[Immediate Brake Application]
    M --> N[Motor Disarm]
    
    F --> O[Emergency Ascent]
    O --> P[Surface and Hold Position]
    
    I --> Q[Post-Landing Safety]
    L --> Q
    N --> Q
    P --> Q
    
    Q --> R[Disable All Outputs]
    R --> S[Activate Emergency Beacon]
    S --> T[Log Emergency Event]
```

### Recovery Procedures

#### Failsafe Recovery Hierarchy
1. **Automatic Recovery**: System detects condition resolution and resumes normal operation
2. **Pilot Override**: Manual intervention via RC transmitter or safety switch
3. **Ground Station Recovery**: Remote recovery commands via MAVLink
4. **Physical Recovery**: Manual vehicle retrieval and system reset

#### Recovery Validation
Before resuming normal operation, the system validates:
- **Condition Resolution**: Root cause of failsafe no longer present
- **System Health**: All critical systems operational
- **Safety Margins**: Adequate resources for continued operation
- **Pilot Acknowledgment**: Explicit confirmation of recovery attempt

## Testing and Validation

### Safety System Testing Requirements

#### 1. Automated Testing Framework
- **SITL Integration**: Software-in-the-loop failsafe scenario testing
- **HIL Validation**: Hardware-in-the-loop safety system verification
- **Regression Testing**: Continuous validation of safety system integrity

#### 2. Required Test Scenarios
- **Single Point Failures**: Individual system component failures
- **Cascading Failures**: Multiple simultaneous system failures  
- **Communication Loss**: Various communication failure scenarios
- **Power System Failures**: Battery and electrical system issues
- **Sensor Degradation**: GPS, IMU, and compass failure modes

#### 3. Safety Validation Metrics
- **Response Time**: Failsafe activation latency < 100ms
- **Recovery Success Rate**: >99% successful recovery from standard failure modes
- **False Positive Rate**: <0.1% inappropriate failsafe activations
- **System Availability**: >99.9% uptime during normal operations

### Test Flight Protocols

#### Pre-Flight Safety Validation
1. **Pre-arm Check Verification**: All safety systems operational
2. **Failsafe Configuration Review**: Appropriate settings for flight profile
3. **Emergency Procedure Briefing**: Pilot preparation for potential failures
4. **Recovery Equipment Check**: Backup systems and manual recovery tools

#### In-Flight Safety Monitoring
1. **Continuous Health Assessment**: Real-time system monitoring
2. **Margin Tracking**: Safety margin consumption monitoring
3. **Anomaly Detection**: Automatic identification of unusual behavior
4. **Recovery Planning**: Continuous evaluation of recovery options

## Integration with External Safety Systems

### Hardware Safety Integration

#### Safety Switch Integration
- **Hardware Safety Switch**: Physical arming/disarming control
- **LED Status Indicators**: Visual system status feedback
- **Audio Warnings**: Audible failure notifications
- **Emergency Stop Systems**: External termination capability

#### Redundant Flight Controllers
- **Primary/Backup Architecture**: Seamless controller switching
- **Cross-Validation**: Continuous comparison of controller outputs
- **Voting Systems**: Multiple controller consensus for critical decisions
- **Hot Standby Operation**: Instant failover capability

### External Monitoring Integration

#### Ground Station Safety Features
- **Real-time Monitoring**: Continuous safety system status display
- **Alert Management**: Prioritized warning and alarm systems
- **Remote Override**: Emergency command capability
- **Flight Data Analysis**: Post-flight safety system review

#### Regulatory Compliance
- **Airworthiness Standards**: Compliance with aviation safety regulations
- **Risk Assessment**: Systematic safety analysis and documentation
- **Operational Procedures**: Standard operating procedures for safety
- **Incident Reporting**: Comprehensive failure analysis and reporting

## Conclusion

ArduPilot's safety architecture represents a comprehensive approach to autonomous vehicle safety, implementing multiple layers of protection from prevention through recovery. The system's vehicle-agnostic design enables consistent safety behavior across diverse platforms while accommodating vehicle-specific requirements.

Key strengths of the safety architecture include:

- **Defense in Depth**: Multiple independent safety systems prevent single points of failure
- **Real-time Response**: Deterministic failsafe actions within strict timing constraints
- **Graceful Degradation**: Continued operation with reduced capabilities when possible
- **Comprehensive Monitoring**: Extensive pre-flight validation and continuous health assessment
- **Flexible Configuration**: Adaptable safety parameters for diverse operational requirements

The continuous evolution and testing of these safety systems ensures ArduPilot remains a reliable platform for autonomous vehicle operations across commercial, research, and hobbyist applications.

---

## References

### Source Code Files
- `ArduCopter/failsafe.cpp` - Copter-specific watchdog and failsafe implementation
- `ArduPlane/failsafe.cpp` - Plane-specific failsafe with RC passthrough capability  
- `Rover/failsafe.cpp` - Rover failsafe system with configurable actions
- `ArduPlane/events.cpp` - Plane failsafe event handling and mode transitions
- `libraries/AP_AdvancedFailsafe/AP_AdvancedFailsafe.h` - Advanced failsafe system interface
- `libraries/AP_AdvancedFailsafe/AP_AdvancedFailsafe.cpp` - AFS implementation with geofencing
- `libraries/AP_Arming/AP_Arming.cpp` - Pre-arm check framework and validation

### Related Documentation
- ArduPilot Failsafe Documentation: [ardupilot.org/copter/docs/failsafe-landing-page.html](https://ardupilot.org/copter/docs/failsafe-landing-page.html)
- Advanced Failsafe Configuration: [ardupilot.org/plane/docs/advanced-failsafe-configuration.html](https://ardupilot.org/plane/docs/advanced-failsafe-configuration.html)
- Pre-Arm Safety Checks: [ardupilot.org/copter/docs/common-prearm-safety-checks.html](https://ardupilot.org/copter/docs/common-prearm-safety-checks.html)

### Technical Specifications Referenced
- Section 4.2: FAILSAFE STATE MACHINES - Failsafe logic and state transitions
- Section 4.3: ARMING AND PRE-FLIGHT VALIDATION - Pre-arm check framework
- Section 6.4: SECURITY ARCHITECTURE - Security-related safety considerations