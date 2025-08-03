# ArduSub Safety Systems API Reference

## Overview

The ArduSub safety systems provide comprehensive protection mechanisms specifically designed for underwater vehicle operations. These systems implement multiple layers of protection including pre-flight validation, real-time monitoring, failsafe responses, and emergency recovery procedures.

**Key Safety Components:**
- **AP_Arming_Sub**: Underwater-specific pre-arm validation and motor control
- **Failsafe Systems**: Multi-layer protection against system failures
- **Emergency Procedures**: Automated recovery and surface protocols
- **Environmental Monitoring**: Pressure, temperature, and leak detection

## Table of Contents

1. [AP_Arming_Sub Class](#ap_arming_sub-class)
2. [Failsafe System Architecture](#failsafe-system-architecture)
3. [Safety Check Methods](#safety-check-methods)
4. [Emergency Response Procedures](#emergency-response-procedures)
5. [Underwater-Specific Safety Features](#underwater-specific-safety-features)
6. [State Machine Diagrams](#state-machine-diagrams)

---

## AP_Arming_Sub Class

### Class Overview

```cpp
/**
 * @brief Underwater vehicle-specific arming and safety system
 * 
 * @details The AP_Arming_Sub class extends the base AP_Arming functionality
 *          with underwater-specific safety checks and arming procedures.
 *          This class implements critical safety interlocks required for
 *          safe underwater vehicle operation.
 * 
 * @note This class inherits all base arming functionality and adds
 *       submarine-specific safety validations
 * 
 * @warning All safety checks must pass before vehicle arming is permitted
 */
class AP_Arming_Sub : public AP_Arming
```

### Public Methods

#### rc_calibration_checks()

```cpp
/**
 * @brief Validates RC channel calibration for underwater operations
 * 
 * @details Performs comprehensive validation of critical RC channels including
 *          roll, pitch, throttle, and yaw inputs. Ensures proper calibration
 *          ranges and center positions for safe underwater maneuvering.
 * 
 * @param[in] display_failure Whether to display failure messages to GCS
 * 
 * @return true if all RC channels are properly calibrated
 * @return false if calibration validation fails
 * 
 * @note Validates channels: roll, pitch, throttle, yaw (minimum required)
 * @warning Improper RC calibration can lead to loss of vehicle control
 * 
 * @see rc_checks_copter_sub() for detailed validation logic
 */
bool rc_calibration_checks(bool display_failure) override;
```

#### pre_arm_checks()

```cpp
/**
 * @brief Comprehensive pre-arm safety validation for underwater vehicles
 * 
 * @details Executes all required safety checks before allowing vehicle arming.
 *          Includes mandatory disarm function validation and all base class
 *          safety checks. This method is the primary safety gateway.
 * 
 * @param[in] display_failure Whether to display detailed failure messages
 * 
 * @return true if all pre-arm checks pass successfully
 * @return false if any safety check fails
 * 
 * @warning Vehicle cannot be armed if this method returns false
 * @warning Disarm function must be configured before arming is permitted
 * 
 * @note Executes checks in order:
 *       1. Verify vehicle not already armed
 *       2. Validate disarm function availability
 *       3. Execute all base class safety checks
 */
bool pre_arm_checks(bool display_failure) override;
```

#### has_disarm_function()

```cpp
/**
 * @brief Validates availability of emergency disarm capability
 * 
 * @details Checks for configured disarm functionality through joystick buttons
 *          or RC auxiliary functions. Critical safety requirement ensuring
 *          operator can immediately disarm motors in emergency situations.
 * 
 * @return true if disarm function is properly configured
 * @return false if no disarm capability found
 * 
 * @warning Vehicle cannot be armed without configured disarm function
 * @warning Essential for emergency motor cutoff capability
 * 
 * @note Checks for:
 *       - JSButton::k_arm_toggle function
 *       - JSButton::k_disarm function  
 *       - JSButton::k_shift + disarm combinations
 *       - RC_Channel::AUX_FUNC::MOTOR_ESTOP
 *       - RC_Channel::AUX_FUNC::DISARM
 *       - RC_Channel::AUX_FUNC::ARMDISARM
 *       - RC_Channel::AUX_FUNC::ARM_EMERGENCY_STOP
 */
bool has_disarm_function() const;
```

#### arm()

```cpp
/**
 * @brief Executes vehicle arming sequence with underwater-specific procedures
 * 
 * @details Performs complete vehicle arming including throttle position
 *          validation, system initialization, and motor enablement.
 *          Implements underwater-specific safety checks and initialization.
 * 
 * @param[in] method Arming method (joystick, RC, GCS, etc.)
 * @param[in] do_arming_checks Whether to execute full safety check suite
 * 
 * @return true if arming sequence completes successfully
 * @return false if arming fails at any stage
 * 
 * @warning Arming enables motor output - ensure safe operating conditions
 * @warning Throttle must be centered if thr_arming_position = WITHIN_THR_TRIM
 * 
 * @note Arming sequence:
 *       1. Validate throttle position (if configured)
 *       2. Execute base arming checks
 *       3. Enable logging system
 *       4. Initialize navigation references
 *       5. Enable motor output
 *       6. Activate failsafe monitoring
 */
bool arm(AP_Arming::Method method, bool do_arming_checks=true) override;
```

#### disarm()

```cpp
/**
 * @brief Executes vehicle disarming sequence with state cleanup
 * 
 * @details Safely disarms the vehicle including motor shutdown, state reset,
 *          and sensor calibration data preservation. Ensures clean system
 *          state for next arming cycle.
 * 
 * @param[in] method Disarming method triggering the action
 * @param[in] do_disarm_checks Whether to execute disarm validation checks
 * 
 * @return true if disarming completes successfully
 * @return false if already disarmed or disarm validation fails
 * 
 * @note Disarming sequence:
 *       1. Verify vehicle is currently armed
 *       2. Execute base disarming procedures
 *       3. Save compass calibration data from EKF
 *       4. Disable motor output
 *       5. Reset mission state
 *       6. Clear input holds
 *       7. Update logging system
 */
bool disarm(const AP_Arming::Method method, bool do_disarm_checks=true) override;
```

#### ins_checks()

```cpp
/**
 * @brief Validates Inertial Navigation System for underwater operations
 * 
 * @details Performs comprehensive IMU and AHRS validation including
 *          underwater-specific attitude reference system checks.
 *          Critical for stable underwater navigation and control.
 * 
 * @param[in] display_failure Whether to display detailed error messages
 * 
 * @return true if INS system passes all validation checks
 * @return false if INS validation fails
 * 
 * @warning INS failure prevents vehicle arming for safety
 * @warning AHRS pre-arm check is mandatory for attitude control
 * 
 * @note Validation includes:
 *       - Base class INS checks (IMU health, calibration)
 *       - AHRS pre-arm validation
 *       - Attitude reference system stability
 */
bool ins_checks(bool display_failure) override;
```

---

## Failsafe System Architecture

The ArduSub failsafe system implements multiple independent monitoring systems that continuously assess vehicle health and automatically respond to dangerous conditions.

### Failsafe Categories

| Category | Primary Function | Response Time | Recovery Method |
|----------|------------------|---------------|------------------|
| **Critical Systems** | Motor control, navigation | <100ms | Immediate action |
| **Environmental** | Pressure, temperature, leaks | 2-30s | Surface/disarm |
| **Communication** | GCS, pilot input, radio | 1-5s | Mode change/disarm |
| **Navigation** | EKF, GPS, sensors | 2s | Fallback navigation |

### Failsafe State Machine

```mermaid
stateDiagram-v2
    [*] --> Normal: System Healthy
    
    Normal --> Warning: Non-Critical Issue
    Normal --> Critical: Safety Threat
    Normal --> Emergency: Immediate Danger
    
    Warning --> Normal: Issue Resolved
    Warning --> Critical: Condition Worsens
    
    Critical --> Emergency: Multiple Failures
    Critical --> Recovery: Automatic Response
    Critical --> Normal: Manual Recovery
    
    Emergency --> Surface: Emergency Surface
    Emergency --> Disarm: Motor Cutoff
    
    Recovery --> Normal: Recovery Successful
    Recovery --> Emergency: Recovery Failed
    
    Surface --> [*]: Surface Complete
    Disarm --> [*]: Vehicle Disarmed
    
    note right of Emergency
        Emergency conditions:
        - Water ingress detected
        - Critical system failure
        - Loss of depth control
        - Internal overpressure
    end note
```

---

## Safety Check Methods

### Mainloop Failsafe

```cpp
/**
 * @brief Monitors main control loop execution for lockup detection
 * 
 * @details Critical safety system that detects when the main control loop
 *          stops executing, indicating system lockup or critical failure.
 *          Automatically reduces motor output and eventually disarms.
 * 
 * @warning Executes from 1kHz timer interrupt - must be lightweight
 * @warning 2-second lockup triggers motor output reduction
 * @warning Continued lockup results in automatic disarmament
 * 
 * @note Detection criteria:
 *       - Scheduler tick counter not advancing
 *       - >2 seconds since last main loop execution
 *       - Automatic motor output minimization
 *       - Periodic disarm attempts every 1 second
 */
void mainloop_failsafe_check();
```

### Sensor Health Monitoring

```cpp
/**
 * @brief Validates critical sensor availability and health
 * 
 * @details Monitors depth sensor availability which is critical for
 *          underwater altitude control. Automatically transitions to
 *          manual mode if depth sensor fails during auto modes.
 * 
 * @warning Depth sensor failure in auto modes forces manual control
 * @warning Bad depth sensor triggers immediate mode change
 * 
 * @note Response sequence:
 *       1. Check ap.depth_sensor_present flag
 *       2. Validate sensor_health.depth status
 *       3. Force mode change if in altitude-dependent modes
 *       4. Log error condition and notify operator
 */
void failsafe_sensors_check();
```

### Environmental Safety Systems

#### Internal Pressure Monitoring

```cpp
/**
 * @brief Monitors internal enclosure pressure for leak detection
 * 
 * @details Continuously monitors barometric pressure inside sealed enclosure
 *          to detect water ingress or seal failure. Critical for electronics
 *          protection in underwater operations.
 * 
 * @warning Pressure above FS_PRESS_MAX indicates potential flooding
 * @warning 2-second sustained high pressure triggers failsafe
 * 
 * @param[in] g.failsafe_pressure Configuration enable/disable
 * @param[in] g.failsafe_pressure_max Maximum allowable pressure threshold
 * 
 * @note Monitoring algorithm:
 *       - Compare barometer.get_pressure(0) to threshold
 *       - 2-second persistence requirement
 *       - Warning messages every 30 seconds
 *       - No automatic action - informational only
 */
void failsafe_internal_pressure_check();
```

#### Temperature Monitoring

```cpp
/**
 * @brief Monitors internal electronics temperature
 * 
 * @details Tracks internal temperature to prevent electronics overheating
 *          and detect thermal runaway conditions. Essential for sealed
 *          underwater enclosures with limited cooling.
 * 
 * @warning Temperature above FS_TEMP_MAX indicates overheating risk
 * @warning 2-second sustained high temperature triggers failsafe
 * 
 * @param[in] g.failsafe_temperature Configuration enable/disable  
 * @param[in] g.failsafe_temperature_max Maximum temperature threshold
 * 
 * @note Monitoring uses barometer temperature sensor
 *       - 2-second persistence requirement for thermal mass
 *       - Warning messages every 30 seconds
 *       - Operator notification only - no automatic action
 */
void failsafe_internal_temperature_check();
```

#### Leak Detection System

```cpp
/**
 * @brief Critical water ingress detection and response
 * 
 * @details Monitors leak detection sensors and executes emergency response
 *          when water ingress is detected. Most critical safety system
 *          for underwater vehicle operations.
 * 
 * @warning Water ingress requires immediate emergency surface action
 * @warning Leak detection bypasses all other operational considerations
 * 
 * @param[in] leak_detector.get_status() Leak sensor input
 * @param[in] g.failsafe_leak Configured response action
 * 
 * @note Response actions:
 *       - FS_LEAK_DISABLED: Monitoring disabled
 *       - FS_LEAK_SURFACE: Emergency surface mode
 *       - Warning messages every 20 seconds
 *       - AP_Notify::flags.leak_detected for user notification
 */
void failsafe_leak_check();
```

### Communication Failsafes

#### Pilot Input Monitoring

```cpp
/**
 * @brief Monitors pilot control input availability
 * 
 * @details Tracks joystick/pilot input to detect loss of manual control
 *          capability. Critical for ensuring operator can override
 *          autonomous operations in emergency situations.
 * 
 * @warning Loss of pilot input indicates potential control system failure
 * @warning Configurable timeout period with automatic neutral controls
 * 
 * @param[in] g.failsafe_pilot_input Enable/disable/action configuration
 * @param[in] g.failsafe_pilot_input_timeout Timeout period in seconds
 * 
 * @note Failsafe actions:
 *       - FS_PILOT_INPUT_DISABLED: No monitoring
 *       - FS_PILOT_INPUT_DISARM: Automatic disarmament
 *       - Set neutral controls on timeout
 *       - Monitor failsafe.last_pilot_input_ms timestamp
 */
void failsafe_pilot_input_check();
```

#### GCS Communication Monitoring

```cpp
/**
 * @brief Ground Control Station heartbeat monitoring
 * 
 * @details Monitors MAVLink heartbeat from ground control station to
 *          detect communication loss. Provides configurable responses
 *          from warnings to automatic emergency actions.
 * 
 * @warning GCS loss may indicate communication system failure
 * @warning Configurable responses from hold to surface to disarm
 * 
 * @param[in] g.failsafe_gcs Configuration setting
 * @param[in] g.failsafe_gcs_timeout Timeout period in seconds
 * 
 * @note Response actions:
 *       - FS_GCS_DISABLED: No monitoring
 *       - FS_GCS_DISARM: Immediate disarmament  
 *       - FS_GCS_HOLD: Switch to altitude hold mode
 *       - FS_GCS_SURFACE: Emergency surface mode
 *       - Warning messages every 30 seconds
 */
void failsafe_gcs_check();
```

### Navigation Safety Systems

#### EKF Health Monitoring

```cpp
/**
 * @brief Extended Kalman Filter health monitoring
 * 
 * @details Continuously monitors EKF variance levels to detect navigation
 *          filter divergence. Critical for maintaining accurate position
 *          and velocity estimates for autonomous operations.
 * 
 * @warning High EKF variance indicates navigation uncertainty
 * @warning Persistent EKF errors can trigger automatic disarmament
 * 
 * @param[in] g.fs_ekf_action Configured response action
 * @param[in] g.fs_ekf_thresh Variance threshold for failure detection
 * 
 * @note Monitoring parameters:
 *       - Velocity variance from ahrs.get_variances()
 *       - Position variance validation
 *       - Compass variance assessment  
 *       - 2-second persistence requirement
 *       - FS_EKF_ACTION_DISARM for critical failures
 */
void failsafe_ekf_check();
```

#### Crash Detection System

```cpp
/**
 * @brief Vehicle attitude error monitoring for crash detection
 * 
 * @details Monitors attitude control error to detect vehicle crashes or
 *          loss of control. Prevents continued motor operation during
 *          uncontrolled flight conditions.
 * 
 * @warning Angle error >30° for >2 seconds indicates crash condition
 * @warning Only active in attitude-stabilized flight modes
 * 
 * @param[in] g.fs_crash_check Enable/disable/action configuration
 * 
 * @note Detection criteria:
 *       - CRASH_CHECK_ANGLE_DEVIATION_DEG = 30.0°
 *       - CRASH_CHECK_TRIGGER_MS = 2000ms persistence
 *       - Excluded modes: ACRO, MANUAL
 *       - FS_CRASH_DISARM triggers automatic disarmament
 */
void failsafe_crash_check();
```

---

## Emergency Response Procedures

### Battery Failsafe Handler

```cpp
/**
 * @brief Battery voltage/capacity emergency response
 * 
 * @details Handles critical battery conditions with configurable emergency
 *          actions. Prevents battery over-discharge that could result in
 *          permanent damage or loss of vehicle.
 * 
 * @param[in] type_str Battery type identifier string
 * @param[in] action Configured failsafe action to execute
 * 
 * @warning Critical battery conditions require immediate action
 * @warning Surface action provides maximum recovery time
 * 
 * @note Available actions:
 *       - Failsafe_Action_Surface: Emergency surface mode
 *       - Failsafe_Action_Disarm: Immediate motor cutoff
 *       - Failsafe_Action_Warn: Warning messages only
 *       - Failsafe_Action_None: No automatic action
 */
void handle_battery_failsafe(const char* type_str, const int8_t action);
```

### Terrain Failsafe System

```cpp
/**
 * @brief Terrain following safety monitoring
 * 
 * @details Monitors terrain data availability for missions using
 *          ALT_ABOVE_TERRAIN frame. Prevents collision with seafloor
 *          when terrain data is unavailable.
 * 
 * @warning Missing terrain data in AUTO/GUIDED modes triggers failsafe
 * @warning 5-second timeout for terrain data recovery attempts
 * 
 * @note Failsafe sequence:
 *       1. Monitor terrain data status via failsafe_terrain_set_status()
 *       2. Track failure duration (first to last failure)
 *       3. Trigger after FS_TERRAIN_TIMEOUT_MS in valid modes
 *       4. Attempt recovery via auto_terrain_recover_start()
 *       5. Execute failsafe action if recovery fails
 */
void failsafe_terrain_check();
void failsafe_terrain_on_event();
void failsafe_terrain_act();
```

---

## Underwater-Specific Safety Features

### Depth Control Safety

ArduSub implements specialized depth control safety mechanisms unique to underwater operations:

#### Depth Sensor Validation
- **Mandatory depth sensor**: Required for any altitude-dependent flight modes
- **Sensor health monitoring**: Continuous validation of depth measurement accuracy
- **Automatic mode fallback**: Forces manual mode if depth sensor fails during auto operations

#### Pressure Differential Monitoring
- **Internal pressure tracking**: Monitors sealed enclosure pressure for leak detection
- **Threshold-based alerting**: Configurable pressure limits with warning generation
- **No automatic action**: Informational system requiring operator assessment

### Leak Detection Integration

```mermaid
flowchart TD
    A[Leak Sensor Input] --> B{Water Detected?}
    B -->|No| C[Continue Normal Operation]
    B -->|Yes| D[Set AP_Notify::flags.leak_detected]
    
    D --> E{Failsafe Enabled?}
    E -->|No| F[Warning Only]
    E -->|Yes| G{Vehicle Armed?}
    
    G -->|No| F
    G -->|Yes| H[Emergency Surface Mode]
    
    F --> I[GCS Warning Message]
    H --> J[Execute SURFACE Mode]
    
    I --> K[Continue Monitoring]
    J --> L[Maximum Ascent Rate]
    
    L --> M[Surface Breach]
    M --> N[Maintain Position]
    
    style H fill:#ff9999
    style J fill:#ff9999
    style L fill:#ff9999
```

### Surface Emergency Procedures

The SURFACE mode provides emergency ascent capability with the following characteristics:

- **Maximum ascent rate**: Configured for rapid but safe emergency surfacing
- **Override priority**: Takes precedence over other navigation commands
- **Leak response**: Primary response to water ingress detection
- **Battery failsafe**: Alternative to disarmament for extended recovery time

### Environmental Monitoring Suite

#### Temperature Management
```cpp
/**
 * @brief Internal electronics thermal monitoring
 * 
 * @details Underwater vehicles in sealed enclosures face unique thermal
 *          challenges with limited convective cooling. Continuous temperature
 *          monitoring prevents component damage and system instability.
 * 
 * @warning Sealed enclosures trap heat from electronics
 * @warning Limited underwater cooling options require thermal management
 * 
 * @note Thermal considerations:
 *       - No air circulation in sealed enclosures
 *       - Water thermal conductivity through hull
 *       - Power electronics heat generation
 *       - Battery thermal characteristics
 */
```

#### Pressure Envelope Management
```cpp
/**
 * @brief Operational pressure limit enforcement
 * 
 * @details Monitors operational depth limits and structural pressure
 *          constraints. Critical for preventing catastrophic hull failure
 *          or component damage from excessive depth.
 * 
 * @warning Exceeding design depth can cause catastrophic failure
 * @warning Pressure monitoring provides early warning system
 * 
 * @note Pressure considerations:
 *       - Hull design pressure limits
 *       - Component pressure ratings  
 *       - Seal integrity monitoring
 *       - Emergency surface capability
 */
```

---

## State Machine Diagrams

### Arming State Machine

```mermaid
stateDiagram-v2
    [*] --> Disarmed: Power On
    
    Disarmed --> PreArmChecks: Arm Request
    PreArmChecks --> Disarmed: Check Failed
    PreArmChecks --> ThrottleCheck: Checks Passed
    
    ThrottleCheck --> Disarmed: Throttle Not Centered
    ThrottleCheck --> ArmingSequence: Throttle OK
    
    ArmingSequence --> Armed: Arming Complete
    ArmingSequence --> Disarmed: Arming Failed
    
    Armed --> Disarmed: Disarm Request
    Armed --> Disarmed: Failsafe Triggered
    Armed --> Disarmed: Emergency Stop
    
    note right of PreArmChecks
        Checks performed:
        - Disarm function available
        - INS/AHRS health
        - RC calibration
        - Sensor validation
        - EKF origin set
    end note
    
    note right of ArmingSequence
        Arming steps:
        - Enable logging
        - Set home position
        - Enable motors
        - Start failsafe monitoring
    end note
```

### Leak Detection Response

```mermaid
stateDiagram-v2
    [*] --> Monitoring: System Active
    
    Monitoring --> LeakDetected: Water Ingress
    Monitoring --> Monitoring: No Leak
    
    LeakDetected --> CheckConfig: Evaluate Response
    
    CheckConfig --> WarningOnly: FS_LEAK_DISABLED
    CheckConfig --> EmergencySurface: FS_LEAK_SURFACE
    
    WarningOnly --> Monitoring: Continue Operation
    
    EmergencySurface --> SurfaceMode: Armed Vehicle
    EmergencySurface --> WarningOnly: Disarmed Vehicle
    
    SurfaceMode --> Surfacing: Maximum Ascent
    Surfacing --> Surfaced: Breach Surface
    
    Surfaced --> PositionHold: Maintain Surface
    PositionHold --> [*]: Manual Recovery
    
    note right of EmergencySurface
        Highest priority failsafe
        - Overrides all other modes
        - Maximum ascent rate
        - Continuous warning messages
    end note
```

### Multi-Level Failsafe Priority

```mermaid
flowchart TD
    A[System Monitoring] --> B{Failure Detected}
    B -->|No| A
    B -->|Yes| C{Failure Type}
    
    C -->|Critical| D[Level 1: Immediate]
    C -->|Major| E[Level 2: Emergency]  
    C -->|Minor| F[Level 3: Warning]
    
    D --> G[Motor Cutoff/Surface]
    E --> H[Mode Change/RTL]
    F --> I[Operator Notification]
    
    G --> J[Emergency Logging]
    H --> K[Failsafe Recovery]
    I --> L[Continue Monitoring]
    
    J --> M[Await Manual Recovery]
    K --> N{Recovery Successful?}
    L --> A
    
    N -->|Yes| A
    N -->|No| G
    
    subgraph "Level 1 - Critical"
        O[Leak Detection]
        P[Main Loop Lockup]
        Q[Crash Detection]
    end
    
    subgraph "Level 2 - Emergency"
        R[Battery Critical]
        S[EKF Failure]
        T[Sensor Loss]
    end
    
    subgraph "Level 3 - Warning"
        U[High Temperature]
        V[High Pressure]
        W[Communication Loss]
    end
    
    D --> O
    D --> P
    D --> Q
    
    E --> R
    E --> S
    E --> T
    
    F --> U
    F --> V
    F --> W
```

---

## Safety Configuration Parameters

### Critical Safety Parameters

| Parameter | Description | Default | Range | Safety Impact |
|-----------|-------------|---------|-------|---------------|
| `FS_LEAK_ENABLE` | Leak detection failsafe | 1 | 0-1 | **CRITICAL** - Water ingress response |
| `FS_PRESS_ENABLE` | Pressure monitoring | 0 | 0-1 | High - Enclosure integrity |
| `FS_TEMP_ENABLE` | Temperature monitoring | 0 | 0-1 | Medium - Thermal protection |
| `FS_EKF_ACTION` | EKF failure response | 1 | 0-2 | **CRITICAL** - Navigation safety |
| `FS_CRASH_CHECK` | Crash detection | 1 | 0-1 | **CRITICAL** - Attitude monitoring |

### Failsafe Timeouts

| Parameter | Function | Default | Safety Consideration |
|-----------|----------|---------|---------------------|
| `FS_GCS_TIMEOUT` | GCS heartbeat timeout | 5.0s | Communication loss detection |
| `FS_PILOT_TIMEOUT` | Pilot input timeout | 5.0s | Manual control availability |
| `FS_EKF_THRESH` | EKF variance threshold | 0.8 | Navigation accuracy limit |

---

## Integration with Core Systems

This safety API integrates with several core ArduSub systems:

- **Navigation System**: EKF monitoring and terrain safety
- **Control System**: Attitude error detection and motor safety
- **Communication**: GCS and pilot input monitoring  
- **Sensor Framework**: Health monitoring and failover
- **Mission System**: Emergency mode transitions

For detailed information about these integrated systems, see [ArduSub Core API Documentation](core.md).

---

## Usage Examples

### Basic Safety System Initialization

```cpp
// Initialize AP_Arming_Sub instance
AP_Arming_Sub arming;

// Perform pre-arm checks
if (arming.pre_arm_checks(true)) {
    // Attempt vehicle arming
    if (arming.arm(AP_Arming::Method::MAVLINK)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle armed successfully");
    }
} else {
    gcs().send_text(MAV_SEVERITY_WARNING, "Pre-arm checks failed");
}
```

### Emergency Disarm Implementation

```cpp
// Emergency disarm with bypass of safety checks
bool emergency_disarm() {
    return arming.disarm(AP_Arming::Method::MAVLINK, false);
}
```

### Leak Detection Response

```cpp
// Custom leak response handler
void handle_leak_detection() {
    if (leak_detector.get_status()) {
        // Force emergency surface mode
        set_mode(Mode::Number::SURFACE, ModeReason::LEAK_FAILSAFE);
        
        // Send critical alert
        gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Water ingress detected");
        
        // Log emergency event
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_LEAK, 
                          LogErrorCode::FAILSAFE_OCCURRED);
    }
}
```

---

## Source References

- **Header File**: `ArduSub/AP_Arming_Sub.h` - Class definition and public interface
- **Implementation**: `ArduSub/AP_Arming_Sub.cpp` - Complete method implementations  
- **Failsafe Systems**: `ArduSub/failsafe.cpp` - All failsafe monitoring and response functions
- **Base Class**: `libraries/AP_Arming/AP_Arming.h` - Inherited safety framework

---

*This documentation was generated from ArduSub safety system source code. For the most current implementation details, refer to the source files listed above.*