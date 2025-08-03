# ArduRover Safety and Failsafe System API Documentation

## Overview

The ArduRover Safety and Failsafe System provides comprehensive protection mechanisms for autonomous ground vehicles, ensuring safe operation through multi-layer failure detection, pre-flight validation, emergency response procedures, and containment systems. This system is designed to achieve 99.9% uptime reliability while providing robust protection against hardware failures, communication loss, environmental hazards, and operational errors.

## Architecture

The safety system consists of four primary subsystems working together to provide comprehensive vehicle protection:

```mermaid
graph TB
    subgraph "ArduRover Safety Architecture"
        subgraph "Pre-Flight Safety"
            A1[AP_Arming_Rover<br/>Pre-arm Validation]
            A2[RC Calibration Checks]
            A3[GPS & Navigation Checks]
            A4[Motor & System Checks]
        end
        
        subgraph "Runtime Safety Monitoring"
            B1[Failsafe Manager<br/>Multi-condition Monitoring]
            B2[Crash Detection<br/>Physical Impact Detection]
            B3[EKF Health Monitor<br/>Navigation Integrity]
            B4[Battery Monitoring<br/>Power Management]
        end
        
        subgraph "Containment Systems"
            C1[Geofencing<br/>Boundary Protection]
            C2[Safe Return Modes<br/>RTL/SmartRTL]
            C3[Hold Position<br/>Emergency Stop]
            C4[Termination<br/>Last Resort Disarm]
        end
        
        subgraph "Emergency Response"
            D1[Mode Transitions<br/>Automatic Failsafe Modes]
            D2[RC Override<br/>Manual Recovery]
            D3[GCS Alerts<br/>Status Communication]
            D4[Event Logging<br/>Incident Recording]
        end
    end
    
    A1 --> B1
    A2 --> B1
    A3 --> B3
    A4 --> B2
    
    B1 --> D1
    B2 --> D1
    B3 --> D1
    B4 --> D1
    
    C1 --> D1
    C2 --> D3
    C3 --> D3
    C4 --> D4
    
    D1 --> D2
    D2 --> D3
    D3 --> D4
```

## Key Components

### AP_Arming_Rover - Pre-Flight Safety Validation
Rover-specific arming system providing comprehensive pre-flight checks before vehicle operation authorization.

### Failsafe Manager - Runtime Failure Detection
Multi-condition monitoring system detecting and responding to various failure scenarios including communication loss, navigation failures, and power issues.

### Crash Detection - Physical Impact Protection  
Real-time monitoring system detecting physical collisions and blocked conditions through attitude and velocity analysis.

### Geofencing - Boundary Containment
Spatial boundary protection system preventing vehicle operation outside designated safe areas.

## Integration Guide

### Initializing Safety Systems

```cpp
// Safety systems are automatically initialized during vehicle startup
// Key initialization occurs in Rover::init_ardupilot():

// 1. Arming system initialization
arming.init();

// 2. Fence system initialization (if enabled)
#if AP_FENCE_ENABLED
fence.init();
#endif

// 3. Crash detection parameter setup
// CRASH_ANGLE: Maximum pitch/roll angle before crash detection (degrees)
// FS_CRASH_CHECK: Crash detection behavior (0=Disabled, 1=Hold, 2=HoldAndDisarm)

// 4. Failsafe parameter configuration
// FS_ACTION: Primary failsafe action (0=None, 1=RTL, 2=Hold, 3=SmartRTL, etc.)
// FS_TIMEOUT: Failsafe trigger delay in seconds
// BATT_FS_LOW_ACT: Battery low failsafe action
// BATT_FS_CRT_ACT: Battery critical failsafe action
```

### Safety System Integration Points

```cpp
// Main loop integration - called at 50Hz
void Rover::update_safety() {
    // Update crash detection (10Hz)
    crash_check();
    
    // Update fence monitoring (10Hz)  
    fence_check();
    
    // Update arming state
    arming.update();
    
    // Process any pending failsafe conditions
    // (Failsafe triggers are processed via interrupt at 1kHz)
}
```

## Configuration Parameters

### Arming System Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| ARMING_REQUIRE | Bitmask | 0-65535 | 1 | Pre-arm check requirements bitmask |
| ARMING_CHECK | Bitmask | 0-1048575 | 1 | Specific arming checks to perform |
| ARMING_RUDDER | Int8 | 0-2 | 2 | Rudder arming/disarming behavior |

### Failsafe Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| FS_ACTION | Int8 | 0-6 | 2 | Primary failsafe action |
| FS_TIMEOUT | Float | 0.5-5.0 | 1.5 | Failsafe trigger timeout (seconds) |
| FS_THR_ENABLE | Int8 | 0-2 | 1 | RC throttle failsafe enable |
| FS_THR_VALUE | Int16 | 925-2200 | 975 | RC throttle failsafe trigger value |
| FS_GCS_ENABLE | Int8 | 0-2 | 0 | GCS communication failsafe enable |

### Battery Failsafe Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| BATT_LOW_VOLT | Float | 0-100 | 10.5 | Battery low voltage threshold |
| BATT_CRT_VOLT | Float | 0-100 | 10.0 | Battery critical voltage threshold |
| BATT_FS_LOW_ACT | Int8 | 0-6 | 0 | Battery low failsafe action |
| BATT_FS_CRT_ACT | Int8 | 0-6 | 0 | Battery critical failsafe action |

### Crash Detection Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| FS_CRASH_CHECK | Int8 | 0-2 | 2 | Crash detection behavior |
| CRASH_ANGLE | Float | 0-180 | 0 | Crash detection pitch/roll angle threshold |

### Geofencing Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| FENCE_ENABLE | Int8 | 0-7 | 0 | Fence enable bitmask |
| FENCE_ACTION | Int8 | 0-6 | 1 | Fence breach action |
| FENCE_RADIUS | Float | 1-10000 | 100 | Circular fence radius |
| FENCE_MARGIN | Float | 1-100 | 2 | Fence margin for recovery |

## Testing

### Pre-Arm Validation Testing

```cpp
// Test pre-arm check system
bool test_prearm_validation() {
    // Simulate various failure conditions
    // and verify appropriate check failures
    
    // Test RC calibration requirements
    rover.channel_steer->set_radio_min(1100); // Invalid calibration
    if (rover.arming.pre_arm_checks(true)) {
        return false; // Should fail with invalid RC calibration
    }
    
    // Test GPS requirements for position-dependent modes  
    rover.set_mode(rover.mode_guided, ModeReason::UNKNOWN);
    if (!rover.ahrs.have_location()) {
        if (rover.arming.pre_arm_checks(true)) {
            return false; // Should fail without GPS lock
        }
    }
    
    return true;
}
```

### Failsafe Response Testing

```cpp
// Test failsafe trigger and response mechanisms
bool test_failsafe_responses() {
    // Test RC failsafe
    rover.failsafe_trigger(FAILSAFE_EVENT_THROTTLE, "RC", true);
    
    // Verify failsafe mode transition after timeout
    delay(rover.g.fs_timeout * 1000 + 100);
    
    if (rover.control_mode != &rover.mode_rtl && 
        rover.control_mode != &rover.mode_hold) {
        return false; // Failsafe should have triggered mode change
    }
    
    return true;
}
```

---

# API Reference

## AP_Arming_Rover Class

### Overview

The `AP_Arming_Rover` class extends the base `AP_Arming` class to provide rover-specific pre-flight safety validation. This system ensures all critical subsystems are operational and properly configured before allowing vehicle arming.

**Source Location**: `Rover/AP_Arming_Rover.h`, `Rover/AP_Arming_Rover.cpp`

### Class Definition

```cpp
class AP_Arming_Rover : public AP_Arming
{
public:
    AP_Arming_Rover() : AP_Arming() { }
    
    // Core arming/disarming interface
    bool pre_arm_checks(bool report) override;
    bool arm_checks(AP_Arming::Method method) override;
    bool arm(AP_Arming::Method method, bool do_arming_checks=true) override;
    bool disarm(AP_Arming::Method method, bool do_disarm_checks=true) override;
    
    // Specific validation checks
    bool rc_calibration_checks(const bool display_failure) override;
    bool gps_checks(bool display_failure) override;
    
    // System state management
    void update_soft_armed();

protected:
    // Rover-specific validation checks
    bool oa_check(bool report);
    bool parameter_checks(bool report);
    bool mode_checks(bool report);
    bool motor_checks(bool report);
};
```

### Public Methods

#### pre_arm_checks()

```cpp
/**
 * @brief Perform comprehensive pre-arm safety validation
 * 
 * @details Executes all enabled pre-arm checks including system initialization,
 *          sailboat configuration validation, motor checks, object avoidance
 *          verification, parameter validation, and mode compatibility checks.
 *          This method implements a multi-layered validation approach ensuring
 *          all critical subsystems are operational before vehicle arming.
 * 
 * @param[in] report Whether to display failure messages to GCS
 * 
 * @return true if all pre-arm checks pass, false if any check fails
 * 
 * @note Called before every arming attempt at main loop rate
 * @warning Vehicle will not arm if any check fails - critical for safety
 * 
 * Source: Rover/AP_Arming_Rover.cpp:74-106
 */
bool pre_arm_checks(bool report);
```

**Implementation Details:**
- Returns immediately if already armed (skip redundant checks)
- Validates system initialization completion
- Checks sailboat configuration if sailing enabled
- Executes comprehensive validation chain:
  - Base AP_Arming checks (GPS, compass, battery, sensors)
  - Motor system validation
  - Object avoidance system checks (if enabled)
  - Parameter consistency validation
  - Flight mode compatibility verification

**Safety Considerations:**
- Uses bitwise AND (&) to ensure ALL checks must pass
- Each failed check generates specific error message for troubleshooting
- System initialization check prevents arming during boot sequence

#### arm_checks()

```cpp
/**
 * @brief Validate arming method compatibility and perform final checks
 * 
 * @details Validates that the requested arming method is compatible with
 *          the current flight mode and system state. For rudder arming,
 *          verifies the current mode allows transmitter-based arming.
 * 
 * @param[in] method Arming method (RUDDER, MAVLINK, etc.)
 * 
 * @return true if arming method is valid and checks pass
 * 
 * @note Called immediately before arming motors
 * @warning Rudder arming blocked in modes that don't support it for safety
 * 
 * Source: Rover/AP_Arming_Rover.cpp:108-123
 */
bool arm_checks(AP_Arming::Method method);
```

**Arming Method Validation:**
- **RUDDER**: Requires mode to support transmitter arming
- **MAVLINK**: GCS command-based arming (most modes supported)
- **BUTTON**: Hardware button arming (mode-dependent)
- **CPUFAILSAFE**: Emergency disarm only (not for arming)

#### arm()

```cpp
/**
 * @brief Arm vehicle motors with safety validation and initialization
 * 
 * @details Performs final arming validation, initializes rover-specific
 *          systems, and transitions vehicle to armed state. Sets up
 *          SmartRTL home location, initializes heading references,
 *          and updates hardware safety state.
 * 
 * @param[in] method Arming method being used
 * @param[in] do_arming_checks Whether to perform arming validation
 * 
 * @return true if arming successful, false if validation fails
 * 
 * @note Sets SmartRTL home location for intelligent return-to-launch
 * @warning Triggers arming notification events on failure
 * 
 * Source: Rover/AP_Arming_Rover.cpp:137-158
 */
bool arm(AP_Arming::Method method, const bool do_arming_checks);
```

**Arming Sequence:**
1. Execute base arming validation and checks
2. Set SmartRTL home location for emergency return
3. Initialize simple mode heading reference
4. Record home heading for sailboat wind reference
5. Update hardware safety switch state
6. Send "Throttle armed" status message

#### disarm()

```cpp
/**
 * @brief Disarm vehicle motors with safety validation
 * 
 * @details Safely disarms vehicle motors while performing method-specific
 *          validation. For rudder disarming, prevents disarm while motors
 *          are active (safety protection). Resets mission state when not
 *          in auto mode.
 * 
 * @param[in] method Disarming method (RUDDER, MAVLINK, etc.)
 * @param[in] do_disarm_checks Whether to perform disarm validation
 * 
 * @return true if disarming successful, false if safety check fails
 * 
 * @note Resets mission when disarming outside of auto mode
 * @warning Rudder disarm blocked while motors active for safety
 * 
 * Source: Rover/AP_Arming_Rover.cpp:163-186
 */
bool disarm(const AP_Arming::Method method, bool do_disarm_checks);
```

**Safety Features:**
- **Rudder Disarm Protection**: Prevents accidental disarm while driving
- **Mission Reset**: Clears mission when disarming outside auto mode
- **Hardware State Update**: Updates safety switch and LED indicators
- **Status Notification**: Sends "Throttle disarmed" confirmation

#### rc_calibration_checks()

```cpp
/**
 * @brief Validate RC transmitter calibration for safe operation
 * 
 * @details Verifies that steering and throttle channels have been properly
 *          calibrated with appropriate min/max PWM values. Ensures RC inputs
 *          can provide full control authority and detect failsafe conditions.
 * 
 * @param[in] display_failure Whether to show failure messages to operator
 * 
 * @return true if RC calibration is valid, false if calibration required
 * 
 * @note Validates both steering and throttle channel calibration
 * @warning Invalid calibration can cause control issues or failsafe problems
 * 
 * Source: Rover/AP_Arming_Rover.cpp:5-32
 */
bool rc_calibration_checks(const bool display_failure);
```

**Calibration Validation:**
- **Steering Channel**: Validates min/max PWM ranges for full steering authority
- **Throttle Channel**: Ensures proper throttle range and failsafe detection
- **PWM Limits**: Checks against RC_CALIB_MIN_LIMIT_PWM and RC_CALIB_MAX_LIMIT_PWM
- **Safety Implications**: Proper calibration essential for failsafe trigger detection

#### gps_checks()

```cpp
/**
 * @brief Validate GPS and navigation system health for position-dependent operations
 * 
 * @details Performs comprehensive GPS and inertial navigation validation including
 *          satellite lock quality, EKF health monitoring, and position estimate
 *          accuracy. Validates AHRS system readiness and checks for navigation
 *          failsafe conditions that could compromise autonomous operation.
 * 
 * @param[in] display_failure Whether to display failure messages to GCS
 * 
 * @return true if GPS and navigation systems are healthy
 * 
 * @note Skips checks for modes that don't require position or velocity
 * @warning EKF failsafe or poor position estimate will prevent arming
 * 
 * Source: Rover/AP_Arming_Rover.cpp:35-72
 */
bool gps_checks(bool display_failure);
```

**Navigation Validation Hierarchy:**
1. **Mode Requirements Check**: Skip if mode doesn't need position/velocity
2. **Base GPS Validation**: Satellite count, signal quality, accuracy
3. **AHRS Validation**: Attitude and heading reference system health
4. **EKF Health Check**: Extended Kalman Filter status and failsafe state
5. **Position Estimate**: Overall navigation solution quality

**EKF Failsafe Detection:**
- Monitors `rover.failsafe.ekf` flag for filter failures
- Validates position estimate quality via `rover.ekf_position_ok()`
- Critical for autonomous modes requiring accurate position

### Protected Methods

#### motor_checks()

```cpp
/**
 * @brief Validate motor system health and configuration
 * 
 * @details Performs comprehensive motor system validation including ESC
 *          communication, motor configuration, and optional Torqeedo
 *          propulsion system checks. Ensures all propulsion components
 *          are operational before allowing vehicle arming.
 * 
 * @param[in] report Whether to display failure messages
 * 
 * @return true if all motor systems are healthy and operational
 * 
 * @note Includes specialized checks for Torqeedo electric propulsion
 * @warning Motor system failures will prevent vehicle arming
 * 
 * Source: Rover/AP_Arming_Rover.cpp:231-247
 */
bool motor_checks(bool report);
```

#### parameter_checks()

```cpp
/**
 * @brief Validate critical parameter values for safe operation
 * 
 * @details Validates rover-specific parameters that are critical for safe
 *          autonomous operation. Currently validates waypoint navigation
 *          speed configuration to ensure positive values.
 * 
 * @param[in] report Whether to display failure messages
 * 
 * @return true if all parameter values are valid for operation
 * 
 * @note Expandable framework for additional parameter validation
 * @warning Invalid parameters can cause erratic behavior or crashes
 * 
 * Source: Rover/AP_Arming_Rover.cpp:203-217
 */
bool parameter_checks(bool report);
```

#### mode_checks()

```cpp
/**
 * @brief Validate current flight mode allows arming
 * 
 * @details Verifies that the current flight mode supports armed operation.
 *          Some modes may not allow arming for safety reasons or because
 *          they don't require motor control.
 * 
 * @param[in] report Whether to display failure messages
 * 
 * @return true if current mode allows arming
 * 
 * @note Mode-specific arming restrictions enhance operational safety
 * @warning Prevents arming in modes where it could be dangerous
 * 
 * Source: Rover/AP_Arming_Rover.cpp:220-228
 */
bool mode_checks(bool report);
```

#### oa_check()

```cpp
/**
 * @brief Validate object avoidance system configuration and health
 * 
 * @details Performs pre-arm validation of the object avoidance system,
 *          ensuring sensors are properly configured and operational.
 *          Only compiled and executed when AP_OAPATHPLANNER_ENABLED.
 * 
 * @param[in] report Whether to display failure messages
 * 
 * @return true if object avoidance system is ready for operation
 * 
 * @note Only available when object avoidance features are enabled
 * @warning OA system failures may prevent safe autonomous operation
 * 
 * Source: Rover/AP_Arming_Rover.cpp:190-200
 */
#if AP_OAPATHPLANNER_ENABLED
bool oa_check(bool report);
#endif
```

---

## Failsafe Management System

### Overview

The ArduRover failsafe system provides comprehensive monitoring and automatic response to various failure conditions including RC communication loss, GCS communication loss, battery depletion, navigation failures, and system errors. The system implements a hierarchical response strategy with configurable actions and timing.

**Source Location**: `Rover/failsafe.cpp`

### Core Failsafe Functions

#### failsafe_check()

```cpp
/**
 * @brief Monitor main loop execution and detect system lockup conditions
 * 
 * @details Critical safety function called from timer interrupt at 1kHz to
 *          detect main loop lockup conditions. If main loop stops executing
 *          for more than 200ms, automatically disarms motors to prevent
 *          flyaway or loss of control situations.
 * 
 * @note Called from timer interrupt context at 1kHz rate
 * @warning CPU lockup detection - last resort safety mechanism
 * 
 * Source: Rover/failsafe.cpp:18-42
 */
void failsafe_check();
```

**Implementation Details:**
- **Detection Method**: Monitors scheduler tick counter for changes
- **Timeout Threshold**: 200ms (200,000 microseconds) maximum loop stall
- **Response Action**: Automatic disarm via CPUFAILSAFE method
- **Interrupt Context**: Called from high-priority timer interrupt

**Critical Safety Features:**
```cpp
static uint16_t last_ticks;
static uint32_t last_timestamp;
const uint32_t tnow = AP_HAL::micros();

const uint16_t ticks = scheduler.ticks();
if (ticks != last_ticks) {
    // Main loop is running normally
    last_ticks = ticks;
    last_timestamp = tnow;
    return;
}

// Check for lockup condition
if (tnow - last_timestamp > 200000) {
    // System locked up - emergency disarm
    if (arming.is_armed()) {
        arming.disarm(AP_Arming::Method::CPUFAILSAFE);
    }
}
```

#### failsafe_trigger()

```cpp
/**
 * @brief Process failsafe events and execute appropriate response actions
 * 
 * @details Central failsafe event processor that manages failsafe state
 *          transitions, timing, and response actions. Handles multiple
 *          simultaneous failsafe conditions with priority-based responses
 *          and configurable timeout delays.
 * 
 * @param[in] failsafe_type Bitmask of failsafe condition type
 * @param[in] type_str Human-readable failsafe type description
 * @param[in] on True to trigger failsafe, false to clear condition
 * 
 * @note Implements configurable timeout delay before triggering actions
 * @warning Once triggered, executes immediate mode changes for safety
 * 
 * Source: Rover/failsafe.cpp:47-115
 */
void failsafe_trigger(uint8_t failsafe_type, const char* type_str, bool on);
```

**Failsafe State Management:**
```cpp
// Failsafe type bitmasks
#define FAILSAFE_EVENT_THROTTLE  (1 << 0)  // RC throttle/communication loss
#define FAILSAFE_EVENT_GCS       (1 << 1)  // Ground control station loss
#define FAILSAFE_EVENT_FENCE     (1 << 2)  // Geofence boundary breach
// Additional failsafe types as needed
```

**Response Hierarchy:**
1. **Immediate Actions**: Clear RC overrides, update failsafe bits
2. **Timeout Processing**: Wait for configurable delay (FS_TIMEOUT parameter)
3. **Mode-Specific Logic**: Continue mission in auto mode if configured
4. **Failsafe Action Execution**: Execute configured FS_ACTION response

**Failsafe Actions Supported:**
```cpp
enum class FailsafeAction {
    None = 0,              // No automatic action
    SmartRTL = 1,          // Intelligent return to launch
    RTL = 2,               // Direct return to launch  
    Hold = 3,              // Stop and hold position
    SmartRTL_Hold = 4,     // SmartRTL with Hold fallback
    Loiter_Hold = 5,       // Loiter with Hold fallback
    Terminate = 6          // Emergency disarm
};
```

#### handle_battery_failsafe()

```cpp
/**
 * @brief Execute battery-specific failsafe responses for power emergencies
 * 
 * @details Specialized failsafe handler for battery voltage or capacity
 *          emergencies. Supports both low battery warnings and critical
 *          battery emergency responses with configurable actions including
 *          advanced failsafe integration for commercial applications.
 * 
 * @param[in] type_str Battery type description for logging
 * @param[in] action Configured battery failsafe action to execute
 * 
 * @note Supports integration with Advanced Failsafe System (AFS)
 * @warning Critical battery conditions may trigger immediate termination
 * 
 * Source: Rover/failsafe.cpp:117-155
 */
void handle_battery_failsafe(const char* type_str, const int8_t action);
```

**Battery Failsafe Integration:**
- **Standard Mode**: Direct mode changes and disarm actions
- **Advanced Failsafe Mode**: Integration with AFS system for commercial compliance
- **Termination Options**: Supports both local disarm and AFS termination protocols

### Failsafe Configuration

#### Primary Failsafe Parameters

| Parameter | Type | Default | Description | Safety Impact |
|-----------|------|---------|-------------|---------------|
| **FS_ACTION** | Int8 | 2 (Hold) | Primary failsafe response action | Critical - defines emergency behavior |
| **FS_TIMEOUT** | Float | 1.5s | Delay before triggering failsafe action | Prevents false triggers |
| **FS_THR_ENABLE** | Int8 | 1 | RC throttle failsafe enable | Essential for RC loss detection |
| **FS_THR_VALUE** | Int16 | 975 | RC PWM value indicating failsafe | Must match RC system settings |
| **FS_GCS_ENABLE** | Int8 | 0 | GCS heartbeat failsafe enable | Important for autonomous operations |

#### Failsafe Response Matrix

```mermaid
graph TD
    A[Failsafe Condition Detected] --> B{Failsafe Type}
    
    B -->|RC Loss| C[Check FS_THR_ENABLE]
    B -->|GCS Loss| D[Check FS_GCS_ENABLE] 
    B -->|Battery Low| E[Check BATT_FS_LOW_ACT]
    B -->|Battery Critical| F[Check BATT_FS_CRT_ACT]
    
    C --> G{FS_TIMEOUT Expired?}
    D --> G
    E --> H[Execute Battery Action]
    F --> H
    
    G -->|No| I[Monitor Condition]
    G -->|Yes| J{Current Mode Check}
    
    J -->|Auto Mode| K{Continue Mission?}
    J -->|Other Modes| L[Execute FS_ACTION]
    
    K -->|Yes| M[Continue Mission with Warning]
    K -->|No| L
    
    L --> N{Action Type}
    N -->|SmartRTL| O[Attempt SmartRTL]
    N -->|RTL| P[Return to Launch]
    N -->|Hold| Q[Stop and Hold Position]
    N -->|Terminate| R[Emergency Disarm]
    
    O -->|Failed| P
    P -->|Failed| Q
    
    H --> S[Mode Change or Disarm]
    
    I --> G
    M --> T[Continue Operation]
    Q --> U[Safe Hold State]
    R --> V[Vehicle Disarmed]
    S --> V
```

---

## Crash Detection System

### Overview

The ArduRover crash detection system provides real-time monitoring for physical collisions, mechanical blockages, and attitude failures. The system uses multiple detection algorithms including velocity analysis, attitude monitoring, and gyroscopic rate checking to identify crash conditions and execute appropriate safety responses.

**Source Location**: `Rover/crash_check.cpp`

### Core Detection Parameters

```cpp
// Crash detection constants
static const uint16_t CRASH_CHECK_TRIGGER_SEC = 2;    // 2 seconds blocked = crash
static const float CRASH_CHECK_THROTTLE_MIN = 5.0f;   // 5% minimum throttle for crash
static const float CRASH_CHECK_VEL_MIN = 0.08f;       // 0.08 m/s velocity threshold
```

### Primary Detection Function

#### crash_check()

```cpp
/**
 * @brief Detect crash or blocked conditions and execute safety response
 * 
 * @details Multi-algorithm crash detection system monitoring vehicle attitude,
 *          velocity, and motor activity to identify collision or mechanical
 *          blockage conditions. Executes appropriate safety responses including
 *          mode changes and emergency disarming based on vehicle configuration.
 *          
 *          Detection algorithms:
 *          - Attitude monitoring: pitch/roll angle limits
 *          - Velocity analysis: ground speed and turn rate
 *          - Motor load analysis: throttle vs. movement correlation
 *          - Time-based triggering: sustained blocked conditions
 * 
 * @note Called at 10Hz from main control loop
 * @warning Crash detection will force mode changes or disarm for safety
 * 
 * Source: Rover/crash_check.cpp:11-65
 */
void crash_check();
```

### Detection Algorithms

#### 1. Attitude-Based Detection

```cpp
// Crashed if pitch/roll exceeds crash angle threshold
if ((g2.crash_angle != 0) && 
    ((fabsf(ahrs.get_pitch_rad()) > radians(g2.crash_angle)) || 
     (fabsf(ahrs.get_roll_rad()) > radians(g2.crash_angle)))) {
    crashed = true;
}
```

**Configuration:**
- **CRASH_ANGLE Parameter**: Maximum allowable pitch/roll angle (degrees)
- **Default Value**: 0 (disabled) - must be explicitly configured
- **Typical Range**: 15-45 degrees depending on vehicle stability requirements
- **Safety Consideration**: Immediate crash detection for roll-over scenarios

#### 2. Velocity and Motion Analysis

```cpp
// Check for movement indicators
if (!crashed && 
    ((ahrs.groundspeed() >= CRASH_CHECK_VEL_MIN) ||           // Forward movement
     (fabsf(ahrs.get_gyro().z) >= CRASH_CHECK_VEL_MIN) ||     // Turning motion
     (fabsf(g2.motors.get_throttle()) < CRASH_CHECK_THROTTLE_MIN))) {
    
    crash_counter = 0;  // Vehicle is moving normally
    return;
}
```

**Motion Detection Criteria:**
- **Ground Speed**: Minimum 0.08 m/s forward velocity
- **Turn Rate**: Minimum 0.08 rad/s rotational velocity  
- **Throttle Activity**: Must exceed 5% throttle output
- **Logic**: ANY motion indicator resets crash detection counter

#### 3. Time-Based Crash Confirmation

```cpp
// Increment crash counter for sustained blockage
crash_counter++;

// Trigger crash detection after sustained condition
if (crash_counter >= (CRASH_CHECK_TRIGGER_SEC * 10)) {
    crashed = true;  // 2 seconds of blocked condition at 10Hz = crash
}
```

### Crash Response Actions

#### Standard Vehicle Response

```cpp
if (crashed && !is_balancebot()) {
    // Log crash event
    LOGGER_WRITE_ERROR(LogErrorSubsystem::CRASH_CHECK, 
                      LogErrorCode::CRASH_CHECK_CRASH);
    
    // Notify ground control station
    GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "Crash: Going to HOLD");
    
    // Force vehicle to HOLD mode for safety
    set_mode(mode_hold, ModeReason::CRASH_FAILSAFE);
    
    // Optional disarming based on configuration
    if (g.fs_crash_check == FS_CRASH_HOLD_AND_DISARM) {
        arming.disarm(AP_Arming::Method::CRASH);
    }
}
```

#### Balance Bot Response

```cpp
if (crashed && is_balancebot()) {
    // Balance bots require immediate disarming
    GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "Crash: Disarming");
    arming.disarm(AP_Arming::Method::CRASH);
}
```

### Configuration Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| **FS_CRASH_CHECK** | Int8 | 0-2 | 2 | Crash detection behavior |
| **CRASH_ANGLE** | Float | 0-180 | 0 | Pitch/roll crash threshold (degrees) |

**FS_CRASH_CHECK Values:**
- **0**: Crash detection disabled
- **1**: Hold mode on crash detection  
- **2**: Hold mode + disarm on crash detection

### Safety Considerations

#### Detection Sensitivity Tuning

```cpp
// Velocity thresholds may need adjustment for:
// - Slow-moving survey vehicles (lower CRASH_CHECK_VEL_MIN)
// - High-speed racing rovers (higher velocity thresholds)  
// - Steep terrain operations (adjust CRASH_ANGLE)
// - Different motor configurations (throttle sensitivity)
```

#### False Positive Prevention

- **Mode Restrictions**: Only active in autopilot modes and balance bot configurations
- **Arming State Check**: Disabled when vehicle is disarmed
- **Multi-Criteria Logic**: Requires multiple indicators for crash confirmation
- **Time Delay**: 2-second confirmation period prevents momentary false triggers

#### Integration with Other Safety Systems

```cpp
// Crash detection integrates with:
// 1. Failsafe system - triggers emergency responses
// 2. Logging system - records crash events for analysis
// 3. GCS communication - provides immediate crash notifications
// 4. Mode system - forces safe modes regardless of pilot input
```

---

## Geofencing System

### Overview

The ArduRover geofencing system provides spatial boundary protection to prevent vehicle operation outside designated safe areas. The system supports multiple fence types including circular boundaries, polygon boundaries, and altitude limits with configurable breach response actions.

**Source Location**: `Rover/fence.cpp`

### Core Geofencing Functions

#### fence_checks_async()

```cpp
/**
 * @brief Asynchronous fence breach monitoring and detection
 * 
 * @details High-frequency boundary monitoring function called from async
 *          callback at 1kHz but operating at 10Hz effective rate. Performs
 *          continuous boundary violation checking and latches new breaches
 *          for main loop processing. Uses efficient rate limiting to balance
 *          detection responsiveness with computational load.
 * 
 * @note Called from async callback context at 1kHz, limited to 10Hz execution
 * @warning Breach detection latched until main loop processes the event
 * 
 * Source: Rover/fence.cpp:6-28
 */
void fence_checks_async();
```

**Implementation Details:**
```cpp
const uint32_t now = AP_HAL::millis();

// Rate limiting to 10Hz effective frequency
if (!AP_HAL::timeout_expired(fence_breaches.last_check_ms, now, 100U)) {
    return;
}

// Prevent race conditions with main loop
if (fence_breaches.have_updates) {
    return; // Wait for main loop to process pending breaches
}

// Perform boundary checking
fence_breaches.new_breaches = fence.check();

// Latch breaches for main loop processing
fence_breaches.have_updates = true;
```

#### fence_check()

```cpp
/**
 * @brief Process geofence breaches and execute response actions
 * 
 * @details Main geofence violation processor that executes appropriate
 *          response actions when boundary breaches are detected. Implements
 *          distance-based response logic with configurable actions including
 *          mode changes, return-to-launch, and emergency termination.
 * 
 * @note Called from main loop when fence breach updates are available
 * @warning Executes immediate mode changes - overrides pilot input
 * 
 * Source: Rover/fence.cpp:31-87
 */
void fence_check();
```

### Fence Breach Response Logic

#### Distance-Based Response Strategy

```cpp
// Check breach distance for appropriate response
if (fence.get_breach_distance(fence_breaches.new_breaches) <= AC_FENCE_GIVE_UP_DISTANCE) {
    // Within 100m of fence - execute configured action
    switch ((FailsafeAction)fence.get_action()) {
        case FailsafeAction::SmartRTL:
            if (set_mode(mode_smartrtl, ModeReason::FENCE_BREACHED)) break;
            FALLTHROUGH;
        case FailsafeAction::RTL:
            if (set_mode(mode_rtl, ModeReason::FENCE_BREACHED)) break;
            FALLTHROUGH;
        case FailsafeAction::Hold:
            set_mode(mode_hold, ModeReason::FENCE_BREACHED);
            break;
        // Additional cases...
    }
} else {
    // More than 100m outside fence - force HOLD mode
    set_mode(mode_hold, ModeReason::FENCE_BREACHED);
}
```

**Response Distance Logic:**
- **Within 100m**: Execute configured FENCE_ACTION parameter
- **Beyond 100m**: Force HOLD mode regardless of configuration
- **Rationale**: Prevent further fence violations when far from boundary

### Fence Types and Configuration

#### Supported Fence Types

| Fence Type | FENCE_ENABLE Bit | Description | Use Case |
|------------|------------------|-------------|----------|
| **Circular** | Bit 0 (1) | Circular boundary around home | Simple area containment |
| **Inclusion Polygon** | Bit 1 (2) | Multi-point inclusion boundary | Complex operational areas |
| **Exclusion Polygon** | Bit 2 (4) | Multi-point exclusion zones | Avoid specific areas |
| **Maximum Altitude** | Bit 3 (8) | Upper altitude limit | Regulatory compliance |

#### Key Configuration Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| **FENCE_ENABLE** | Bitmask | 0-15 | 0 | Fence type enable bitmask |
| **FENCE_ACTION** | Int8 | 0-6 | 1 | Breach response action |
| **FENCE_RADIUS** | Float | 1-10000 | 100 | Circular fence radius (meters) |
| **FENCE_MARGIN** | Float | 1-100 | 2 | Fence margin for recovery |
| **FENCE_ALT_MAX** | Float | 0-32767 | 0 | Maximum altitude limit |

### Fence Response Actions

```cpp
enum class FailsafeAction {
    None = 0,              // No automatic response
    SmartRTL = 1,          // Intelligent return to launch
    RTL = 2,               // Direct return to launch
    Hold = 3,              // Stop and hold current position
    SmartRTL_Hold = 4,     // SmartRTL with Hold fallback
    Loiter_Hold = 5,       // Loiter with Hold fallback  
    Terminate = 6          // Emergency disarm
};
```

### Fence System State Machine

```mermaid
stateDiagram-v2
    [*] --> FenceDisabled: FENCE_ENABLE = 0
    [*] --> FenceMonitoring: FENCE_ENABLE > 0
    
    FenceDisabled --> FenceMonitoring: Enable Fence
    FenceMonitoring --> FenceDisabled: Disable Fence
    
    FenceMonitoring --> BreachDetected: Boundary Violation
    BreachDetected --> ResponseEvaluation: Process Breach
    
    ResponseEvaluation --> WithinGiveUp: Distance ≤ 100m
    ResponseEvaluation --> ForcedHold: Distance > 100m
    
    WithinGiveUp --> SmartRTL: FENCE_ACTION = 1
    WithinGiveUp --> RTL: FENCE_ACTION = 2 or SmartRTL Failed
    WithinGiveUp --> Hold: FENCE_ACTION = 3 or RTL Failed
    WithinGiveUp --> Terminate: FENCE_ACTION = 6
    
    SmartRTL --> FenceCleared: Return Inside Boundary
    RTL --> FenceCleared: Return Inside Boundary
    Hold --> FenceCleared: Manual Recovery
    ForcedHold --> FenceCleared: Manual Recovery
    Terminate --> [*]: Vehicle Disarmed
    
    FenceCleared --> FenceMonitoring: Resume Normal Operation
    
    note right of ResponseEvaluation
        Breach distance determines
        response strategy:
        ≤100m: Configured action
        >100m: Forced HOLD
    end note
```

### Integration with Safety Systems

#### Fence Logging and Monitoring

```cpp
// Breach event logging
LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, 
                  LogErrorCode(fence_breaches.new_breaches));

// Breach resolution logging  
if (!fence_breaches.new_breaches && orig_breaches && fence.get_breaches() == 0) {
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, 
                      LogErrorCode::ERROR_RESOLVED);
}
```

#### Arming State Integration

```cpp
// Geofence checks only active when vehicle is armed
if (!arming.is_armed()) {
    fence_breaches.have_updates = false;
    return;
}
```

#### GCS Notification Integration

- **Breach Alerts**: Automatic notification to ground control stations
- **Action Confirmation**: Status updates when response actions execute
- **Resolution Notifications**: Alerts when vehicle returns to safe area

### Safety Considerations

#### Fence Planning Guidelines

1. **Circular Fences**: Simple but may not match operational requirements
2. **Polygon Fences**: More precise but require careful waypoint planning
3. **Margin Settings**: FENCE_MARGIN should account for vehicle stopping distance
4. **Action Selection**: Consider vehicle capabilities and operational environment

#### Emergency Procedures

- **Manual Override**: Pilot can change modes but fence monitoring continues
- **GCS Control**: Ground station can modify fence parameters in real-time
- **Failsafe Integration**: Fence breaches can trigger additional failsafe actions
- **Logging**: All fence events logged for post-mission analysis

---

# Safety Testing Procedures

## Comprehensive Safety Validation Requirements

### Pre-Flight Safety Testing

#### 1. Arming System Validation

```cpp
/**
 * @brief Comprehensive pre-arm check validation sequence
 * 
 * Validates all safety systems before vehicle operation:
 * - RC calibration and failsafe configuration
 * - GPS lock and navigation system health  
 * - Battery voltage and current monitoring
 * - Motor and ESC communication
 * - Geofence configuration (if enabled)
 * - Object avoidance system (if enabled)
 */
bool validate_prearm_safety_systems() {
    bool all_checks_passed = true;
    
    // 1. RC System Validation
    if (!test_rc_calibration()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "RC calibration test failed");
        all_checks_passed = false;
    }
    
    // 2. GPS and Navigation Tests
    if (!test_gps_navigation_health()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "GPS/Navigation test failed");
        all_checks_passed = false;
    }
    
    // 3. Battery System Tests
    if (!test_battery_monitoring()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Battery monitoring test failed");
        all_checks_passed = false;
    }
    
    // 4. Motor System Validation
    if (!test_motor_systems()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Motor system test failed");
        all_checks_passed = false;
    }
    
    return all_checks_passed;
}
```

#### 2. Failsafe Response Testing

```cpp
/**
 * @brief Automated failsafe trigger and response validation
 * 
 * Tests all failsafe conditions and verifies appropriate responses:
 * - RC communication loss simulation
 * - GCS heartbeat loss simulation
 * - Battery voltage drop simulation
 * - GPS/EKF failure simulation
 */
bool test_failsafe_responses() {
    bool all_tests_passed = true;
    
    // Test RC Failsafe
    if (!simulate_rc_loss_failsafe()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "RC failsafe test failed");
        all_tests_passed = false;
    }
    
    // Test GCS Failsafe  
    if (!simulate_gcs_loss_failsafe()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "GCS failsafe test failed");
        all_tests_passed = false;
    }
    
    // Test Battery Failsafe
    if (!simulate_battery_failsafe()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Battery failsafe test failed");
        all_tests_passed = false;
    }
    
    return all_tests_passed;
}
```

### Runtime Safety Monitoring Tests

#### 3. Crash Detection Validation

```cpp
/**
 * @brief Crash detection algorithm validation
 * 
 * Tests crash detection under controlled conditions:
 * - Attitude-based crash detection (roll/pitch limits)
 * - Velocity-based blockage detection  
 * - Time-based crash confirmation
 * - Response action validation
 */
bool test_crash_detection_systems() {
    // Simulate attitude-based crash
    if (!test_attitude_crash_detection()) {
        return false;
    }
    
    // Simulate velocity-based blockage
    if (!test_blockage_detection()) {
        return false;
    }
    
    // Validate crash response timing
    if (!test_crash_response_timing()) {
        return false;
    }
    
    return true;
}
```

#### 4. Geofence Validation Testing

```cpp
/**
 * @brief Comprehensive geofence system validation
 * 
 * Tests boundary enforcement and response actions:
 * - Circular fence breach detection
 * - Polygon fence validation
 * - Distance-based response logic
 * - Recovery procedure validation
 */
bool test_geofence_systems() {
    // Test circular fence
    if (!test_circular_fence_breach()) {
        return false;
    }
    
    // Test polygon fence (if configured)
    if (fence.get_enabled_fences() & AC_FENCE_TYPE_POLYGON_ENABLE) {
        if (!test_polygon_fence_breach()) {
            return false;
        }
    }
    
    // Test fence recovery
    if (!test_fence_recovery_procedures()) {
        return false;
    }
    
    return true;
}
```

### Safety Response Time Verification

#### Critical Response Time Requirements

| Safety System | Detection Time | Response Time | Action Completion |
|---------------|---------------|---------------|-------------------|
| **CPU Failsafe** | <200ms | Immediate | <500ms disarm |
| **RC Failsafe** | 20ms | 1.5s (configurable) | <2s mode change |
| **Battery Critical** | 100ms | <1s | <2s emergency action |
| **Crash Detection** | 2s confirmation | Immediate | <500ms mode change |
| **Geofence Breach** | 100ms | Immediate | <500ms mode change |
| **EKF Failure** | <1s | <2s | <3s safe mode |

#### Response Time Test Framework

```cpp
/**
 * @brief Validate safety system response timing requirements
 * 
 * Measures actual response times against specifications:
 * - Failsafe trigger detection latency
 * - Mode change execution time
 * - Emergency action completion time
 */
bool validate_safety_response_times() {
    uint32_t start_time, response_time;
    
    // Test RC failsafe response time
    start_time = AP_HAL::millis();
    trigger_rc_failsafe_test();
    response_time = AP_HAL::millis() - start_time;
    
    if (response_time > (g.fs_timeout * 1000 + 500)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "RC failsafe response too slow: %ums", response_time);
        return false;
    }
    
    // Additional timing tests...
    return true;
}
```

### System Integration Testing

#### 5. Multi-Failure Scenario Testing

```cpp
/**
 * @brief Test safety system behavior under multiple simultaneous failures
 * 
 * Validates system behavior when multiple safety conditions occur:
 * - RC loss + GPS failure combination
 * - Battery low + geofence breach
 * - Crash detection + communication loss
 */
bool test_multiple_failure_scenarios() {
    // Test RC + GPS failure
    simulate_rc_loss();
    simulate_gps_failure();
    
    // Verify appropriate priority response
    if (control_mode != &mode_hold) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Multi-failure response incorrect");
        return false;
    }
    
    // Additional multi-failure tests...
    return true;
}
```

#### 6. Safety Parameter Validation

```cpp
/**
 * @brief Validate safety-critical parameter ranges and interactions
 * 
 * Ensures all safety parameters are within safe operational ranges:
 * - Failsafe timeout values
 * - Battery voltage thresholds  
 * - Geofence boundaries
 * - Crash detection sensitivity
 */
bool validate_safety_parameters() {
    // Check failsafe timeout range
    if (g.fs_timeout < 0.5 || g.fs_timeout > 5.0) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "FS_TIMEOUT out of safe range");
        return false;
    }
    
    // Check battery thresholds
    if (g.batt_low_volt <= g.batt_crt_volt) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Battery voltage thresholds invalid");
        return false;
    }
    
    // Additional parameter validation...
    return true;
}
```

### Safety System Certification Procedures

#### Hardware-in-the-Loop (HIL) Safety Testing

1. **Sensor Failure Simulation**: Test response to GPS, compass, IMU failures
2. **Communication Loss Testing**: Validate RC and GCS communication loss handling
3. **Power System Testing**: Battery voltage and current monitoring validation
4. **Physical Constraint Testing**: Test crash detection and geofence systems

#### Software-in-the-Loop (SITL) Safety Validation

1. **Algorithm Validation**: Test safety algorithms in simulation environment
2. **Edge Case Testing**: Validate behavior at parameter boundaries
3. **Timing Validation**: Verify response times meet specifications
4. **Integration Testing**: Test interaction between safety systems

#### Field Testing Requirements

1. **Controlled Environment**: Initial testing in safe, contained areas
2. **Progressive Validation**: Gradually increase test complexity and risk
3. **Emergency Procedures**: Verify manual override and recovery procedures
4. **Data Collection**: Log all safety events for analysis and improvement

### Safety Maintenance and Monitoring

#### Periodic Safety Checks

```cpp
/**
 * @brief Routine safety system health monitoring
 * 
 * Regular validation of safety system functionality:
 * - Pre-flight safety checks
 * - Periodic sensor calibration validation
 * - Parameter drift monitoring
 * - Hardware component health checks
 */
void periodic_safety_system_check() {
    // Check critical safety parameters haven't drifted
    validate_safety_parameters();
    
    // Verify sensor calibration status
    check_sensor_calibration_status();
    
    // Monitor safety system performance
    analyze_safety_system_performance();
    
    // Generate safety health report
    generate_safety_status_report();
}
```

This comprehensive safety and failsafe system documentation provides complete coverage of ArduRover's safety mechanisms, ensuring safe operation through multi-layer protection, comprehensive monitoring, and robust emergency response procedures. The system is designed to handle both common operational challenges and emergency scenarios while maintaining the highest levels of safety and reliability.

## References

### Source Files
- `Rover/AP_Arming_Rover.h` - Rover-specific arming system interface definitions
- `Rover/AP_Arming_Rover.cpp` - Pre-arm validation and safety check implementations  
- `Rover/failsafe.cpp` - Comprehensive failsafe detection and response system
- `Rover/crash_check.cpp` - Physical crash and blockage detection algorithms
- `Rover/fence.cpp` - Geofencing boundary protection and violation handling

### Related Documentation
- ArduPilot Parameter Documentation - Complete parameter reference and safety implications
- Flight Mode Documentation - Mode-specific safety considerations and limitations
- Hardware Integration Guide - Physical safety system integration requirements
- Regulatory Compliance Guide - Safety requirements for commercial operations

### External Standards
- DO-178C Software Considerations in Airborne Systems - Safety-critical software development
- ISO 26262 Functional Safety Standard - Automotive safety system requirements  
- RTCA DO-333 Formal Methods Supplement - Safety verification methodologies
- FAA Part 107 Remote Pilot Certification - Regulatory safety requirements for sUAS operations