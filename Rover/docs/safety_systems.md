# Rover Safety and Failsafe Systems

## Overview

ArduPilot Rover implements a comprehensive multi-layer safety architecture designed to prevent accidents and ensure safe operation across diverse ground vehicle applications. The safety systems provide automated failure detection, emergency response procedures, and pre-flight validation to maintain the highest levels of operational safety.

**Key Safety Components:**
- **Multi-System Failsafe Framework**: Monitors radio, GPS, battery, and GCS communications
- **Crash Detection System**: Real-time collision and impact monitoring with automatic response
- **Geofencing Protection**: Boundary enforcement with automatic containment actions
- **EKF Health Monitoring**: Navigation integrity validation and variance threshold management
- **Comprehensive Pre-Arm Checks**: Extensive pre-flight validation ensuring system readiness
- **Emergency Recovery Procedures**: Hierarchical failsafe actions from gentle correction to immediate shutdown

The safety systems operate continuously during vehicle operation, providing fault-tolerant operation with graceful degradation and automated recovery capabilities. All safety mechanisms are configurable to match specific operational requirements while maintaining essential protection.

## Failsafe Framework Architecture

### Core Failsafe System

The primary failsafe framework is implemented in `Rover/failsafe.cpp` and provides the foundation for all safety monitoring and response systems.

#### Main Loop Lockup Detection

**Source**: `Rover/failsafe.cpp:18-42`

The system implements a critical watchdog mechanism to detect main control loop failures:

```cpp
/**
 * @brief Core failsafe monitor called from timer interrupt at 1kHz
 * @details Detects main loop lockup and triggers emergency disarm
 * 
 * @warning Critical safety function - monitors scheduler.ticks() for lockup detection
 * @note Triggers automatic disarm if main loop stalls for >200ms
 */
void Rover::failsafe_check()
{
    static uint16_t last_ticks;
    static uint32_t last_timestamp;
    const uint32_t tnow = AP_HAL::micros();

    const uint16_t ticks = scheduler.ticks();
    if (ticks != last_ticks) {
        // the main loop is running, all is OK
        last_ticks = ticks;
        last_timestamp = tnow;
        return;
    }

    if (tnow - last_timestamp > 200000) {
        // we have gone at least 0.2 seconds since the main loop
        // ran. That means we're in trouble, or perhaps are in
        // an initialisation routine or log erase. disarm the motors
        if (arming.is_armed()) {
            // disarm motors
            arming.disarm(AP_Arming::Method::CPUFAILSAFE);
        }
    }
}
```

**Critical Safety Features:**
- **200ms Detection Threshold**: Triggers emergency disarm if main loop stalls
- **1kHz Monitoring Rate**: High-frequency timer interrupt ensures reliable detection
- **Immediate Response**: Automatic motor disarm prevents uncontrolled vehicle behavior
- **CPU Failsafe Method**: Uses dedicated disarm method for processor failure recovery

#### Failsafe Event Management

**Source**: `Rover/failsafe.cpp:47-115`

The failsafe trigger system manages multiple simultaneous failure conditions with prioritized response:

```cpp
/**
 * @brief Set or clear failsafe events with timeout-based triggering
 * @details Manages failsafe state machine with configurable timeout delays
 * 
 * @param failsafe_type Bitmask of failsafe type (FAILSAFE_EVENT_THROTTLE, FAILSAFE_EVENT_GCS, etc.)
 * @param type_str Human-readable failsafe description for logging and GCS messages
 * @param on true to set failsafe condition, false to clear
 * 
 * @warning Failsafe actions only trigger after g.fs_timeout seconds to prevent false triggers
 * @note Different actions available based on current flight mode and failsafe options
 */
void Rover::failsafe_trigger(uint8_t failsafe_type, const char* type_str, bool on)
```

**Failsafe State Machine Logic:**

```mermaid
stateDiagram-v2
    [*] --> Normal: All Systems Healthy
    
    Normal --> FailsafeDetected: Failure Condition
    FailsafeDetected --> FailsafeArmed: Timeout Exceeded
    FailsafeDetected --> Normal: Condition Cleared
    
    FailsafeArmed --> ContinueMission: Auto Mode + Continue Option
    FailsafeArmed --> SmartRTL: FS_ACTION = SmartRTL
    FailsafeArmed --> RTL: FS_ACTION = RTL  
    FailsafeArmed --> Hold: FS_ACTION = Hold
    FailsafeArmed --> Terminate: FS_ACTION = Terminate
    
    SmartRTL --> RTL: SmartRTL Unavailable
    RTL --> Hold: RTL Failed
    SmartRTL --> Hold: SmartRTL Failed
    
    ContinueMission --> Normal: Manual Recovery
    Hold --> Normal: Manual Recovery
    RTL --> Normal: Manual Recovery
    Terminate --> [*]: System Shutdown
    
    note right of FailsafeDetected
        Failsafe conditions must persist
        for g.fs_timeout seconds before
        triggering response actions
    end note
```

#### Failsafe Action Types

**Source**: `Rover/failsafe.cpp:83-114`

The system implements hierarchical failsafe responses with automatic fallback:

| FailsafeAction | Primary Response | Fallback 1 | Fallback 2 | Use Case |
|----------------|------------------|------------|------------|-----------|
| **None** | No action taken | - | - | Testing/development only |
| **SmartRTL** | Intelligent return path | RTL | Hold | Autonomous missions |
| **RTL** | Return to launch point | Hold | - | Standard autonomous operation |
| **Hold** | Stop all movement | - | - | Safe default for most scenarios |
| **SmartRTL_Hold** | Intelligent return | Hold | - | Conservative autonomous operation |
| **Loiter_Hold** | Circle current position | Hold | - | Specialized navigation scenarios |
| **Terminate** | Immediate disarm | - | - | Emergency situations only |

### Radio Communication Failsafe

**Source**: `Rover/failsafe.cpp:68-79`

Radio failsafe monitors RC transmitter communication and triggers when signal is lost or invalid:

**Detection Criteria:**
- RC signal timeout (configurable via `FS_TIMEOUT` parameter, default 3.0 seconds)
- Throttle value below failsafe threshold (`FS_THR_VALUE` parameter)
- Complete loss of RC receiver communication

**Response Logic:**
```cpp
// Special handling for autonomous modes with continue mission option
if ((control_mode == &mode_auto) &&
    ((failsafe_type == FAILSAFE_EVENT_THROTTLE && g.fs_throttle_enabled == FS_THR_ENABLED_CONTINUE_MISSION) ||
     (failsafe_type == FAILSAFE_EVENT_GCS && g.fs_gcs_enabled == FS_GCS_ENABLED_CONTINUE_MISSION))) {
    // continue with mission in auto mode
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Failsafe - Continuing Auto Mode");
} else {
    // Execute configured failsafe action
    switch ((FailsafeAction)g.fs_action.get()) { /* ... */ }
}
```

**Configuration Parameters:**
- `FS_TIMEOUT`: RC signal loss timeout (0.1-30.0 seconds, default 3.0)
- `FS_THR_ENABLE`: Throttle failsafe mode (0=Disabled, 1=Enabled, 2=Continue Mission)
- `FS_THR_VALUE`: Failsafe trigger PWM value (900-2100, default 910)
- `FS_ACTION`: Primary failsafe response action

### Ground Control Station (GCS) Failsafe

**Source**: `Rover/failsafe.cpp:79`

GCS failsafe monitors MAVLink heartbeat messages from ground control stations:

**Monitoring Mechanism:**
- Tracks `HEARTBEAT` message reception from ground control stations
- Configurable timeout period for communication loss detection
- Integration with MAVLink message signing for security validation

**Failure Detection:**
- Missing `HEARTBEAT` messages for configured timeout period
- Loss of MAVLink communication link
- Ground control station software shutdown or connection failure

**Response Options:**
```cpp
enum fs_gcs_action {
    FS_GCS_DISABLED = 0,           // No GCS failsafe monitoring
    FS_GCS_ENABLED = 1,            // Standard failsafe response  
    FS_GCS_ENABLED_CONTINUE_MISSION = 2  // Continue autonomous mission
};
```

### Battery Protection Failsafe

**Source**: `Rover/failsafe.cpp:117-155`

Battery failsafe provides multi-stage protection against power system failures:

```cpp
/**
 * @brief Handle battery failsafe conditions with configurable response actions
 * @details Implements hierarchical battery protection with multiple threshold levels
 * 
 * @param type_str Battery type identifier ("Main", "Backup", etc.)
 * @param action Configured failsafe action from FailsafeAction enum
 * 
 * @warning Battery failsafe can trigger immediate termination if configured
 * @note Uses same action hierarchy as radio failsafe with fallback options
 */
void Rover::handle_battery_failsafe(const char* type_str, const int8_t action)
```

**Battery Monitoring Stages:**

```mermaid
graph TD
    A[Battery Normal] --> B{Voltage Check}
    B -->|> Low Threshold| C[Low Battery Warning]
    B -->|> Critical Threshold| D[Critical Battery Failsafe]
    B -->|> Emergency Threshold| E[Emergency Shutdown]
    
    A --> F{Capacity Check}
    F -->|< Low mAh| G[Capacity Warning]
    F -->|< Critical mAh| H[Capacity Failsafe]
    
    C --> I[Display Warning]
    D --> J[Execute Failsafe Action]
    E --> K[Immediate Termination]
    G --> I
    H --> J
    
    I --> L[Continue Operation]
    J --> M{Action Type}
    M -->|SmartRTL| N[Intelligent Return]
    M -->|RTL| O[Return to Launch]
    M -->|Hold| P[Stop Movement]
    M -->|Terminate| Q[Emergency Disarm]
    
    N --> R[Safe Landing]
    O --> R
    P --> S[Await Manual Control]
    Q --> T[System Shutdown]
    K --> T
```

**Advanced Failsafe Integration:**

For systems with `AP_ROVER_ADVANCED_FAILSAFE_ENABLED`, battery termination triggers enhanced safety protocols:

```cpp
#if AP_ROVER_ADVANCED_FAILSAFE_ENABLED
    char battery_type_str[17];
    snprintf(battery_type_str, 17, "%s battery", type_str);
    g2.afs.gcs_terminate(true, battery_type_str);
#else
    arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
#endif
```

## Crash Detection System

**Source**: `Rover/crash_check.cpp`

The crash detection system provides real-time collision monitoring and automatic response for rover safety.

### Crash Detection Algorithm

**Source**: `Rover/crash_check.cpp:11-65`

```cpp
/**
 * @brief Crash detection system for rovers and balance bots
 * @details Detects crashes through multiple criteria: excessive pitch/roll angles,
 *          high throttle with low velocity, and impact acceleration monitoring
 * 
 * Called at 10Hz for continuous crash monitoring
 * 
 * @warning Crash detection triggers immediate safety response (Hold mode or disarm)
 * @note Different behavior for balance bots vs normal rovers
 */
void Rover::crash_check()
```

### Detection Criteria

**Angle-Based Detection:**
```cpp
// Crashed if pitch/roll > crash_angle
if ((g2.crash_angle != 0) && 
    ((fabsf(ahrs.get_pitch_rad()) > radians(g2.crash_angle)) || 
     (fabsf(ahrs.get_roll_rad()) > radians(g2.crash_angle)))) {
    crashed = true;
}
```

**Velocity and Throttle Analysis:**
```cpp
static const float CRASH_CHECK_THROTTLE_MIN = 5.0f;  // 5% minimum throttle
static const float CRASH_CHECK_VEL_MIN = 0.08f;      // 0.08 m/s minimum velocity

// Check for high throttle with low movement (indicates obstruction)
if (!crashed && ((ahrs.groundspeed() >= CRASH_CHECK_VEL_MIN) ||
    (fabsf(ahrs.get_gyro().z) >= CRASH_CHECK_VEL_MIN) ||
    (fabsf(g2.motors.get_throttle()) < CRASH_CHECK_THROTTLE_MIN))) {
    crash_counter = 0;
    return;
}
```

**Time-Based Confirmation:**
- Crash conditions must persist for `CRASH_CHECK_TRIGGER_SEC` (2 seconds)
- 10Hz checking provides 20 consecutive confirmations required
- Prevents false triggers from momentary conditions

### Crash Response Actions

**For Normal Rovers:**
```cpp
// send message to gcs
GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "Crash: Going to HOLD");
// change mode to hold and disarm
set_mode(mode_hold, ModeReason::CRASH_FAILSAFE);
if (g.fs_crash_check == FS_CRASH_HOLD_AND_DISARM) {
    arming.disarm(AP_Arming::Method::CRASH);
}
```

**For Balance Bots:**
```cpp
// send message to gcs
GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "Crash: Disarming");
arming.disarm(AP_Arming::Method::CRASH);
```

### Configuration Parameters

| Parameter | Function | Range | Default | Notes |
|-----------|----------|-------|---------|--------|
| `CRASH_ANGLE` | Maximum safe pitch/roll angle | 0-90° | 0 (disabled) | 30° typical for rovers |
| `FS_CRASH_CHECK` | Crash detection mode | 0-2 | 0 | 0=Off, 1=Hold, 2=Hold+Disarm |

### Failure Mode Analysis

**False Positive Scenarios:**
- Steep terrain navigation causing excessive pitch angles
- High-traction surfaces causing wheel slip without movement
- Aggressive acceleration/deceleration maneuvers

**Mitigation Strategies:**
- Tunable crash angle thresholds for terrain-specific operation
- Velocity and rotation rate cross-validation
- Time-based confirmation prevents momentary false triggers
- Different responses for balance bots vs rovers

## Geofencing System

**Source**: `Rover/fence.cpp`

The geofencing system provides automated boundary enforcement and violation response.

### Fence Monitoring Architecture

**Source**: `Rover/fence.cpp:6-28`

```cpp
/**
 * @brief Asynchronous fence checking at 1kHz with 10Hz update rate
 * @details High-frequency monitoring with batched updates to prevent CPU overload
 * 
 * @warning Fence breaches are latched until main loop processes them
 * @note Uses separate async checking to maintain real-time performance
 */
void Rover::fence_checks_async()
{
    const uint32_t now = AP_HAL::millis();

    if (!AP_HAL::timeout_expired(fence_breaches.last_check_ms, now, 100U)) { // 10Hz update rate
        return;
    }

    if (fence_breaches.have_updates) {
        return; // wait for the main loop to pick up the new breaches before checking again
    }

    fence_breaches.last_check_ms = now;
    const uint8_t orig_breaches = fence.get_breaches();
    // check for new breaches; new_breaches is bitmask of fence types breached
    fence_breaches.new_breaches = fence.check();

    if (!fence_breaches.new_breaches && orig_breaches && fence.get_breaches() == 0) {
        // record clearing of breach
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode::ERROR_RESOLVED);
    }
    fence_breaches.have_updates = true; // new breaches latched so main loop will now pick it up
}
```

### Breach Detection and Response

**Source**: `Rover/fence.cpp:31-87`

```cpp
/**
 * @brief Process fence breaches and execute configured response actions
 * @details Implements distance-based response scaling and hierarchical action fallback
 * 
 * @warning Only processes breaches when vehicle is armed for safety
 * @note Uses AC_FENCE_GIVE_UP_DISTANCE (100m) threshold for response selection
 */
void Rover::fence_check()
```

### Fence Response Logic

```mermaid
flowchart TD
    A[Fence Breach Detected] --> B{Vehicle Armed?}
    B -->|No| C[Log Event, No Action]
    B -->|Yes| D{Action Configured?}
    
    D -->|No Action| C
    D -->|Action Set| E{Distance Check}
    
    E -->|≤ 100m from fence| F[Execute Configured Action]
    E -->|> 100m from fence| G[Force HOLD Mode]
    
    F --> H{Action Type}
    H -->|SmartRTL| I[Intelligent Return Path]
    H -->|RTL| J[Return to Launch]
    H -->|Hold| K[Stop Movement]
    H -->|SmartRTL_Hold| L[Try SmartRTL → Hold]
    H -->|Loiter_Hold| M[Try Loiter → Hold]
    H -->|Terminate| N[Emergency Disarm]
    
    I -->|Failed| J
    J -->|Failed| K
    L -->|SmartRTL Failed| K
    M -->|Loiter Failed| K
    
    C --> O[Continue Operation]
    G --> P[Emergency Hold]
    K --> Q[Stopped Safely]
    N --> R[System Shutdown]
```

### Fence Types and Configuration

**Supported Fence Types:**
- **Circular Fence**: Center point with radius-based boundary
- **Polygon Fence**: Complex multi-vertex boundaries  
- **Altitude Fence**: Maximum and minimum altitude limits
- **Inclusion Zones**: Areas where vehicle must remain
- **Exclusion Zones**: Areas vehicle must avoid

**Configuration Parameters:**
- `FENCE_ENABLE`: Fence system enable/disable
- `FENCE_ACTION`: Response action for breaches (0=None, 1=RTL, 2=Hold, 3=SmartRTL, etc.)
- `FENCE_RADIUS`: Circular fence radius (meters)
- `FENCE_ALT_MAX`: Maximum altitude limit
- `FENCE_MARGIN`: Safety margin around fence boundaries

### Fence Breach Recovery

**Distance-Based Response:**
- **Within 100m**: Execute configured fence action
- **Beyond 100m**: Force immediate HOLD mode for safety
- **Action Fallback**: SmartRTL → RTL → Hold → Terminate hierarchy

**Error Logging:**
```cpp
LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode(fence_breaches.new_breaches));
```

All fence events are logged with specific breach type codes for post-incident analysis.

## EKF Health Monitoring

**Source**: `Rover/ekf_check.cpp`

The Extended Kalman Filter (EKF) health monitoring system ensures navigation integrity and triggers failsafes when navigation becomes unreliable.

### EKF Variance Monitoring

**Source**: `Rover/ekf_check.cpp:25-84`

```cpp
/**
 * @brief EKF health monitoring and failsafe trigger system
 * @details Monitors navigation filter variance against configurable thresholds
 *          with hysteresis to prevent oscillating failsafe states
 * 
 * Called at 10Hz for continuous navigation health assessment
 * 
 * @warning EKF failsafe can disable position-dependent flight modes
 * @note Requires EKF origin to be set before monitoring begins
 */
void Rover::ekf_check()
{
    // exit immediately if ekf has no origin yet - this assumes the origin can never become unset
    Location temp_loc;
    if (!ahrs.get_origin(temp_loc)) {
        return;
    }

    // return immediately if motors are not armed, or ekf check is disabled
    if (!arming.is_armed() || (g.fs_ekf_thresh <= 0.0f)) {
        ekf_check_state.fail_count = 0;
        ekf_check_state.bad_variance = false;
        AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;
        failsafe_ekf_off_event();   // clear failsafe
        return;
    }
}
```

### Variance Threshold Analysis

**Source**: `Rover/ekf_check.cpp:87-126`

```cpp
/**
 * @brief Check if EKF variance values exceed safety thresholds
 * @details Analyzes position, velocity, and compass variances with optical flow consideration
 * 
 * @return true if EKF should be considered unreliable
 * 
 * @warning Requires at least 2 of 3 variance types to exceed threshold for failsafe trigger
 * @note Optical flow health affects velocity variance weighting
 */
bool Rover::ekf_over_threshold()
{
    // return false immediately if disabled
    if (g.fs_ekf_thresh <= 0.0f) {
        return false;
    }

    // use EKF to get variance
    float position_variance, vel_variance, height_variance, tas_variance;
    Vector3f mag_variance;
    ahrs.get_variances(vel_variance, position_variance, height_variance, mag_variance, tas_variance);

    // return true if two of compass, velocity and position variances are over the threshold
    uint8_t over_thresh_count = 0;
    if (mag_variance.length() >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }
    if (vel_variance >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }
    if (position_variance >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }

    bool optflow_healthy = false;
#if AP_OPTICALFLOW_ENABLED
    optflow_healthy = optflow.healthy();
#endif
    if (!optflow_healthy && (vel_variance >= (2.0f * g.fs_ekf_thresh))) {
        over_thresh_count += 2;
    } else if (vel_variance >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }
    
    if (over_thresh_count >= 2) {
        return true;
    }

    return !ekf_position_ok();
}
```

### EKF State Validation

**Source**: `Rover/ekf_check.cpp:128-147`

```cpp
/**
 * @brief Validate EKF position estimate quality and availability
 * @details Checks filter status flags for horizontal position accuracy
 * 
 * @return true if EKF position estimate is suitable for navigation
 * 
 * @warning Returns false if using DCM (no inertial nav) or in constant position mode
 * @note Different requirements for armed vs disarmed states
 */
bool Rover::ekf_position_ok()
{
    if (!ahrs.have_inertial_nav()) {
        // do not allow navigation with dcm position
        return false;
    }

    // get EKF filter status
    nav_filter_status filt_status;
    rover.ahrs.get_filter_status(filt_status);

    // if disarmed we accept a predicted horizontal absolute or relative position
    if (!arming.is_armed()) {
        return (filt_status.flags.horiz_pos_abs || filt_status.flags.pred_horiz_pos_abs || 
                filt_status.flags.horiz_pos_rel || filt_status.flags.pred_horiz_pos_rel);
    } else {
        // once armed we require a good absolute or relative position and EKF must not be in const_pos_mode
        return ((filt_status.flags.horiz_pos_abs || filt_status.flags.horiz_pos_rel) && 
                !filt_status.flags.const_pos_mode);
    }
}
```

### EKF Failsafe Actions

**Source**: `Rover/ekf_check.cpp:149-195`

```cpp
/**
 * @brief Execute EKF failsafe response based on configuration
 * @details Handles mode-dependent failsafe actions and logging
 * 
 * @warning Only affects modes that require position information
 * @note Configurable response: Disable, Report Only, or Hold mode
 */
void Rover::failsafe_ekf_event()
{
    // return immediately if ekf failsafe already triggered
    if (failsafe.ekf) {
        return;
    }

    // EKF failsafe event has occurred
    failsafe.ekf = true;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_OCCURRED);

    // does this mode require position?
    if (!control_mode->requires_position()) {
        return;
    }

    // take action based on fs_ekf_action parameter
    switch ((enum fs_ekf_action)g.fs_ekf_action.get()) {
        case FS_EKF_DISABLE:
            // do nothing
            return;
        case FS_EKF_REPORT_ONLY:
            break;
        case FS_EKF_HOLD:
        default:
            set_mode(mode_hold, ModeReason::EKF_FAILSAFE);
            break;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,"EKF failsafe");
}
```

### EKF Configuration Parameters

| Parameter | Function | Range | Default | Notes |
|-----------|----------|-------|---------|--------|
| `FS_EKF_THRESH` | Variance threshold for failsafe | 0.1-2.0 | 0.8 | Lower = more sensitive |
| `FS_EKF_ACTION` | EKF failsafe response | 0=Disable, 1=Hold, 2=Report | 1 | Hold recommended |
| `EKF_CHECK_ITERATIONS_MAX` | Consecutive bad readings required | 1-50 | 10 | 1 second at 10Hz |
| `EKF_CHECK_WARNING_TIME` | Warning message throttling | 1000-300000ms | 30000 | 30 second intervals |

### EKF Health Indicators

**Variance Types Monitored:**
- **Position Variance**: GPS/navigation position accuracy
- **Velocity Variance**: Speed and direction estimate quality  
- **Compass Variance**: Magnetic heading consistency
- **Height Variance**: Altitude estimation quality
- **True Airspeed Variance**: Speed estimate accuracy

**Filter Status Flags:**
- `horiz_pos_abs`: Absolute horizontal position available
- `horiz_pos_rel`: Relative horizontal position available  
- `pred_horiz_pos_abs`: Predicted absolute position available
- `pred_horiz_pos_rel`: Predicted relative position available
- `const_pos_mode`: Filter in constant position mode (unreliable)

## Pre-Arm Safety System

**Source**: `Rover/AP_Arming_Rover.cpp` and `Rover/AP_Arming_Rover.h`

The pre-arm safety system performs comprehensive validation before allowing vehicle arming, ensuring all critical systems are operational and properly configured.

### Arming System Architecture

**Source**: `Rover/AP_Arming_Rover.h:9-35`

```cpp
/**
 * @brief Rover-specific arming class extending base AP_Arming functionality
 * @details Implements vehicle-specific safety checks including RC calibration,
 *          GPS validation, motor checks, and parameter verification
 * 
 * Inherits from AP_Arming base class and adds rover-specific validation
 */
class AP_Arming_Rover : public AP_Arming
{
public:
    AP_Arming_Rover() : AP_Arming() { }

    bool pre_arm_checks(bool report) override;
    bool arm_checks(AP_Arming::Method method) override;
    bool rc_calibration_checks(const bool display_failure) override;
    bool gps_checks(bool display_failure) override;

    bool disarm(AP_Arming::Method method, bool do_disarm_checks=true) override;
    bool arm(AP_Arming::Method method, bool do_arming_checks=true) override;

    void update_soft_armed();

protected:
    // the following check functions do not call into AP_Arming
    bool oa_check(bool report);
    bool parameter_checks(bool report);
    bool mode_checks(bool report);
    bool motor_checks(bool report);
};
```

### RC Calibration Validation

**Source**: `Rover/AP_Arming_Rover.cpp:5-32`

```cpp
/**
 * @brief Validate RC channel calibration for safe manual control
 * @details Ensures steering and throttle channels have proper min/max calibration
 * 
 * @param display_failure Whether to display failure messages to GCS
 * @return true if RC calibration is acceptable
 * 
 * @warning Insufficient RC calibration can cause loss of control
 * @note Checks both steering (channel 1) and throttle (channel 3) channels
 */
bool AP_Arming_Rover::rc_calibration_checks(const bool display_failure)
{
    // set rc-checks to success if RC checks are disabled
    if (!check_enabled(Check::RC)) {
        return true;
    }

    const RC_Channel *channels[] = {
        rover.channel_steer,
        rover.channel_throttle
    };
    const char *channel_names[] = {"Steer", "Throttle"};

    for (uint8_t i= 0 ; i < ARRAY_SIZE(channels); i++) {
        const RC_Channel *channel = channels[i];
        const char *channel_name = channel_names[i];
        // check if radio has been calibrated
        if (channel->get_radio_min() > RC_Channel::RC_CALIB_MIN_LIMIT_PWM) {
            check_failed(Check::RC, display_failure, "%s radio min too high", channel_name);
            return false;
        }
        if (channel->get_radio_max() < RC_Channel::RC_CALIB_MAX_LIMIT_PWM) {
            check_failed(Check::RC, display_failure, "%s radio max too low", channel_name);
            return false;
        }
    }
    return AP_Arming::rc_calibration_checks(display_failure);
}
```

**RC Calibration Requirements:**
- **Minimum PWM**: Must be ≤ 1300μs for proper low-end calibration
- **Maximum PWM**: Must be ≥ 1700μs for proper high-end calibration
- **Channel Coverage**: Both steering and throttle channels validated
- **Safety Margin**: Ensures full control authority available

### GPS and Navigation Validation

**Source**: `Rover/AP_Arming_Rover.cpp:34-72`

```cpp
/**
 * @brief Comprehensive GPS and navigation system validation
 * @details Validates GPS lock, AHRS initialization, EKF health, and position estimates
 * 
 * @param display_failure Whether to display failure messages to GCS
 * @return true if GPS and navigation systems are ready
 * 
 * @warning Position-dependent modes require GPS lock and EKF health
 * @note Bypassed for modes that don't require position information
 */
bool AP_Arming_Rover::gps_checks(bool display_failure)
{
    if (!require_location &&
        !rover.control_mode->requires_position() &&
        !rover.control_mode->requires_velocity()) {
        // we don't care!
        return true;
    }

    // call parent gps checks
    if (!AP_Arming::gps_checks(display_failure)) {
        return false;
    }

    const AP_AHRS &ahrs = AP::ahrs();

    // always check if inertial nav has started and is ready
    char failure_msg[50] = {};
    if (!ahrs.pre_arm_check(true, failure_msg, sizeof(failure_msg))) {
        check_failed(display_failure, "AHRS: %s", failure_msg);
        return false;
    }

    // check for ekf failsafe
    if (rover.failsafe.ekf) {
        check_failed(display_failure, "EKF failsafe");
        return false;
    }

    // ensure position estimate is ok
    if (!rover.ekf_position_ok()) {
        // vehicle level position estimate checks
        check_failed(display_failure, "Need Position Estimate");
        return false;
    }

    return true;
}
```

### Comprehensive Pre-Arm Checks

**Source**: `Rover/AP_Arming_Rover.cpp:74-106`

```cpp
/**
 * @brief Execute complete pre-arm safety validation sequence
 * @details Comprehensive system validation including motor checks, parameter validation,
 *          object avoidance verification, and mode-specific requirements
 * 
 * @param report Whether to report failures to GCS
 * @return true if all pre-arm checks pass
 * 
 * @warning Vehicle cannot be armed until all checks pass
 * @note Special handling for sailboat configurations requiring wind sensor
 */
bool AP_Arming_Rover::pre_arm_checks(bool report)
{
    if (armed) {
        // if we are already armed then skip the checks
        return true;
    }

    if (!hal.scheduler->is_system_initialized()) {
        check_failed(report, "System not initialised");
        return false;
    }

    //are arming checks disabled?
    if (checks_to_perform == 0) {
        return mandatory_checks(report);
    }

    if (rover.g2.sailboat.sail_enabled() && !rover.g2.windvane.enabled()) {
        check_failed(report, "Sailing enabled with no WindVane");
        return false;
    }

    return (AP_Arming::pre_arm_checks(report)
            & motor_checks(report)
#if AP_OAPATHPLANNER_ENABLED
            & oa_check(report)
#endif
            & parameter_checks(report)
            & mode_checks(report));
}
```

### Motor System Validation

**Source**: `Rover/AP_Arming_Rover.cpp:231-247`

```cpp
/**
 * @brief Validate motor system readiness and configuration
 * @details Checks motor driver initialization and specialized motor types
 * 
 * @param report Whether to report failures to GCS
 * @return true if motor system is ready
 * 
 * @warning Motor failures can cause loss of control
 * @note Includes Torqeedo electric motor validation when enabled
 */
bool AP_Arming_Rover::motor_checks(bool report)
{
    bool ret = rover.g2.motors.pre_arm_check(report);

#if HAL_TORQEEDO_ENABLED
    char failure_msg[50] = {};
    AP_Torqeedo *torqeedo = AP_Torqeedo::get_singleton();
    if (torqeedo != nullptr) {
        if (!torqeedo->pre_arm_checks(failure_msg, ARRAY_SIZE(failure_msg))) {
            check_failed(report, "Torqeedo: %s", failure_msg);
            ret = false;
        }
    }
#endif

    return ret;
}
```

### Parameter Validation

**Source**: `Rover/AP_Arming_Rover.cpp:202-217`

```cpp
/**
 * @brief Validate critical parameter settings for safe operation
 * @details Ensures waypoint speed and other critical parameters are within safe ranges
 * 
 * @param report Whether to report failures to GCS
 * @return true if parameters are valid
 * 
 * @warning Invalid parameters can cause navigation failures
 * @note Currently validates WP_SPEED parameter for positive values
 */
bool AP_Arming_Rover::parameter_checks(bool report)
{
    // success if parameter checks are disabled
    if (!check_enabled(Check::PARAMETERS)) {
        return true;
    }

    // check waypoint speed is positive
    if (!is_positive(rover.g2.wp_nav.get_default_speed())) {
        check_failed(Check::PARAMETERS, report, "WP_SPEED too low");
        return false;
    }

    return true;
}
```

### Mode-Specific Arming Validation

**Source**: `Rover/AP_Arming_Rover.cpp:219-228`

```cpp
/**
 * @brief Validate current flight mode allows arming
 * @details Ensures vehicle is in appropriate mode for arming operation
 * 
 * @param report Whether to report failures to GCS
 * @return true if current mode allows arming
 * 
 * @warning Some modes (like RTL) should not allow arming
 * @note Mode-specific safety requirements enforced
 */
bool AP_Arming_Rover::mode_checks(bool report)
{
    //display failure if arming in this mode is not allowed
    if (!rover.control_mode->allows_arming()) {
        check_failed(report, "Mode not armable");
        return false;
    }
    return true;
}
```

### Arming Method Validation

**Source**: `Rover/AP_Arming_Rover.cpp:108-123`

```cpp
/**
 * @brief Validate arming method and mode compatibility
 * @details Ensures rudder arming is only attempted in appropriate modes
 * 
 * @param method Arming method (RUDDER, GCS, etc.)
 * @return true if arming method is valid for current mode
 * 
 * @warning Rudder arming limited to specific modes for safety
 * @note Prevents accidental arming in autonomous modes
 */
bool AP_Arming_Rover::arm_checks(AP_Arming::Method method)
{
    if (method == AP_Arming::Method::RUDDER) {
        // check if arming/disarming allowed from this mode
        if (!rover.control_mode->allows_arming_from_transmitter()) {
            check_failed(true, "Mode not rudder-armable");
            return false;
        }
    }

    //are arming checks disabled?
    if (checks_to_perform == 0) {
        return true;
    }
    return AP_Arming::arm_checks(method);
}
```

### Disarming Safety Logic

**Source**: `Rover/AP_Arming_Rover.cpp:163-186`

```cpp
/**
 * @brief Safe disarming with motor activity checks
 * @details Prevents rudder disarming while motors are active
 * 
 * @param method Disarming method (RUDDER, GCS, etc.)
 * @param do_disarm_checks Whether to perform disarm validation
 * @return true if disarming successful
 * 
 * @warning Rudder disarming blocked when motors active to prevent accidents
 * @note Mission reset in non-auto modes for clean state
 */
bool AP_Arming_Rover::disarm(const AP_Arming::Method method, bool do_disarm_checks)
{
    if (method == AP_Arming::Method::RUDDER) {
        if (rover.g2.motors.active()) {
            // can't emit a message here as full-rudder while driving
            // is not uncommon
            return false;
        }
    }

    if (!AP_Arming::disarm(method, do_disarm_checks)) {
        return false;
    }
    if (rover.control_mode != &rover.mode_auto) {
        // reset the mission on disarm if we are not in auto
        rover.mode_auto.mission.reset();
    }

    update_soft_armed();

    send_arm_disarm_statustext("Throttle disarmed");

    return true;
}
```

## Safety System Integration

### Multi-System Coordination

The safety systems work together through integrated monitoring and cascaded responses:

```mermaid
graph TB
    subgraph "Safety System Integration"
        A[Main Loop Monitoring<br/>1kHz Timer Interrupt]
        B[Failsafe Framework<br/>Multi-condition Management]
        C[Pre-Arm Validation<br/>System Readiness]
        D[Real-time Monitoring<br/>Continuous Health Checks]
    end
    
    subgraph "Detection Systems"
        E[Radio Failsafe<br/>RC Signal Loss]
        F[Battery Monitor<br/>Power System Health]
        G[Crash Detection<br/>Impact & Attitude]
        H[EKF Health Check<br/>Navigation Integrity]
        I[Fence Monitoring<br/>Boundary Enforcement]
        J[GCS Heartbeat<br/>Communication Health]
    end
    
    subgraph "Response Actions"
        K[Continue Mission<br/>Autonomous Operation]
        L[SmartRTL<br/>Intelligent Return]
        M[RTL<br/>Return to Launch]
        N[Hold<br/>Stop Movement]
        O[Loiter<br/>Circle Position]  
        P[Terminate<br/>Emergency Disarm]
    end
    
    A --> B
    B --> D
    C --> B
    
    E --> B
    F --> B
    G --> B
    H --> B
    I --> B
    J --> B
    
    B --> K
    B --> L
    B --> M
    B --> N
    B --> O
    B --> P
    
    L --> M
    M --> N
    L --> N
    O --> N

    style A fill:#ffebee
    style B fill:#e3f2fd
    style C fill:#e8f5e8
    style D fill:#fff3e0
```

### Safety System Priorities

**Priority Hierarchy:**
1. **CPU Failsafe**: Immediate disarm for main loop lockup (200ms timeout)
2. **Crash Detection**: Emergency stop for collision/impact (2 second confirmation)
3. **Battery Critical**: Power system protection (voltage/capacity thresholds)
4. **EKF Failsafe**: Navigation integrity protection (variance monitoring)
5. **Fence Breach**: Boundary enforcement (distance-based response)
6. **Radio/GCS Loss**: Communication failsafe (configurable timeout)

### Error Logging and Analysis

All safety events are comprehensively logged for post-incident analysis:

```cpp
// Example logging calls from safety systems
LOGGER_WRITE_ERROR(LogErrorSubsystem::CRASH_CHECK, LogErrorCode::CRASH_CHECK_CRASH);
LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode::ERROR_RESOLVED);
LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_BAD_VARIANCE);
LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_OCCURRED);
```

**Log Analysis Categories:**
- **Error Subsystem**: Identifies which safety system triggered
- **Error Code**: Specific failure condition or resolution
- **Timestamp**: Precise timing for event correlation
- **System State**: Vehicle mode, position, and sensor status

### Configuration Guidelines

**Conservative Settings (High Safety):**
```
# Failsafe timeouts
FS_TIMEOUT = 2.0         # Shorter radio timeout
FS_EKF_THRESH = 0.6      # Lower EKF threshold
FS_ACTION = 2            # Hold mode for safety

# Crash detection
FS_CRASH_CHECK = 2       # Hold and disarm
CRASH_ANGLE = 25         # Conservative angle limit

# Battery protection  
BATT_LOW_VOLT = 11.0     # Higher low voltage
BATT_CRT_VOLT = 10.5     # Higher critical voltage
```

**Performance Settings (Moderate Safety):**
```
# Failsafe timeouts
FS_TIMEOUT = 3.0         # Standard radio timeout
FS_EKF_THRESH = 0.8      # Standard EKF threshold
FS_ACTION = 1            # RTL for recovery

# Crash detection
FS_CRASH_CHECK = 1       # Hold only
CRASH_ANGLE = 35         # Moderate angle limit

# Battery protection
BATT_LOW_VOLT = 10.5     # Standard low voltage
BATT_CRT_VOLT = 10.0     # Standard critical voltage
```

### Emergency Response Procedures

**Immediate Actions Required:**
1. **Monitor Vehicle Status**: Use GCS telemetry for real-time assessment
2. **Evaluate Safety Condition**: Determine if manual intervention required
3. **Execute Recovery**: Switch to manual mode if safe to do so
4. **Document Incident**: Preserve logs and system state for analysis

**Recovery Mode Selection:**
- **Manual Mode**: Direct pilot control for immediate recovery
- **Hold Mode**: Safe stop for assessment and planning
- **RTL Mode**: Automated return when GPS navigation reliable
- **Guided Mode**: External control for complex recovery scenarios

This comprehensive safety system documentation provides complete coverage of all ArduPilot Rover safety mechanisms, failure mode analysis, and recovery procedures. The multi-layer protection ensures safe operation across diverse ground vehicle applications while maintaining the flexibility needed for various operational scenarios.

**Source References:**
- `Rover/failsafe.cpp` - Core failsafe framework and multi-system failure handling
- `Rover/crash_check.cpp` - Collision detection system with angle and velocity monitoring  
- `Rover/fence.cpp` - Geofencing system with boundary enforcement and breach response
- `Rover/ekf_check.cpp` - EKF health monitoring and navigation integrity validation
- `Rover/AP_Arming_Rover.cpp` - Comprehensive pre-arm safety checks and validation procedures
- `Rover/AP_Arming_Rover.h` - Arming system interface definitions and safety check declarations