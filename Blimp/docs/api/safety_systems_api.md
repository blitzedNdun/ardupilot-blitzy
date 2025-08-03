# Blimp Safety Systems API Documentation

## Overview

The Blimp safety systems provide comprehensive safety validation, arming control, and failsafe mechanisms designed to ensure safe operation of autonomous blimp vehicles. This document details the complete API for the AP_Arming_Blimp class and associated failsafe systems, with special attention to safety-critical code paths and recovery procedures.

**Source Files:**
- `Blimp/AP_Arming_Blimp.h` - Class definitions and interface declarations
- `Blimp/AP_Arming_Blimp.cpp` - Core arming and pre-arm check implementations
- `Blimp/failsafe.cpp` - Main loop failsafe and watchdog mechanisms
- `Blimp/ekf_check.cpp` - Extended Kalman Filter health monitoring
- `Blimp/events.cpp` - Failsafe event handling and response coordination

## Table of Contents

1. [AP_Arming_Blimp Class API](#ap_arming_blimp-class-api)
2. [Pre-arm Check System](#pre-arm-check-system)
3. [Arming and Disarming Procedures](#arming-and-disarming-procedures)
4. [Failsafe Systems](#failsafe-systems)
5. [EKF Health Monitoring](#ekf-health-monitoring)
6. [Failsafe State Machines](#failsafe-state-machines)
7. [Error Handling and Recovery](#error-handling-and-recovery)
8. [Safety-Critical Usage Examples](#safety-critical-usage-examples)

---

## AP_Arming_Blimp Class API

The `AP_Arming_Blimp` class extends the base `AP_Arming` class with blimp-specific safety checks and validation procedures.

### Class Declaration

```cpp
/**
 * @brief Blimp-specific arming and safety validation system
 * 
 * @details Extends AP_Arming with blimp-specific pre-arm checks, motor validation,
 *          and safety interlocks. Implements comprehensive pre-flight validation
 *          including sensor health, parameter consistency, and system readiness.
 * 
 * @warning This class manages safety-critical vehicle arming procedures.
 *          Improper use can result in unsafe vehicle operation or crashes.
 * 
 * @note Default configuration requires minimum PWM signal (Required::YES_MIN_PWM)
 *       for enhanced safety during development and testing phases.
 */
class AP_Arming_Blimp : public AP_Arming
{
public:
    friend class Blimp;
    friend class ToyMode;

    /**
     * @brief Constructor with safety-first default configuration
     * 
     * @details Initializes arming system with Required::YES_MIN_PWM as default,
     *          ensuring minimum PWM signal validation for motor arming procedures.
     *          This conservative default enhances safety during initial setup.
     */
    AP_Arming_Blimp();

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Arming_Blimp);
```

### Public Interface Methods

#### RC Calibration Validation

```cpp
/**
 * @brief Validates RC transmitter calibration and configuration
 * 
 * @param[in] display_failure Whether to display failure messages to user
 * 
 * @return true if RC calibration passes validation, false otherwise
 * 
 * @details Currently implements pass-through validation for blimp operations.
 *          Future implementations may include stick range validation and
 *          failsafe PWM value verification.
 * 
 * @note For blimp operations, RC calibration is less critical than for
 *       other vehicle types due to simplified control requirements.
 */
bool rc_calibration_checks(bool display_failure) override;
```

#### Vehicle Arming Control

```cpp
/**
 * @brief Arms the vehicle after comprehensive safety validation
 * 
 * @param[in] method Arming method (RC, GCS, etc.)
 * @param[in] do_arming_checks Whether to perform pre-arm validation
 * 
 * @return true if arming successful, false if safety checks fail
 * 
 * @details Performs complete arming sequence including:
 *          - Pre-arm safety validation
 *          - Motor initialization and testing
 *          - EKF attitude verification
 *          - Home position management
 *          - Flight mode logging
 * 
 * @warning Arming enables motor control. Ensure clear flight area and
 *          proper operator positioning before attempting to arm.
 * 
 * @note Arming process includes protection against recursive calls and
 *       comprehensive logging for safety analysis.
 * 
 * @code
 * // Example: Safe arming procedure
 * if (arming.pre_arm_checks(true)) {
 *     if (arming.arm(AP_Arming::Method::MAVLINK, true)) {
 *         // Vehicle successfully armed
 *         gcs().send_text(MAV_SEVERITY_INFO, "Vehicle armed successfully");
 *     } else {
 *         gcs().send_text(MAV_SEVERITY_ERROR, "Arming failed - check pre-arm");
 *     }
 * }
 * @endcode
 */
bool arm(AP_Arming::Method method, bool do_arming_checks=true) override;

/**
 * @brief Disarms the vehicle with safety validation
 * 
 * @param[in] method Disarming method (RC, GCS, failsafe, etc.)
 * @param[in] do_disarm_checks Whether to perform disarm validation
 * 
 * @return true if disarming successful, false if validation fails
 * 
 * @details Comprehensive disarming sequence including:
 *          - Method-specific validation (e.g., rudder disarm requires landing)
 *          - Motor shutdown procedures
 *          - Compass offset learning (if enabled)
 *          - System state cleanup
 *          - Logging shutdown procedures
 * 
 * @warning For RUDDER method disarming, vehicle must be in manual throttle
 *          mode and landed (land_complete = true) for safety.
 * 
 * @note Disarming automatically saves learned compass offsets from EKF
 *       when compass learning is enabled and configured properly.
 */
bool disarm(AP_Arming::Method method, bool do_disarm_checks=true) override;
```

---

## Pre-arm Check System

The pre-arm check system provides comprehensive validation of all vehicle subsystems before allowing motor arming.

### Pre-arm Check Architecture

```cpp
/**
 * @brief Main pre-arm check coordinator
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if all pre-arm checks pass, false otherwise
 * 
 * @details Coordinates execution of all pre-arm validation procedures:
 *          - System initialization verification
 *          - Motor interlock conflict detection
 *          - Parameter validation
 *          - Fence boundary checks (if enabled)
 *          - Motor system validation
 *          - GCS failsafe status
 *          - Altitude estimation validation
 *          - Base class pre-arm checks
 * 
 * @warning Pre-arm checks are the primary safety gate preventing dangerous
 *          vehicle operation. All failures must be resolved before flight.
 * 
 * @note If ARMING_CHECK parameter is zero, only mandatory checks are performed.
 */
bool pre_arm_checks(bool display_failure) override;

/**
 * @brief Executes the actual pre-arm validation logic
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if validation passes, false otherwise
 * 
 * @details Internal implementation performing comprehensive checks:
 * 
 * **Critical Safety Validations:**
 * - System initialization state verification
 * - Motor interlock/E-Stop conflict detection
 * - Parameter consistency validation
 * - Geofence configuration (if AP_FENCE_ENABLED)
 * - Motor system readiness
 * - GCS communication health
 * - Altitude estimation capability
 * 
 * @warning Motor interlock and Emergency Stop switches cannot be configured
 *          simultaneously - this creates unsafe operational conflicts.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:12-48`
 */
bool run_pre_arm_checks(bool display_failure);
```

### Mandatory Check System

```cpp
/**
 * @brief Mandatory checks that cannot be bypassed
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if mandatory checks pass, false otherwise
 * 
 * @details Performs safety-critical checks that run even when ARMING_CHECK
 *          is disabled or arming is forced:
 *          - GPS/position estimation validation
 *          - Altitude estimation verification
 *          - Base class mandatory checks
 * 
 * @warning These checks cannot be disabled and represent minimum safety
 *          requirements for vehicle operation. Failures indicate serious
 *          system problems requiring immediate attention.
 * 
 * @note Updates AP_Notify GPS check flag for ground station display.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:270-282`
 */
bool mandatory_checks(bool display_failure) override;
```

### Sensor Validation Checks

#### Inertial Navigation System Validation

```cpp
/**
 * @brief Validates IMU and inertial navigation system health
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if INS checks pass, false otherwise
 * 
 * @details Performs comprehensive IMU validation including:
 *          - Base class INS health checks (sensor calibration, bias stability)
 *          - EKF attitude estimation validation
 *          - Gyroscope bias verification
 * 
 * @warning Poor EKF attitude estimation often indicates gyroscope bias
 *          problems that can cause unstable flight behavior.
 * 
 * @note EKF attitude validation is critical for blimp stability control
 *       and requires clean IMU data with acceptable noise levels.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:74-88`
 */
bool ins_checks(bool display_failure) override;

/**
 * @brief Validates EKF attitude estimation quality
 * 
 * @return true if EKF attitude is valid, false otherwise
 * 
 * @details Checks AHRS attitude validity status to ensure EKF can provide
 *          reliable attitude estimates for flight control systems.
 * 
 * @warning Invalid EKF attitude will cause unstable or dangerous flight
 *          behavior. Do not attempt flight with attitude estimation failures.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:196-199`
 */
bool pre_arm_ekf_attitude_check();
```

#### GPS and Position System Validation

```cpp
/**
 * @brief Comprehensive GPS and position estimation validation
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if GPS checks pass, false otherwise
 * 
 * @details Multi-stage GPS validation process:
 *          1. Mandatory GPS checks (always required)
 *          2. Flight mode GPS requirement assessment
 *          3. GPS quality validation (HDOP threshold)
 *          4. Base class GPS health verification
 * 
 * @warning High GPS HDOP (Horizontal Dilution of Precision) indicates
 *          poor satellite geometry and reduced position accuracy.
 * 
 * @note Updates AP_Notify GPS check flag for ground station status display.
 *       Non-GPS modes may skip detailed GPS validation.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:153-193`
 */
bool gps_checks(bool display_failure) override;

/**
 * @brief Mandatory GPS checks that cannot be bypassed
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if mandatory GPS validation passes, false otherwise
 * 
 * @details Essential GPS validation including:
 *          - AHRS pre-arm status verification
 *          - Flight mode GPS requirement assessment
 *          - Position estimation availability
 *          - GPS glitch detection via EKF filter status
 * 
 * @warning GPS glitching detected by EKF indicates unreliable position
 *          data that can cause navigation failures or flyaways.
 * 
 * @note For GPS-dependent flight modes, position estimation must be
 *       available and reliable before arming is permitted.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:202-237`
 */
bool mandatory_gps_checks(bool display_failure);
```

#### Barometer and Altitude System Validation

```cpp
/**
 * @brief Validates barometer and altitude estimation systems
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if barometer checks pass, false otherwise
 * 
 * @details Comprehensive barometer validation including:
 *          - Base class barometer health checks
 *          - Altitude disparity validation between barometer and inertial nav
 *          - EKF absolute vs relative height mode assessment
 * 
 * @warning Altitude disparity >PREARM_MAX_ALT_DISPARITY_CM indicates
 *          sensor disagreement that can cause altitude control problems.
 * 
 * @note Altitude disparity check only applies when EKF operates in absolute
 *       position mode - relative height modes expect barometer/EKF differences.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:50-72`
 */
bool barometer_checks(bool display_failure) override;

/**
 * @brief Validates altitude estimation capability for flight modes
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if altitude estimation is adequate, false otherwise
 * 
 * @details Ensures altitude estimation meets flight mode requirements:
 *          - Manual throttle modes: altitude estimation optional
 *          - Automatic modes: reliable altitude estimation required
 * 
 * @warning Automatic flight modes without altitude estimation can result
 *          in uncontrolled altitude changes or ground collisions.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:250-259`
 */
bool alt_checks(bool display_failure);
```

### System Configuration Validation

#### Power System Validation

```cpp
/**
 * @brief Validates power system health and battery status
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if power system checks pass, false otherwise
 * 
 * @details Comprehensive power system validation:
 *          - Base class board voltage verification
 *          - Battery failsafe status checking
 *          - Battery health and capacity assessment
 * 
 * @warning Battery failsafe active indicates critically low battery levels
 *          that can cause sudden power loss and vehicle crash.
 * 
 * @note Battery checks include voltage, current, and capacity monitoring
 *       with configurable warning and critical thresholds.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:90-110`
 */
bool board_voltage_checks(bool display_failure) override;
```

#### Parameter Configuration Validation

```cpp
/**
 * @brief Validates critical parameter configuration
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if parameter validation passes, false otherwise
 * 
 * @details Parameter consistency validation including:
 *          - Failsafe throttle value validation
 *          - RC PWM range verification
 *          - Safety margin enforcement
 * 
 * @warning Invalid failsafe throttle configuration can prevent proper
 *          failsafe activation during radio link loss.
 * 
 * **Critical Parameter Requirements:**
 * - FS_THR_VALUE must be >910 PWM (above PPM encoder loss-of-signal)
 * - RC throttle minimum must be >FS_THR_VALUE+10 (safety margin)
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:112-128`
 */
bool parameter_checks(bool display_failure);
```

#### Motor System Validation

```cpp
/**
 * @brief Validates motor configuration and initialization
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if motor checks pass, false otherwise
 * 
 * @details Motor system validation including:
 *          - Motor initialization status verification
 *          - Firmware compatibility confirmation
 *          - Frame class parameter validation
 * 
 * @warning Failed motor initialization indicates firmware/hardware
 *          incompatibility that prevents safe motor control.
 * 
 * @note Motor initialization depends on proper FRAME_CLASS configuration
 *       matching the connected motor hardware and mixing algorithms.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:130-145`
 */
bool motor_checks(bool display_failure);
```

#### Communication System Validation

```cpp
/**
 * @brief Validates Ground Control Station communication health
 * 
 * @param[in] display_failure Whether to display failure messages
 * 
 * @return true if GCS communication is healthy, false otherwise
 * 
 * @details Verifies GCS failsafe is not active, indicating healthy
 *          communication link with ground control station.
 * 
 * @warning Active GCS failsafe indicates communication problems that
 *          can prevent emergency manual override or mission abort.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:240-247`
 */
bool gcs_failsafe_check(bool display_failure);
```

---

## Arming and Disarming Procedures

### Arming Sequence Implementation

The arming sequence implements a comprehensive safety-first approach with multiple validation stages:

```cpp
/**
 * @brief Complete vehicle arming implementation with safety interlocks
 * 
 * @param[in] method Arming method (MAVLINK, RC, etc.)
 * @param[in] do_arming_checks Enable pre-arm validation
 * 
 * @return true if arming successful, false if safety validation fails
 * 
 * @details Multi-stage arming process:
 * 
 * **Stage 1: Entry Validation**
 * - Recursive call protection (prevents re-entry during arming)
 * - Already-armed status check
 * 
 * **Stage 2: Safety Validation**
 * - Complete pre-arm check execution
 * - Base class arming validation
 * 
 * **Stage 3: System Preparation**
 * - Logger vehicle armed state update
 * - AP_Notify armed flag setting
 * - Multiple notification updates for message delivery
 * 
 * **Stage 4: Navigation Initialization**
 * - Initial bearing capture for navigation reference
 * - Home position management (set or reset)
 * - EKF altitude datum configuration
 * 
 * **Stage 5: Motor Activation**
 * - Hardware soft-armed flag setting
 * - Motor armed state activation
 * - Flight mode logging
 * 
 * **Stage 6: Post-Arming Setup**
 * - Performance monitoring reset
 * - Arming timestamp recording
 * - Arming delay period initialization
 * 
 * @warning Arming enables full motor control authority. Ensure appropriate
 *          safety measures including clear flight area and operator positioning.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:290-371`
 */
```

### Disarming Sequence Implementation

```cpp
/**
 * @brief Safe vehicle disarming with system cleanup
 * 
 * @param[in] method Disarming method (RUDDER, MAVLINK, failsafe, etc.)
 * @param[in] do_disarm_checks Enable disarm validation
 * 
 * @return true if disarming successful, false if validation fails
 * 
 * @details Comprehensive disarming sequence:
 * 
 * **Stage 1: Status Validation**
 * - Already-disarmed status check
 * - Method-specific safety validation
 * 
 * **Stage 2: Method-Specific Checks**
 * - RUDDER method: Requires manual throttle mode AND landed status
 * - Other methods: Base class validation
 * 
 * **Stage 3: System Cleanup**
 * - Status message transmission
 * - Compass offset learning (if enabled)
 * - EKF compass offset integration
 * 
 * **Stage 4: Motor Shutdown**
 * - Motor disarm command execution
 * - Logger disarmed state update
 * - Hardware soft-armed flag clearing
 * 
 * **Stage 5: State Reset**
 * - Arming delay flag clearing
 * - System state normalization
 * 
 * @warning RUDDER disarming requires both manual throttle mode AND
 *          land_complete status to prevent accidental disarming during flight.
 * 
 * @note Compass offset learning automatically saves EKF-learned compass
 *       offsets when properly configured with LearnType::COPY_FROM_EKF.
 * 
 * Source: `Blimp/AP_Arming_Blimp.cpp:374-418`
 */
```

---

## Failsafe Systems

The Blimp implements multiple independent failsafe systems to ensure safe operation during various failure scenarios.

### Main Loop Failsafe System

```cpp
/**
 * @brief Main loop watchdog failsafe system
 * 
 * @details Critical safety system monitoring main loop execution timing
 *          to detect software lockups or excessive loop delays that could
 *          compromise vehicle control.
 * 
 * **Operation Principle:**
 * - Called from 1kHz timer interrupt (hardware-level monitoring)
 * - Monitors scheduler tick progression for main loop health
 * - Implements progressive response to detected failures
 * 
 * **Failure Detection:**
 * - >2 seconds without main loop execution triggers failsafe
 * - Scheduler tick comparison detects frozen main loop
 * - Hardware timer ensures monitoring continues during software failures
 * 
 * **Response Actions:**
 * 1. **Initial Response (2s delay):** Motor output minimum, logging enabled
 * 2. **Progressive Response (1s intervals):** Complete motor disarm
 * 3. **Continuous Monitoring:** Automatic recovery when loop resumes
 * 
 * @warning Main loop failsafe indicates serious software or hardware
 *          problems that compromise vehicle safety. Immediate manual
 *          intervention may be required.
 * 
 * Source: `Blimp/failsafe.cpp:10-73`
 */

/**
 * @brief Enable main loop failsafe monitoring
 * 
 * @details Activates hardware-based main loop monitoring with current
 *          timestamp initialization for baseline timing reference.
 * 
 * @note Called during normal system initialization after bootup sequence.
 */
void failsafe_enable();

/**
 * @brief Temporarily disable failsafe monitoring
 * 
 * @details Disables main loop monitoring during known delay periods
 *          such as firmware updates, calibration procedures, or
 *          intentional blocking operations.
 * 
 * @warning Only disable during controlled operations with known duration.
 *          Extended disable periods compromise safety monitoring.
 */
void failsafe_disable();

/**
 * @brief Main loop failsafe monitoring implementation
 * 
 * @details Called from hardware timer interrupt at 1kHz frequency:
 * 
 * **Monitoring Logic:**
 * - Compare current scheduler ticks with previous values
 * - Track timestamp progression for timing analysis
 * - Detect loop execution stalls or excessive delays
 * 
 * **Progressive Response Stages:**
 * 1. **Normal Operation:** Continuous tick progression monitoring
 * 2. **Warning State:** 2-second delay detected, motor output reduction
 * 3. **Failsafe State:** Motor disarm every second until recovery
 * 4. **Recovery:** Automatic normal operation resume
 * 
 * @note Hardware timer interrupt ensures monitoring continues even
 *       during main loop failures or software crashes.
 * 
 * Source: `Blimp/failsafe.cpp:35-73`
 */
void failsafe_check();
```

### Radio Communication Failsafe

```cpp
/**
 * @brief Radio communication failsafe event handler
 * 
 * @details Responds to RC transmitter signal loss with configurable actions
 *          based on flight phase, battery status, and system configuration.
 * 
 * **Trigger Conditions:**
 * - RC signal completely lost for configured timeout period
 * - RC signal quality below acceptable threshold
 * - Throttle channel below failsafe trigger value
 * 
 * **Response Priority Logic:**
 * 1. **Ground Operations:** Immediate disarm if vehicle on ground
 * 2. **Critical Battery:** Continue landing if battery failsafe active
 * 3. **Landing Phase:** Continue landing if FS_OPTIONS configured
 * 4. **Flight Operations:** Execute configured failsafe action
 * 
 * **Configurable Actions (FS_THR_ENABLE parameter):**
 * - FS_THR_DISABLED: No automatic response (manual recovery required)
 * - FS_THR_ENABLED_ALWAYS_LAND: Automatic landing sequence
 * 
 * @warning Radio failsafe during flight requires immediate pilot awareness
 *          and potential manual intervention to prevent loss of vehicle.
 * 
 * Source: `Blimp/events.cpp:15-55`
 */
void failsafe_radio_on_event();

/**
 * @brief Radio communication recovery event handler
 * 
 * @details Processes radio signal restoration with appropriate logging
 *          and user notification. Does not automatically change flight
 *          modes - pilot retains control authority for recovery decisions.
 * 
 * @note Pilot can immediately override flight controls and change modes
 *       after radio signal recovery without additional safety interlocks.
 * 
 * Source: `Blimp/events.cpp:58-64`
 */
void failsafe_radio_off_event();
```

### Battery Power Failsafe

```cpp
/**
 * @brief Battery failsafe event handler for power emergencies
 * 
 * @param[in] type_str Human-readable description of battery type/condition
 * @param[in] action Configured failsafe response action
 * 
 * @details Handles battery voltage, current, or capacity failsafe conditions
 *          with priority-based response logic considering flight phase
 *          and system configuration.
 * 
 * **Failsafe Triggers:**
 * - Battery voltage below BATT_LOW_VOLT threshold
 * - Battery voltage below BATT_CRT_VOLT critical threshold
 * - Remaining capacity below BATT_LOW_MAH threshold
 * - Current draw exceeding BATT_CRT_MAH emergency threshold
 * 
 * **Response Priority Logic:**
 * 1. **Ground Operations:** Immediate disarm to prevent damage
 * 2. **Landing Phase:** Continue landing if FS_OPTIONS configured
 * 3. **Flight Operations:** Execute configured battery failsafe action
 * 
 * **Configurable Actions (BATT_FS_XXX_ACT parameters):**
 * - Failsafe_Action_None: Warning only, no automatic response
 * - Failsafe_Action_Land: Immediate autonomous landing
 * - Failsafe_Action_Terminate: Emergency motor cutoff
 * 
 * @warning Battery failsafe indicates imminent power loss. Continued
 *          flight may result in sudden power failure and crash.
 * 
 * Source: `Blimp/events.cpp:66-90`
 */
void handle_battery_failsafe(const char *type_str, const int8_t action);
```

### Ground Control Station Failsafe

```cpp
/**
 * @brief GCS communication monitoring and failsafe management
 * 
 * @details Monitors MAVLink heartbeat messages from ground control station
 *          to detect communication failures and execute appropriate responses.
 * 
 * **Monitoring Implementation:**
 * - Tracks last GCS heartbeat timestamp from configured system ID
 * - Compares elapsed time against FS_GCS_TIMEOUT parameter
 * - Implements hysteresis for failsafe activation/deactivation
 * 
 * **State Transition Logic:**
 * - **Recovery:** GCS contact restored within timeout → clear failsafe
 * - **Maintenance:** Communication healthy → no action required
 * - **Persistence:** Already in failsafe → maintain current state
 * - **Activation:** Communication timeout → trigger failsafe response
 * 
 * **Response Actions:**
 * - Sets internal GCS failsafe flag for system awareness
 * - Immediately disarms vehicle to prevent uncontrolled flight
 * - Logs failsafe event for post-flight analysis
 * 
 * @warning GCS failsafe disarms the vehicle to prevent loss of control
 *          during communication failures. Recovery requires manual intervention.
 * 
 * @note Failsafe only monitors heartbeat from GCS system ID configured
 *       in gcs().sysid_mygcs() - other MAVLink systems are ignored.
 * 
 * Source: `Blimp/events.cpp:92-126`
 */
void failsafe_gcs_check();

/**
 * @brief Determines if vehicle should disarm during failsafe conditions
 * 
 * @return true if immediate disarm required, false if flight continuation allowed
 * 
 * @details Safety logic for failsafe response decisions:
 * 
 * **Immediate Disarm Conditions:**
 * - Vehicle in arming delay period (ap.in_arming_delay)
 * - Vehicle landed in manual mode (ap.land_complete)
 * 
 * **Flight Continuation Conditions:**
 * - Automatic flight modes with valid navigation
 * - Non-manual modes with active flight operations
 * 
 * @note Conservative approach prioritizes safety by disarming when
 *       flight continuation may be unsafe or unnecessary.
 * 
 * Source: `Blimp/events.cpp:128-140`
 */
bool should_disarm_on_failsafe();

/**
 * @brief Execute configured failsafe action with appropriate mode changes
 * 
 * @param[in] action Configured failsafe response action
 * @param[in] reason Reason code for mode change logging
 * 
 * @details Implements failsafe action execution:
 * 
 * **Action Types:**
 * - Failsafe_Action_None: No automatic response (logging only)
 * - Failsafe_Action_Land: Switch to autonomous landing mode
 * - Failsafe_Action_Terminate: Immediate motor disarm
 * 
 * @warning Failsafe_Action_Terminate immediately cuts motor power
 *          and should only be used for extreme emergency situations.
 * 
 * Source: `Blimp/events.cpp:143-158`
 */
void do_failsafe_action(Failsafe_Action action, ModeReason reason);
```

### GPS Signal Monitoring

```cpp
/**
 * @brief GPS signal quality monitoring and glitch detection
 * 
 * @details Monitors GPS signal health through AHRS filter status to detect
 *          and respond to GPS glitches that could cause navigation failures.
 * 
 * **Detection Method:**
 * - Queries AHRS GPS glitching status flag
 * - Detects transitions between healthy/glitching states
 * - Provides immediate notification of GPS health changes
 * 
 * **Response Actions:**
 * - GPS glitch detected: Log error, send critical GCS message
 * - GPS glitch cleared: Log resolution, send recovery notification
 * - Update AP_Notify flags for ground station status display
 * 
 * @warning GPS glitches can cause navigation errors, flyaways, or loss
 *          of position control. Monitor vehicle behavior closely during
 *          GPS glitch conditions.
 * 
 * @note GPS glitch detection is implemented within AHRS/EKF systems
 *       using multi-receiver consistency checks and innovation analysis.
 * 
 * Source: `Blimp/events.cpp:161-177`
 */
void gpsglitch_check();
```

---

## EKF Health Monitoring

The Extended Kalman Filter (EKF) health monitoring system provides comprehensive validation of navigation filter performance and automatic failsafe responses.

### EKF Variance Monitoring

```cpp
/**
 * @brief Extended Kalman Filter variance monitoring and failsafe system
 * 
 * @details Continuously monitors EKF estimation variances to detect
 *          navigation failures and trigger appropriate safety responses.
 *          Called at 10Hz for balance between responsiveness and stability.
 * 
 * **Monitoring Parameters:**
 * - Position variance threshold (FS_EKF_THRESH parameter)
 * - Velocity variance analysis with optical flow consideration
 * - Compass/magnetometer variance evaluation
 * - Navigation capability assessment
 * 
 * **Failure Detection Logic:**
 * - EKF_CHECK_ITERATIONS_MAX consecutive failures required (10 iterations = 1 second)
 * - Multiple variance types must exceed thresholds simultaneously
 * - Navigation capability must be maintained for healthy operation
 * 
 * **Progressive Response System:**
 * 1. **Early Warning (8 iterations):** Request EKF yaw reset if possible
 * 2. **Final Warning (9 iterations):** Attempt EKF lane switching
 * 3. **Failsafe Activation (10 iterations):** Execute configured response
 * 
 * **Recovery Monitoring:**
 * - Automatic variance reduction detection
 * - Progressive counter reduction for stable operation
 * - Complete failsafe clearance when variances normalize
 * 
 * @warning EKF failsafe indicates serious navigation estimation problems
 *          that can cause flyaways, crashes, or loss of position control.
 * 
 * Source: `Blimp/ekf_check.cpp:29-100`
 */
void ekf_check();

/**
 * @brief EKF variance threshold evaluation
 * 
 * @return true if EKF variances exceed safety thresholds, false otherwise
 * 
 * @details Comprehensive variance analysis including:
 * 
 * **Variance Sources:**
 * - Position variance from EKF state estimation
 * - Velocity variance with optical flow health consideration
 * - Magnetometer variance (maximum of X, Y, Z components)
 * - True airspeed variance assessment
 * 
 * **Threshold Logic:**
 * - Individual variances compared against FS_EKF_THRESH parameter
 * - Velocity variance double-threshold for optical flow systems
 * - Multi-parameter failure requirement for robustness
 * 
 * **Failure Criteria:**
 * - Two or more variance types exceed threshold, OR
 * - Position variance + one other variance exceed threshold, OR
 * - Velocity variance exceeds double threshold (optical flow failure)
 * 
 * @note Optical flow health status modifies velocity variance evaluation
 *       to account for different failure modes in vision-based navigation.
 * 
 * Source: `Blimp/ekf_check.cpp:103-135`
 */
bool ekf_over_threshold();
```

### EKF Failsafe Response System

```cpp
/**
 * @brief EKF failsafe event handler and response coordinator
 * 
 * @details Executes appropriate failsafe responses when EKF variance
 *          monitoring detects navigation estimation failures.
 * 
 * **Entry Conditions:**
 * - EKF variance monitoring triggers failsafe state
 * - Navigation estimation quality below safety thresholds
 * - Consecutive failure count exceeds EKF_CHECK_ITERATIONS_MAX
 * 
 * **Response Logic:**
 * 1. **Mode Assessment:** Check if current flight mode requires GPS/position
 * 2. **Action Selection:** Based on FS_EKF_ACTION parameter configuration
 * 3. **Failsafe Execution:** Transition to appropriate safe flight mode
 * 4. **Status Updates:** Set failsafe flags and log events
 * 
 * **Configurable Actions:**
 * - FS_EKF_ACTION_LAND: Switch to autonomous landing mode
 * - FS_EKF_ACTION_LAND_EVEN_MANUAL: Land regardless of flight mode
 * 
 * @warning EKF failsafe forces landing mode to prevent navigation-related
 *          accidents. Manual recovery may be required if landing area unsafe.
 * 
 * Source: `Blimp/ekf_check.cpp:139-163`
 */
void failsafe_ekf_event();

/**
 * @brief EKF failsafe recovery event handler
 * 
 * @details Processes EKF health recovery when variance monitoring indicates
 *          navigation estimation has returned to acceptable levels.
 * 
 * **Recovery Conditions:**
 * - EKF variances below threshold for sufficient duration
 * - Navigation capability restored and validated
 * - Fail count decremented to zero through stable operation
 * 
 * **Recovery Actions:**
 * - Clear internal EKF failsafe flag
 * - Log failsafe resolution event
 * - Enable normal flight mode transitions
 * 
 * @note Recovery does not automatically change flight modes - pilot
 *       retains authority to select appropriate flight mode after recovery.
 * 
 * Source: `Blimp/ekf_check.cpp:166-175`
 */
void failsafe_ekf_off_event();
```

### EKF Reset Detection and Handling

```cpp
/**
 * @brief EKF reset detection and compensation system
 * 
 * @details Monitors EKF internal resets and adjusts vehicle systems
 *          to maintain stable operation during navigation filter resets.
 * 
 * **Reset Types Monitored:**
 * - Yaw angle resets for compass/magnetometer corrections
 * - Position resets for GPS glitch recovery
 * - Primary EKF core switching for redundant systems
 * 
 * **Yaw Reset Handling:**
 * - Detect yaw angle changes from EKF reset events
 * - Log reset events for post-flight analysis
 * - Maintain attitude control stability during resets
 * 
 * **Primary Core Switching:**
 * - Monitor EKF primary core index changes
 * - Log core switching events with new core identification
 * - Send GCS notification of navigation filter changes
 * - Update vehicle attitude targets for consistency
 * 
 * @note EKF resets are normal responses to sensor glitches or inconsistencies
 *       but should be monitored for frequency and patterns indicating problems.
 * 
 * Source: `Blimp/ekf_check.cpp:178-194`
 */
void check_ekf_reset();
```

### Vibration Monitoring System

```cpp
/**
 * @brief High vibration detection and compensation system
 * 
 * @details Monitors vehicle vibration levels through EKF innovation analysis
 *          and implements compensation strategies to maintain flight stability.
 * 
 * **Vibration Detection Method:**
 * - EKF velocity and position innovation analysis
 * - Vertical velocity variance threshold monitoring (>1.0)
 * - Innovation sign correlation for vibration signatures
 * 
 * **Detection Criteria:**
 * - Positive vertical velocity innovations (NKF3.IVD > 0)
 * - Positive vertical position innovations (NKF3.IPD > 0)
 * - Velocity variance exceeding 1.0 threshold (NK4.SV >= 1.0)
 * - Conditions persisting for >1 second duration
 * 
 * **Compensation Response:**
 * - EKF gain adjustment for vibration resistance
 * - Automatic compensation activation notification
 * - 15-second minimum compensation duration
 * - Automatic deactivation when conditions improve
 * 
 * **System States:**
 * - **Normal:** Vibration levels acceptable, standard EKF gains
 * - **Compensation:** High vibration detected, resistant gains active
 * - **Recovery Period:** Vibration cleared, monitoring for stability
 * 
 * @warning High vibration can cause altitude control problems and
 *          navigation inaccuracies. Address mechanical vibration sources
 *          for optimal performance.
 * 
 * @note Vibration compensation is disabled if FS_VIBE_ENABLED parameter
 *       is set to zero, or if vehicle is disarmed.
 * 
 * Source: `Blimp/ekf_check.cpp:197-259`
 */
void check_vibration();
```

---

## Failsafe State Machines

### Radio Failsafe State Machine

```mermaid
stateDiagram-v2
    [*] --> RadioNormal : System Initialization
    
    RadioNormal --> RadioLoss : Signal Lost/Low Quality
    RadioNormal --> RadioNormal : Signal Healthy
    
    RadioLoss --> EvaluateConditions : Assess Flight Status
    
    EvaluateConditions --> DisarmImmediate : Vehicle on Ground
    EvaluateConditions --> ContinueLanding : Landing + Battery Critical
    EvaluateConditions --> ContinueLanding : Landing + FS_OPTIONS Set
    EvaluateConditions --> ExecuteFailsafe : Normal Flight Operations
    
    DisarmImmediate --> RadioRecovered : Signal Restored
    ContinueLanding --> RadioRecovered : Signal Restored
    ExecuteFailsafe --> RadioRecovered : Signal Restored
    
    ExecuteFailsafe --> AutoLand : FS_THR_ENABLED_ALWAYS_LAND
    ExecuteFailsafe --> NoAction : FS_THR_DISABLED
    
    AutoLand --> RadioRecovered : Signal Restored
    NoAction --> RadioRecovered : Signal Restored
    
    RadioRecovered --> RadioNormal : Normal Operations Resume
    
    note right of DisarmImmediate
        Ground operations safety:
        Immediate disarm prevents
        uncontrolled ground movement
    end note
    
    note right of ContinueLanding
        Landing continuation logic:
        - Battery failsafe priority
        - FS_OPTIONS configuration
        - Safety vs mission completion
    end note
```

### Battery Failsafe State Machine

```mermaid
stateDiagram-v2
    [*] --> BatteryNormal : System Initialization
    
    BatteryNormal --> BatteryWarning : Voltage < BATT_LOW_VOLT
    BatteryNormal --> BatteryCritical : Voltage < BATT_CRT_VOLT
    BatteryNormal --> BatteryWarning : Capacity < BATT_LOW_MAH
    BatteryNormal --> BatteryCritical : Current > BATT_CRT_MAH
    
    BatteryWarning --> BatteryNormal : Levels Recovered
    BatteryWarning --> BatteryCritical : Levels Worsen
    BatteryWarning --> EvaluateResponse : Action Required
    
    BatteryCritical --> EvaluateResponse : Immediate Action Required
    BatteryCritical --> BatteryWarning : Levels Improve
    
    EvaluateResponse --> DisarmGround : Vehicle on Ground
    EvaluateResponse --> ContinueLanding : Landing Mode Active
    EvaluateResponse --> ExecuteAction : Flight Operations
    
    ExecuteAction --> LandingMode : BATT_FS_XXX_ACT = Land
    ExecuteAction --> MotorCutoff : BATT_FS_XXX_ACT = Terminate
    ExecuteAction --> WarningOnly : BATT_FS_XXX_ACT = None
    
    DisarmGround --> BatteryNormal : Power Restored
    ContinueLanding --> BatteryNormal : Power Restored
    LandingMode --> BatteryNormal : Power Restored
    MotorCutoff --> [*] : Emergency Shutdown
    WarningOnly --> BatteryNormal : Power Restored
    
    note right of MotorCutoff
        Emergency termination:
        Immediate motor cutoff
        Last resort for safety
    end note
    
    note right of ContinueLanding
        Landing priority:
        Continue existing landing
        vs. battery protection
    end note
```

### EKF Health Monitoring State Machine

```mermaid
stateDiagram-v2
    [*] --> EKFHealthy : System Initialization
    
    EKFHealthy --> EKFDegrading : Variance Threshold Exceeded
    EKFHealthy --> EKFHealthy : Variances Normal
    
    EKFDegrading --> EKFHealthy : Variances Improve
    EKFDegrading --> EKFWarning : 8 Consecutive Failures
    
    EKFWarning --> EKFHealthy : Variances Improve
    EKFWarning --> EKFCritical : 9 Consecutive Failures
    EKFWarning --> YawReset : EKF Yaw Reset Available
    
    EKFCritical --> EKFFailsafe : 10 Consecutive Failures
    EKFCritical --> EKFHealthy : Variances Improve
    EKFCritical --> LaneSwitch : EKF Lane Switch Available
    
    YawReset --> EKFHealthy : Reset Successful
    YawReset --> EKFCritical : Reset Failed
    
    LaneSwitch --> EKFHealthy : Switch Successful
    LaneSwitch --> EKFFailsafe : Switch Failed
    
    EKFFailsafe --> LandingMode : FS_EKF_ACTION = Land
    EKFFailsafe --> ForcedLanding : FS_EKF_ACTION = Land Even Manual
    EKFFailsafe --> EKFRecovery : Variances Improve
    
    LandingMode --> EKFRecovery : Variances Improve
    ForcedLanding --> EKFRecovery : Variances Improve
    
    EKFRecovery --> EKFHealthy : Recovery Complete
    
    note right of YawReset
        EKF Recovery Attempts:
        1. Yaw reset at 8 failures
        2. Lane switch at 9 failures
        3. Failsafe at 10 failures
    end note
    
    note right of EKFFailsafe
        Navigation failure response:
        Immediate landing mode
        Prevents flyaway incidents
    end note
```

### Main Loop Watchdog State Machine

```mermaid
stateDiagram-v2
    [*] --> WatchdogDisabled : System Boot
    
    WatchdogDisabled --> WatchdogActive : failsafe_enable()
    WatchdogActive --> WatchdogDisabled : failsafe_disable()
    
    WatchdogActive --> LoopHealthy : Scheduler Ticks Advancing
    WatchdogActive --> LoopStalled : No Tick Progress > 2s
    
    LoopHealthy --> LoopStalled : Tick Progress Stops
    LoopHealthy --> LoopHealthy : Normal Operation
    
    LoopStalled --> MotorMinimum : First Detection
    LoopStalled --> LoopHealthy : Tick Progress Resumes
    
    MotorMinimum --> DisarmCycle : 1s Timer Expired
    MotorMinimum --> LoopHealthy : Tick Progress Resumes
    
    DisarmCycle --> DisarmCycle : Every 1s Interval
    DisarmCycle --> LoopHealthy : Tick Progress Resumes
    
    LoopHealthy --> WatchdogActive : Recovery Complete
    
    note right of LoopStalled
        Critical system failure:
        Main loop not executing
        Software/hardware problem
    end note
    
    note right of DisarmCycle
        Progressive response:
        1. Motor minimum output
        2. Repeated disarm attempts
        3. Continuous monitoring
    end note
```

---

## Error Handling and Recovery

### Error Classification System

The Blimp safety systems implement a hierarchical error classification system for appropriate response prioritization:

#### Critical Errors (Immediate Response Required)

**Main Loop Failure:**
- **Detection:** >2 seconds without scheduler tick progression
- **Response:** Progressive motor reduction → repeated disarm attempts
- **Recovery:** Automatic when main loop execution resumes
- **Logging:** LogErrorSubsystem::CPU with FAILSAFE_OCCURRED/RESOLVED codes

**EKF Navigation Failure:**
- **Detection:** 10 consecutive iterations with variance threshold exceeded
- **Response:** Forced landing mode activation
- **Recovery:** Automatic when variances normalize for sufficient duration
- **Logging:** LogErrorSubsystem::EKFCHECK with BAD_VARIANCE/VARIANCE_CLEARED codes

#### High-Priority Errors (Safety Response Required)

**Battery Power Emergency:**
- **Detection:** Voltage/capacity below critical thresholds
- **Response:** Configurable (land/terminate) based on BATT_FS_XXX_ACT parameters
- **Recovery:** Automatic when power levels recover above warning thresholds
- **Logging:** LogErrorSubsystem::FAILSAFE_BATT with occurrence tracking

**Radio Communication Loss:**
- **Detection:** Signal loss/quality below threshold for timeout period
- **Response:** Configurable based on FS_THR_ENABLE and flight conditions
- **Recovery:** Immediate pilot control authority restoration when signal returns
- **Logging:** LogErrorSubsystem::FAILSAFE_RADIO with event tracking

#### Medium-Priority Errors (Monitoring and Warning)

**GPS Signal Degradation:**
- **Detection:** AHRS GPS glitching status or quality metrics
- **Response:** Warning messages, continued operation with degraded capability
- **Recovery:** Automatic when GPS signal quality improves
- **Logging:** LogErrorSubsystem::GPS with glitch occurrence tracking

**Vibration Detection:**
- **Detection:** EKF innovation analysis indicating high vibration levels
- **Response:** EKF gain adjustment for vibration resistance
- **Recovery:** Automatic after 15 seconds of improved conditions
- **Logging:** LogErrorSubsystem::FAILSAFE_VIBE with compensation status

### Recovery Procedures

#### Automatic Recovery Systems

```cpp
/**
 * @brief Automatic system recovery implementation patterns
 * 
 * @details The Blimp safety systems implement multiple automatic recovery
 *          mechanisms that restore normal operation when failure conditions
 *          are resolved without requiring manual intervention.
 * 
 * **Recovery Criteria:**
 * - Failure condition completely resolved for minimum duration
 * - System health verification through multiple validation cycles
 * - Progressive improvement confirmation (not transient recovery)
 * 
 * **Recovery Process:**
 * 1. **Condition Monitoring:** Continuous evaluation of failure parameters
 * 2. **Improvement Detection:** Identification of sustained improvement
 * 3. **Validation Period:** Confirmation over multiple check cycles
 * 4. **State Restoration:** Return to normal operational status
 * 5. **Logging:** Record successful recovery for analysis
 * 
 * **Examples:**
 * - EKF variance normalization → automatic failsafe clearance
 * - Radio signal restoration → immediate pilot control authority
 * - Battery voltage recovery → automatic warning level adjustment
 * - Main loop execution resume → watchdog failsafe clearance
 */
```

#### Manual Recovery Requirements

**Situations Requiring Manual Intervention:**

1. **GCS Communication Failsafe:**
   - Automatic disarm prevents uncontrolled flight
   - Manual re-arming required after communication restoration
   - Pilot must verify system status before flight resumption

2. **Motor/Hardware Failures:**
   - Failed motor initialization requires firmware/hardware investigation
   - Parameter validation failures need manual configuration correction
   - Physical hardware problems require component replacement

3. **Sensor Calibration Failures:**
   - Compass calibration errors require manual calibration procedure
   - IMU bias problems need manual sensor validation and calibration
   - GPS antenna or receiver issues require physical inspection

#### Recovery Validation Procedures

```cpp
/**
 * @brief Post-recovery system validation checklist
 * 
 * @details After any failsafe condition and recovery, comprehensive validation
 *          ensures all systems have returned to fully operational status.
 * 
 * **Validation Steps:**
 * 1. **Pre-arm Check Execution:** Complete pre-arm validation cycle
 * 2. **Sensor Health Verification:** All sensors within operational parameters
 * 3. **Parameter Consistency:** Configuration values within acceptable ranges
 * 4. **Communication Health:** GCS and telemetry links operational
 * 5. **Navigation Capability:** EKF and position estimation functional
 * 6. **Control Authority:** Motor and servo systems responsive
 * 
 * **Validation Requirements:**
 * - All pre-arm checks must pass without warnings
 * - EKF variances below threshold for minimum 10 seconds
 * - Battery levels above warning thresholds with stable trend
 * - Radio communication quality above minimum acceptable levels
 * 
 * @warning Do not attempt flight operations until all validation steps
 *          complete successfully and underlying failure causes are addressed.
 */
```

### Error Logging and Analysis

#### Comprehensive Error Logging System

```cpp
/**
 * @brief Error event logging for safety analysis
 * 
 * @details All safety system events are comprehensively logged with detailed
 *          context information for post-flight analysis and system improvement.
 * 
 * **Log Categories:**
 * - LogErrorSubsystem::CPU: Main loop and processor health
 * - LogErrorSubsystem::FAILSAFE_RADIO: Radio communication failures
 * - LogErrorSubsystem::FAILSAFE_BATT: Battery and power system events
 * - LogErrorSubsystem::EKFCHECK: Navigation filter health monitoring
 * - LogErrorSubsystem::FAILSAFE_EKFINAV: EKF failsafe activation
 * - LogErrorSubsystem::GPS: GPS signal and navigation issues
 * - LogErrorSubsystem::FAILSAFE_VIBE: Vibration detection and compensation
 * 
 * **Error Codes:**
 * - FAILSAFE_OCCURRED: Failsafe condition detected and activated
 * - FAILSAFE_RESOLVED: Failsafe condition cleared, normal operation restored
 * - BAD_VARIANCE: EKF estimation variances exceed safety thresholds
 * - VARIANCE_CLEARED: EKF variances return to acceptable levels
 * - GPS_GLITCH: GPS signal quality degradation detected
 * - ERROR_RESOLVED: General error condition resolved
 * 
 * **Contextual Information:**
 * - Precise timestamps for event correlation
 * - System state at time of occurrence
 * - Parameter values and configuration settings
 * - Sensor readings and health indicators
 * - Flight mode and operational context
 */

// Example logging implementations from source code:
void log_failsafe_occurred() {
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_OCCURRED);
}

void log_ekf_variance_failure() {
    LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_BAD_VARIANCE);
}

void log_gps_glitch_detected() {
    LOGGER_WRITE_ERROR(LogErrorSubsystem::GPS, LogErrorCode::GPS_GLITCH);
}
```

#### Ground Control Station Communication

```cpp
/**
 * @brief Real-time error notification system
 * 
 * @details Safety system events are communicated to ground control stations
 *          in real-time using MAVLink protocol with appropriate severity levels.
 * 
 * **Severity Levels:**
 * - MAV_SEVERITY_CRITICAL: Immediate safety threats requiring urgent attention
 * - MAV_SEVERITY_WARNING: Important conditions requiring monitoring
 * - MAV_SEVERITY_INFO: Informational status updates
 * 
 * **Message Throttling:**
 * - Critical messages: No throttling for immediate notification
 * - Warning messages: 30-second minimum intervals to prevent spam
 * - Informational messages: Configurable rates based on telemetry settings
 * 
 * **Examples:**
 */

// Critical safety notifications (immediate transmission)
gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF variance");
gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS Glitch");
gcs().send_text(MAV_SEVERITY_CRITICAL, "Vibration compensation ON");

// Warning level notifications (throttled transmission)
gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe");
gcs().send_text(MAV_SEVERITY_WARNING, "Battery Failsafe");
gcs().send_text(MAV_SEVERITY_WARNING, "EKF primary changed:%d", core_index);

// Recovery notifications (positive confirmation)
gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe Cleared");
gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS Glitch cleared");
gcs().send_text(MAV_SEVERITY_CRITICAL, "Vibration compensation OFF");
```

---

## Safety-Critical Usage Examples

### Complete Pre-flight Validation Procedure

```cpp
/**
 * @brief Comprehensive pre-flight safety validation example
 * 
 * @details Demonstrates proper pre-flight validation sequence following
 *          safety-critical procedures for blimp operations.
 */
bool perform_preflight_validation() {
    // Stage 1: System initialization verification
    if (!hal.scheduler->is_system_initialized()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "System not initialized - wait for boot completion");
        return false;
    }
    
    // Stage 2: Critical parameter validation
    AP_Arming_Blimp &arming_system = blimp.arming;
    
    // Check for conflicting safety switches
    if (rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_INTERLOCK) &&
        rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_ESTOP)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "SAFETY ERROR: Motor interlock and E-Stop conflict");
        return false;
    }
    
    // Stage 3: Comprehensive pre-arm checks
    if (!arming_system.pre_arm_checks(true)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Pre-arm checks failed - resolve all issues");
        return false;
    }
    
    // Stage 4: EKF health validation
    if (!arming_system.pre_arm_ekf_attitude_check()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF attitude invalid - check IMU calibration");
        return false;
    }
    
    // Stage 5: Battery safety verification
    if (blimp.battery.has_failsafed()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Battery in failsafe state - charge before flight");
        return false;
    }
    
    // Stage 6: Motor system validation
    if (!blimp.motors->initialised_ok()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Motor initialization failed - check FRAME_CLASS");
        return false;
    }
    
    // Stage 7: Communication health check
    if (blimp.failsafe.gcs) {
        gcs().send_text(MAV_SEVERITY_ERROR, "GCS communication failsafe active");
        return false;
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Pre-flight validation completed successfully");
    return true;
}
```

### Safe Arming Procedure with Error Handling

```cpp
/**
 * @brief Safe vehicle arming with comprehensive error handling
 * 
 * @details Demonstrates proper arming procedure with multiple validation
 *          stages and appropriate error responses.
 */
bool safe_vehicle_arming(AP_Arming::Method method) {
    AP_Arming_Blimp &arming_system = blimp.arming;
    
    // Pre-arming validation
    if (!perform_preflight_validation()) {
        return false;
    }
    
    // Attempt arming with full checks enabled
    if (!arming_system.arm(method, true)) {
        // Arming failed - analyze and report specific failures
        
        // Check common failure causes
        if (!blimp.motors->armed()) {
            if (!arming_system.pre_arm_checks(true)) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Arming failed: Pre-arm check failures");
            } else if (blimp.battery.has_failsafed()) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Arming failed: Battery failsafe active");
            } else if (!arming_system.pre_arm_ekf_attitude_check()) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Arming failed: EKF attitude invalid");
            } else {
                gcs().send_text(MAV_SEVERITY_ERROR, "Arming failed: Unknown reason");
            }
        }
        
        // Set notification flag for ground station display
        AP_Notify::events.arming_failed = true;
        return false;
    }
    
    // Arming successful - verify armed state
    if (blimp.motors->armed()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle armed successfully");
        
        // Log arming event with timestamp
        blimp.arm_time_ms = millis();
        
        // Verify all systems operational post-arming
        if (!blimp.ap.pre_arm_check) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Warning: Pre-arm check flag not set");
        }
        
        return true;
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Arming reported success but motors not armed");
        return false;
    }
}
```

### Failsafe Response Handling Example

```cpp
/**
 * @brief Comprehensive failsafe event handling example
 * 
 * @details Demonstrates proper failsafe detection, response, and recovery
 *          procedures for multiple failure scenarios.
 */
void handle_failsafe_events() {
    // Monitor multiple failsafe conditions simultaneously
    
    // 1. Radio Communication Monitoring
    static uint32_t last_rc_update = 0;
    if (millis() - last_rc_update > 3000) { // 3 second timeout
        if (!blimp.failsafe.radio) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Radio failsafe triggered");
            blimp.failsafe_radio_on_event();
        }
    } else {
        if (blimp.failsafe.radio) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Radio communication restored");
            blimp.failsafe_radio_off_event();
        }
        last_rc_update = millis();
    }
    
    // 2. Battery Health Monitoring
    if (blimp.battery.has_failsafed()) {
        if (!blimp.failsafe.battery) {
            // Determine appropriate response based on flight phase
            if (blimp.should_disarm_on_failsafe()) {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Battery failsafe - immediate disarm");
                blimp.arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
            } else if (blimp.flightmode->is_landing()) {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Battery failsafe - continuing landing");
                // Continue current landing sequence
            } else {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Battery failsafe - initiating emergency landing");
                blimp.set_mode_land_failsafe(ModeReason::BATTERY_FAILSAFE);
            }
            blimp.failsafe.battery = true;
        }
    } else {
        if (blimp.failsafe.battery) {
            gcs().send_text(MAV_SEVERITY_INFO, "Battery levels recovered");
            blimp.failsafe.battery = false;
        }
    }
    
    // 3. EKF Health Monitoring (called at 10Hz)
    static uint32_t last_ekf_check = 0;
    if (millis() - last_ekf_check > 100) { // 10Hz check rate
        blimp.ekf_check();
        last_ekf_check = millis();
    }
    
    // 4. GCS Communication Monitoring
    blimp.failsafe_gcs_check();
    
    // 5. GPS Signal Quality Monitoring
    blimp.gpsglitch_check();
    
    // 6. Vibration Level Monitoring
    blimp.check_vibration();
}
```

### Emergency Recovery Procedures

```cpp
/**
 * @brief Emergency recovery procedure implementation
 * 
 * @details Provides emergency recovery procedures for various failure
 *          scenarios with priority-based response logic.
 */
bool execute_emergency_recovery(EmergencyType emergency_type) {
    switch (emergency_type) {
        case EMERGENCY_TOTAL_POWER_LOSS:
            // Immediate motor cutoff to prevent damage
            blimp.motors->armed(false);
            blimp.motors->output();
            gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Total power loss - motors disarmed");
            return true;
            
        case EMERGENCY_NAVIGATION_FAILURE:
            // EKF complete failure - switch to manual control only
            if (blimp.ekf_over_threshold()) {
                blimp.set_mode_land_failsafe(ModeReason::EKF_FAILSAFE);
                gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Navigation failure - landing mode");
                return true;
            }
            break;
            
        case EMERGENCY_COMMUNICATION_TOTAL_LOSS:
            // Both RC and GCS communication lost
            if (blimp.failsafe.radio && blimp.failsafe.gcs) {
                // Execute most conservative action
                blimp.set_mode_land_failsafe(ModeReason::RADIO_FAILSAFE);
                gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Total communication loss");
                return true;
            }
            break;
            
        case EMERGENCY_MULTIPLE_SENSOR_FAILURE:
            // Multiple critical sensors failed
            if (!blimp.arming.mandatory_checks(false)) {
                blimp.arming.disarm(AP_Arming::Method::FAILSAFE_ACTION_TERMINATE);
                gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Multiple sensor failure - terminating");
                return true;
            }
            break;
            
        case EMERGENCY_MANUAL_TERMINATION:
            // Pilot-requested emergency termination
            blimp.arming.disarm(AP_Arming::Method::FAILSAFE_ACTION_TERMINATE);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Manual termination executed");
            return true;
            
        default:
            gcs().send_text(MAV_SEVERITY_ERROR, "Unknown emergency type");
            return false;
    }
    
    return false;
}

/**
 * @brief Post-emergency system assessment
 * 
 * @details Comprehensive system assessment following emergency procedures
 *          to determine recovery feasibility and required actions.
 */
void post_emergency_assessment() {
    gcs().send_text(MAV_SEVERITY_INFO, "Beginning post-emergency assessment");
    
    // System health evaluation
    bool systems_healthy = true;
    
    // 1. Power system assessment
    if (blimp.battery.has_failsafed()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Assessment: Battery still in failsafe");
        systems_healthy = false;
    }
    
    // 2. Navigation system assessment
    if (blimp.ekf_over_threshold()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Assessment: EKF variances still excessive");
        systems_healthy = false;
    }
    
    // 3. Communication system assessment
    if (blimp.failsafe.radio || blimp.failsafe.gcs) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Assessment: Communication failsafe still active");
        systems_healthy = false;
    }
    
    // 4. Motor system assessment
    if (!blimp.motors->initialised_ok()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Assessment: Motor system initialization failed");
        systems_healthy = false;
    }
    
    // Assessment summary
    if (systems_healthy) {
        gcs().send_text(MAV_SEVERITY_INFO, "Assessment: All systems healthy - recovery possible");
        
        // Reset pre-arm check status for potential re-arming
        blimp.arming.set_pre_arm_check(false);
        
        // Require complete pre-arm validation before next flight
        gcs().send_text(MAV_SEVERITY_INFO, "Complete pre-arm checks required before next flight");
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Assessment: System problems detected - manual intervention required");
    }
}
```

---

## Safety Warnings and Best Practices

### Critical Safety Warnings

⚠️ **MOTOR CONTROL AUTHORITY WARNING**  
Vehicle arming enables full motor control. Ensure clear flight area, proper operator positioning, and emergency shutdown procedures before attempting to arm.

⚠️ **FAILSAFE CONFIGURATION CRITICAL**  
Invalid failsafe parameter configuration can prevent proper safety system activation. Verify all FS_* parameters are within acceptable ranges and appropriate for operational environment.

⚠️ **NAVIGATION SYSTEM DEPENDENCY WARNING**  
EKF failsafe conditions indicate serious navigation estimation problems that can cause flyaways, crashes, or loss of position control. Do not override EKF failsafes without resolving underlying causes.

⚠️ **BATTERY MANAGEMENT CRITICAL**  
Battery failsafe indicates imminent power loss risk. Continued flight operations may result in sudden power failure and uncontrolled crash.

⚠️ **COMMUNICATION RELIABILITY WARNING**  
Radio or GCS failsafe conditions compromise ability to manually override vehicle behavior. Ensure reliable communication links before flight operations.

### Operational Best Practices

#### Pre-flight Validation Protocol

1. **Complete System Initialization:** Wait for full HAL scheduler initialization before pre-arm attempts
2. **Progressive Check Execution:** Run pre-arm checks with display_failure=true to identify specific issues
3. **Parameter Validation:** Verify all safety-critical parameters within acceptable ranges
4. **Sensor Health Verification:** Confirm all required sensors operational with acceptable health metrics
5. **Communication Testing:** Verify reliable GCS and RC communication links with adequate signal strength

#### In-flight Monitoring Protocol

1. **Continuous Telemetry Monitoring:** Monitor all safety system status indicators during flight
2. **Early Warning Response:** Respond immediately to any warning-level safety notifications
3. **Progressive Degradation Management:** Plan for graceful degradation during partial system failures
4. **Emergency Procedure Readiness:** Maintain situational awareness for manual emergency procedures

#### Post-flight Analysis Protocol

1. **Complete Log Review:** Analyze all safety system events and performance metrics
2. **Failure Pattern Analysis:** Identify recurring issues or degrading system performance
3. **Parameter Optimization:** Adjust safety thresholds based on operational experience
4. **Preventive Maintenance:** Address identified issues before next flight operations

### Troubleshooting Guide

#### Common Pre-arm Failures

**"System not initialised"**
- **Cause:** HAL scheduler not fully initialized
- **Resolution:** Wait 10-30 seconds after power-on before arming attempts
- **Prevention:** Implement initialization status monitoring in ground station

**"Interlock/E-Stop Conflict"**
- **Cause:** Both MOTOR_INTERLOCK and MOTOR_ESTOP AUX functions configured
- **Resolution:** Disable one of the conflicting AUX switch functions
- **Prevention:** Review AUX switch configuration for conflicts during setup

**"EKF attitude is bad"**
- **Cause:** Poor IMU calibration or excessive vibration
- **Resolution:** Recalibrate accelerometer and gyroscope, check vibration levels
- **Prevention:** Regular IMU calibration and vibration isolation maintenance

**"High GPS HDOP"**
- **Cause:** Poor satellite geometry or RF interference
- **Resolution:** Wait for better satellite coverage or change location
- **Prevention:** Monitor GPS status during pre-flight planning

#### Common Runtime Failures

**EKF Variance Failsafe Activation**
- **Symptoms:** "EKF variance" critical message, forced landing mode
- **Immediate Action:** Allow autonomous landing or switch to manual control if safe
- **Investigation:** Check vibration levels, GPS signal quality, compass interference
- **Resolution:** Address identified causes before next flight

**Battery Failsafe During Flight**
- **Symptoms:** Automatic landing mode activation, power level warnings
- **Immediate Action:** Monitor landing progress, prepare for manual intervention
- **Investigation:** Check battery condition, charging system, power consumption
- **Resolution:** Replace battery or reduce power consumption for future flights

**Radio Communication Loss**
- **Symptoms:** Loss of manual control authority, failsafe mode activation
- **Immediate Action:** Attempt communication restoration, monitor vehicle behavior
- **Investigation:** Check transmitter battery, antenna condition, interference sources
- **Resolution:** Address communication system issues before next flight

---

## Conclusion

The Blimp safety systems provide comprehensive protection through multiple independent monitoring and response mechanisms. Proper understanding and utilization of these systems is essential for safe blimp operations.

**Key Safety Principles:**
- Multiple independent failsafe systems prevent single points of failure
- Progressive response strategies balance safety with operational continuity
- Comprehensive logging enables post-incident analysis and system improvement
- Automatic recovery capabilities restore normal operation when conditions permit
- Manual override capabilities ensure pilot authority in emergency situations

**Ongoing Maintenance Requirements:**
- Regular parameter validation and optimization based on operational experience
- Periodic sensor calibration and health verification
- Communication system testing and backup procedures
- Battery management and power system monitoring
- Software updates and safety system enhancement integration

For additional technical support and safety system optimization, consult the ArduPilot development community and official documentation resources.

---

**Document Version:** 1.0  
**Last Updated:** 2024  
**Source Code References:** ArduPilot Blimp Safety Systems Implementation  
**Safety Certification:** This documentation is for reference only - verify all safety procedures with current firmware implementation