# AP_Arming Class API Reference

## Overview

This document provides comprehensive API reference documentation for the AP_Arming class, which implements ArduPilot's critical safety system for arming and disarming autonomous vehicles. The AP_Arming class manages pre-flight safety checks, arming state transitions, and emergency disarming procedures that ensure vehicle and operational safety.

**Header File**: `libraries/AP_Arming/AP_Arming.h`  
**Source File**: `libraries/AP_Arming/AP_Arming.cpp`  
**Namespace**: Global (singleton access via `AP::arming()`)

> **⚠️ CRITICAL SAFETY WARNING**  
> The AP_Arming system is the primary safety gate preventing unsafe vehicle operation. Methods in this class directly control when motors can be armed and when emergency disarming occurs. Improper use of these APIs can result in vehicle loss, property damage, or injury. Always validate changes in controlled environments before operational deployment.

## Table of Contents

- [Class Declaration](#class-declaration)
- [Constructor & Singleton](#constructor--singleton)
- [Lifecycle Management](#lifecycle-management)
- [Arming Control Methods](#arming-control-methods)
- [State Query Methods](#state-query-methods)
- [Safety Check Methods](#safety-check-methods)
- [Configuration Methods](#configuration-methods)
- [Auxiliary Authorization](#auxiliary-authorization)
- [Utility Methods](#utility-methods)
- [Static Methods](#static-methods)
- [Usage Examples](#usage-examples)
- [Safety Considerations](#safety-considerations)

---

## Class Declaration

```cpp
class AP_Arming {
public:
    // Constructor
    AP_Arming();
    
    // Singleton pattern - no copy constructor
    CLASS_NO_COPY(AP_Arming);
    
    // Static singleton accessor
    static AP_Arming *get_singleton();
    
    // Core lifecycle methods
    void init(void);
    void update();
    
    // Arming control interface
    Required arming_required() const;
    virtual bool arm(AP_Arming::Method method, bool do_arming_checks=true);
    virtual bool arm_force(AP_Arming::Method method);
    virtual bool disarm(AP_Arming::Method method, bool do_disarm_checks=true);
    
    // State query interface
    bool is_armed() const;
    bool is_armed_and_safety_off() const;
    uint64_t arm_time_us() const;
    Method last_arm_method() const;
    Method last_disarm_method() const;
    
    // Safety check interface
    virtual bool pre_arm_checks(bool report);
    virtual bool arm_checks(AP_Arming::Method method);
    bool get_last_prearm_checks_result() const;
    uint32_t get_enabled_checks() const;
    
    // Configuration interface
    RudderArming get_rudder_arming_type() const;
    bool option_enabled(Option option) const;
    uint16_t compass_magfield_expected() const;
    
    // Utility interface
    void send_arm_disarm_statustext(const char *string) const;
    static bool method_is_GCS(Method method);
    
#if AP_ARMING_AUX_AUTH_ENABLED
    // Auxiliary authorization interface
    bool get_aux_auth_id(uint8_t& auth_id);
    void set_aux_auth_passed(uint8_t auth_id);
    void set_aux_auth_failed(uint8_t auth_id, const char* fail_msg);
    void reset_all_aux_auths();
#endif
};
```

---

## Constructor & Singleton

### AP_Arming()

```cpp
/**
 * @brief Constructs the AP_Arming singleton instance
 * 
 * @details Initializes the AP_Arming safety system singleton, setting up parameter
 *          defaults and registering the instance for global access. This constructor
 *          ensures only one arming system exists per vehicle and initializes all
 *          safety check parameters to their default values.
 * 
 * @note This constructor is called automatically during system startup. Applications
 *       should access the arming system through AP::arming() rather than direct
 *       instantiation.
 * 
 * @warning Calling this constructor more than once will trigger a system panic
 *          to prevent multiple arming instances which could compromise safety.
 * 
 * **Example:**
 * ```cpp
 * // Correct usage - access via singleton
 * AP_Arming &arming = AP::arming();
 * 
 * // Incorrect - do not instantiate directly
 * // AP_Arming my_arming;  // Will cause panic!
 * ```
 */
AP_Arming();
```

### get_singleton()

```cpp
/**
 * @brief Returns pointer to the AP_Arming singleton instance
 * 
 * @details Provides access to the globally unique AP_Arming instance. This method
 *          is used internally by the AP::arming() namespace function and should
 *          generally not be called directly by application code.
 * 
 * @return AP_Arming* Pointer to singleton instance, or nullptr if not initialized
 * 
 * @note Prefer using AP::arming() which returns a reference and includes
 *       additional safety checks.
 * 
 * @warning Returns nullptr if called before the singleton is constructed.
 *          Always check for nullptr when using this method directly.
 * 
 * **Thread Safety:** This method is thread-safe for read access after
 * singleton construction completes.
 */
static AP_Arming *get_singleton();
```

---

## Lifecycle Management

### init()

```cpp
/**
 * @brief Initializes the arming system and safety check framework
 * 
 * @details Performs one-time initialization of the arming system including:
 *          - Parameter validation and setup
 *          - Safety check subsystem initialization  
 *          - Hardware safety switch configuration
 *          - Integration with vehicle-specific safety systems
 *          - Auxiliary authorization system setup (if enabled)
 * 
 * @note This method must be called during vehicle startup before any arming
 *       operations are attempted. It is typically called from the vehicle's
 *       init() sequence.
 * 
 * @warning Failure to call init() before attempting arming operations may
 *          result in undefined behavior or system panics.
 * 
 * **Integration Example:**
 * ```cpp
 * void Vehicle::init() {
 *     // Initialize arming system early in startup sequence
 *     AP::arming().init();
 *     
 *     // Continue with other subsystem initialization
 *     // ...
 * }
 * ```
 */
void init(void);
```

### update()

```cpp
/**
 * @brief Performs periodic arming system maintenance and safety monitoring
 * 
 * @details Executes scheduled maintenance tasks for the arming system including:
 *          - Periodic pre-arm safety check execution (every 30 seconds)
 *          - Safety check failure reporting and status text generation
 *          - Crashdump acknowledgment state management
 *          - ARM GPIO state updates
 *          - Status change notifications to ground control stations
 * 
 * @note This method is designed to be called at 1Hz by the AP_Scheduler.
 *       It manages timing internally to avoid excessive processing overhead.
 * 
 * @warning Do not call this method at frequencies higher than 10Hz as it may
 *          impact system performance. The internal logic assumes ~1Hz execution.
 * 
 * **Scheduler Integration:**
 * ```cpp
 * // Typically scheduled by AP_Scheduler
 * SCHED_TASK(update_arming_status, 1, 50, 3),  // 1Hz execution
 * 
 * void Vehicle::update_arming_status() {
 *     AP::arming().update();
 * }
 * ```
 * 
 * **Status Reporting Behavior:**
 * - Pre-arm failures reported every 30 seconds maximum
 * - Immediate reporting when check status changes from pass to fail
 * - Configurable via ARMING_OPTIONS parameter to disable status messages
 */
void update();
```

---

## Arming Control Methods

### arming_required()

```cpp
/**
 * @brief Queries whether arming is required for this vehicle configuration
 * 
 * @details Determines the arming requirement level based on the ARMING_REQUIRE
 *          parameter setting. Different requirement levels affect PWM output
 *          behavior when disarmed and automatic arming capabilities.
 * 
 * @return Required Enumeration value indicating arming behavior:
 *         - Required::NO: No arming required, immediate operation
 *         - Required::YES_MIN_PWM: Arming required, minimum PWM when disarmed
 *         - Required::YES_ZERO_PWM: Arming required, zero PWM when disarmed
 *         - Required::YES_AUTO_ARM_MIN_PWM: Auto-arm capability with min PWM
 *         - Required::YES_AUTO_ARM_ZERO_PWM: Auto-arm capability with zero PWM
 * 
 * @note Return value directly affects motor/servo output behavior and safety
 *       interlocks. See [Required enumeration](enumerations.md#required-enumeration)
 *       for detailed behavior descriptions.
 * 
 * @warning Required::NO completely bypasses arming safety checks and should
 *          only be used in controlled environments or emergency situations.
 * 
 * **Usage Example:**
 * ```cpp
 * AP_Arming::Required req = AP::arming().arming_required();
 * 
 * switch (req) {
 *     case AP_Arming::Required::NO:
 *         // Motors can start immediately - extreme caution required
 *         break;
 *     case AP_Arming::Required::YES_MIN_PWM:
 *         // Standard safety mode - recommended for most applications
 *         break;
 *     case AP_Arming::Required::YES_AUTO_ARM_ZERO_PWM:
 *         // Autonomous mission capability with safety checks
 *         break;
 * }
 * ```
 */
Required arming_required() const;
```

### arm()

```cpp
/**
 * @brief Arms the vehicle after performing safety validation
 * 
 * @details Attempts to arm the vehicle by executing comprehensive safety checks
 *          and validation procedures. This is the primary method for transitioning
 *          from disarmed to armed state, enabling motor/actuator operation.
 * 
 * @param[in] method The arming method/source requesting the arm operation
 *                   See [Method enumeration](enumerations.md#method-enumeration)
 * @param[in] do_arming_checks Whether to perform full arming safety checks
 *                             Default: true (recommended for safety)
 * 
 * @return bool Success status of arming operation
 *         - true: Vehicle successfully armed and motors enabled
 *         - false: Arming failed due to safety check failures or invalid method
 * 
 * @note This method performs different validation based on the arming method:
 *       - Method::RUDDER: Validates rudder arming configuration and stick position
 *       - Method::MAVLINK/DDS: Validates ground control station authorization
 *       - Method::AUXSWITCH: Validates auxiliary switch configuration
 * 
 * @warning Setting do_arming_checks=false bypasses critical safety validation
 *          and should only be used in emergency situations or controlled testing.
 *          Forced arming can result in unsafe vehicle behavior.
 * 
 * **Safety Check Sequence:**
 * 1. Verify vehicle not already armed
 * 2. Validate arming method authorization (rudder, GCS, etc.)
 * 3. Execute pre-arm safety checks (if do_arming_checks=true)
 * 4. Perform arm-time specific checks (GPS, logging preparation)
 * 5. Set armed state and record arm time
 * 6. Log arming event and notify ground control station
 * 7. Initialize post-arm systems (terrain reference, geofence)
 * 
 * **Example Usage:**
 * ```cpp
 * // Standard arming with full safety checks
 * if (AP::arming().arm(AP_Arming::Method::MAVLINK)) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "Vehicle Armed");
 * } else {
 *     gcs().send_text(MAV_SEVERITY_WARNING, "Arming Failed - Check Safety");
 * }
 * 
 * // Emergency arming (use with extreme caution)
 * if (emergency_situation) {
 *     AP::arming().arm(AP_Arming::Method::MAVLINK, false);  // Skip checks
 * }
 * ```
 * 
 * **Failure Conditions:**
 * - Vehicle already armed
 * - Invalid arming method for current configuration
 * - Pre-arm safety check failures
 * - Arm-time check failures (GPS not ready, logging failed)
 * - Hardware safety switch not disarmed
 * - Emergency stop active
 */
virtual bool arm(AP_Arming::Method method, bool do_arming_checks=true);
```

### arm_force()

```cpp
/**
 * @brief Forces vehicle arming while bypassing safety checks
 * 
 * @details Convenience method that forces arming by calling arm() with
 *          do_arming_checks=false. This bypasses all pre-arm safety validation
 *          and should only be used in emergency situations.
 * 
 * @param[in] method The arming method/source requesting forced arm operation
 * 
 * @return bool Success status of forced arming operation
 *         - true: Vehicle force-armed despite potential safety issues
 *         - false: Forced arming failed due to fundamental constraints
 * 
 * @warning This method bypasses critical safety systems and can result in
 *          dangerous vehicle behavior. Use only when:
 *          - Emergency recovery situations where safety checks prevent necessary operation
 *          - Controlled testing environments with appropriate safety measures
 *          - Qualified operators understand the risks and have mitigation in place
 * 
 * @note Even forced arming still validates:
 *       - Vehicle not already armed
 *       - Arming method authorization (rudder configuration, etc.)
 *       - Mandatory checks that cannot be bypassed
 * 
 * **Emergency Use Example:**
 * ```cpp
 * // Emergency situation - vehicle stuck and needs immediate control
 * if (emergency_requires_immediate_control) {
 *     gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Force Arming Vehicle");
 *     
 *     if (AP::arming().arm_force(AP_Arming::Method::MAVLINK)) {
 *         gcs().send_text(MAV_SEVERITY_WARNING, "FORCED ARM SUCCESS - EXTREME CAUTION");
 *     } else {
 *         gcs().send_text(MAV_SEVERITY_CRITICAL, "FORCED ARM FAILED");
 *     }
 * }
 * ```
 * 
 * **Post-Force-Arm Considerations:**
 * - Manually verify all critical systems before vehicle operation
 * - Monitor vehicle behavior closely for any anomalies
 * - Document the emergency situation requiring forced arming
 * - Review and address the underlying safety check failures
 */
virtual bool arm_force(AP_Arming::Method method) { return arm(method, false); }
```

### disarm()

```cpp
/**
 * @brief Disarms the vehicle and disables motor/actuator outputs
 * 
 * @details Transitions the vehicle from armed to disarmed state, disabling motor
 *          outputs and restoring safety interlocks. This method handles both
 *          voluntary disarming (pilot/GCS initiated) and automatic disarming
 *          triggered by failsafe conditions.
 * 
 * @param[in] method The disarming method/source requesting the disarm operation
 *                   See [Method enumeration](enumerations.md#method-enumeration)
 * @param[in] do_disarm_checks Whether to perform disarm validation checks
 *                             Default: true (validates safe disarm conditions)
 * 
 * @return bool Success status of disarming operation
 *         - true: Vehicle successfully disarmed and motors disabled
 *         - false: Disarming failed due to validation failures or constraints
 * 
 * @note Different disarm methods have different validation requirements:
 *       - Method::RUDDER: Requires throttle stick down and rudder arming enabled
 *       - Failsafe methods: Automatic disarming with minimal validation
 *       - Method::MAVLINK/DDS: Standard ground control station disarming
 * 
 * @warning Disarming during flight will cause immediate loss of control and
 *          likely vehicle crash. Only disarm when vehicle is safely landed
 *          or in emergency situations requiring immediate motor shutdown.
 * 
 * **Disarm Process Sequence:**
 * 1. Validate vehicle is currently armed
 * 2. Check disarm method authorization (for rudder disarming)
 * 3. Validate safe disarm conditions (if do_disarm_checks=true)
 * 4. Clear armed state and stop motor outputs
 * 5. Record disarm method and time
 * 6. Log disarming event for analysis
 * 7. Determine logging persistence based on disarm reason
 * 8. Update safety switch and ARM GPIO states
 * 
 * **Normal Disarming Example:**
 * ```cpp
 * // Safe ground disarming
 * if (vehicle_on_ground && pilot_requests_disarm) {
 *     if (AP::arming().disarm(AP_Arming::Method::MAVLINK)) {
 *         gcs().send_text(MAV_SEVERITY_INFO, "Vehicle Disarmed Safely");
 *     }
 * }
 * ```
 * 
 * **Emergency Disarming Example:**
 * ```cpp
 * // Battery failsafe triggered - emergency disarm
 * if (battery_critical_voltage_detected) {
 *     AP::arming().disarm(AP_Arming::Method::BATTERYFAILSAFE, false);
 *     gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY DISARM: Battery Critical");
 * }
 * ```
 * 
 * **Special Disarm Method Handling:**
 * - Failsafe methods automatically enable extended logging for analysis
 * - Emergency methods (CRASH, TERMINATION) bypass most validation
 * - Normal methods (RUDDER, MAVLINK) validate safe conditions
 * - LANDED method indicates successful autonomous landing completion
 */
virtual bool disarm(AP_Arming::Method method, bool do_disarm_checks=true);
```

---

## State Query Methods

### is_armed()

```cpp
/**
 * @brief Queries current vehicle arming state
 * 
 * @details Returns the current arming status of the vehicle, indicating whether
 *          motors are enabled and the vehicle is ready for operation. This is
 *          the primary method for determining if vehicle control is active.
 * 
 * @return bool Current arming state
 *         - true: Vehicle is armed, motors enabled, ready for operation
 *         - false: Vehicle is disarmed, motors disabled, safety interlocks active
 * 
 * @note For vehicles configured with Required::NO, this method always returns
 *       true since arming is not required for operation.
 * 
 * @warning Do not use this method alone to determine if motors will respond.
 *          Also check is_armed_and_safety_off() for complete operational status.
 * 
 * **Typical Usage Patterns:**
 * ```cpp
 * // Check before issuing motor commands
 * if (AP::arming().is_armed()) {
 *     motors.set_throttle(throttle_value);
 * } else {
 *     // Vehicle disarmed - motors will not respond
 *     motors.set_throttle(0);
 * }
 * 
 * // Status reporting
 * gcs().send_text(MAV_SEVERITY_INFO, "Vehicle Status: %s", 
 *                 AP::arming().is_armed() ? "ARMED" : "DISARMED");
 * ```
 * 
 * **State Transition Monitoring:**
 * ```cpp
 * static bool prev_armed_state = false;
 * bool current_armed = AP::arming().is_armed();
 * 
 * if (current_armed != prev_armed_state) {
 *     if (current_armed) {
 *         handle_vehicle_armed();
 *     } else {
 *         handle_vehicle_disarmed();
 *     }
 *     prev_armed_state = current_armed;
 * }
 * ```
 */
bool is_armed() const;
```

### is_armed_and_safety_off()

```cpp
/**
 * @brief Queries if vehicle is armed AND hardware safety switch is disarmed
 * 
 * @details Provides complete operational status by checking both software arming
 *          state and hardware safety switch position. This is the definitive
 *          check for whether motors will actually respond to commands.
 * 
 * @return bool Complete operational readiness state
 *         - true: Vehicle armed AND safety switch off - motors will respond
 *         - false: Vehicle disarmed OR safety switch on - motors disabled
 * 
 * @note Hardware safety switches provide an additional layer of protection
 *       beyond software arming. Even if software reports armed, motors remain
 *       disabled until the hardware safety switch is disarmed.
 * 
 * @warning This is the most accurate method for determining actual motor
 *          operational status. Use this for critical control decisions.
 * 
 * **Critical Control Example:**
 * ```cpp
 * // Critical motor control decision
 * if (AP::arming().is_armed_and_safety_off()) {
 *     // Motors will actually respond - safe to issue commands
 *     motors.set_throttle_and_attitude(throttle, attitude_target);
 * } else {
 *     // Motors disabled - ensure zero throttle
 *     motors.set_throttle(0);
 *     
 *     if (AP::arming().is_armed()) {
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Armed but Safety Switch ON");
 *     }
 * }
 * ```
 * 
 * **Safety Switch Status Reporting:**
 * ```cpp
 * bool armed = AP::arming().is_armed();
 * bool ready = AP::arming().is_armed_and_safety_off();
 * 
 * if (armed && !ready) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "Armed - Waiting for Safety Switch");
 * } else if (ready) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "Armed and Ready - Motors Active");
 * }
 * ```
 */
bool is_armed_and_safety_off() const;
```

### arm_time_us()

```cpp
/**
 * @brief Returns time since vehicle was last armed
 * 
 * @details Provides the system timestamp (in microseconds since boot) when the
 *          vehicle was most recently armed. Useful for timing calculations,
 *          flight time tracking, and operational logging.
 * 
 * @return uint64_t Arm time in microseconds since system boot
 *         - Non-zero: Timestamp when vehicle was last armed (if currently armed)
 *         - 0: Vehicle is currently disarmed or has never been armed
 * 
 * @note The timestamp is captured using AP_HAL::micros64() which provides
 *       microsecond precision timing suitable for accurate flight duration
 *       calculations and performance analysis.
 * 
 * @warning Time values will wrap after approximately 584,000 years of
 *          continuous operation. For practical applications, this is not
 *          a concern, but consider wraparound in theoretical calculations.
 * 
 * **Flight Time Calculation:**
 * ```cpp
 * if (AP::arming().is_armed()) {
 *     uint64_t arm_time = AP::arming().arm_time_us();
 *     uint64_t current_time = AP_HAL::micros64();
 *     uint32_t flight_time_ms = (current_time - arm_time) / 1000;
 *     
 *     gcs().send_text(MAV_SEVERITY_INFO, "Flight Time: %u.%03u seconds", 
 *                     flight_time_ms / 1000, flight_time_ms % 1000);
 * }
 * ```
 * 
 * **Performance Monitoring:**
 * ```cpp
 * // Track time from arm to takeoff
 * static uint64_t arm_timestamp = 0;
 * 
 * if (just_armed) {
 *     arm_timestamp = AP::arming().arm_time_us();
 * }
 * 
 * if (takeoff_detected && arm_timestamp > 0) {
 *     uint32_t arm_to_takeoff_ms = (AP_HAL::micros64() - arm_timestamp) / 1000;
 *     AP::logger().Write("ATKT", "TimeMS", "u", arm_to_takeoff_ms);
 * }
 * ```
 * 
 * **Mission Timing:**
 * ```cpp
 * // Calculate mission elapsed time
 * uint64_t mission_start_time = AP::arming().arm_time_us();
 * if (mission_start_time > 0) {
 *     uint32_t mission_elapsed_sec = (AP_HAL::micros64() - mission_start_time) / 1000000;
 *     // Update mission progress with elapsed time
 * }
 * ```
 */
uint64_t arm_time_us() const { return is_armed() ? last_arm_time_us : 0; }
```

### last_arm_method()

```cpp
/**
 * @brief Returns the method used for the most recent arming operation
 * 
 * @details Provides the arming method that was used in the last successful
 *          arm operation. This information is useful for logging, security
 *          auditing, and understanding how the vehicle became armed.
 * 
 * @return Method The arming method used in the last arm operation
 *         See [Method enumeration](enumerations.md#method-enumeration)
 * 
 * @note The returned value is only meaningful after at least one successful
 *       arming operation. Before the first arming, returns Method::UNKNOWN.
 * 
 * @warning This method returns the LAST arm method, not necessarily the
 *          method used for the CURRENT arming state if the vehicle has been
 *          armed and disarmed multiple times.
 * 
 * **Security Auditing Example:**
 * ```cpp
 * AP_Arming::Method arm_method = AP::arming().last_arm_method();
 * 
 * switch (arm_method) {
 *     case AP_Arming::Method::RUDDER:
 *         AP::logger().Write_Event(LogEvent::ARM_METHOD_RUDDER);
 *         break;
 *     case AP_Arming::Method::MAVLINK:
 *         AP::logger().Write_Event(LogEvent::ARM_METHOD_GCS);
 *         break;
 *     case AP_Arming::Method::SCRIPTING:
 *         gcs().send_text(MAV_SEVERITY_INFO, "Vehicle armed via scripting");
 *         break;
 *     default:
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Unknown arm method: %d", 
 *                         static_cast<int>(arm_method));
 *         break;
 * }
 * ```
 * 
 * **Operational Analysis:**
 * ```cpp
 * // Track arming method statistics
 * void update_arm_statistics() {
 *     if (AP::arming().is_armed()) {
 *         AP_Arming::Method method = AP::arming().last_arm_method();
 *         
 *         if (AP_Arming::method_is_GCS(method)) {
 *             gcs_arm_count++;
 *         } else if (method == AP_Arming::Method::RUDDER) {
 *             rudder_arm_count++;
 *         }
 *     }
 * }
 * ```
 */
Method last_arm_method() const { return _last_arm_method; }
```

### last_disarm_method()

```cpp
/**
 * @brief Returns the method used for the most recent disarming operation
 * 
 * @details Provides the disarming method that was used in the last disarm
 *          operation. Critical for understanding whether disarming was
 *          voluntary (pilot/GCS) or automatic (failsafe/emergency).
 * 
 * @return Method The disarming method used in the last disarm operation
 *         See [Method enumeration](enumerations.md#method-enumeration)
 * 
 * @note The returned value is only meaningful after at least one disarming
 *       operation. Before the first disarm, returns Method::UNKNOWN.
 * 
 * @warning Emergency disarm methods indicate safety-critical events that
 *          require immediate investigation and resolution before next flight.
 * 
 * **Emergency Analysis Example:**
 * ```cpp
 * AP_Arming::Method disarm_method = AP::arming().last_disarm_method();
 * 
 * // Check for emergency disarm conditions
 * switch (disarm_method) {
 *     case AP_Arming::Method::CRASH:
 *         gcs().send_text(MAV_SEVERITY_CRITICAL, "DISARMED: Crash Detected!");
 *         // Immediate safety inspection required
 *         break;
 *         
 *     case AP_Arming::Method::BATTERYFAILSAFE:
 *         gcs().send_text(MAV_SEVERITY_WARNING, "DISARMED: Battery Critical");
 *         // Check battery and charging system
 *         break;
 *         
 *     case AP_Arming::Method::EKFFAILSAFE:
 *         gcs().send_text(MAV_SEVERITY_CRITICAL, "DISARMED: Navigation Failure");
 *         // Check GPS, compass, and IMU systems
 *         break;
 *         
 *     case AP_Arming::Method::MAVLINK:
 *         gcs().send_text(MAV_SEVERITY_INFO, "DISARMED: Normal GCS Command");
 *         // Routine disarming - no action required
 *         break;
 * }
 * ```
 * 
 * **Flight Analysis Integration:**
 * ```cpp
 * // Post-flight analysis
 * void analyze_flight_completion() {
 *     AP_Arming::Method disarm_method = AP::arming().last_disarm_method();
 *     
 *     if (disarm_method == AP_Arming::Method::AUTOLANDED) {
 *         gcs().send_text(MAV_SEVERITY_INFO, "Mission completed successfully");
 *         mission_success_count++;
 *     } else if (disarm_method >= AP_Arming::Method::TERMINATION &&
 *                disarm_method <= AP_Arming::Method::DEADRECKON_FAILSAFE) {
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Flight ended due to failsafe");
 *         failsafe_disarm_count++;
 *         // Trigger maintenance inspection
 *     }
 * }
 * ```
 */
Method last_disarm_method() const { return _last_disarm_method; }
```

---

## Safety Check Methods

### pre_arm_checks()

```cpp
/**
 * @brief Executes comprehensive pre-arm safety validation
 * 
 * @details Performs the complete suite of safety checks required before arming
 *          the vehicle. This method aggregates over 30 individual safety check
 *          categories covering hardware, sensors, configuration, and operational
 *          readiness. It is the primary safety gate preventing unsafe vehicle operation.
 * 
 * @param[in] report Whether to report check failures via status text messages
 *                   true: Send failure messages to ground control station
 *                   false: Silent operation for internal validation
 * 
 * @return bool Overall safety check result
 *         - true: All enabled safety checks passed, vehicle ready for arming
 *         - false: One or more safety checks failed, arming not permitted
 * 
 * @note This method executes different check categories based on the
 *       ARMING_CHECK parameter bitmask. Disabled checks are skipped but
 *       still logged for reference.
 * 
 * @warning Bypassing failed pre-arm checks can result in vehicle loss,
 *          property damage, or injury. Always resolve check failures
 *          before attempting to arm the vehicle.
 * 
 * **Safety Check Categories Executed:**
 * 
 * | Category | Description | Failure Impact |
 * |----------|-------------|----------------|
 * | **Hardware Safety** | Safety switch, IOMCU, servo outputs | **CRITICAL** - Hardware malfunction |
 * | **IMU Heater** | Temperature stability for precision sensors | HIGH - Sensor accuracy |
 * | **Barometer** | Pressure sensor health and calibration | HIGH - Altitude control |
 * | **Inertial Sensors** | Gyro/accelerometer consistency and health | **CRITICAL** - Attitude control |
 * | **Compass** | Magnetometer calibration and field strength | **CRITICAL** - Heading accuracy |
 * | **GPS** | Position fix quality and configuration | HIGH - Navigation |
 * | **Battery** | Voltage, capacity, and health monitoring | **CRITICAL** - Power system |
 * | **Logging** | Data recording system readiness | MEDIUM - Flight analysis |
 * | **RC Transmitter** | Radio control system validation | HIGH - Manual control |
 * | **Mission** | Flight plan validation and safety | MEDIUM - Autonomous operation |
 * | **Rangefinder** | Distance sensor health | MEDIUM - Terrain following |
 * | **Servo/Motor** | Actuator output validation | **CRITICAL** - Control authority |
 * | **Board Voltage** | System power levels | **CRITICAL** - Electronic stability |
 * | **System Health** | CPU load, memory, watchdog | HIGH - System stability |
 * | **Terrain** | Terrain database and following | MEDIUM - Terrain awareness |
 * | **CAN Bus** | DroneCAN device health | MEDIUM - Peripheral devices |
 * | **Proximity** | Obstacle avoidance sensors | MEDIUM - Collision avoidance |
 * | **Camera** | Photography system readiness | LOW - Mission equipment |
 * | **OSD** | On-screen display functionality | LOW - Pilot interface |
 * | **Mount** | Gimbal system validation | LOW - Camera stability |
 * | **Emergency Stop** | E-stop switch status | **CRITICAL** - Emergency safety |
 * 
 * **Example Usage:**
 * ```cpp
 * // Standard pre-arm check with reporting
 * bool ready_to_arm = AP::arming().pre_arm_checks(true);
 * 
 * if (ready_to_arm) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "Pre-arm checks passed - Ready to arm");
 * } else {
 *     gcs().send_text(MAV_SEVERITY_WARNING, "Pre-arm checks failed - Check messages");
 * }
 * 
 * // Silent validation for internal logic
 * if (AP::arming().pre_arm_checks(false)) {
 *     enable_arm_button();
 * } else {
 *     disable_arm_button();
 * }
 * ```
 * 
 * **Periodic Validation:**
 * ```cpp
 * // Called by update() method at 1Hz
 * void periodic_safety_validation() {
 *     static uint32_t last_check_ms = 0;
 *     uint32_t now_ms = AP_HAL::millis();
 *     
 *     // Check every 30 seconds or on status change
 *     if (now_ms - last_check_ms > 30000) {
 *         bool result = AP::arming().pre_arm_checks(true);
 *         last_check_ms = now_ms;
 *         
 *         // Update ground station display
 *         update_prearm_status_display(result);
 *     }
 * }
 * ```
 * 
 * **Common Failure Resolution:**
 * - IMU failures: Perform accelerometer/gyro calibration
 * - Compass failures: Perform compass calibration, check for interference
 * - GPS failures: Wait for satellite lock, check antenna and receiver
 * - Battery failures: Check connections, verify battery health
 * - RC failures: Verify transmitter binding and calibration
 * - Mission failures: Validate waypoints and mission parameters
 */
virtual bool pre_arm_checks(bool report);
```

### arm_checks()

```cpp
/**
 * @brief Performs arm-time safety checks that require vehicle state changes
 * 
 * @details Executes safety checks that must be performed immediately before
 *          arming, as they require specific system state or have side effects
 *          that should not occur during routine pre-arm validation.
 * 
 * @param[in] method The arming method requesting validation
 * 
 * @return bool Arm-time check result
 *         - true: All arm-time checks passed, safe to complete arming
 *         - false: Arm-time checks failed, abort arming operation
 * 
 * @note These checks are separate from pre_arm_checks() because they:
 *       - Have side effects (prepare logging, configure GPS)
 *       - Require specific arming method validation
 *       - Must execute at exact moment of arming
 * 
 * @warning Failure of arm-time checks after pre-arm validation indicates
 *          a timing-sensitive safety issue that must be resolved.
 * 
 * **Arm-Time Check Categories:**
 * 
 * 1. **RC Input Validation** (if Method::RUDDER)
 *    - Validates rudder stick position and timing
 *    - Checks throttle stick at minimum position
 *    - Verifies rudder arming configuration enables requested method
 * 
 * 2. **GPS Final Configuration**
 *    - Calls prepare_for_arming() on GPS drivers
 *    - Finalizes GPS settings for optimal performance
 *    - Ensures all GPS instances are ready for navigation
 * 
 * 3. **Logging System Preparation**
 *    - Initializes high-rate logging for armed operation
 *    - Allocates logging buffers and storage
 *    - Validates logging system can support flight operation
 * 
 * **RC Arming Validation Example:**
 * ```cpp
 * // Internal RC check logic
 * bool validate_rc_arming(AP_Arming::Method method) {
 *     if (method == AP_Arming::Method::RUDDER) {
 *         // Check throttle at minimum
 *         if (rc().get_throttle_channel().get_control_in() > 50) {
 *             gcs().send_text(MAV_SEVERITY_WARNING, "Arm: Throttle not at minimum");
 *             return false;
 *         }
 *         
 *         // Verify rudder arming enabled
 *         if (get_rudder_arming_type() == RudderArming::IS_DISABLED) {
 *             gcs().send_text(MAV_SEVERITY_WARNING, "Arm: Rudder arming disabled");
 *             return false;
 *         }
 *     }
 *     return true;
 * }
 * ```
 * 
 * **GPS Preparation Integration:**
 * ```cpp
 * // GPS driver final setup
 * bool prepare_gps_for_flight() {
 *     if (!AP::gps().prepare_for_arming()) {
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Arm: GPS configuration failed");
 *         return false;
 *     }
 *     
 *     // GPS now configured for optimal flight performance
 *     return true;
 * }
 * ```
 * 
 * **Logging System Activation:**
 * ```cpp
 * // High-rate logging preparation
 * bool prepare_flight_logging() {
 *     AP_Logger *logger = AP_Logger::get_singleton();
 *     
 *     if (logger->logging_present()) {
 *         logger->PrepForArming();  // Allocate buffers, configure rates
 *         
 *         if (!logger->logging_started()) {
 *             gcs().send_text(MAV_SEVERITY_WARNING, "Arm: Logging failed to start");
 *             return false;
 *         }
 *     }
 *     
 *     return true;
 * }
 * ```
 */
virtual bool arm_checks(AP_Arming::Method method);
```

### get_last_prearm_checks_result()

```cpp
/**
 * @brief Returns the result of the most recent pre-arm check execution
 * 
 * @details Provides the cached result of the last pre_arm_checks() execution
 *          without re-running the checks. Useful for UI updates and status
 *          reporting when the current pre-arm state needs to be queried
 *          frequently without performance impact.
 * 
 * @return bool Last pre-arm check result
 *         - true: Most recent pre-arm checks passed
 *         - false: Most recent pre-arm checks failed
 * 
 * @note This method returns cached state updated by the periodic execution
 *       of pre_arm_checks() in the update() method. The result may be up to
 *       30 seconds old depending on when checks were last executed.
 * 
 * @warning Do not use this method for critical arming decisions. Always
 *          call pre_arm_checks() directly when making safety-critical
 *          determinations about vehicle readiness.
 * 
 * **UI Integration Example:**
 * ```cpp
 * // Update ground station display without re-running checks
 * void update_prearm_status_display() {
 *     bool prearm_status = AP::arming().get_last_prearm_checks_result();
 *     
 *     if (prearm_status) {
 *         display_status("PRE-ARM: READY", COLOR_GREEN);
 *     } else {
 *         display_status("PRE-ARM: FAIL", COLOR_RED);
 *     }
 * }
 * 
 * // High-frequency status updates without performance impact
 * void fast_status_update() {
 *     static bool last_prearm_state = false;
 *     bool current_prearm = AP::arming().get_last_prearm_checks_result();
 *     
 *     if (current_prearm != last_prearm_state) {
 *         // State changed - update displays
 *         update_prearm_led(current_prearm);
 *         update_prearm_audio(current_prearm);
 *         last_prearm_state = current_prearm;
 *     }
 * }
 * ```
 * 
 * **Performance Monitoring:**
 * ```cpp
 * // Monitor pre-arm check frequency and results
 * void log_prearm_statistics() {
 *     static uint32_t last_log_ms = 0;
 *     static uint32_t pass_count = 0;
 *     static uint32_t fail_count = 0;
 *     
 *     uint32_t now_ms = AP_HAL::millis();
 *     
 *     if (AP::arming().get_last_prearm_checks_result()) {
 *         pass_count++;
 *     } else {
 *         fail_count++;
 *     }
 *     
 *     // Log statistics every 5 minutes
 *     if (now_ms - last_log_ms > 300000) {
 *         float pass_rate = 100.0f * pass_count / (pass_count + fail_count);
 *         AP::logger().Write("PARM", "PassPct", "f", pass_rate);
 *         
 *         pass_count = fail_count = 0;
 *         last_log_ms = now_ms;
 *     }
 * }
 * ```
 */
bool get_last_prearm_checks_result() const { return last_prearm_checks_result; }
```

### get_enabled_checks()

```cpp
/**
 * @brief Returns bitmask of currently enabled safety checks
 * 
 * @details Provides the current ARMING_CHECK parameter value as a bitmask
 *          indicating which safety check categories are enabled. This allows
 *          external systems to understand which checks will be performed
 *          and adjust behavior accordingly.
 * 
 * @return uint32_t Bitmask of enabled check categories
 *         Each bit corresponds to a Check enumeration value
 *         See [Check enumeration](enumerations.md#check-enumeration)
 * 
 * @note The bitmask directly corresponds to the ARMING_CHECK parameter
 *       value, allowing runtime configuration of which safety checks
 *       are performed before arming.
 * 
 * @warning Disabling safety checks reduces protection against dangerous
 *          conditions. Only disable checks in controlled environments
 *          with appropriate alternative safety measures.
 * 
 * **Check Status Analysis:**
 * ```cpp
 * uint32_t enabled_checks = AP::arming().get_enabled_checks();
 * 
 * // Check if critical safety checks are enabled
 * if (enabled_checks & uint32_t(AP_Arming::Check::ALL)) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "All safety checks enabled");
 * } else {
 *     // Analyze individual check categories
 *     if (enabled_checks & uint32_t(AP_Arming::Check::GPS)) {
 *         gcs().send_text(MAV_SEVERITY_INFO, "GPS checks enabled");
 *     }
 *     
 *     if (enabled_checks & uint32_t(AP_Arming::Check::COMPASS)) {
 *         gcs().send_text(MAV_SEVERITY_INFO, "Compass checks enabled");
 *     }
 *     
 *     if (!(enabled_checks & uint32_t(AP_Arming::Check::BATTERY))) {
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Battery checks DISABLED");
 *     }
 * }
 * ```
 * 
 * **Safety Validation:**
 * ```cpp
 * // Validate minimum safety check configuration
 * bool validate_minimum_safety() {
 *     uint32_t enabled = AP::arming().get_enabled_checks();
 *     uint32_t critical_checks = 
 *         uint32_t(AP_Arming::Check::INS) |
 *         uint32_t(AP_Arming::Check::COMPASS) |
 *         uint32_t(AP_Arming::Check::VOLTAGE) |
 *         uint32_t(AP_Arming::Check::BATTERY);
 *     
 *     if ((enabled & critical_checks) != critical_checks) {
 *         gcs().send_text(MAV_SEVERITY_CRITICAL, 
 *                         "WARNING: Critical safety checks disabled!");
 *         return false;
 *     }
 *     
 *     return true;
 * }
 * ```
 * 
 * **Configuration Reporting:**
 * ```cpp
 * // Report current safety configuration to ground station
 * void report_safety_configuration() {
 *     uint32_t checks = AP::arming().get_enabled_checks();
 *     
 *     gcs().send_text(MAV_SEVERITY_INFO, "Safety Config: 0x%08X", checks);
 *     
 *     if (checks == 0) {
 *         gcs().send_text(MAV_SEVERITY_CRITICAL, "ALL SAFETY CHECKS DISABLED!");
 *     } else if (checks & uint32_t(AP_Arming::Check::ALL)) {
 *         gcs().send_text(MAV_SEVERITY_INFO, "Full safety validation active");
 *     } else {
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Partial safety validation");
 *     }
 * }
 * ```
 */
uint32_t get_enabled_checks() const;
```

---

## Configuration Methods

### get_rudder_arming_type()

```cpp
/**
 * @brief Returns current rudder arming configuration
 * 
 * @details Queries the ARMING_RUDDER parameter to determine the current
 *          rudder-based arming behavior. This setting controls whether
 *          pilots can arm and/or disarm the vehicle using RC stick gestures.
 * 
 * @return RudderArming Current rudder arming configuration
 *         - RudderArming::IS_DISABLED: Rudder arming completely disabled
 *         - RudderArming::ARMONLY: Rudder can arm but not disarm
 *         - RudderArming::ARMDISARM: Rudder can both arm and disarm
 * 
 * @note Default behavior varies by vehicle type:
 *       - Fixed-wing aircraft: ARMONLY (prevents accidental in-flight disarm)
 *       - Multirotors: ARMDISARM (traditional full rudder control)
 * 
 * @warning Rudder disarming during flight will cause immediate loss of
 *          control and vehicle crash. Use ARMONLY for aircraft where
 *          accidental disarming is a significant risk.
 * 
 * **Security Configuration Example:**
 * ```cpp
 * // Configure rudder arming based on operational environment
 * void configure_rudder_security() {
 *     AP_Arming::RudderArming current = AP::arming().get_rudder_arming_type();
 *     
 *     switch (operational_mode) {
 *         case TRAINING_MODE:
 *             // Disable rudder arming for student safety
 *             if (current != AP_Arming::RudderArming::IS_DISABLED) {
 *                 gcs().send_text(MAV_SEVERITY_INFO, "Disabling rudder arming for training");
 *                 // Set ARMING_RUDDER = 0
 *             }
 *             break;
 *             
 *         case EXPERIENCED_PILOT:
 *             // Enable rudder arm-only for safety
 *             if (current != AP_Arming::RudderArming::ARMONLY) {
 *                 gcs().send_text(MAV_SEVERITY_INFO, "Enabling rudder arm-only");
 *                 // Set ARMING_RUDDER = 1
 *             }
 *             break;
 *             
 *         case EMERGENCY_RECOVERY:
 *             // Enable full rudder control for maximum access
 *             if (current != AP_Arming::RudderArming::ARMDISARM) {
 *                 gcs().send_text(MAV_SEVERITY_INFO, "Enabling full rudder control");
 *                 // Set ARMING_RUDDER = 2
 *             }
 *             break;
 *     }
 * }
 * ```
 * 
 * **Safety Validation:**
 * ```cpp
 * // Validate rudder configuration for vehicle type
 * bool validate_rudder_safety() {
 *     AP_Arming::RudderArming config = AP::arming().get_rudder_arming_type();
 *     
 *     if (vehicle_type == FIXED_WING) {
 *         if (config == AP_Arming::RudderArming::ARMDISARM) {
 *             gcs().send_text(MAV_SEVERITY_WARNING, 
 *                             "Fixed-wing with rudder disarm - Risk of in-flight disarm!");
 *             return false;
 *         }
 *     }
 *     
 *     if (shared_vehicle_environment) {
 *         if (config != AP_Arming::RudderArming::IS_DISABLED) {
 *             gcs().send_text(MAV_SEVERITY_WARNING,
 *                             "Shared vehicle should disable rudder arming");
 *             return false;
 *         }
 *     }
 *     
 *     return true;
 * }
 * ```
 * 
 * **User Interface Integration:**
 * ```cpp
 * // Display current rudder arming status
 * void display_rudder_status() {
 *     AP_Arming::RudderArming config = AP::arming().get_rudder_arming_type();
 *     
 *     switch (config) {
 *         case AP_Arming::RudderArming::IS_DISABLED:
 *             display_message("Rudder Arming: DISABLED", COLOR_RED);
 *             break;
 *         case AP_Arming::RudderArming::ARMONLY:
 *             display_message("Rudder Arming: ARM ONLY", COLOR_YELLOW);
 *             break;
 *         case AP_Arming::RudderArming::ARMDISARM:
 *             display_message("Rudder Arming: ARM + DISARM", COLOR_GREEN);
 *             break;
 *     }
 * }
 * ```
 */
RudderArming get_rudder_arming_type() const { return (RudderArming)_rudder_arming.get(); }
```

### option_enabled()

```cpp
/**
 * @brief Checks if a specific arming option flag is enabled
 * 
 * @details Queries the ARMING_OPTIONS parameter to determine if a specific
 *          behavioral option is enabled. These options modify display behavior
 *          and operational characteristics of the arming system.
 * 
 * @param[in] option The option flag to check
 *                   See [Option enumeration](enumerations.md#option-enumeration)
 * 
 * @return bool Option enablement status
 *         - true: Specified option is enabled
 *         - false: Specified option is disabled
 * 
 * @note Available options control display and reporting behavior:
 *       - DISABLE_PREARM_DISPLAY: Suppresses pre-arm failure messages
 *       - DISABLE_STATUSTEXT_ON_STATE_CHANGE: Suppresses arm/disarm status messages
 * 
 * @warning Disabling status displays may reduce pilot situational awareness.
 *          Ensure alternative methods for safety status communication.
 * 
 * **Display Control Example:**
 * ```cpp
 * // Check if pre-arm display is disabled
 * bool should_show_prearm_failures() {
 *     return !AP::arming().option_enabled(AP_Arming::Option::DISABLE_PREARM_DISPLAY);
 * }
 * 
 * void report_prearm_failure(const char* message) {
 *     if (should_show_prearm_failures()) {
 *         gcs().send_text(MAV_SEVERITY_WARNING, "PreArm: %s", message);
 *     } else {
 *         // Log failure but don't display to pilot
 *         AP::logger().Write_Message("PreArm failed: %s", message);
 *     }
 * }
 * ```
 * 
 * **Bandwidth Management:**
 * ```cpp
 * // Reduce telemetry traffic for low-bandwidth links
 * void configure_low_bandwidth_mode() {
 *     bool disable_status = AP::arming().option_enabled(
 *         AP_Arming::Option::DISABLE_STATUSTEXT_ON_STATE_CHANGE);
 *     
 *     if (!disable_status && link_bandwidth_limited()) {
 *         gcs().send_text(MAV_SEVERITY_INFO, 
 *                         "Consider setting ARMING_OPTIONS bit 1 for low bandwidth");
 *     }
 * }
 * 
 * void handle_arm_disarm_event(bool armed) {
 *     // Always log the event
 *     AP::logger().Write_Event(armed ? LogEvent::ARMED : LogEvent::DISARMED);
 *     
 *     // Conditionally send status text
 *     if (!AP::arming().option_enabled(AP_Arming::Option::DISABLE_STATUSTEXT_ON_STATE_CHANGE)) {
 *         gcs().send_text(MAV_SEVERITY_INFO, "Vehicle %s", armed ? "ARMED" : "DISARMED");
 *     }
 * }
 * ```
 * 
 * **Autonomous Operations:**
 * ```cpp
 * // Configure for autonomous missions with minimal pilot interface
 * void setup_autonomous_operation() {
 *     // Check current option configuration
 *     bool prearm_display_disabled = AP::arming().option_enabled(
 *         AP_Arming::Option::DISABLE_PREARM_DISPLAY);
 *         
 *     bool status_messages_disabled = AP::arming().option_enabled(
 *         AP_Arming::Option::DISABLE_STATUSTEXT_ON_STATE_CHANGE);
 *     
 *     if (!prearm_display_disabled || !status_messages_disabled) {
 *         gcs().send_text(MAV_SEVERITY_INFO, 
 *                         "Autonomous mode - consider disabling status messages");
 *         gcs().send_text(MAV_SEVERITY_INFO, 
 *                         "Set ARMING_OPTIONS = 3 to reduce message traffic");
 *     }
 * }
 * ```
 */
bool option_enabled(Option option) const {
    return (_arming_options & uint32_t(option)) != 0;
}
```

### compass_magfield_expected()

```cpp
/**
 * @brief Returns expected magnetic field strength for compass validation
 * 
 * @details Provides the expected magnetic field strength used for compass
 *          health validation. This value represents the nominal Earth's
 *          magnetic field strength and is used to validate compass readings
 *          are within reasonable bounds.
 * 
 * @return uint16_t Expected magnetic field strength in milligauss
 *                  Default: 530 milligauss (0.53 Gauss)
 * 
 * @note The Earth's magnetic field varies by location but averages around
 *       0.5 Gauss (500 milligauss). The default value provides reasonable
 *       validation for most global locations.
 * 
 * @warning Compass readings significantly outside the expected range
 *          indicate calibration issues, interference, or hardware failure
 *          that must be resolved before safe flight.
 * 
 * **Compass Validation Example:**
 * ```cpp
 * // Validate compass field strength
 * bool validate_compass_field_strength() {
 *     uint16_t expected_field = AP::arming().compass_magfield_expected();
 *     
 *     // Get current compass reading
 *     const Compass &compass = AP::compass();
 *     Vector3f field = compass.get_field(0);
 *     uint16_t current_field = field.length();
 *     
 *     // Calculate acceptable range (±35% typical)
 *     uint16_t min_field = expected_field * 0.65f;  // 345 milligauss
 *     uint16_t max_field = expected_field * 1.65f;  // 875 milligauss
 *     
 *     if (current_field < min_field) {
 *         gcs().send_text(MAV_SEVERITY_WARNING, 
 *                         "Compass field too weak: %d mG (expected %d mG)", 
 *                         current_field, expected_field);
 *         return false;
 *     }
 *     
 *     if (current_field > max_field) {
 *         gcs().send_text(MAV_SEVERITY_WARNING,
 *                         "Compass field too strong: %d mG (expected %d mG)",
 *                         current_field, expected_field);
 *         return false;
 *     }
 *     
 *     return true;
 * }
 * ```
 * 
 * **Calibration Validation:**
 * ```cpp
 * // Check compass calibration quality
 * void evaluate_compass_calibration() {
 *     uint16_t expected = AP::arming().compass_magfield_expected();
 *     const Compass &compass = AP::compass();
 *     
 *     for (uint8_t i = 0; i < compass.get_count(); i++) {
 *         if (!compass.healthy(i)) continue;
 *         
 *         Vector3f field = compass.get_field(i);
 *         uint16_t magnitude = field.length();
 *         
 *         float deviation = fabsf(magnitude - expected) / expected * 100.0f;
 *         
 *         if (deviation > 20.0f) {
 *             gcs().send_text(MAV_SEVERITY_WARNING,
 *                             "Compass %d: %d mG (%.1f%% deviation)",
 *                             i, magnitude, deviation);
 *         } else {
 *             gcs().send_text(MAV_SEVERITY_INFO,
 *                             "Compass %d: Good calibration (%.1f%% deviation)",
 *                             i, deviation);
 *         }
 *     }
 * }
 * ```
 * 
 * **Geographic Compensation:**
 * ```cpp
 * // Adjust expected field for geographic location (advanced usage)
 * uint16_t get_location_adjusted_field(float latitude, float longitude) {
 *     uint16_t base_expected = AP::arming().compass_magfield_expected();
 *     
 *     // Get theoretical field strength for location
 *     float declination, inclination, intensity;
 *     AP_Declination::get_mag_field_ef(latitude, longitude, 
 *                                      &declination, &inclination, &intensity);
 *     
 *     // Convert intensity from Gauss to milligauss
 *     uint16_t location_expected = intensity * 1000;
 *     
 *     gcs().send_text(MAV_SEVERITY_INFO,
 *                     "Expected field: %d mG (base), %d mG (location)",
 *                     base_expected, location_expected);
 *     
 *     return location_expected;
 * }
 * ```
 */
uint16_t compass_magfield_expected() const;
```

---

## Auxiliary Authorization

```cpp
#if AP_ARMING_AUX_AUTH_ENABLED
```

### get_aux_auth_id()

```cpp
/**
 * @brief Retrieves an available auxiliary authorization ID
 * 
 * @details Allocates and returns an auxiliary authorization ID for external
 *          authorization systems. This enables external scripts, companion
 *          computers, or security systems to participate in the arming
 *          authorization process.
 * 
 * @param[out] auth_id Reference to store the allocated authorization ID
 * 
 * @return bool Authorization ID allocation result
 *         - true: Successfully allocated auth_id, authorization system can proceed
 *         - false: No available auth_id slots, allocation failed
 * 
 * @note Maximum of 3 concurrent auxiliary authorizers supported.
 *       Authorization IDs are automatically managed and recycled.
 * 
 * @warning External authorization systems must respond within reasonable
 *          time limits or the arming process will report waiting status.
 *          Implement timeout handling in authorization logic.
 * 
 * **External Authorization Example:**
 * ```cpp
 * // Companion computer authorization system
 * class SecurityAuthorizationSystem {
 * private:
 *     uint8_t auth_id;
 *     bool id_allocated;
 *     
 * public:
 *     bool initialize() {
 *         if (AP::arming().get_aux_auth_id(auth_id)) {
 *             id_allocated = true;
 *             gcs().send_text(MAV_SEVERITY_INFO, 
 *                             "Security auth allocated ID: %d", auth_id);
 *             return true;
 *         } else {
 *             gcs().send_text(MAV_SEVERITY_ERROR, 
 *                             "Failed to allocate security auth ID");
 *             return false;
 *         }
 *     }
 *     
 *     void process_authorization_request() {
 *         if (!id_allocated) return;
 *         
 *         // Perform security validation
 *         bool auth_passed = validate_security_tokens() &&
 *                           check_operator_credentials() &&
 *                           verify_mission_authorization();
 *         
 *         if (auth_passed) {
 *             AP::arming().set_aux_auth_passed(auth_id);
 *         } else {
 *             AP::arming().set_aux_auth_failed(auth_id, "Security validation failed");
 *         }
 *     }
 * };
 * ```
 * 
 * **Scripting Integration:**
 * ```lua
 * -- Lua script auxiliary authorization
 * local auth_id = nil
 * 
 * function init()
 *     local success, id = arming:get_aux_auth_id()
 *     if success then
 *         auth_id = id
 *         gcs:send_text(0, string.format("Script auth ID: %d", auth_id))
 *         return update, 1000  -- Check every second
 *     else
 *         gcs:send_text(4, "Script auth allocation failed")
 *         return
 *     end
 * end
 * 
 * function update()
 *     if auth_id then
 *         -- Custom authorization logic
 *         local auth_result = check_custom_conditions()
 *         
 *         if auth_result.passed then
 *             arming:set_aux_auth_passed(auth_id)
 *         elseif auth_result.failed then
 *             arming:set_aux_auth_failed(auth_id, auth_result.reason)
 *         end
 *         -- If neither passed nor failed, continue waiting
 *     end
 *     
 *     return update, 1000
 * end
 * ```
 */
bool get_aux_auth_id(uint8_t& auth_id);
```

### set_aux_auth_passed()

```cpp
/**
 * @brief Marks auxiliary authorization as passed for given ID
 * 
 * @details Signals that the external authorization system identified by
 *          auth_id has completed validation and approves arming. This
 *          contributes to the overall arming authorization process.
 * 
 * @param[in] auth_id The authorization ID to mark as passed
 *                    Must be a valid ID previously obtained from get_aux_auth_id()
 * 
 * @note This method is thread-safe and can be called from external threads,
 *       interrupt handlers, or different execution contexts.
 * 
 * @warning Only call this method after thorough validation by the external
 *          authorization system. False authorization can compromise safety.
 * 
 * **Security System Integration:**
 * ```cpp
 * // Advanced security authorization system
 * class AdvancedSecurityAuth {
 * private:
 *     uint8_t auth_id;
 *     uint32_t last_auth_time;
 *     
 * public:
 *     void process_biometric_scan(const BiometricData& data) {
 *         // Biometric validation
 *         if (validate_fingerprint(data.fingerprint) &&
 *             validate_facial_recognition(data.face_data) &&
 *             validate_voice_print(data.voice_sample)) {
 *             
 *             // Multi-factor authentication passed
 *             last_auth_time = AP_HAL::millis();
 *             AP::arming().set_aux_auth_passed(auth_id);
 *             
 *             gcs().send_text(MAV_SEVERITY_INFO, 
 *                             "Biometric authorization PASSED");
 *             
 *         } else {
 *             AP::arming().set_aux_auth_failed(auth_id, 
 *                                              "Biometric authentication failed");
 *         }
 *     }
 *     
 *     // Periodic re-validation for extended operations
 *     void periodic_validation() {
 *         uint32_t now = AP_HAL::millis();
 *         
 *         // Re-authorize every 30 minutes
 *         if (now - last_auth_time > 1800000) {
 *             request_reauthorization();
 *         }
 *     }
 * };
 * ```
 * 
 * **Mission-Specific Authorization:**
 * ```cpp
 * // Mission authorization based on flight plan
 * void authorize_mission_flight() {
 *     uint8_t mission_auth_id;
 *     
 *     if (AP::arming().get_aux_auth_id(mission_auth_id)) {
 *         
 *         // Validate flight plan against restrictions
 *         bool mission_approved = 
 *             validate_flight_zone() &&
 *             check_weather_conditions() &&
 *             verify_airspace_clearance() &&
 *             confirm_emergency_procedures();
 *         
 *         if (mission_approved) {
 *             AP::arming().set_aux_auth_passed(mission_auth_id);
 *             
 *             gcs().send_text(MAV_SEVERITY_INFO, 
 *                             "Mission authorization APPROVED");
 *                             
 *             // Log authorization details
 *             AP::logger().Write_Message("Mission auth: Approved by flight ops");
 *             
 *         } else {
 *             AP::arming().set_aux_auth_failed(mission_auth_id,
 *                                              "Mission plan not approved");
 *         }
 *     }
 * }
 * ```
 */
void set_aux_auth_passed(uint8_t auth_id);
```

### set_aux_auth_failed()

```cpp
/**
 * @brief Marks auxiliary authorization as failed with reason
 * 
 * @details Signals that the external authorization system identified by
 *          auth_id has completed validation and denies arming authorization.
 *          Includes a human-readable failure reason for operator information.
 * 
 * @param[in] auth_id The authorization ID to mark as failed
 *                    Must be a valid ID previously obtained from get_aux_auth_id()
 * @param[in] fail_msg Reason for authorization failure (max 42 characters)
 *                     Will be displayed to operator via ground control station
 * 
 * @note The failure message is truncated to fit within statustext message
 *       limits. Keep messages concise but informative.
 * 
 * @warning Authorization failures prevent arming until the underlying issue
 *          is resolved and authorization is retried or reset.
 * 
 * **Security Failure Handling:**
 * ```cpp
 * // Comprehensive security validation with detailed failure reporting
 * class SecurityValidator {
 * private:
 *     uint8_t security_auth_id;
 *     
 *     struct SecurityCheck {
 *         const char* name;
 *         bool (*check_func)();
 *         const char* fail_message;
 *     };
 *     
 *     SecurityCheck security_checks[5] = {
 *         {"Operator Auth", check_operator_credentials, "Invalid operator credentials"},
 *         {"Device Auth", check_device_certificate, "Device certificate invalid"},
 *         {"Network Auth", check_secure_connection, "Secure connection required"},
 *         {"Time Auth", check_time_validity, "Operation outside allowed hours"},
 *         {"Location Auth", check_authorized_location, "Unauthorized location"}
 *     };
 *     
 * public:
 *     void perform_comprehensive_security_check() {
 *         for (const auto& check : security_checks) {
 *             if (!check.check_func()) {
 *                 // Specific failure detected
 *                 AP::arming().set_aux_auth_failed(security_auth_id, check.fail_message);
 *                 
 *                 // Log detailed failure information
 *                 AP::logger().Write_Message("Security fail: %s", check.name);
 *                 
 *                 // Alert security monitoring system
 *                 send_security_alert(check.name, check.fail_message);
 *                 
 *                 return;  // Stop on first failure
 *             }
 *         }
 *         
 *         // All checks passed
 *         AP::arming().set_aux_auth_passed(security_auth_id);
 *         AP::logger().Write_Message("Security validation: PASSED");
 *     }
 * };
 * ```
 * 
 * **Regulatory Compliance Checking:**
 * ```cpp
 * // Regulatory compliance authorization
 * void check_regulatory_compliance() {
 *     uint8_t compliance_auth_id;
 *     
 *     if (AP::arming().get_aux_auth_id(compliance_auth_id)) {
 *         
 *         // Check various regulatory requirements
 *         if (!check_pilot_certification()) {
 *             AP::arming().set_aux_auth_failed(compliance_auth_id,
 *                                              "Pilot certification expired");
 *             return;
 *         }
 *         
 *         if (!check_vehicle_registration()) {
 *             AP::arming().set_aux_auth_failed(compliance_auth_id,
 *                                              "Vehicle registration invalid");
 *             return;
 *         }
 *         
 *         if (!check_flight_authorization()) {
 *             AP::arming().set_aux_auth_failed(compliance_auth_id,
 *                                              "Flight not authorized");
 *             return;
 *         }
 *         
 *         if (!check_weather_minimums()) {
 *             AP::arming().set_aux_auth_failed(compliance_auth_id,
 *                                              "Weather below minimums");
 *             return;
 *         }
 *         
 *         // All regulatory checks passed
 *         AP::arming().set_aux_auth_passed(compliance_auth_id);
 *     }
 * }
 * ```
 * 
 * **Failure Message Guidelines:**
 * - Keep messages under 42 characters for full display
 * - Use clear, actionable language
 * - Avoid technical jargon when possible
 * - Include specific failure reason, not just "failed"
 * 
 * **Example Messages:**
 * - "Invalid operator credentials"
 * - "Flight plan not approved"
 * - "Weather conditions unsafe"
 * - "Security token expired"
 * - "Maintenance overdue"
 */
void set_aux_auth_failed(uint8_t auth_id, const char* fail_msg);
```

### reset_all_aux_auths()

```cpp
/**
 * @brief Resets all auxiliary authorization states to pending
 * 
 * @details Clears all auxiliary authorization results and returns all
 *          authorization systems to the "no response" state. This forces
 *          re-authorization from all external systems before arming can
 *          proceed.
 * 
 * @note This method is automatically called during initialization and
 *       when authorization configuration changes. It can also be called
 *       manually to force fresh authorization validation.
 * 
 * @warning Resetting authorizations will prevent arming until all external
 *          authorization systems respond with either pass or fail status.
 * 
 * **System Reconfiguration Example:**
 * ```cpp
 * // Reset authorizations when security configuration changes
 * void handle_security_config_change() {
 *     gcs().send_text(MAV_SEVERITY_INFO, 
 *                     "Security config changed - resetting authorizations");
 *     
 *     // Clear all existing authorizations
 *     AP::arming().reset_all_aux_auths();
 *     
 *     // Reinitialize authorization systems
 *     reinitialize_security_systems();
 *     reinitialize_mission_authorization();
 *     reinitialize_compliance_checks();
 *     
 *     gcs().send_text(MAV_SEVERITY_INFO,
 *                     "All authorization systems reset - re-auth required");
 * }
 * ```
 * 
 * **Periodic Authorization Refresh:**
 * ```cpp
 * // Implement periodic re-authorization for long-duration operations
 * class PeriodicAuthManager {
 * private:
 *     uint32_t last_auth_reset_ms;
 *     static constexpr uint32_t AUTH_REFRESH_INTERVAL_MS = 3600000;  // 1 hour
 *     
 * public:
 *     void check_periodic_refresh() {
 *         uint32_t now_ms = AP_HAL::millis();
 *         
 *         if (now_ms - last_auth_reset_ms > AUTH_REFRESH_INTERVAL_MS) {
 *             gcs().send_text(MAV_SEVERITY_INFO,
 *                             "Periodic auth refresh - resetting all authorizations");
 *             
 *             AP::arming().reset_all_aux_auths();
 *             last_auth_reset_ms = now_ms;
 *             
 *             // Trigger re-authorization from all systems
 *             trigger_reauthorization_sequence();
 *         }
 *     }
 *     
 *     void trigger_reauthorization_sequence() {
 *         // Notify all authorization systems to restart validation
 *         security_system.restart_authorization();
 *         mission_system.restart_authorization();
 *         compliance_system.restart_authorization();
 *     }
 * };
 * ```
 * 
 * **Emergency Authorization Reset:**
 * ```cpp
 * // Emergency reset for troubleshooting authorization issues
 * void emergency_auth_reset() {
 *     gcs().send_text(MAV_SEVERITY_WARNING,
 *                     "EMERGENCY: Resetting all auxiliary authorizations");
 *     
 *     // Reset all authorization states
 *     AP::arming().reset_all_aux_auths();
 *     
 *     // Log the emergency reset
 *     AP::logger().Write_Event(LogEvent::AUX_AUTH_EMERGENCY_RESET);
 *     
 *     // Provide guidance to operator
 *     gcs().send_text(MAV_SEVERITY_INFO,
 *                     "All auth systems reset - check authorization status");
 *     gcs().send_text(MAV_SEVERITY_INFO,
 *                     "Wait for auth systems to complete validation");
 * }
 * ```
 * 
 * **Authorization Status Monitoring:**
 * ```cpp
 * // Monitor authorization system health after reset
 * void monitor_post_reset_status() {
 *     static uint32_t reset_timestamp = 0;
 *     static bool reset_reported = false;
 *     
 *     if (authorization_was_recently_reset()) {
 *         reset_timestamp = AP_HAL::millis();
 *         reset_reported = false;
 *     }
 *     
 *     if (reset_timestamp > 0 && !reset_reported) {
 *         uint32_t elapsed_ms = AP_HAL::millis() - reset_timestamp;
 *         
 *         // Check if authorization systems are responding
 *         if (elapsed_ms > 30000) {  // 30 second timeout
 *             gcs().send_text(MAV_SEVERITY_WARNING,
 *                             "Authorization systems not responding after reset");
 *             reset_reported = true;
 *         }
 *     }
 * }
 * ```
 */
void reset_all_aux_auths();
```

```cpp
#endif  // AP_ARMING_AUX_AUTH_ENABLED
```

---

## Utility Methods

### send_arm_disarm_statustext()

```cpp
/**
 * @brief Sends arm/disarm status message to ground control station
 * 
 * @details Transmits a formatted status text message to all connected ground
 *          control stations, prefixed with appropriate arming context. This
 *          method respects the ARMING_OPTIONS parameter settings for message
 *          suppression.
 * 
 * @param[in] string The status message to transmit
 *                   Should be clear, concise, and actionable
 * 
 * @note Messages are automatically prefixed with "PreArm: " or "Arm: "
 *       depending on the current arming check context.
 * 
 * @warning Messages may be suppressed if DISABLE_STATUSTEXT_ON_STATE_CHANGE
 *          option is enabled. Ensure critical information is also logged.
 * 
 * **Standard Usage Example:**
 * ```cpp
 * // Custom arming check with status reporting
 * bool check_custom_safety_condition() {
 *     if (!custom_safety_device.is_healthy()) {
 *         AP::arming().send_arm_disarm_statustext("Custom safety device failed");
 *         return false;
 *     }
 *     
 *     if (!custom_safety_device.is_calibrated()) {
 *         AP::arming().send_arm_disarm_statustext("Custom device needs calibration");
 *         return false;
 *     }
 *     
 *     return true;
 * }
 * ```
 * 
 * **Vehicle-Specific Messaging:**
 * ```cpp
 * // Vehicle-specific safety warnings
 * void report_vehicle_specific_issues() {
 *     if (vehicle_type == HELICOPTER) {
 *         if (!rotor_speed_controller.is_ready()) {
 *             AP::arming().send_arm_disarm_statustext("Rotor speed controller not ready");
 *         }
 *         
 *         if (collective_pitch_out_of_range()) {
 *             AP::arming().send_arm_disarm_statustext("Collective pitch position unsafe");
 *         }
 *     }
 *     
 *     if (vehicle_type == FIXED_WING) {
 *         if (!airspeed_sensor.is_healthy()) {
 *             AP::arming().send_arm_disarm_statustext("Airspeed sensor required for plane");
 *         }
 *     }
 * }
 * ```
 * 
 * **Progressive Status Reporting:**
 * ```cpp
 * // Multi-stage status reporting for complex checks
 * void report_gps_status() {
 *     const AP_GPS &gps = AP::gps();
 *     
 *     if (gps.num_sensors() == 0) {
 *         AP::arming().send_arm_disarm_statustext("No GPS detected");
 *         return;
 *     }
 *     
 *     if (gps.status() < AP_GPS::GPS_OK_FIX_3D) {
 *         AP::arming().send_arm_disarm_statustext("Waiting for GPS 3D fix");
 *         return;
 *     }
 *     
 *     if (gps.get_hdop() > 200) {  // 2.0 HDOP
 *         AP::arming().send_arm_disarm_statustext("GPS accuracy poor - wait for better fix");
 *         return;
 *     }
 *     
 *     if (gps.num_sats() < 6) {
 *         AP::arming().send_arm_disarm_statustext("Need more GPS satellites");
 *         return;
 *     }
 * }
 * ```
 * 
 * **Contextual Message Formatting:**
 * ```cpp
 * // Provide actionable guidance in status messages
 * void report_actionable_failures() {
 *     // Instead of just "Compass failed"
 *     AP::arming().send_arm_disarm_statustext("Compass cal required - use GCS");
 *     
 *     // Instead of just "Battery low"
 *     AP::arming().send_arm_disarm_statustext("Battery <10.5V - charge before flight");
 *     
 *     // Instead of just "RC failed"
 *     AP::arming().send_arm_disarm_statustext("RC not detected - check transmitter");
 *     
 *     // Instead of just "Mission invalid"
 *     AP::arming().send_arm_disarm_statustext("Mission has no takeoff command");
 * }
 * ```
 * 
 * **Message Suppression Handling:**
 * ```cpp
 * // Ensure critical messages are preserved even when suppressed
 * void send_critical_safety_message(const char* message) {
 *     // Always log critical messages
 *     AP::logger().Write_Message("CRITICAL: %s", message);
 *     
 *     // Send via normal status text (may be suppressed)
 *     AP::arming().send_arm_disarm_statustext(message);
 *     
 *     // For truly critical issues, consider direct GCS messaging
 *     if (is_safety_critical_message(message)) {
 *         gcs().send_text(MAV_SEVERITY_CRITICAL, "SAFETY: %s", message);
 *     }
 * }
 * ```
 */
void send_arm_disarm_statustext(const char *string) const;
```

---

## Static Methods

### method_is_GCS()

```cpp
/**
 * @brief Determines if an arming method originates from ground control station
 * 
 * @details Checks whether the specified arming method represents a command
 *          from a ground control station (GCS) rather than other sources like
 *          RC transmitter, failsafe systems, or internal automation.
 * 
 * @param[in] method The arming method to evaluate
 * 
 * @return bool Ground control station origin status
 *         - true: Method originates from ground control station command
 *         - false: Method originates from other source (RC, failsafe, etc.)
 * 
 * @note Currently identifies MAVLINK and DDS methods as GCS-originated.
 *       This classification helps distinguish between pilot-initiated and
 *       computer-initiated arming commands.
 * 
 * @warning GCS methods may require different validation or authorization
 *          procedures compared to direct pilot control methods.
 * 
 * **Authorization Differentiation:**
 * ```cpp
 * // Apply different authorization rules based on command source
 * bool validate_arming_authorization(AP_Arming::Method method) {
 *     if (AP_Arming::method_is_GCS(method)) {
 *         // GCS commands - verify digital authorization
 *         if (!verify_gcs_authorization_token()) {
 *             gcs().send_text(MAV_SEVERITY_WARNING, "GCS authorization required");
 *             return false;
 *         }
 *         
 *         // Check GCS connection security
 *         if (!gcs_connection_is_secure()) {
 *             gcs().send_text(MAV_SEVERITY_WARNING, "Secure GCS connection required");
 *             return false;
 *         }
 *         
 *     } else {
 *         // Non-GCS commands (RC, etc.) - verify pilot presence
 *         if (method == AP_Arming::Method::RUDDER) {
 *             if (!validate_pilot_stick_sequence()) {
 *                 return false;
 *             }
 *         }
 *     }
 *     
 *     return true;
 * }
 * ```
 * 
 * **Logging and Audit Trail:**
 * ```cpp
 * // Enhanced logging with command source classification
 * void log_arming_attempt(AP_Arming::Method method, bool success) {
 *     const char* source_type = AP_Arming::method_is_GCS(method) ? "GCS" : "LOCAL";
 *     const char* method_name = get_method_name(method);
 *     
 *     AP::logger().Write("ARMR", "Source,Method,Success", "CCB",
 *                        source_type, method_name, success);
 *     
 *     if (AP_Arming::method_is_GCS(method)) {
 *         // Additional GCS-specific logging
 *         log_gcs_session_info();
 *         log_network_security_status();
 *     } else {
 *         // Additional local control logging
 *         log_pilot_control_status();
 *         log_rc_signal_quality();
 *     }
 * }
 * ```
 * 
 * **Security Policy Implementation:**
 * ```cpp
 * // Implement security policies based on command source
 * bool apply_security_policy(AP_Arming::Method method) {
 *     if (AP_Arming::method_is_GCS(method)) {
 *         // GCS commands in secure environments
 *         if (security_level == HIGH_SECURITY) {
 *             if (!validate_operator_biometrics()) {
 *                 return false;
 *             }
 *             
 *             if (!verify_command_digital_signature()) {
 *                 return false;
 *             }
 *         }
 *         
 *         // Rate limiting for GCS commands
 *         if (!check_gcs_command_rate_limit()) {
 *             gcs().send_text(MAV_SEVERITY_WARNING, "GCS command rate limited");
 *             return false;
 *         }
 *         
 *     } else {
 *         // Local commands - different security model
 *         if (method == AP_Arming::Method::RUDDER) {
 *             // Require physical presence confirmation
 *             if (!validate_physical_presence()) {
 *                 return false;
 *             }
 *         }
 *     }
 *     
 *     return true;
 * }
 * ```
 * 
 * **Multi-Operator Environment:**
 * ```cpp
 * // Manage permissions in multi-operator environments
 * void manage_operator_permissions(AP_Arming::Method method) {
 *     if (AP_Arming::method_is_GCS(method)) {
 *         // Track GCS operator identity
 *         uint8_t operator_id = get_current_gcs_operator();
 *         
 *         if (!is_operator_authorized(operator_id, PERMISSION_ARM_VEHICLE)) {
 *             gcs().send_text(MAV_SEVERITY_ERROR, 
 *                             "Operator %d not authorized to arm vehicle", operator_id);
 *             deny_arming_command();
 *             return;
 *         }
 *         
 *         // Log operator action
 *         log_operator_action(operator_id, "ARM_COMMAND", method);
 *         
 *     } else {
 *         // Local control assumed to be authorized operator
 *         log_operator_action(PILOT_OPERATOR_ID, "ARM_COMMAND", method);
 *     }
 * }
 * ```
 */
static bool method_is_GCS(Method method) {
    return (method == Method::MAVLINK || method == Method::DDS);
}
```

---

## Usage Examples

### Basic Arming Control

```cpp
// Standard arming sequence with comprehensive error handling
void perform_standard_arming() {
    // Check if already armed
    if (AP::arming().is_armed()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle already armed");
        return;
    }
    
    // Verify arming is required for this vehicle
    AP_Arming::Required req = AP::arming().arming_required();
    if (req == AP_Arming::Required::NO) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                        "Vehicle configured with no arming requirement");
    }
    
    // Perform pre-arm checks first
    if (!AP::arming().pre_arm_checks(true)) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                        "Pre-arm checks failed - resolve issues before arming");
        return;
    }
    
    // Attempt to arm via GCS command
    if (AP::arming().arm(AP_Arming::Method::MAVLINK)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle ARMED successfully");
        
        // Record successful arming
        uint64_t arm_time = AP::arming().arm_time_us();
        AP::logger().Write("ARMD", "TimeUS", "Q", arm_time);
        
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Arming FAILED - check safety systems");
        
        // Provide additional diagnostic information
        uint32_t failed_checks = get_failed_check_bitmask();
        report_failed_checks(failed_checks);
    }
}
```

### Safety Check Integration

```cpp
// Custom vehicle-specific safety check integration
class CustomVehicleArming : public AP_Arming {
public:
    // Override pre_arm_checks to add custom validation
    bool pre_arm_checks(bool report) override {
        // Call base class checks first
        bool base_checks = AP_Arming::pre_arm_checks(report);
        
        // Add custom checks
        bool custom_checks = 
            check_custom_payload_system(report) &&
            check_custom_navigation_system(report) &&
            check_custom_safety_interlocks(report);
        
        return base_checks && custom_checks;
    }
    
private:
    bool check_custom_payload_system(bool report) {
        if (!custom_payload.is_ready()) {
            if (report) {
                send_arm_disarm_statustext("Custom payload not ready");
            }
            return false;
        }
        
        if (custom_payload.has_errors()) {
            if (report) {
                send_arm_disarm_statustext("Custom payload system errors");
            }
            return false;
        }
        
        return true;
    }
    
    bool check_custom_navigation_system(bool report) {
        if (!custom_nav.is_initialized()) {
            if (report) {
                send_arm_disarm_statustext("Custom navigation not initialized");
            }
            return false;
        }
        
        return true;
    }
    
    bool check_custom_safety_interlocks(bool report) {
        if (!all_safety_interlocks_satisfied()) {
            if (report) {
                send_arm_disarm_statustext("Safety interlocks not satisfied");
            }
            return false;
        }
        
        return true;
    }
};
```

### Emergency Procedures

```cpp
// Emergency disarming and recovery procedures
class EmergencyManager {
private:
    uint32_t last_emergency_check_ms;
    
public:
    void monitor_emergency_conditions() {
        uint32_t now_ms = AP_HAL::millis();
        
        // Check emergency conditions every 100ms
        if (now_ms - last_emergency_check_ms > 100) {
            
            if (detect_emergency_condition()) {
                execute_emergency_disarm();
            }
            
            last_emergency_check_ms = now_ms;
        }
    }
    
private:
    bool detect_emergency_condition() {
        // Check for various emergency conditions
        if (battery_voltage_critical()) {
            return true;
        }
        
        if (control_system_failure_detected()) {
            return true;
        }
        
        if (emergency_stop_activated()) {
            return true;
        }
        
        return false;
    }
    
    void execute_emergency_disarm() {
        // Log the emergency condition
        AP::logger().Write_Event(LogEvent::EMERGENCY_DISARM);
        
        // Immediately disarm without checks
        if (AP::arming().disarm(AP_Arming::Method::CPUFAILSAFE, false)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                            "EMERGENCY DISARM EXECUTED");
            
            // Additional emergency procedures
            activate_emergency_beacon();
            save_emergency_log_data();
            
        } else {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                            "EMERGENCY DISARM FAILED - MANUAL INTERVENTION REQUIRED");
        }
    }
};
```

---

## Safety Considerations

### Critical Safety Guidelines

1. **Never Bypass Safety Checks in Production**
   - Always resolve failed pre-arm checks rather than bypassing them
   - Use forced arming only in controlled emergency situations
   - Document any safety check bypasses for safety analysis

2. **Validate All Configuration Changes**
   - Test parameter changes in simulation (SITL) before field deployment
   - Verify safety check configuration matches operational requirements
   - Ensure backup procedures exist for all automated systems

3. **Monitor Arming Method Security**
   - Disable rudder arming in shared or unsecured environments
   - Implement appropriate authorization for GCS-based arming
   - Log all arming attempts for security audit trails

4. **Emergency Procedures**
   - Ensure emergency disarming methods remain available
   - Test failsafe responses regularly in controlled environments
   - Maintain situational awareness of safety system status

5. **Auxiliary Authorization Security**
   - Validate external authorization systems thoroughly
   - Implement timeout handling for authorization responses
   - Use auxiliary authorization for enhanced security, not as single point of failure

### Common Integration Pitfalls

- **Assumption of Instant State Changes**: Arming/disarming may take time due to safety checks
- **Ignoring Method Validation**: Different arming methods have different requirements
- **Insufficient Error Handling**: Always check return values and handle failures appropriately
- **State Query Timing**: Use appropriate state query methods for different use cases
- **Thread Safety**: Consider thread safety when accessing arming state from multiple contexts

### Best Practices

- Always check `is_armed_and_safety_off()` for actual motor control decisions
- Use `get_last_prearm_checks_result()` for UI updates, `pre_arm_checks()` for decisions
- Implement comprehensive logging for all arming state changes
- Provide clear, actionable status messages to operators
- Test emergency procedures regularly in safe environments

---

## References

- **Source Code**: `libraries/AP_Arming/AP_Arming.h`, `libraries/AP_Arming/AP_Arming.cpp`
- **Enumerations**: [AP_Arming Enumerations](enumerations.md)
- **Parameters**: [AP_Arming Parameters](parameters.md)
- **Safety Checks**: [Safety Check Methods](safety_checks.md)
- **Module Guide**: [AP_Arming Module Documentation](../README.md)

---

*Last Updated: [Generated from ArduPilot source code analysis]*  
*ArduPilot Version: Latest development branch*  
*Documentation Standard: Comprehensive Doxygen-style API reference with safety annotations*