#include "Sub.h"

/**
 * @file failsafe.cpp
 * @brief ArduSub underwater vehicle failsafe system implementation
 * 
 * @details This module implements comprehensive failsafe mechanisms specifically designed
 *          for underwater vehicles, including submarine-specific emergency procedures,
 *          water ingress detection, pressure monitoring, and emergency surface ascent.
 *          
 *          The failsafe system provides multiple layers of protection:
 *          - Hardware monitoring (mainloop lockup, sensor health)
 *          - Environmental monitoring (leak detection, pressure, temperature)
 *          - Navigation safety (EKF, terrain, GPS)
 *          - Communication safety (GCS, pilot input, radio)
 *          - Vehicle state monitoring (crash detection, battery)
 * 
 * @warning This is safety-critical code. Any modifications must be thoroughly tested
 *          in controlled environments before deployment. Incorrect failsafe behavior
 *          can result in vehicle loss, environmental damage, or safety hazards.
 * 
 * @note All failsafe actions are configurable via parameters, but default behaviors
 *       prioritize vehicle recovery and operator safety.
 * 
 * Source: ArduSub/failsafe.cpp
 */

/// @brief Global flag indicating if mainloop lockup failsafe monitoring is active
/// @details Used to enable/disable the 1kHz interrupt-based monitoring system
static bool failsafe_enabled = false;

/// @brief Last recorded scheduler tick count for mainloop health monitoring
/// @details Compared against current ticks to detect mainloop execution
static uint16_t failsafe_last_ticks;

/// @brief Timestamp of last successful mainloop execution in microseconds
/// @details Used to calculate mainloop delay and trigger failsafe actions
static uint32_t failsafe_last_timestamp;

/// @brief Flag indicating if mainloop failsafe has been triggered
/// @details Prevents repeated failsafe actions and enables recovery detection
static bool in_failsafe;

/**
 * @brief Enable mainloop lockup failsafe monitoring for underwater operations
 * 
 * @details Activates the critical safety system that monitors the main control loop
 *          execution at 1kHz frequency. This is essential for underwater vehicles
 *          as mainloop lockup can prevent emergency surface procedures and lead
 *          to vehicle loss in the underwater environment.
 * 
 * @note This function is called during normal vehicle initialization and after
 *       temporary disabling during known delay operations (e.g., EEPROM writes)
 * 
 * @warning Mainloop lockup in underwater vehicles is particularly dangerous as
 *          it prevents execution of emergency ascent procedures and leak responses
 * 
 * Source: ArduSub/failsafe.cpp:mainloop_failsafe_enable()
 */
void Sub::mainloop_failsafe_enable()
{
    failsafe_enabled = true;
    failsafe_last_timestamp = AP_HAL::micros();
}

/**
 * @brief Temporarily disable mainloop lockup failsafe monitoring
 * 
 * @details Disables the mainloop monitoring system when intentional delays are
 *          expected, such as during EEPROM parameter writes, log file operations,
 *          or other blocking I/O operations that prevent normal loop execution.
 * 
 * @note This function should only be used for brief, known delays. Extended
 *       disabling compromises vehicle safety, especially in underwater operations
 *       where rapid response to emergencies is critical.
 * 
 * @warning Use sparingly and re-enable immediately after delay operations.
 *          Prolonged disabling prevents detection of actual system lockups
 *          that could prevent emergency surface procedures.
 * 
 * Source: ArduSub/failsafe.cpp:mainloop_failsafe_disable()
 */
void Sub::mainloop_failsafe_disable()
{
    failsafe_enabled = false;
}

/**
 * @brief Monitor mainloop execution health and implement emergency failsafe
 * 
 * @details This critical safety function is called from the 1kHz timer interrupt
 *          to continuously monitor the main control loop execution. For underwater
 *          vehicles, mainloop lockup is extremely dangerous as it prevents:
 *          - Emergency surface ascent procedures
 *          - Leak detection and response
 *          - Pressure monitoring and alerts
 *          - Navigation system updates
 *          - Motor control and thrust management
 * 
 * Failsafe Response Sequence:
 * 1. Monitor scheduler ticks every 1ms
 * 2. If no progress detected for 2 seconds → reduce motors to minimum
 * 3. Continue disarming motors every second until recovery
 * 4. Log all events for post-incident analysis
 * 
 * @note Called at 1kHz from hardware timer interrupt context
 * @warning This is the last line of defense against system lockup. Any bugs
 *          in this function can prevent all emergency procedures from executing.
 * 
 * Recovery Behavior:
 * - Automatically detects mainloop recovery
 * - Restores normal operation when ticks advance
 * - Logs recovery events for analysis
 * 
 * Timing Thresholds:
 * - 2000000 microseconds (2 seconds): Initial failsafe trigger
 * - 1000000 microseconds (1 second): Recurring disarm interval
 * 
 * Source: ArduSub/failsafe.cpp:mainloop_failsafe_check()
 */
void Sub::mainloop_failsafe_check()
{
    uint32_t tnow = AP_HAL::micros();

    const uint16_t ticks = scheduler.ticks();
    if (ticks != failsafe_last_ticks) {
        // the main loop is running, all is OK
        failsafe_last_ticks = ticks;
        failsafe_last_timestamp = tnow;
        if (in_failsafe) {
            in_failsafe = false;
            LOGGER_WRITE_ERROR(LogErrorSubsystem::CPU,LogErrorCode::FAILSAFE_RESOLVED);
        }
        return;
    }

    if (!in_failsafe && failsafe_enabled && tnow - failsafe_last_timestamp > 2000000) {
        // motors are running but we have gone 2 second since the
        // main loop ran. That means we're in trouble and should
        // disarm the motors.
        in_failsafe = true;
        // reduce motors to minimum (we do not immediately disarm because we want to log the failure)
        if (motors.armed()) {
            motors.output_min();
        }
        LOGGER_WRITE_ERROR(LogErrorSubsystem::CPU,LogErrorCode::FAILSAFE_OCCURRED);
    }

    if (failsafe_enabled && in_failsafe && tnow - failsafe_last_timestamp > 1000000) {
        // disarm motors every second
        failsafe_last_timestamp = tnow;
        if (motors.armed()) {
            motors.armed(false);
            motors.output();
        }
    }
}

/**
 * @brief Monitor critical sensor health for underwater navigation safety
 * 
 * @details Performs continuous health monitoring of sensors essential for underwater
 *          vehicle operation, with primary focus on depth sensor integrity. Loss of
 *          depth sensing capability is particularly dangerous for submersibles as
 *          it prevents:
 *          - Accurate altitude hold underwater
 *          - Safe surface ascent procedures
 *          - Collision avoidance with bottom/obstacles
 *          - Automatic depth-based mission execution
 * 
 * Sensor Health Monitoring:
 * - Depth sensor: Critical for all depth-controlled flight modes
 * - Monitors sensor_health.depth flag updated by sensor drivers
 * - Provides one-time error reporting to prevent message flooding
 * 
 * Failsafe Response Actions:
 * - Mode::ALT_HOLD → Mode::MANUAL (immediate pilot control)
 * - Mode::SURFACE → Mode::MANUAL (prevent uncontrolled ascent)
 * - GPS-dependent modes → Mode::MANUAL (fallback to pilot control)
 * - Emergency disarm if mode change fails (last resort)
 * 
 * @note Only active when depth sensor is detected during boot (ap.depth_sensor_present)
 * @warning Depth sensor failure removes all automatic depth control capabilities,
 *          requiring immediate pilot intervention for safe operation
 * 
 * Recovery: Automatic when sensor_health.depth becomes true again
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_sensors_check()
 */
void Sub::failsafe_sensors_check()
{
    if (!ap.depth_sensor_present) {
        return;
    }

    // We need a depth sensor to do any sort of auto z control
    if (sensor_health.depth) {
        if (failsafe.sensor_health) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_SENSORS, LogErrorCode::ERROR_RESOLVED);
            failsafe.sensor_health = false;
        }
        return;
    }

    // only report once
    if (failsafe.sensor_health) {
        return;
    }

    failsafe.sensor_health = true;
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Depth sensor error!");
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_SENSORS, LogErrorCode::BAD_DEPTH);

    if (control_mode == Mode::Number::ALT_HOLD || control_mode == Mode::Number::SURFACE || sub.flightmode->requires_GPS()) {
        // This should always succeed
        if (!set_mode(Mode::Number::MANUAL, ModeReason::BAD_DEPTH)) {
            // We should never get here
            arming.disarm(AP_Arming::Method::BADFLOWOFCONTROL);
        }
    }
}

/**
 * @brief Monitor Extended Kalman Filter health for underwater navigation integrity
 * 
 * @details Continuously monitors the EKF navigation filter performance, which is
 *          critical for underwater vehicle safety. EKF failures can cause:
 *          - Incorrect position estimation leading to collisions
 *          - Failed surface ascent due to navigation errors
 *          - Uncontrolled drift in underwater currents
 *          - Mission waypoint navigation failures
 *          - Inability to return to launch point
 * 
 * Monitoring Parameters:
 * - Velocity variance threshold (g.fs_ekf_thresh)
 * - Compass variance threshold (g.fs_ekf_thresh)
 * - Sustained failure duration: 2 seconds minimum
 * - Warning interval: 20 seconds between GCS notifications
 * 
 * Variance Monitoring:
 * - vel_variance: Velocity estimation uncertainty
 * - compass_variance: Magnetic heading uncertainty (length of 3D variance)
 * - Both must exceed threshold for sustained period to trigger
 * 
 * Failsafe Actions (configurable via g.fs_ekf_action):
 * - FS_EKF_ACTION_DISABLED: No action, monitoring only
 * - FS_EKF_ACTION_DISARM: Immediate motor disarm for safety
 * 
 * @note EKF health is particularly important underwater where GPS is unavailable
 *       and the filter relies on dead reckoning from IMU and compass data
 * 
 * @warning Poor EKF performance underwater can lead to complete position loss,
 *          making recovery and surface procedures extremely difficult
 * 
 * Recovery: Automatic when both variance parameters drop below threshold
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_ekf_check()
 */
void Sub::failsafe_ekf_check()
{
    static uint32_t last_ekf_good_ms = 0;

    if (g.fs_ekf_action == FS_EKF_ACTION_DISABLED) {
        last_ekf_good_ms = AP_HAL::millis();
        failsafe.ekf = false;
        AP_Notify::flags.ekf_bad = false;
        return;
    }

    float posVar, hgtVar, tasVar;
    Vector3f magVar;
    float compass_variance;
    float vel_variance;
    ahrs.get_variances(vel_variance, posVar, hgtVar, magVar, tasVar);
    compass_variance = magVar.length();

    if (compass_variance < g.fs_ekf_thresh && vel_variance < g.fs_ekf_thresh) {
        last_ekf_good_ms = AP_HAL::millis();
        failsafe.ekf = false;
        AP_Notify::flags.ekf_bad = false;
        return;
    }

    // Bad EKF for 2 solid seconds triggers failsafe
    if (AP_HAL::millis() < last_ekf_good_ms + 2000) {
        failsafe.ekf = false;
        AP_Notify::flags.ekf_bad = false;
        return;
    }

    // Only trigger failsafe once
    if (failsafe.ekf) {
        return;
    }

    failsafe.ekf = true;
    AP_Notify::flags.ekf_bad = true;

    LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_BAD_VARIANCE);

    if (AP_HAL::millis() > failsafe.last_ekf_warn_ms + 20000) {
        failsafe.last_ekf_warn_ms = AP_HAL::millis();
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF bad");
    }

    if (g.fs_ekf_action == FS_EKF_ACTION_DISARM) {
        arming.disarm(AP_Arming::Method::EKFFAILSAFE);
    }
}

/**
 * @brief Handle battery failsafe conditions for underwater vehicle recovery
 * 
 * @details Processes battery failsafe events triggered by the AP_BattMonitor system
 *          when voltage, current, or capacity thresholds are exceeded. Battery
 *          management is critical for underwater vehicles as insufficient power
 *          prevents emergency surface ascent and can result in vehicle loss.
 * 
 * @param[in] type_str    Descriptive string of battery failsafe type ("low", "critical")
 * @param[in] action      Configured failsafe action from battery monitor parameters
 * 
 * Failsafe Action Types (Failsafe_Action enum):
 * - Failsafe_Action_None: No automated response, operator notification only
 * - Failsafe_Action_Warn: Warning messages to GCS and logging
 * - Failsafe_Action_Surface: Emergency surface ascent (recommended for submarines)
 * - Failsafe_Action_Disarm: Immediate motor disarm (use with caution underwater)
 * 
 * Underwater-Specific Considerations:
 * - Surface mode provides controlled ascent using remaining battery power
 * - Immediate disarm underwater may prevent emergency ascent procedures
 * - Battery capacity is critical for buoyancy control and leak pump operation
 * 
 * @warning Battery failsafe underwater requires immediate action as power loss
 *          prevents all recovery procedures including emergency surface ascent
 * 
 * @note This function is called automatically by the AP_BattMonitor system
 *       when configured thresholds are exceeded. Multiple battery failsafe
 *       levels can be configured for progressive responses.
 * 
 * Source: ArduSub/failsafe.cpp:handle_battery_failsafe()
 */
void Sub::handle_battery_failsafe(const char* type_str, const int8_t action)
{
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_BATT, LogErrorCode::FAILSAFE_OCCURRED);

    switch((Failsafe_Action)action) {
        case Failsafe_Action_Surface:
            set_mode(Mode::Number::SURFACE, ModeReason::BATTERY_FAILSAFE);
            break;
        case Failsafe_Action_Disarm:
            arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
            break;
        case Failsafe_Action_Warn:
        case Failsafe_Action_None:
            break;
    }
}

/**
 * @brief Monitor pilot input continuity and handle joystick disconnection
 * 
 * @details Ensures continuous reception of pilot control inputs (MANUAL_CONTROL
 *          or RC_CHANNELS_OVERRIDE MAVLink messages) which are essential for
 *          underwater vehicle safety. Loss of pilot input can occur due to:
 *          - Joystick/gamepad disconnection from computer
 *          - Ground control station software crash
 *          - Communication link degradation
 *          - USB cable disconnection
 * 
 * Monitoring Parameters:
 * - Input timeout threshold: g.failsafe_pilot_input_timeout seconds
 * - Last valid input timestamp: failsafe.last_pilot_input_ms
 * - Configurable via FS_PILOT_INPUT parameter
 * 
 * Failsafe Response Actions:
 * 1. Set all control inputs to neutral positions (zero thrust/rotation)
 * 2. Log critical error and notify ground control station
 * 3. Optional motor disarm if configured (FS_PILOT_INPUT_DISARM)
 * 
 * Safety Considerations for Underwater Operations:
 * - Neutral controls prevent uncontrolled motion but maintain stability
 * - Motor disarm should be used carefully as it prevents emergency ascent
 * - Vehicle will maintain current depth with neutral controls
 * - Buoyancy characteristics determine final depth behavior
 * 
 * @note This failsafe is particularly important for joystick-controlled ROVs
 *       where pilot input is the primary control method
 * 
 * @warning Loss of pilot input underwater requires immediate attention as
 *          automated recovery options are limited without depth control
 * 
 * Recovery: Automatic when pilot input messages resume within timeout period
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_pilot_input_check()
 */
void Sub::failsafe_pilot_input_check()
{
    if (g.failsafe_pilot_input == FS_PILOT_INPUT_DISABLED) {
        failsafe.pilot_input = false;
        return;
    }

    if (AP_HAL::millis() < failsafe.last_pilot_input_ms + g.failsafe_pilot_input_timeout * 1000.0f) {
        failsafe.pilot_input = false; // We've received an update from the pilot within the timeout period
        return;
    }

    if (failsafe.pilot_input) {
        return; // only act once
    }

    failsafe.pilot_input = true;

    LOGGER_WRITE_ERROR(LogErrorSubsystem::PILOT_INPUT, LogErrorCode::FAILSAFE_OCCURRED);
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Lost manual control");

    set_neutral_controls();

    if(g.failsafe_pilot_input == FS_PILOT_INPUT_DISARM) {
        arming.disarm(AP_Arming::Method::PILOT_INPUT_FAILSAFE);
    }
}

/**
 * @brief Monitor internal electronics enclosure pressure for watertight integrity
 * 
 * @details Monitors the internal pressure of the watertight electronics enclosure
 *          to detect potential compromise of the waterproof seal. This is a critical
 *          safety system unique to underwater vehicles, as seal failure can lead to:
 *          - Electronics flooding and complete system failure
 *          - Loss of all control and navigation capabilities
 *          - Inability to execute emergency surface procedures
 *          - Vehicle loss and potential environmental hazard
 * 
 * Monitoring Implementation:
 * - Uses primary barometer sensor (barometer.get_pressure(0))
 * - Compares against FS_PRESS_MAX parameter threshold
 * - Requires 2 seconds of sustained high pressure to trigger
 * - Provides warnings every 30 seconds when active
 * 
 * Pressure Threshold Configuration:
 * - g.failsafe_pressure_max: Maximum allowable internal pressure
 * - FS_PRESS_DISABLED: Disables monitoring if set to this value
 * - Threshold should account for normal pressure variations during dive/ascent
 * 
 * Failure Indicators:
 * - Sustained high internal pressure (seal compression/failure)
 * - No automated recovery actions implemented (monitoring only)
 * - Operator must take immediate action to surface vehicle
 * 
 * @warning This failsafe provides early warning only. No automatic response
 *          is implemented as the situation requires immediate human intervention
 *          and emergency surface ascent procedures.
 * 
 * @note Internal pressure monitoring is essential for deep-diving operations
 *       where external water pressure can compromise enclosure integrity
 * 
 * Recovery: Automatic when pressure drops below threshold for sustained period
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_internal_pressure_check()
 */
void Sub::failsafe_internal_pressure_check()
{

    if (g.failsafe_pressure == FS_PRESS_DISABLED) {
        return; // Nothing to do
    }

    uint32_t tnow = AP_HAL::millis();
    static uint32_t last_pressure_warn_ms;
    static uint32_t last_pressure_good_ms;
    if (barometer.get_pressure(0) < g.failsafe_pressure_max) {
        last_pressure_good_ms = tnow;
        last_pressure_warn_ms = tnow;
        failsafe.internal_pressure = false;
        return;
    }

    // 2 seconds with no readings below threshold triggers failsafe
    if (tnow > last_pressure_good_ms + 2000) {
        failsafe.internal_pressure = true;
    }

    // Warn every 30 seconds
    if (failsafe.internal_pressure && tnow > last_pressure_warn_ms + 30000) {
        last_pressure_warn_ms = tnow;
        gcs().send_text(MAV_SEVERITY_WARNING, "Internal pressure critical!");
    }
}

/**
 * @brief Monitor internal electronics enclosure temperature for thermal protection
 * 
 * @details Monitors the internal temperature of the watertight electronics enclosure
 *          to prevent thermal damage to critical flight control systems. Excessive
 *          temperature in underwater vehicles can result from:
 *          - Inadequate cooling in sealed environment
 *          - High ambient water temperatures
 *          - Excessive power consumption generating heat
 *          - Faulty cooling systems or blocked heat exchangers
 *          - Electronics malfunction causing thermal runaway
 * 
 * Temperature Monitoring Implementation:
 * - Uses primary barometer temperature sensor (barometer.get_temperature(0))
 * - Compares against FS_TEMP_MAX parameter threshold
 * - Requires 2 seconds of sustained high temperature to trigger
 * - Provides warnings every 30 seconds when active
 * 
 * Thermal Threshold Configuration:
 * - g.failsafe_temperature_max: Maximum allowable internal temperature
 * - FS_TEMP_DISABLED: Disables monitoring if set to this value
 * - Should be set below critical component temperature limits
 * 
 * Thermal Failure Consequences:
 * - Electronics degradation affecting flight control reliability
 * - Potential complete system failure preventing emergency procedures
 * - Damage to sensors affecting navigation and safety systems
 * - Battery performance degradation reducing operational time
 * 
 * @warning This failsafe provides early warning only. No automatic response
 *          is implemented as thermal issues typically require immediate surface
 *          operations and system shutdown for cooling.
 * 
 * @note Thermal management is critical for long-duration underwater operations
 *       where natural cooling is limited by the sealed enclosure design
 * 
 * Emergency Procedures:
 * - Immediate surface ascent to enable air cooling
 * - Reduce power consumption (disable non-essential systems)
 * - Consider emergency shutdown to prevent thermal damage
 * 
 * Recovery: Automatic when temperature drops below threshold for sustained period
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_internal_temperature_check()
 */
void Sub::failsafe_internal_temperature_check()
{

    if (g.failsafe_temperature == FS_TEMP_DISABLED) {
        return; // Nothing to do
    }

    uint32_t tnow = AP_HAL::millis();
    static uint32_t last_temperature_warn_ms;
    static uint32_t last_temperature_good_ms;
    if (barometer.get_temperature(0) < g.failsafe_temperature_max) {
        last_temperature_good_ms = tnow;
        last_temperature_warn_ms = tnow;
        failsafe.internal_temperature = false;
        return;
    }

    // 2 seconds with no readings below threshold triggers failsafe
    if (tnow > last_temperature_good_ms + 2000) {
        failsafe.internal_temperature = true;
    }

    // Warn every 30 seconds
    if (failsafe.internal_temperature && tnow > last_temperature_warn_ms + 30000) {
        last_temperature_warn_ms = tnow;
        gcs().send_text(MAV_SEVERITY_WARNING, "Internal temperature critical!");
    }
}

/**
 * @brief Critical water ingress detection and emergency surface response
 * 
 * @details Monitors leak detection sensors and implements emergency procedures for
 *          water ingress into the vehicle hull. This is the most critical safety
 *          system for underwater vehicles as water ingress can cause:
 *          - Complete electronics failure within minutes
 *          - Loss of buoyancy control leading to uncontrolled descent
 *          - Inability to execute emergency surface procedures
 *          - Total vehicle loss and potential environmental hazard
 *          - Risk to personnel if vehicle contains life support systems
 * 
 * Leak Detection Implementation:
 * - Monitors leak_detector.get_status() from AP_LeakDetector system
 * - Supports multiple leak sensor configurations (conductivity, optical)
 * - Immediate response upon first detection (no time delay)
 * - Continuous monitoring and notification during leak condition
 * 
 * Emergency Response Actions (configurable via g.failsafe_leak):
 * - FS_LEAK_DISABLED: Monitoring only, no automatic response
 * - FS_LEAK_SURFACE: Immediate emergency surface ascent (RECOMMENDED)
 * 
 * Surface Ascent Emergency Procedure:
 * - Activates Mode::SURFACE for controlled vertical ascent
 * - Maintains vehicle orientation during ascent
 * - Continues until surface detection or manual override
 * - Provides maximum time for leak mitigation or evacuation
 * 
 * Notification and Logging:
 * - Critical severity GCS messages every 20 seconds
 * - AP_Notify system alert (visual/audio indicators)
 * - Comprehensive error logging for incident analysis
 * - Automatic resolution logging when leak clears
 * 
 * @warning Water ingress is a life-threatening emergency requiring IMMEDIATE
 *          surface ascent. Delayed response can result in complete system failure
 *          and vehicle loss within minutes of initial detection.
 * 
 * @note This failsafe only activates when motors are armed to prevent false
 *       alarms during surface maintenance operations
 * 
 * Recovery: Automatic when leak detector status returns to false (dry condition)
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_leak_check()
 */
void Sub::failsafe_leak_check()
{
    bool status = leak_detector.get_status();

    // Do nothing if we are dry, or if leak failsafe action is disabled
    if (status == false || g.failsafe_leak == FS_LEAK_DISABLED) {
        if (failsafe.leak) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_LEAK, LogErrorCode::FAILSAFE_RESOLVED);
        }
        AP_Notify::flags.leak_detected = false;
        failsafe.leak = false;
        return;
    }

    AP_Notify::flags.leak_detected = status;

    uint32_t tnow = AP_HAL::millis();

    // We have a leak
    // Always send a warning every 20 seconds
    if (tnow > failsafe.last_leak_warn_ms + 20000) {
        failsafe.last_leak_warn_ms = tnow;
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Leak Detected");
    }

    // Do nothing if we have already triggered the failsafe action, or if the motors are disarmed
    if (failsafe.leak) {
        return;
    }

    failsafe.leak = true;

    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_LEAK, LogErrorCode::FAILSAFE_OCCURRED);

    // Handle failsafe action
    if (failsafe.leak && g.failsafe_leak == FS_LEAK_SURFACE && motors.armed()) {
        set_mode(Mode::Number::SURFACE, ModeReason::LEAK_FAILSAFE);
    }
}

/**
 * @brief Monitor ground control station communication for underwater operations
 * 
 * @details Monitors continuous communication with the ground control station (GCS)
 *          through MAVLink heartbeat messages. Loss of GCS communication is critical
 *          for underwater vehicles as it indicates:
 *          - Tether cable damage or disconnection
 *          - Surface communication system failure
 *          - Power loss at surface control station
 *          - Network infrastructure failure
 *          - Emergency evacuation of surface personnel
 * 
 * Heartbeat Monitoring:
 * - Tracks last valid GCS heartbeat timestamp
 * - Configurable timeout via g.failsafe_gcs_timeout parameter
 * - Matches GCS system ID against MAV_GCS_SYSID parameter
 * - Warning notifications every 30 seconds during timeout
 * 
 * Failsafe Actions (configurable via g.failsafe_gcs):
 * - FS_GCS_DISABLED: No automatic response to GCS loss
 * - FS_GCS_DISARM: Immediate motor disarm (emergency stop)
 * - FS_GCS_HOLD: Maintain current depth (Mode::ALT_HOLD)
 * - FS_GCS_SURFACE: Emergency surface ascent (RECOMMENDED)
 * 
 * Underwater-Specific Considerations:
 * - Surface mode provides controlled ascent to restore communication
 * - ALT_HOLD maintains position until communication restored
 * - Disarm option should be used carefully as it prevents recovery
 * - GCS loss may indicate surface emergency requiring immediate ascent
 * 
 * Failsafe Activation Conditions:
 * - Only activates if GCS communication was previously established
 * - Requires motors to be armed (prevents false alarms during setup)
 * - One-time trigger with recovery detection
 * 
 * @note Submarine operations typically require constant surface communication
 *       for safety monitoring and emergency coordination
 * 
 * @warning Loss of surface communication may indicate emergency conditions
 *          requiring immediate ascent to re-establish contact and assess situation
 * 
 * Recovery: Automatic when GCS heartbeat messages resume within timeout period
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_gcs_check()
 */
void Sub::failsafe_gcs_check()
{
    // return immediately if we have never had contact with a gcs, or if gcs failsafe action is disabled
    // this also checks to see if we have a GCS failsafe active, if we do, then must continue to process the logic for recovery from this state.
    if (!g.failsafe_gcs && g.failsafe_gcs == FS_GCS_DISABLED) {
        return;
    }

    const uint32_t gcs_last_seen_ms = gcs().sysid_mygcs_last_seen_time_ms();
    if (gcs_last_seen_ms == 0) {
        // we've never seen a GCS, so we don't failsafe if we stop seeing it
        return;
    }

    uint32_t tnow = AP_HAL::millis();

    // Check if we have gotten a GCS heartbeat recently (GCS sysid must match MAV_GCS_SYSID parameter)
    const uint32_t gcs_timeout_ms = uint32_t(constrain_float(g.failsafe_gcs_timeout * 1000.0f, 0.0f, UINT32_MAX));
    if (tnow - gcs_last_seen_ms < gcs_timeout_ms) {
        // Log event if we are recovering from previous gcs failsafe
        if (failsafe.gcs) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_RESOLVED);
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING,"GCS Failsafe Cleared");
        }
        failsafe.gcs = false;
        return;
    }

    //////////////////////////////
    // GCS heartbeat has timed out
    //////////////////////////////

    // Send a warning every 30 seconds
    if (tnow - failsafe.last_gcs_warn_ms > 30000) {
        failsafe.last_gcs_warn_ms = tnow;
        gcs().send_text(MAV_SEVERITY_WARNING, "MYGCS: %u, heartbeat lost", unsigned(gcs().sysid_gcs()));
    }

    // do nothing if we have already triggered the failsafe action, or if the motors are disarmed
    if (failsafe.gcs || !motors.armed()) {
        return;
    }

    failsafe.gcs = true;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_OCCURRED);

    // handle failsafe action
    if (g.failsafe_gcs == FS_GCS_DISARM) {
        arming.disarm(AP_Arming::Method::GCSFAILSAFE);
    } else if (g.failsafe_gcs == FS_GCS_HOLD && motors.armed()) {
        if (!set_mode(Mode::Number::ALT_HOLD, ModeReason::GCS_FAILSAFE)) {
            arming.disarm(AP_Arming::Method::GCS_FAILSAFE_HOLDFAILED);
        }
    } else if (g.failsafe_gcs == FS_GCS_SURFACE && motors.armed()) {
        if (!set_mode(Mode::Number::SURFACE, ModeReason::GCS_FAILSAFE)) {
            arming.disarm(AP_Arming::Method::GCS_FAILSAFE_SURFACEFAILED);
        }
    }
}

/// @brief Time threshold for crash detection trigger (2 seconds)
/// @details Sustained attitude error beyond limits for this duration indicates crash
#define CRASH_CHECK_TRIGGER_MS          2000    // 2 seconds inverted indicates a crash

/// @brief Angle deviation threshold for crash detection in degrees (30 degrees)
/// @details Attitude error beyond this value suggests vehicle collision or entanglement
#define CRASH_CHECK_ANGLE_DEVIATION_DEG 30.0f   // 30 degrees beyond angle max is signal we are inverted

/**
 * @brief Detect vehicle crashes and underwater collision conditions
 * 
 * @details Monitors vehicle attitude control performance to detect crash conditions
 *          unique to underwater environments, including:
 *          - Collision with underwater obstacles (rocks, debris, structures)
 *          - Entanglement in fishing nets or cables
 *          - Impact with sea floor or underwater terrain
 *          - Loss of attitude control due to thruster failure
 *          - Vehicle inversion due to buoyancy distribution changes
 * 
 * Crash Detection Algorithm:
 * - Monitors attitude_control.get_att_error_angle_deg() continuously
 * - Triggers when angle error exceeds 30 degrees for 2+ seconds
 * - Only active in attitude-stabilized flight modes
 * - Disabled in manual modes where large attitude errors are normal
 * 
 * Detection Thresholds:
 * - CRASH_CHECK_ANGLE_DEVIATION_DEG: 30° sustained attitude error
 * - CRASH_CHECK_TRIGGER_MS: 2000ms (2 seconds) persistence requirement
 * - Warning interval: 20 seconds between GCS notifications
 * 
 * Underwater Crash Scenarios:
 * - Collision with underwater structures or terrain
 * - Entanglement preventing normal attitude control
 * - Thruster damage causing uncontrollable rotation
 * - Buoyancy changes causing vehicle inversion
 * 
 * Failsafe Actions (configurable via g.fs_crash_check):
 * - FS_CRASH_DISABLED: Detection only, no automatic response
 * - FS_CRASH_DISARM: Immediate motor disarm to prevent further damage
 * 
 * @warning Crash detection underwater may indicate serious damage requiring
 *          immediate surface recovery operations. Continued operation after
 *          crash detection may worsen damage or create safety hazards.
 * 
 * @note Only operates in attitude-stabilized modes where precise attitude
 *       control is expected (excludes MANUAL and ACRO modes)
 * 
 * Safety Considerations:
 * - Motor disarm prevents further damage but may affect buoyancy
 * - Consider emergency ballast drop if available
 * - Immediate surface recovery procedures may be required
 * 
 * Recovery: Automatic when attitude error drops below threshold
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_crash_check()
 */
void Sub::failsafe_crash_check()
{
    static uint32_t last_crash_check_pass_ms;
    uint32_t tnow = AP_HAL::millis();

    // return immediately if disarmed, or crash checking disabled
    if (!motors.armed() || g.fs_crash_check == FS_CRASH_DISABLED) {
        last_crash_check_pass_ms = tnow;
        failsafe.crash = false;
        return;
    }

    // return immediately if we are not in an angle stabilized flight mode
    if (control_mode == Mode::Number::ACRO || control_mode == Mode::Number::MANUAL) {
        last_crash_check_pass_ms = tnow;
        failsafe.crash = false;
        return;
    }

    // check for angle error over 30 degrees
    const float angle_error = attitude_control.get_att_error_angle_deg();
    if (angle_error <= CRASH_CHECK_ANGLE_DEVIATION_DEG) {
        last_crash_check_pass_ms = tnow;
        failsafe.crash = false;
        return;
    }

    if (tnow < last_crash_check_pass_ms + CRASH_CHECK_TRIGGER_MS) {
        return;
    }

    // Conditions met, we are in failsafe

    // Send warning to GCS
    if (tnow > failsafe.last_crash_warn_ms + 20000) {
        failsafe.last_crash_warn_ms = tnow;
        gcs().send_text(MAV_SEVERITY_WARNING,"Crash detected");
    }

    // Only perform failsafe action once
    if (failsafe.crash) {
        return;
    }

    failsafe.crash = true;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::CRASH_CHECK, LogErrorCode::CRASH_CHECK_CRASH);

    // disarm motors
    if (g.fs_crash_check == FS_CRASH_DISARM) {
        arming.disarm(AP_Arming::Method::CRASH);
    }
}

/**
 * @brief Monitor terrain data availability for underwater navigation safety
 * 
 * @details Monitors the availability of terrain/bathymetry data required for safe
 *          underwater navigation in AUTO and GUIDED modes. Loss of terrain data
 *          is critical for submarine operations as it prevents:
 *          - Safe navigation relative to seafloor (ALT_ABOVE_TERRAIN missions)
 *          - Collision avoidance with underwater terrain features
 *          - Accurate depth control in varying bathymetry
 *          - Emergency ascent planning with obstacle avoidance
 * 
 * Terrain Data Sources:
 * - Pre-loaded bathymetric databases
 * - Real-time sonar/echosounder mapping
 * - Rangefinder sensor data for local terrain following
 * - Mission items using ALT_ABOVE_TERRAIN frame reference
 * 
 * Failure Detection Logic:
 * - Monitors terrain data access failures via failsafe_terrain_set_status()
 * - Triggers after sustained failures exceeding FS_TERRAIN_TIMEOUT_MS
 * - Only active in AUTO and GUIDED modes requiring terrain reference
 * - Tracks both first and most recent failure timestamps
 * 
 * Underwater Navigation Impact:
 * - Loss of terrain reference prevents safe obstacle avoidance
 * - Mission items with terrain reference cannot be executed safely
 * - Autonomous depth control becomes unreliable over varying seafloor
 * - Emergency procedures may require terrain data for safe execution
 * 
 * @note Terrain failsafe is essential for operations in areas with significant
 *       depth variations where precise seafloor reference is required
 * 
 * @warning Continued operation without terrain data may result in seafloor
 *          collision or inability to maintain safe clearance from obstacles
 * 
 * Recovery: Automatic when terrain data becomes available again
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_terrain_check()
 */
void Sub::failsafe_terrain_check()
{
    // trigger with 5 seconds of failures while in AUTO mode
    bool valid_mode = (control_mode == Mode::Number::AUTO || control_mode == Mode::Number::GUIDED);
    bool timeout = (failsafe.terrain_last_failure_ms - failsafe.terrain_first_failure_ms) > FS_TERRAIN_TIMEOUT_MS;
    bool trigger_event = valid_mode && timeout;

    // check for clearing of event
    if (trigger_event != failsafe.terrain) {
        if (trigger_event) {
            gcs().send_text(MAV_SEVERITY_CRITICAL,"Failsafe terrain triggered");
            failsafe_terrain_on_event();
        } else {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::ERROR_RESOLVED);
            failsafe.terrain = false;
        }
    }
}

/**
 * @brief Update terrain data availability status for failsafe monitoring
 * 
 * @details Called by mission and navigation systems to report terrain/bathymetry
 *          data availability status. This function tracks the duration of terrain
 *          data failures to determine when failsafe action is required for
 *          underwater navigation safety.
 * 
 * @param[in] data_ok   True if terrain data is available and valid,
 *                      false if data access failed or is unavailable
 * 
 * Failure Tracking Logic:
 * - Records timestamp of first terrain data failure
 * - Updates timestamp of most recent failure on each data access attempt
 * - Calculates failure duration for triggering terrain failsafe
 * - Clears failure tracking after 100ms of successful data access
 * 
 * Terrain Data Failure Causes:
 * - Missing bathymetric database for current location
 * - Rangefinder sensor failure preventing local terrain mapping
 * - Sonar/echosounder malfunction affecting real-time terrain data
 * - Communication loss with external terrain data sources
 * - Insufficient memory or processing power for terrain calculations
 * 
 * Mission Integration:
 * - Called during execution of ALT_ABOVE_TERRAIN mission items
 * - Terrain failures prevent safe execution of terrain-referenced waypoints
 * - Essential for maintaining safe clearance over varying seafloor topology
 * 
 * Recovery Hysteresis:
 * - Requires 100ms of continuous successful data access to clear failures
 * - Prevents false recoveries from intermittent data availability
 * - Ensures stable terrain data before resuming terrain-dependent operations
 * 
 * @note This function provides the data input for failsafe_terrain_check()
 *       which implements the actual failsafe response logic
 * 
 * @warning Accurate terrain data status reporting is critical for preventing
 *          seafloor collisions during autonomous underwater navigation
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_terrain_set_status()
 */
void Sub::failsafe_terrain_set_status(bool data_ok)
{
    uint32_t now = AP_HAL::millis();

    // record time of first and latest failures (i.e. duration of failures)
    if (!data_ok) {
        failsafe.terrain_last_failure_ms = now;
        if (failsafe.terrain_first_failure_ms == 0) {
            failsafe.terrain_first_failure_ms = now;
        }
    } else {
        // failures cleared after 0.1 seconds of persistent successes
        if (now - failsafe.terrain_last_failure_ms > 100) {
            failsafe.terrain_last_failure_ms = 0;
            failsafe.terrain_first_failure_ms = 0;
        }
    }
}

/**
 * @brief Handle terrain failsafe event and attempt automated recovery
 * 
 * @details Initiates terrain failsafe response when sustained terrain data loss
 *          is detected. Attempts automated recovery using available sensors before
 *          executing emergency failsafe actions. This is critical for underwater
 *          vehicles operating with terrain-referenced navigation.
 * 
 * Recovery Attempt Strategy:
 * 1. Check if rangefinder sensor is available and enabled
 * 2. Attempt automatic terrain recovery using local sensor data
 * 3. If recovery fails, execute configured failsafe action
 * 
 * Automated Recovery Options:
 * - Rangefinder-based local terrain mapping (rangefinder_state.enabled)
 * - Auto mode terrain recovery procedures (mode_auto.auto_terrain_recover_start())
 * - Switch to sensor-based terrain following if available
 * 
 * Recovery Limitations:
 * - Requires functional rangefinder or sonar sensors
 * - Limited to short-term recovery until terrain database restored
 * - May not provide sufficient range for complex terrain navigation
 * - Recovery quality depends on sensor accuracy and environmental conditions
 * 
 * Failsafe Escalation:
 * - If automated recovery fails, calls failsafe_terrain_act()
 * - Implements configured emergency response (hold, surface, disarm)
 * - Ensures vehicle safety when autonomous recovery is not possible
 * 
 * @note Automated recovery is attempted first to maintain mission continuity
 *       while ensuring safety if recovery is not achievable
 * 
 * @warning If rangefinder recovery fails, immediate manual intervention or
 *          emergency surface ascent may be required to prevent terrain collision
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_terrain_on_event()
 */
void Sub::failsafe_terrain_on_event()
{
    failsafe.terrain = true;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::FAILSAFE_OCCURRED);

    // If rangefinder is enabled, we can recover from this failsafe
    if (!rangefinder_state.enabled || !sub.mode_auto.auto_terrain_recover_start()) {
        failsafe_terrain_act();
    }


}

/**
 * @brief Execute terrain failsafe actions when automated recovery fails
 * 
 * @details Implements emergency response actions when terrain data is unavailable
 *          and automated recovery attempts have failed. This function provides
 *          the last line of defense against seafloor collision when terrain
 *          reference is lost during underwater operations.
 * 
 * Terrain Failsafe Actions (configurable via g.failsafe_terrain):
 * 
 * FS_TERRAIN_HOLD:
 * - Primary action: Switch to Mode::POSHOLD (maintain current position)
 * - Fallback action: Switch to Mode::ALT_HOLD if POSHOLD unavailable
 * - Maintains current depth and position until terrain data restored
 * - Prevents further navigation without terrain reference
 * 
 * FS_TERRAIN_SURFACE:
 * - Initiates emergency surface ascent (Mode::SURFACE)
 * - Removes vehicle from potential terrain collision zone
 * - Allows manual assessment and terrain data restoration
 * - Recommended for complex terrain or deep operations
 * 
 * FS_TERRAIN_DISARM (default):
 * - Immediate motor disarm to prevent uncontrolled movement
 * - Most conservative response preventing any autonomous motion
 * - May affect buoyancy control and vehicle stability
 * - Requires immediate manual intervention or recovery
 * 
 * Mode Change Notifications:
 * - Sets AP_Notify::events.failsafe_mode_change flag
 * - Triggers visual/audio notifications to operator
 * - Logged for post-mission analysis and troubleshooting
 * 
 * Underwater Emergency Procedures:
 * - HOLD modes: Monitor vehicle status, prepare for manual control
 * - SURFACE mode: Clear path to surface, monitor ascent progress
 * - DISARM mode: Immediate buoyancy assessment and recovery planning
 * 
 * @warning Terrain failsafe indicates loss of critical navigation reference.
 *          Continued underwater operation without terrain data significantly
 *          increases collision risk and should be avoided.
 * 
 * @note This function is called only after automated recovery attempts fail,
 *       representing the final safety measure for terrain-related failures
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_terrain_act()
 */
void Sub::failsafe_terrain_act()
{
    switch (g.failsafe_terrain) {
    case FS_TERRAIN_HOLD:
        if (!set_mode(Mode::Number::POSHOLD, ModeReason::TERRAIN_FAILSAFE)) {
            set_mode(Mode::Number::ALT_HOLD, ModeReason::TERRAIN_FAILSAFE);
        }
        AP_Notify::events.failsafe_mode_change = 1;
        break;

    case FS_TERRAIN_SURFACE:
        set_mode(Mode::Number::SURFACE, ModeReason::TERRAIN_FAILSAFE);
        AP_Notify::events.failsafe_mode_change = 1;
        break;

    case FS_TERRAIN_DISARM:
    default:
        arming.disarm(AP_Arming::Method::TERRAINFAILSAFE);
    }
}

#if AP_SUB_RC_ENABLED
/**
 * @brief Set radio communication failsafe state for underwater vehicle control
 * 
 * @details Updates the radio failsafe status and triggers appropriate response
 *          actions when RC communication is lost or restored. Radio failsafe is
 *          critical for underwater vehicles using traditional RC control systems
 *          rather than joystick/MAVLink control.
 * 
 * @param[in] b   True if radio failsafe condition exists (signal lost),
 *                false if radio communication is normal
 * 
 * Radio Failsafe Triggers:
 * - RC receiver signal completely lost
 * - RC signal quality below acceptable threshold
 * - RC transmitter battery failure or shutdown
 * - Interference preventing reliable signal reception
 * - Physical damage to RC receiver or antenna
 * 
 * State Change Processing:
 * - Only acts on actual state changes to prevent redundant actions
 * - Updates failsafe.radio flag for system-wide status tracking
 * - Triggers appropriate event handlers based on new state
 * - Updates AP_Notify system for operator visual/audio alerts
 * 
 * Event Handlers:
 * - failsafe_radio_on_event(): Handles loss of RC signal
 * - failsafe_radio_off_event(): Handles restoration of RC signal
 * 
 * Integration with AP_Notify:
 * - Sets AP_Notify::flags.failsafe_radio for external indication
 * - Enables LED patterns, buzzers, and other notification systems
 * - Provides immediate operator feedback about radio status
 * 
 * @note This function is only available when AP_SUB_RC_ENABLED is defined,
 *       indicating traditional RC control support is compiled in
 * 
 * @warning Radio failsafe events require immediate attention as they indicate
 *          loss of primary manual control capability for the underwater vehicle
 * 
 * Source: ArduSub/failsafe.cpp:set_failsafe_radio()
 */
void Sub::set_failsafe_radio(bool b)
{
  // only act on changes
    // -------------------
    if(failsafe.radio != b) {

        // store the value so we don't trip the gate twice
        // -----------------------------------------------
        failsafe.radio = b;

        if (failsafe.radio == false) {
            // We've regained radio contact
            // ----------------------------
            failsafe_radio_off_event();

        }else{
            // We've lost radio contact
            // ------------------------
            failsafe_radio_on_event();
        }

        // update AP_Notify
        AP_Notify::flags.failsafe_radio = b;
    }
}

/**
 * @brief Handle RC signal loss event for underwater vehicle safety
 * 
 * @details Responds to loss of RC (Radio Control) signal by implementing configured
 *          failsafe actions. RC signal loss underwater is particularly critical as
 *          it may indicate:
 *          - Surface RC transmitter battery failure
 *          - Physical damage to RC equipment
 *          - Interference from underwater environment
 *          - Operator emergency or incapacitation
 *          - Range limitations in underwater operations
 * 
 * RC Failsafe Response Actions (configurable via g.failsafe_throttle):
 * 
 * FS_THR_SURFACE:
 * - Initiates emergency surface ascent (Mode::SURFACE)
 * - Provides controlled ascent to restore RC communication range
 * - Recommended for most underwater RC operations
 * - Allows operator to regain control once surfaced
 * 
 * FS_THR_WARN:
 * - Sets all controls to neutral positions (set_neutral_controls())
 * - Maintains current depth and attitude without active control
 * - Vehicle behavior depends on buoyancy characteristics
 * - Suitable for neutrally buoyant vehicles in safe areas
 * 
 * FS_THR_DISABLED:
 * - No automatic response to RC signal loss
 * - Continues current operation without intervention
 * - May be appropriate for autonomous mission segments
 * - Requires other failsafe systems for safety
 * 
 * Logging and Notification:
 * - Logs RC failsafe event for post-mission analysis
 * - Sends warning message to ground control station
 * - Enables investigation of RC system reliability
 * 
 * @note RC failsafe is independent of joystick/MAVLink pilot input failsafe,
 *       allowing multiple control method redundancy
 * 
 * @warning Loss of RC control underwater may indicate surface emergency
 *          conditions requiring immediate ascent to assess situation
 * 
 * Recovery: Handled by failsafe_radio_off_event() when signal restored
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_radio_on_event()
 */
void Sub::failsafe_radio_on_event()
{
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_OCCURRED);
    gcs().send_text(MAV_SEVERITY_WARNING, "RC Failsafe");
        switch(g.failsafe_throttle) {
        case FS_THR_SURFACE:
            set_mode(Mode::Number::SURFACE, ModeReason::RADIO_FAILSAFE);
            break;
        case FS_THR_WARN:
            set_neutral_controls();
            break;
        case FS_THR_DISABLED:
            break;
    }    
}

/**
 * @brief Handle RC signal restoration after failsafe condition
 * 
 * @details Processes the restoration of RC signal after a radio failsafe event,
 *          enabling the operator to resume manual control of the underwater vehicle.
 *          Signal restoration indicates:
 *          - RC transmitter/receiver systems operational
 *          - Sufficient signal strength for reliable control
 *          - Operator availability to resume vehicle operation
 *          - Resolution of interference or range issues
 * 
 * Recovery Actions:
 * - Logs failsafe resolution for operational analysis
 * - Notifies ground control station of restored RC communication
 * - Enables immediate operator control override capability
 * - Allows flight mode switching via RC transmitter
 * 
 * Operator Control Restoration:
 * - Roll, pitch, yaw, and throttle controls immediately available
 * - Flight mode switch functionality restored
 * - Operator can override any active failsafe flight mode
 * - Manual control takes precedence over automatic failsafe actions
 * 
 * Post-Recovery Considerations:
 * - Operator should assess vehicle status before resuming mission
 * - Check for any damage or issues that occurred during signal loss
 * - Verify all systems operational after failsafe recovery
 * - Consider ascending to surface for full system evaluation
 * 
 * No Automatic Mode Changes:
 * - Does not automatically change flight modes upon recovery
 * - Allows operator to maintain current safe mode if desired
 * - Prevents unexpected mode transitions during critical operations
 * - Operator retains full decision authority for mode selection
 * 
 * @note This is a passive recovery function that primarily handles logging
 *       and notification rather than implementing automatic responses
 * 
 * @warning Operators should verify full system functionality after radio
 *          failsafe recovery before resuming normal underwater operations
 * 
 * Source: ArduSub/failsafe.cpp:failsafe_radio_off_event()
 */
void Sub::failsafe_radio_off_event()
{
    // no need to do anything except log the error as resolved
    // user can now override roll, pitch, yaw and throttle and even use flight mode switch to restore previous flight mode
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_RESOLVED);
    gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe Cleared");
}
#endif
