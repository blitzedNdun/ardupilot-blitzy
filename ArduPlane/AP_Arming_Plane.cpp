/**
 * @file AP_Arming_Plane.cpp
 * @brief ArduPlane-specific arming system implementation
 * 
 * @details This module implements the fixed-wing aircraft specific arming and
 *          safety validation system, extending the base AP_Arming framework with
 *          plane-specific checks, failsafe validation, and quadplane integration.
 *          
 *          The ArduPlane arming system provides comprehensive pre-flight validation
 *          including airspeed sensor checks, control surface limits validation,
 *          quadplane motor configuration verification, and terrain following
 *          capability assessment. All safety checks are designed to prevent
 *          unsafe flight conditions and ensure reliable autonomous operation.
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * 
 * @note This implementation handles safety-critical pre-arm validation that
 *       prevents vehicle operation when unsafe conditions are detected.
 * 
 * @warning Modification of safety checks must be thoroughly tested and validated
 *          to ensure flight safety is not compromised.
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp
 * Related: /ArduPlane/AP_Arming_Plane.h, /libraries/AP_Arming/AP_Arming.cpp
 */

#include "AP_Arming_Plane.h"
#include "Plane.h"

#include "qautotune.h"

/**
 * @brief Motor spoolup delay after arming for quadplane safety
 * 
 * @details Time delay from successful arming to motor spoolup initiation for
 *          quadplane configurations. This safety margin prevents immediate
 *          motor activation and allows pilot preparation time.
 * 
 * @note Only active when OPTION_DELAY_ARMING or OPTION_TILT_DISARMED is enabled
 * @warning Modifying this value affects quadplane safety timing requirements
 */
constexpr uint32_t AP_ARMING_DELAY_MS = 2000; // delay from arming to start of motor spoolup

/**
 * @brief ArduPlane parameter group information table
 * 
 * @details Defines the parameter structure for plane-specific arming configuration,
 *          inheriting base arming parameters and adding plane-specific extensions
 *          such as blackbox logging speed thresholds for test environments.
 * 
 * @note Index 3 (RUDDER) is reserved and should not be reused for compatibility
 * @warning Parameter changes require careful validation to maintain safety margins
 * 
 * Source: Parameter definitions in AP_Arming_Plane.cpp:var_info[]
 */
const AP_Param::GroupInfo AP_Arming_Plane::var_info[] = {
    // variables from parent vehicle
    AP_NESTEDGROUPINFO(AP_Arming, 0),

    // index 3 was RUDDER and should not be used

#if AP_PLANE_BLACKBOX_LOGGING
    /**
     * @Param: BBOX_SPD
     * @DisplayName: Blackbox speed threshold for automatic arming
     * @Description: 3D GPS speed threshold above which the vehicle will automatically 
     *               arm for data logging purposes. This parameter enables automatic 
     *               logging during vehicle transport or testing scenarios.
     * @Units: m/s
     * @Increment: 1
     * @Range: 1 20
     * @User: Advanced
     * 
     * @warning CRITICAL SAFETY: This should ONLY be used on vehicles with no 
     *          propellers attached and when the flight controller is not actively 
     *          controlling the vehicle. Improper use can result in unintended 
     *          motor activation and serious injury.
     * 
     * @note Blackbox logging automatically disarms after 20 seconds below threshold
     */
    AP_GROUPINFO("BBOX_SPD", 4, AP_Arming_Plane, blackbox_speed, 5),
#endif // AP_PLANE_BLACKBOX_LOGGING
    
    AP_GROUPEND
};

/**
 * @brief Determine if terrain database is required for safe operation
 * 
 * @details Evaluates whether the terrain database must have all required data
 *          loaded before allowing vehicle arming. This is critical for terrain
 *          following operations where the aircraft must maintain safe altitude
 *          above ground level.
 * 
 * @return true if terrain database must be fully loaded before arming
 * @return false if terrain database is not required for current configuration
 * 
 * @note Terrain following requires pre-loaded elevation data to prevent
 *       ground collision during autonomous flight
 * 
 * @warning Arming without required terrain data in terrain-following mode
 *          can result in controlled flight into terrain (CFIT)
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:terrain_database_required()
 */
bool AP_Arming_Plane::terrain_database_required() const
{
#if AP_TERRAIN_AVAILABLE
    // Terrain following mode requires complete terrain database
    if (plane.g.terrain_follow) {
        return true;
    }
#endif
    // Defer to base class for other terrain requirements
    return AP_Arming::terrain_database_required();
}

/**
 * @brief Comprehensive pre-flight safety validation for fixed-wing aircraft
 * 
 * @details Performs extensive safety checks before allowing vehicle arming,
 *          including control surface limits, airspeed sensor validation,
 *          failsafe configuration verification, and vehicle-specific requirements.
 *          This function implements the core safety barrier preventing unsafe
 *          flight operations.
 * 
 * @param[in] display_failure Whether to display failure messages to ground station
 * 
 * @return true if all pre-arm checks pass and vehicle is safe to arm
 * @return false if any safety check fails, preventing arming
 * 
 * @note Executes at main loop rate during pre-arm sequence
 * @warning Bypassing these checks can result in vehicle loss or injury
 * 
 * Safety Validation Sequence:
 * 1. System initialization verification
 * 2. Base arming system checks (GPS, compass, accelerometer, battery)
 * 3. Airspeed sensor validation (if equipped)
 * 4. Failsafe configuration validation
 * 5. Control surface limit verification
 * 6. RC input validation
 * 7. Quadplane-specific checks (if enabled)
 * 8. ADSB collision avoidance status
 * 9. Mission state validation
 * 10. Flight mode specific requirements
 * 
 * Critical Safety Parameters Validated:
 * - ROLL_LIMIT_DEG: Must be ≥3° for adequate control authority
 * - PTCH_LIM_MAX_DEG: Must be ≥3° for climb capability
 * - PTCH_LIM_MIN_DEG: Must be ≤-3° for descent capability  
 * - AIRSPEED_MIN: Must exceed minimum safe airspeed threshold
 * - Throttle failsafe configuration consistency
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:pre_arm_checks()
 */
bool AP_Arming_Plane::pre_arm_checks(bool display_failure)
{
    // Skip checks if already armed or arming not required
    if (armed || require == (uint8_t)Required::NO) {
        return true;
    }
    
    // Verify system initialization completed
    if (!hal.scheduler->is_system_initialized()) {
        check_failed(display_failure, "System not initialised");
        return false;
    }
    
    // If all arming checks disabled, perform only mandatory checks
    if (checks_to_perform == 0) {
        return mandatory_checks(display_failure);
    }
    
    // Watchdog reset bypass for in-flight recovery scenarios
    if (hal.util->was_watchdog_armed()) {
        // SAFETY: Allow in-flight re-arming after watchdog reset for BVLOS recovery
        // This enables telemetry-commanded return-to-launch after system reset
        return true;
    }

    // Execute base arming system validation
    bool ret = AP_Arming::pre_arm_checks(display_failure);

#if AP_AIRSPEED_ENABLED
    // CRITICAL: Validate airspeed sensor for fixed-wing flight safety
    ret &= AP_Arming::airspeed_checks(display_failure);
#endif

    // SAFETY CHECK: Validate failsafe timeout configuration consistency
    if (plane.g.fs_timeout_long < plane.g.fs_timeout_short && plane.g.fs_action_short != FS_ACTION_SHORT_DISABLED) {
        check_failed(display_failure, "FS_LONG_TIMEOUT < FS_SHORT_TIMEOUT");
        ret = false;
    }

    // CRITICAL: Validate control surface authority limits
    if (plane.aparm.roll_limit < 3) {
        check_failed(display_failure, "ROLL_LIMIT_DEG too small (%.1f)", plane.aparm.roll_limit.get());
        ret = false;
    }

    if (plane.aparm.pitch_limit_max < 3) {
        check_failed(display_failure, "PTCH_LIM_MAX_DEG too small (%.1f)", plane.aparm.pitch_limit_max.get());
        ret = false;
    }

    if (plane.aparm.pitch_limit_min > -3) {
        check_failed(display_failure, "PTCH_LIM_MIN_DEG too large (%.1f)", plane.aparm.pitch_limit_min.get());
        ret = false;
    }

    // SAFETY: Validate minimum airspeed for stall prevention
    if (plane.aparm.airspeed_min < MIN_AIRSPEED_MIN) {
        check_failed(display_failure, "AIRSPEED_MIN too low (%i < %i)", plane.aparm.airspeed_min.get(), MIN_AIRSPEED_MIN);
        ret = false;
    }

    // CRITICAL: Validate throttle failsafe configuration for reversed throttle
    if (plane.channel_throttle->get_reverse() && 
        plane.g.throttle_fs_enabled != Plane::ThrFailsafe::Disabled &&
        plane.g.throttle_fs_value < 
        plane.channel_throttle->get_radio_max()) {
        check_failed(display_failure, "Invalid THR_FS_VALUE for rev throttle");
        ret = false;
    }

    // Validate RC receiver connectivity if required
    ret &= rc_received_if_enabled_check(display_failure);

#if HAL_QUADPLANE_ENABLED
    // VTOL-specific safety validation
    ret &= quadplane_checks(display_failure);
#endif

    // SAFETY: Check for active ADSB collision threats
    if (plane.failsafe.adsb) {
        check_failed(display_failure, "ADSB threat detected");
        ret = false;
    }

    // Validate throttle trim position if center-stick option enabled
    if (plane.flight_option_enabled(FlightOptions::CENTER_THROTTLE_TRIM)){
       int16_t trim = plane.channel_throttle->get_radio_trim();
       if (trim < 1250 || trim > 1750) {
           check_failed(display_failure, "Throttle trim not near center stick(%u)",trim );
           ret = false;
       }
    }

    // SAFETY: Prevent arming during active landing sequence
    if (plane.mission.get_in_landing_sequence_flag() &&
        !plane.mission.starts_with_takeoff_cmd()) {
        check_failed(display_failure,"In landing sequence");
        ret = false;
    }

    // Flight mode specific pre-arm requirements
    char failure_msg[50] {};
    if (!plane.control_mode->pre_arm_checks(ARRAY_SIZE(failure_msg), failure_msg)) {
        check_failed(display_failure, "%s %s", plane.control_mode->name(), failure_msg);
        return false;
    }

    return ret;
}

/**
 * @brief Execute mandatory safety checks that cannot be bypassed
 * 
 * @details Performs essential safety validation that must pass regardless of
 *          ARMING_CHECK parameter settings. These checks represent the absolute
 *          minimum safety requirements for vehicle operation and cannot be
 *          disabled through configuration.
 * 
 * @param[in] display_failure Whether to display failure messages to operator
 * 
 * @return true if all mandatory checks pass
 * @return false if any mandatory safety requirement fails
 * 
 * @note Called when ARMING_CHECK=0 or arming is forced
 * @warning These checks represent the last safety barrier and must never be bypassed
 * 
 * Mandatory Safety Requirements:
 * - RC receiver connectivity (if RC failsafe enabled)
 * - Critical system initialization
 * - Hardware safety switch status
 * - Battery voltage minimum thresholds
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:mandatory_checks()
 */
bool AP_Arming_Plane::mandatory_checks(bool display_failure)
{
    bool ret = true;

    // MANDATORY: RC connectivity validation if failsafe requires RC
    ret &= rc_received_if_enabled_check(display_failure);

    // Execute base mandatory safety checks
    ret &= AP_Arming::mandatory_checks(display_failure);

    return ret;
}


#if HAL_QUADPLANE_ENABLED
/**
 * @brief Comprehensive quadplane (VTOL) pre-arm safety validation
 * 
 * @details Performs extensive safety checks specific to vertical take-off and
 *          landing (VTOL) aircraft configurations, including motor validation,
 *          control parameter verification, and configuration consistency checks.
 *          Ensures safe operation of hybrid fixed-wing/multirotor aircraft.
 * 
 * @param[in] display_failure Whether to display failure messages to operator
 * 
 * @return true if all quadplane safety checks pass
 * @return false if any VTOL-specific safety requirement fails
 * 
 * @note Only executed when quadplane functionality is enabled
 * @warning VTOL aircraft have additional complexity requiring thorough validation
 * 
 * VTOL Safety Validation Areas:
 * 1. Quadplane subsystem initialization and availability
 * 2. Scheduler loop rate adequacy for multirotor control (≥100Hz)
 * 3. Motor configuration and ESC connectivity
 * 4. Control authority limits (Q_ANGLE_MAX: 10-80°)
 * 5. Vehicle type consistency (tailsitter vs tiltrotor exclusivity)
 * 6. Position and attitude controller parameter validation
 * 7. Assist mode configuration for safety (Q_ASSIST_SPEED)
 * 8. Forward thrust integration compatibility
 * 
 * Critical VTOL Parameters:
 * - Q_ANGLE_MAX: Maximum lean angle (10-80°) for attitude control authority
 * - Q_ASSIST_SPEED: Airspeed threshold for quadplane assist mode activation
 * - SCHED_LOOP_RATE: Must be ≥100Hz for stable multirotor control
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:quadplane_checks()
 */
bool AP_Arming_Plane::quadplane_checks(bool display_failure)
{
    // Skip checks if quadplane functionality not enabled
    if (!plane.quadplane.enabled()) {
        return true;
    }

    // CRITICAL: Verify quadplane subsystem is running
    if (!plane.quadplane.available()) {
        check_failed(display_failure, "Quadplane enabled but not running");
        return false;
    }

    bool ret = true;

    // CRITICAL: Verify scheduler rate adequate for multirotor control
    if (plane.scheduler.get_loop_rate_hz() < 100) {
        check_failed(display_failure, "quadplane needs SCHED_LOOP_RATE >= 100");
        ret = false;
    }

    // SAFETY: Validate motor configuration and ESC connectivity
    char failure_msg[50] {};
    if (!plane.quadplane.motors->arming_checks(ARRAY_SIZE(failure_msg), failure_msg)) {
        check_failed(display_failure, "Motors: %s", failure_msg);
        ret = false;
    }

    // CRITICAL: Validate maximum lean angle for control authority
    if (plane.quadplane.aparm.angle_max < 1000 || plane.quadplane.aparm.angle_max > 8000) {
        check_failed(Check::PARAMETERS, display_failure, "Check Q_ANGLE_MAX");
        ret = false;
    }

    // SAFETY: Ensure mutually exclusive VTOL configurations
    if ((plane.quadplane.tailsitter.enable > 0) && (plane.quadplane.tiltrotor.enable > 0)) {
        check_failed(Check::PARAMETERS, display_failure, "set TAILSIT_ENABLE 0 or TILT_ENABLE 0");
        ret = false;
    } else {
        // Validate configuration completeness for enabled VTOL types
        if ((plane.quadplane.tailsitter.enable > 0) && !plane.quadplane.tailsitter.enabled()) {
            check_failed(Check::PARAMETERS, display_failure, "tailsitter setup not complete, reboot");
            ret = false;
        }

        if ((plane.quadplane.tiltrotor.enable > 0) && !plane.quadplane.tiltrotor.enabled()) {
            check_failed(Check::PARAMETERS, display_failure, "tiltrotor setup not complete, reboot");
            ret = false;
        }
    }

    // CRITICAL: Validate position control parameter consistency
    if (!plane.quadplane.pos_control->pre_arm_checks("PSC", failure_msg, ARRAY_SIZE(failure_msg))) {
        check_failed(Check::PARAMETERS, display_failure, "Bad parameter: %s", failure_msg);
        ret = false;
    }
    
    // CRITICAL: Validate attitude control parameter consistency  
    if (!plane.quadplane.attitude_control->pre_arm_checks("ATC", failure_msg, ARRAY_SIZE(failure_msg))) {
        check_failed(Check::PARAMETERS, display_failure, "Bad parameter: %s", failure_msg);
        ret = false;
    }

    // SAFETY RECOMMENDATION: Q_ASSIST_SPEED should be enabled for most quadplanes
    // Provides automatic multirotor assistance during low-speed/high-angle situations
    if (check_enabled(Check::PARAMETERS) &&
        is_zero(plane.quadplane.assist.speed) &&
        !plane.quadplane.tailsitter.enabled()) {
        check_failed(display_failure,"Q_ASSIST_SPEED is not set");
        ret = false;
    }

    // SAFETY: Validate forward thrust configuration for tailsitters
    if ((plane.quadplane.tailsitter.enable > 0) && (plane.quadplane.q_fwd_thr_use != QuadPlane::FwdThrUse::OFF)) {
        check_failed(Check::PARAMETERS, display_failure, "set Q_FWD_THR_USE to 0");
        ret = false;
    }

    return ret;
}
#endif // HAL_QUADPLANE_ENABLED

/**
 * @brief Validate Inertial Navigation System (INS) for flight safety
 * 
 * @details Performs comprehensive validation of inertial measurement units (IMUs),
 *          attitude estimation systems, and navigation filter health. Critical
 *          for ensuring accurate vehicle state estimation required for stable
 *          autonomous flight operation.
 * 
 * @param[in] display_failure Whether to display failure messages to operator
 * 
 * @return true if all INS validation checks pass
 * @return false if any inertial navigation system check fails
 * 
 * @note Executes during pre-arm sequence when INS checks enabled
 * @warning INS failures can result in attitude control instability and crashes
 * 
 * INS Validation Components:
 * 1. Base INS system validation (gyroscope, accelerometer health)
 * 2. IMU calibration status and consistency checks
 * 3. AHRS (Attitude Heading Reference System) integrity
 * 4. Navigation filter convergence and health
 * 5. Sensor fusion algorithm validation
 * 
 * Critical Safety Aspects:
 * - Gyroscope bias stability and temperature compensation
 * - Accelerometer calibration and vibration assessment
 * - Compass integration and declination accuracy
 * - EKF convergence and innovation consistency
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:ins_checks()
 */
bool AP_Arming_Plane::ins_checks(bool display_failure)
{
    // Execute base INS validation (gyro, accel, calibration)
    if (!AP_Arming::ins_checks(display_failure)) {
        return false;
    }

    // CRITICAL: Additional plane-specific AHRS validation
    if (check_enabled(Check::INS)) {
        char failure_msg[50] = {};
        // Validate attitude and heading reference system integrity
        if (!AP::ahrs().pre_arm_check(true, failure_msg, sizeof(failure_msg))) {
            check_failed(Check::INS, display_failure, "AHRS: %s", failure_msg);
            return false;
        }
    }

    return true;
}

/**
 * @brief Execute final arming validation immediately before motor enable
 * 
 * @details Performs last-moment safety checks immediately before enabling
 *          motors and transferring control authority to the autopilot. These
 *          checks validate dynamic conditions that may have changed since
 *          pre-arm validation.
 * 
 * @param[in] method Arming method used (RUDDER, GCS, RC, etc.)
 * 
 * @return true if final arming checks pass and motors may be enabled
 * @return false if any final safety check fails, preventing arming
 * 
 * @note Executes immediately before motor spoolup begins
 * @warning Final opportunity to prevent unsafe motor activation
 * 
 * Final Arming Validation:
 * - Real-time system state verification
 * - Control surface response validation  
 * - Battery voltage stability check
 * - Communication link integrity
 * - Flight mode readiness confirmation
 * 
 * Special Cases:
 * - Watchdog reset recovery: Bypasses checks for in-flight re-arming
 * - BVLOS operations: Allows telemetry-commanded recovery arming
 * - Disabled checks: Only mandatory validation performed
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:arm_checks()
 */
bool AP_Arming_Plane::arm_checks(AP_Arming::Method method)
{
    // Skip comprehensive checks if arming validation disabled
    if (checks_to_perform == 0) {
        return true;
    }

    // RECOVERY: Allow in-flight re-arming after watchdog reset
    if (hal.util->was_watchdog_armed()) {
        // Critical for BVLOS flight recovery - enables telemetry-commanded RTL
        // after system reset when pilot cannot physically intervene
        gcs().send_text(MAV_SEVERITY_WARNING, "watchdog: Bypassing arming checks");
        return true;
    }

    // Execute base system final arming validation
    return AP_Arming::arm_checks(method);
}

/**
 * @brief Update hardware abstraction layer arming state propagation
 * 
 * @details Synchronizes the software arming state with hardware-specific
 *          arming indicators and subsystem notifications. Ensures consistent
 *          arming state across all vehicle subsystems and external interfaces.
 * 
 * @note Called immediately after successful arm/disarm operations
 * @warning Must maintain state consistency between all subsystems
 * 
 * State Propagation Sequence:
 * 1. Update HAL soft-armed state for hardware integration
 * 2. Notify quadplane subsystem of arming state change
 * 3. Activate safety interlocks and motor enable signals
 * 4. Update external system interfaces
 * 
 * Hardware Integration:
 * - HAL soft-armed flag controls motor enable circuits
 * - Quadplane motor controller arming state synchronization
 * - Safety switch and LED indicator management
 * - External system notification (CAN, MAVLink)
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:change_arm_state()
 */
void AP_Arming_Plane::change_arm_state(void)
{
    // Update HAL software arming state for hardware integration
    update_soft_armed();
    
#if HAL_QUADPLANE_ENABLED
    // Synchronize quadplane motor controller arming state
    plane.quadplane.set_armed(hal.util->get_soft_armed());
#endif
}

/**
 * @brief Execute complete vehicle arming sequence for flight operations
 * 
 * @details Performs the complete transition from disarmed to armed state,
 *          including safety validation, home position establishment, subsystem
 *          initialization, and motor enable preparation. This function
 *          represents the final commitment to flight-ready status.
 * 
 * @param[in] method Arming method (RUDDER, GCS, RC, SWITCH, etc.)
 * @param[in] do_arming_checks Whether to perform safety validation
 * 
 * @return true if arming sequence completes successfully
 * @return false if any arming step fails, maintaining disarmed state
 * 
 * @note Executes complete arming sequence including home position update
 * @warning Once armed, vehicle is ready for immediate motor activation
 * 
 * Arming Sequence Operations:
 * 1. Execute base arming system validation and state transition
 * 2. Update and validate home position for return-to-launch
 * 3. Force home position consistency for relative altitude operations
 * 4. Propagate arming state to all subsystems and hardware
 * 5. Initialize motor spoolup delay timer for quadplane safety
 * 6. Validate autoland mode readiness (if enabled)
 * 7. Initialize rudder takeoff warning system (if applicable)
 * 8. Notify operator of successful arming completion
 * 
 * Critical Safety Considerations:
 * - Home position must be accurately established before flight
 * - EKF height datum reset ensures altitude reference accuracy
 * - Motor spoolup delay prevents immediate full-power activation
 * - All subsystems must acknowledge armed state before motor enable
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:arm()
 */
bool AP_Arming_Plane::arm(const AP_Arming::Method method, const bool do_arming_checks)
{
    // Execute base arming system validation and state transition
    if (!AP_Arming::arm(method, do_arming_checks)) {
        return false;
    }

    // CRITICAL: Establish accurate home position for return-to-launch
    if (plane.update_home()) {
        // Force home position consistency if EKF refuses height datum reset
        // Essential for relative altitude takeoff operations
        if (plane.ahrs.set_home(plane.current_loc)) {
            // Synchronize current location with established home position
            plane.update_current_loc();
        }
    }

    // Propagate arming state to hardware and subsystems
    change_arm_state();

    // SAFETY: Initialize motor spoolup delay for quadplane configurations
    delay_arming = true;

#if MODE_AUTOLAND_ENABLED
    // Validate autoland mode readiness for armed operations
    plane.mode_autoland.arm_check();
#endif

    // Initialize rudder takeoff warning system for pilot awareness
    if (method == AP_Arming::Method::RUDDER) {
        plane.takeoff_state.rudder_takeoff_warn_ms = AP_HAL::millis();
    }

    // Notify ground control station and pilot of successful arming
    send_arm_disarm_statustext("Throttle armed");

    return true;
}

/**
 * @brief Execute complete vehicle disarming sequence for safe shutdown
 * 
 * @details Performs the complete transition from armed to disarmed state,
 *          including safety validation, motor shutdown, subsystem reset,
 *          and flight state cleanup. Ensures safe vehicle state for
 *          ground handling and maintenance.
 * 
 * @param[in] method Disarming method (GCS, RUDDER, AUTO, etc.)
 * @param[in] do_disarm_checks Whether to perform safety validation
 * 
 * @return true if disarming sequence completes successfully
 * @return false if disarm safety checks fail (e.g., still flying)
 * 
 * @note Executes complete state cleanup and subsystem reset
 * @warning Disarming while flying can result in vehicle loss
 * 
 * Disarming Sequence Operations:
 * 1. Validate disarm safety conditions (not flying for GCS/rudder)
 * 2. Execute base disarming system state transition
 * 3. Reset mission state (except in AUTO mode)
 * 4. Suppress throttle output in auto-throttle modes
 * 5. Disable quadplane air mode if no manual switch assigned
 * 6. Propagate disarmed state to hardware and subsystems
 * 7. Save auto-tuned parameters (if qautotune active)
 * 8. Reset airspeed command variables
 * 9. Clear takeoff direction state
 * 10. Notify operator of successful disarm completion
 * 
 * Safety Protections:
 * - Prevents GCS/rudder disarm while aircraft is flying
 * - Maintains mission state during AUTO mode operations
 * - Ensures safe throttle suppression in automated modes
 * - Clears temporary flight state for next operation
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:disarm()
 */
bool AP_Arming_Plane::disarm(const AP_Arming::Method method, bool do_disarm_checks)
{
    // SAFETY: Prevent dangerous disarm while flying (GCS/rudder methods only)
    if (do_disarm_checks &&
        (AP_Arming::method_is_GCS(method) ||
         method == AP_Arming::Method::RUDDER)) {
        if (plane.is_flying()) {
            // Critical safety check - disarming while flying causes crash
            return false;
        }
    }

    // Execute base disarming system validation and state transition
    if (!AP_Arming::disarm(method, do_disarm_checks)) {
        return false;
    }
    
    // Reset mission state except during AUTO mode operations
    if (plane.control_mode != &plane.mode_auto) {
        plane.mission.reset();
    }

    // SAFETY: Suppress throttle output in automatic throttle modes
    plane.throttle_suppressed = plane.control_mode->does_auto_throttle();

#if HAL_QUADPLANE_ENABLED
    // Disable air mode if no manual override switch configured
    if ((plane.quadplane.air_mode == AirMode::ON) && 
        (rc().find_channel_for_option(RC_Channel::AUX_FUNC::AIRMODE) == nullptr)) {
        plane.quadplane.air_mode = AirMode::OFF;
    }
#endif

    // Propagate disarmed state to hardware and subsystems
    change_arm_state();

#if QAUTOTUNE_ENABLED
    // Preserve auto-tuned parameters if qautotune was active
    plane.quadplane.qautotune.disarmed(plane.control_mode == &plane.mode_qautotune);
#endif

    // Reset airspeed command state for next flight
    plane.new_airspeed_cm = -1;

#if MODE_AUTOLAND_ENABLED
    // Clear takeoff direction state for next operation
    plane.takeoff_state.initial_direction.initialized = false;
#endif

    // Notify ground control station and pilot of successful disarm
    send_arm_disarm_statustext("Throttle disarmed");
    return true;
}

/**
 * @brief Continuously update software arming state and special logging modes
 * 
 * @details Maintains real-time synchronization between logical arming state
 *          and hardware interfaces, while managing special operational modes
 *          such as blackbox logging and quadplane motor testing. Called
 *          continuously to ensure state consistency.
 * 
 * @note Executes at main loop rate to maintain real-time state accuracy
 * @warning Blackbox mode can automatically arm/disarm based on GPS speed
 * 
 * Continuous State Management:
 * 1. Determine current logical arming state
 * 2. Account for motor testing operations (quadplane)
 * 3. Update hardware abstraction layer soft-armed flag
 * 4. Synchronize data logging system with arming state
 * 5. Manage motor spoolup delay timer
 * 6. Handle blackbox logging automatic arm/disarm
 * 
 * Special Operational Modes:
 * - Motor Testing: Temporarily sets armed state for safe motor tests
 * - Blackbox Logging: Automatic arming for data collection during transport
 * - Delay Arming: Prevents immediate motor spoolup after arming
 * 
 * Blackbox Logging Safety:
 * - Forces safety switch active to prevent motor operation
 * - Disables RC protocols to prevent inadvertent control
 * - Automatically disarms after 20 seconds below speed threshold
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:update_soft_armed()
 */
void AP_Arming_Plane::update_soft_armed()
{
    // Determine current logical arming state
    bool _armed = is_armed();
    
#if HAL_QUADPLANE_ENABLED
    // SPECIAL CASE: Motor testing requires armed state for safety systems
    if (plane.quadplane.motor_test.running){
        _armed = true;
    }
#endif

    // Update hardware abstraction layer soft-armed state
    hal.util->set_soft_armed(_armed);
    
#if HAL_LOGGING_ENABLED
    // Synchronize data logging system with current arming state
    AP::logger().set_vehicle_armed(hal.util->get_soft_armed());
#endif

    // SAFETY: Manage motor spoolup delay timer for quadplane configurations
    if (delay_arming &&
        (AP_HAL::millis() - hal.util->get_last_armed_change() >= AP_ARMING_DELAY_MS)) {
        delay_arming = false;
    }

#if AP_PLANE_BLACKBOX_LOGGING
    // SPECIAL MODE: Blackbox logging for vehicle transport and testing
    if (blackbox_speed > 0) {
        const float speed3d = plane.gps.status() >= AP_GPS::GPS_OK_FIX_3D?plane.gps.velocity().length():0;
        const uint32_t now = AP_HAL::millis();
        
        // Track time above speed threshold for automatic disarm timing
        if (speed3d > blackbox_speed) {
            last_over_3dspeed_ms = now;
        }
        
        // AUTOMATIC ARMING: Enable logging when moving above threshold
        if (!_armed && speed3d > blackbox_speed) {
            // CRITICAL SAFETY: Force safety systems active
            hal.rcout->force_safety_on();          // Prevent motor activation
            AP_Param::set_by_name("RC_PROTOCOLS", 0); // Disable RC control
            
            // Arm for logging without safety checks
            arm(Method::BLACKBOX, false);
            gcs().send_text(MAV_SEVERITY_WARNING, "BlackBox: arming at %.1f m/s", speed3d);
        }
        
        // AUTOMATIC DISARMING: Stop logging after 20 seconds below threshold
        if (_armed && now - last_over_3dspeed_ms > 20000U) {
            gcs().send_text(MAV_SEVERITY_WARNING, "BlackBox: disarming at %.1f m/s", speed3d);
            disarm(Method::BLACKBOX, false);
        }
    }
#endif
}

/**
 * @brief Validate mission plan compatibility with aircraft configuration
 * 
 * @details Performs comprehensive analysis of uploaded mission plans to ensure
 *          compatibility with vehicle configuration, flight capabilities, and
 *          safety requirements. Prevents execution of missions that could
 *          result in unsafe flight conditions or mission failures.
 * 
 * @param[in] report Whether to display failure messages to operator
 * 
 * @return true if mission plan passes all validation checks
 * @return false if mission plan contains incompatible or unsafe elements
 * 
 * @note Executes during mission upload and pre-arm validation
 * @warning Mission execution without validation can result in crashes
 * 
 * Mission Validation Categories:
 * 1. Base mission validation (waypoint format, geographic bounds)
 * 2. RTL autoland configuration consistency
 * 3. VTOL-specific approach and landing validation
 * 4. Flight envelope compatibility
 * 5. Failsafe integration requirements
 * 
 * Fixed-Wing Specific Checks:
 * - RTL_AUTOLAND parameter consistency with DO_LAND_START commands
 * - DO_RETURN_PATH_START compatibility with autoland configuration
 * - VTOL approach distance validation for safe landing
 * - Landing speed and stopping distance calculations
 * 
 * VTOL Landing Safety:
 * - Minimum approach distance based on stopping performance
 * - Landing speed compatibility with quadplane capabilities
 * - Transition zone safety margins
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:mission_checks()
 */
bool AP_Arming_Plane::mission_checks(bool report)
{
    // Execute base mission format and content validation
    bool ret = AP_Arming::mission_checks(report);
    
    // SAFETY: Validate RTL autoland configuration consistency
    if (plane.g.rtl_autoland == RtlAutoland::RTL_DISABLE) {
        // Check for conflicting DO_LAND_START commands
        if (plane.mission.contains_item(MAV_CMD_DO_LAND_START)) {
            ret = false;
            check_failed(Check::MISSION, report, "DO_LAND_START set and RTL_AUTOLAND disabled");
        }
        
        // Check for conflicting DO_RETURN_PATH_START commands
        if (plane.mission.contains_item(MAV_CMD_DO_RETURN_PATH_START)) {
            ret = false;
            check_failed(Check::MISSION, report, "DO_RETURN_PATH_START set and RTL_AUTOLAND disabled");
        }
    }
    
#if HAL_QUADPLANE_ENABLED
    // VTOL-SPECIFIC: Validate quadplane mission requirements
    if (plane.quadplane.available()) {
        const uint16_t num_commands = plane.mission.num_commands();
        AP_Mission::Mission_Command prev_cmd {};
        
        // Analyze mission command sequence for VTOL safety
        for (uint16_t i=1; i<num_commands; i++) {
            AP_Mission::Mission_Command cmd;
            if (!plane.mission.read_cmd_from_storage(i, cmd)) {
                break;
            }
            
            // CRITICAL: Validate VTOL landing approach distance
            if (plane.is_land_command(cmd.id) &&
                prev_cmd.id == MAV_CMD_NAV_WAYPOINT) {
                
                // Calculate approach distance and required stopping distance
                const float dist = cmd.content.location.get_distance(prev_cmd.content.location);
                const float tecs_land_speed = plane.TECS_controller.get_land_airspeed();
                const float landing_speed = is_positive(tecs_land_speed) ? 
                                          tecs_land_speed : plane.aparm.airspeed_cruise;
                
                // Apply safety margin to calculated stopping distance
                const float min_dist = 0.75 * plane.quadplane.stopping_distance(sq(landing_speed));
                
                if (dist < min_dist) {
                    ret = false;
                    check_failed(Check::MISSION, report, "VTOL land too short, min %.0fm", min_dist);
                }
            }
            prev_cmd = cmd;
        }
    }
#endif
    return ret;
}

/**
 * @brief Validate RC receiver connectivity when required for safe operation
 * 
 * @details Ensures radio control receiver connectivity is established before
 *          arming when RC failsafe functionality is enabled. Critical for
 *          preventing arming when pilot cannot regain manual control during
 *          emergency situations.
 * 
 * @param[in] display_failure Whether to display failure messages to operator
 * 
 * @return true if RC connectivity requirements are satisfied
 * @return false if RC is required but not available, blocking arming
 * 
 * @note Only enforced when throttle failsafe is enabled
 * @warning Arming without required RC can prevent emergency pilot intervention
 * 
 * RC Connectivity Validation Logic:
 * 1. Skip check if no RC protocols configured (autonomous operation)
 * 2. Require RC connection if throttle failsafe enabled
 * 3. Accept either direct RC receiver or GCS RC override
 * 4. Block arming until valid RC signal established
 * 
 * Safety Rationale:
 * - RC failsafe requires pilot control capability for emergency recovery
 * - Prevents autonomous operation without manual override capability
 * - Ensures pilot can intervene during failsafe scenarios
 * - Validates RC system functionality before flight
 * 
 * Configuration Dependencies:
 * - RC_PROTOCOLS: Determines if RC connectivity expected
 * - THR_FAILSAFE: Enables/disables RC connectivity requirement
 * - RC override via MAVLink: Alternative to direct RC receiver
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp:rc_received_if_enabled_check()
 */
bool AP_Arming_Plane::rc_received_if_enabled_check(bool display_failure)
{
    // Skip RC check if no protocols configured (autonomous-only operation)
    if (rc().enabled_protocols() == 0) {
        return true;
    }

    // CRITICAL: Require RC connectivity when throttle failsafe enabled
    // Ensures pilot can regain control during emergency scenarios
    if ((plane.g.throttle_fs_enabled == Plane::ThrFailsafe::Enabled) &&
        !(rc().has_had_rc_receiver() || rc().has_had_rc_override())) {
        check_failed(display_failure, "Waiting for RC");
        return false;
    }

    return true;
}
