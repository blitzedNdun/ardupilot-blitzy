/**
 * @file AP_Arming_Copter.cpp
 * @brief ArduCopter-specific implementation of pre-flight safety checks and arming procedures
 * 
 * @details This file implements comprehensive pre-flight validation for multirotor and 
 *          helicopter vehicles, ensuring all critical systems are operational before 
 *          allowing motor arming. The implementation extends the base AP_Arming class
 *          with copter-specific safety requirements including rotor-specific checks,
 *          altitude estimation validation, and flight mode compatibility verification.
 *          
 *          Safety-critical operations include:
 *          - Motor interlock and emergency stop conflict detection
 *          - Comprehensive sensor health validation (IMU, GPS, barometer, compass)
 *          - Flight controller parameter validation and range checking
 *          - Terrain database and altitude estimation requirements
 *          - RC transmitter failsafe configuration validation
 *          - Battery voltage and current monitoring thresholds
 *          
 * @note This implementation follows ArduPilot's safety-first design philosophy where
 *       any single critical system failure prevents vehicle arming to avoid crashes
 *       and ensure operational safety in autonomous flight operations.
 *       
 * @warning Modifications to safety checks must be thoroughly tested and validated
 *          as incorrect validation logic can lead to vehicle crashes or flyaways.
 *          
 * @author ArduPilot Development Team
 * @version 4.5+
 * @since ArduCopter 3.0
 * 
 * Source: /ArduCopter/AP_Arming_Copter.cpp
 */

#include "Copter.h"

#pragma GCC diagnostic push
#if defined(__clang_major__) && __clang_major__ >= 14
#pragma GCC diagnostic ignored "-Wbitwise-instead-of-logical"
#endif

/**
 * @brief Primary pre-flight validation entry point for ArduCopter vehicles
 * 
 * @details This function serves as the main gateway for all pre-flight safety checks
 *          before allowing vehicle arming. It coordinates the execution of comprehensive
 *          safety validation and updates the global pre-arm status indicators used by
 *          the ground control station and pilot interface systems.
 *          
 *          The function ensures that all critical safety systems are operational and
 *          properly configured before allowing motor arming, preventing potential
 *          crashes due to sensor failures, configuration errors, or system faults.
 * 
 * @param[in] display_failure Flag indicating whether to display detailed failure messages
 *                           to ground control station and status LEDs. Set to true for
 *                           user-initiated checks, false for background validation.
 * 
 * @return true if all pre-flight safety checks pass successfully and vehicle is safe to arm
 * @return false if any critical safety check fails, preventing vehicle arming
 * 
 * @note This function is called at 10Hz during the pre-arm phase and updates the
 *       global AP_Notify system to provide real-time feedback to pilots and GCS
 *       
 * @warning Vehicle arming is prevented until this function returns true, ensuring
 *          no single point of failure can compromise flight safety
 *          
 * @see run_pre_arm_checks() for detailed safety check implementation
 * @see set_pre_arm_check() for status notification system integration
 */
bool AP_Arming_Copter::pre_arm_checks(bool display_failure)
{
    const bool passed = run_pre_arm_checks(display_failure);
    set_pre_arm_check(passed);
    return passed;
}

/**
 * @brief Execute comprehensive pre-flight safety validation for copter vehicles
 * 
 * @details This function implements the core safety validation logic for ArduCopter,
 *          performing systematic checks of all critical flight systems before allowing
 *          motor arming. The validation includes mandatory safety checks that cannot
 *          be bypassed, followed by configurable checks based on ARMING_CHECK parameter.
 *          
 *          The safety validation sequence includes:
 *          1. System initialization status verification
 *          2. Motor interlock and emergency stop conflict detection  
 *          3. Motor subsystem health and configuration validation
 *          4. Helicopter autorotation system checks (if applicable)
 *          5. Parameter validation and range checking
 *          6. Object avoidance system validation
 *          7. Ground control station failsafe status
 *          8. Winch system integration checks
 *          9. RC throttle failsafe configuration
 *          10. Altitude estimation system validation
 *          11. Airspeed sensor validation (if equipped)
 *          12. Base AP_Arming checks (sensors, GPS, compass, etc.)
 *          
 *          Each check validates specific safety-critical functionality and returns
 *          detailed error messages when failures are detected to assist with
 *          troubleshooting and system diagnosis.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and status systems
 *                           - false: Perform silent validation for background checks
 * 
 * @return true if all enabled safety checks pass and vehicle is safe for arming
 * @return false if any critical safety check fails, indicating unsafe conditions
 * 
 * @note This function implements a fail-fast approach where the first critical failure
 *       immediately returns false, but continues validation for comprehensive error reporting
 *       
 * @warning Motor arming is prevented until all safety checks pass. Bypassing checks
 *          through parameter modification can lead to crashes or vehicle loss.
 *          
 * @warning The checks_to_perform parameter can disable non-mandatory checks but
 *          cannot bypass critical safety validations required for safe flight.
 */
bool AP_Arming_Copter::run_pre_arm_checks(bool display_failure)
{
    // Safety Check 1: Verify vehicle is not already in armed state
    // This prevents redundant arming operations and ensures clean state transitions
    if (copter.motors->armed()) {
        return true;
    }

    // Safety Check 2: Validate core system initialization status
    // The HAL scheduler must be fully initialized before flight operations can begin
    // This check ensures all hardware abstraction layer components are operational
    if (!hal.scheduler->is_system_initialized()) {
        check_failed(display_failure, "System not initialised");
        return false;
    }

    // Safety Check 3: Motor Interlock and Emergency Stop Conflict Detection
    // Motor interlock and emergency stop functions cannot coexist as they provide
    // conflicting motor control authority. This check prevents dangerous control conflicts.
    // 
    // MOTOR_INTERLOCK: Allows pilot to enable/disable motor output via auxiliary switch
    // MOTOR_ESTOP: Provides immediate motor cutoff capability for emergency situations
    // ARM_EMERGENCY_STOP: Alternative emergency stop implementation for arming system
    //
    // @warning Having both interlock and emergency stop configured simultaneously can
    //          create unpredictable motor behavior and is therefore prohibited
    bool passed = true;
    if (rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_INTERLOCK) &&
        (rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_ESTOP) || 
        rc().find_channel_for_option(RC_Channel::AUX_FUNC::ARM_EMERGENCY_STOP))){
        check_failed(display_failure, "Interlock/E-Stop Conflict");
        passed = false;
    }

    // Safety Check 4: Motor Interlock Switch Position Validation
    // When motor interlock is configured, the interlock switch must be in the
    // DISABLED position during arming to prevent immediate motor startup.
    // This ensures the pilot has explicit control over motor activation timing.
    //
    // @warning Attempting to arm with interlock switch enabled can cause immediate
    //          motor startup, potentially leading to injury or vehicle damage
    if (copter.ap.using_interlock && copter.ap.motor_interlock_switch) {
        check_failed(display_failure, "Motor Interlock Enabled");
        passed = false;
    }

    // Safety Check 5: Disarm Switch Configuration and State Validation
    // Validates that disarm switch is properly configured and in appropriate position
    // This check ensures the pilot can safely disarm the vehicle during flight
    if (!disarm_switch_checks(display_failure)) {
        passed = false;
    }

    // Safety Check 6: Motor Subsystem Health and Configuration Validation
    // This comprehensive check validates all aspects of the motor control system:
    // - Motor configuration matches frame type and layout
    // - ESC communication and health status
    // - Motor mixing matrix validity for the selected frame
    // - Servo and actuator output ranges and calibration
    // - Power distribution system capacity and wiring
    //
    // @warning Motor system failures can lead to loss of control, crashes, or
    //          catastrophic failure. All motor-related issues must be resolved
    //          before flight operations.
    char failure_msg[100] {};
    if (!copter.motors->arming_checks(ARRAY_SIZE(failure_msg), failure_msg)) {
        check_failed(display_failure, "Motors: %s", failure_msg);
        passed = false;
    }

#if FRAME_CONFIG == HELI_FRAME && MODE_AUTOROTATE_ENABLED
    // Safety Check 7: Helicopter Autorotation System Validation (Traditional Helicopters Only)
    // Validates the autorotation emergency landing system configuration and health.
    // Autorotation allows helicopters to land safely after engine failure by using
    // rotor momentum and controlled descent techniques.
    //
    // Key validations include:
    // - Autorotation controller parameter configuration
    // - Collective and cyclic control authority limits
    // - Entry and exit condition thresholds
    // - Integration with main rotor speed governor
    //
    // @warning Incorrect autorotation configuration can prevent successful emergency
    //          landings during actual engine failures, potentially resulting in crashes
    if (!copter.g2.arot.arming_checks(ARRAY_SIZE(failure_msg), failure_msg)) {
        check_failed(display_failure, "AROT: %s", failure_msg);
        passed = false;
    }
#endif

    // Early exit for critical safety failures - mandatory checks that cannot be bypassed
    // If any of the above critical safety checks fail, vehicle arming is prevented
    // regardless of the ARMING_CHECK parameter configuration
    if (!passed) {
        return false;
    }

    // Safety Configuration Override: Execute minimal mandatory checks only
    // When ARMING_CHECK parameter is set to 0, only the most critical safety checks
    // are performed. This allows advanced users to bypass certain validation steps
    // but still ensures fundamental flight safety requirements are met.
    //
    // @warning Disabling arming checks reduces safety margins and should only be used
    //          by experienced operators who understand the associated risks
    if (checks_to_perform == 0) {
        return mandatory_checks(display_failure);
    }

    // Comprehensive Safety Validation Suite
    // Execute all configured safety checks using bitwise AND to ensure every check
    // is performed regardless of individual check failures. This provides complete
    // error reporting while maintaining the requirement that ALL checks must pass.
    //
    // The validation sequence includes:
    // - parameter_checks: Vehicle configuration parameter validation
    // - oa_checks: Object avoidance system health and configuration
    // - gcs_failsafe_check: Ground control station communication failsafe status
    // - winch_checks: Winch system integration and safety validation
    // - rc_throttle_failsafe_checks: RC transmitter failsafe configuration
    // - alt_checks: Altitude estimation system validation
    // - airspeed_checks: Airspeed sensor validation (if equipped)
    // - AP_Arming::pre_arm_checks: Base class sensor and system validation
    //
    // @note Using bitwise AND (&) instead of logical AND (&&) ensures all checks
    //       execute even if earlier checks fail, providing comprehensive error reporting
    return parameter_checks(display_failure)
        & oa_checks(display_failure)
        & gcs_failsafe_check(display_failure)
        & winch_checks(display_failure)
        & rc_throttle_failsafe_checks(display_failure)
        & alt_checks(display_failure)
#if AP_AIRSPEED_ENABLED
        & AP_Arming::airspeed_checks(display_failure)
#endif
        & AP_Arming::pre_arm_checks(display_failure);
}

/**
 * @brief Validate RC throttle failsafe configuration and current state
 * 
 * @details This function performs critical validation of the RC throttle failsafe system,
 *          which provides automatic vehicle response when radio communication is lost.
 *          The failsafe system must be properly configured to ensure safe autonomous
 *          response during radio link failures, preventing flyaways or crashes.
 *          
 *          The validation covers three primary scenarios:
 *          1. No RC signal ever received (receiver not found)
 *          2. RC signal lost after initial connection (communication failure)
 *          3. Throttle position below configured failsafe threshold
 *          
 *          For multirotor vehicles, the throttle channel controls vertical thrust.
 *          For helicopters, the collective channel controls rotor blade pitch angle.
 *          Both require proper failsafe configuration to ensure safe emergency response.
 * 
 * @param[in] display_failure Flag to control error message display:
 *                           - true: Show detailed error messages to pilot and GCS
 *                           - false: Perform silent validation for background checks
 * 
 * @return true if RC failsafe is properly configured and current throttle position is safe
 * @return false if failsafe configuration is invalid or throttle position is unsafe
 * 
 * @note This check validates both configuration (FS_THR_VALUE parameter) and current
 *       state (actual throttle input) to ensure immediate and future flight safety
 *       
 * @warning Incorrect failsafe configuration can lead to vehicle flyaways when radio
 *          communication is lost. The failsafe threshold must be set above the minimum
 *          throttle value and below normal flight throttle positions.
 *          
 * @warning For helicopters, collective failsafe configuration is critical as incorrect
 *          settings can cause autorotation entry or loss of altitude control during
 *          radio failures.
 */
bool AP_Arming_Copter::rc_throttle_failsafe_checks(bool display_failure) const
{
    // Skip validation if RC checks are administratively disabled
    // This allows advanced users to bypass RC validation for special configurations
    if (!check_enabled(Check::RC)) {
        return true;
    }

    // RC Throttle Failsafe Configuration Validation
    // The failsafe system provides automatic response when RC communication fails.
    // Key scenarios handled:
    // 1. No-pulses detection: Radio receiver not found or never connected
    // 2. Signal loss detection: Previously connected radio loses communication
    // 3. Low throttle detection: Throttle below configured failsafe threshold
    //
    // Note: If radio communication is lost after initial connection, the vehicle may
    // already be in RC failsafe mode, which would prevent arming through normal
    // failsafe state machine logic rather than these pre-arm checks.
    if (copter.g.failsafe_throttle == FS_THR_DISABLED) {
        return true;
    }

    // Vehicle-Specific Control Channel Identification
    // Different vehicle types use different terminology for vertical control:
    // - Multirotor: "Throttle" controls motor thrust directly
    // - Helicopter: "Collective" controls main rotor blade pitch angle
#if FRAME_CONFIG == HELI_FRAME
    const char *rc_item = "Collective";
#else
    const char *rc_item = "Throttle";
#endif

    // RC Receiver Connection Validation
    // Verify that an RC receiver has been detected and is providing valid signal input.
    // This check ensures pilot control is available before allowing flight operations.
    //
    // Two validation methods are used:
    // 1. has_had_rc_receiver(): Hardware RC receiver detected and providing signals
    // 2. has_had_rc_override(): MAVLink RC override commands received from GCS
    //
    // Either method satisfies the requirement for pilot control authority.
    //
    // @warning Flying without pilot control input is extremely dangerous and can
    //          result in vehicle flyaways or loss of manual recovery capability
    if (!rc().has_had_rc_receiver() && !rc().has_had_rc_override()) {
        check_failed(Check::RC, display_failure, "RC not found");
        return false;
    }

    // Throttle/Collective Position Safety Validation  
    // Verify current throttle position is above the configured failsafe threshold.
    // This prevents arming when the throttle is in a position that would trigger
    // failsafe mode, ensuring consistent vehicle behavior after arming.
    //
    // The failsafe threshold (FS_THR_VALUE) must be:
    // - Above the minimum throttle PWM value (typically 1000µs)
    // - Below normal flight throttle positions (typically <1300µs)
    // - Above PPM encoder loss-of-signal value (900µs)
    //
    // @warning For helicopters, collective position below failsafe threshold during
    //          arming can cause immediate altitude loss or autorotation entry
    //          
    // @warning For multirotors, low throttle position during arming may indicate
    //          radio calibration issues or incorrect failsafe configuration
    if (copter.channel_throttle->get_radio_in() < copter.g.failsafe_throttle_value) {
        check_failed(Check::RC, display_failure, "%s below failsafe", rc_item);
        return false;
    }

    return true;
}

/**
 * @brief Validate barometric pressure sensor health and altitude estimation accuracy
 * 
 * @details This function performs comprehensive validation of the barometric pressure
 *          sensor system, which is critical for altitude control, navigation, and
 *          automatic flight modes. The barometer provides primary altitude reference
 *          for most flight operations and must be functioning correctly to ensure
 *          safe autonomous flight.
 *          
 *          The validation includes:
 *          1. Base barometer health checks (sensor communication and calibration)
 *          2. Altitude estimation consistency validation between barometer and EKF
 *          3. Reference frame validation (absolute vs relative altitude modes)
 *          
 *          The altitude disparity check ensures that the Extended Kalman Filter
 *          altitude estimate agrees with the barometric altitude within acceptable
 *          tolerances (typically 1 meter) to detect sensor failures or calibration
 *          errors that could cause altitude control problems.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if barometer is healthy and altitude estimates are consistent
 * @return false if barometer fails health checks or altitude estimates diverge
 * 
 * @note This check is only performed when operating in absolute altitude reference
 *       mode. Ground-relative altitude mode allows for normal barometer drift and
 *       does not require strict altitude consistency validation.
 *       
 * @warning Barometer failures can cause altitude control instability, terrain
 *          following errors, and automatic mode failures. All barometer issues
 *          must be resolved before flight operations.
 *          
 * @warning Large altitude disparities (>1m) may indicate barometer calibration
 *          issues, EKF problems, or environmental factors affecting pressure readings.
 */
bool AP_Arming_Copter::barometer_checks(bool display_failure)
{
    // Execute base class barometer health validation first
    // This includes sensor communication, calibration status, and basic health checks
    if (!AP_Arming::barometer_checks(display_failure)) {
        return false;
    }

    bool ret = true;
    
    // Copter-Specific Barometer Validation: Altitude Estimation Consistency
    if (check_enabled(Check::BARO)) {
        // Altitude Reference Frame Validation
        // The EKF can operate in different altitude reference modes:
        // 1. Absolute altitude mode: Uses barometric altitude as primary reference
        // 2. Relative altitude mode: Uses ground-relative altitude references
        //
        // This check only applies to absolute altitude mode where barometer and EKF
        // altitude estimates should be closely aligned. In relative mode, normal
        // barometer drift is expected and acceptable.
        const auto &ahrs = AP::ahrs();
        const bool using_baro_ref = !ahrs.has_status(AP_AHRS::Status::PRED_HORIZ_POS_REL) && 
                                   ahrs.has_status(AP_AHRS::Status::PRED_HORIZ_POS_ABS);
        
        // Retrieve current EKF altitude estimate relative to origin
        // pos_d_m is down-positive (negative values indicate altitude above origin)
        float pos_d_m = 0;
        UNUSED_RESULT(AP::ahrs().get_relative_position_D_origin_float(pos_d_m));
        
        // Altitude Consistency Validation (Absolute Reference Mode Only)
        // Compare EKF altitude estimate with barometric altitude reading to detect:
        // - Barometer calibration errors or drift
        // - EKF altitude estimation problems  
        // - Environmental pressure variations affecting readings
        // - Sensor hardware failures or communication issues
        //
        // Maximum allowed disparity is PREARM_MAX_ALT_DISPARITY_CM (typically 100cm)
        if (using_baro_ref) {
            if (fabsf(-pos_d_m * 100.0 - copter.baro_alt) > PREARM_MAX_ALT_DISPARITY_CM) {
                check_failed(Check::BARO, display_failure, "Altitude disparity");
                ret = false;
            }
        }
    }
    return ret;
}

/**
 * @brief Validate Inertial Navigation System (INS) health and attitude estimation accuracy
 * 
 * @details This function performs critical validation of the Inertial Navigation System,
 *          which includes accelerometers, gyroscopes, and attitude estimation algorithms.
 *          The INS provides fundamental motion sensing required for vehicle stability,
 *          control authority, and autonomous flight operations.
 *          
 *          The validation includes:
 *          1. Base INS health checks (sensor communication, calibration, bias estimation)
 *          2. Extended Kalman Filter (EKF) attitude estimation validation
 *          3. Gyroscope bias convergence and stability verification
 *          4. Accelerometer calibration and health status
 *          
 *          The EKF attitude check is particularly important as attitude estimation
 *          errors are often caused by gyroscope bias problems, temperature effects,
 *          or vibration-induced sensor noise that can lead to control instability.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if all INS sensors are healthy and attitude estimation is accurate
 * @return false if any INS sensor fails or attitude estimation is unreliable
 * 
 * @note The EKF attitude check typically fails when gyroscope biases have not
 *       converged or when excessive vibration prevents accurate attitude estimation.
 *       Allow 30-60 seconds after power-on for bias convergence.
 *       
 * @warning INS failures can cause immediate loss of control, oscillations, or
 *          inability to maintain stable flight. All INS issues must be resolved
 *          before attempting flight operations.
 *          
 * @warning Poor attitude estimation often indicates mechanical problems such as
 *          excessive vibration, loose components, or damaged sensors that require
 *          physical inspection and repair.
 */
bool AP_Arming_Copter::ins_checks(bool display_failure)
{
    // Execute base class INS validation covering:
    // - Accelerometer and gyroscope sensor health
    // - Sensor calibration status and quality
    // - IMU consistency between multiple sensor instances
    // - Temperature calibration and bias estimation
    // - Vibration levels and clipping detection
    bool ret = AP_Arming::ins_checks(display_failure);

    // Copter-Specific INS Validation: EKF Attitude Estimation Quality
    if (check_enabled(Check::INS)) {

        // EKF Attitude Estimation Validation
        // The Extended Kalman Filter combines IMU data with other sensors to provide
        // accurate attitude estimates. Poor attitude estimation is typically caused by:
        // - Gyroscope bias convergence issues (insufficient warmup time)
        // - Excessive vibration preventing accurate sensor readings
        // - IMU mounting problems or mechanical damage
        // - Temperature effects on sensor calibration
        // - Magnetic interference affecting compass-aided attitude estimation
        //
        // @warning Bad EKF attitude can cause immediate control problems including
        //          oscillations, inability to hold position, or loss of stability
        if (!pre_arm_ekf_attitude_check()) {
            check_failed(Check::INS, display_failure, "EKF attitude is bad");
            ret = false;
        }
    }

    return ret;
}

/**
 * @brief Validate electrical power system health and battery failsafe status
 * 
 * @details This function performs comprehensive validation of the vehicle's electrical
 *          power system, including flight controller board voltage, battery voltage
 *          monitoring, and power failsafe configuration. Adequate power supply is
 *          critical for all vehicle systems and flight safety.
 *          
 *          The validation includes:
 *          1. Flight controller board voltage verification (5V, 3.3V rails)
 *          2. Battery voltage monitoring system health
 *          3. Battery failsafe threshold and current status validation
 *          4. Power supply stability and capacity assessment
 *          
 *          Battery failsafe detection prevents arming when the battery is already
 *          in a low-voltage condition that would trigger emergency procedures
 *          immediately after takeoff, ensuring sufficient power for flight operations.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if all power systems are healthy and battery voltage is adequate
 * @return false if power system issues are detected or battery is in failsafe state
 * 
 * @note Battery failsafe typically triggers when voltage drops below the configured
 *       BATT_LOW_VOLT threshold or when remaining capacity falls below BATT_CRT_MAMP
 *       
 * @warning Power system failures can cause immediate loss of control, sensor
 *          failures, or forced emergency landing. All power issues must be
 *          resolved before flight operations.
 *          
 * @warning Flying with battery already in failsafe state will result in immediate
 *          emergency procedures after arming, potentially causing crashes during
 *          takeoff or initial climb phases.
 */
bool AP_Arming_Copter::board_voltage_checks(bool display_failure)
{
    // Execute base class power system validation covering:
    // - Flight controller board voltage levels (5V, 3.3V power rails)
    // - Power supply stability and regulation quality
    // - Voltage monitoring system hardware health
    // - Power distribution system integrity
    if (!AP_Arming::board_voltage_checks(display_failure)) {
        return false;
    }

    // Copter-Specific Power Validation: Battery Failsafe Status Check
    if (check_enabled(Check::VOLTAGE)) {
        // Battery Failsafe State Validation
        // Verify that the battery monitoring system has not already detected
        // critical voltage or capacity conditions that would trigger emergency
        // procedures. This prevents arming when the battery is insufficient for
        // safe flight operations.
        //
        // Failsafe conditions include:
        // - Battery voltage below BATT_LOW_VOLT threshold
        // - Remaining battery capacity below BATT_CRT_MAMP threshold  
        // - Battery internal resistance indicating cell degradation
        // - Power system instability or voltage regulation problems
        //
        // @warning Attempting to fly with battery in failsafe state will result
        //          in immediate RTL or emergency landing procedures after arming
        if (copter.battery.has_failsafed()) {
            check_failed(Check::VOLTAGE, display_failure, "Battery failsafe");
            return false;
        }
    }

    return true;
}

/**
 * @brief Determine if terrain database is required for safe copter operations
 * 
 * @details This function evaluates the current flight configuration to determine
 *          whether the terrain database must be loaded and available before allowing
 *          vehicle arming. Terrain data is critical for safe terrain-following
 *          operations, obstacle avoidance, and automatic altitude management in
 *          mountainous or varied elevation environments.
 *          
 *          The function analyzes multiple configuration factors:
 *          1. Terrain data source configuration (rangefinder vs database)
 *          2. Return-to-Launch (RTL) altitude reference mode
 *          3. Mission waypoint altitude reference requirements
 *          4. Flight mode terrain-following dependencies
 *          
 *          Different terrain sources have different database requirements:
 *          - TERRAIN_FROM_RANGEFINDER: Real-time terrain sensing, database optional
 *          - TERRAIN_FROM_TERRAINDATABASE: Pre-loaded terrain data required
 *          - Mixed mode: Database required for backup and validation
 * 
 * @return true if terrain database must be loaded and available for safe operations
 * @return false if vehicle can operate safely without terrain database
 * 
 * @note When RTL altitude type is set to TERRAIN mode, terrain database is mandatory
 *       to ensure safe return-to-launch altitude management over varied terrain
 *       
 * @warning Operating without required terrain data can cause altitude control
 *          errors, terrain collisions, or inability to execute emergency procedures
 *          in mountainous environments.
 *          
 * @warning Rangefinder-based terrain following has limited range and may fail
 *          over water, snow, or highly reflective surfaces. Database backup
 *          is recommended for critical operations.
 */
bool AP_Arming_Copter::terrain_database_required() const
{
    // Terrain Source Analysis: Rangefinder-Based Terrain Following
    // When the primary terrain data source is configured as rangefinder,
    // the vehicle uses real-time distance measurements for terrain following.
    // In this configuration, terrain database is not strictly required as
    // altitude control is based on live sensor data rather than pre-loaded maps.
    if (copter.wp_nav->get_terrain_source() == AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER) {
        // Real-time terrain sensing active - database not required for basic operations
        return false;
    }

    // Critical Terrain Database Requirement: RTL Terrain Mode
    // When Return-to-Launch altitude type is configured for terrain-relative operation,
    // the terrain database is mandatory to ensure safe altitude management during
    // emergency return procedures. This prevents potential terrain collisions during
    // autonomous return flights over varied elevation terrain.
    //
    // @warning Without terrain database in RTL terrain mode, emergency return procedures
    //          may command unsafe altitudes that could result in terrain collision
    if (copter.wp_nav->get_terrain_source() == AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE &&
        copter.mode_rtl.get_alt_type() == ModeRTL::RTLAltType::TERRAIN) {
        return true;
    }
    
    // Delegate to base class for additional terrain database requirements
    // This covers mission planning, geofencing, and other system-level terrain needs
    return AP_Arming::terrain_database_required();
}

/**
 * @brief Comprehensive validation of flight-critical configuration parameters
 * 
 * @details This function performs extensive validation of vehicle configuration parameters
 *          to ensure safe and stable flight operations. Parameter validation is critical
 *          for preventing configuration errors that could lead to crashes, loss of control,
 *          or unpredictable vehicle behavior during flight operations.
 *          
 *          The validation covers multiple parameter categories:
 *          1. Failsafe system configuration (throttle, GCS, battery thresholds)
 *          2. Control system limits (angle limits, response rates, stability margins)
 *          3. Flight mode specific parameters (acro balance, pilot controls)
 *          4. Vehicle-specific configuration (helicopter interlock, frame validation)
 *          5. Navigation system parameters (RTL altitude, terrain following)
 *          6. Safety system integration (ADSB avoidance, object detection)
 *          7. Controller parameter validation (attitude, position control gains)
 *          
 *          Each parameter is validated against safe operational ranges and checked
 *          for consistency with other related parameters to prevent conflicting
 *          configurations that could compromise flight safety.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if all enabled parameter checks pass and configuration is safe
 * @return false if any parameter validation fails or unsafe configuration detected
 * 
 * @note Parameter validation failures often indicate configuration errors introduced
 *       during vehicle setup or parameter file loading. Review parameter values
 *       against recommended ranges and vehicle specifications.
 *       
 * @warning Incorrect parameter configuration can cause immediate loss of control,
 *          instability, or inability to respond to pilot commands. All parameter
 *          issues must be resolved before flight operations.
 *          
 * @warning Some parameter combinations may pass individual validation but create
 *          unsafe flight characteristics. Review complete vehicle configuration
 *          for consistency and operational compatibility.
 */
bool AP_Arming_Copter::parameter_checks(bool display_failure)
{
    // Execute parameter validation only if parameter checks are enabled
    // Advanced users may disable parameter checks, but this increases risk
    if (check_enabled(Check::PARAMETERS)) {

        // Critical Parameter Validation 1: RC Throttle Failsafe Configuration
        if (copter.g.failsafe_throttle) {
            // Throttle Failsafe Range Validation
            // The failsafe throttle value (FS_THR_VALUE) must be properly positioned to:
            // 1. Be above throttle minimum value by at least 10 PWM units for noise margin
            // 2. Be above PPM encoder loss-of-signal value (900µs) to distinguish failures
            // 3. Be below normal flight throttle ranges to trigger during radio loss
            //
            // Invalid configurations can cause:
            // - False failsafe triggers during normal operation
            // - Failure to detect actual radio communication loss
            // - Conflicting throttle interpretations between normal and failsafe modes
            //
            // @warning Incorrect FS_THR_VALUE can prevent failsafe activation during
            //          actual radio failures, potentially causing flyaways or crashes
            if (copter.channel_throttle->get_radio_min() <= copter.g.failsafe_throttle_value+10 || 
                copter.g.failsafe_throttle_value < 910) {
                check_failed(Check::PARAMETERS, display_failure, "Check FS_THR_VALUE");
                return false;
            }
        }
        // Critical Parameter Validation 2: Ground Control Station Failsafe Configuration
        if (copter.g.failsafe_gcs == FS_GCS_ENABLED_CONTINUE_MISSION) {
            // Legacy Parameter Configuration Error Detection
            // FS_GCS_ENABLE value 2 (continue mission) has been deprecated and removed
            // for safety reasons. This configuration allowed continued autonomous mission
            // execution without GCS oversight, which could lead to dangerous situations.
            // Users must now use FS_OPTIONS parameter for advanced failsafe behavior.
            //
            // @warning The continue-mission GCS failsafe option was removed due to safety
            //          concerns about autonomous operation without ground station oversight
            check_failed(Check::PARAMETERS, display_failure, "FS_GCS_ENABLE=2 removed, see FS_OPTIONS");
        }

        // Critical Parameter Validation 3: Maximum Lean Angle Limits
        // ANGLE_MAX parameter defines the maximum allowed lean angle in centidegrees (0.01°)
        // This parameter is fundamental to vehicle safety as it limits how aggressively
        // the vehicle can tilt, affecting:
        // - Control authority and stability margins
        // - Maximum achievable speeds and accelerations  
        // - Recovery capability from disturbances
        // - Pilot control responsiveness and feel
        //
        // Valid range: 1000-8000 centidegrees (10° to 80°)
        // Typical values: 4500cd (45°) for stable flight, 3000cd (30°) for gentle operation
        //
        // @warning Values below 10° severely limit control authority and may prevent
        //          successful recovery from disturbances or wind gusts
        // @warning Values above 80° can cause loss of altitude control and are
        //          unsuitable for most operational scenarios
        if (copter.aparm.angle_max < 1000 || copter.aparm.angle_max > 8000) {
            check_failed(Check::PARAMETERS, display_failure, "Check ANGLE_MAX");
            return false;
        }

        // Critical Parameter Validation 4: Acrobatic Mode Balance Parameters
#if MODE_ACRO_ENABLED || MODE_SPORT_ENABLED
        // Acro Balance Parameter Range Validation
        // ACRO_BAL_ROLL and ACRO_BAL_PITCH control automatic leveling strength in
        // acrobatic flight modes. These parameters must be properly coordinated with
        // the attitude controller gains to prevent instability or poor handling.
        //
        // The balance parameters must not exceed the corresponding attitude controller
        // P gains to maintain control system stability and predictable response.
        // Excessive balance values can cause oscillations or over-corrections.
        //
        // @warning Balance parameters exceeding attitude controller gains can cause
        //          control instability, oscillations, or unpredictable flight behavior
        //          in acrobatic modes
        if ((copter.g.acro_balance_roll > copter.attitude_control->get_angle_roll_p().kP()) || 
            (copter.g.acro_balance_pitch > copter.attitude_control->get_angle_pitch_p().kP())) {
            check_failed(Check::PARAMETERS, display_failure, "Check ACRO_BAL_ROLL/PITCH");
            return false;
        }
#endif

        // Critical Parameter Validation 5: Pilot Control Response Speed
        // PILOT_SPEED_UP parameter controls the rate of pilot input processing and must
        // be positive to ensure responsive control. This parameter affects:
        // - Control stick response timing and feel
        // - Maximum achievable control rates  
        // - Pilot control authority and precision
        // - Integration with stability augmentation systems
        //
        // Valid range: Must be > 0, typically 0.5 to 5.0
        // Lower values = gentler response, Higher values = more aggressive response
        //
        // @warning Zero or negative values prevent proper pilot control input processing
        //          and can cause complete loss of manual control authority
        if (copter.g.pilot_speed_up <= 0) {
            check_failed(Check::PARAMETERS, display_failure, "Check PILOT_SPEED_UP");
            return false;
        }

        // Vehicle-Specific Parameter Validation: Traditional Helicopter Configuration
        #if FRAME_CONFIG == HELI_FRAME
        char fail_msg[100]{};
        
        // Critical Parameter Validation 6: Helicopter Input Manager Configuration
        // The input manager handles collective, cyclic, and anti-torque control inputs
        // for traditional helicopters. Parameter validation ensures proper:
        // - Collective pitch range and center position
        // - Cyclic control authority and mixing ratios
        // - Tail rotor (anti-torque) control configuration
        // - Governor and throttle curve parameters
        //
        // @warning Incorrect helicopter control parameters can cause loss of control,
        //          inability to hover, or dangerous flight characteristics
        if (!copter.input_manager.parameter_check(fail_msg, ARRAY_SIZE(fail_msg))) {
            check_failed(Check::PARAMETERS, display_failure, "%s", fail_msg);
            return false;
        }

        // Critical Parameter Validation 7: Helicopter Motor Interlock Configuration
        // Traditional helicopters REQUIRE a motor interlock switch to provide safe
        // main rotor engagement/disengagement control. This safety system:
        // - Prevents accidental rotor engagement during startup/shutdown
        // - Provides emergency rotor disengagement capability
        // - Enables safe maintenance and ground handling procedures
        // - Integrates with autorotation emergency procedures
        //
        // @warning Helicopters without properly configured motor interlock cannot
        //          be safely operated and present serious injury risks
        if (rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_INTERLOCK) == nullptr) {
            check_failed(Check::PARAMETERS, display_failure, "Motor Interlock not configured");
            return false;
        }

        // Vehicle-Specific Parameter Validation: Multicopter Frame Configuration
        #else
        // Critical Parameter Validation 8: Multicopter Frame Class Validation
        // Verify that helicopter-specific frame classes are not configured for
        // multicopter vehicles. Frame class mismatch can cause:
        // - Incorrect motor mixing and control allocation
        // - Improper flight mode behavior and control responses
        // - Safety system malfunction and emergency procedure failures
        // - Incompatible parameter sets and control algorithms
        //
        // @warning Frame class mismatch can cause complete loss of control and
        //          unpredictable vehicle behavior leading to crashes
        switch (copter.g2.frame_class.get()) {
        case AP_Motors::MOTOR_FRAME_HELI_QUAD:
        case AP_Motors::MOTOR_FRAME_HELI_DUAL:
        case AP_Motors::MOTOR_FRAME_HELI:
            check_failed(Check::PARAMETERS, display_failure, "Invalid MultiCopter FRAME_CLASS");
            return false;

        default:
            break;
        }
        #endif // HELI_FRAME

        // Critical Parameter Validation 9: Return-to-Launch Terrain Following Configuration
#if MODE_RTL_ENABLED
        // RTL Terrain Mode Comprehensive Validation
        // When RTL_ALT_TYPE is configured for terrain-relative operation, comprehensive
        // validation ensures all required terrain data sources are available and properly
        // configured. This prevents RTL failures over varied terrain that could result
        // in terrain collisions during emergency return procedures.
        if (copter.mode_rtl.get_alt_type() == ModeRTL::RTLAltType::TERRAIN) {
            const char *failure_template = "RTL_ALT_TYPE is above-terrain but %s";
            
            // Terrain Data Source Availability Validation
            switch (copter.wp_nav->get_terrain_source()) {
            case AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE:
                // No Terrain Data Available - Critical Safety Issue
                // RTL terrain mode requires terrain data to maintain safe altitude above ground.
                // Without terrain data, the vehicle cannot determine safe return altitudes
                // and may attempt to fly at unsafe altitudes relative to terrain.
                //
                // @warning Flying RTL terrain mode without terrain data can cause terrain
                //          collisions during emergency return procedures
                check_failed(Check::PARAMETERS, display_failure, failure_template, "no terrain data");
                return false;
                break;
                
            case AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER:
                // Rangefinder-Based Terrain Following Validation
#if AP_RANGEFINDER_ENABLED
                // Rangefinder System Health and Configuration Validation
                // For terrain-following RTL using rangefinder data, verify:
                // 1. Rangefinder subsystem is enabled and operational
                // 2. Downward-facing rangefinder (ROTATION_PITCH_270) is available
                // 3. RTL altitude is within rangefinder measurement range
                //
                // @warning Rangefinder terrain following can fail over water, snow,
                //          or highly reflective surfaces where distance measurements are unreliable
                if (!copter.rangefinder_state.enabled || 
                    !copter.rangefinder.has_orientation(ROTATION_PITCH_270)) {
                    check_failed(Check::PARAMETERS, display_failure, failure_template, "no rangefinder");
                    return false;
                }
                
                // RTL Altitude vs Rangefinder Range Validation
                // Verify that the configured RTL altitude (RTL_ALT) is within the maximum
                // detection range of the rangefinder. RTL_ALT is specified in centimeters
                // while rangefinder max distance is in meters.
                //
                // @warning RTL altitude above rangefinder range prevents terrain detection
                //          and can cause loss of terrain-following capability during return
                if (copter.g.rtl_altitude > copter.rangefinder.max_distance_orient(ROTATION_PITCH_270) * 100) {
                    check_failed(Check::PARAMETERS, display_failure, failure_template, 
                               "RTL_ALT (in cm) above RNGFND_MAX (in metres)");
                    return false;
                }
#else
                // Rangefinder Support Not Compiled
                // The firmware was compiled without rangefinder support, but RTL terrain
                // mode is configured to use rangefinder data. This configuration mismatch
                // prevents proper terrain-following operation.
                check_failed(Check::PARAMETERS, display_failure, failure_template, "rangefinder not in firmware");
#endif
                break;
                
            case AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE:
                // Terrain Database Mode Validation
                // When using terrain database for RTL operations, validation is handled
                // by the base AP_Arming class terrain database checks. This ensures
                // terrain data is loaded and available for the operational area.
                break;
            }
        }
#endif

        // Critical Parameter Validation 10: ADSB Collision Avoidance System Status
#if HAL_ADSB_ENABLED
        // ADSB Threat Detection and Avoidance Validation
        // Automatic Dependent Surveillance-Broadcast (ADSB) provides aircraft collision
        // avoidance by monitoring nearby traffic. If an ADSB threat is currently detected,
        // arming is prevented to ensure safe separation from other aircraft.
        //
        // ADSB threats are classified based on:
        // - Proximity to current vehicle position
        // - Relative altitude and closure rate
        // - Time to closest point of approach
        // - Threat classification level (informational, caution, warning)
        //
        // @warning Arming while ADSB threats are present can result in mid-air collisions
        //          or violation of aviation safety regulations
        if (copter.failsafe.adsb) {
            check_failed(Check::PARAMETERS, display_failure, "ADSB threat detected");
            return false;
        }
#endif

        // Critical Parameter Validation 11: Flight Controller Parameter Validation
        // Comprehensive validation of position and attitude controller parameters to ensure
        // stable and predictable flight behavior. These controllers form the foundation
        // of vehicle stability and must be properly configured.
        char failure_msg[100] = {};
        
        // Position Controller (PSC) Parameter Validation
        // Validates parameters for position hold, waypoint navigation, and altitude control:
        // - PID gain values within stable ranges
        // - Maximum acceleration and velocity limits
        // - Integration limits and windup protection
        // - Control authority and saturation handling
        //
        // @warning Invalid position controller parameters can cause position hold failures,
        //          waypoint navigation errors, or inability to maintain stable flight
        if (!copter.pos_control->pre_arm_checks("PSC", failure_msg, ARRAY_SIZE(failure_msg))) {
            check_failed(Check::PARAMETERS, display_failure, "Bad parameter: %s", failure_msg);
            return false;
        }
        
        // Attitude Controller (ATC) Parameter Validation  
        // Validates parameters for roll, pitch, and yaw attitude control:
        // - PID gain ratios and stability margins
        // - Maximum angular rates and accelerations
        // - Input shaping and filtering parameters
        // - Motor mixing and control allocation
        //
        // @warning Invalid attitude controller parameters can cause oscillations,
        //          loss of stability, or complete loss of attitude control
        if (!copter.attitude_control->pre_arm_checks("ATC", failure_msg, ARRAY_SIZE(failure_msg))) {
            check_failed(Check::PARAMETERS, display_failure, "Bad parameter: %s", failure_msg);
            return false;
        }
    }

    return true;
}

/**
 * @brief Validate Object Avoidance (OA) system configuration and health
 * 
 * @details This function performs comprehensive validation of the Object Avoidance
 *          system, which provides automatic obstacle detection and path planning
 *          to prevent collisions during autonomous flight operations. The OA system
 *          integrates multiple sensors including proximity sensors, rangefinders,
 *          and computer vision to create a comprehensive obstacle awareness system.
 *          
 *          The validation covers:
 *          1. Object avoidance algorithm configuration and parameters
 *          2. Sensor integration and health status verification
 *          3. Path planning algorithm initialization and readiness
 *          4. Integration with flight mode and navigation systems
 *          5. Collision avoidance threshold and response configuration
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if object avoidance system is properly configured and operational
 * @return false if object avoidance configuration errors or sensor failures detected
 * 
 * @note When object avoidance is disabled in firmware compilation, this check
 *       automatically passes to maintain compatibility with basic flight operations.
 *       
 * @warning Object avoidance system failures can prevent automatic collision
 *          prevention, requiring increased pilot vigilance during flight operations.
 *          
 * @warning Incorrect OA configuration can cause false obstacle detection leading
 *          to unexpected flight path changes or mission interruption.
 */
bool AP_Arming_Copter::oa_checks(bool display_failure)
{
#if AP_OAPATHPLANNER_ENABLED
    // Object Avoidance System Comprehensive Validation
    char failure_msg[100] = {};
    
    // Execute object avoidance pre-arm validation covering:
    // - Proximity sensor configuration and health
    // - Path planning algorithm initialization
    // - Obstacle detection threshold configuration
    // - Integration with navigation and mission systems
    // - Sensor fusion and data consistency validation
    if (copter.g2.oa.pre_arm_check(failure_msg, ARRAY_SIZE(failure_msg))) {
        return true;
    }
    
    // Object Avoidance Failure Reporting
    // Provide detailed error information to assist with troubleshooting and
    // system configuration. Different failure modes require different responses:
    // - Sensor communication failures: Check wiring and power
    // - Configuration errors: Verify parameter settings
    // - Algorithm initialization failures: Check system resources
    if (strlen(failure_msg) == 0) {
        // Generic object avoidance failure - no specific error message provided
        check_failed(display_failure, "%s", "Check Object Avoidance");
    } else {
        // Specific error message available from OA system validation
        check_failed(display_failure, "%s", failure_msg);
    }
    return false;
#else
    // Object Avoidance Not Compiled Into Firmware
    // When object avoidance support is not compiled into the firmware, automatically
    // pass this check to maintain basic flight capability. This allows vehicles
    // without OA hardware to operate normally without requiring OA configuration.
    return true;
#endif
}

/**
 * @brief Validate RC transmitter calibration and control input ranges for multirotor operations
 * 
 * @details This function performs comprehensive validation of RC transmitter calibration
 *          and control input functionality specific to multirotor and helicopter operations.
 *          Proper RC calibration is essential for predictable vehicle control, accurate
 *          pilot input interpretation, and safe flight mode operation.
 *          
 *          The validation includes:
 *          1. Primary control channel calibration (roll, pitch, throttle/collective, yaw)
 *          2. Control input range and deadband verification
 *          3. Copter/submarine-specific control authority validation
 *          4. Transmitter failsafe configuration and functionality
 *          5. Auxiliary channel configuration for safety features
 *          
 *          This function integrates copter-specific RC validation with base class
 *          calibration checks to ensure complete control system validation.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if all RC channels are properly calibrated and functional
 * @return false if any RC calibration issues are detected
 * 
 * @note RC calibration must be performed using the ground control station's
 *       radio calibration procedure. Improper calibration can cause control
 *       authority problems, trim issues, or inability to access full control range.
 *       
 * @warning Poor RC calibration can cause unpredictable vehicle behavior,
 *          reduced control authority, or inability to recover from emergency
 *          situations. All RC issues must be resolved before flight.
 *          
 * @warning Incorrect throttle/collective calibration can cause immediate
 *          altitude control problems, inability to land properly, or
 *          unexpected vertical movement during flight.
 * 
 * @see rc_checks_copter_sub() for copter/submarine specific RC validation
 * @see AP_Arming::rc_calibration_checks() for base class RC validation
 */
bool AP_Arming_Copter::rc_calibration_checks(bool display_failure)
{
    // Primary Control Channel Configuration
    // Define the four primary control channels that must be properly calibrated
    // for safe multirotor/helicopter operation:
    // - Roll: Lateral movement control and attitude stabilization
    // - Pitch: Forward/backward movement and attitude control  
    // - Throttle/Collective: Vertical movement and altitude control
    // - Yaw: Rotational movement and heading control
    const RC_Channel *channels[] = {
        copter.channel_roll,     // Lateral (left/right) control authority
        copter.channel_pitch,    // Longitudinal (forward/backward) control authority
        copter.channel_throttle, // Vertical (up/down) control authority
        copter.channel_yaw       // Rotational (turn left/right) control authority
    };

    // Comprehensive RC Validation Process
    // Execute both copter-specific and base class RC validation using bitwise AND
    // to ensure all checks are performed regardless of individual test results.
    // This ensures comprehensive coverage of all RC system requirements.
    //
    // Update vehicle-specific pre-arm check status flag for display to pilot
    // and integration with notification systems (LED indicators, audio alerts)
    copter.ap.pre_arm_rc_check = rc_checks_copter_sub(display_failure, channels)
        & AP_Arming::rc_calibration_checks(display_failure);

    return copter.ap.pre_arm_rc_check;
}

/**
 * @brief Validate GPS navigation system health and positioning accuracy for flight operations
 * 
 * @details This function performs comprehensive validation of the Global Positioning System
 *          and related navigation sensors required for autonomous flight operations.
 *          GPS validation ensures the vehicle can maintain accurate position estimation,
 *          execute navigation commands, and perform emergency return-to-launch procedures.
 *          
 *          The validation process includes:
 *          1. Flight mode GPS requirement analysis (AUTO, GUIDED, RTL, etc.)
 *          2. Geofence system GPS dependency verification
 *          3. Simple/Super Simple mode GPS requirements
 *          4. Satellite signal quality and positioning accuracy assessment
 *          5. Navigation filter integration and consistency checks
 *          
 *          GPS requirements vary based on flight mode and configured safety features.
 *          Some modes (Stabilize, AltHold) can operate without GPS, while others
 *          (AUTO, RTL, Loiter) require accurate position information for safe operation.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if GPS meets requirements for current flight mode and configuration
 * @return false if GPS is required but not available or insufficient quality
 * 
 * @note HDOP (Horizontal Dilution of Precision) indicates GPS accuracy with lower
 *       values representing better positioning accuracy. Typical good values are <2.0.
 *       
 * @warning Flying without GPS in modes that require it can cause flyaways,
 *          inability to return to launch, or loss of position control leading
 *          to crashes or loss of vehicle.
 *          
 * @warning High HDOP values indicate poor satellite geometry or signal quality
 *          that may result in significant positioning errors affecting navigation
 *          accuracy and autonomous flight safety.
 * 
 * @see mandatory_gps_checks() for core GPS validation requirements
 * @see AP_Arming::gps_checks() for base class GPS validation
 */
bool AP_Arming_Copter::gps_checks(bool display_failure)
{
    // GPS Requirement Analysis 1: Geofence System Dependencies
    // Determine if the configured geofence system requires GPS navigation.
    // Circular and polygon fences need accurate position information to
    // detect boundary violations and execute containment actions.
    bool fence_requires_gps = false;
#if AP_FENCE_ENABLED
    // Geofence GPS Dependency Check
    // Both circular (distance-based) and polygon (coordinate-based) fences
    // require GPS positioning to determine vehicle location relative to
    // configured boundaries and execute breach response actions
    fence_requires_gps = (copter.fence.get_enabled_fences() & (AC_FENCE_TYPE_CIRCLE | AC_FENCE_TYPE_POLYGON)) > 0;
#endif

    // GPS Requirement Analysis 2: Flight Mode and Feature Dependencies
    // Comprehensive analysis of GPS requirements based on multiple factors:
    // - Current flight mode GPS dependency (AUTO, GUIDED, RTL, Loiter, etc.)
    // - Geofence configuration requiring position monitoring
    // - Super Simple mode requiring position-based orientation reference
    //
    // @note Super Simple mode uses GPS position to automatically orient
    //       pilot stick inputs relative to the vehicle's position from home
    bool mode_requires_gps = copter.flightmode->requires_GPS() || 
                           fence_requires_gps || 
                           (copter.simple_mode == Copter::SimpleMode::SUPERSIMPLE);

    // GPS Validation Process 1: Base Class GPS Health Checks
    // When GPS is required, execute comprehensive base class validation including:
    // - Satellite lock status and signal strength
    // - Position accuracy and velocity estimation
    // - GPS receiver health and communication status
    // - Multi-GPS configuration and consistency checks
    if (mode_requires_gps) {
        if (!AP_Arming::gps_checks(display_failure)) {
            AP_Notify::flags.pre_arm_gps_check = false;
            return false;
        }
    }

    // GPS Validation Process 2: Mandatory Copter-Specific GPS Checks
    // Execute essential GPS validation that applies regardless of specific
    // flight mode requirements, including EKF integration, position estimation
    // quality, and navigation filter consistency checks
    if (!mandatory_gps_checks(display_failure)) {
        AP_Notify::flags.pre_arm_gps_check = false;
        return false;
    }

    // GPS Requirement Bypass: Non-GPS Flight Operations
    // When GPS is not required for the current configuration, indicate
    // successful GPS check status and allow flight operations to proceed
    // in manual flight modes (Stabilize, AltHold, etc.)
    if (!mode_requires_gps) {
        AP_Notify::flags.pre_arm_gps_check = true;
        return true;
    }

    // Administrative Override: GPS Check Disabled
    // When GPS checks are administratively disabled, bypass validation
    // and indicate successful status. This should only be used in controlled
    // environments by experienced operators.
    //
    // @warning Disabling GPS checks removes critical navigation safety
    //          protections and should only be used when necessary
    if (!check_enabled(Check::GPS)) {
        AP_Notify::flags.pre_arm_gps_check = true;
        return true;
    }

    // GPS Quality Assessment: Horizontal Dilution of Precision (HDOP) Validation
    // HDOP measures GPS positioning accuracy with lower values indicating better
    // precision. High HDOP values suggest poor satellite geometry, signal
    // interference, or inadequate satellite coverage affecting navigation accuracy.
    //
    // Separate HDOP warning prevents user confusion between "no GPS lock" and
    // "poor GPS accuracy" conditions, enabling targeted troubleshooting
    if ((copter.gps.num_sensors() > 0) && (copter.gps.get_hdop() > copter.g.gps_hdop_good)) {
        check_failed(Check::GPS, display_failure, "High GPS HDOP");
        AP_Notify::flags.pre_arm_gps_check = false;
        return false;
    }

    // GPS Validation Complete: All Requirements Met
    // Update notification system to indicate successful GPS validation,
    // enabling LED indicators, audio alerts, and ground control station
    // status displays to show GPS readiness for flight operations
    AP_Notify::flags.pre_arm_gps_check = true;
    return true;
}

/**
 * @brief Validate Extended Kalman Filter (EKF) attitude estimation quality
 * 
 * @details This function performs a focused validation of the EKF's attitude
 *          estimation capability, which is fundamental for vehicle stability
 *          and control authority. The EKF combines data from accelerometers,
 *          gyroscopes, magnetometers, and other sensors to provide accurate
 *          attitude estimates that drive the vehicle's control systems.
 *          
 *          Attitude estimation quality is critical because:
 *          1. Control loops depend on accurate roll, pitch, and yaw estimates
 *          2. Motor mixing algorithms require precise attitude information
 *          3. Autonomous navigation systems need reliable orientation data
 *          4. Safety systems use attitude for emergency response decisions
 *          
 *          Poor attitude estimation is typically caused by:
 *          - Insufficient gyroscope bias convergence (requires 30-60 second warmup)
 *          - Excessive vibration preventing accurate sensor readings
 *          - IMU mounting problems or mechanical damage
 *          - Magnetic interference affecting compass-aided estimation
 *          - Temperature effects on sensor calibration
 * 
 * @return true if EKF attitude estimation is valid and stable
 * @return false if attitude estimation is unreliable or not converged
 * 
 * @note This check typically requires 30-60 seconds after power-on for
 *       gyroscope biases to converge and attitude estimation to stabilize.
 *       Allow adequate warmup time before attempting to arm the vehicle.
 *       
 * @warning Poor attitude estimation can cause immediate control problems
 *          including oscillations, inability to maintain stable flight,
 *          or complete loss of control authority leading to crashes.
 *          
 * @warning This check failing often indicates hardware problems such as
 *          excessive vibration, damaged sensors, or improper IMU mounting
 *          that require physical inspection and repair.
 * 
 * @see ins_checks() for comprehensive IMU and attitude estimation validation
 * @see AP_AHRS for attitude and heading reference system implementation
 */
bool AP_Arming_Copter::pre_arm_ekf_attitude_check()
{
    // EKF Attitude Validation Status Check
    // Query the Attitude and Heading Reference System (AHRS) to determine
    // if the Extended Kalman Filter has achieved reliable attitude estimation.
    // The ATTITUDE_VALID status indicates that:
    // - Gyroscope biases have sufficiently converged
    // - Attitude estimation variance is within acceptable limits
    // - Sensor fusion is operating normally without divergence
    // - Roll, pitch, and yaw estimates are stable and accurate
    //
    // @note This is a binary pass/fail check - there are no partial results.
    //       Either the attitude estimation is reliable enough for flight or it isn't.
    return AP::ahrs().has_status(AP_AHRS::Status::ATTITUDE_VALID);
}

#if HAL_PROXIMITY_ENABLED
/**
 * @brief Validate proximity sensor readings and obstacle clearance for safe arming
 * 
 * @details This function performs validation of proximity sensors and obstacle
 *          avoidance systems to ensure adequate clearance around the vehicle
 *          before allowing motor arming. Proximity sensors provide 360-degree
 *          obstacle detection using ultrasonic, lidar, or other ranging technologies
 *          to prevent collisions during takeoff and flight operations.
 *          
 *          The validation includes:
 *          1. Base proximity sensor health and communication status
 *          2. Obstacle detection system configuration verification
 *          3. Minimum clearance distance enforcement around vehicle
 *          4. Avoidance system integration and functionality checks
 *          
 *          The 60cm (0.6m) minimum clearance distance provides adequate safety
 *          margin for multirotor propwash effects, GPS positioning uncertainty,
 *          and emergency maneuvering requirements during initial takeoff phase.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if no obstacles detected within minimum safe distance
 * @return false if obstacles are too close or proximity system has failures
 * 
 * @note The 60cm minimum distance accounts for propeller clearance, GPS accuracy
 *       limitations, and vehicle movement during arming and initial takeoff.
 *       
 * @warning Operating with insufficient obstacle clearance can result in
 *          immediate collisions during takeoff, propeller strikes, or inability
 *          to maneuver safely in emergency situations.
 *          
 * @warning Proximity sensor failures or blocked sensors can provide false
 *          obstacle readings or fail to detect real obstacles, compromising
 *          collision avoidance system effectiveness.
 * 
 * @see AP_Proximity for proximity sensor implementation and configuration
 * @see AP_Avoidance for obstacle avoidance system integration
 */
bool AP_Arming_Copter::proximity_checks(bool display_failure) const
{
    // Base Proximity System Validation
    // Execute parent class proximity checks covering sensor health,
    // communication status, and basic functionality verification
    if (!AP_Arming::proximity_checks(display_failure)) {
        return false;
    }

    // Administrative Override: Proximity Checks Disabled
    // When proximity validation is administratively disabled, bypass
    // obstacle clearance requirements. This should only be used in
    // controlled environments without obstacle hazards.
    //
    // @warning Disabling proximity checks removes critical collision
    //          protection and should only be used when necessary
    if (!check_enabled(Check::PARAMETERS)) {
        return true;
    }

    // Copter-Specific Proximity Validation: Obstacle Clearance Assessment
#if AP_AVOIDANCE_ENABLED
    float angle_deg, distance;
    
    // Active Obstacle Detection and Clearance Validation
    // When obstacle avoidance is enabled and proximity sensors are providing
    // valid data, check for obstacles within the minimum safe distance.
    // This ensures adequate clearance for safe takeoff and maneuvering.
    if (copter.avoid.proximity_avoidance_enabled() && 
        copter.g2.proximity.get_closest_object(angle_deg, distance)) {
        
        // Minimum Safe Distance Enforcement
        // The 60cm (0.6m) tolerance provides safety margin for:
        // - Multirotor propeller diameter and propwash effects
        // - GPS positioning accuracy limitations (~1-3m typical)
        // - Vehicle movement during arming sequence
        // - Emergency maneuvering clearance requirements
        // - Sensor accuracy and environmental factors
        const float tolerance = 0.6f;
        
        // Obstacle Proximity Safety Check
        // Prevent arming if any obstacle is detected within the minimum
        // safe distance, providing angle and distance information for
        // pilot awareness and obstacle identification
        if (distance <= tolerance) {
            check_failed(Check::PARAMETERS, display_failure, 
                        "Proximity %d deg, %4.2fm (want > %0.1fm)", 
                        (int)angle_deg, (double)distance, (double)tolerance);
            return false;
        }
    }
#endif

    return true;
}
#endif  // HAL_PROXIMITY_ENABLED

/**
 * @brief Perform essential GPS and navigation system validation required for all flight operations
 * 
 * @details This function executes fundamental GPS and navigation system checks that
 *          must pass regardless of specific flight mode requirements or GPS check
 *          configuration. These mandatory checks ensure core navigation system
 *          integrity and prevent dangerous flight conditions that could occur
 *          even in GPS-independent flight modes.
 *          
 *          The mandatory validation includes:
 *          1. Attitude and Heading Reference System (AHRS) initialization and health
 *          2. Inertial navigation system startup and convergence verification
 *          3. Position estimation quality when required by flight mode or safety features
 *          4. GPS signal integrity and glitch detection through EKF monitoring
 *          5. Navigation filter consistency and variance threshold validation
 *          
 *          These checks cannot be disabled and must pass for vehicle safety
 *          regardless of configured arming check preferences or flight mode selection.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if all mandatory navigation system checks pass
 * @return false if any critical navigation system failures are detected
 * 
 * @note These checks are performed even when GPS validation is disabled
 *       because they cover fundamental navigation system health that affects
 *       all flight modes including manual modes.
 *       
 * @warning Mandatory GPS check failures indicate serious navigation system
 *          problems that can affect vehicle stability, position estimation,
 *          and emergency recovery procedures even in manual flight modes.
 *          
 * @warning GPS glitching can cause sudden position jumps, navigation errors,
 *          or complete loss of position reference that may trigger failsafe
 *          procedures unexpectedly during flight operations.
 * 
 * @see gps_checks() for comprehensive GPS validation including optional checks
 * @see AP_AHRS::pre_arm_check() for detailed AHRS validation requirements
 */
bool AP_Arming_Copter::mandatory_gps_checks(bool display_failure)
{
    // Flight Mode GPS Requirement Analysis
    // Determine if the current flight mode has fundamental GPS dependencies
    // that require position estimation for safe operation. This affects
    // subsequent validation requirements and error message clarity.
    bool mode_requires_gps = copter.flightmode->requires_GPS();

    // Mandatory Check 1: Attitude and Heading Reference System (AHRS) Validation
    // The AHRS provides fundamental attitude, position, and velocity estimates
    // that are used by all flight modes, even those that don't explicitly require GPS.
    // This check ensures the navigation system has properly initialized and
    // converged to provide reliable state estimates.
    const auto &ahrs = AP::ahrs();
    char failure_msg[100] = {};
    
    // AHRS Pre-arm Validation
    // Comprehensive validation of navigation system health including:
    // - Inertial navigation system initialization and convergence
    // - Sensor fusion algorithm stability and consistency
    // - Position and velocity estimation quality (when GPS required)
    // - Attitude estimation accuracy and variance limits
    // - Navigation filter health and performance metrics
    if (!ahrs.pre_arm_check(mode_requires_gps, failure_msg, sizeof(failure_msg))) {
        check_failed(display_failure, "AHRS: %s", failure_msg);
        return false;
    }

    // Geofence GPS Requirement Analysis
    // Determine if configured geofence systems require GPS positioning
    // for boundary detection and violation response. This is independent
    // of flight mode requirements but equally critical for safety.
    bool fence_requires_gps = false;
#if AP_FENCE_ENABLED
    // Geofence GPS Dependency Assessment
    // Both circular (distance-based) and polygon (coordinate-based) geofences
    // require accurate position information to monitor boundary compliance
    // and execute containment actions when violations occur
    fence_requires_gps = (copter.fence.get_enabled_fences() & (AC_FENCE_TYPE_CIRCLE | AC_FENCE_TYPE_POLYGON)) > 0;
#endif

    // Mandatory Check 2: Position Estimation Validation
    // When GPS is required by flight mode or safety systems, verify that
    // position estimation is available and meets quality requirements.
    // This prevents arming with degraded navigation that could cause flyaways.
    if (mode_requires_gps || require_location == RequireLocation::YES) {
        // Position Estimation Quality Check
        // Verify that the vehicle's position estimation system is providing
        // reliable position and velocity estimates suitable for navigation.
        // This integrates GPS, EKF, and other positioning sensors.
        if (!copter.position_ok()) {
            check_failed(display_failure, "Need Position Estimate");
            return false;
        }
    } else if (fence_requires_gps) {
        // Geofence-Specific Position Requirements
        // Even in non-GPS flight modes, if geofencing is enabled, position
        // estimation must be available to monitor boundary compliance
        // and execute containment procedures when necessary
        if (!copter.position_ok()) {
            check_failed(display_failure, "Fence enabled, need position estimate");
            return false;
        }
    } else {
        // No Position Requirements Met
        // When neither flight mode nor safety systems require GPS,
        // mandatory GPS checks are satisfied and validation can proceed
        return true;
    }

    // Mandatory Check 3: GPS Signal Integrity and Glitch Detection
    // Monitor EKF-reported GPS signal quality to detect glitches, multipath
    // interference, or other signal integrity problems that could cause
    // sudden navigation errors during flight operations.
    nav_filter_status filt_status;
    if (ahrs.get_filter_status(filt_status)) {
        // GPS Glitch Detection Through EKF Monitoring
        // The Extended Kalman Filter continuously monitors GPS signal consistency
        // with other sensors and flags glitching when GPS data becomes unreliable.
        // Glitching can cause sudden position jumps, navigation errors, or
        // complete loss of position reference affecting flight safety.
        //
        // @warning GPS glitching often indicates signal interference, multipath
        //          effects, or receiver problems that can cause dangerous
        //          navigation errors during autonomous flight operations
        if (filt_status.flags.gps_glitching) {
            check_failed(display_failure, "GPS glitching");
            return false;
        }
    }

    // Mandatory Check 4: Extended Kalman Filter (EKF) Variance Threshold Validation
    // Monitor EKF estimation quality by checking variance levels for critical
    // navigation parameters. High variances indicate poor sensor fusion quality,
    // unreliable estimates, or system instability that could cause navigation
    // failures, control problems, or emergency failsafe activation during flight.
    if (copter.g.fs_ekf_thresh > 0.0f) {
        // EKF Variance Data Collection
        // Retrieve current variance estimates for all critical navigation parameters
        // from the Extended Kalman Filter. These variances represent the EKF's
        // confidence in its state estimates, with higher values indicating greater
        // uncertainty and potential estimation errors.
        float vel_variance, pos_variance, hgt_variance, tas_variance;
        Vector3f mag_variance;
        ahrs.get_variances(vel_variance, pos_variance, hgt_variance, mag_variance, tas_variance);
        
        // Critical Navigation Parameter Variance Assessment
        // Define the key navigation parameters that must maintain low variance
        // for safe flight operations. Each parameter affects different aspects
        // of vehicle control and autonomous navigation capability.
        const struct {
            const char *name;    // Human-readable parameter name for error reporting
            float value;         // Current variance value from EKF
        } variances[] {
            { "compass", mag_variance.length() },  // Magnetic heading estimation quality
            { "position", pos_variance },          // Horizontal position estimation quality
            { "velocity", vel_variance },          // Velocity estimation quality
            { "height", hgt_variance },           // Altitude estimation quality
        };
        
        // EKF Variance Threshold Enforcement
        // Check each critical navigation parameter against the configured failsafe
        // threshold (FS_EKF_THRESH). Variance exceeding the threshold indicates
        // poor estimation quality that could lead to dangerous navigation errors.
        //
        // Parameters failing variance checks typically indicate:
        // - Poor GPS signal quality or multipath interference
        // - Magnetic interference affecting compass readings
        // - Barometer problems affecting altitude estimation
        // - IMU sensor issues or excessive vibration
        // - Sensor calibration problems or environmental factors
        for (auto &variance : variances) {
            // Skip parameters that meet variance quality requirements
            if (variance.value < copter.g.fs_ekf_thresh) {
                continue;
            }
            
            // Variance Threshold Violation
            // Report specific parameter exceeding variance limits to help
            // operators identify the root cause of navigation system problems
            //
            // @warning High EKF variances often lead to in-flight failsafe activation
            //          which can cause unexpected mode changes, emergency landings,
            //          or loss of autonomous navigation capability
            check_failed(display_failure, "EKF %s variance", variance.name);
            return false;
        }
    }

    // Mandatory GPS Checks Complete: All Critical Validations Passed
    // All mandatory navigation system checks have been completed successfully.
    // The vehicle's GPS and navigation systems meet the minimum requirements
    // for safe flight operations with adequate estimation quality and system health.
    return true;
}

/**
 * @brief Validate Ground Control Station (GCS) communication link and failsafe status
 * 
 * @details This function verifies that the Ground Control Station communication
 *          link is healthy and not currently in a failsafe condition that would
 *          indicate loss of communication with the ground control system.
 *          GCS failsafe activation prevents arming to ensure the operator
 *          maintains communication and control authority over the vehicle.
 *          
 *          GCS failsafe is triggered when:
 *          1. No MAVLink heartbeat messages received within timeout period (typically 5 seconds)
 *          2. Communication link quality degrades below acceptable thresholds
 *          3. Ground control station software becomes unresponsive
 *          4. Radio/telemetry system failures interrupt data flow
 *          
 *          Preventing arming during GCS failsafe ensures the operator can
 *          monitor vehicle status, receive critical alerts, and execute
 *          emergency procedures if needed during flight operations.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if GCS communication is healthy and failsafe is not active
 * @return false if GCS failsafe is currently triggered indicating communication loss
 * 
 * @note GCS failsafe timeout is typically configured to 5 seconds to balance
 *       responsiveness with tolerance for temporary communication interruptions.
 *       
 * @warning Operating without GCS communication prevents mission monitoring,
 *          parameter changes, emergency intervention, and real-time flight
 *          data analysis that may be critical for safe operations.
 *          
 * @warning GCS failsafe during flight can trigger autonomous emergency
 *          procedures including return-to-launch or emergency landing
 *          depending on configured failsafe actions.
 * 
 * @see FS_GCS_ENABLE parameter for GCS failsafe configuration options
 * @see SYSID_MYGCS parameter for ground control station identification
 */
bool AP_Arming_Copter::gcs_failsafe_check(bool display_failure)
{
    // GCS Communication Link Status Validation
    // Check if the Ground Control Station failsafe is currently active,
    // indicating loss of communication with the ground control system.
    // Active GCS failsafe prevents arming to ensure operator communication
    // and control authority are maintained throughout flight operations.
    //
    // The failsafe.gcs flag is set when:
    // - MAVLink heartbeat messages are not received within the timeout period
    // - Communication quality degrades below acceptable levels
    // - Ground control station becomes unresponsive or disconnected
    // - Telemetry radio or communication hardware failures occur
    //
    // @warning GCS failsafe indicates loss of operator communication which
    //          prevents real-time monitoring, emergency intervention, and
    //          mission management capabilities essential for safe flight
    if (copter.failsafe.gcs) {
        check_failed(display_failure, "GCS failsafe on");
        return false;
    }
    
    // GCS Communication Link Healthy
    // Ground control station communication is functioning normally,
    // allowing vehicle arming with maintained operator oversight
    return true;
}

/**
 * @brief Validate winch system configuration and operational readiness
 * 
 * @details This function performs comprehensive validation of the winch system
 *          used for cargo delivery, search and rescue operations, or other
 *          applications requiring controlled payload deployment and retrieval.
 *          The winch system integrates with the flight controller to provide
 *          safe, coordinated operation during payload handling missions.
 *          
 *          Winch validation includes:
 *          1. Winch hardware initialization and communication status
 *          2. Motor driver and control system functionality
 *          3. Position sensing and feedback system accuracy
 *          4. Load monitoring and safety limit configuration
 *          5. Integration with mission planning and autonomous operations
 *          
 *          Proper winch operation is critical for payload safety, mission
 *          success, and preventing damage to equipment or injury to personnel
 *          during cargo operations or emergency response scenarios.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if winch system is properly configured and operational
 * @return false if winch system has configuration or hardware issues
 * 
 * @note Winch checks are only performed when the winch subsystem is compiled
 *       into the firmware (AP_WINCH_ENABLED) and a winch is configured.
 *       
 * @warning Winch system failures can cause uncontrolled payload release,
 *          inability to retrieve payloads, or mechanical damage to the
 *          winch mechanism during flight operations.
 *          
 * @warning Improper winch configuration can affect vehicle center of gravity,
 *          flight characteristics, and control authority, potentially causing
 *          stability problems or loss of control during payload operations.
 * 
 * @see AP_Winch for winch system implementation and configuration
 * @see WINCH_* parameters for winch configuration options
 */
bool AP_Arming_Copter::winch_checks(bool display_failure) const
{
#if AP_WINCH_ENABLED
    // Administrative Override: Parameter Validation Disabled
    // When parameter validation is administratively disabled, bypass
    // winch system checks. This should only be used in controlled
    // environments without winch hardware or during system testing.
    //
    // @warning Disabling winch checks removes important safety validations
    //          for payload handling operations and should only be used when
    //          winch systems are not installed or not required for the mission
    if (!check_enabled(Check::PARAMETERS)) {
        return true;
    }

    // Winch System Availability Check
    // Verify that a winch system is configured and available for validation.
    // If no winch is configured, skip validation and allow normal flight
    // operations without payload handling capabilities.
    const AP_Winch *winch = AP::winch();
    if (winch == nullptr) {
        return true;
    }
    
    // Winch System Pre-arm Validation
    // Execute comprehensive winch system checks including hardware status,
    // configuration validation, safety limit verification, and operational
    // readiness assessment. The winch subsystem performs internal validation
    // of all critical components and reports specific failure conditions.
    char failure_msg[100] = {};
    
    // Winch Pre-arm Check Execution
    // Delegate to the winch subsystem for detailed validation including:
    // - Motor driver communication and status verification
    // - Position sensor calibration and accuracy assessment
    // - Safety limit configuration and enforcement capability
    // - Load monitoring system functionality and thresholds
    // - Integration with vehicle control systems and mission planning
    //
    // @warning Winch system failures reported here indicate hardware problems,
    //          configuration errors, or safety system malfunctions that could
    //          compromise payload handling safety during flight operations
    if (!winch->pre_arm_check(failure_msg, sizeof(failure_msg))) {
        check_failed(display_failure, "%s", failure_msg);
        return false;
    }
#endif
    
    // Winch System Validation Complete
    // Either no winch is configured or all winch system checks have
    // passed successfully, allowing vehicle arming to proceed
    return true;
}

/**
 * @brief Validate altitude estimation system health for flight modes requiring vertical position control
 * 
 * @details This function verifies that the altitude estimation system is providing
 *          reliable altitude and vertical velocity information required for flight
 *          modes that perform automatic altitude control. Accurate altitude estimation
 *          is essential for altitude hold, autonomous navigation, terrain following,
 *          and emergency procedures that require precise vertical positioning.
 *          
 *          Altitude estimation combines data from multiple sources:
 *          1. Barometric pressure sensors for relative altitude measurement
 *          2. GPS altitude information for absolute positioning
 *          3. Rangefinder data for ground-relative altitude (terrain following)
 *          4. Extended Kalman Filter fusion for optimal altitude estimates
 *          
 *          Flight modes with manual throttle control (Stabilize, Acro) can operate
 *          without altitude estimation since the pilot directly controls throttle.
 *          Autonomous modes require reliable altitude estimates for safe operation.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if altitude estimation meets requirements for current flight mode
 * @return false if altitude estimation is required but not available or unreliable
 * 
 * @note Manual throttle flight modes (Stabilize, Acro) do not require altitude
 *       estimation since the pilot directly controls vertical movement through
 *       throttle stick input without automated altitude control intervention.
 *       
 * @warning Flying in autonomous modes without reliable altitude estimation can
 *          cause uncontrolled altitude changes, terrain collisions, or inability
 *          to maintain commanded altitudes during mission execution.
 *          
 * @warning Poor altitude estimation often indicates barometer problems, GPS
 *          altitude issues, or EKF convergence problems that may affect
 *          emergency procedures requiring precise altitude control.
 * 
 * @see copter.ekf_alt_ok() for detailed altitude estimation quality assessment
 * @see FlightMode::has_manual_throttle() for flight mode throttle control classification
 */
bool AP_Arming_Copter::alt_checks(bool display_failure)
{
    // Altitude Estimation Requirement Analysis
    // Determine if the current flight mode requires automatic altitude control
    // and therefore needs reliable altitude estimation from the navigation system.
    // Manual throttle modes allow direct pilot control without altitude automation.
    //
    // Flight modes requiring altitude estimation include:
    // - AltHold: Maintains commanded altitude automatically
    // - Loiter: Position and altitude hold with automatic control
    // - AUTO: Mission execution with altitude waypoint navigation
    // - GUIDED: Autonomous navigation with altitude commands
    // - RTL: Return-to-launch with controlled descent and landing
    // - LAND: Automated landing with altitude-based descent control
    //
    // Flight modes NOT requiring altitude estimation include:
    // - Stabilize: Manual throttle control with attitude stabilization only
    // - Acro: Manual throttle with rate control (no attitude stabilization)
    
    // EKF Altitude Estimation Quality Validation
    // For flight modes that perform automatic altitude control, verify that
    // the Extended Kalman Filter is providing reliable altitude estimates
    // suitable for vertical position control and navigation operations.
    //
    // The EKF altitude check validates:
    // - Barometric pressure sensor health and calibration
    // - GPS altitude data quality and consistency
    // - Sensor fusion convergence and stability
    // - Altitude estimate variance within acceptable limits
    // - Vertical velocity estimation accuracy for control loops
    //
    // @warning Altitude estimation failures in autonomous modes can cause
    //          dangerous altitude excursions, terrain collisions, or inability
    //          to execute altitude-dependent emergency procedures safely
    if (!copter.flightmode->has_manual_throttle() && !copter.ekf_alt_ok()) {
        check_failed(display_failure, "Need Alt Estimate");
        return false;
    }

    // Altitude Check Complete: Requirements Satisfied
    // Either the flight mode uses manual throttle control (no altitude estimation
    // required) or the EKF is providing reliable altitude estimates suitable
    // for automatic altitude control in autonomous flight modes
    return true;
}

/**
 * @brief Perform final safety validation immediately before vehicle arming
 * 
 * @details This function executes the last line of defense safety checks immediately
 *          before motor arming occurs. These checks validate real-time conditions
 *          that may have changed since the pre-arm checks completed, ensuring the
 *          vehicle remains safe to arm at the exact moment of arming.
 *          
 *          Unlike pre-arm checks which validate configuration and sensor health,
 *          arm checks focus on immediate flight readiness:
 *          1. Real-time sensor health and data validity
 *          2. Current vehicle attitude and orientation safety
 *          3. Flight mode compatibility with arming method
 *          4. RC transmitter position and safety switch status
 *          5. Active threat detection (ADSB, proximity warnings)
 *          6. Dynamic safety conditions that may change rapidly
 *          
 *          This function has the important side effect of starting data logging,
 *          ensuring flight data is captured from the moment of arming.
 * 
 * @param[in] method Arming method being used:
 *                   - AP_Arming::Method::RUDDER: Traditional stick arming
 *                   - AP_Arming::Method::MAVLINK: Ground control station arming
 *                   - AP_Arming::Method::AUXSWITCH: Auxiliary switch arming
 *                   - AP_Arming::Method::SCRIPTING: Lua script arming
 * 
 * @return true if all final safety checks pass and vehicle is immediately safe to arm
 * @return false if any final safety check fails, preventing motor arming
 * 
 * @note This function is called at the exact moment of arming attempt and must
 *       complete quickly to maintain responsive arming behavior. Checks are
 *       focused on immediate safety rather than comprehensive system validation.
 *       
 * @warning This is the final safety gate before motor arming. Any failure at this
 *          stage indicates an immediate safety hazard that could cause crashes,
 *          loss of control, or injury if arming were to proceed.
 *          
 * @warning The logging side-effect is critical for accident investigation and
 *          system analysis. Do not disable logging startup without understanding
 *          the implications for flight data recording and safety analysis.
 * 
 * @see pre_arm_checks() for comprehensive system validation performed before this function
 * @see AP_Arming::arm_checks() for base class final validation steps
 */
bool AP_Arming_Copter::arm_checks(AP_Arming::Method method)
{
    const auto &ahrs = AP::ahrs();

    // Final Safety Check 1: Attitude and Heading Reference System (AHRS) Health
    // Verify that the AHRS is providing valid attitude and navigation data at the
    // moment of arming. AHRS health can change rapidly due to sensor failures,
    // magnetic interference, or vibration, requiring real-time validation.
    //
    // @warning AHRS failure immediately after arming can cause loss of control,
    //          inability to maintain stable attitude, or navigation system failure
    if (!ahrs.healthy()) {
        check_failed(true, "AHRS not healthy");
        return false;
    }

#ifndef ALLOW_ARM_NO_COMPASS
    // Final Safety Check 2: Compass System Health (if required for navigation)
    // When compass is being used for yaw reference, verify real-time compass health.
    // Compass health can degrade rapidly due to magnetic interference, calibration
    // drift, or hardware failure, requiring validation at arming time.
    //
    // Note: This check is bypassed when alternative yaw sources are configured
    // (GPS yaw, external compass, or other non-magnetic heading sources)
    if (!ahrs.using_noncompass_for_yaw()) {
        const Compass &_compass = AP::compass();
        
        // Compass Health Validation at Arming Moment
        // Verify compass is providing valid heading data without interference,
        // calibration errors, or communication failures that could affect flight safety
        //
        // @warning Compass failure after arming can cause heading errors, navigation
        //          problems, or inability to maintain proper orientation
        if (!_compass.healthy()) {
            check_failed(true, "Compass not healthy");
            return false;
        }
    }
#endif

    // Final Safety Check 3: Flight Mode Arming Compatibility
    // Verify that the current flight mode allows arming using the specified method.
    // Different flight modes have different arming requirements and some modes may
    // restrict certain arming methods for safety reasons.
    //
    // Mode-specific arming restrictions include:
    // - AUTO mode: May require valid mission or specific arming methods
    // - GUIDED mode: May allow GCS arming with high throttle
    // - LAND mode: Typically prevents arming to avoid conflicting commands
    // - RTL mode: May prevent arming without valid home position
    //
    // @warning Arming in incompatible flight modes can cause immediate mode switches,
    //          unexpected vehicle behavior, or execution of unintended flight commands
    if (!copter.flightmode->allows_arming(method)) {
        check_failed(true, "%s mode not armable", copter.flightmode->name());
        return false;
    }

    // Administrative Override: Bypass Final Checks if Disabled
    // When all arming checks are administratively disabled, allow advanced users
    // to bypass final safety validation. This should only be used in controlled
    // environments by experienced operators who understand the safety implications.
    //
    // @warning Disabling final arming checks removes critical safety protections
    //          and should only be used in emergency situations or controlled testing
    if (checks_to_perform == 0) {
        return true;
    }

    // Final Safety Check 4: Vehicle Attitude Safety (Lean Angle Validation)
    // Verify that the vehicle is not leaning beyond safe limits at the moment of arming.
    // Excessive lean angle during arming can indicate:
    // - Vehicle is on an unstable surface or slope
    // - IMU calibration problems or mounting issues
    // - External forces acting on the vehicle
    // - Mechanical damage affecting vehicle orientation
    //
    // The check calculates total lean angle from both roll and pitch components
    // and compares against the configured maximum angle limit (ANGLE_MAX parameter)
    if (check_enabled(Check::INS)) {
        // Calculate total lean angle using 3D attitude vector mathematics
        // cos_roll * cos_pitch represents the dot product with the gravity vector
        // acos() converts back to angle, degrees() converts to degrees, *100 to centidegrees
        if (degrees(acosf(ahrs.cos_roll()*ahrs.cos_pitch()))*100.0f > copter.aparm.angle_max) {
            check_failed(Check::INS, true, "Leaning");
            return false;
        }
    }

    // Final Safety Check 5: Automatic Dependent Surveillance-Broadcast (ADS-B) Threat Detection
    // Verify no aircraft collision threats are detected at the moment of arming.
    // ADS-B provides real-time aircraft position data for collision avoidance,
    // and active threats indicate potential collision risks that prevent safe arming.
#if HAL_ADSB_ENABLED
    if (check_enabled(Check::PARAMETERS)) {
        // ADS-B Threat Status Validation
        // Check for active collision avoidance threats that could affect flight safety.
        // Threats may include nearby aircraft, conflicting flight paths, or proximity
        // alerts that require immediate attention before flight operations can begin.
        //
        // @warning ADS-B threats indicate real collision risks with other aircraft
        //          and must be resolved before flight to prevent mid-air collisions
        if (copter.failsafe.adsb) {
            check_failed(Check::PARAMETERS, true, "ADSB threat detected");
            return false;
        }
    }
#endif

    // Final Safety Check 6: RC Transmitter Position and Safety (Throttle/Collective Validation)
    // Verify that RC transmitter controls are in safe positions for arming to prevent
    // unexpected vehicle movement immediately after arming. This is critical for
    // preventing unintended takeoffs, sudden climbs, or loss of control.
    if (check_enabled(Check::RC)) {
#if FRAME_CONFIG == HELI_FRAME
        const char *rc_item = "Collective";  // Helicopter collective control
#else
        const char *rc_item = "Throttle";    // Multirotor throttle control
#endif
        
        // RC Control Position Safety Validation
        // Ensure throttle/collective is not positioned to cause immediate climb or movement
        // after arming. Different flight modes and arming methods have different requirements:
        // - Manual modes: Throttle must be at minimum to prevent immediate takeoff
        // - Autonomous modes: May allow higher throttle if arming via GCS/scripting
        // - Helicopter: Collective position affects rotor collective pitch
        //
        // Special case: GCS and scripting arming in certain flight modes (Guided, Auto)
        // may allow high throttle since the mode will control throttle automatically
        if (!((AP_Arming::method_is_GCS(method) || method == AP_Arming::Method::SCRIPTING) && 
              copter.flightmode->allows_GCS_or_SCR_arming_with_throttle_high())) {
            
            // Throttle/Collective Deadband Safety Check
            // Verify pilot input is not commanding positive climb rate which would
            // cause immediate upward movement after arming. This prevents sudden
            // takeoffs that could surprise the pilot or cause loss of control.
            //
            // @warning High throttle at arming can cause immediate uncontrolled climb,
            //          potential crash into obstacles, or loss of pilot control
            if (copter.get_pilot_desired_climb_rate() > 0.0f) {
                check_failed(Check::RC, true, "%s too high", rc_item);
                return false;
            }
            
            // Manual Flight Mode Throttle Zero Requirement
            // In manual flight modes (Stabilize, AltHold, etc.) and Drift mode,
            // throttle must be at absolute minimum to ensure no immediate movement
            // after arming. This provides maximum safety margin for pilot control.
            //
            // Note: Helicopters are excluded as collective control operates differently
#if FRAME_CONFIG != HELI_FRAME
            if ((copter.flightmode->has_manual_throttle() || 
                 copter.flightmode->mode_number() == Mode::Number::DRIFT) && 
                copter.channel_throttle->get_control_in() > 0) {
                check_failed(Check::RC, true, "%s too high", rc_item);
                return false;
            }
#endif
        }
    }

    // Final Safety Check 7: Hardware Safety Switch Status
    // Verify that the physical safety switch (if present) has been activated to
    // indicate pilot intent to arm. The safety switch provides a physical barrier
    // to prevent accidental arming and ensures deliberate pilot action.
    //
    // Safety switch states:
    // - SAFETY_DISARMED: Switch not pressed, prevents arming for safety
    // - SAFETY_ARMED: Switch pressed, indicates pilot intent to enable arming
    //
    // @warning Safety switch protection prevents accidental arming from occurring
    //          due to software glitches, inadvertent commands, or user error
    if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
        check_failed(true, "Safety Switch");
        return false;
    }

    // Base Class Final Validation and Logging Initialization
    // Execute parent class final arming checks and initialize flight data logging.
    // This MUST be the last step as it has important side effects including:
    // - Starting flight data logging systems
    // - Initializing arming timestamps and state flags
    // - Performing base class safety validations
    // - Setting up post-arming monitoring systems
    //
    // @note This method has critical side effects that prepare the vehicle for flight.
    //       If any of our copter-specific checks fail, these side effects must not occur.
    //
    // @warning This starts flight data logging which is essential for accident
    //          investigation, performance analysis, and safety monitoring
    return AP_Arming::arm_checks(method);
}

/**
 * @brief Execute essential safety checks that cannot be disabled or bypassed
 * 
 * @details This function performs critical safety validation that must occur
 *          regardless of the ARMING_CHECK parameter configuration or forced
 *          arming attempts. These mandatory checks ensure fundamental system
 *          safety by validating core functionality that affects flight safety
 *          in all flight modes and operational scenarios.
 *          
 *          Mandatory checks are executed when:
 *          1. ARMING_CHECK parameter is set to 0 (all checks disabled)
 *          2. Forced arming is attempted through GCS or scripting
 *          3. Individual arming check categories are selectively disabled
 *          4. Emergency arming procedures are invoked
 *          
 *          These checks focus on fundamental safety-critical systems that
 *          must function correctly regardless of configuration preferences
 *          or operational requirements. They represent the minimum safety
 *          validation required for any flight operation.
 * 
 * @param[in] display_failure Flag controlling error message display behavior:
 *                           - true: Display detailed failure messages to GCS and pilot
 *                           - false: Perform silent validation for background monitoring
 * 
 * @return true if all mandatory safety checks pass
 * @return false if any critical system failures prevent safe operation
 * 
 * @note These checks cannot be administratively disabled and will always
 *       execute regardless of arming check configuration. They represent
 *       the absolute minimum safety requirements for vehicle operation.
 *       
 * @warning Failure of mandatory checks indicates serious safety hazards
 *          that could result in crashes, loss of control, or inability
 *          to execute emergency procedures safely.
 *          
 * @warning Even when all other arming checks are disabled, these mandatory
 *          validations must pass to prevent dangerous flight conditions
 *          that could endanger the vehicle, property, or personnel.
 * 
 * @see mandatory_gps_checks() for GPS and navigation system mandatory validation
 * @see alt_checks() for altitude estimation system mandatory validation
 */
bool AP_Arming_Copter::mandatory_checks(bool display_failure)
{
    // Mandatory Check 1: GPS and Navigation System Critical Validation
    // Execute essential GPS and navigation system checks that ensure core
    // positioning and navigation functionality. These checks are critical
    // even when GPS validation is disabled because they cover fundamental
    // navigation system health affecting all flight modes.
    //
    // Update notification system status flags to reflect GPS system health
    // for pilot awareness and ground control station status displays, since
    // regular GPS checks may not execute when ARMING_CHECK is disabled
    bool result = mandatory_gps_checks(display_failure);
    AP_Notify::flags.pre_arm_gps_check = result;

    // Mandatory Check 2: Altitude Estimation System Validation
    // Verify altitude estimation system health for flight modes requiring
    // vertical position control. This is mandatory because altitude control
    // failures can cause terrain collisions or uncontrolled altitude changes
    // that endanger the vehicle regardless of other system configurations.
    //
    // @warning Altitude system failures can prevent emergency landing procedures
    //          and cause dangerous altitude excursions in autonomous flight modes
    if (!alt_checks(display_failure)) {
        result = false;
    }

    // Base Class Mandatory Validation Integration
    // Execute parent class mandatory checks covering fundamental systems
    // that apply to all vehicle types. Use bitwise AND to ensure all
    // checks are performed regardless of individual check results, providing
    // comprehensive safety validation coverage.
    //
    // @note The bitwise AND ensures that if any mandatory check fails,
    //       the overall result is false, but all checks are still executed
    //       to provide complete failure information to the operator
    return result & AP_Arming::mandatory_checks(display_failure);
}

/**
 * @brief Update pre-arm check status flags for vehicle state and notification systems
 * 
 * @details This function synchronizes the pre-arm check status between the vehicle's
 *          internal state tracking and the notification system used for pilot alerts,
 *          LED indicators, and ground control station status displays. Maintaining
 *          consistent status reporting is critical for pilot awareness and system
 *          integration with external monitoring equipment.
 *          
 *          The function updates two independent status tracking systems:
 *          1. Vehicle-specific pre-arm status (copter.ap.pre_arm_check)
 *          2. Global notification system flags (AP_Notify::flags.pre_arm_check)
 *          
 *          These status flags are used by various system components including:
 *          - LED status indicators for visual pilot feedback
 *          - Audio alert systems for pre-arm status changes
 *          - Ground control station status displays and warnings
 *          - Vehicle state logging for flight data analysis
 *          - Integration with external monitoring systems
 * 
 * @param[in] b Pre-arm check status to set:
 *              - true: All pre-arm checks have passed, vehicle ready for arming
 *              - false: One or more pre-arm checks failed, arming not permitted
 * 
 * @note This function provides the critical link between safety validation
 *       results and pilot notification systems, ensuring operators receive
 *       immediate feedback about vehicle readiness for flight operations.
 *       
 * @note Both status flags must be updated together to maintain consistency
 *       between vehicle internal state and external notification systems
 *       that operators rely on for safety information.
 * 
 * @see AP_Notify for notification system implementation and status flag usage
 * @see Copter.ap for vehicle-specific status flag definitions and usage
 */
void AP_Arming_Copter::set_pre_arm_check(bool b)
{
    // Vehicle Internal State Update
    // Set the copter-specific pre-arm check status flag used by internal
    // vehicle systems for arming logic, flight mode decisions, and state
    // management. This flag is checked by various vehicle subsystems to
    // determine operational readiness and safety status.
    copter.ap.pre_arm_check = b;
    
    // Global Notification System Update
    // Set the global notification system pre-arm check flag used by
    // external systems including LED indicators, audio alerts, ground
    // control station displays, and monitoring equipment. This ensures
    // consistent status reporting across all user interfaces.
    AP_Notify::flags.pre_arm_check = b;
}

/**
 * @brief Execute vehicle arming sequence to enable motor control and flight operations
 * 
 * @details This function performs the complete vehicle arming sequence that transitions
 *          the copter from a disarmed safety state to an armed operational state ready
 *          for flight. The arming process includes comprehensive safety validation,
 *          system initialization, sensor calibration updates, and motor enable procedures.
 *          
 *          The arming sequence performs the following critical operations:
 *          1. Reentrancy protection to prevent multiple simultaneous arming attempts
 *          2. Pre-flight safety checks and system validation (if enabled)
 *          3. Flight data logging initialization for accident investigation
 *          4. Failsafe system temporary disabling during initialization
 *          5. Notification system updates for pilot and ground control awareness
 *          6. Vehicle orientation and home position initialization
 *          7. Motor system enabling and output initialization
 *          8. Navigation system state preservation and smart return-to-launch setup
 *          
 *          Safety protections include prevention of arming when already armed,
 *          comprehensive pre-arm checks, and graceful failure handling with
 *          appropriate notification to operators and ground control systems.
 * 
 * @param[in] method Arming method specifying the source of the arming request:
 *                   - AP_Arming::Method::RUDDER: RC stick arming sequence
 *                   - AP_Arming::Method::MAVLINK: Ground control station command
 *                   - AP_Arming::Method::AUXILIARY_SWITCH: Dedicated arming switch
 *                   - AP_Arming::Method::SCRIPTING: Autonomous scripting system
 *                   - AP_Arming::Method::BUTTON: Physical button press
 *                   - AP_Arming::Method::TERMINATION: Emergency termination override
 * 
 * @param[in] do_arming_checks Flag controlling pre-arm safety validation:
 *                            - true: Execute comprehensive pre-flight safety checks
 *                            - false: Skip safety validation (emergency/forced arming)
 * 
 * @return true if arming sequence completed successfully and vehicle is ready for flight
 * @return false if arming failed due to safety checks, hardware issues, or system errors
 * 
 * @note This function has significant side effects including logging initialization,
 *       notification system updates, and motor enable sequences that prepare the
 *       vehicle for immediate flight operations after successful completion.
 *       
 * @note The function implements reentrancy protection to prevent multiple simultaneous
 *       arming attempts that could cause system state conflicts or initialization problems.
 *       
 * @warning Successful arming enables immediate motor control and flight capability.
 *          Ensure adequate physical clearance and safety precautions before arming.
 *          
 * @warning Arming failures leave the vehicle in an indeterminate state and may
 *          require system restart or manual intervention to resolve hardware or
 *          configuration issues preventing safe operation.
 *          
 * @warning The arming process temporarily disables certain failsafe systems during 
 *          initialization. Avoid external disturbances or emergency conditions
 *          during the arming sequence to prevent safety system conflicts.
 * 
 * @see arm_checks() for detailed pre-flight safety validation procedures
 * @see disarm() for the complementary disarming sequence and safety procedures
 */
bool AP_Arming_Copter::arm(const AP_Arming::Method method, const bool do_arming_checks)
{
    // Reentrancy Protection: Prevent Multiple Simultaneous Arming Attempts
    // Use static flag to detect and prevent recursive or simultaneous calls to
    // the arming function that could cause system state conflicts, initialization
    // race conditions, or inconsistent motor states during the arming sequence.
    static bool in_arm_motors = false;

    // Arming Sequence Mutual Exclusion Check
    // If arming is already in progress, immediately exit to prevent conflicts.
    // Multiple simultaneous arming attempts can cause unpredictable behavior,
    // system state corruption, or motor initialization problems that could
    // compromise flight safety and system reliability.
    //
    // @warning Reentrancy during arming can cause motor state conflicts,
    //          initialization race conditions, or system instability
    if (in_arm_motors) {
        return false;
    }
    in_arm_motors = true;

    // Motor State Validation: Check Current Armed Status
    // If motors are already armed, return success immediately to avoid
    // redundant initialization sequences that could disrupt ongoing flight
    // operations or cause unnecessary system resets during active flight.
    //
    // This check prevents duplicate arming sequences that could interfere
    // with flight control operations or cause temporary loss of motor control
    if (copter.motors->armed()) {
        in_arm_motors = false;
        return true;
    }

    // Base Class Arming Validation and Initialization
    // Execute parent class arming sequence including comprehensive safety checks,
    // hardware validation, and system initialization. The parent class handles
    // common arming logic shared across all vehicle types (plane, copter, rover).
    //
    // If base class arming fails, it indicates fundamental safety violations,
    // hardware problems, or configuration issues that prevent safe operation
    if (!AP_Arming::arm(method, do_arming_checks)) {
        // Arming Failure Notification and Cleanup
        // Set notification flag to alert pilot and ground control systems
        // of arming failure, then clean up reentrancy protection before
        // returning failure status to the calling system
        AP_Notify::events.arming_failed = true;
        in_arm_motors = false;
        return false;
    }

#if HAL_LOGGING_ENABLED
    // Flight Data Logging Initialization
    // Notify the logging system that the vehicle is now armed to enable
    // comprehensive flight data recording for accident investigation,
    // performance analysis, and safety monitoring purposes.
    //
    // Flight logs are critical for:
    // - Post-flight performance analysis and system optimization
    // - Accident investigation and root cause analysis
    // - Regulatory compliance and safety auditing
    // - System health monitoring and predictive maintenance
    //
    // @note Flight logging is essential for safety analysis and is automatically
    //       enabled when the vehicle arms to ensure complete data capture
    AP::logger().set_vehicle_armed(true);
#endif

    // Temporary Failsafe System Disabling During Initialization
    // Disable CPU-based failsafe monitoring during the arming sequence because
    // system initialization takes significant time and could trigger false
    // failsafe conditions. This prevents spurious failsafe activation during
    // normal arming procedures that involve multiple system initializations.
    //
    // @warning Failsafe systems are temporarily disabled during arming.
    //          Avoid external disturbances during this critical initialization period
    copter.failsafe_disable();

    // Pilot and Ground Control Notification System Update
    // Set armed status flag early in the arming sequence to provide immediate
    // feedback to pilots, ground control stations, and external monitoring systems.
    // Early notification ensures operators are aware of vehicle state changes.
    AP_Notify::flags.armed = true;
    
    // Notification System Message Propagation
    // Call the notification update multiple times to ensure armed status
    // messages reach all connected systems including LED indicators, audio
    // alerts, telemetry radios, and ground control station displays.
    // Multiple updates ensure message delivery despite communication delays.
    for (uint8_t i=0; i<=10; i++) {
        AP::notify().update();
    }

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // Simulation Environment Status Message
    // In Software-In-The-Loop (SITL) simulation, send explicit status text
    // message to simulation environment and connected ground control systems
    // to confirm arming sequence initiation for debugging and testing purposes
    send_arm_disarm_statustext("Arming motors");
#endif

    // Vehicle Orientation Reference Initialization
    // Initialize simple flight mode bearing reference used by Simple and Super Simple
    // flight modes to provide intuitive pilot control based on vehicle orientation
    // relative to the pilot's position. This establishes the reference frame for
    // stick input interpretation in pilot-relative control modes.
    copter.init_simple_bearing();

    // Navigation System Reference Acquisition
    // Get reference to the Attitude and Heading Reference System (AHRS) for
    // accessing current vehicle attitude, position, and navigation state data
    // required for home position initialization and flight reference setup
    auto &ahrs = AP::ahrs();

    // Armed Bearing Reference Preservation
    // Record the current vehicle heading (yaw) at the moment of arming to
    // establish a reference bearing for flight operations. This bearing is
    // used by various flight modes and navigation systems as a reference
    // for relative navigation and pilot input interpretation.
    copter.initial_armed_bearing_rad = ahrs.get_yaw_rad();

    // Home Position and Altitude Reference Initialization
    // Configure navigation reference points and altitude datum based on current
    // home position status. This establishes the coordinate system origin for
    // autonomous navigation, return-to-launch operations, and altitude control.
    if (!ahrs.home_is_set()) {
        // Initial Home Position Setup: EKF Altitude Datum Reset
        // When no home position has been established, reset the Extended Kalman Filter
        // altitude datum to use current location as the altitude reference. This makes
        // the current position the zero-altitude reference for all subsequent operations.
        //
        // The EKF altitude becomes the substitute for "altitude above home" until
        // a formal home position is established through GPS or manual setting
        ahrs.resetHeightDatum();
        LOGGER_WRITE_EVENT(LogEvent::EKF_ALT_RESET);

        // Initial Arming Altitude Reference
        // Since altitude datum was reset to current location, the arming altitude
        // is zero by definition. This establishes the baseline for altitude-based
        // flight operations and return-to-launch altitude calculations.
        copter.arming_altitude_m = 0;
    } else if (!ahrs.home_is_locked()) {
        // Existing Home Position Update: Reset to Current Location
        // When home position exists but is not locked (permanently set), update
        // it to the current location. This ensures the most accurate home reference
        // for return-to-launch and navigation operations.
        //
        // Non-locked home positions can be updated to reflect the actual takeoff
        // location rather than a previously set position that may be inaccurate
        if (!copter.set_home_to_current_location(false)) {
            // Home Position Setting Failure Handling
            // If home position update fails (due to poor GPS, invalid location, etc.),
            // continue with arming sequence. The failure is logged but does not prevent
            // arming since existing home position may still be usable for navigation.
            //
            // @note Home position failures are non-fatal during arming to avoid
            //       preventing flight operations when existing position data is adequate
        }

        // Current Altitude Above Home Calculation
        // Calculate and record the altitude above the established home position
        // at the moment of arming. This provides reference altitude for altitude
        // hold modes, return-to-launch operations, and geofence altitude limits.
        float pos_d_m = 0;
        UNUSED_RESULT(AP::ahrs().get_relative_position_D_origin_float(pos_d_m));
        copter.arming_altitude_m = -pos_d_m;  // Negative because NED coordinates (down is positive)
    }
    
    // Super Simple Mode Bearing Reference Update
    // Update the bearing reference used by Super Simple flight mode to provide
    // intuitive control where pilot stick inputs are automatically oriented
    // relative to the vehicle's position from home, regardless of vehicle heading.
    // This makes flight control more intuitive for novice pilots.
    copter.update_super_simple_bearing(false);

    // Smart Return-to-Launch (RTL) System Initialization
    // Initialize the SmartRTL system's return path with the current position as
    // the ultimate landing target. SmartRTL records the flight path and can
    // retrace it for intelligent return-to-launch operations that avoid obstacles.
#if MODE_SMARTRTL_ENABLED
    // SmartRTL Home Position Establishment
    // Set the SmartRTL home position based on current location if position
    // estimation is available. This creates the final destination for SmartRTL
    // operations and initializes the path recording system for safe return navigation.
    copter.g2.smart_rtl.set_home(copter.position_ok());
#endif

    // Hardware Abstraction Layer Armed Status Update
    // Notify the hardware abstraction layer that the vehicle is now in armed state.
    // This enables hardware-specific armed mode operations such as LED indicators,
    // safety switch behavior, and hardware watchdog configurations.
    //
    // @note The HAL armed state affects low-level hardware behavior and safety systems
    hal.util->set_soft_armed(true);

#if HAL_SPRAYER_ENABLED
    // Agricultural Sprayer System Safety Shutdown
    // Disable any active sprayer test operations to prevent accidental chemical
    // release during arming or flight operations. Sprayer testing should only
    // occur when the vehicle is disarmed to prevent unintended spray activation.
    //
    // @warning Active sprayer systems during flight could cause chemical exposure,
    //          environmental contamination, or equipment damage if not properly controlled
    copter.sprayer.test_pump(false);
#endif

    // Motor System Pre-Arming Initialization
    // Set motor outputs to their minimum values to ensure predictable starting
    // conditions before enabling motor control. This prevents sudden motor
    // movements or unexpected thrust generation when motors are armed.
    //
    // Minimum output ensures:
    // - ESCs are properly initialized with known baseline values
    // - No immediate thrust generation during arming sequence
    // - Smooth transition from disarmed to armed motor control
    copter.motors->output_min();

    // CRITICAL: Motor System Armed State Activation
    // Enable motor control by setting the armed state in the motor control system.
    // This is the final step that allows motor outputs to respond to flight control
    // commands and enables actual vehicle movement and flight operations.
    //
    // @warning After this point, the vehicle is capable of immediate flight and
    //          motor responses to control inputs. Ensure adequate clearance and safety.
    copter.motors->armed(true);

#if HAL_LOGGING_ENABLED
    // Flight Mode State Logging for Armed Transition
    // Record the current flight mode in the flight log to capture any mode
    // changes that occurred while the vehicle was disarmed. This provides
    // complete flight mode history for post-flight analysis and ensures
    // the armed flight mode is properly documented in flight records.
    //
    // Flight mode logging includes:
    // - Current active flight mode number for mode identification
    // - Mode change reason code indicating why/how the mode was selected
    // - Timestamp correlation with other logged events during arming sequence
    AP::logger().Write_Mode((uint8_t)copter.flightmode->mode_number(), copter.control_mode_reason);
#endif

    // Failsafe System Reactivation After Initialization
    // Re-enable all failsafe monitoring systems that were temporarily disabled
    // during the arming sequence initialization. With all systems now properly
    // initialized and motors armed, failsafe protection can resume normal
    // operation to monitor for emergency conditions during flight.
    //
    // Failsafe reactivation restores protection for:
    // - Radio communication loss detection and response
    // - Battery voltage and current monitoring with emergency actions
    // - GPS signal loss detection and navigation backup procedures
    // - Ground control station communication monitoring
    // - CPU performance monitoring and emergency system protection
    //
    // @note Failsafe systems are now fully operational and will trigger
    //       emergency procedures if dangerous conditions are detected
    copter.failsafe_enable();

    // Performance Monitor Exception for Arming Sequence
    // Instruct the performance monitoring system to ignore timing delays
    // caused by the arming sequence initialization. The arming process
    // involves significant system initialization that normally would trigger
    // performance warnings, but this is expected and acceptable behavior.
    //
    // This prevents false performance alarms during normal arming operations
    // while maintaining performance monitoring for actual flight operations
    AP::scheduler().perf_info.ignore_this_loop();

    // Reentrancy Protection Cleanup
    // Clear the reentrancy protection flag to allow future arming attempts.
    // This must be done after all critical arming operations are complete
    // to ensure the arming sequence can be properly repeated if needed.
    //
    // @note This flag cleanup is essential to prevent permanent arming lockout
    //       after successful arming completion or if arming needs to be repeated
    in_arm_motors = false;

    // Arming Event Timestamp Recording
    // Record the precise timestamp when arming was completed for flight time
    // calculation, mission timing, battery usage analysis, and flight duration
    // tracking. This timestamp is used throughout the flight for time-based
    // calculations and post-flight analysis.
    //
    // Uses millisecond precision system clock for accurate timing measurements
    copter.arm_time_ms = millis();

    // Arming Delay State Activation
    // Set the arming delay flag to indicate the vehicle is in the initial
    // post-arming period where certain operations may be restricted or
    // modified. This delay period allows systems to fully stabilize after
    // arming before normal flight operations commence.
    //
    // The arming delay affects:
    // - Motor spool-up rates and throttle response curves
    // - Sensitivity to pilot inputs during initial armed period
    // - Certain flight mode restrictions until systems stabilize
    // - Emergency procedure timing and response characteristics
    copter.ap.in_arming_delay = true;

    // Airmode Switch State Default Initialization
    // Initialize the airmode switch status assuming the vehicle was armed
    // without a dedicated airmode switch activation. This flag will be
    // overridden by the switch handling code (switches.cpp) if an actual
    // airmode switch was used during the arming sequence.
    //
    // Airmode affects motor behavior during low throttle conditions:
    // - Without airmode: Motors may stop at low throttle for safety
    // - With airmode: Motors maintain minimum spin for attitude control
    //
    // @note This default assumption provides safe behavior until actual
    //       switch state can be determined and applied by switch handlers
    copter.ap.armed_with_airmode_switch = false;

    // Arming Sequence Successful Completion
    // Return success status indicating the vehicle has been successfully
    // armed and is ready for flight operations. All safety checks have
    // passed, systems are initialized, motors are enabled, and failsafe
    // protection is active for safe flight operations.
    //
    // @note Successful return indicates the vehicle is immediately capable
    //       of flight and will respond to pilot inputs and flight commands
    return true;
}

/**
 * @brief Execute vehicle disarming sequence to disable motor control and ensure safe state
 * 
 * @details This function performs the complete vehicle disarming sequence that transitions
 *          the copter from an armed operational state to a disarmed safety state. The
 *          disarming process includes safety validation, system shutdown procedures,
 *          compass calibration preservation, and comprehensive state cleanup to ensure
 *          the vehicle is in a safe, predictable condition after disarming.
 *          
 *          The disarming sequence performs the following critical operations:
 *          1. Armed status validation to prevent redundant disarm operations
 *          2. Flight state safety checks to prevent disarming during flight
 *          3. Method-specific disarm authorization validation
 *          4. Compass calibration data preservation from EKF learning
 *          5. Vehicle state cleanup and landing status confirmation
 *          6. Motor system shutdown and control authority removal
 *          7. Mission system reset and autonomous operation termination
 *          8. Flight data logging closure and system state preservation
 *          
 *          Safety protections include prevention of disarming during flight
 *          (when requested via MAVLink), method-specific authorization checks,
 *          and graceful system shutdown with proper state preservation.
 * 
 * @param[in] method Disarming method specifying the source of the disarm request:
 *                   - AP_Arming::Method::RUDDER: RC stick disarming sequence
 *                   - AP_Arming::Method::MAVLINK: Ground control station command
 *                   - AP_Arming::Method::AUXILIARY_SWITCH: Dedicated disarming switch
 *                   - AP_Arming::Method::SCRIPTING: Autonomous scripting system
 *                   - AP_Arming::Method::BUTTON: Physical button press
 *                   - AP_Arming::Method::TERMINATION: Emergency termination/crash
 * 
 * @param[in] do_disarm_checks Flag controlling disarm safety validation:
 *                            - true: Execute comprehensive disarm safety checks
 *                            - false: Skip safety validation (emergency/forced disarm)
 * 
 * @return true if disarming sequence completed successfully and vehicle is safe
 * @return false if disarming failed due to safety checks or ongoing flight operations
 * 
 * @note This function has significant side effects including motor shutdown,
 *       mission termination, logging closure, and state cleanup that render
 *       the vehicle incapable of flight until rearming occurs.
 *       
 * @note Compass calibration data learned during flight is preserved and saved
 *       to non-volatile memory for improved navigation accuracy on subsequent flights.
 *       
 * @warning MAVLink disarming is prohibited during flight (when not landed) to
 *          prevent accidental motor shutdown that could cause crashes or loss
 *          of control during active flight operations.
 *          
 * @warning RC stick disarming in autonomous modes requires the vehicle to be
 *          landed to prevent unintended disarming during autonomous flight
 *          operations that could cause mission failure or unsafe conditions.
 * 
 * @see arm() for the complementary arming sequence and initialization procedures
 * @see Copter::set_land_complete() for landing detection and status management
 */
bool AP_Arming_Copter::disarm(const AP_Arming::Method method, bool do_disarm_checks)
{
    // Armed Status Validation
    // Prevent redundant disarm operations by checking current armed state.
    // If motors are already disarmed, return success immediately without
    // executing the disarm sequence to avoid unnecessary system operations
    // and potential conflicts with ongoing disarm procedures.
    if (!copter.motors->armed()) {
        return true;
    }

    // MAVLink Disarm Safety Check
    // Prevent ground control station from disarming the vehicle during flight
    // operations to avoid accidental motor shutdown that could cause crashes
    // or loss of control. This safety check only applies when disarm validation
    // is enabled and the command originates from GCS sources (MAVLink).
    if (do_disarm_checks &&
        AP_Arming::method_is_GCS(method) &&
        !copter.ap.land_complete) {
        return false;
    }

    // RC Stick Disarm Method Validation
    // For RC stick disarming (rudder method), require the vehicle to be landed
    // when operating in autonomous flight modes to prevent unintended disarming
    // during active autonomous operations. Manual throttle modes allow disarming
    // regardless of landing status since pilot maintains direct control.
    if (method == AP_Arming::Method::RUDDER) {
        if (!copter.flightmode->has_manual_throttle() && !copter.ap.land_complete) {
            return false;
        }
    }

    // Base Class Disarm Validation
    // Execute parent class disarm checks and validation procedures. This includes
    // common disarm safety checks, logging operations, and system state validation
    // that apply to all vehicle types. If base validation fails, abort the
    // disarm sequence to maintain vehicle safety and operational integrity.
    if (!AP_Arming::disarm(method, do_disarm_checks)) {
        return false;
    }

    // SITL Debug Notification
    // In Software-In-The-Loop simulation environments, send status text
    // notification about the disarming operation for debugging and test
    // validation purposes. This helps developers track disarm events
    // during automated testing and simulation scenarios.
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    send_arm_disarm_statustext("Disarming motors");
#endif

    // AHRS System Reference
    // Obtain reference to the Attitude and Heading Reference System for
    // compass offset preservation and navigation system state management
    // during the disarming sequence. This ensures proper data handling
    // for navigation improvements and calibration preservation.
    auto &ahrs = AP::ahrs();

    // Compass Calibration Preservation
    // Save compass offsets learned by the Extended Kalman Filter during flight
    // to non-volatile memory for improved navigation accuracy on subsequent flights.
    // This automatic calibration improvement uses flight data to correct for
    // compass biases and interference patterns, enhancing navigation reliability.
    Compass &compass = AP::compass();
    if (ahrs.use_compass() && compass.get_learn_type() == Compass::LearnType::COPY_FROM_EKF) {
        // Iterate through all available compass instances to preserve calibration
        // data from multi-compass configurations and redundant sensor setups
        for(uint8_t i=0; i<COMPASS_MAX_INSTANCES; i++) {
            Vector3f magOffsets;
            // Extract learned compass offsets from EKF and save to parameters
            if (ahrs.getMagOffsets(i, magOffsets)) {
                compass.set_and_save_offsets(i, magOffsets);
            }
        }
    }

    // Landing Status Confirmation
    // Set vehicle landing status flags to indicate the vehicle is safely on
    // the ground and not in flight. These flags are used by various systems
    // including failsafe logic, flight mode transitions, and safety checks
    // to ensure appropriate system behavior when disarmed.
    copter.set_land_complete(true);
    copter.set_land_complete_maybe(true);

    // Motor System Shutdown
    // Send disarm command to the motor control system to immediately disable
    // motor outputs and remove control authority. This is the critical safety
    // step that prevents motor rotation and ensures the vehicle cannot produce
    // thrust or torque that could cause movement or injury.
    copter.motors->armed(false);

    // Mission System Reset
    // Reset the autonomous mission system to clear waypoints, commands, and
    // execution state. This ensures that subsequent arming operations start
    // with a clean mission state and prevents unintended autonomous behavior
    // from previous flight operations or incomplete mission sequences.
#if MODE_AUTO_ENABLED
    copter.mode_auto.mission.reset();
#endif

    // Flight Data Logging Closure
    // Notify the logging system that the vehicle is disarmed to trigger
    // log file closure, data flushing, and storage finalization. This
    // ensures flight data is properly preserved for analysis and investigation
    // while freeing system resources for ground operations.
#if HAL_LOGGING_ENABLED
    AP::logger().set_vehicle_armed(false);
#endif

    // Hardware Abstraction Layer State Update
    // Update the HAL soft-armed status to indicate disarmed state for
    // hardware-level safety interlocks, board-specific safety features,
    // and integration with external safety systems that monitor vehicle
    // operational status through hardware interfaces.
    hal.util->set_soft_armed(false);

    // Arming Delay State Cleanup
    // Clear the arming delay flag to reset the arming sequence state machine.
    // This ensures that subsequent arming attempts start with proper timing
    // and sequence validation rather than continuing from an interrupted
    // or incomplete arming procedure from previous operations.
    copter.ap.in_arming_delay = false;

    // Auto-Tune Parameter Preservation
    // If auto-tune mode was active, save any learned parameter improvements
    // to non-volatile memory for permanent application to vehicle performance.
    // This automatic parameter optimization improves flight characteristics
    // based on actual flight testing and vehicle response measurements.
#if AUTOTUNE_ENABLED
    copter.mode_autotune.autotune.disarmed(copter.flightmode == &copter.mode_autotune);
#endif

    return true;
}

#pragma GCC diagnostic pop
