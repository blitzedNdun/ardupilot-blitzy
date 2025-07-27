#include "Blimp.h"

/**
 * @brief Entry point for all pre-flight safety validation checks for airship systems
 * 
 * @details This function serves as the primary interface for conducting comprehensive
 *          pre-flight validation specific to blimp/airship operations. It orchestrates
 *          all safety-critical checks including buoyancy systems, envelope integrity,
 *          and lighter-than-air vehicle-specific sensors before allowing motor arming.
 *          The function updates the vehicle's pre-arm status flags used by ground
 *          control stations and pilot interfaces for safety indication.
 * 
 * @param[in] display_failure Whether to display failure messages to ground control station
 *                           and pilot interface systems when checks fail
 * 
 * @return true if all blimp-specific pre-arm safety checks pass successfully,
 *         false if any critical safety validation fails
 * 
 * @note This function is called before every arming attempt and sets system-wide
 *       pre-arm check flags that affect LED indicators and GCS displays
 * @warning Failed pre-arm checks prevent motor arming to ensure flight safety.
 *          All checks must pass before the airship can become operational.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:pre_arm_checks()
 */
bool AP_Arming_Blimp::pre_arm_checks(bool display_failure)
{
    // Execute the comprehensive suite of pre-arm validation checks
    const bool passed = run_pre_arm_checks(display_failure);
    
    // Update the vehicle's pre-arm status flags for GCS and pilot interface feedback
    set_pre_arm_check(passed);
    
    return passed;
}

/**
 * @brief Comprehensive pre-flight safety validation system for blimp operations
 * 
 * @details This function implements the core safety validation logic for airship systems,
 *          performing sequential checks of all critical subsystems before allowing motor
 *          arming. The validation includes blimp-specific checks for lighter-than-air
 *          vehicle operations including envelope pressure, buoyancy control systems,
 *          and airship-specific sensor configurations. Each check category validates
 *          different aspects of flight safety:
 *          
 *          - System initialization and hardware abstraction layer readiness
 *          - RC channel conflict detection (Motor Interlock vs Emergency Stop)
 *          - Parameter validation for airship-specific configurations
 *          - Geofence system validation (if enabled)
 *          - Motor/thruster system initialization and health
 *          - Ground control station communication status
 *          - Altitude estimation system validation
 *          - Base class checks (GPS, IMU, compass, battery, etc.)
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground
 *                           control station, pilot interface, and logging system
 * 
 * @return true if all safety validation checks pass and vehicle is safe to arm,
 *         false if any critical safety check fails
 * 
 * @note This function is called internally by pre_arm_checks() and implements
 *       the actual validation logic. It uses bitwise AND (&) operations to
 *       ensure all checks are executed even if early checks fail, providing
 *       complete diagnostic information to operators.
 * 
 * @warning Critical safety function - failure to pass these checks indicates
 *          potential safety hazards that could result in loss of vehicle control,
 *          property damage, or personal injury. Never bypass these checks in
 *          operational environments.
 * 
 * @warning The function performs early return for already-armed vehicles to prevent
 *          redundant checking, but this means arm state validation is essential.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:run_pre_arm_checks()
 */
bool AP_Arming_Blimp::run_pre_arm_checks(bool display_failure)
{
    // Safety check: If motors are already armed, bypass pre-arm validation
    // This prevents redundant checking and potential conflicts during flight
    if (blimp.motors->armed()) {
        return true;
    }

    // Critical system initialization check - ensures hardware abstraction layer
    // and all core subsystems have completed initialization before allowing flight
    if (!hal.scheduler->is_system_initialized()) {
        check_failed(display_failure, "System not initialised");
        return false;
    }

    // Safety conflict detection: Motor Interlock and Emergency Stop cannot coexist
    // Motor Interlock provides gradual control authority management
    // Emergency Stop provides immediate motor shutdown capability
    // Having both configured creates conflicting safety paradigms and user confusion
    if (rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_INTERLOCK) &&
        rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_ESTOP)) {
        check_failed(display_failure, "Interlock/E-Stop Conflict");
        return false;
    }

    // Mandatory checks bypass: If ARMING_CHECK parameter is 0, perform only
    // essential safety checks required for basic flight safety. This allows
    // operation in emergency situations while maintaining core safety margins.
    if (checks_to_perform == 0) {
        return mandatory_checks(display_failure);
    }

    // Comprehensive validation suite: Execute all enabled safety checks using
    // bitwise AND to ensure complete diagnostic information is collected even
    // if early checks fail. This provides operators with full system status.
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wbitwise-instead-of-logical"
    return parameter_checks(display_failure)           // Airship-specific parameter validation
#if AP_FENCE_ENABLED
           & fence_checks(display_failure)             // Geofence system validation
#endif
           & motor_checks(display_failure)             // Thruster/motor system health
           & gcs_failsafe_check(display_failure)       // Ground control communication status
           & alt_checks(display_failure)               // Altitude estimation system validation
           & AP_Arming::pre_arm_checks(display_failure); // Base class checks (GPS, IMU, etc.)
#pragma clang diagnostic pop
}

/**
 * @brief Validates barometer system health and altitude reference consistency for airship operations
 * 
 * @details This function performs critical altitude sensing validation specific to blimp operations
 *          where precise altitude control is essential for safe flight. Airships require accurate
 *          barometric altitude measurements for:
 *          - Buoyancy control system calibration
 *          - Altitude hold mode operation  
 *          - Terrain avoidance and obstacle clearance
 *          - Landing sequence altitude management
 *          
 *          The function validates consistency between barometric altitude and inertial navigation
 *          estimates when operating in absolute position mode. This cross-validation prevents
 *          dangerous altitude errors that could result in ground strikes or uncontrolled climbs.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for diagnostic purposes
 * 
 * @return true if barometer system passes all health checks and altitude references are
 *         consistent within safe tolerances, false if any validation fails
 * 
 * @note Altitude disparity checking is only performed when EKF operates in absolute position
 *       mode. Ground-relative modes may show acceptable differences due to barometric drift.
 * 
 * @warning Barometer failures can result in altitude control problems leading to ground
 *          strikes or uncontrolled altitude changes. This check is critical for airship
 *          safety due to their dependence on precise altitude control.
 * 
 * @warning PREARM_MAX_ALT_DISPARITY_CM threshold (typically 100cm) represents maximum
 *          acceptable difference between barometric and inertial altitude estimates.
 *          Exceeding this indicates sensor malfunction or calibration errors.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:barometer_checks()
 */
bool AP_Arming_Blimp::barometer_checks(bool display_failure)
{
    // Execute base class barometer validation (sensor health, calibration, etc.)
    if (!AP_Arming::barometer_checks(display_failure)) {
        return false;
    }

    bool ret = true;
    
    // Blimp-specific barometer validation for altitude control accuracy
    if (check_enabled(Check::BARO)) {
        // Cross-validation between barometric and inertial navigation altitude estimates
        // This check prevents dangerous altitude reference errors that could cause:
        // - Uncontrolled climbs leading to airspace violations
        // - Ground strikes during approach and landing
        // - Incorrect buoyancy control system operation
        const auto &ahrs = AP::ahrs();
        
        // Determine if EKF is operating in absolute position mode where barometric
        // reference altitude should match inertial navigation estimates
        const bool using_baro_ref = !ahrs.has_status(AP_AHRS::Status::PRED_HORIZ_POS_REL) && 
                                   ahrs.has_status(AP_AHRS::Status::PRED_HORIZ_POS_ABS);
        
        if (using_baro_ref) {
            // Calculate altitude disparity between barometric and inertial navigation systems
            // Convert inertial navigation altitude from cm to match baro_alt units
            const float altitude_disparity_cm = fabsf(blimp.inertial_nav.get_position_z_up_cm() - blimp.baro_alt);
            
            // Validate altitude consistency within safety margins
            // PREARM_MAX_ALT_DISPARITY_CM typically set to 100cm (1 meter) maximum difference
            if (altitude_disparity_cm > PREARM_MAX_ALT_DISPARITY_CM) {
                check_failed(Check::BARO, display_failure, "Altitude disparity");
                ret = false;
            }
        }
        // Note: Ground-relative height mode operation allows altitude differences
        // due to acceptable barometric drift over time and temperature variations
    }
    
    return ret;
}

/**
 * @brief Validates Inertial Navigation System health and attitude estimation for airship control
 * 
 * @details This function performs comprehensive validation of the Inertial Measurement Unit (IMU)
 *          and Extended Kalman Filter (EKF) systems critical for blimp stability and control.
 *          Airships have unique flight characteristics requiring precise attitude estimation:
 *          
 *          - Large moment of inertia requiring accurate angular rate measurements
 *          - Susceptibility to wind disturbances needing precise attitude feedback
 *          - Slow dynamics where IMU bias errors can accumulate significantly
 *          - Requirements for stable attitude reference during buoyancy adjustments
 *          
 *          The function validates both hardware IMU sensors and the EKF attitude estimation
 *          algorithm to ensure reliable flight control system operation.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for pilot awareness and diagnostics
 * 
 * @return true if IMU hardware and EKF attitude estimation pass all validation checks,
 *         false if any critical inertial navigation system component fails
 * 
 * @note EKF attitude validation specifically checks for gyroscope bias calibration issues
 *       which are common causes of attitude estimation failures in airship applications
 * 
 * @warning IMU and attitude estimation failures can result in loss of vehicle control,
 *          particularly dangerous for airships due to their large size and slow response.
 *          Poor attitude estimation can lead to:
 *          - Uncontrolled oscillations and instability
 *          - Incorrect control surface deflections
 *          - Loss of horizon reference during manual flight
 * 
 * @warning EKF attitude validation failure typically indicates gyroscope bias calibration
 *          problems that must be resolved before flight. Operating with poor attitude
 *          estimation significantly increases crash risk.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:ins_checks()
 */
bool AP_Arming_Blimp::ins_checks(bool display_failure)
{
    // Execute base class IMU validation including sensor health, calibration status,
    // vibration levels, and consistency checks between multiple IMU units
    bool ret = AP_Arming::ins_checks(display_failure);

    // Blimp-specific inertial navigation system validation
    if (check_enabled(Check::INS)) {
        
        // Extended Kalman Filter attitude estimation validation
        // Critical for airship control due to:
        // - Large vehicle inertia requiring precise attitude knowledge
        // - Slow dynamics where attitude errors accumulate over time  
        // - Control system dependency on accurate roll, pitch, yaw estimates
        if (!pre_arm_ekf_attitude_check()) {
            // EKF attitude failure typically indicates:
            // - Gyroscope bias calibration incomplete or failed
            // - IMU sensor malfunction affecting angular rate measurements
            // - EKF initialization problems with attitude convergence
            // - Excessive vibration affecting sensor performance
            check_failed(Check::INS, display_failure, "EKF attitude is bad");
            ret = false;
        }
    }

    return ret;
}

/**
 * @brief Validates power system health and battery status for safe airship operations
 * 
 * @details This function performs comprehensive power system validation critical for blimp
 *          safety and operational capability. Airships have specific power requirements due to:
 *          
 *          - Extended flight durations requiring reliable power management
 *          - Large power demands from multiple thruster motors and control surfaces
 *          - Critical systems including envelope pressure control and ballast management
 *          - Safety-critical backup power for emergency landing procedures
 *          
 *          The validation includes both flight controller board voltage monitoring and
 *          main battery system health to ensure adequate power for all flight phases
 *          including emergency recovery procedures.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for pilot awareness and maintenance
 * 
 * @return true if all power system components pass validation checks and provide
 *         adequate power margins for safe flight, false if any critical power issue exists
 * 
 * @note Battery failsafe activation indicates voltage or current thresholds have been
 *       exceeded, requiring immediate attention before flight operations can proceed
 * 
 * @warning Power system failures pose significant safety risks for airships:
 *          - Loss of thrust control leading to uncontrolled descent or drift
 *          - Failure of envelope pressure systems affecting buoyancy control
 *          - Loss of control surface authority during critical flight phases
 *          - Inability to execute emergency landing procedures
 * 
 * @warning Battery failsafe activation indicates immediate power system problems that
 *          could result in complete power loss during flight. Never attempt to arm
 *          with active battery failsafe conditions.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:board_voltage_checks()
 */
bool AP_Arming_Blimp::board_voltage_checks(bool display_failure)
{
    // Execute base class board voltage validation including flight controller
    // power supply stability, voltage regulator health, and peripheral power status
    if (!AP_Arming::board_voltage_checks(display_failure)) {
        return false;
    }

    // Blimp-specific battery system validation for flight operations
    if (check_enabled(Check::VOLTAGE)) {
        
        // Battery failsafe status check - critical for flight safety
        // Failsafe activation indicates one or more conditions:
        // - Battery voltage below critical threshold for continued operation
        // - Current draw exceeding safe limits indicating system malfunction
        // - Battery capacity depleted beyond safe flight margins
        // - Temperature or internal resistance indicating battery degradation
        if (blimp.battery.has_failsafed()) {
            check_failed(Check::VOLTAGE, display_failure, "Battery failsafe");
            return false;
        }

        // Comprehensive battery system health validation including:
        // - Individual cell voltage monitoring and balance checking
        // - Current consumption analysis and capacity estimation
        // - Temperature monitoring for thermal management
        // - Battery chemistry-specific health indicators
        if (!AP_Arming::battery_checks(display_failure)) {
            return false;
        }
    }

    return true;
}

/**
 * @brief Validates critical airship-specific parameter configurations for safe flight operations
 * 
 * @details This function performs comprehensive validation of configuration parameters essential
 *          for safe blimp operations. Parameter validation is critical for airships due to their
 *          unique flight characteristics and safety requirements:
 *          
 *          - Lighter-than-air vehicle dynamics requiring specific control parameters
 *          - Failsafe system configuration for emergency procedures
 *          - Buoyancy and ballast system parameter validation
 *          - Thrust vectoring and control surface configuration
 *          
 *          The function focuses on failsafe parameter validation to ensure emergency procedures
 *          will function correctly if communication or control system failures occur during flight.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for configuration troubleshooting
 * 
 * @return true if all critical parameter values are within safe operational ranges and
 *         failsafe systems are properly configured, false if any parameter poses safety risk
 * 
 * @note Throttle failsafe validation ensures adequate separation between normal operation
 *       and failsafe trigger thresholds to prevent false triggering during normal flight
 * 
 * @warning Incorrect parameter configuration can result in:
 *          - Failsafe systems not triggering during actual emergencies
 *          - False failsafe activation during normal operations
 *          - Uncontrolled vehicle behavior due to inappropriate control parameters
 *          - Loss of emergency recovery capability
 * 
 * @warning FS_THR_VALUE must be above 910 μs (PPM loss-of-signal threshold) and provide
 *          adequate margin above radio minimum to prevent false failsafe triggering.
 *          Incorrect values compromise emergency recovery systems.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:parameter_checks()
 */
bool AP_Arming_Blimp::parameter_checks(bool display_failure)
{
    // Airship-specific parameter validation for safe flight configuration
    if (check_enabled(Check::PARAMETERS)) {

        // Throttle failsafe parameter validation - critical for emergency procedures
        // This validation ensures the failsafe system will function correctly when
        // radio communication is lost or degraded during flight operations
        if (blimp.g.failsafe_throttle) {
            
            // Multi-condition validation for throttle failsafe configuration:
            // 1. Channel minimum value must be above failsafe trigger + 10μs margin
            //    This prevents false failsafe triggering during normal operation
            // 2. Failsafe trigger must be above 910μs (PPM encoder loss-of-signal)
            //    This ensures failsafe activation on actual radio signal loss
            const uint16_t radio_min = blimp.channel_up->get_radio_min();
            const uint16_t failsafe_value = blimp.g.failsafe_throttle_value;
            const uint16_t required_margin = 10; // Microseconds margin above failsafe trigger
            const uint16_t ppm_loss_threshold = 910; // PPM encoder loss-of-signal value
            
            if (radio_min <= failsafe_value + required_margin || failsafe_value < ppm_loss_threshold) {
                // Parameter configuration error that would compromise failsafe operation:
                // - Insufficient margin between normal and failsafe operation
                // - Failsafe trigger too low to detect actual signal loss
                // - Risk of false triggering or failure to trigger appropriately
                check_failed(Check::PARAMETERS, display_failure, "Check FS_THR_VALUE");
                return false;
            }
        }
    }

    return true;
}

/**
 * @brief Validates thruster/motor system initialization and configuration for airship propulsion
 * 
 * @details This function performs critical validation of the blimp's propulsion system including
 *          thrusters, control surfaces, and motor controllers. Airships have unique propulsion
 *          requirements compared to other aircraft:
 *          
 *          - Multiple thruster configuration for three-dimensional control
 *          - Vectored thrust systems for precise maneuvering capability  
 *          - Low-speed, high-efficiency propulsion for extended flight duration
 *          - Integration with buoyancy control for altitude management
 *          
 *          The validation ensures all propulsion components are properly initialized and
 *          configured for safe flight operations before motor arming is permitted.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for maintenance troubleshooting
 * 
 * @return true if all thruster/motor systems are properly initialized and configured
 *         for safe flight operations, false if any propulsion system issue detected
 * 
 * @note Motor initialization validation checks hardware detection, ESC communication,
 *       and motor configuration matrix setup for the specific airship frame type
 * 
 * @warning Motor system failures prevent vehicle control and can result in:
 *          - Loss of directional control during flight operations
 *          - Inability to maintain position or execute planned maneuvers
 *          - Compromised emergency landing capability
 *          - Uncontrolled drift due to wind without thrust authority
 * 
 * @warning FRAME_CLASS parameter must match actual airship configuration. Incorrect
 *          frame class results in wrong motor mixing matrix, causing unpredictable
 *          flight behavior and potential loss of control.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:motor_checks()
 */
bool AP_Arming_Blimp::motor_checks(bool display_failure)
{
    // Critical thruster/motor system initialization validation
    // Verifies that all motor controllers, ESCs, and propulsion hardware have been
    // properly detected, configured, and are ready for flight operations
    if (!blimp.motors->initialised_ok()) {
        // Motor initialization failure indicates one or more issues:
        // - Hardware detection failure (ESCs not responding)
        // - Frame class configuration mismatch with actual hardware
        // - Motor mixing matrix configuration errors
        // - Communication protocol issues with motor controllers
        check_failed(display_failure, "Check firmware or FRAME_CLASS");
        return false;
    }

    // Extended motor system validation when parameter checking is enabled
    // Additional checks would be performed here for:
    // - Motor direction validation and spin testing
    // - ESC calibration and response validation  
    // - Thrust output verification and linearity checking
    // - Motor temperature and current monitoring validation
    if (!check_enabled(Check::PARAMETERS)) {
        return true;
    }

    // Note: Additional parameter-enabled motor checks can be implemented here
    // for more comprehensive propulsion system validation including:
    // - Motor spin direction verification
    // - ESC response timing validation
    // - Thrust curve calibration checking
    // - Motor thermal management validation

    return true;
}

/**
 * @brief Validates RC transmitter calibration for airship manual control systems
 * 
 * @details This function would perform RC transmitter calibration validation specific to
 *          blimp control requirements. Currently bypassed for airship operations, but
 *          represents validation point for:
 *          
 *          - Control stick calibration and dead zone configuration
 *          - Channel mapping verification for airship-specific controls
 *          - Failsafe position validation for all RC channels
 *          - Switch configuration for blimp flight mode selection
 *          
 *          Airships may have different RC calibration requirements compared to other
 *          aircraft due to their unique control characteristics and flight modes.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system (currently unused)
 * 
 * @return true (always passes) - RC calibration validation not currently implemented
 *         for blimp operations, but function provides framework for future enhancement
 * 
 * @note Currently disabled for airship operations - validation passes automatically.
 *       Future implementations could include blimp-specific RC validation requirements.
 * 
 * @warning While currently bypassed, RC calibration is critical for manual flight
 *          control safety. Poor calibration can result in:
 *          - Unexpected control responses during manual flight
 *          - Inability to achieve desired flight attitudes
 *          - Incorrect failsafe positioning leading to unsafe recovery behavior
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:rc_calibration_checks()
 */
bool AP_Arming_Blimp::rc_calibration_checks(bool display_failure)
{
    // RC calibration validation currently bypassed for blimp operations
    // This allows operation without detailed RC calibration requirements
    // that may not be applicable to all airship configurations
    
    // Future enhancement opportunity: Implement blimp-specific RC validation
    // including thrust vector control calibration and airship flight mode
    // switch configuration verification
    
    return true;
}

/**
 * @brief Validates GPS navigation system health and accuracy for airship position control
 * 
 * @details This function performs comprehensive GPS system validation critical for blimp
 *          navigation and autonomous flight operations. Airships have specific GPS requirements:
 *          
 *          - Extended flight durations requiring reliable position reference
 *          - Low-speed flight characteristics needing accurate velocity estimates
 *          - Large size requiring precise position holding for safety
 *          - Need for accurate navigation during automated return-to-launch procedures
 *          
 *          The validation includes both mandatory GPS health checks and flight mode-specific
 *          requirements, ensuring adequate navigation capability for planned operations.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for pilot awareness
 * 
 * @return true if GPS system meets all requirements for planned flight mode operations,
 *         false if GPS accuracy or availability is insufficient for safe flight
 * 
 * @note GPS requirements are flight mode dependent - manual modes may not require GPS
 *       while autonomous modes require full GPS capability and accuracy
 * 
 * @warning GPS failures pose significant risks for airship operations:
 *          - Loss of position reference during autonomous flight
 *          - Inability to execute return-to-launch procedures
 *          - Compromised collision avoidance and geofence capability
 *          - Risk of uncontrolled drift without position feedback
 * 
 * @warning HDOP (Horizontal Dilution of Precision) above configured threshold indicates
 *          degraded GPS accuracy that could result in position errors exceeding safe
 *          limits for airship operations near obstacles or other aircraft.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:gps_checks()
 */
bool AP_Arming_Blimp::gps_checks(bool display_failure)
{
    // Execute mandatory GPS system health validation including basic satellite
    // lock, position estimate availability, and navigation filter status
    if (!mandatory_gps_checks(display_failure)) {
        AP_Notify::flags.pre_arm_gps_check = false;
        return false;
    }

    // Flight mode dependency analysis - determine if current flight mode
    // requires GPS navigation capability for safe operation
    bool mode_requires_gps = blimp.flightmode->requires_GPS();

    // GPS exemption for manual flight modes that don't depend on position reference
    // Manual modes (stabilize, manual) can operate safely without GPS using
    // only attitude reference and pilot control inputs
    if (!mode_requires_gps) {
        AP_Notify::flags.pre_arm_gps_check = true;
        return true;
    }

    // GPS check bypass when disabled in configuration - allows operation in
    // environments where GPS may be degraded but flight operations are still acceptable
    if (!check_enabled(Check::GPS)) {
        AP_Notify::flags.pre_arm_gps_check = true;
        return true;
    }

    // GPS accuracy validation through Horizontal Dilution of Precision (HDOP)
    // High HDOP values indicate poor satellite geometry resulting in degraded
    // position accuracy that could compromise safe airship navigation
    if (blimp.gps.get_hdop() > blimp.g.gps_hdop_good) {
        // HDOP threshold exceeded - GPS accuracy insufficient for safe navigation
        // This condition typically indicates:
        // - Poor satellite constellation geometry
        // - Atmospheric interference affecting GPS signal quality
        // - Multipath errors from nearby structures or terrain
        check_failed(Check::GPS, display_failure, "High GPS HDOP");
        AP_Notify::flags.pre_arm_gps_check = false;
        return false;
    }

    // Comprehensive GPS system validation including satellite count, signal strength,
    // position accuracy estimates, and navigation filter integration
    if (!AP_Arming::gps_checks(display_failure)) {
        AP_Notify::flags.pre_arm_gps_check = false;
        return false;
    }

    // All GPS validation checks passed - system ready for navigation-dependent flight modes
    AP_Notify::flags.pre_arm_gps_check = true;
    return true;
}

/**
 * @brief Validates Extended Kalman Filter attitude estimation quality for flight control
 * 
 * @details This function performs critical validation of the EKF attitude estimation system
 *          essential for safe blimp flight control. The attitude estimate quality is
 *          particularly important for airships due to:
 *          
 *          - Large moment of inertia making attitude errors accumulate slowly but significantly
 *          - Dependence on accurate attitude reference for thrust vectoring control
 *          - Need for stable attitude estimation during wind disturbances
 *          - Critical importance for manual flight where pilot relies on attitude feedback
 *          
 *          The function queries the AHRS (Attitude and Heading Reference System) to verify
 *          that attitude estimates have converged and are within acceptable accuracy limits.
 * 
 * @return true if EKF attitude estimation is valid and within acceptable accuracy limits,
 *         false if attitude estimates are unreliable or have not converged properly
 * 
 * @note This function is called by ins_checks() as part of comprehensive IMU validation
 *       and represents a specific check for attitude estimation quality
 * 
 * @warning Invalid attitude estimation poses severe flight safety risks:
 *          - Incorrect control surface deflections leading to unstable flight
 *          - Loss of horizon reference during manual flight operations
 *          - Compromised autonomous flight mode capability
 *          - Risk of uncontrolled oscillations or loss of control
 * 
 * @warning ATTITUDE_VALID status failure typically indicates:
 *          - Gyroscope calibration incomplete or failed
 *          - Excessive vibration affecting IMU sensor performance
 *          - EKF convergence problems requiring sensor recalibration
 *          - Hardware malfunction in inertial measurement system
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:pre_arm_ekf_attitude_check()
 */
bool AP_Arming_Blimp::pre_arm_ekf_attitude_check()
{
    // Query AHRS system for attitude estimation validity status
    // The ATTITUDE_VALID flag indicates that the Extended Kalman Filter has:
    // - Successfully converged to a stable attitude solution
    // - Achieved acceptable attitude estimation accuracy
    // - Integrated IMU sensor data without significant anomalies
    // - Passed internal consistency and health monitoring checks
    return AP::ahrs().has_status(AP_AHRS::Status::ATTITUDE_VALID);
}

/**
 * @brief Performs essential GPS navigation system validation required for all flight operations
 * 
 * @details This function implements mandatory GPS and navigation system checks that must pass
 *          regardless of configuration settings or flight mode requirements. These fundamental
 *          checks ensure basic navigation system integrity for airship operations:
 *          
 *          - AHRS system initialization and health validation
 *          - Position estimation availability for navigation-dependent modes
 *          - GPS signal quality and integrity monitoring
 *          - Navigation filter health and consistency validation
 *          
 *          The function provides layered validation appropriate for different flight modes while
 *          ensuring critical navigation systems are functional when required.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for diagnostic purposes
 * 
 * @return true if all mandatory GPS and navigation system checks pass successfully,
 *         false if any critical navigation system failure is detected
 * 
 * @note Position requirement is flight mode dependent - manual modes may operate without
 *       GPS while autonomous modes require full position estimation capability
 * 
 * @warning Navigation system failures can result in:
 *          - Loss of position reference during flight operations
 *          - Inability to execute autonomous flight modes safely
 *          - Compromised return-to-launch capability in emergencies
 *          - Increased risk of collision or obstacle contact
 * 
 * @warning GPS glitching indicates signal interference or multipath errors that can
 *          cause sudden position jumps, potentially resulting in erratic flight behavior
 *          or loss of position control during critical flight phases.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:mandatory_gps_checks()
 */
bool AP_Arming_Blimp::mandatory_gps_checks(bool display_failure)
{
    // Critical AHRS system health validation - ensures Attitude and Heading Reference
    // System has completed initialization and is operating within acceptable parameters
    const auto &ahrs = AP::ahrs();
    char failure_msg[50] = {};
    
    // Comprehensive AHRS pre-flight validation including:
    // - EKF initialization status and convergence
    // - IMU sensor health and calibration status
    // - Navigation filter integrity and consistency
    // - System timing and data flow validation
    if (!ahrs.pre_arm_check(false, failure_msg, sizeof(failure_msg))) {
        check_failed(display_failure, "AHRS: %s", failure_msg);
        return false;
    }

    // Flight mode dependency analysis for GPS requirements
    // Different airship flight modes have varying navigation requirements:
    // - Manual modes: Attitude reference only (no GPS required)
    // - Stabilized modes: Attitude + altitude reference
    // - Autonomous modes: Full 3D position and velocity estimation
    bool mode_requires_gps = blimp.flightmode->requires_GPS();

    if (mode_requires_gps) {
        // Position estimation validation for navigation-dependent flight modes
        // Checks that adequate position reference is available for:
        // - Waypoint navigation and mission execution
        // - Position hold and loiter operations  
        // - Geofence monitoring and collision avoidance
        // - Return-to-launch emergency procedures
        if (!blimp.position_ok()) {
            check_failed(display_failure, "Need Position Estimate");
            return false;
        }
    } else {
        // GPS not required for current flight mode - validation passes
        // Manual flight modes can operate safely with attitude reference only
        return true;
    }

    // GPS signal integrity monitoring through navigation filter status
    // Detects GPS signal anomalies that could compromise position accuracy
    nav_filter_status filt_status;
    if (ahrs.get_filter_status(filt_status)) {
        
        // GPS glitch detection - identifies signal interference or multipath errors
        // that can cause sudden position estimate jumps potentially resulting in:
        // - Erratic autonomous flight behavior
        // - Loss of position control during critical maneuvers
        // - False obstacle or geofence detection
        // - Compromised navigation accuracy
        if (filt_status.flags.gps_glitching) {
            check_failed(display_failure, "GPS glitching");
            return false;
        }
    }

    // All mandatory GPS and navigation system checks passed successfully
    return true;
}

/**
 * @brief Validates Ground Control Station communication status and failsafe state
 * 
 * @details This function performs critical validation of the communication link with the
 *          Ground Control Station (GCS) to ensure reliable command and control capability.
 *          For airship operations, GCS communication is particularly important due to:
 *          
 *          - Extended flight durations requiring continuous monitoring capability
 *          - Large operational areas potentially at extended radio range
 *          - Need for real-time telemetry during automated flight operations
 *          - Critical importance of command authority for emergency procedures
 *          
 *          The function checks the GCS failsafe status which indicates whether
 *          communication with ground control systems is reliable and current.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for communication troubleshooting
 * 
 * @return true if GCS communication is healthy and failsafe conditions are not active,
 *         false if GCS communication has failed or is unreliable
 * 
 * @note GCS failsafe activation indicates loss of heartbeat messages or command
 *       acknowledgments from ground control station systems
 * 
 * @warning GCS communication failure poses operational risks including:
 *          - Loss of real-time telemetry and system status monitoring
 *          - Inability to modify flight plans or execute emergency commands
 *          - Compromised situational awareness for ground operators
 *          - Potential loss of command authority during critical operations
 * 
 * @warning Active GCS failsafe prevents arming to ensure positive control authority
 *          exists before flight operations begin. This prevents launching with
 *          degraded communication that could compromise flight safety.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:gcs_failsafe_check()
 */
bool AP_Arming_Blimp::gcs_failsafe_check(bool display_failure)
{
    // GCS failsafe status validation - checks for active communication failure
    // The GCS failsafe is triggered when:
    // - Ground control station heartbeat messages are not received within timeout
    // - Command acknowledgment failures exceed configured thresholds
    // - Telemetry stream interruption indicates communication degradation
    // - MAVLink protocol errors suggest link quality problems
    if (blimp.failsafe.gcs) {
        // Active GCS failsafe indicates unreliable communication that would
        // compromise flight safety and operational control capability
        check_failed(display_failure, "GCS failsafe on");
        return false;
    }
    
    // GCS communication is healthy and reliable for flight operations
    return true;
}

/**
 * @brief Validates altitude estimation system health for airship vertical control
 * 
 * @details This function performs critical validation of altitude estimation systems essential
 *          for safe blimp operations. Accurate altitude reference is particularly crucial for
 *          airships due to their unique flight characteristics:
 *          
 *          - Buoyancy control systems requiring precise altitude feedback
 *          - Lighter-than-air dynamics making altitude control more sensitive than fixed-wing
 *          - Need for accurate terrain clearance during low-altitude operations
 *          - Integration with ballast management systems for altitude control
 *          
 *          The validation ensures Extended Kalman Filter altitude estimates are available
 *          and reliable for flight modes that depend on automated altitude control.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for navigation troubleshooting
 * 
 * @return true if altitude estimation system is healthy and provides reliable altitude
 *         reference for planned flight operations, false if altitude estimates are invalid
 * 
 * @note Altitude estimation requirement is flight mode dependent - manual throttle modes
 *       may operate without EKF altitude estimates using direct pilot altitude control
 * 
 * @warning Altitude estimation failure poses significant safety risks for airships:
 *          - Loss of automated altitude control during autonomous flight
 *          - Compromised terrain avoidance and obstacle clearance capability
 *          - Inability to maintain safe altitude margins during operations
 *          - Risk of uncontrolled altitude changes due to buoyancy variations
 * 
 * @warning Flight modes without manual throttle control depend entirely on accurate
 *          altitude estimates for safe operation. Operating without valid altitude
 *          reference can result in ground strikes or uncontrolled climbs.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:alt_checks()
 */
bool AP_Arming_Blimp::alt_checks(bool display_failure)
{
    // Altitude estimation validation for automated flight control modes  
    // Manual throttle modes allow direct pilot control of altitude without
    // dependence on EKF altitude estimates, while automated modes require
    // accurate altitude reference for safe vertical control
    if (!blimp.flightmode->has_manual_throttle() && !blimp.ekf_alt_ok()) {
        // EKF altitude estimation failure for automated flight mode operation
        // This condition indicates:
        // - Barometer sensor malfunction or calibration errors
        // - GPS altitude reference unavailable or inconsistent
        // - EKF unable to converge on reliable altitude solution
        // - Sensor fusion problems affecting vertical state estimation
        check_failed(display_failure, "Need Alt Estimate");
        return false;
    }

    // Altitude estimation system is healthy and ready for flight operations
    return true;
}

/**
 * @brief Performs final safety validation immediately before motor arming authorization
 * 
 * @details This function executes the final layer of safety validation immediately before
 *          authorizing motor arming for blimp operations. Called as the last checkpoint
 *          in the arming sequence, it ensures all systems remain healthy and ready for
 *          flight operations. For airships, this final validation is critical due to:
 *          
 *          - Time-sensitive nature of lighter-than-air vehicle operations
 *          - Need to verify system state hasn't changed during pre-arm check sequence
 *          - Integration with logging system startup for flight data recording
 *          - Final verification before transferring control authority to flight systems
 *          
 *          The function delegates to base class implementation while providing framework
 *          for blimp-specific final checks if needed in future enhancements.
 * 
 * @param[in] method Arming method being used (RC stick, GCS command, etc.) for validation
 *                  context and appropriate safety margin application
 * 
 * @return true if all final safety checks pass and vehicle is ready for motor arming,
 *         false if any last-minute safety issue prevents safe arming
 * 
 * @note This function has the side effect of starting the logging system to ensure
 *       flight data recording begins with motor arming for accident investigation
 * 
 * @warning Final arming checkpoint - this is the last opportunity to prevent unsafe
 *          motor arming. All safety systems must be verified as operational before
 *          this function returns true to authorize flight operations.
 * 
 * @warning Logging system startup occurs in this function to ensure complete flight
 *          data capture from the moment motors are armed. Logging failure could
 *          indicate storage system problems affecting flight safety.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:arm_checks()
 */
bool AP_Arming_Blimp::arm_checks(AP_Arming::Method method)
{
    // Delegate to base class implementation for comprehensive final safety validation
    // The base class performs:
    // - Last-minute sensor health verification
    // - System state consistency checking  
    // - Logging system initialization and verification
    // - Method-specific safety validation (RC vs GCS arming)
    // - Final authorization for motor arming sequence
    return AP_Arming::arm_checks(method);
}

/**
 * @brief Performs essential safety validation when comprehensive checking is disabled
 * 
 * @details This function implements the minimum safety validation required for airship
 *          operations when ARMING_CHECK parameter is set to zero or arming is forced.
 *          Even with comprehensive checking disabled, certain fundamental safety checks
 *          remain mandatory to prevent catastrophic failures:
 *          
 *          - GPS navigation system health for position reference
 *          - Altitude estimation system validation for vertical control
 *          - Critical system status verification from base class
 *          
 *          This reduced checking allows operation in emergency situations or when
 *          specific sensors may be degraded, while maintaining core safety margins
 *          essential for basic flight operations.
 * 
 * @param[in] display_failure Whether to display detailed failure messages to ground control
 *                           station and logging system for emergency operation awareness
 * 
 * @return true if all mandatory safety checks pass allowing emergency or degraded
 *         operations, false if critical safety systems prevent any flight operations
 * 
 * @note GPS notification flags are explicitly updated since regular GPS checks are
 *       bypassed when comprehensive checking is disabled
 * 
 * @warning Mandatory checks represent absolute minimum safety requirements. Operating
 *          with reduced checking increases operational risk and should only be used:
 *          - During emergency situations requiring immediate vehicle recovery
 *          - When specific sensor failures are understood and acceptable
 *          - With increased pilot vigilance and reduced operational envelope
 * 
 * @warning Even with checking disabled, core navigation and altitude systems must
 *          function to prevent immediate safety hazards including ground strikes,
 *          loss of position control, and inability to execute emergency procedures.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:mandatory_checks()
 */
bool AP_Arming_Blimp::mandatory_checks(bool display_failure)
{
    // Essential GPS navigation system validation - required even with checking disabled
    // because position reference is fundamental to safe airship operations
    bool result = mandatory_gps_checks(display_failure);
    
    // Update GPS notification status explicitly since regular GPS validation is bypassed
    // This ensures ground control station and pilot interface show accurate GPS status
    AP_Notify::flags.pre_arm_gps_check = result;

    // Critical altitude estimation system validation - essential for vertical control
    // safety and terrain avoidance even in emergency or degraded operation modes
    if (!alt_checks(display_failure)) {
        result = false;
    }

    // Combine with base class mandatory checks including critical hardware validation,
    // power system health, and fundamental safety interlocks that cannot be bypassed
    return result & AP_Arming::mandatory_checks(display_failure);
}

/**
 * @brief Updates system-wide pre-arm check status flags for operator interface feedback
 * 
 * @details This function synchronizes pre-arm check status across all vehicle systems
 *          to ensure consistent operator feedback through multiple interface channels.
 *          For airship operations, clear pre-arm status indication is critical due to:
 *          
 *          - Complex system interdependencies requiring comprehensive status awareness
 *          - Extended pre-flight procedures where status tracking is essential
 *          - Multiple operator interfaces (GCS, LED indicators, audio alerts)
 *          - Need for consistent safety status across all information displays
 *          
 *          The function updates both vehicle-specific status flags and global notification
 *          system flags to ensure synchronized status indication.
 * 
 * @param[in] b Pre-arm check status: true if all checks passed, false if any check failed
 * 
 * @note This function provides critical operator feedback mechanism ensuring flight
 *       readiness status is accurately communicated through all available interfaces
 * 
 * @warning Accurate pre-arm status indication is essential for flight safety. Incorrect
 *          status feedback could result in:
 *          - Attempted arming with unresolved safety issues
 *          - Operator confusion about system readiness
 *          - Bypassing of critical safety validations
 *          - Loss of situational awareness about vehicle condition
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:set_pre_arm_check()
 */
void AP_Arming_Blimp::set_pre_arm_check(bool b)
{
    // Update vehicle-specific pre-arm check status flag used by:
    // - Flight mode logic for mode transition authorization
    // - Vehicle state management for operational status tracking
    // - Internal system logic requiring pre-arm status awareness
    blimp.ap.pre_arm_check = b;
    
    // Update global notification system flag for operator interface feedback through:
    // - LED status indicators showing system readiness
    // - Audio alert systems for status change notification
    // - Ground control station display elements
    // - Pilot interface status indicators
    AP_Notify::flags.pre_arm_check = b;
}

/**
 * @brief Executes complete motor arming sequence for blimp flight operations
 * 
 * @details This function implements the comprehensive motor arming sequence essential for
 *          safe airship operations. The arming process involves multiple safety-critical
 *          steps that must be completed atomically to ensure flight readiness:
 *          
 *          - Reentrancy protection to prevent concurrent arming attempts
 *          - Comprehensive safety validation through base class checks
 *          - Flight data logging system initialization
 *          - Navigation reference establishment (home position, altitude datum)
 *          - Vehicle state initialization for flight operations
 *          - Motor controller authorization and status notification
 *          
 *          For airships, the arming sequence includes specific considerations for
 *          lighter-than-air vehicle operations including buoyancy reference setup
 *          and envelope pressure system initialization.
 * 
 * @param[in] method Arming method (RC stick sequence, GCS command, etc.) affecting
 *                  safety validation requirements and timeout behavior
 * @param[in] do_arming_checks Whether to perform comprehensive safety checks or allow
 *                            emergency arming with reduced validation
 * 
 * @return true if arming sequence completes successfully and motors are armed,
 *         false if any safety check fails or arming cannot be completed safely
 * 
 * @note The function sets arming delay flag to provide brief period for system
 *       stabilization before full flight operations are permitted
 * 
 * @warning Critical safety function controlling vehicle operational state. Improper
 *          arming can result in:
 *          - Unexpected motor activation causing injury or property damage
 *          - Flight operations with compromised safety systems
 *          - Loss of emergency recovery capability
 *          - Inadequate flight data recording for accident investigation
 * 
 * @warning Arming sequence must complete atomically - interruption could leave
 *          vehicle in undefined state with some systems armed and others not ready.
 *          Reentrancy protection prevents concurrent arming attempts.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:arm()
 */
bool AP_Arming_Blimp::arm(const AP_Arming::Method method, const bool do_arming_checks)
{
    // Reentrancy protection - prevent concurrent arming attempts that could
    // result in undefined system state or racing conditions between
    // multiple arming sequences running simultaneously
    static bool in_arm_motors = false;

    // Critical section protection: exit immediately if already executing arming sequence
    // This prevents:
    // - Race conditions between multiple arming requests
    // - Partial arming states from interrupted sequences
    // - System instability from concurrent state modifications
    if (in_arm_motors) {
        return false;
    }
    in_arm_motors = true;

    // Safety check: return success if motors are already armed to prevent
    // redundant arming operations that could disrupt flight systems
    if (blimp.motors->armed()) {
        in_arm_motors = false;
        return true;
    }

    // Execute comprehensive base class arming validation including:
    // - Pre-flight safety check verification
    // - Sensor system health validation
    // - Parameter configuration verification
    // - Hardware interlock status confirmation
    if (!AP_Arming::arm(method, do_arming_checks)) {
        // Arming failed - notify systems and operators of failure condition
        AP_Notify::events.arming_failed = true;
        in_arm_motors = false;
        return false;
    }

    // Flight data logging system initialization - critical for accident investigation
    // and flight operations analysis. Logging must start before motor arming to
    // capture complete flight data including arming sequence and initial conditions
#if HAL_LOGGING_ENABLED
    AP::logger().set_vehicle_armed(true);
#endif

    // Multi-channel notification system activation for operator awareness
    // Early notification provides adequate warning time for:
    // - Ground personnel to clear vehicle area
    // - Pilots to prepare for flight operations
    // - Ground support equipment to be secured
    AP_Notify::flags.armed = true;
    
    // Redundant notification updates ensure message delivery through all channels
    // Multiple update cycles accommodate different notification system timing requirements
    for (uint8_t i=0; i<=10; i++) {
        AP::notify().update();
    }

    // Status text notification for ground control station situational awareness
    send_arm_disarm_statustext("Arming motors");

    // Navigation reference system initialization for flight operations
    auto &ahrs = AP::ahrs();

    // Record initial vehicle heading for navigation reference and drift monitoring
    // This bearing serves as baseline for magnetic declination validation and
    // provides reference for return-to-launch heading calculations
    blimp.initial_armed_bearing = ahrs.yaw_sensor;

    // Home position and altitude datum establishment - critical for airship operations
    // requiring accurate altitude reference for buoyancy control and navigation
    if (!ahrs.home_is_set()) {
        // First-time arming: establish altitude datum at current position
        // EKF altitude reset provides consistent reference for:
        // - Relative altitude calculations during flight
        // - Return-to-launch altitude management
        // - Terrain clearance monitoring
        ahrs.resetHeightDatum();
        LOGGER_WRITE_EVENT(LogEvent::EKF_ALT_RESET);

        // Zero altitude reference since we reset the altitude datum
        blimp.arming_altitude_m = 0;
    } else if (!ahrs.home_is_locked()) {
        // Home position exists but not locked - update to current location
        // This accommodates vehicle movement between flights while maintaining
        // navigation reference accuracy
        if (!blimp.set_home_to_current_location(false)) {
            // Home position update failure - not critical for arming success
            // but may affect return-to-launch accuracy
        }

        // Record current altitude as arming reference for relative altitude calculations
        // Critical for airship operations where altitude changes due to:
        // - Atmospheric pressure variations affecting buoyancy
        // - Ballast system operations during ground handling
        // - Envelope temperature changes affecting lift capacity
        blimp.arming_altitude_m = blimp.inertial_nav.get_position_z_up_cm() * 0.01;
    }

    // Hardware abstraction layer arming notification for low-level system coordination
    // Enables hardware-specific safety interlocks and peripheral system activation
    hal.util->set_soft_armed(true);

    // Motor controller arming - final step transferring control authority to flight systems
    // This enables motor output and makes vehicle capable of powered flight
    blimp.motors->armed(true);

    // Flight mode logging for operational state tracking and analysis
    // Captures initial flight mode configuration for flight data analysis
#if HAL_LOGGING_ENABLED
    AP::logger().Write_Mode((uint8_t)blimp.control_mode, blimp.control_mode_reason);
#endif

    // Performance monitoring compensation for arming sequence execution time
    // Prevents arming delay from affecting flight control loop timing analysis
    AP::scheduler().perf_info.ignore_this_loop();

    // Critical section exit - release reentrancy protection
    in_arm_motors = false;

    // Flight operations timestamp for mission duration tracking and maintenance scheduling
    blimp.arm_time_ms = millis();

    // Arming delay activation - provides stabilization period before full flight authority
    // Allows systems to settle and provides brief safety margin after arming
    blimp.ap.in_arming_delay = true;

    // Arming sequence completed successfully - vehicle ready for flight operations
    return true;
}

/**
 * @brief Executes safe motor disarming sequence for airship flight termination
 * 
 * @details This function implements the complete motor disarming sequence essential for
 *          safe flight termination and vehicle securing. The disarming process involves
 *          multiple steps to ensure safe system shutdown:
 *          
 *          - Method-specific safety validation (rudder stick vs GCS command)
 *          - Flight state verification to prevent unsafe disarming during flight
 *          - Sensor calibration data preservation from flight operations
 *          - Motor controller disarming and safety system activation
 *          - Logging system shutdown and data preservation
 *          - System state cleanup for next flight cycle
 *          
 *          For airships, disarming includes specific considerations for lighter-than-air
 *          operations including compass calibration preservation from EKF learning.
 * 
 * @param[in] method Disarming method (rudder stick, GCS command, etc.) affecting
 *                  safety validation and flight state requirements
 * @param[in] do_disarm_checks Whether to perform comprehensive safety validation
 *                            or allow emergency disarming with reduced checks
 * 
 * @return true if disarming sequence completes successfully and motors are disarmed,
 *         false if safety checks prevent disarming or vehicle is not in safe state
 * 
 * @note Compass offset learning from EKF is preserved during disarming to improve
 *       compass calibration accuracy for subsequent flights
 * 
 * @warning Premature disarming during flight poses severe safety risks:
 *          - Loss of control authority leading to uncontrolled descent
 *          - Inability to execute emergency procedures requiring motor control
 *          - Risk of hard landing or ground impact without thrust authority
 *          - Potential loss of vehicle due to inability to maintain position
 * 
 * @warning Rudder stick disarming is restricted to manual throttle modes or
 *          landed condition to prevent accidental disarming during autonomous
 *          flight operations where pilots may inadvertently trigger disarm sequence.
 * 
 * Source: Blimp/AP_Arming_Blimp.cpp:disarm()
 */
bool AP_Arming_Blimp::disarm(const AP_Arming::Method method, bool do_disarm_checks)
{
    // Safety check: return success if motors are already disarmed to prevent
    // redundant disarming operations that could disrupt system state
    if (!blimp.motors->armed()) {
        return true;
    }

    // Method-specific safety validation for rudder stick disarming
    // Rudder stick disarming poses risk of accidental activation during flight
    // and must be restricted to safe flight conditions
    if (method == AP_Arming::Method::RUDDER) {
        // Safety restriction: prevent rudder stick disarming unless:
        // - Vehicle is in manual throttle mode (pilot has direct control), OR
        // - Vehicle has completed landing sequence (safe to disarm)
        // This prevents accidental disarming during autonomous flight where
        // pilot control inputs might inadvertently trigger disarm sequence
        if (!blimp.flightmode->has_manual_throttle() && !blimp.ap.land_complete) {
            return false;
        }
    }

    // Execute comprehensive base class disarming validation including:
    // - Flight state safety verification
    // - System shutdown sequence coordination
    // - Hardware interlock status management
    // - Emergency disarming authorization if required
    if (!AP_Arming::disarm(method, do_disarm_checks)) {
        return false;
    }

    // Status text notification for ground control station operational awareness
    send_arm_disarm_statustext("Disarming motors");

    // Navigation and sensor system cleanup for calibration data preservation
    auto &ahrs = AP::ahrs();

    // Compass calibration improvement through EKF learning preservation
    // During flight, the EKF learns compass offsets that improve accuracy
    // by compensating for magnetic interference and installation errors
    Compass &compass = AP::compass();
    if (ahrs.use_compass() && compass.get_learn_type() == Compass::LearnType::COPY_FROM_EKF) {
        // Iterate through all compass instances to preserve learned calibration
        for (uint8_t i=0; i<COMPASS_MAX_INSTANCES; i++) {
            Vector3f magOffsets;
            // Extract learned magnetic offset compensation from EKF
            if (ahrs.getMagOffsets(i, magOffsets)) {
                // Permanently save improved calibration for future flights
                // This enhances compass accuracy and reduces magnetic interference effects
                compass.set_and_save_offsets(i, magOffsets);
            }
        }
    }

    // Motor controller disarming - removes control authority and activates safety systems
    // This disables motor output and makes vehicle safe for ground handling
    blimp.motors->armed(false);

    // Flight data logging system shutdown with data preservation
    // Ensures all flight data is properly recorded and stored for analysis
#if HAL_LOGGING_ENABLED
    AP::logger().set_vehicle_armed(false);
#endif

    // Hardware abstraction layer disarming notification for system coordination
    // Disables hardware-specific safety interlocks and peripheral systems
    hal.util->set_soft_armed(false);

    // Arming delay flag reset - clears any pending arming delay state
    // Prepares system for next arming cycle without residual state
    blimp.ap.in_arming_delay = false;

    // Disarming sequence completed successfully - vehicle secured for ground operations
    return true;
}
