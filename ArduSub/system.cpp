#include "Sub.h"

/**
 * @file system.cpp
 * @brief ArduSub system initialization, health monitoring, and diagnostics
 *
 * This file contains the core system management functions for the ArduSub
 * underwater vehicle autopilot, including initialization sequences, health
 * monitoring, and submarine-specific diagnostic functions.
 */

/**
 * @brief Static failsafe check wrapper for scheduler integration
 * 
 * @details This static function provides a C-style function pointer interface
 *          for the HAL scheduler's timer failsafe system. It calls the main
 *          submarine failsafe check routine at 1Hz to monitor system health
 *          and trigger appropriate recovery actions for underwater operations.
 *
 * @note This function is registered as a timer failsafe callback during
 *       system initialization and runs independently of the main control loop
 * @warning Critical for submarine safety - monitors main loop health underwater
 * 
 * Source: ArduSub/system.cpp:failsafe_check_static()
 */
static void failsafe_check_static()
{
    sub.mainloop_failsafe_check();
}

/**
 * @brief Initialize ArduSub autopilot system for underwater vehicle operations
 * 
 * @details Performs comprehensive initialization of all submarine subsystems
 *          including sensors, communication, navigation, and safety systems.
 *          This function handles both surface startup and in-water restart
 *          scenarios, with special consideration for underwater-specific
 *          requirements such as depth sensing and water leak detection.
 *
 * @note Key submarine-specific initialization steps:
 *       - Depth sensor detection and configuration
 *       - Water leak detector initialization  
 *       - Underwater-specific AHRS configuration
 *       - Pressure sensor setup for depth measurement
 *       - Submarine-specific motor configuration
 *
 * @warning This function must complete successfully before vehicle arming
 *          to ensure safe underwater operation
 * 
 * @see startup_INS_ground() for INS-specific initialization
 * @see AP_Vehicle::init_ardupilot() for base vehicle initialization
 * 
 * Source: ArduSub/system.cpp:init_ardupilot()
 */
void Sub::init_ardupilot()
{
    // Initialize the notification system for status LEDs, buzzers, and tones
    // Critical for underwater operations where visual feedback is essential
    notify.init();

    // Initialize battery monitoring system with submarine-specific failsafe priorities
    // Underwater vehicles require careful power management due to limited surface access
    battery.init();

    // Initialize barometric pressure sensors - critical for submarine depth measurement
    // This includes both atmospheric pressure sensors and underwater depth sensors
    barometer.init();

#if AP_FEATURE_BOARD_DETECT
    // Configure external barometer bus based on flight controller hardware
    // This is critical for submarines as external pressure sensors provide depth measurement
    // Detection won't work until after BoardConfig.init()
    switch (AP_BoardConfig::get_board_type()) {
    case AP_BoardConfig::PX4_BOARD_PIXHAWK2:
        // Pixhawk2/Cube boards: Use internal I2C bus for external barometer
        AP_Param::set_default_by_name("BARO_EXT_BUS", 0);
        break;
    case AP_BoardConfig::PX4_BOARD_PIXHAWK:
        // Original Pixhawk: Use external I2C bus for depth sensor integration
        AP_Param::set_by_name("BARO_EXT_BUS", 1);
        break;
    default:
        // Default configuration for other flight controllers
        AP_Param::set_default_by_name("BARO_EXT_BUS", 1);
        break;
    }
#elif CONFIG_HAL_BOARD != HAL_BOARD_LINUX
    // Non-Linux platforms: Default to external I2C bus for depth sensors
    AP_Param::set_default_by_name("BARO_EXT_BUS", 1);
#endif

#if AP_TEMPERATURE_SENSOR_ENABLED
    // Configure temperature sensor on same bus as external barometer for submarine applications
    // Temperature monitoring is critical underwater for system health and sensor compensation
    // This preserves Sub's previous AP_TemperatureSensor behavior for backward compatibility
    AP_Param::set_default_by_name("TEMP1_BUS", barometer.external_bus());
#endif

    // Initialize ground control station communication through serial telemetry ports
    // Essential for underwater vehicle monitoring and control from surface station
    gcs().setup_uarts();

    // Initialize RC (Remote Control) channels with submarine-specific configuration
    // Convert unused ARMDISARM function to active ARMDISARM for underwater safety
    rc().convert_options(RC_Channel::AUX_FUNC::ARMDISARM_UNUSED, RC_Channel::AUX_FUNC::ARMDISARM);
    rc().init();


    init_rc_in();               // Configure RC input channels from radio receiver
    init_rc_out();              // Configure motor outputs and ESC communication for 6DOF control
    init_joystick();            // Initialize joystick control for submarine manual operation

#if AP_RELAY_ENABLED
    // Initialize relay outputs for auxiliary equipment control (lights, cameras, etc.)
    // Important for submarine operations requiring external device control
    relay.init();
#endif

#if OSD_ENABLED
    // Initialize On-Screen Display for real-time flight information overlay
    // Critical for submarine pilots using FPV systems or video feeds
    osd.init();
#endif

    /**
     * @brief Register main loop health monitoring failsafe
     * 
     * @details Sets up a 1Hz timer-based failsafe to monitor main control loop health.
     *          If the main loop becomes unresponsive (critical for submarines), this
     *          failsafe will trigger emergency procedures to prevent loss of vehicle.
     *          
     * @note Requires RC library initialization to be completed
     * @warning Essential safety feature for underwater operations where surface recovery may be impossible
     */
    hal.scheduler->register_timer_failsafe(failsafe_check_static, 1000);

    // Initialize GPS system for surface navigation and position reference
    // Note: GPS signals do not penetrate water, so submarine navigation relies on
    // dead reckoning and inertial navigation when submerged
    gps.set_log_gps_bit(MASK_LOG_GPS);
    gps.init();

    // Initialize compass/magnetometer for underwater heading reference
    // Critical for submarine navigation as magnetic heading remains available underwater
    // Note: May require calibration compensation for metal hull interference
    AP::compass().set_log_bit(MASK_LOG_COMPASS);
    AP::compass().init();

#if AP_AIRSPEED_ENABLED
    // Configure airspeed sensor logging (typically not used on submarines)
    // Included for compatibility with hybrid air-water vehicles
    airspeed.set_log_bit(MASK_LOG_IMU);
#endif

#if AP_OPTICALFLOW_ENABLED
    // Initialize optical flow sensor for underwater visual positioning
    // Provides position hold capability when GPS is unavailable underwater
    // Requires adequate lighting and seabed visibility for effective operation
    optflow.init(MASK_LOG_OPTFLOW);
#endif

#if HAL_MOUNT_ENABLED
    // Initialize gimbal/camera mount for underwater inspection and survey operations
    // Essential for submarine missions requiring precise camera positioning
    camera_mount.init();
    
    // Set initial gimbal position to center (0,0,0) with false for immediate execution
    // This ensures servo initialization and proper mount positioning
    camera_mount.set_angle_target(0, 0, 0, false);
    
    // Reset to RC targeting mode after initialization
    // Note: set_angle_targets() automatically changes mode to MAVLink targeting
    camera_mount.set_mode(MAV_MOUNT_MODE_RC_TARGETING);
#endif

#if AP_CAMERA_ENABLED
    // Initialize camera system for underwater photography and videography
    // Supports trigger control and metadata logging for survey missions
    camera.init();
#endif

#ifdef USERHOOK_INIT
    USERHOOK_INIT
#endif

    /**
     * @brief Initialize barometric pressure sensors and detect underwater depth sensor
     * 
     * @details This critical submarine initialization step configures pressure sensors
     *          and detects the presence of a water pressure sensor for depth measurement.
     *          The system automatically configures itself based on available sensors:
     *          - With depth sensor: Accurate underwater altitude measurement
     *          - Without depth sensor: Atmospheric pressure only (surface operations)
     */
    
    // Enable comprehensive barometric sensor logging for underwater diagnostics
    barometer.set_log_baro_bit(MASK_LOG_IMU);
    
    // Perform initial barometer calibration (non-blocking for fast startup)
    barometer.calibrate(false);
    
    // Update barometer readings to get current sensor states
    barometer.update();

    // Scan all barometer instances to detect underwater depth sensor
    for (uint8_t i = 0; i < barometer.num_instances(); i++) {
        if (barometer.get_type(i) == AP_Baro::BARO_TYPE_WATER) {
            // Found water pressure sensor - configure for submarine operations
            barometer.set_primary_baro(i);          // Use depth sensor as primary altitude source
            depth_sensor_idx = i;                   // Store sensor index for health monitoring
            ap.depth_sensor_present = true;        // Flag system as submarine-capable
            sensor_health.depth = barometer.healthy(depth_sensor_idx); // Initialize health monitoring
            break; // Use first detected water pressure sensor
        }
    }

    if (!ap.depth_sensor_present) {
        /**
         * @brief Configure system for surface-only operation without depth sensor
         * 
         * @details When no underwater pressure sensor is detected, the system falls back
         *          to atmospheric pressure measurement only. This limits operation to
         *          surface modes where GPS altitude is available.
         */
        barometer.set_primary_baro(0);                      // Use onboard atmospheric sensor
        ahrs.set_alt_measurement_noise(10.0f);             // Higher noise - readings don't match INS
    } else {
        /**
         * @brief Configure system for underwater operation with depth sensor
         * 
         * @details With a depth sensor present, the system can accurately measure
         *          underwater altitude/depth with high precision for submarine operations.
         */
        ahrs.set_alt_measurement_noise(0.1f);              // Low noise - accurate depth measurement
    }

    /**
     * @brief Initialize submarine water leak detection system
     * 
     * @details Critical safety system for underwater vehicles to detect hull breaches
     *          or component flooding. Triggers immediate failsafe responses when water
     *          intrusion is detected to prevent vehicle loss.
     */
    leak_detector.init();

    // Store initial pilot heading reference for submarine navigation
    // Used for heading hold and navigation reference calculations
    last_pilot_heading = ahrs.yaw_sensor;

    // Initialize rangefinder sensors for underwater obstacle avoidance and bottom tracking
#if AP_RANGEFINDER_ENABLED
    // Rangefinders provide critical distance measurement for submarine operations:
    // - Bottom/terrain following capability
    // - Obstacle detection and avoidance 
    // - Docking and precision maneuvering assistance
    init_rangefinder();
#endif

    // Initialize RPM sensors for thruster monitoring and diagnostic feedback
#if AP_RPM_ENABLED
    // RPM monitoring enables:
    // - Thruster performance diagnostics
    // - Motor failure detection
    // - Power consumption optimization
    rpm_sensor.init();
#endif

    /**
     * @brief Initialize autonomous mission management system
     * 
     * @details Configures the mission library for underwater autonomous operations
     *          including waypoint navigation, survey patterns, and automated tasks.
     *          Essential for complex submarine missions and ROV operations.
     */
    mission.init();
#if HAL_LOGGING_ENABLED
    // Enable comprehensive mission command logging for post-mission analysis
    mission.set_log_start_mission_item_bit(MASK_LOG_CMD);
#endif

    /**
     * @brief Initialize comprehensive data logging system
     * 
     * @details Sets up high-rate data logging for submarine operations including:
     *          - Vehicle state and sensor data
     *          - Navigation and control performance
     *          - System health and diagnostic information
     *          - Mission execution and waypoint tracking
     */
#if HAL_LOGGING_ENABLED
    logger.setVehicle_Startup_Writer(FUNCTOR_BIND(&sub, &Sub::Log_Write_Vehicle_Startup_Messages, void));
#endif

    /**
     * @brief Perform Inertial Navigation System ground/startup initialization
     * 
     * @details Initializes AHRS, calibrates gyroscopes, and configures the INS
     *          for submarine-specific operation including vehicle class settings.
     * 
     * @see startup_INS_ground() for detailed INS initialization process
     */
    startup_INS_ground();

    /**
     * @brief Enable CPU failsafe monitoring for main control loop
     * 
     * @details Activates watchdog systems to monitor main loop execution time
     *          and trigger recovery actions if the control loop becomes unresponsive.
     *          Critical for submarine safety where loss of control underwater is catastrophic.
     */
    mainloop_failsafe_enable();

    // Enable raw IMU data logging for detailed motion analysis and vibration monitoring
    ins.set_log_raw_bit(MASK_LOG_IMU_RAW);
    
    // Initialize actuator system for 6DOF submarine motor control
    // Configures thrusters for roll, pitch, yaw, surge, sway, and heave control
    g2.actuators.initialize_actuators();

    /**
     * @brief Set initialization complete flag
     * 
     * @details Marks the completion of all system initialization procedures.
     *          This flag prevents GCS extended status transmission until all
     *          subsystems are properly initialized and ready for operation.
     */
    ap.initialised = true;
}


/**
 * @brief Initialize Inertial Navigation System for submarine operations
 * 
 * @details Performs comprehensive INS initialization including AHRS setup,
 *          gyroscope calibration, and submarine-specific vehicle configuration.
 *          This function handles both surface startup and underwater restart
 *          scenarios with appropriate calibration procedures.
 *
 * @note Key submarine-specific configurations:
 *       - Vehicle class set to SUBMARINE for specialized algorithms
 *       - Forward flight disabled (omnidirectional movement)
 *       - Gyro calibration adapted for underwater environment
 *       - AHRS reset to ensure clean navigation state
 *
 * @warning Critical for submarine navigation accuracy and stability
 * 
 * Source: ArduSub/system.cpp:startup_INS_ground()
 */
void Sub::startup_INS_ground()
{
    /**
     * @brief Initialize Attitude and Heading Reference System (AHRS)
     * 
     * @details Configures AHRS with submarine-specific parameters and may
     *          trigger IMU calibration for supported devices (e.g., MPU6000).
     *          AHRS provides essential attitude and heading information for
     *          underwater navigation where GPS is unavailable.
     */
    ahrs.init();
    ahrs.set_vehicle_class(AP_AHRS::VehicleClass::SUBMARINE);
    ahrs.set_fly_forward(false);    // Disable forward flight assumption - submarines move omnidirectionally

    /**
     * @brief Initialize and calibrate Inertial Measurement Unit (IMU)
     * 
     * @details Performs gyroscope warm-up and bias calibration at the configured
     *          main loop rate. This ensures accurate angular rate measurement
     *          essential for submarine attitude control and navigation.
     *
     * @param scheduler.get_loop_rate_hz() Main control loop frequency (typically 50-400Hz)
     */
    ins.init(scheduler.get_loop_rate_hz());

    /**
     * @brief Reset AHRS state including gyroscope bias compensation
     * 
     * @details Clears any previous navigation state and applies newly calculated
     *          gyroscope biases. This ensures a clean initialization state for
     *          submarine operations.
     */
    ahrs.reset();
}

/**
 * @brief Check if submarine position estimate is healthy and reliable
 * 
 * @details Validates the overall position estimation system health for submarine
 *          navigation. This function combines multiple positioning sources to
 *          determine if the vehicle has adequate position information for
 *          autonomous operation, which is critical for underwater navigation
 *          where GPS is unavailable.
 *
 * @return true if position estimate is healthy and home position is set
 * @return false if position estimate is unreliable or EKF failsafe active
 *
 * @note Position sources checked (in priority order):
 *       1. Extended Kalman Filter (EKF) - primary navigation system
 *       2. Optical Flow - visual positioning for underwater use
 *
 * @warning Returns false immediately if EKF failsafe is triggered,
 *          indicating serious navigation system failure requiring immediate attention
 * 
 * @see ekf_position_ok() for EKF-specific position validation
 * @see optflow_position_ok() for optical flow position validation
 * 
 * Source: ArduSub/system.cpp:position_ok()
 */
bool Sub::position_ok()
{
    // Immediately fail if EKF failsafe has been triggered
    // This indicates serious navigation system failure requiring emergency procedures
    if (failsafe.ekf) {
        return false;
    }

    // Check position estimate health from available navigation sources
    // Either EKF or optical flow positioning must be healthy for submarine operations
    return (ekf_position_ok() || optflow_position_ok());
}

/**
 * @brief Validate Extended Kalman Filter position estimation health
 * 
 * @details Checks the EKF's horizontal absolute position estimate status
 *          to determine if it's suitable for submarine navigation operations.
 *          The EKF is the primary navigation system providing position, velocity,
 *          and attitude estimates when GPS is available (surface) or using
 *          inertial navigation (underwater).
 *
 * @return true if EKF position estimate is healthy and home position is set
 * @return false if EKF position is unreliable or unavailable
 *
 * @note Different requirements for armed vs disarmed states:
 *       - Disarmed: Accepts predicted position estimates for initialization
 *       - Armed: Requires confirmed absolute position for safe operation
 *
 * @warning Submarines cannot use DCM (Direction Cosine Matrix) navigation
 *          due to accuracy requirements for underwater operations
 * 
 * @see AP_AHRS::Status for detailed status flag definitions
 * 
 * Source: ArduSub/system.cpp:ekf_position_ok()
 */
bool Sub::ekf_position_ok()
{
    // Verify that inertial navigation (EKF) is available and active
    // DCM navigation is insufficient for submarine precision requirements
    if (!ahrs.have_inertial_nav()) {
        return false;
    }

    // Check position requirements based on submarine arming state
    if (!motors.armed()) {
        /**
         * @brief Disarmed state: Accept predicted position estimates
         * 
         * @details When disarmed, the submarine can accept either confirmed
         *          absolute position or predicted position estimates. This allows
         *          for initialization and pre-arm checks while maintaining
         *          reasonable position accuracy requirements.
         */
        if (ahrs.has_status(AP_AHRS::Status::HORIZ_POS_ABS)) {
            return true;    // Confirmed absolute horizontal position available
        }
        if (ahrs.has_status(AP_AHRS::Status::PRED_HORIZ_POS_ABS)) {
            return true;    // Predicted absolute horizontal position available
        }
        return false;       // No acceptable position estimate available
    }

    /**
     * @brief Armed state: Require confirmed absolute position
     * 
     * @details When armed and operational, submarines require confirmed
     *          absolute position estimates and must not be in constant
     *          position mode (which indicates EKF convergence issues).
     */
    
    // Reject constant position mode - indicates EKF has not converged properly
    if (ahrs.has_status(AP_AHRS::Status::CONST_POS_MODE)) {
        return false;
    }
    
    // Require confirmed absolute horizontal position for armed submarine operations
    return ahrs.has_status(AP_AHRS::Status::HORIZ_POS_ABS);
}

/**
 * @brief Validate optical flow-based position estimation for underwater navigation
 * 
 * @details Checks if optical flow or visual odometry systems provide adequate
 *          position estimation for submarine operations. This is particularly
 *          important for underwater positioning where GPS is unavailable and
 *          visual positioning becomes critical for station-keeping and navigation.
 *
 * @return true if optical flow position estimate is healthy and reliable
 * @return false if optical flow positioning is unavailable or unreliable
 *
 * @note Optical flow requirements for submarines:
 *       - Adequate lighting conditions underwater
 *       - Visible seabed or structure features for tracking
 *       - Appropriate altitude above bottom for sensor effectiveness
 *       - Minimal water turbidity for clear visual tracking
 *
 * @warning Different position requirements for armed vs disarmed states
 *          to ensure safe operation during critical phases
 * 
 * Source: ArduSub/system.cpp:optflow_position_ok()
 */
bool Sub::optflow_position_ok()
{
    // Optical flow positioning requires EKF (inertial navigation) integration
    // Cannot function with basic DCM navigation due to integration complexity
    if (!ahrs.have_inertial_nav()) {
        return false;
    }

    /**
     * @brief Check if visual positioning systems are enabled and available
     * 
     * @details Verifies that at least one visual positioning system is active:
     *          - Optical Flow: Camera-based motion detection and tracking
     *          - Visual Odometry: Advanced visual SLAM for position estimation
     */
    bool enabled = false;
#if AP_OPTICALFLOW_ENABLED
    // Check if optical flow sensor is enabled and functional
    if (optflow.enabled()) {
        enabled = true;
    }
#endif
#if HAL_VISUALODOM_ENABLED
    // Check if visual odometry system is enabled and functional
    if (visual_odom.enabled()) {
        enabled = true;
    }
#endif
    
    // No visual positioning systems available - cannot provide position estimates
    if (!enabled) {
        return false;
    }

    // Position requirements based on submarine operational state
    if (!motors.armed()) {
        /**
         * @brief Disarmed state: Accept predicted relative position
         * 
         * @details When disarmed, submarines can initialize with predicted
         *          relative position from optical flow, allowing for system
         *          setup and pre-arm checks in underwater environments.
         */
        return ahrs.has_status(AP_AHRS::Status::PRED_HORIZ_POS_REL);
    }

    /**
     * @brief Armed state: Require confirmed relative position
     * 
     * @details When armed and operational, submarines need confirmed
     *          relative position estimates from optical flow systems
     *          and must not be in constant position mode.
     */
    
    // Reject constant position mode - indicates positioning system convergence issues
    if (ahrs.has_status(AP_AHRS::Status::CONST_POS_MODE)) {
        return false;
    }

    // Require confirmed relative horizontal position for armed submarine operations
    return ahrs.has_status(AP_AHRS::Status::HORIZ_POS_REL);
}

#if HAL_LOGGING_ENABLED
/**
 * @brief Determine if a specific message type should be logged
 * 
 * @details Checks if logging is active and if the specified message type
 *          should be logged based on current logging configuration and
 *          bitmask settings. This function is used throughout the submarine
 *          system to control logging overhead and storage usage.
 *
 * @param mask Logging bitmask for the message type to check
 * @return true if the message type should be logged
 * @return false if logging is disabled or message type is filtered out
 *
 * @note Updates internal logging_started flag to track logger state
 *       for other system components that need logging status information
 * 
 * @see AP_Logger::should_log() for detailed logging decision logic
 * @see MASK_LOG_* definitions for available logging message types
 * 
 * Source: ArduSub/system.cpp:should_log()
 */
bool Sub::should_log(uint32_t mask)
{
    // Update internal flag to track current logging system state
    ap.logging_started = logger.logging_started();
    
    // Delegate to logger system for mask-based logging decision
    return logger.should_log(mask);
}
#endif

// Include headers for systems that may be referenced but not fully implemented in submarines
#include <AP_AdvancedFailsafe/AP_AdvancedFailsafe.h>
#include <AP_Avoidance/AP_Avoidance.h>
#include <AP_ADSB/AP_ADSB.h>

/**
 * @brief Dummy implementations to avoid linking unused subsystems
 * 
 * @details The following functions provide stub implementations for
 *          systems that are not applicable to submarine operations
 *          but may be referenced by shared ArduPilot code. This prevents
 *          linking of unnecessary modules while maintaining compatibility.
 */

#if AP_ADVANCEDFAILSAFE_ENABLED
/**
 * @brief Dummy Advanced Failsafe GCS termination function
 * 
 * @details Advanced Failsafe System is primarily designed for aircraft
 *          and is not applicable to submarine operations. This dummy
 *          implementation prevents linking the full AFS system.
 *
 * @param should_terminate Termination request flag (ignored)
 * @param reason Termination reason string (ignored)
 * @return false Always returns false (no termination action)
 */
bool AP_AdvancedFailsafe::gcs_terminate(bool should_terminate, const char *reason) { return false; }

/**
 * @brief Dummy Advanced Failsafe singleton accessor
 * 
 * @details Returns null pointer to indicate Advanced Failsafe is not
 *          available on submarine systems, preventing initialization
 *          of unused failsafe mechanisms.
 *
 * @return nullptr Advanced Failsafe not available on submarines
 */
AP_AdvancedFailsafe *AP::advancedfailsafe() { return nullptr; }
#endif

#if AP_ADSB_AVOIDANCE_ENABLED
/**
 * @brief Dummy ADSB-based avoidance system accessor
 * 
 * @details ADS-B (Automatic Dependent Surveillance-Broadcast) collision
 *          avoidance is designed for aircraft operations and is not
 *          applicable to submarines. Returns null to prevent linking.
 *
 * @return nullptr ADSB avoidance not available on submarines
 */
AP_Avoidance *AP::ap_avoidance() { return nullptr; }
#endif  // AP_ADSB_AVOIDANCE_ENABLED
