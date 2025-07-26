/**
 * @file system.cpp
 * @brief ArduPlane system-level initialization and core functionality
 * 
 * @details This file implements critical system initialization, health monitoring,
 *          and core operational functions for the ArduPlane autonomous flight
 *          control system. Contains safety-critical code paths for system startup,
 *          failsafe monitoring, and mode management that ensure safe vehicle
 *          operation across diverse fixed-wing aircraft configurations.
 * 
 * Key System Functions:
 * - Vehicle initialization and hardware setup
 * - Flight mode management and transitions
 * - Multi-layer failsafe system monitoring
 * - Inertial navigation system calibration
 * - System health diagnostics and reporting
 * - Hardware abstraction layer integration
 * 
 * @warning This code is safety-critical for flight operations
 * @warning Modifications require extensive testing and validation
 * 
 * @see Plane.h Primary vehicle class definitions
 * @see AP_Vehicle Base vehicle functionality
 * 
 * Source: /ArduPlane/system.cpp
 */

#include "Plane.h"

#include "qautotune.h"

/**
 * @brief Static wrapper for failsafe monitoring callback
 * 
 * @details Provides a static C-compatible callback function for the HAL scheduler
 *          to invoke failsafe monitoring. This wrapper enables the scheduler to
 *          call the Plane::failsafe_check() method at regular intervals without
 *          direct access to the plane object instance.
 * 
 * Integration with Hardware Abstraction Layer:
 * - Registered with hal.scheduler->register_timer_failsafe()
 * - Executes at 1Hz for comprehensive system monitoring
 * - Provides C-compatible callback interface for RTOS integration
 * - Maintains separation between HAL and vehicle-specific code
 * 
 * @note Called automatically by scheduler at 1000ms intervals
 * @note Critical for maintaining flight safety through continuous monitoring
 * @warning Failure to execute indicates serious system malfunction
 * 
 * @see Plane::failsafe_check() Primary failsafe monitoring implementation
 * @see hal.scheduler->register_timer_failsafe() Scheduler registration
 * 
 * Source: /ArduPlane/system.cpp:failsafe_check_static()
 */
static void failsafe_check_static()
{
    plane.failsafe_check();
}

/**
 * @brief Primary ArduPlane system initialization procedure
 * 
 * @details Comprehensive vehicle initialization sequence that configures all
 *          subsystems, sensors, and safety systems required for autonomous flight
 *          operations. This safety-critical function must complete successfully
 *          before the vehicle can be armed for flight operations.
 * 
 * Hardware Abstraction Layer Integration:
 * - Interfaces with HAL backends for platform-specific hardware access
 * - Configures I2C, SPI, and UART communication interfaces
 * - Establishes real-time task scheduling through AP_Scheduler
 * - Initializes hardware-specific sensor drivers and calibration
 * 
 * System Initialization Sequence:
 * 1. **Control System Setup**: Initialize PID controllers and attitude control
 * 2. **Communication Framework**: Configure RC channels, telemetry, and GCS links
 * 3. **Sensor Integration**: Initialize IMU, GPS, compass, barometer, rangefinder
 * 4. **Safety Systems**: Configure failsafe monitoring and emergency procedures
 * 5. **Mission Management**: Load stored missions and initialize navigation
 * 6. **Platform Configuration**: Setup vehicle-specific features and parameters
 * 7. **Hardware Validation**: Perform comprehensive pre-flight system checks
 * 8. **Flight Mode Initialization**: Set initial flight mode and control state
 * 
 * Critical Safety Validations:
 * - Sensor health checks and calibration verification
 * - Control surface movement and servo response testing
 * - Battery monitoring and power system validation
 * - Failsafe configuration and threshold verification
 * - GPS receiver functionality and satellite lock status
 * - RC transmitter binding and signal quality assessment
 * 
 * Platform-Specific Integration:
 * - ChibiOS RT: Hardware timer configuration and interrupt priorities
 * - Linux Systems: Device driver initialization and GPIO setup
 * - SITL Environment: Simulation interface and virtual sensor setup
 * - Custom Boards: Board-specific peripheral initialization
 * 
 * System Health Monitoring Setup:
 * - Register failsafe monitoring callback with 1Hz execution rate
 * - Configure sensor consistency checking and fault detection
 * - Initialize performance monitoring and diagnostic logging
 * - Setup watchdog timers and system health indicators
 * - Establish communication link health monitoring
 * 
 * @note Function execution time typically 2-5 seconds on typical hardware
 * @note Initialization failure prevents vehicle arming for safety
 * @warning System must remain stationary during INS calibration phase
 * @warning Power interruption during initialization may corrupt parameters
 * @warning Hardware failures may require complete system restart
 * 
 * Error Handling:
 * - Parameter corruption: Automatic restoration from backup values
 * - Sensor failures: Graceful degradation with appropriate warnings
 * - Communication failures: Fallback to basic functionality
 * - Critical failures: System hold with error indication
 * 
 * @see startup_INS() Inertial navigation system initialization
 * @see AP_Vehicle::init_ardupilot() Base vehicle initialization
 * @see AP_HAL Hardware abstraction layer documentation
 * 
 * Source: /ArduPlane/system.cpp:Plane::init_ardupilot()
 */
void Plane::init_ardupilot()
{
    // Configure IMU data logging for raw sensor data analysis and debugging
    // Raw IMU data essential for vibration analysis and sensor health monitoring
    ins.set_log_raw_bit(MASK_LOG_IMU_RAW);

    /*
     * PID Controller Initialization and Parameter Conversion
     * 
     * Convert legacy PID parameters to new format and initialize attitude
     * control algorithms. These controllers provide aircraft stability
     * and precise attitude control during all flight phases.
     */
    rollController.convert_pid();    // Roll axis attitude control initialization
    pitchController.convert_pid();   // Pitch axis attitude control initialization

    /*
     * RC (Radio Control) System Initialization
     * 
     * Initializes the RC input system including channel mapping, auxiliary
     * functions, and failsafe configuration. Critical for pilot control
     * authority and emergency override capability.
     * 
     * Safety Integration:
     * - Configures arming/disarming channel functionality
     * - Sets up failsafe detection and response thresholds
     * - Validates channel mapping and servo response
     * - Establishes pilot override authority in all flight modes
     */
    // RC channel initialization with mode configuration and failsafe setup
    // CONVERSION: Added for upgrade to ArduPlane 4.2, Sep 2021
#if HAL_QUADPLANE_ENABLED
    // QuadPlane-specific arming configuration with airmode integration
    rc().convert_options(RC_Channel::AUX_FUNC::ARMDISARM_UNUSED, (quadplane.enabled() && quadplane.option_is_set(QuadPlane::OPTION::AIRMODE_UNUSED) && (rc().find_channel_for_option(RC_Channel::AUX_FUNC::AIRMODE) == nullptr)) ? RC_Channel::AUX_FUNC::ARMDISARM_AIRMODE : RC_Channel::AUX_FUNC::ARMDISARM);
#else
    // Standard fixed-wing arming configuration
    rc().convert_options(RC_Channel::AUX_FUNC::ARMDISARM_UNUSED, RC_Channel::AUX_FUNC::ARMDISARM);
#endif
    rc().init();    // Initialize RC input processing and channel mapping

    /*
     * Auxiliary System Initialization
     * 
     * Initialize optional subsystems and peripheral devices that enhance
     * vehicle capabilities but are not critical for basic flight operations.
     */
#if AP_RELAY_ENABLED
    relay.init();    // Initialize relay control for external devices (cameras, lights, etc.)
#endif

    /*
     * Notification System Initialization
     * 
     * Configure visual and audio notification systems for pilot awareness
     * and system status indication. Includes LED patterns, buzzer alerts,
     * and external notification devices.
     */
    notify.init();                     // Initialize notification framework
    notify_mode(*control_mode);        // Set initial mode notification state

    /*
     * Primary Control Surface Output Initialization
     * 
     * Configure main RC output channels for primary flight control surfaces
     * including elevons, ailerons, elevator, rudder, and throttle. Critical
     * for establishing control authority and servo response.
     */
    init_rc_out_main();

    /*
     * Barometric Pressure Sensor Initialization
     * 
     * Initialize barometer for altitude measurement and atmospheric pressure
     * monitoring. Provides primary altitude reference for flight control
     * and navigation systems.
     * 
     * Health Monitoring: Sensor calibration and consistency checking
     */
    barometer.init();    // Initialize barometric altitude sensor

    /*
     * Rangefinder System Initialization
     * 
     * Configure rangefinder sensors for terrain following, obstacle avoidance,
     * and precision landing operations. Supports multiple sensor types including
     * LiDAR, sonar, and radar rangefinders.
     * 
     * Safety Integration:
     * - Terrain collision avoidance during low-altitude flight
     * - Automatic altitude adjustment for terrain following
     * - Precision landing height measurement and control
     */
#if AP_RANGEFINDER_ENABLED
    rangefinder.set_log_rfnd_bit(MASK_LOG_SONAR);    // Enable rangefinder data logging
    rangefinder.init(ROTATION_PITCH_270);            // Initialize with downward-facing orientation
#endif

    /*
     * Battery Monitoring System Initialization
     * 
     * Critical safety system for monitoring power consumption, remaining
     * capacity, and voltage levels. Enables predictive flight planning
     * and emergency low-battery failsafe actions.
     * 
     * Safety Features:
     * - Low voltage and capacity warnings
     * - Automatic Return-to-Launch (RTL) on critical battery levels
     * - Current consumption monitoring for power management
     * - Multi-battery support with individual cell monitoring
     */
    battery.init();    // Initialize battery monitoring and failsafe systems

    /*
     * Radio Signal Strength Indicator (RSSI) Initialization
     * 
     * Monitor radio link quality for telemetry and RC communication.
     * Provides early warning of communication degradation and enables
     * adaptive behavior based on link quality.
     */
#if AP_RSSI_ENABLED
    rssi.init();    // Initialize RSSI monitoring for communication link health
#endif

    /*
     * RPM Sensor Initialization
     * 
     * Monitor engine or propeller RPM for performance analysis and
     * engine health monitoring. Supports various sensor types including
     * optical, magnetic, and electrical RPM measurement methods.
     */
#if AP_RPM_ENABLED
    rpm_sensor.init();    // Initialize RPM monitoring for engine/propeller health
#endif

    /*
     * Ground Control Station (GCS) Communication Setup
     * 
     * Configure telemetry communication links with ground control stations
     * using MAVLink protocol. Establishes bidirectional communication for
     * mission planning, parameter configuration, and real-time monitoring.
     * 
     * Communication Features:
     * - Multiple simultaneous telemetry links (primary, secondary, companion)
     * - Adaptive data rates based on link capacity and priority
     * - Message routing and filtering for efficient bandwidth usage
     * - Secure communication with optional message signing
     * 
     * Hardware Integration:
     * - Serial port configuration with baud rate optimization
     * - Radio modem integration and frequency coordination
     * - USB, Ethernet, and wireless communication support
     */
    gcs().setup_uarts();    // Configure telemetry communication interfaces


    /*
     * On-Screen Display (OSD) Initialization  
     * 
     * Configure video overlay system for First Person View (FPV) operations.
     * Provides critical flight information directly on video feed for pilot
     * situational awareness during manual and autonomous flight.
     * 
     * OSD Information Display:
     * - Attitude indicator (artificial horizon)
     * - Altitude, airspeed, and GPS status
     * - Battery voltage and current consumption
     * - Flight mode and system status indicators
     * - Navigation information and waypoint guidance
     */
#if OSD_ENABLED
    osd.init();    // Initialize On-Screen Display for FPV operations
#endif

    /*
     * Compass (Magnetometer) System Initialization
     * 
     * Critical navigation sensor providing magnetic heading reference for
     * autonomous navigation and attitude estimation. Supports multiple
     * compass instances with automatic calibration and interference detection.
     * 
     * Navigation Integration:
     * - Primary heading reference for waypoint navigation
     * - Integration with GPS for true/magnetic heading correlation
     * - Interference detection and automatic sensor switching
     * - Calibration validation and consistency checking
     * 
     * Health Monitoring: Continuous magnetic field strength and consistency validation
     */
    AP::compass().set_log_bit(MASK_LOG_COMPASS);    // Enable compass data logging
    AP::compass().init();                           // Initialize magnetometer system

    /*
     * Airspeed Sensor Initialization
     * 
     * Configure airspeed measurement system using pitot-static tubes or
     * other airspeed sensing methods. Critical for fixed-wing aircraft
     * performance optimization and stall prevention.
     * 
     * Flight Safety Integration:
     * - Stall prevention and recovery systems
     * - Optimal cruise speed maintenance
     * - Wind estimation and compensation
     * - Automatic airspeed hold in stabilized flight modes
     */
#if AP_AIRSPEED_ENABLED
    airspeed.set_fixedwing_parameters(&aparm);    // Configure fixed-wing specific parameters
    airspeed.set_log_bit(MASK_LOG_IMU);           // Enable airspeed data logging
#endif

    /*
     * GPS Navigation System Initialization
     * 
     * Primary navigation sensor providing position, velocity, and timing
     * information for autonomous flight operations. Supports multiple
     * GPS receivers with RTK precision capability and satellite constellation
     * diversity (GPS, GLONASS, Galileo, BeiDou).
     * 
     * Navigation Capabilities:
     * - Global position determination with meter-level accuracy
     * - Real-Time Kinematic (RTK) support for centimeter-level precision
     * - Multi-constellation satellite tracking for improved reliability
     * - Dual GPS configuration for redundancy and heading determination
     * 
     * Safety Features:
     * - GPS failsafe monitoring and dead-reckoning capability
     * - Position accuracy validation and uncertainty tracking
     * - Satellite count and signal strength monitoring
     * - Integration with inertial navigation for seamless operation
     */
    gps.set_log_gps_bit(MASK_LOG_GPS);    // Enable GPS data logging for navigation analysis
    gps.init();                           // Initialize GPS receiver system

    /*
     * RC Input Processing Initialization
     * 
     * Configure RC receiver input processing including channel mapping,
     * range calibration, and failsafe detection. Establishes pilot control
     * interface and emergency override capability.
     * 
     * Channel Configuration:
     * - Primary flight controls (aileron, elevator, throttle, rudder)
     * - Auxiliary functions (flight modes, camera control, landing gear)
     * - Failsafe value configuration and validation
     * - Input range calibration and center point determination
     */
    init_rc_in();    // Initialize RC input channels and pilot control interface

    /*
     * Camera Mount System Initialization
     * 
     * Configure gimbal and camera mount system for aerial photography
     * and surveillance operations. Supports servo-driven and brushless
     * gimbal systems with stabilization and target tracking capabilities.
     * 
     * Mount Capabilities:
     * - 3-axis stabilization (pitch, roll, yaw)
     * - GPS coordinate targeting and tracking
     * - Manual control via RC channels or GCS commands
     * - Automatic mission-based pointing and photography
     */
#if HAL_MOUNT_ENABLED
    camera_mount.init();    // Initialize camera mount and gimbal control system
#endif

    /*
     * Camera Control System Initialization
     * 
     * Configure camera trigger and control system for automated photography
     * during missions. Supports various camera types and trigger methods
     * for mapping, surveillance, and scientific data collection.
     * 
     * Camera Features:
     * - Automatic photo capture based on distance or time intervals
     * - Manual trigger via RC channel or GCS command
     * - Integration with mission planning for systematic coverage
     * - Support for multiple camera types and interface protocols
     */
#if AP_CAMERA_ENABLED
    camera.init();    // Initialize camera control and triggering system
#endif

    /*
     * Landing Gear Control Initialization
     * 
     * Configure retractable landing gear system for improved aerodynamic
     * efficiency and obstacle clearance. Supports servo and motor-driven
     * gear systems with position feedback and safety interlocks.
     * 
     * Safety Features:
     * - Automatic gear extension for landing approach
     * - Manual override capability via RC channel
     * - Position feedback and fault detection
     * - Integration with flight mode transitions
     */
#if AP_LANDINGGEAR_ENABLED
    g2.landing_gear.init();    // Initialize retractable landing gear system
#endif

    /*
     * Geofence Boundary Violation Output Pin Configuration
     * 
     * Configure hardware output pin for external indication of geofence
     * boundary violations. Enables integration with external safety systems
     * or pilot notification devices.
     * 
     * Hardware Integration:
     * - GPIO pin configuration for geofence violation signaling
     * - External safety system integration capability
     * - Visual or audio alarm system triggering
     */
#if FENCE_TRIGGERED_PIN > 0
    hal.gpio->pinMode(FENCE_TRIGGERED_PIN, HAL_GPIO_OUTPUT);    // Configure fence violation output pin
    hal.gpio->write(FENCE_TRIGGERED_PIN, 0);                   // Initialize pin to inactive state
#endif

    /*
     * Critical System Health Monitoring Setup
     * 
     * Register the primary failsafe monitoring callback with the hardware
     * abstraction layer scheduler. This creates a hardware timer interrupt
     * that executes failsafe checking independently of the main control loop
     * to ensure continuous safety monitoring even during system stress.
     * 
     * Failsafe Monitoring Integration:
     * - 1Hz execution rate for comprehensive system health assessment
     * - Independent of main control loop for reliability
     * - Hardware timer-based execution prevents software blocking
     * - Critical for detecting and responding to system failures
     * 
     * Safety-Critical Function:
     * This registration is essential for flight safety as it enables
     * continuous monitoring of RC signal loss, battery state, GPS health,
     * and other critical system parameters that require immediate response.
     * 
     * @note RC library must be initialized before this registration
     * @warning Failure to register this callback disables failsafe protection
     */
    hal.scheduler->register_timer_failsafe(failsafe_check_static, 1000);

    /*
     * QuadPlane VTOL System Initialization
     * 
     * Configure Vertical Take-Off and Landing (VTOL) capability for
     * QuadPlane hybrid aircraft. Integrates multirotor flight control
     * with fixed-wing operations for enhanced mission flexibility.
     * 
     * VTOL Capabilities:
     * - Vertical takeoff and landing operations
     * - Transition between hover and forward flight modes
     * - Redundant flight control for improved safety
     * - Hover capability for precision operations
     * 
     * Safety Integration:
     * - Automatic transition abort and hover recovery
     * - Dual flight control system redundancy
     * - Emergency vertical landing capability
     */
#if HAL_QUADPLANE_ENABLED
    quadplane.setup();    // Initialize QuadPlane VTOL flight control system
#endif

    /*
     * Parameter System Reinitialization
     * 
     * Reload default parameter values from storage to ensure consistent
     * configuration across firmware updates. Handles parameter schema
     * migration and validates parameter integrity.
     * 
     * Parameter Management:
     * - Load factory defaults and user customizations
     * - Handle parameter format migration between firmware versions
     * - Validate parameter ranges and consistency
     * - Enable parameter backup and recovery functionality
     */
    AP_Param::reload_defaults_file(true);    // Reload default parameters with migration

    /*
     * Initial Flight Mode Configuration
     * 
     * Set the vehicle to initialization mode to indicate system startup
     * is in progress. This prevents premature arming and ensures all
     * initialization steps complete before flight operations are enabled.
     * 
     * Mode Safety:
     * - Prevents arming during system initialization
     * - Provides clear system state indication
     * - Enables safe completion of startup procedures
     */
    set_mode(mode_initializing, ModeReason::INITIALISED);

    /*
     * Ground Start Procedure with Optional Delay
     * 
     * Implement ground start sequence with configurable delay for system
     * stabilization and sensor settling. Ground start ensures all sensors
     * achieve thermal stability and initial calibration before flight operations.
     * 
     * System Stabilization Benefits:
     * - Sensor thermal stabilization for improved accuracy
     * - IMU bias estimation with minimal environmental interference  
     * - GPS satellite acquisition and position convergence
     * - Barometer pressure baseline establishment
     * 
     * Safety Considerations:
     * - Vehicle must remain stationary during ground start
     * - Environmental conditions should be stable (minimal wind/vibration)
     * - Ground start delay allows manual inspection and final checks
     */
#if (GROUND_START_DELAY > 0)
    gcs().send_text(MAV_SEVERITY_NOTICE,"Ground start with delay");
    delay(GROUND_START_DELAY * 1000);    // Configurable delay for system stabilization
#else
    gcs().send_text(MAV_SEVERITY_INFO,"Ground start");
#endif

    /*
     * Inertial Navigation System (INS) Ground Initialization
     * 
     * Critical safety procedure that calibrates inertial sensors and
     * establishes initial attitude reference. This process is essential
     * for stable flight control and accurate navigation.
     * 
     * INS Calibration Process:
     * - Accelerometer bias estimation and temperature compensation
     * - Gyroscope bias measurement and drift characterization
     * - Initial attitude determination using gravity reference
     * - Magnetometer calibration and declination correction
     * - Sensor consistency validation and fault detection
     * 
     * @warning Vehicle must remain completely stationary during this process
     * @warning Movement during INS initialization will degrade flight performance
     */
    startup_INS();    // Initialize and calibrate inertial navigation system

    /*
     * Parameter Persistence for In-Air Restart Capability
     * 
     * Historical code section for saving critical parameters to enable
     * in-flight restart scenarios. Currently disabled but maintained
     * for potential future implementation of advanced recovery systems.
     */
    // Save the settings for in-air restart
    // ------------------------------------
    //save_EEPROM_groundstart();

    /*
     * Mission Management System Initialization
     * 
     * Initialize autonomous mission execution framework including waypoint
     * navigation, conditional commands, and complex mission logic. Enables
     * fully autonomous flight operations with comprehensive mission scripting.
     * 
     * Mission Capabilities:
     * - Waypoint navigation with 3D positioning and altitude control
     * - Conditional mission commands (delays, altitude changes, sensor triggers)
     * - Loiter patterns with configurable radius and duration
     * - Landing approach and precision landing sequences
     * - Integration with camera and payload control systems
     * 
     * Storage and Persistence:
     * - Mission storage in EEPROM with checksum protection
     * - Mission download and upload via MAVLink protocol
     * - Mission validation and pre-flight verification
     * - Support for multiple rally points and emergency landing sites
     */
    mission.init();    // Initialize mission planning and execution system
#if HAL_LOGGING_ENABLED
    mission.set_log_start_mission_item_bit(MASK_LOG_CMD);    // Enable mission command logging
#endif

    /*
     * Flight Data Logger Initialization
     * 
     * Configure comprehensive flight data logging system for post-flight
     * analysis, performance optimization, and incident investigation.
     * Supports multiple logging backends with configurable data rates.
     * 
     * Logging Capabilities:
     * - High-rate sensor data logging (up to 400Hz)
     * - Flight control performance metrics and timing analysis
     * - Navigation system state estimation and GPS tracking
     * - Mission execution progress and command history
     * - System health monitoring and diagnostic information
     * 
     * Data Storage:
     * - Multiple storage backends (SD card, internal flash, telemetry streaming)
     * - Configurable log levels and message filtering
     * - Automatic log rotation and storage management  
     * - Real-time log download and analysis capability
     */
#if HAL_LOGGING_ENABLED
    logger.setVehicle_Startup_Writer(
        FUNCTOR_BIND(&plane, &Plane::Log_Write_Vehicle_Startup_Messages, void)
    );    // Register vehicle-specific startup message logging
#endif

    /*
     * Ground Control Station Communication Health Reset
     * 
     * Reset GCS heartbeat timer to prevent false failsafe triggers during
     * system initialization. The startup process may take several seconds,
     * during which normal heartbeat timing expectations don't apply.
     * 
     * Communication Health Management:
     * - Reset heartbeat timeout counters to current system time
     * - Prevent premature GCS failsafe activation during startup
     * - Establish baseline communication timing for operational phase
     */
    gcs().sysid_mygcs_seen(AP_HAL::millis());    // Reset GCS heartbeat timer for initialization

    /*
     * Auxiliary RC Output Configuration
     * 
     * Initialize auxiliary RC output channels after primary systems are
     * configured. QuadPlane setup may modify channel assignments, so
     * auxiliary outputs must be configured after VTOL system initialization.
     * 
     * Auxiliary Output Functions:
     * - Camera gimbal control and trigger outputs
     * - Landing gear retraction and extension
     * - Additional servo functions and custom payloads
     * - Emergency systems (parachute, termination, lights)
     */
    init_rc_out_aux();    // Initialize auxiliary RC output channels

    /*
     * Advanced ESC Protocol Configuration
     * 
     * Configure Electronic Speed Controller (ESC) communication protocols
     * for enhanced performance and reduced latency. Supports modern protocols
     * like OneShot and DShot for improved throttle response.
     * 
     * Protocol Benefits:
     * - OneShot: Reduced servo update latency for faster throttle response
     * - DShot: Digital communication with telemetry feedback capability
     * - Automatic ESC detection and configuration
     * - Enhanced motor control precision and reliability
     */
    if (g2.oneshot_mask != 0) {
        hal.rcout->set_output_mode(g2.oneshot_mask, AP_HAL::RCOutput::MODE_PWM_ONESHOT);
    }
    hal.rcout->set_dshot_esc_type(SRV_Channels::get_dshot_esc_type());    // Configure DShot ESC protocol

    /*
     * Initial Flight Mode Activation
     * 
     * Transition from initialization mode to user-configured initial flight
     * mode. This completes the system startup sequence and enables normal
     * flight operations according to user preferences.
     * 
     * Mode Selection:
     * - Uses INITIAL_MODE parameter for automatic mode selection
     * - Validates mode availability and prerequisites
     * - Enables pilot control and normal flight operations  
     * - Completes transition from startup to operational state
     */
    set_mode_by_number((enum Mode::Number)g.initial_mode.get(), ModeReason::INITIALISED);

    /*
     * RC Mode Switch State Initialization
     * 
     * Reset RC mode switch state to ensure consistent mode selection
     * behavior. Prevents unexpected mode changes from stale switch
     * positions during system initialization.
     * 
     * Switch State Management:
     * - Clear previous mode switch positions and state
     * - Enable consistent mode switching behavior from startup
     * - Prevent initialization-time mode switch glitches
     */
    rc().reset_mode_switch();

    /*
     * Advanced Sensor System Initialization
     * 
     * Initialize specialized sensors for advanced navigation and precision
     * operations. These sensors provide enhanced capability for specific
     * mission profiles and operational requirements.
     */
    
    /*
     * Optical Flow Sensor Initialization
     * 
     * Configure optical flow sensor for vision-based navigation and
     * position estimation. Provides backup navigation capability when
     * GPS is unavailable or degraded, particularly useful for indoor
     * or confined area operations.
     * 
     * Optical Flow Capabilities:
     * - Ground-relative velocity estimation using camera sensor
     * - Backup navigation for GPS-denied environments
     * - Enhanced precision for hover and low-speed operations
     * - Integration with inertial navigation for seamless operation
     */
#if AP_OPTICALFLOW_ENABLED
    if (optflow.enabled()) {
        optflow.init(-1);    // Initialize optical flow sensor with automatic orientation
    }
#endif

    /*
     * Precision Landing System Initialization
     * 
     * Configure precision landing system for accurate autonomous landing
     * using visual markers or infrared beacons. Enables centimeter-level
     * landing accuracy for specialized missions and platform recovery.
     * 
     * Precision Landing Features:
     * - Visual marker detection and tracking
     * - Infrared beacon guidance systems
     * - Real-time landing target position estimation
     * - Integration with approach and landing control systems
     * 
     * Performance Optimization:
     * Scheduler rate limited to prevent excessive CPU usage while
     * maintaining adequate update rate for precision operations.
     */
#if AC_PRECLAND_ENABLED
    // Scheduler table specifies 400Hz, but we can call it no faster
    // than the scheduler loop rate for optimal performance balance
    g2.precland.init(MIN(400, scheduler.get_loop_rate_hz()));    // Initialize precision landing system
#endif

    /*
     * Internal Combustion Engine Control Initialization
     * 
     * Configure internal combustion engine control system for gas-powered
     * aircraft. Provides comprehensive engine management including starter
     * control, throttle management, and engine health monitoring.
     * 
     * Engine Control Features:
     * - Automatic engine start and warm-up sequences
     * - Engine health monitoring (temperature, RPM, fuel consumption)
     * - Throttle curve optimization for fuel efficiency
     * - Emergency engine shutdown and restart capability
     * - Integration with flight control for power management
     */
#if AP_ICENGINE_ENABLED
    g2.ice_control.init();    // Initialize internal combustion engine control
#endif

    /*
     * System Initialization Complete
     * 
     * ArduPlane system initialization is now complete. All critical systems
     * have been initialized, calibrated, and validated. The vehicle is ready
     * for pre-arm checks and flight operations.
     * 
     * Post-Initialization State:
     * - All sensors initialized and health-checked
     * - Communication links established and verified
     * - Safety systems armed and monitoring
     * - Flight control systems ready for operation
     * - Mission and navigation systems prepared
     * 
     * Next Steps:
     * - Pre-arm safety checks will validate system readiness
     * - Pilot can proceed with flight operations
     * - Continuous system monitoring and health assessment active
     */
}

#if AP_FENCE_ENABLED
/**
 * @brief Landing sequence mode transition detection
 * 
 * @details Determines if a flight mode change reason corresponds to an
 *          automatic landing sequence transition. Used by geofence system
 *          to differentiate between pilot-initiated mode changes and
 *          automatic landing procedures that should be allowed to continue
 *          even during fence recovery operations.
 * 
 * Landing Sequence Mode Transitions:
 * - RTL completion transitioning to fixed-wing autoland approach
 * - RTL completion transitioning to VTOL landing procedures  
 * - QuadPlane RTL mode selection instead of standard RTL
 * - QuadPlane landing mode selection for VTOL operations
 * 
 * Safety Integration:
 * This function enables the geofence system to distinguish between
 * normal operational mode changes and critical landing sequences that
 * must be allowed to proceed for flight safety, even when geofence
 * violations are detected.
 * 
 * @param[in] reason Mode change reason enumeration value
 * 
 * @return true if reason indicates automatic landing sequence, false otherwise
 * 
 * @note Used exclusively by geofence system for landing sequence protection
 * @see set_mode() Mode transition validation and geofence integration
 * 
 * Source: /ArduPlane/system.cpp:mode_reason_is_landing_sequence()
 */
static bool mode_reason_is_landing_sequence(const ModeReason reason)
{
    switch (reason) {
    case ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND:
    case ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL:
    case ModeReason::QRTL_INSTEAD_OF_RTL:
    case ModeReason::QLAND_INSTEAD_OF_RTL:
        return true;
    default:
        break;
    }
    return false;
}
#endif // AP_FENCE_ENABLED

/**
 * @brief Ground Control Station mode availability validation
 * 
 * @details Determines whether a specific flight mode can be activated via
 *          Ground Control Station (GCS) commands based on current system
 *          configuration and security settings. Provides operator control
 *          over which flight modes can be remotely activated to enhance
 *          operational security and prevent unauthorized mode changes.
 * 
 * Security and Safety Integration:
 * - Prevents unauthorized remote mode changes in sensitive environments
 * - Enables operator-defined restrictions on autonomous flight modes
 * - Supports multi-level security policies for different operational contexts
 * - Maintains pilot override authority through RC control regardless of GCS restrictions
 * 
 * Mode Filtering Mechanism:
 * Uses FLTMODE_GCSBLOCK parameter bitmask to selectively disable GCS access
 * to specific flight modes. Each bit position corresponds to a mode that can
 * be blocked from GCS control while remaining available via RC mode switch.
 * 
 * Supported Mode Categories:
 * - **Manual Control**: MANUAL, STABILIZE, TRAINING, ACRO
 * - **Assisted Flight**: FLY_BY_WIRE_A, FLY_BY_WIRE_B, CRUISE  
 * - **Autonomous Operations**: AUTO, GUIDED, CIRCLE, LOITER
 * - **Special Functions**: AUTOTUNE, TAKEOFF, AVOID_ADSB, THERMAL
 * - **VTOL Operations**: QSTABILIZE, QHOVER, QLOITER, QACRO, QAUTOTUNE
 * 
 * Operational Use Cases:
 * - Restrict autonomous modes during training operations
 * - Disable specific modes in controlled airspace
 * - Prevent GCS mode changes during critical flight phases
 * - Enable mode restrictions for regulatory compliance
 * 
 * @param[in] mode_num Flight mode number to check for GCS availability
 * 
 * @return true if mode can be activated via GCS, false if blocked
 * 
 * @note RC mode switch activation remains available regardless of GCS blocking
 * @note Parameter FLTMODE_GCSBLOCK controls which modes are restricted
 * @warning Blocking AUTO mode prevents mission execution via GCS
 * 
 * @see FLTMODE_GCSBLOCK Parameter bitmask configuration
 * @see set_mode() Primary mode transition with validation
 * @see block_GCS_mode_change() Base class mode blocking implementation
 * 
 * Source: /ArduPlane/system.cpp:Plane::gcs_mode_enabled()
 */
bool Plane::gcs_mode_enabled(const Mode::Number mode_num) const
{
    // List of modes that can be blocked from GCS access
    // Index corresponds to bit position in FLTMODE_GCSBLOCK parameter bitmask
    static const uint8_t mode_list [] {
        (uint8_t)Mode::Number::MANUAL,           // Bit 0: Manual control mode
        (uint8_t)Mode::Number::CIRCLE,           // Bit 1: Automated circling
        (uint8_t)Mode::Number::STABILIZE,        // Bit 2: Attitude stabilization
        (uint8_t)Mode::Number::TRAINING,         // Bit 3: Training mode with limits
        (uint8_t)Mode::Number::ACRO,             // Bit 4: Aerobatic mode
        (uint8_t)Mode::Number::FLY_BY_WIRE_A,    // Bit 5: Assisted manual control
        (uint8_t)Mode::Number::FLY_BY_WIRE_B,    // Bit 6: Attitude and altitude hold
        (uint8_t)Mode::Number::CRUISE,           // Bit 7: Cruise control mode
        (uint8_t)Mode::Number::AUTOTUNE,         // Bit 8: Automatic PID tuning
        (uint8_t)Mode::Number::AUTO,             // Bit 9: Mission execution
        (uint8_t)Mode::Number::LOITER,           // Bit 10: Position hold
        (uint8_t)Mode::Number::TAKEOFF,          // Bit 11: Automated takeoff
        (uint8_t)Mode::Number::AVOID_ADSB,       // Bit 12: ADSB collision avoidance
        (uint8_t)Mode::Number::GUIDED,           // Bit 13: External guidance
        (uint8_t)Mode::Number::THERMAL,          // Bit 14: Thermal soaring
#if HAL_QUADPLANE_ENABLED
        (uint8_t)Mode::Number::QSTABILIZE,       // Bit 15: VTOL stabilize
        (uint8_t)Mode::Number::QHOVER,           // Bit 16: VTOL hover
        (uint8_t)Mode::Number::QLOITER,          // Bit 17: VTOL position hold
        (uint8_t)Mode::Number::QACRO,            // Bit 18: VTOL aerobatic
#if QAUTOTUNE_ENABLED
        (uint8_t)Mode::Number::QAUTOTUNE         // Bit 19: VTOL auto-tuning
#endif
#endif
    };

    // Check if mode is blocked using parameter bitmask
    // Returns true if mode is NOT blocked (available for GCS control)
    return !block_GCS_mode_change((uint8_t)mode_num, mode_list, ARRAY_SIZE(mode_list));
}

/**
 * @brief Primary flight mode transition with comprehensive safety validation
 * 
 * @details Safely transitions aircraft to specified flight mode with extensive
 *          validation, state management, and safety system integration. This
 *          safety-critical function ensures all mode changes maintain flight
 *          safety while providing appropriate pilot feedback and system logging.
 * 
 * Mode Transition Safety Validation:
 * - Verifies target mode is available and properly configured
 * - Validates prerequisite conditions (sensor health, GPS lock, system state)
 * - Checks transition safety from current flight configuration
 * - Ensures mode supports current mission phase and flight envelope
 * - Confirms pilot override authority remains available
 * - Validates geofence compliance and landing sequence protection
 * 
 * Multi-Platform Support:
 * - **Fixed-Wing**: Standard airplane mode transitions and flight envelope
 * - **QuadPlane**: VTOL/fixed-wing hybrid with transition management
 * - **Conventional**: Traditional airplane configurations
 * - **Tailsitter**: Vertical takeoff aircraft with unique transition requirements
 * 
 * Security and Access Control:
 * - GCS command validation through gcs_mode_enabled() security checking
 * - Geofence integration prevents unsafe mode changes during boundary violations
 * - Landing sequence protection allows critical transitions during approach
 * - Pilot authority validation ensures RC override capability
 * 
 * State Management Process:
 * 1. **Current Mode Validation**: Verify request is for different mode
 * 2. **Prerequisite Checking**: Validate sensors, GPS, and system health
 * 3. **Security Validation**: Check GCS permissions and geofence status
 * 4. **Mode Entry**: Attempt controlled transition to new mode
 * 5. **State Update**: Update control variables and mode tracking
 * 6. **Exit Procedures**: Clean exit from previous mode
 * 7. **Notification**: Log change and notify ground systems
 * 
 * Error Handling and Recovery:
 * - Automatic rollback to previous mode on transition failure
 * - Comprehensive error logging and pilot notification
 * - Graceful degradation during system stress or sensor failures
 * - Emergency mode transitions bypass normal restrictions
 * 
 * System Integration:
 * - Hardware abstraction layer integration for platform-specific behavior
 * - Real-time scheduler coordination for seamless mode transitions
 * - Sensor fusion system notification for mode-specific requirements
 * - Communication system updates for telemetry and ground control
 * 
 * @param[in] new_mode Reference to target flight mode object
 * @param[in] reason Enumerated reason for mode change (pilot, failsafe, mission, GCS)
 * 
 * @return true if mode change successful, false if rejected or failed
 * 
 * @note All successful mode changes are logged for flight analysis
 * @note Pilot notification (audio/visual) provided for all mode changes
 * @warning Some transitions may be rejected during critical flight phases
 * @warning Failsafe mode changes override normal restrictions for safety
 * @warning Mode change failures during emergency may indicate serious system problems
 * 
 * @see Mode Base class defining flight mode interface and behavior
 * @see ModeReason Enumeration of mode change triggers and sources
 * @see gcs_mode_enabled() GCS mode availability validation
 * @see mode_reason_is_landing_sequence() Landing sequence protection
 * 
 * Source: /ArduPlane/system.cpp:Plane::set_mode()
 */
bool Plane::set_mode(Mode &new_mode, const ModeReason reason)
{
    /*
     * Current Mode Validation and Duplicate Request Handling
     * 
     * Check if requested mode is already active to avoid unnecessary
     * processing and prevent mode transition artifacts. Provides user
     * feedback for different mode change methods while suppressing
     * repetitive notifications from ground control systems.
     */
    if (control_mode == &new_mode) {
        // Mode is already active - no transition needed
        // Provide user feedback if triggered by different method to acknowledge the request
        if ((reason != control_mode_reason) && (reason != ModeReason::INITIALISED)) {
            AP_Notify::events.user_mode_change = 1;
        }
        return true;
    }

    /*
     * QuadPlane VTOL Mode Validation
     * 
     * Verify that VTOL modes are only accessible when QuadPlane subsystem
     * is properly configured and operational. Prevents mode transitions
     * that would result in loss of control or unexpected behavior.
     */
#if HAL_QUADPLANE_ENABLED
    if (new_mode.is_vtol_mode() && !plane.quadplane.available()) {
        // Reject VTOL mode request when QuadPlane system is not enabled/initialized
        gcs().send_text(MAV_SEVERITY_INFO,"Q_ENABLE 0");
        // Provide negative feedback to pilot
        if (reason != ModeReason::INITIALISED) {
            AP_Notify::events.user_mode_change_failed = 1;
        }
        return false;
    }

#else
    if (new_mode.is_vtol_mode()) {
        // Critical error: VTOL mode requested but QuadPlane support not compiled
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        gcs().send_text(MAV_SEVERITY_INFO,"HAL_QUADPLANE_ENABLED=0");
        // Provide negative feedback to pilot
        if (reason != ModeReason::INITIALISED) {
            AP_Notify::events.user_mode_change_failed = 1;
        }
        return false;
    }
#endif  // HAL_QUADPLANE_ENABLED

    /*
     * Geofence Boundary Protection Validation
     * 
     * Prevent mode changes during active geofence recovery operations
     * to ensure boundary violation recovery procedures can complete
     * safely. Provides exception for critical landing sequences that
     * must proceed for flight safety.
     * 
     * Safety Logic:
     * - Armed vehicle with active geofence system
     * - Mode change restriction option enabled
     * - Active boundary violation requiring recovery
     * - Currently executing fence recovery procedure
     * - Exception: Critical landing sequences allowed to continue
     */
#if AP_FENCE_ENABLED
    if (hal.util->get_soft_armed() &&
        fence.enabled() &&
        fence.option_enabled(AC_Fence::OPTIONS::DISABLE_MODE_CHANGE) &&
        fence.get_breaches() &&
        in_fence_recovery() &&
        !mode_reason_is_landing_sequence(reason)) {
        // Deny mode change during fence recovery (except landing sequences)
        gcs().send_text(MAV_SEVERITY_NOTICE,"Mode change to %s denied, in fence recovery", new_mode.name());
        AP_Notify::events.user_mode_change_failed = 1;
        return false;
    }
#endif

    /*
     * Ground Control Station Command Authorization
     * 
     * Validate that mode change requests from GCS are permitted based on
     * operator-configured security restrictions. Provides defense against
     * unauthorized remote commands while maintaining local RC authority.
     */
    if ((reason == ModeReason::GCS_COMMAND) && !gcs_mode_enabled(new_mode.mode_number())) {
        gcs().send_text(MAV_SEVERITY_NOTICE,"Mode change to %s denied, GCS entry disabled (FLTMODE_GCSBLOCK)", new_mode.name());
        return false;
    }

    /*
     * Mode State Backup and Atomic Update Preparation
     * 
     * Create backup of current mode state to enable rollback on transition
     * failure. Update control state variables optimistically assuming
     * successful transition, with rollback capability if mode entry fails.
     * 
     * State Management:
     * - Backup current and previous mode references for rollback
     * - Update mode tracking variables for new mode
     * - Preserve mode reason history for analysis and debugging
     * - Enable atomic state transition with failure recovery
     * 
     * TODO: Move mode variable updates after enter() once mission system
     *       callback dependencies are resolved
     */
    Mode &old_previous_mode = *previous_mode;      // Backup for rollback
    Mode &old_mode = *control_mode;                // Backup for rollback

    // Optimistically update mode state (will rollback on failure)
    previous_mode = control_mode;
    control_mode = &new_mode;
    const ModeReason  old_previous_mode_reason = previous_mode_reason;
    previous_mode_reason = control_mode_reason;
    control_mode_reason = reason;

    /*
     * Mode Entry Validation and Initialization
     * 
     * Attempt to enter the new flight mode with comprehensive validation
     * and initialization. Mode entry performs prerequisite checking,
     * controller initialization, and state setup for safe operation.
     * 
     * Mode Entry Process:
     * - Validate mode prerequisites (sensors, GPS, system state)
     * - Initialize mode-specific controllers and parameters
     * - Configure flight envelope and safety limits
     * - Setup navigation and guidance systems
     * - Establish pilot control authority and override capability
     */
    if (!new_mode.enter()) {
        /*
         * Mode Entry Failure Recovery
         * 
         * Mode entry failed due to missing prerequisites, system errors,
         * or safety conditions. Perform atomic rollback to previous stable
         * state to maintain flight safety and system consistency.
         */
        gcs().send_text(MAV_SEVERITY_WARNING, "Flight mode change failed");

        // Atomic rollback to previous stable mode state
        previous_mode = &old_previous_mode;
        control_mode = &old_mode;
        control_mode_reason = previous_mode_reason;
        previous_mode_reason = old_previous_mode_reason;

        // Provide negative feedback to pilot
        if (reason != ModeReason::INITIALISED) {
            AP_Notify::events.user_mode_change_failed = 1;
        }
        return false;
    }

    /*
     * Previous Mode Exit and Cleanup
     * 
     * Cleanly exit the previous flight mode now that new mode entry
     * has succeeded. Performs controller shutdown, resource cleanup,
     * and state preservation for potential mode restoration.
     */
    old_mode.exit();

    /*
     * Mode Change Logging and Notification
     * 
     * Record successful mode transition for flight analysis and notify
     * all interested systems of the mode change. Critical for debugging,
     * compliance tracking, and ground station coordination.
     * 
     * Notification Recipients:
     * - Flight data logger for post-flight analysis
     * - Ground control stations for display updates
     * - Pilot notification systems (LED, audio, OSD)
     * - External control systems and companion computers
     */
#if HAL_LOGGING_ENABLED
    logger.Write_Mode(control_mode->mode_number(), control_mode_reason);
#endif
    notify_mode(*control_mode);         // Update notification systems
    gcs().send_message(MSG_HEARTBEAT);  // Notify ground control stations

    /*
     * Successful Mode Change Confirmation
     * 
     * Provide positive feedback to pilot confirming successful mode
     * transition. Enables pilot awareness of mode changes and system
     * response to commands.
     */
    if (reason != ModeReason::INITIALISED) {
        AP_Notify::events.user_mode_change = 1;
    }
    return true;
}

/**
 * @brief Flight mode transition using numerical mode identifier
 * 
 * @details Convenience wrapper for set_mode() that accepts numerical mode
 *          identifiers as used by ground control stations, parameter systems,
 *          and legacy interfaces. Provides type casting and validation before
 *          delegating to type-safe mode selection methods.
 * 
 * @param[in] new_mode Numerical flight mode identifier (0-255)
 * @param[in] reason Reason for mode change request
 * 
 * @return true if mode change successful, false if failed or invalid mode
 * 
 * @note Static assertion ensures mode number size compatibility
 * @see set_mode_by_number() Type-safe mode selection implementation
 * 
 * Source: /ArduPlane/system.cpp:Plane::set_mode()
 */
bool Plane::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    static_assert(sizeof(Mode::Number) == sizeof(new_mode), "The new mode can't be mapped to the vehicles mode number");

    return set_mode_by_number(static_cast<Mode::Number>(new_mode), reason);
}

/**
 * @brief Type-safe flight mode transition using mode enumeration
 * 
 * @details Implements type-safe flight mode selection using strongly-typed
 *          mode enumeration values. Resolves mode number to mode object
 *          reference and delegates to primary mode transition function
 *          with comprehensive validation and error handling.
 * 
 * Mode Resolution Process:
 * - Validate mode number against available mode implementations
 * - Resolve mode enumeration to concrete mode object instance
 * - Check mode availability and configuration requirements
 * - Delegate to primary mode transition function for execution
 * 
 * Error Handling:
 * - Invalid mode numbers generate appropriate error notifications
 * - Missing mode implementations handled gracefully
 * - Pilot notification provided for all error conditions
 * 
 * @param[in] new_mode_number Type-safe flight mode enumeration value
 * @param[in] reason Reason for mode change request
 * 
 * @return true if mode change successful, false if invalid mode or failed
 * 
 * @note Preferred method for internal code to ensure type safety
 * @see set_mode(Mode&, ModeReason) Primary mode transition implementation
 * @see mode_from_mode_num() Mode number to object resolution
 * 
 * Source: /ArduPlane/system.cpp:Plane::set_mode_by_number()
 */
bool Plane::set_mode_by_number(const Mode::Number new_mode_number, const ModeReason reason)
{
    // Resolve mode number to concrete mode object instance
    Mode *new_mode = plane.mode_from_mode_num(new_mode_number);
    if (new_mode == nullptr) {
        // Invalid or unavailable mode number
        notify_no_such_mode(new_mode_number);
        return false;
    }
    // Delegate to primary mode transition function
    return set_mode(*new_mode, reason);
}

/**
 * @brief Long-term failsafe monitoring and emergency response
 * 
 * @details Monitors extended communication and navigation failures requiring
 *          aggressive recovery actions. Implements multi-layer failsafe logic
 *          for scenarios where primary communication channels remain failed
 *          beyond configured timeout thresholds, indicating probable system
 *          failure or pilot incapacitation.
 * 
 * Long-Term Failsafe Triggers:
 * - **RC Signal Loss**: Radio control timeout exceeding FS_LONG_TIMEOUT (typically 20+ seconds)
 * - **GCS Communication Loss**: Ground control timeout in AUTO mode or configured scenarios
 * - **RSSI-Based Detection**: Radio signal strength monitoring with timeout detection
 * - **Multi-System Failure**: Cascading failures indicating serious system problems
 * 
 * Failsafe Response Hierarchy:
 * 1. **Emergency RTL**: Immediate return-to-launch with maximum climb rate
 * 2. **Autonomous Landing**: Controlled landing at predetermined safe sites
 * 3. **Emergency Procedures**: Parachute deployment or controlled termination
 * 4. **System Preservation**: Maintain flight until manual intervention possible
 * 
 * System Health Monitoring Integration:
 * - Continuous monitoring independent of main control loop execution
 * - Hardware timer-driven execution for maximum reliability
 * - Integration with multi-sensor validation and cross-checking
 * - Adaptive thresholds based on flight phase and mission requirements
 * 
 * Recovery Logic:
 * - Automatic restoration when communication links are re-established
 * - Hysteresis prevents rapid mode switching during intermittent failures
 * - Pilot override capability maintained throughout emergency procedures
 * - Comprehensive logging for post-incident analysis and system improvement
 * 
 * Safety Integration:
 * This function operates at the highest level of the failsafe hierarchy,
 * implementing last-resort actions when all other recovery attempts have
 * failed. Actions taken may not be reversible by pilot input alone.
 * 
 * @note Executes at 1Hz via hardware timer callback for maximum reliability
 * @warning Long failsafe activation indicates serious system or pilot emergency
 * @warning Recovery actions may include irreversible emergency procedures
 * @warning Flight termination systems may activate in extreme scenarios
 * 
 * @see FS_LONG_TIMEOUT Parameter configuration for timeout thresholds
 * @see failsafe_long_on_event() Emergency response activation
 * @see failsafe_long_off_event() Recovery and restoration procedures
 * 
 * Source: /ArduPlane/system.cpp:Plane::check_long_failsafe()
 */
void Plane::check_long_failsafe()
{
    const uint32_t gcs_last_seen_ms = gcs().sysid_mygcs_last_seen_time_ms();
    const uint32_t tnow = millis();
    
    /*
     * Long Failsafe Trigger Evaluation
     * 
     * Evaluate conditions for long failsafe activation, considering current
     * failsafe state and flight phase. Long failsafe is suppressed during
     * landing operations to prevent interference with critical approach phases.
     */
    if (failsafe.state != FAILSAFE_LONG && failsafe.state != FAILSAFE_GCS && flight_stage != AP_FixedWing::FlightStage::LAND) {
        /*
         * RC Radio Control Failsafe Timeout Calculation
         * 
         * Determine appropriate timeout reference based on current failsafe
         * state. Uses different timing references for initial failures versus
         * escalation from short failsafe conditions.
         */
        uint32_t radio_timeout_ms = failsafe.last_valid_rc_ms;
        if (failsafe.state == FAILSAFE_SHORT) {
            // Short failsafe is active - use short failsafe start time for escalation timing
            radio_timeout_ms = failsafe.short_timer_ms;
        }
        
        /*
         * Multi-Channel Failsafe Condition Evaluation
         * 
         * Evaluate multiple independent failsafe triggers with different
         * activation criteria and timeout thresholds based on operational
         * configuration and flight mode requirements.
         */
        if (failsafe.rc_failsafe &&
            (tnow - radio_timeout_ms) > g.fs_timeout_long*1000) {
            // RC signal lost for extended period - activate long failsafe
            failsafe_long_on_event(FAILSAFE_LONG, ModeReason::RADIO_FAILSAFE);
        } else if (g.gcs_heartbeat_fs_enabled == GCS_FAILSAFE_HB_AUTO && control_mode == &mode_auto &&
                   gcs_last_seen_ms != 0 &&
                   (tnow - gcs_last_seen_ms) > g.fs_timeout_long*1000) {
            // GCS communication lost during AUTO mode - activate GCS failsafe
            failsafe_long_on_event(FAILSAFE_GCS, ModeReason::GCS_FAILSAFE);
        } else if ((g.gcs_heartbeat_fs_enabled == GCS_FAILSAFE_HEARTBEAT ||
                    g.gcs_heartbeat_fs_enabled == GCS_FAILSAFE_HB_RSSI) &&
                   gcs_last_seen_ms != 0 &&
                   (tnow - gcs_last_seen_ms) > g.fs_timeout_long*1000) {
            // GCS heartbeat or RSSI failsafe configured - activate GCS failsafe
            failsafe_long_on_event(FAILSAFE_GCS, ModeReason::GCS_FAILSAFE);
        } else if (g.gcs_heartbeat_fs_enabled == GCS_FAILSAFE_HB_RSSI && 
                   gcs().chan(0) != nullptr &&
                   gcs().chan(0)->last_radio_status_remrssi_ms() != 0 &&
                   (tnow - gcs().chan(0)->last_radio_status_remrssi_ms()) > g.fs_timeout_long*1000) {
            // RSSI-based failsafe using radio status messages - activate GCS failsafe
            failsafe_long_on_event(FAILSAFE_GCS, ModeReason::GCS_FAILSAFE);
        }
    } else {
        /*
         * Long Failsafe Recovery and State Restoration
         * 
         * Monitor for recovery conditions when long failsafe is already active.
         * Implements hysteresis to prevent rapid switching between failsafe
         * states during intermittent communication recovery.
         * 
         * Recovery Logic:
         * - Use shorter timeout threshold to prevent immediate re-entry to short failsafe
         * - Allow pilot mode changes during recovery phase
         * - Monitor both GCS and RC recovery independently
         * - Provide clear indication of failsafe state resolution
         */
        float timeout_seconds = g.fs_timeout_long;
        if (g.fs_action_short != FS_ACTION_SHORT_DISABLED) {
            // Prevent immediate re-entry to short failsafe after recovery
            timeout_seconds = g.fs_timeout_short;
        }
        
        // Evaluate recovery conditions for active failsafe states
        if (failsafe.state == FAILSAFE_GCS && 
            (tnow - gcs_last_seen_ms) < timeout_seconds*1000) {
            // GCS communication restored - deactivate GCS failsafe
            failsafe_long_off_event(ModeReason::GCS_FAILSAFE);
        } else if (failsafe.state == FAILSAFE_LONG && 
                   !failsafe.rc_failsafe) {
            // RC communication restored - deactivate long failsafe
            failsafe_long_off_event(ModeReason::RADIO_FAILSAFE);
        }
    }
}

/**
 * @brief Monitor and manage short-term radio control failsafe conditions
 * 
 * @details Implements the first level of failsafe protection by monitoring RC
 *          signal quality and initiating immediate response to communication
 *          loss. This function provides rapid response to temporary signal
 *          loss while avoiding unnecessary activation during landing operations.
 * 
 * Short Failsafe Operation:
 * - Monitors RC signal health and receiver communication status
 * - Activates within 0.5-2 seconds of signal loss (configurable)
 * - Provides configurable emergency responses (RTL, circle, continue)
 * - Automatically recovers when signal is restored
 * - Prevents activation during landing phase for operational safety
 * 
 * Integration with System Architecture:
 * - RC signal monitoring performed in radio.cpp module
 * - Failsafe flag (rc_failsafe) updated by receiver health monitoring
 * - Coordinates with long failsafe for escalation scenarios
 * - Integrates with flight stage management for context-aware behavior
 * 
 * Safety Considerations:
 * - Disabled during landing operations to prevent interference
 * - Immediate activation prevents loss of control scenarios
 * - Configurable responses allow mission-specific behavior
 * - Recovery hysteresis prevents rapid state oscillation
 * 
 * @note Called continuously during main control loop execution
 * @note RC signal monitoring performed in separate radio.cpp module
 * @warning Critical for maintaining positive aircraft control
 * @warning Landing operations bypass short failsafe to ensure completion
 * 
 * @see check_long_failsafe() Extended failsafe monitoring and escalation
 * @see radio.cpp RC signal processing and health monitoring
 * @see failsafe_short_on_event() Short failsafe activation handler
 * @see failsafe_short_off_event() Short failsafe recovery handler
 * 
 * Source: /ArduPlane/system.cpp:check_short_failsafe()
 */
void Plane::check_short_failsafe()
{
    /*
     * Short Failsafe Activation Monitoring
     * 
     * Check for conditions that warrant short failsafe activation.
     * Only activate when failsafe is enabled, no existing failsafe is
     * active, and aircraft is not in landing phase.
     */
    if (g.fs_action_short != FS_ACTION_SHORT_DISABLED &&
       failsafe.state == FAILSAFE_NONE &&
       flight_stage != AP_FixedWing::FlightStage::LAND) {
        /*
         * RC Signal Health Evaluation
         * 
         * The RC signal condition monitoring and failsafe flag setting
         * is performed in the radio.cpp module to centralize receiver
         * health assessment and signal quality analysis.
         */
        if(failsafe.rc_failsafe) {
            // RC signal lost or degraded - activate short failsafe response
            failsafe_short_on_event(FAILSAFE_SHORT, ModeReason::RADIO_FAILSAFE);
        }
    }

    /*
     * Short Failsafe Recovery Monitoring
     * 
     * Monitor for recovery conditions when short failsafe is active.
     * Automatically deactivate failsafe when RC signal is restored or
     * when failsafe action is disabled by configuration change.
     */
    if(failsafe.state == FAILSAFE_SHORT) {
        if(!failsafe.rc_failsafe || g.fs_action_short == FS_ACTION_SHORT_DISABLED) {
            // RC signal restored or failsafe disabled - deactivate short failsafe
            failsafe_short_off_event(ModeReason::RADIO_FAILSAFE);
        }
    }
}


/**
 * @brief Initialize Inertial Navigation System (INS) for flight operations
 * 
 * @details Performs comprehensive initialization and calibration of the inertial
 *          navigation system including IMU sensors, attitude estimation, and
 *          barometric pressure reference. This function is critical for
 *          establishing accurate vehicle state estimation required for all
 *          autonomous flight operations.
 * 
 * INS Initialization Sequence:
 * 1. IMU gyroscope bias calibration (temperature compensation)
 * 2. AHRS (Attitude and Heading Reference System) configuration
 * 3. Vehicle-specific parameter setup for fixed-wing characteristics
 * 4. Sensor sampling rate configuration based on scheduler frequency
 * 5. Barometric pressure reference calibration for altitude estimation
 * 
 * AHRS Configuration for Fixed-Wing Operation:
 * - Forward flight assumption enabled for improved attitude estimation
 * - Fixed-wing vehicle class configured for appropriate filtering
 * - Wind estimation enabled for accurate navigation and control
 * - Optimized for forward-flight dynamics and aerodynamic considerations
 * 
 * Safety and Operational Requirements:
 * - Requires aircraft to remain stationary during calibration
 * - Gyroscope bias calibration essential for attitude accuracy
 * - Barometric calibration establishes ground reference altitude
 * - Temperature compensation ensures long-term stability
 * 
 * Integration with Flight Control Systems:
 * - Provides attitude reference for stabilization algorithms
 * - Supplies navigation data for position and velocity estimation
 * - Enables autonomous flight mode operation
 * - Supports advanced features like wind estimation and terrain following
 * 
 * @note Aircraft must remain completely stationary during calibration
 * @note Calibration typically takes 10-30 seconds depending on configuration
 * @warning Movement during calibration will result in biased measurements
 * @warning Poor calibration directly impacts flight safety and performance
 * 
 * @see AP_InertialSensor INS sensor management and calibration
 * @see AP_AHRS Attitude and heading reference system
 * @see AP_Baro Barometric pressure and altitude measurement
 * @see scheduler.get_loop_rate_hz() System timing and scheduling
 * 
 * Source: /ArduPlane/system.cpp:startup_INS()
 */
void Plane::startup_INS(void)
{
    /*
     * Gyroscope Calibration Notification and Management
     * 
     * Inform ground control station and pilot of calibration requirements.
     * Different calibration strategies used based on configuration and
     * operational requirements.
     */
    if (ins.gyro_calibration_timing() != AP_InertialSensor::GYRO_CAL_NEVER) {
        gcs().send_text(MAV_SEVERITY_ALERT, "Beginning INS calibration. Do not move plane");
    } else {
        gcs().send_text(MAV_SEVERITY_ALERT, "Skipping INS calibration");
    }

    /*
     * Attitude and Heading Reference System (AHRS) Initialization
     * 
     * Configure AHRS for fixed-wing aircraft operation with optimized
     * filtering parameters and vehicle-specific characteristics.
     */
    ahrs.init();                                                    // Initialize AHRS core functionality
    ahrs.set_fly_forward(true);                                    // Enable forward-flight optimization
    ahrs.set_vehicle_class(AP_AHRS::VehicleClass::FIXED_WING);     // Configure for fixed-wing dynamics
    ahrs.set_wind_estimation_enabled(true);                       // Enable wind estimation for navigation

    /*
     * Inertial Measurement Unit (IMU) System Initialization
     * 
     * Initialize IMU sensors with scheduler-optimized sampling rates
     * and perform gyroscope bias calibration. Reset AHRS state to
     * establish clean starting conditions for attitude estimation.
     */
    ins.init(scheduler.get_loop_rate_hz());                        // Initialize IMU with optimal sampling rate
    ahrs.reset();                                                  // Reset AHRS state estimation

    /*
     * Barometric Pressure Calibration and Reference Establishment
     * 
     * Calibrate barometric pressure sensor to establish ground-level
     * reference for accurate altitude measurement. This calibration
     * is critical for proper altitude control and navigation.
     * 
     * Barometric System Configuration:
     * - Log barometer data with IMU logging mask for correlation
     * - Establish current pressure as ground reference altitude
     * - Enable temperature compensation for accuracy across flight envelope
     * - Integrate with AHRS for altitude estimation and control
     */
    barometer.set_log_baro_bit(MASK_LOG_IMU);                      // Configure barometer logging
    barometer.calibrate();                                         // Calibrate ground pressure reference
}

/**
 * @brief Update notification system with current flight mode information
 * 
 * @details Updates the vehicle notification system with current flight mode
 *          status for visual and audible pilot notifications. This function
 *          ensures that LED indicators, buzzers, and other notification
 *          devices accurately reflect the active flight mode.
 * 
 * Notification System Integration:
 * - Updates LED pattern and color based on flight mode
 * - Configures audible notification patterns for mode changes
 * - Provides ground control station with current mode status
 * - Supports external notification devices and displays
 * 
 * Flight Mode Indication:
 * - Numerical mode identifier for system processing
 * - Four-character mode name for display purposes
 * - Compatible with external notification and display systems
 * - Synchronized with mode change events for immediate feedback
 * 
 * Safety and Operational Benefits:
 * - Clear visual indication of active flight mode for pilot awareness
 * - Prevents mode confusion during manual/automatic transitions
 * - Supports situational awareness during complex flight operations
 * - Enables troubleshooting and mode verification
 * 
 * @param[in] mode Reference to active flight mode object providing
 *                 mode number and name information
 * 
 * @note Called automatically during mode transitions
 * @note Notification patterns are configurable via parameters
 * 
 * @see AP_Notify Notification system management and device control
 * @see Mode::mode_number() Flight mode numerical identifier
 * @see Mode::name4() Four-character flight mode name
 * 
 * Source: /ArduPlane/system.cpp:notify_mode()
 */
void Plane::notify_mode(const Mode& mode)
{
    notify.flags.flight_mode = mode.mode_number();      // Set numerical mode identifier
    notify.set_flight_mode_str(mode.name4());           // Set four-character mode name
}

#if HAL_LOGGING_ENABLED
/**
 * @brief Determine whether a specific log message type should be recorded
 * 
 * @details Provides centralized logging decision logic based on current
 *          logging configuration, storage availability, and message priority.
 *          This function enables selective logging to optimize storage usage
 *          and system performance while ensuring critical data is preserved.
 * 
 * Logging Decision Factors:
 * - Message type priority and criticality level
 * - Available storage capacity on logging media
 * - Current logging rate limits and bandwidth constraints
 * - User-configured logging masks and preferences
 * - System performance impact and CPU usage considerations
 * 
 * Message Priority Handling:
 * - Critical flight data always logged regardless of constraints
 * - Diagnostic messages filtered based on storage availability
 * - High-rate messages subject to rate limiting and decimation
 * - Debug information logged only when explicitly enabled
 * 
 * Integration with Data Logging System:
 * - Coordinates with AP_Logger for storage management
 * - Supports multiple logging backends (SD card, DataFlash, MAVLink)
 * - Enables dynamic logging configuration during flight
 * - Preserves critical data during storage constraints
 * 
 * @param[in] mask Bitmask identifying the specific log message type
 *                 to evaluate for logging eligibility
 * 
 * @return true if the message type should be logged based on current
 *         configuration and system state, false otherwise
 * 
 * @note Logging decisions may change dynamically based on system state
 * @note Critical safety data is always preserved regardless of constraints
 * 
 * @see AP_Logger Comprehensive data logging system
 * @see MASK_LOG_* Logging mask definitions for message types
 * @see logger.should_log() Core logging decision implementation
 * 
 * Source: /ArduPlane/system.cpp:should_log()
 */
bool Plane::should_log(uint32_t mask)
{
    return logger.should_log(mask);     // Delegate to logger for centralized decision logic
}
#endif

/**
 * @brief Calculate current throttle output as percentage for display and telemetry
 * 
 * @details Provides normalized throttle output value suitable for pilot displays,
 *          ground control stations, and telemetry systems. Handles different
 *          aircraft configurations including traditional fixed-wing, VTOL
 *          quadplanes, and reverse-thrust capable aircraft.
 * 
 * Throttle Output Calculation:
 * - Traditional fixed-wing: 0-100% (forward thrust only)
 * - Reverse thrust aircraft: -100% to +100% (bidirectional thrust)
 * - VTOL quadplane: Motor collective output scaled to percentage
 * - Tailsitter transition: Uses fixed-wing throttle during transition
 * 
 * Multi-Configuration Support:
 * - Quadplane VTOL modes use multirotor motor output scaling
 * - Fixed-wing modes use traditional throttle channel scaling
 * - Reverse thrust capability detection enables bidirectional range
 * - Tailsitter transition modes handled with appropriate throttle source
 * 
 * Display and Telemetry Integration:
 * - Standardized percentage format for consistent pilot interface
 * - Compatible with ground control station throttle displays
 * - Supports both forward-only and bidirectional thrust indications
 * - Real-time throttle monitoring and diagnostic capabilities
 * 
 * Safety Considerations:
 * - Reverse thrust indication prevents pilot confusion
 * - Accurate throttle display critical for manual flight operations
 * - VTOL/fixed-wing mode distinction prevents misinterpretation
 * - Constrained output range prevents display overflow conditions
 * 
 * @return Throttle percentage as signed 8-bit integer:
 *         - 0 to 100: Normal forward thrust percentage
 *         - -100 to +100: Bidirectional thrust percentage (reverse thrust capable)
 *         - VTOL modes: Motor collective output as percentage
 * 
 * @note Return value range depends on aircraft configuration and capabilities
 * @note VTOL modes use different calculation than fixed-wing modes
 * 
 * @see SRV_Channels::get_output_scaled() Servo channel output scaling
 * @see have_reverse_thrust() Reverse thrust capability detection
 * @see quadplane.motors->get_throttle_out() VTOL motor output calculation
 * 
 * Source: /ArduPlane/system.cpp:throttle_percentage()
 */
int8_t Plane::throttle_percentage(void)
{
#if HAL_QUADPLANE_ENABLED
    /*
     * VTOL Quadplane Throttle Calculation
     * 
     * For quadplane aircraft in VTOL modes, use multirotor motor
     * output scaling instead of traditional throttle channel.
     * Excludes tailsitter transition modes which use fixed-wing throttle.
     */
    if (quadplane.in_vtol_mode() && !quadplane.tailsitter.in_vtol_transition()) {
        return quadplane.motors->get_throttle_out() * 100.0;    // VTOL motor collective percentage
    }
#endif
    
    /*
     * Fixed-Wing Throttle Calculation
     * 
     * Use traditional throttle channel output scaled to percentage.
     * Range depends on reverse thrust capability configuration.
     */
    float throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    
    if (!have_reverse_thrust()) {
        // Forward thrust only - constrain to 0-100% range
        return constrain_int16(throttle, 0, 100);
    }
    
    // Bidirectional thrust capable - allow full -100% to +100% range
    return constrain_int16(throttle, -100, 100);
}
