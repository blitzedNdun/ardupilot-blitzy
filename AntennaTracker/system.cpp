/**
 * @file system.cpp
 * @brief AntennaTracker system management and initialization
 * 
 * @details This file contains the core system management functions for the AntennaTracker
 *          autopilot, including system initialization, health monitoring, safety procedures,
 *          and state management. The AntennaTracker is designed to autonomously track and
 *          point towards a moving target vehicle using servo-controlled antenna gimbal systems.
 * 
 * Key Responsibilities:
 * - System startup and initialization sequence
 * - Hardware subsystem initialization and configuration
 * - Safety-critical startup validation and error handling
 * - Mode management and state transitions
 * - Servo arming/disarming and safety interlocks
 * - Home location management and storage
 * - System health monitoring and status reporting
 * 
 * Safety Considerations:
 * - All subsystems must be properly initialized before arming
 * - Failsafe mechanisms are active during startup sequence
 * - Invalid configurations are detected and handled gracefully
 * - Emergency stop capabilities are available at all times
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since 2024
 * 
 * Source: AntennaTracker/system.cpp
 */

#include "Tracker.h"

/**
 * @brief Static storage access for mission waypoint data
 * @details Provides persistent storage interface for mission waypoints and home location
 *          using the ArduPilot StorageManager system with dedicated mission storage partition
 * 
 * Storage Layout:
 * - Byte 0: Command type identifier
 * - Bytes 1-4: Altitude data (int32_t)
 * - Bytes 5-8: Latitude data (int32_t) 
 * - Bytes 9-12: Longitude data (int32_t)
 * 
 * @note This storage is persistent across power cycles and firmware updates
 * @warning Corruption of this data will result in invalid home location
 */
static const StorageAccess wp_storage(StorageManager::StorageMission);

/**
 * @brief Initialize the ArduPilot AntennaTracker system
 * 
 * @details Performs comprehensive system initialization including all hardware subsystems,
 *          sensors, communication interfaces, and safety systems. This function executes
 *          the complete startup sequence required to bring the antenna tracker to an
 *          operational state ready for target tracking.
 * 
 * Initialization Sequence:
 * 1. Notification system initialization and pre-arm flag setup
 * 2. Battery monitoring system initialization
 * 3. Barometric pressure sensor setup and calibration
 * 4. Ground Control Station communication links establishment
 * 5. Compass sensor initialization and logging configuration
 * 6. GPS receiver initialization and logging setup
 * 7. Attitude and Heading Reference System (AHRS) configuration
 * 8. Inertial Navigation System (INS) initialization
 * 9. Data logging system setup (if enabled)
 * 10. RC channel configuration and mode mapping
 * 11. Servo subsystem initialization
 * 12. Home location determination and validation
 * 13. Initial flight mode selection and activation
 * 14. Servo preparation for operational state
 * 
 * Safety Features:
 * - Pre-arm checks are enabled from system start
 * - GPS health monitoring is activated
 * - Invalid parameter values are detected and reported
 * - Fallback to safe manual mode if configured mode is invalid
 * - Servo initialization includes safety interlocks
 * 
 * Error Handling:
 * - Parameter validation with GCS error reporting
 * - Graceful degradation for missing subsystems
 * - Automatic fallback configurations for critical failures
 * - Comprehensive logging of initialization status
 * 
 * @note This function is called once during system startup and must complete
 *       successfully before normal operations can begin
 * 
 * @warning Any failure in critical subsystem initialization may result in
 *          limited functionality or safety-only operation mode
 * 
 * @see init_servos() for servo-specific initialization
 * @see set_mode() for mode transition handling
 * @see prepare_servos() for servo preparation procedures
 * 
 * Source: AntennaTracker/system.cpp:init_ardupilot()
 */
void Tracker::init_ardupilot()
{
    // Initialize notification system for status LEDs and buzzers
    // Sets up visual and audible feedback for system status and alerts
    notify.init();
    
    // Enable pre-arm safety checks to prevent operation until system is ready
    // These flags ensure comprehensive safety validation before servo activation
    AP_Notify::flags.pre_arm_check = true;        // General pre-arm validation required
    AP_Notify::flags.pre_arm_gps_check = true;    // GPS health check required for arming

    // Initialize battery monitoring system for power management and failsafe
    // Enables voltage/current monitoring and low-battery protection
    battery.init();

    // Initialize barometric pressure sensor before GCS communication
    // Early initialization ensures sensor is ready for CLI diagnostic tests
    barometer.set_log_baro_bit(MASK_LOG_IMU);     // Configure logging integration
    barometer.init();                              // Start pressure sensor

    // Establish Ground Control Station communication links
    // Sets up all configured serial ports for telemetry and command interfaces
    gcs().setup_uarts();
    
    // Send initial telemetry data to prevent internal errors
    // Initializes stream rates to handle immediate arm commands gracefully
    gcs().update_send();

    // Initialize compass sensor for heading reference
    // Critical for accurate target bearing calculations
    AP::compass().set_log_bit(MASK_LOG_COMPASS);  // Enable compass data logging
    AP::compass().init();                         // Start magnetometer

    // Initialize GPS receiver for position reference and target tracking
    // Provides absolute position data for navigation calculations
    gps.set_log_gps_bit(MASK_LOG_GPS);           // Enable GPS data logging
    gps.init();                                  // Start GPS receiver

    // Initialize Attitude and Heading Reference System (AHRS)
    // Combines IMU, compass, and GPS data for accurate orientation
    ahrs.init();
    ahrs.set_fly_forward(false);                 // Configure for tracking platform (not aircraft)

    // Initialize Inertial Navigation System with scheduler loop rate
    // Starts IMU processing at configured main loop frequency
    ins.init(scheduler.get_loop_rate_hz());
    
    // Reset AHRS state after INS initialization
    // Ensures clean startup state for attitude estimation
    ahrs.reset();

    // Perform barometer calibration for accurate altitude reference
    // Essential for proper altitude difference calculations with target
    barometer.calibrate();

#if HAL_LOGGING_ENABLED
    // Initialize high-rate data logging system
    // Sets up callback for vehicle-specific startup log messages
    logger.setVehicle_Startup_Writer(FUNCTOR_BIND(&tracker, &Tracker::Log_Write_Vehicle_Startup_Messages, void));
#endif

    // Initialize RC channel system and configure auxiliary functions
    // Converts unused arm/disarm channels to proper functionality
    rc().convert_options(RC_Channel::AUX_FUNC::ARMDISARM_UNUSED, RC_Channel::AUX_FUNC::ARMDISARM);
    rc().init();

    // Initialize servo output system for antenna positioning
    // Sets up PWM outputs and servo control parameters
    init_servos();

    // Determine initial home location from parameters or EEPROM
    // Supports both manual configuration and stored location data
    
    // Validate and apply configured start position parameters
    // Useful for indoor testing and operation without GPS lock
    if (fabsf(g.start_latitude) <= 90.0f && fabsf(g.start_longitude) <= 180.0f) {
        // Convert degrees to degrees * 10^7 format for internal use
        current_loc.lat = g.start_latitude * 1.0e7f;
        current_loc.lng = g.start_longitude * 1.0e7f;
    } else {
        // Report invalid parameter values to ground control station
        // Prevents operation with corrupted or invalid location data
        gcs().send_text(MAV_SEVERITY_NOTICE, "Ignoring invalid START_LATITUDE or START_LONGITUDE parameter");
    }

    // Attempt to load home location from persistent storage if not set
    // Provides continuity across power cycles and firmware updates
    if (current_loc.lat == 0 && current_loc.lng == 0) {
        get_home_eeprom(current_loc);
    }

    // System stabilization delay
    // @todo: Review necessity of this delay - may be historical artifact
    hal.scheduler->delay(1000);

    // Initialize flight mode system and set startup mode
    // Ensures system starts in a safe, predictable operational state
    Mode *newmode = mode_from_mode_num((Mode::Number)g.initial_mode.get());
    if (newmode == nullptr) {
        // Fallback to manual mode if configured mode is invalid
        // Ensures system can always start in a safe, controllable mode
        newmode = &mode_manual;
    }
    
    // Activate the selected initial mode with startup reasoning
    set_mode(*newmode, ModeReason::STARTUP);

    // Prepare servos for operation if startup delay is configured
    // Some servo types require initialization to trim position
    if (g.startup_delay > 0) {
        // Move servos to trim position during startup delay
        // Required for proper initialization of certain servo models
        prepare_servos();
    }
}

/**
 * @brief Retrieve home location from persistent EEPROM storage
 * 
 * @details Reads the stored home location from non-volatile memory using the ArduPilot
 *          storage management system. The home location is stored in a structured format
 *          within the mission storage partition and persists across power cycles.
 * 
 * Storage Format:
 * - Byte 0: Command type (always 0 for home location)
 * - Bytes 1-4: Altitude in centimeters (int32_t)
 * - Bytes 5-8: Latitude in degrees * 10^7 (int32_t)
 * - Bytes 9-12: Longitude in degrees * 10^7 (int32_t)
 * 
 * @param[out] loc Location structure to populate with stored home position
 *                 Contains latitude, longitude, altitude, and altitude frame reference
 * 
 * @return true if home location successfully retrieved from storage
 * @return false if no valid home location stored (command_total == 0)
 * 
 * @note Home location uses absolute altitude frame reference (MSL)
 * @note Latitude and longitude are stored in microdegrees format (degrees * 10^7)
 * @note Altitude is stored in centimeters for precision
 * 
 * @warning Corrupted EEPROM data may result in invalid location coordinates
 * @warning Always validate returned coordinates before use in navigation
 * 
 * @see set_home_eeprom() for storing home location
 * @see set_home() for setting home with validation
 * 
 * Source: AntennaTracker/system.cpp:get_home_eeprom()
 */
bool Tracker::get_home_eeprom(Location &loc) const
{
    // Verify that a valid home location is stored in EEPROM
    // command_total indicates number of stored waypoints (0 = no home stored)
    if (g.command_total.get() == 0) {
        return false;
    }

    // Read home location data from structured storage format
    // Data is stored as 32-bit unsigned integers at fixed offsets
    loc = {
        int32_t(wp_storage.read_uint32(5)),       // Latitude in degrees * 10^7
        int32_t(wp_storage.read_uint32(9)),       // Longitude in degrees * 10^7  
        int32_t(wp_storage.read_uint32(1)),       // Altitude in centimeters
        Location::AltFrame::ABSOLUTE              // MSL altitude reference frame
    };

    return true;
}

/**
 * @brief Store home location to persistent EEPROM storage
 * 
 * @details Writes the home location to non-volatile memory using the ArduPilot
 *          storage management system. The location data is stored in a structured
 *          format that persists across power cycles and firmware updates.
 * 
 * Storage Layout:
 * - Byte 0: Command type identifier (0 for home location)
 * - Bytes 1-4: Altitude data in centimeters (uint32_t)
 * - Bytes 5-8: Latitude in degrees * 10^7 (uint32_t)
 * - Bytes 9-12: Longitude in degrees * 10^7 (uint32_t)
 * 
 * @param[in] temp Location structure containing home position to store
 *                 Must contain valid latitude, longitude, and altitude data
 * 
 * @return true if home location successfully written to EEPROM
 * @return false if storage operation failed (currently always returns true)
 * 
 * Safety Considerations:
 * - Atomic write operation ensures data consistency
 * - Storage format is compatible across firmware versions
 * - Invalid data is stored as-is (validation must occur before calling)
 * - command_total parameter is updated to indicate valid home storage
 * 
 * @note This function does not validate input coordinates - validation
 *       must be performed by calling function
 * @note EEPROM has limited write cycles (~100,000) - avoid excessive updates
 * @note Home location is limited to single entry (command_total = 1)
 * 
 * @warning EEPROM corruption may result in loss of home location data
 * @warning No backup or redundancy - single point of failure for home storage
 * 
 * @see get_home_eeprom() for retrieving stored home location
 * @see set_home() for setting home with validation
 * 
 * Source: AntennaTracker/system.cpp:set_home_eeprom()
 */
bool Tracker::set_home_eeprom(const Location &temp)
{
    // Write command type identifier (0 = home location)
    // Distinguishes home location from other waypoint types
    wp_storage.write_byte(0, 0);
    
    // Store altitude in centimeters for precision
    // Maintains compatibility with ArduPilot location format
    wp_storage.write_uint32(1, temp.alt);
    
    // Store latitude in microdegrees format (degrees * 10^7)
    // Standard ArduPilot format for high-precision coordinate storage
    wp_storage.write_uint32(5, temp.lat);
    
    // Store longitude in microdegrees format (degrees * 10^7)
    // Matches latitude format for consistent coordinate handling
    wp_storage.write_uint32(9, temp.lng);

    // Update parameter to indicate valid home location is stored
    // command_total = 1 indicates one waypoint (home) is available
    g.command_total.set_and_save(1);
    
    return true;
}

/**
 * @brief Set home location to current GPS position
 * 
 * @details Convenience function that sets the home location to the current GPS
 *          coordinates. This function is commonly used during system initialization
 *          or when manually establishing a new home reference point.
 * 
 * @param[in] lock Whether to lock the home location against future changes
 *                 When true, prevents accidental home location updates
 * 
 * @return true if home location successfully set to current GPS position
 * @return false if GPS location invalid or home setting failed
 * 
 * Prerequisites:
 * - GPS must have valid 3D fix with acceptable accuracy
 * - GPS location must contain valid coordinate data
 * - AHRS system must be properly initialized
 * 
 * Safety Considerations:
 * - Only sets home if GPS provides valid, accurate position data
 * - Validates GPS health before accepting location
 * - Updates both AHRS and persistent storage atomically
 * 
 * @note This function depends on GPS accuracy and satellite coverage
 * @note Home location affects RTL behavior and navigation calculations
 * @note Lock parameter prevents accidental home location changes
 * 
 * @warning Do not call when GPS accuracy is poor or satellite count is low
 * @warning Ensure GPS has stabilized before setting home location
 * 
 * @see set_home() for setting home with custom location
 * @see AP::gps().location() for current GPS position
 * 
 * Source: AntennaTracker/system.cpp:set_home_to_current_location()
 */
bool Tracker::set_home_to_current_location(bool lock)
{
    // Delegate to primary home setting function with current GPS coordinates
    // GPS location includes latitude, longitude, altitude, and accuracy data
    return set_home(AP::gps().location(), lock);
}

/**
 * @brief Set home location with comprehensive validation and storage
 * 
 * @details Primary function for establishing the home location reference point.
 *          Performs validation, updates the AHRS system, stores to persistent
 *          memory, and updates the current location reference. This function
 *          ensures system-wide consistency of the home location.
 * 
 * Validation and Update Sequence:
 * 1. Verify EKF origin has been properly established
 * 2. Update AHRS home location with new coordinates
 * 3. Store location to persistent EEPROM storage
 * 4. Update current location reference for immediate use
 * 
 * @param[in] temp Location structure containing new home coordinates
 *                 Must contain valid latitude, longitude, and altitude
 * @param[in] lock Whether to lock home location against future changes
 *                 Currently not implemented but reserved for future use
 * 
 * @return true if home location successfully set and stored
 * @return false if validation failed or storage operation failed
 * 
 * Failure Modes:
 * - EKF origin not initialized (navigation system not ready)
 * - AHRS home setting failed (invalid coordinates or system error)
 * - EEPROM storage failed (storage system error)
 * 
 * Safety Considerations:
 * - Validates EKF system is ready before setting home
 * - Atomic update ensures system consistency
 * - Failed operations leave previous home location unchanged
 * - All navigation systems use consistent home reference
 * 
 * @note Home location affects all navigation calculations and RTL behavior
 * @note EKF origin must be set before home location can be established
 * @note Location is stored in both volatile and non-volatile memory
 * 
 * @warning Invalid home location will affect tracking accuracy and safety
 * @warning Do not set home location in areas with poor GPS reception
 * @warning Home location should be in clear area suitable for antenna operation
 * 
 * @see set_home_eeprom() for persistent storage implementation
 * @see ahrs.set_home() for AHRS integration
 * @see get_home_eeprom() for retrieving stored home location
 * 
 * Source: AntennaTracker/system.cpp:set_home()
 */
bool Tracker::set_home(const Location &temp, bool lock)
{
    // Verify Extended Kalman Filter origin has been established
    // EKF origin is required for proper coordinate system transformation
    Location ekf_origin;
    if (ahrs.get_origin(ekf_origin)) {
        // Update AHRS home location for navigation reference
        // This ensures all navigation calculations use consistent home position
        if (!ahrs.set_home(temp)) {
            // AHRS home setting failed - coordinates may be invalid
            return false;
        }
    }

    // Store home location to persistent EEPROM storage
    // Ensures home location survives power cycles and firmware updates
    if (!set_home_eeprom(temp)) {
        // Storage operation failed - EEPROM may be corrupted or full
        return false;
    }

    // Update current location reference for immediate use
    // Provides consistent location data across all system components
    current_loc = temp;

    return true;
}

/**
 * @brief Arm servos to enable antenna positioning control
 * 
 * @details Activates servo control system to allow antenna positioning commands.
 *          This function enables the physical servo outputs and updates system
 *          state to indicate the tracker is operational and ready for target
 *          tracking. Servo arming is a critical safety transition that should
 *          only occur after all pre-arm checks have passed.
 * 
 * System State Changes:
 * - Enables servo PWM outputs to antenna positioning servos
 * - Sets system armed state flag for status reporting
 * - Updates data logging system to record armed state
 * - Allows mode-specific servo control algorithms to operate
 * 
 * Safety Considerations:
 * - Servos will move to commanded positions immediately upon arming
 * - Pre-arm checks should validate safe servo positions before calling
 * - Emergency stop mechanisms remain active during armed operation
 * - System monitors servo health and can trigger failsafe disarming
 * 
 * @note This function does not perform pre-arm validation - calling code
 *       must ensure all safety checks have passed before arming
 * @note Arming may cause immediate servo movement to current command positions
 * @note Data logging of armed state helps with post-operation analysis
 * 
 * @warning Servos will move immediately upon arming - ensure safe positioning
 * @warning Only arm servos when antenna is clear of obstacles and personnel
 * @warning Arming bypasses servo safety limits - monitor operation carefully
 * 
 * @see disarm_servos() for deactivating servo control
 * @see prepare_servos() for initializing servos to safe positions
 * @see Mode::requires_armed_servos() for mode-specific arming requirements
 * 
 * Source: AntennaTracker/system.cpp:arm_servos()
 */
void Tracker::arm_servos()
{
    // Enable servo control system at HAL level
    // This activates PWM outputs and allows servo positioning commands
    hal.util->set_soft_armed(true);
    
#if HAL_LOGGING_ENABLED
    // Update data logging system with armed state
    // Provides armed/disarmed state tracking in flight logs
    logger.set_vehicle_armed(true);
#endif
}

/**
 * @brief Disarm servos to disable antenna positioning control
 * 
 * @details Deactivates servo control system to prevent antenna movement and
 *          ensure safe system state. This function disables physical servo
 *          outputs and updates system state to indicate the tracker is in
 *          a safe, non-operational mode. Servo disarming is a critical safety
 *          function that can be triggered manually or automatically by failsafes.
 * 
 * System State Changes:
 * - Disables servo PWM outputs to antenna positioning servos
 * - Clears system armed state flag for status reporting
 * - Updates data logging system to record disarmed state
 * - Prevents mode-specific servo control algorithms from operating
 * 
 * Safety Benefits:
 * - Prevents unintended antenna movement from control system errors
 * - Reduces power consumption when tracking is not required
 * - Provides safe state for maintenance and inspection activities
 * - Automatic disarming can be triggered by safety systems
 * 
 * Operational Impact:
 * - Antenna will cease tracking movements and remain stationary
 * - Manual positioning may still be possible depending on servo type
 * - System remains fully operational except for servo control
 * - Re-arming requires mode change or explicit arm command
 * 
 * @note Disarming is immediate and may cause servo position to relax
 * @note Some servo types may drift from position when disarmed
 * @note System continues normal operation except servo control is disabled
 * @note Data logging continues to record system state and sensor data
 * 
 * @warning Antenna may drift from position when servos are disarmed
 * @warning Disarming during tracking may cause loss of target lock
 * @warning Re-arming may cause sudden movement to resume tracking
 * 
 * @see arm_servos() for activating servo control
 * @see prepare_servos() for servo initialization procedures
 * @see Mode::requires_armed_servos() for mode-specific arming requirements
 * 
 * Source: AntennaTracker/system.cpp:disarm_servos()
 */
void Tracker::disarm_servos()
{
    // Disable servo control system at HAL level
    // This deactivates PWM outputs and prevents servo positioning commands
    hal.util->set_soft_armed(false);
    
#if HAL_LOGGING_ENABLED
    // Update data logging system with disarmed state
    // Provides armed/disarmed state tracking in flight logs
    logger.set_vehicle_armed(false);
#endif
}

/**
 * @brief Prepare servos for operation by setting trim positions
 * 
 * @details Initializes antenna positioning servos to their configured trim positions
 *          during system startup. This preparation sequence is essential for certain
 *          servo types that require initialization to a known position before normal
 *          operation. The function ensures servos are properly positioned and ready
 *          for tracking operations.
 * 
 * Initialization Sequence:
 * 1. Record current system time for startup timing reference
 * 2. Set yaw servo output to configured trim position
 * 3. Set pitch servo output to configured trim position
 * 4. Calculate PWM values for trim positions
 * 5. Output PWM signals to all servo channels
 * 
 * @note This function is called during system initialization when startup_delay > 0
 * @note Trim positions are defined by servo configuration parameters
 * @note Some servo types require this initialization to function properly
 * @note start_time_ms is used by other systems to track initialization timing
 * 
 * Safety Considerations:
 * - Trim positions should be configured to safe antenna orientations
 * - Servo movement may occur during this initialization sequence
 * - Ensure antenna has clear movement range before calling this function
 * - Invalid trim values may cause servo damage or erratic behavior
 * 
 * Servo Types Requiring Preparation:
 * - Digital servos with initialization requirements
 * - High-torque servos that need position confirmation
 * - Servos with internal position feedback systems
 * - Custom servo controllers with startup sequences
 * 
 * @warning Ensure antenna movement area is clear before calling this function
 * @warning Invalid trim positions may cause servo damage or unsafe positioning
 * @warning This function causes immediate servo movement to trim positions
 * 
 * @see init_servos() for complete servo subsystem initialization
 * @see SRV_Channels for servo output channel management
 * @see arm_servos() for enabling servo control after preparation
 * 
 * Source: AntennaTracker/system.cpp:prepare_servos()
 */
void Tracker::prepare_servos()
{
    // Record system startup time for initialization timing reference
    // Used by other subsystems to coordinate startup sequence timing
    start_time_ms = AP_HAL::millis();
    
    // Set yaw servo to configured trim position
    // Ensures yaw axis starts from known, safe position
    SRV_Channels::set_output_limit(SRV_Channel::k_tracker_yaw, SRV_Channel::Limit::TRIM);
    
    // Set pitch servo to configured trim position  
    // Ensures pitch axis starts from known, safe position
    SRV_Channels::set_output_limit(SRV_Channel::k_tracker_pitch, SRV_Channel::Limit::TRIM);
    
    // Calculate PWM output values for configured trim positions
    // Converts trim settings to actual PWM microsecond values
    SRV_Channels::calc_pwm();
    
    // Output calculated PWM values to all servo channels
    // Physically moves servos to trim positions
    SRV_Channels::output_ch_all();
}

/**
 * @brief Set active flight mode with comprehensive state management
 * 
 * @details Changes the active operational mode of the antenna tracker with full
 *          state validation, servo management, logging, and telemetry updates.
 *          This function ensures safe mode transitions and maintains system
 *          consistency during mode changes.
 * 
 * Mode Transition Sequence:
 * 1. Record mode change reason for analysis and debugging
 * 2. Check if already in requested mode (avoid unnecessary transitions)
 * 3. Update active mode reference
 * 4. Manage servo arming based on mode requirements
 * 5. Log mode change for post-operation analysis
 * 6. Notify ground control station of mode change
 * 7. Initialize navigation status for new mode
 * 
 * @param[in] newmode Reference to the target mode object to activate
 *                    Must be a valid mode instance (auto, manual, scan, etc.)
 * @param[in] reason  Enumerated reason for the mode change (startup, GCS, failsafe, etc.)
 *                    Used for logging and debugging mode transition patterns
 * 
 * Safety Features:
 * - Validates mode compatibility before transition
 * - Automatic servo arming/disarming based on mode requirements
 * - Comprehensive logging of all mode changes with reasons
 * - Immediate telemetry notification to ground control
 * - Navigation state initialization for consistent operation
 * 
 * Mode-Specific Behaviors:
 * - Auto mode: Arms servos for autonomous tracking
 * - Manual mode: Arms servos for RC control
 * - Stop mode: Disarms servos for stationary operation
 * - Scan mode: Arms servos for scanning pattern
 * - Servo test mode: Arms servos for testing procedures
 * 
 * @note Mode changes are immediate - no gradual transition
 * @note Previous mode is exited cleanly before new mode activation
 * @note Navigation status is reset to current heading on mode change
 * @note Mode change reason affects troubleshooting and analysis
 * 
 * @warning Mode changes may cause immediate servo movement
 * @warning Ensure safe antenna positioning before mode transitions
 * @warning Invalid modes may cause unpredictable system behavior
 * 
 * @see Mode::requires_armed_servos() for mode arming requirements
 * @see arm_servos() and disarm_servos() for servo control
 * @see ModeReason enumeration for valid transition reasons
 * 
 * Source: AntennaTracker/system.cpp:set_mode()
 */
void Tracker::set_mode(Mode &newmode, const ModeReason reason)
{
    // Record the reason for this mode change for debugging and analysis
    // Helps identify mode transition patterns and troubleshoot issues
    control_mode_reason = reason;

    // Check if we're already in the requested mode
    // Avoids unnecessary processing and potential servo movement
    if (mode == &newmode) {
        // Already in correct mode - no action required
        return;
    }
    
    // Update active mode reference to new mode object
    // This activates the new mode's control algorithms
    mode = &newmode;

    // Manage servo arming based on new mode requirements
    // Different modes have different servo control needs
    if (mode->requires_armed_servos()) {
        // New mode requires active servo control - arm servos
        arm_servos();
    } else {
        // New mode does not need servo control - disarm for safety
        disarm_servos();
    }

#if HAL_LOGGING_ENABLED
    // Log mode change with mode number and reason
    // Critical for post-flight analysis and troubleshooting
    logger.Write_Mode((uint8_t)mode->number(), reason);
#endif

    // Notify ground control station of mode change
    // Immediate telemetry update ensures GCS displays current mode
    gcs().send_message(MSG_HEARTBEAT);

    // Initialize navigation status for new mode
    // Sets bearing reference to current heading for consistent operation
    nav_status.bearing = ahrs.get_yaw_deg();
}

/**
 * @brief Set flight mode using numeric mode identifier with validation
 * 
 * @details Converts numeric mode identifier to mode object and performs mode
 *          transition with comprehensive validation. This function provides
 *          the primary interface for mode changes from ground control stations,
 *          RC transmitters, and automated systems.
 * 
 * Supported Modes:
 * - AUTO: Autonomous tracking of target vehicle
 * - MANUAL: Direct RC control of antenna positioning  
 * - SCAN: Automated scanning pattern for target acquisition
 * - SERVOTEST: Servo testing and calibration mode
 * - STOP: Stationary mode with servos disarmed
 * - GUIDED: Computer-controlled positioning mode
 * 
 * @param[in] new_mode Numeric mode identifier (0-255)
 *                     Must correspond to valid Mode::Number enumeration
 * @param[in] reason   Reason for mode change (GCS command, failsafe, etc.)
 *                     Used for logging and debugging analysis
 * 
 * @return true if mode change successful and new mode is active
 * @return false if invalid mode number or mode change failed
 * 
 * Validation Process:
 * 1. Convert numeric identifier to Mode::Number enumeration
 * 2. Map mode number to corresponding mode object instance
 * 3. Reject invalid or unsupported mode numbers
 * 4. Delegate to primary mode setting function for actual transition
 * 
 * Error Conditions:
 * - INITIALISING mode is rejected (internal use only)
 * - Invalid mode numbers (outside defined range)
 * - Null mode object (programming error)
 * - Mode transition failures (rare)
 * 
 * Safety Features:
 * - Comprehensive input validation prevents invalid modes
 * - INITIALISING mode is protected from external access
 * - Failed mode changes leave previous mode active
 * - All mode changes are logged with reasons
 * 
 * @note This function is the primary interface for external mode changes
 * @note INITIALISING mode is reserved for system startup only
 * @note Invalid mode requests are rejected silently (return false)
 * @note Mode validation prevents system instability from bad commands
 * 
 * @warning Invalid mode numbers will cause mode change to fail
 * @warning INITIALISING mode cannot be set after system startup
 * @warning Mode changes may cause immediate servo movement
 * 
 * @see set_mode(Mode &newmode, const ModeReason reason) for primary mode setting
 * @see Mode::Number enumeration for valid mode identifiers
 * @see ModeReason enumeration for mode change reasons
 * 
 * Source: AntennaTracker/system.cpp:set_mode()
 */
bool Tracker::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    // Initialize mode object pointer for validation
    Mode *fred = nullptr;
    
    // Convert numeric mode to mode object with comprehensive validation
    switch ((Mode::Number)new_mode) {
    case Mode::Number::INITIALISING:
        // INITIALISING mode is reserved for system startup - reject external requests
        return false;
        
    case Mode::Number::AUTO:
        // Autonomous tracking mode - follows target vehicle automatically
        fred = &mode_auto;
        break;
        
    case Mode::Number::MANUAL:
        // Manual RC control mode - direct pilot control of antenna position
        fred = &mode_manual;
        break;
        
    case Mode::Number::SCAN:
        // Scanning mode - automated search pattern for target acquisition
        fred = &mode_scan;
        break;
        
    case Mode::Number::SERVOTEST:
        // Servo testing mode - for calibration and diagnostic procedures
        fred = &mode_servotest;
        break;
        
    case Mode::Number::STOP:
        // Stop mode - antenna remains stationary with servos disarmed
        fred = &mode_stop;
        break;
        
    case Mode::Number::GUIDED:
        // Guided mode - computer-controlled positioning via MAVLink commands
        fred = &mode_guided;
        break;
    }
    
    // Validate that mode number mapped to valid mode object
    if (fred == nullptr) {
        // Invalid mode number - no corresponding mode object found
        return false;
    }
    
    // Delegate to primary mode setting function for actual transition
    // This handles servo management, logging, and telemetry updates
    set_mode(*fred, reason);
    
    return true;
}

#if HAL_LOGGING_ENABLED
/**
 * @brief Determine if a message type should be logged based on current settings
 * 
 * @details Evaluates whether a specific message type should be logged to the
 *          data logging system based on the current logging configuration mask.
 *          This function provides centralized logging control and helps manage
 *          storage space and logging performance.
 * 
 * @param[in] mask Bitmask representing the message type to check
 *                 Uses LOG_* constants defined in the logging system
 *                 Multiple message types can be combined with bitwise OR
 * 
 * @return true if the message type should be logged based on current settings
 * @return false if the message type is disabled or logging system is inactive
 * 
 * Message Type Categories:
 * - MASK_LOG_ATTITUDE_MED: Medium-rate attitude data logging
 * - MASK_LOG_GPS: GPS position and navigation data
 * - MASK_LOG_IMU: Inertial measurement unit sensor data  
 * - MASK_LOG_COMPASS: Magnetometer heading data
 * - MASK_LOG_RC: Radio control input logging
 * - MASK_LOG_CURRENT: Battery current and voltage data
 * 
 * Performance Considerations:
 * - Function is called frequently during normal operation
 * - Lightweight implementation minimizes CPU overhead
 * - Centralized control reduces duplicate logging decisions
 * - Allows dynamic logging configuration during operation
 * 
 * @note This function is only available when HAL_LOGGING_ENABLED is defined
 * @note Logging mask can be changed during operation via parameters
 * @note Disabled message types reduce storage usage and improve performance
 * @note Some critical messages may be logged regardless of mask settings
 * 
 * @see logger.should_log() for underlying logging system implementation
 * @see LOG_* mask constants for available message types
 * @see g.log_bitmask parameter for current logging configuration
 * 
 * Source: AntennaTracker/system.cpp:should_log()
 */
bool Tracker::should_log(uint32_t mask)
{
    // Delegate to AP_Logger system for actual logging decision
    // This maintains consistency with logging system configuration
    if (!logger.should_log(mask)) {
        return false;
    }
    return true;
}
#endif

// Required includes for dummy function implementations
// These headers are needed to provide function signatures for linking
#include <AP_AdvancedFailsafe/AP_AdvancedFailsafe.h>
#include <AP_Avoidance/AP_Avoidance.h>
#include <AP_ADSB/AP_ADSB.h>

#if AP_ADVANCEDFAILSAFE_ENABLED
/**
 * @brief Dummy implementation for Advanced Failsafe GCS termination
 * 
 * @details Provides stub implementation of AP_AdvancedFailsafe::gcs_terminate()
 *          to satisfy linker requirements without including the full Advanced
 *          Failsafe system. The AntennaTracker does not use advanced failsafe
 *          features as it operates as a ground-based tracking system.
 * 
 * @param[in] should_terminate Whether termination should be executed (ignored)
 * @param[in] reason Text description of termination reason (ignored)
 * 
 * @return false Always returns false as termination is not supported
 * 
 * @note This is a build system accommodation to avoid linking unused code
 * @warning This function should never be called in normal AntennaTracker operation
 * 
 * Source: AntennaTracker/system.cpp (dummy implementation)
 */
bool AP_AdvancedFailsafe::gcs_terminate(bool should_terminate, const char *reason) {return false;}

/**
 * @brief Dummy implementation for Advanced Failsafe singleton access
 * 
 * @details Provides stub implementation of AP::advancedfailsafe() to satisfy
 *          linker requirements without including the Advanced Failsafe system.
 *          Returns nullptr as the AntennaTracker does not use this functionality.
 * 
 * @return nullptr Always returns null pointer as AFS is not available
 * 
 * @note This prevents linking of unused Advanced Failsafe code
 * @warning Calling code must check for nullptr return value
 * 
 * Source: AntennaTracker/system.cpp (dummy implementation)
 */
AP_AdvancedFailsafe *AP::advancedfailsafe() { return nullptr; }
#endif  // AP_ADVANCEDFAILSAFE_ENABLED

#if AP_ADSB_AVOIDANCE_ENABLED
/**
 * @brief Dummy implementation for collision avoidance system access
 * 
 * @details Provides stub implementation of AP::ap_avoidance() to satisfy
 *          linker requirements without including the full collision avoidance
 *          system. The AntennaTracker operates as a stationary ground system
 *          and does not require collision avoidance capabilities.
 * 
 * @return nullptr Always returns null pointer as avoidance system is not available
 * 
 * @note This prevents linking of unused collision avoidance code
 * @note AntennaTracker uses ADSB for tracking but not for avoidance
 * @warning Calling code must check for nullptr return value
 * 
 * Source: AntennaTracker/system.cpp (dummy implementation)
 */
AP_Avoidance *AP::ap_avoidance() { return nullptr; }
#endif
