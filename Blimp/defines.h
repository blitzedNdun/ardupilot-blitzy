/**
 * @file defines.h
 * @brief Blimp vehicle configuration constants and macro definitions
 * 
 * @details This file contains all critical system-wide constants, configuration
 *          parameters, and behavioral flags for the ArduPilot Blimp vehicle type.
 *          These definitions control failsafe behavior, logging configuration,
 *          development options, and pilot interface characteristics.
 *          
 *          The constants defined here are tightly integrated with the vehicle's
 *          parameter system (AP_Param), flight mode state machines, and safety
 *          subsystems including the Extended Kalman Filter (EKF) and communication
 *          protocols (MAVLink).
 * 
 * @warning Modifying these values without thorough understanding can compromise
 *          vehicle safety, introduce unexpected flight behaviors, or cause
 *          system instabilities. All changes should be validated through
 *          comprehensive testing including Hardware-in-the-Loop (HIL) simulation.
 * 
 * @note This file is vehicle-specific for Blimp operations and should not be
 *       included directly in shared library code. Use vehicle abstraction
 *       interfaces (AP_Vehicle) for cross-platform compatibility.
 * 
 * Source: /Blimp/defines.h
 */

#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

/**
 * @brief Development and debugging option flags for experimental features
 * 
 * @details The DevOptions enumeration provides compile-time and runtime flags
 *          for enabling experimental features, debugging capabilities, and
 *          development-specific behaviors. These options are controlled through
 *          the DEV_OPTIONS parameter and allow selective feature activation
 *          without requiring firmware recompilation.
 *          
 *          Integration points:
 *          - Parameter system (AP_Param) for runtime configuration
 *          - MAVLink protocol for telemetry behavior modification
 *          - Attitude control systems for thrust interpretation
 * 
 * @warning These options are intended for development and testing purposes.
 *          Production deployments should use default settings unless specific
 *          operational requirements necessitate feature modifications.
 * 
 * @see AP_Param system for parameter persistence and validation
 * @see GCS_MAVLink for telemetry protocol implementation
 */
enum DevOptions {
    /**
     * @brief Enable ADS-B traffic information via MAVLink protocol
     * 
     * @details Activates transmission of Automatic Dependent Surveillance-Broadcast
     *          (ADS-B) traffic information through MAVLink ADSB_VEHICLE messages.
     *          This option enables collision avoidance awareness by broadcasting
     *          nearby aircraft positions to ground control stations.
     * 
     * @note Requires ADS-B receiver hardware and valid ICAO aircraft registration
     * @warning ADS-B information is for situational awareness only and does not
     *          provide automatic collision avoidance capabilities
     */
    DevOptionADSBMAVLink = 1,
    
    /**
     * @brief Use relative altitude in VFR_HUD MAVLink message
     * 
     * @details Modifies the VFR_HUD MAVLink message to report altitude relative
     *          to home position rather than absolute Mean Sea Level (MSL) altitude.
     *          This option affects ground control station altitude displays and
     *          can improve pilot situational awareness for local operations.
     * 
     * @note Changes altitude reference frame in telemetry display only
     * @warning Ground control stations may require configuration updates to
     *          properly interpret relative altitude readings
     */
    DevOptionVFR_HUDRelativeAlt = 2,
    
    /**
     * @brief Interpret SET_ATTITUDE_TARGET thrust as thrust rather than climb rate
     * 
     * @details Changes the interpretation of the thrust field in MAVLink
     *          SET_ATTITUDE_TARGET messages. When enabled, values are treated
     *          as direct thrust commands rather than climb rate requests,
     *          providing more precise control for external guidance systems.
     * 
     * @note Affects companion computer and external autopilot integration
     * @warning Improper thrust commands can cause vehicle instability or crashes.
     *          External systems must implement appropriate safety limits and
     *          monitoring when this option is enabled.
     * 
     * @see AC_AttitudeControl for attitude control implementation
     * @see GCS_MAVLink for SET_ATTITUDE_TARGET message handling
     */
    DevOptionSetAttitudeTarget_ThrustAsThrust = 4,
};

/**
 * @brief Vehicle-specific logging message type identifiers
 * 
 * @details The LoggingParameters enumeration defines vehicle-specific log message
 *          types for the AP_Logger high-rate data logging system. These identifiers
 *          are used to register custom log message formats and enable selective
 *          logging of blimp-specific control and performance data.
 *          
 *          The logging system supports up to 32 vehicle-specific message types
 *          (0-31) in addition to the standard ArduPilot log messages. Each message
 *          type corresponds to a specific data structure logged at configurable
 *          rates up to 1000Hz for performance analysis and debugging.
 *          
 *          Integration points:
 *          - AP_Logger system for high-rate binary data logging
 *          - DataFlash storage backends for persistent data storage
 *          - Mission Planner/MAVExplorer for post-flight analysis
 *          - SITL simulation for algorithm validation and testing
 * 
 * @warning Maximum of 32 vehicle-specific message slots available (IDs 0-31).
 *          Adding messages beyond this limit will cause compilation errors
 *          and system instability. Plan message allocation carefully.
 * 
 * @note Log message rates and enabled types are controlled through the LOG_BITMASK
 *       parameter. High-rate logging can impact system performance on
 *       resource-constrained flight controllers.
 * 
 * @see AP_Logger for logging system implementation
 * @see DataFlash backends for storage implementation details
 */
enum LoggingParameters {
    /**
     * @brief Control tuning and performance monitoring data
     * 
     * @details Logs critical control loop performance metrics including PID
     *          controller outputs, setpoints, and measured values for attitude,
     *          position, and velocity control. Essential for tuning analysis
     *          and performance optimization.
     * 
     * @note Typically logged at 25-50Hz for detailed control analysis
     * @see AC_AttitudeControl and AC_PosControl implementations
     */
    LOG_CONTROL_TUNING_MSG,
    
    /**
     * @brief Generic 16-bit signed integer data logging
     * 
     * @details Provides flexible logging capability for custom signed 16-bit
     *          integer data streams. Used for sensor raw values, system states,
     *          and debugging information that fits within int16_t range (-32768 to 32767).
     * 
     * @note Efficient storage format for high-rate data with limited precision requirements
     */
    LOG_DATA_INT16_MSG,
    
    /**
     * @brief Generic 16-bit unsigned integer data logging
     * 
     * @details Provides flexible logging capability for custom unsigned 16-bit
     *          integer data streams. Used for counters, flags, and sensor values
     *          that require 0-65535 range without sign considerations.
     * 
     * @note Commonly used for status flags and enumeration values
     */
    LOG_DATA_UINT16_MSG,
    
    /**
     * @brief Generic 32-bit signed integer data logging
     * 
     * @details Provides flexible logging capability for custom signed 32-bit
     *          integer data streams. Used for GPS coordinates, timestamps,
     *          large sensor values, and system parameters requiring extended range.
     * 
     * @note Higher storage cost but supports full int32_t range (-2.1B to 2.1B)
     */
    LOG_DATA_INT32_MSG,
    
    /**
     * @brief Generic 32-bit unsigned integer data logging
     * 
     * @details Provides flexible logging capability for custom unsigned 32-bit
     *          integer data streams. Used for system timestamps, large counters,
     *          and sensor values requiring 0-4.3B range.
     * 
     * @note Commonly used for time_us timestamps and large accumulated values
     */
    LOG_DATA_UINT32_MSG,
    
    /**
     * @brief Generic floating-point data logging
     * 
     * @details Provides flexible logging capability for custom IEEE 754 single-precision
     *          floating-point data streams. Used for calculated values, sensor
     *          measurements, and control outputs requiring decimal precision.
     * 
     * @note Highest storage cost but supports full floating-point precision
     * @warning Floating-point logging at high rates can impact system performance
     */
    LOG_DATA_FLOAT_MSG,
    
    /**
     * @brief Parameter auto-tuning progress and results
     * 
     * @details Logs parameter tuning algorithm progress including step responses,
     *          convergence metrics, and final parameter values. Critical for
     *          validating automatic tuning procedures and troubleshooting
     *          tuning failures or suboptimal results.
     * 
     * @note Only active during auto-tuning procedures
     * @see AP_AutoTune implementations for tuning algorithm details
     */
    LOG_PARAMTUNE_MSG,
    
    /**
     * @brief Helicopter-specific control and mixing data
     * 
     * @details Logs helicopter swashplate mixing, rotor speed control, and
     *          collective pitch commands. Used for helicopter-specific tuning
     *          and performance analysis of rotor dynamics.
     * 
     * @note Not used in Blimp vehicle type but maintained for code compatibility
     * @see AP_Motors_Heli for helicopter motor mixing implementation
     */
    LOG_HELI_MSG,
    
    /**
     * @brief Guided mode target positions and commands
     * 
     * @details Logs target positions, velocities, and attitude commands received
     *          in guided mode from ground control stations or companion computers.
     *          Essential for validating autonomous navigation and external
     *          guidance system integration.
     * 
     * @note Active during guided mode operations and SET_POSITION_TARGET commands
     * @see Mode_Guided implementation for guided mode behavior
     */
    LOG_GUIDEDTARGET_MSG,
    
    /**
     * @brief System identification sweep data (D axis)
     * 
     * @details Logs system identification test data for D-axis (typically forward/back)
     *          response analysis. Used for characterizing vehicle dynamics and
     *          validating control system models through frequency response testing.
     * 
     * @note Only active during system identification procedures
     * @see AP_SystemIdentification for system ID implementation
     */
    LOG_SYSIDD_MSG,
    
    /**
     * @brief System identification sweep data (S axis)
     * 
     * @details Logs system identification test data for S-axis (typically left/right)
     *          response analysis. Used for characterizing vehicle dynamics and
     *          validating control system models through frequency response testing.
     * 
     * @note Only active during system identification procedures
     * @see AP_SystemIdentification for system ID implementation
     */
    LOG_SYSIDS_MSG,
    
    /**
     * @brief Fin input control surface commands
     * 
     * @details Logs control fin input commands for blimp directional control.
     *          Records commanded fin angles and control surface positions for
     *          performance analysis and control validation.
     * 
     * @note Blimp-specific control surface logging
     * @see AP_Motors_Blimp for blimp motor mixing implementation
     */
    LOG_FINI_MSG,
    
    /**
     * @brief Fin output control surface positions
     * 
     * @details Logs actual fin output positions and control surface feedback.
     *          Records achieved fin angles and servo positions for validating
     *          control surface response and detecting mechanical issues.
     * 
     * @note Blimp-specific control surface logging
     * @see AP_Motors_Blimp for blimp motor mixing implementation
     */
    LOG_FINO_MSG,
    
    /**
     * @brief PID controller data (D channel)
     * 
     * @details Logs detailed PID controller internal state for D-axis control
     *          including proportional, integral, and derivative terms, output
     *          limits, and error values. Essential for PID tuning and stability analysis.
     * 
     * @note High-rate logging can impact performance - use selectively
     * @see AC_PID for PID controller implementation
     */
    LOG_PIDD_MSG,
    
    /**
     * @brief Position controller velocity command (North)
     * 
     * @details Logs position controller velocity commands in North direction
     *          including target velocities, achieved velocities, and control
     *          errors. Used for position control tuning and navigation analysis.
     * 
     * @note Part of position control loop analysis suite
     * @see AC_PosControl for position controller implementation
     */
    LOG_PIVN_MSG,
    
    /**
     * @brief Position controller velocity command (East)
     * 
     * @details Logs position controller velocity commands in East direction
     *          including target velocities, achieved velocities, and control
     *          errors. Used for position control tuning and navigation analysis.
     * 
     * @note Part of position control loop analysis suite
     * @see AC_PosControl for position controller implementation
     */
    LOG_PIVE_MSG,
    
    /**
     * @brief Position controller velocity command (Down)
     * 
     * @details Logs position controller velocity commands in Down direction
     *          including target velocities, achieved velocities, and control
     *          errors. Used for altitude control tuning and vertical navigation analysis.
     * 
     * @note Part of position control loop analysis suite
     * @see AC_PosControl for position controller implementation
     */
    LOG_PIVD_MSG,
    
    /**
     * @brief Position controller yaw rate command
     * 
     * @details Logs position controller yaw rate commands including target
     *          yaw rates, achieved rates, and heading control errors. Used
     *          for heading control tuning and yaw stability analysis.
     * 
     * @note Part of position control loop analysis suite
     * @see AC_PosControl for position controller implementation
     */
    LOG_PIVY_MSG,
};

/**
 * @name Logging Bitmask Constants
 * @brief Bit mask definitions for selective data logging control
 * 
 * @details These constants define individual bit positions for the LOG_BITMASK
 *          parameter, which controls which types of data are logged to the
 *          onboard storage system. Each bit enables/disables a specific category
 *          of log messages, allowing fine-grained control over logging verbosity
 *          and storage utilization.
 *          
 *          The bitmask approach enables multiple log types to be combined using
 *          bitwise OR operations (|) and individual types to be checked using
 *          bitwise AND operations (&). This provides efficient run-time control
 *          over logging behavior without performance overhead.
 *          
 *          Mathematical relationship: Bit N enables logging when 
 *          (LOG_BITMASK & (1<<N)) != 0
 * 
 * @warning Excessive logging at high rates can overwhelm storage capacity and
 *          impact flight performance on resource-constrained systems. Monitor
 *          storage utilization and CPU load when enabling multiple high-rate
 *          log types simultaneously.
 * 
 * @note Bit positions 0-31 are available. Positions above bit 15 require
 *       unsigned long (1UL) notation to prevent integer overflow on 16-bit systems.
 * 
 * @see AP_Logger for logging system implementation
 * @see LOG_BITMASK parameter for runtime configuration
 * @{
 */

/**
 * @brief High-rate attitude data logging (typically 50Hz)
 * 
 * @details Enables logging of vehicle attitude (roll, pitch, yaw) at high rates
 *          for detailed stability analysis. Includes quaternion attitude estimates,
 *          Euler angles, and attitude error calculations from the AHRS system.
 * 
 * @note High storage requirement - approximately 50 bytes/second
 * @see AP_AHRS for attitude estimation implementation
 */
#define MASK_LOG_ATTITUDE_FAST          (1<<0)

/**
 * @brief Medium-rate attitude data logging (typically 10Hz)
 * 
 * @details Enables logging of vehicle attitude data at reduced rates suitable
 *          for general flight analysis without excessive storage consumption.
 *          Provides good balance between data resolution and storage efficiency.
 * 
 * @note Moderate storage requirement - approximately 10 bytes/second
 * @see AP_AHRS for attitude estimation implementation
 */
#define MASK_LOG_ATTITUDE_MED           (1<<1)

/**
 * @brief GPS position and navigation data logging
 * 
 * @details Enables logging of GPS receiver data including position (lat/lon/alt),
 *          velocity, heading, satellite count, and accuracy metrics. Essential
 *          for navigation analysis and GPS performance validation.
 * 
 * @note GPS update rate dependent - typically 5-25Hz
 * @warning GPS logging is critical for post-flight analysis and incident investigation
 * @see AP_GPS for GPS driver implementation
 */
#define MASK_LOG_GPS                    (1<<2)

/**
 * @brief Power management and battery monitoring data
 * 
 * @details Enables logging of power system status including battery voltage,
 *          current consumption, remaining capacity, and power module health.
 *          Critical for battery performance analysis and power system validation.
 * 
 * @note Typically logged at 10Hz for battery trend analysis
 * @warning Essential for identifying power-related flight issues and battery health
 * @see AP_BattMonitor for battery monitoring implementation
 */
#define MASK_LOG_PM                     (1<<3)

/**
 * @brief Control tuning data for performance analysis
 * 
 * @details Enables logging of control loop performance metrics including PID
 *          outputs, setpoints, measured values, and control errors. Essential
 *          for tuning optimization and stability analysis.
 * 
 * @note Variable rate depending on control loop frequency (25-400Hz)
 * @see AC_AttitudeControl and AC_PosControl for control implementations
 */
#define MASK_LOG_CTUN                   (1<<4)

/**
 * @brief Navigation tuning data for path following analysis
 * 
 * @details Enables logging of navigation controller performance including
 *          waypoint tracking errors, path following metrics, and navigation
 *          algorithm internal states. Used for navigation tuning and analysis.
 * 
 * @note Typically logged at 10-25Hz during autonomous navigation
 * @see AC_WPNav for waypoint navigation implementation
 */
#define MASK_LOG_NTUN                   (1<<5)

/**
 * @brief RC receiver input channels and signal quality
 * 
 * @details Enables logging of radio control input channels, signal strength,
 *          and receiver status. Critical for analyzing pilot inputs and
 *          diagnosing RC system issues or interference.
 * 
 * @note Typically updated at 50Hz matching RC receiver rates
 * @warning Essential for investigating control authority and RC failsafe issues
 * @see AP_RCProtocol for RC input processing
 */
#define MASK_LOG_RCIN                   (1<<6)

/**
 * @brief Inertial Measurement Unit (IMU) processed data
 * 
 * @details Enables logging of processed IMU data including calibrated accelerometer
 *          and gyroscope measurements, temperature compensation, and sensor health.
 *          Fundamental for flight dynamics analysis and sensor validation.
 * 
 * @note Typically logged at 25-100Hz for analysis without overwhelming storage
 * @see AP_InertialSensor for IMU processing implementation
 */
#define MASK_LOG_IMU                    (1<<7)

/**
 * @brief Mission command execution and waypoint data
 * 
 * @details Enables logging of mission command execution including waypoint
 *          achievements, command parameters, and mission state transitions.
 *          Essential for autonomous mission analysis and troubleshooting.
 * 
 * @note Event-driven logging based on mission command execution
 * @see AP_Mission for mission command processing
 */
#define MASK_LOG_CMD                    (1<<8)

/**
 * @brief Current sensor and power consumption data
 * 
 * @details Enables logging of detailed current measurements, power consumption
 *          patterns, and electrical system performance. Used for power analysis
 *          and battery life optimization studies.
 * 
 * @note Typically logged at 10Hz for power trend analysis
 * @see AP_BattMonitor for current sensing implementation
 */
#define MASK_LOG_CURRENT                (1<<9)

/**
 * @brief RC output channels and servo positions
 * 
 * @details Enables logging of output channel commands sent to motors, servos,
 *          and other actuators. Critical for validating control surface
 *          responses and diagnosing actuator issues.
 * 
 * @note Updated at main loop rate (typically 50-400Hz)
 * @warning High-rate logging can generate significant storage requirements
 * @see AP_Motors and SRV_Channel for output implementations
 */
#define MASK_LOG_RCOUT                  (1<<10)

/**
 * @brief Optical flow sensor data for position estimation
 * 
 * @details Enables logging of optical flow sensor measurements including
 *          velocity estimates, surface quality metrics, and sensor health.
 *          Used for validating visual navigation and optical flow performance.
 * 
 * @note Sensor-dependent update rate (typically 10-100Hz)
 * @see AP_OpticalFlow for optical flow sensor implementation
 */
#define MASK_LOG_OPTFLOW                (1<<11)

/**
 * @brief PID controller detailed internal state data
 * 
 * @details Enables logging of PID controller internal calculations including
 *          proportional, integral, and derivative terms, saturation states,
 *          and output limiting. Essential for detailed control system tuning.
 * 
 * @note Very high data rate - use selectively for specific tuning sessions
 * @warning Can generate excessive storage requirements at high logging rates
 * @see AC_PID for PID controller implementation
 */
#define MASK_LOG_PID                    (1<<12)

/**
 * @brief Compass/magnetometer sensor data and health
 * 
 * @details Enables logging of magnetometer measurements, calibration status,
 *          interference detection, and compass health metrics. Critical for
 *          analyzing heading accuracy and magnetic interference issues.
 * 
 * @note Typically logged at 10-75Hz depending on sensor capabilities
 * @see AP_Compass for compass sensor implementation
 */
#define MASK_LOG_COMPASS                (1<<13)

/**
 * @brief Legacy inertial navigation data (deprecated)
 * 
 * @details Historical logging flag for legacy inertial navigation system.
 *          Deprecated in favor of EKF-based navigation logging. Maintained
 *          for backward compatibility with older log analysis tools.
 * 
 * @deprecated Use EKF logging instead for modern navigation analysis
 * @note This flag may be removed in future firmware versions
 */
#define MASK_LOG_INAV                   (1<<14) // deprecated

/**
 * @brief Camera and gimbal control data
 * 
 * @details Enables logging of camera trigger events, gimbal positioning
 *          commands, and camera control system status. Used for analyzing
 *          photo mission execution and gimbal performance.
 * 
 * @note Event-driven and periodic logging depending on camera operations
 * @see AP_Camera and AP_Mount for camera/gimbal implementations
 */
#define MASK_LOG_CAMERA                 (1<<15)

/**
 * @brief Motor and battery integrated telemetry data
 * 
 * @details Enables logging of ESC telemetry data including motor temperatures,
 *          RPM, current consumption, and error states. Valuable for motor
 *          performance analysis and thermal management.
 * 
 * @note Requires ESC telemetry capability - not available on all systems
 * @see AP_ESC_Telem for ESC telemetry implementation
 */
#define MASK_LOG_MOTBATT                (1UL<<17)

/**
 * @brief High-rate IMU data for vibration analysis
 * 
 * @details Enables logging of IMU data at maximum sensor rates (typically 1-8kHz)
 *          for detailed vibration analysis and mechanical system validation.
 *          Critical for identifying resonance issues and mechanical problems.
 * 
 * @warning Extremely high storage requirements - use only for specific testing
 * @note Can quickly fill storage systems - monitor available space carefully
 * @see AP_InertialSensor for high-rate IMU data processing
 */
#define MASK_LOG_IMU_FAST               (1UL<<18)

/**
 * @brief Raw unprocessed IMU sensor data
 * 
 * @details Enables logging of raw, uncalibrated IMU sensor readings directly
 *          from hardware interfaces. Used for sensor calibration development
 *          and low-level sensor analysis.
 * 
 * @warning Very high data rates and storage requirements
 * @note Primarily used for sensor development and calibration algorithm testing
 * @see AP_InertialSensor for raw sensor data access
 */
#define MASK_LOG_IMU_RAW                (1UL<<19)

/**
 * @brief Enable all available log message types
 * 
 * @details Convenience constant that enables all standard log message types
 *          by setting all bits in the lower 16-bit range. Used for comprehensive
 *          data collection during testing and analysis.
 * 
 * @warning Enabling all log types simultaneously can overwhelm storage capacity
 *          and significantly impact system performance. Use selectively based
 *          on specific analysis requirements.
 * 
 * @note Does not include extended log types above bit 15 (MOTBATT, IMU_FAST, IMU_RAW)
 */
#define MASK_LOG_ANY                    0xFFFF

/** @} */ // End of Logging Bitmask Constants group

/**
 * @name Radio Control Failsafe Configuration Constants
 * @brief Throttle/RC failsafe behavior definitions for FS_THR parameter
 * 
 * @details These constants define the vehicle's response when radio control
 *          signal is lost or throttle signal drops below the configured threshold.
 *          The failsafe system monitors RC input quality and triggers automatic
 *          recovery actions to prevent loss of vehicle control.
 *          
 *          The failsafe is triggered when:
 *          - RC signal is completely lost for >1.5 seconds (configurable)
 *          - Throttle channel drops below FS_THR_VALUE for >1.5 seconds
 *          - RC signal quality degrades below acceptable thresholds
 *          
 *          Integration points:
 *          - AP_RCProtocol for RC signal monitoring and quality assessment
 *          - Flight mode state machine for automatic mode transitions
 *          - AP_Mission system for mission continuation capabilities
 *          - GPS navigation system for RTL and SmartRTL execution
 * 
 * @warning Radio failsafe is a critical safety system. Improper configuration
 *          can result in flyaway conditions, crashes, or unsafe vehicle behavior.
 *          Always test failsafe behavior in safe environments before operational use.
 * 
 * @note Failsafe actions may be overridden by pilot RC input recovery or
 *       emergency stop procedures depending on system configuration and
 *       flight mode capabilities.
 * 
 * @see AP_RCProtocol for RC signal processing
 * @see Mode class hierarchy for flight mode implementations
 * @see AP_Mission for autonomous mission capabilities
 * @{
 */

/**
 * @brief Disable radio control failsafe system
 * 
 * @details Completely disables RC failsafe monitoring and automatic recovery
 *          actions. The vehicle will not respond to RC signal loss or low
 *          throttle conditions, continuing current flight mode indefinitely.
 * 
 * @warning DANGEROUS CONFIGURATION: Vehicle may become unrecoverable if RC
 *          signal is lost. Only use in controlled environments with alternate
 *          recovery methods (GCS control, automatic missions with RTL).
 * 
 * @note Not recommended for normal operations. May be used for competition
 *       or research scenarios where RC failsafe interferes with operations.
 */
#define FS_THR_DISABLED                            0

/**
 * @brief Always execute Return-to-Launch (RTL) on RC failsafe
 * 
 * @details Triggers RTL mode immediately when RC failsafe conditions are met.
 *          The vehicle will navigate autonomously to the launch position using
 *          GPS guidance and attempt automatic landing at the home location.
 * 
 * @note Requires valid GPS lock and home position for successful execution
 * @warning If GPS is unavailable, vehicle may not execute safe recovery.
 *          Consider backup failsafe options for GPS-denied environments.
 * 
 * @see Mode_RTL for RTL mode implementation details
 * @see AP_GPS for GPS system integration
 */
#define FS_THR_ENABLED_ALWAYS_RTL                  1

/**
 * @brief Continue mission execution on RC failsafe (DEPRECATED)
 * 
 * @details Legacy option that allowed mission continuation during RC failsafe.
 *          The vehicle would maintain current autonomous mission execution
 *          without pilot intervention capability.
 * 
 * @deprecated Removed in firmware version 4.0+. Use FS_OPTIONS parameter
 *             for advanced failsafe behavior configuration instead.
 * 
 * @warning This option is no longer supported and may cause unpredictable
 *          behavior if used in newer firmware versions.
 * 
 * @see FS_OPTIONS parameter for modern failsafe configuration options
 */
#define FS_THR_ENABLED_CONTINUE_MISSION            2    // Removed in 4.0+, now use fs_options

/**
 * @brief Always execute emergency landing on RC failsafe
 * 
 * @details Triggers immediate landing mode when RC failsafe conditions are met.
 *          The vehicle will attempt to land at its current position using
 *          available sensors for obstacle avoidance and ground detection.
 * 
 * @note Does not require GPS or home position - lands at current location
 * @warning Landing location may not be safe or suitable. Use only when
 *          RTL is not feasible or current position is known to be safe.
 * 
 * @see Mode_Land for landing mode implementation details
 * @see AP_LandingGear for landing system integration
 */
#define FS_THR_ENABLED_ALWAYS_LAND                 3

/**
 * @brief Execute SmartRTL if available, otherwise RTL on RC failsafe
 * 
 * @details Attempts SmartRTL (return via recorded safe path) when RC failsafe
 *          occurs. If SmartRTL is not available (insufficient path data or
 *          feature disabled), automatically falls back to standard RTL mode.
 * 
 * @note SmartRTL requires active path recording and sufficient flight history
 * @warning SmartRTL fallback to RTL requires GPS lock. Plan for GPS-denied scenarios.
 * 
 * @see Mode_SmartRTL for SmartRTL implementation details
 * @see Mode_RTL for fallback RTL behavior
 * @see AP_SmartRTL for path recording system
 */
#define FS_THR_ENABLED_ALWAYS_SMARTRTL_OR_RTL      4

/**
 * @brief Execute SmartRTL if available, otherwise emergency land on RC failsafe
 * 
 * @details Attempts SmartRTL (return via recorded safe path) when RC failsafe
 *          occurs. If SmartRTL is not available, triggers immediate emergency
 *          landing at current position rather than attempting RTL navigation.
 * 
 * @note Preferred for operations in confined areas where RTL may not be safe
 * @warning Emergency landing at current position may not be in suitable location.
 *          Ensure operational area has acceptable emergency landing sites.
 * 
 * @see Mode_SmartRTL for SmartRTL implementation details
 * @see Mode_Land for fallback landing behavior
 * @see AP_SmartRTL for path recording system
 */
#define FS_THR_ENABLED_ALWAYS_SMARTRTL_OR_LAND     5

/** @} */ // End of Radio Control Failsafe Configuration group

/**
 * @name Ground Control Station Failsafe Configuration Constants
 * @brief GCS communication failsafe behavior definitions for FS_GCS_ENABLE parameter
 * 
 * @details These constants define the vehicle's response when Ground Control Station
 *          (GCS) communication is lost via MAVLink protocol. The failsafe system
 *          monitors heartbeat messages and telemetry link quality to detect
 *          communication failures and trigger appropriate recovery actions.
 *          
 *          The GCS failsafe is triggered when:
 *          - No MAVLink heartbeat received for >5 seconds (configurable)
 *          - Communication link quality degrades below operational thresholds
 *          - Ground control station explicitly commands failsafe activation
 *          - Telemetry radio link failure or excessive packet loss
 *          
 *          Integration points:
 *          - GCS_MAVLink system for heartbeat monitoring and link quality
 *          - Flight mode state machine for automatic mode transitions
 *          - AP_Mission system for mission continuation capabilities
 *          - GPS navigation system for RTL and SmartRTL execution
 * 
 * @warning GCS failsafe is critical for autonomous operations. Loss of ground
 *          control station communication must trigger safe recovery actions to
 *          prevent vehicle flyaway or unsafe behavior in uncontrolled airspace.
 * 
 * @note GCS failsafe operates independently from RC failsafe. Both systems may
 *       be active simultaneously, with the most restrictive action taking precedence
 *       based on flight safety requirements.
 * 
 * @see GCS_MAVLink for ground control station communication
 * @see AP_Mission for autonomous mission execution
 * @see Mode class hierarchy for failsafe recovery implementations
 * @{
 */

/**
 * @brief Disable Ground Control Station failsafe system
 * 
 * @details Completely disables GCS failsafe monitoring and automatic recovery
 *          actions. The vehicle will not respond to loss of ground control station
 *          communication, continuing current operations indefinitely without
 *          ground supervision.
 * 
 * @warning POTENTIALLY UNSAFE: Vehicle may continue autonomous operations
 *          without ground oversight, potentially violating airspace restrictions
 *          or safety protocols. Only use in controlled environments with
 *          reliable alternative monitoring methods.
 * 
 * @note May be appropriate for deep-space missions, remote area operations,
 *       or scenarios where GCS communication is expected to be intermittent.
 */
#define FS_GCS_DISABLED                        0

/**
 * @brief Always execute Return-to-Launch (RTL) on GCS failsafe
 * 
 * @details Triggers RTL mode immediately when GCS communication failsafe
 *          conditions are met. The vehicle will navigate autonomously to
 *          the launch position using GPS guidance and attempt automatic
 *          landing at the home location for recovery.
 * 
 * @note Requires valid GPS lock and established home position for execution
 * @warning If GPS navigation fails during RTL, vehicle may become unrecoverable.
 *          Ensure backup recovery methods are available for GPS-denied scenarios.
 * 
 * @see Mode_RTL for RTL mode implementation and requirements
 * @see AP_GPS for GPS system integration and health monitoring
 */
#define FS_GCS_ENABLED_ALWAYS_RTL              1

/**
 * @brief Continue mission execution on GCS failsafe (DEPRECATED)
 * 
 * @details Legacy option that allowed autonomous mission continuation during
 *          GCS communication loss. The vehicle would maintain current mission
 *          execution without ground control station oversight or intervention
 *          capability.
 * 
 * @deprecated Removed in firmware version 4.0+. Use FS_OPTIONS parameter
 *             for advanced failsafe behavior configuration instead.
 * 
 * @warning This option is no longer supported and may cause unpredictable
 *          behavior if used in newer firmware versions. Update configuration
 *          to use modern failsafe options.
 * 
 * @see FS_OPTIONS parameter for current failsafe configuration capabilities
 */
#define FS_GCS_ENABLED_CONTINUE_MISSION        2    // Removed in 4.0+, now use fs_options

/**
 * @brief Execute SmartRTL if available, otherwise RTL on GCS failsafe
 * 
 * @details Attempts SmartRTL (return via recorded safe path) when GCS
 *          communication failsafe occurs. If SmartRTL is not available
 *          (insufficient path data or feature disabled), automatically
 *          falls back to standard RTL mode for recovery.
 * 
 * @note SmartRTL requires active path recording during flight operations
 * @warning SmartRTL fallback to RTL requires GPS navigation capability.
 *          Plan for GPS-denied scenarios and backup recovery procedures.
 * 
 * @see Mode_SmartRTL for SmartRTL path following implementation
 * @see Mode_RTL for fallback RTL navigation behavior
 * @see AP_SmartRTL for flight path recording and management
 */
#define FS_GCS_ENABLED_ALWAYS_SMARTRTL_OR_RTL  3

/**
 * @brief Execute SmartRTL if available, otherwise emergency land on GCS failsafe
 * 
 * @details Attempts SmartRTL (return via recorded safe path) when GCS
 *          communication failsafe occurs. If SmartRTL is not available,
 *          triggers immediate emergency landing at current position rather
 *          than attempting RTL navigation.
 * 
 * @note Preferred for confined area operations where RTL may be unsafe
 * @warning Emergency landing at current position may not be suitable location.
 *          Ensure operational areas have acceptable emergency landing sites
 *          within communication range limits.
 * 
 * @see Mode_SmartRTL for SmartRTL path following implementation
 * @see Mode_Land for emergency landing behavior and ground detection
 * @see AP_SmartRTL for flight path recording and validation
 */
#define FS_GCS_ENABLED_ALWAYS_SMARTRTL_OR_LAND 4

/**
 * @brief Always execute emergency landing on GCS failsafe
 * 
 * @details Triggers immediate landing mode when GCS communication failsafe
 *          conditions are met. The vehicle will attempt to land at its
 *          current position using available sensors for obstacle avoidance
 *          and ground detection without attempting return navigation.
 * 
 * @note Does not require GPS or home position - lands at current location
 * @warning Landing location may not be safe, suitable, or legally compliant.
 *          Use only when RTL is not feasible or current position is
 *          known to be safe for emergency landing procedures.
 * 
 * @see Mode_Land for landing mode implementation and safety features
 * @see AP_LandingGear for landing system integration and control
 * @see AP_Proximity for obstacle avoidance during emergency landing
 */
#define FS_GCS_ENABLED_ALWAYS_LAND             5

/** @} */ // End of Ground Control Station Failsafe Configuration group

/**
 * @name Extended Kalman Filter Failsafe Configuration Constants
 * @brief EKF navigation failsafe behavior definitions for FS_EKF_ACTION parameter
 * 
 * @details These constants define the vehicle's response when Extended Kalman Filter
 *          (EKF) navigation estimates become unreliable or fail completely. The EKF
 *          failsafe monitors navigation solution quality and triggers automatic
 *          recovery actions to prevent flyaway conditions caused by navigation errors.
 *          
 *          The EKF failsafe is triggered when:
 *          - Position estimate variance exceeds configured thresholds
 *          - Velocity estimate variance indicates poor navigation quality
 *          - GPS-IMU consistency checks fail repeatedly
 *          - Navigation solution diverges from sensor measurements
 *          - Multiple sensor failures compromise state estimation accuracy
 *          
 *          Integration points:
 *          - AP_NavEKF2/AP_NavEKF3 for navigation state estimation and health monitoring
 *          - AP_AHRS for attitude and heading reference system integration
 *          - Flight mode state machine for automatic emergency mode transitions
 *          - GPS and IMU sensor systems for navigation sensor health assessment
 * 
 * @warning EKF failsafe is critical for preventing GPS-related flyaway incidents.
 *          Poor navigation estimates can cause vehicles to fly uncontrollably
 *          or attempt navigation to incorrect positions. Always validate EKF
 *          health monitoring and failsafe thresholds through comprehensive testing.
 * 
 * @note EKF failsafe thresholds should be tuned based on vehicle dynamics,
 *       sensor quality, and operational environment. Conservative settings
 *       may cause unnecessary failsafe activations in challenging conditions.
 * 
 * @see AP_NavEKF2 and AP_NavEKF3 for EKF implementation details
 * @see AP_AHRS for navigation system integration
 * @see FS_EKF_THRESH parameter for failsafe threshold configuration
 * @{
 */

/**
 * @brief Execute emergency landing on EKF navigation failsafe
 * 
 * @details Triggers immediate landing mode when EKF navigation quality
 *          degrades below acceptable thresholds. The vehicle will attempt
 *          to land at its current position using basic stabilization and
 *          altitude control without relying on compromised position estimates.
 * 
 * @note Landing relies on barometric altitude and basic attitude control
 * @warning Does not force mode change if vehicle is in manual flight modes
 *          where pilot retains control authority. Use FS_EKF_ACTION_LAND_EVEN_MANUAL
 *          for complete override capability.
 * 
 * @see Mode_Land for emergency landing implementation and sensor requirements
 * @see AP_AHRS for attitude reference during degraded navigation
 */
#define FS_EKF_ACTION_LAND                  1       // switch to LAND mode on EKF failsafe

/**
 * @brief Execute emergency landing on EKF failsafe regardless of flight mode
 * 
 * @details Triggers immediate landing mode when EKF navigation quality degrades,
 *          overriding even manual flight modes where pilot normally retains
 *          control. This provides ultimate safety protection against navigation
 *          failures that could compromise vehicle control in any flight mode.
 * 
 * @warning OVERRIDES PILOT CONTROL: This setting will force landing mode
 *          even when pilot is actively flying in manual modes. Use only
 *          when navigation failure poses greater risk than loss of manual
 *          control authority.
 * 
 * @note Recommended for autonomous operations where navigation failure
 *       could cause loss of vehicle in GPS-denied or interference environments.
 * 
 * @see Mode_Land for emergency landing implementation
 * @see Flight mode hierarchy for manual control override behavior
 */
#define FS_EKF_ACTION_LAND_EVEN_MANUAL      3       // switch to Land mode on EKF failsafe even if in Manual mode

/** @} */ // End of Extended Kalman Filter Failsafe Configuration group

/**
 * @name Pilot Throttle Behavior Configuration Constants
 * @brief Throttle stick behavior and control mapping definitions for PILOT_THR_BHV parameter
 * 
 * @details These constants define how pilot throttle stick inputs are interpreted
 *          and processed by the flight control system. The behavior flags control
 *          throttle response characteristics, landing detection integration, and
 *          automated disarming procedures for improved pilot interface and safety.
 *          
 *          Mathematical relationships:
 *          - Bit field values: Multiple behaviors can be combined using bitwise OR (|)
 *          - Individual behavior check: (PILOT_THR_BHV & flag) != 0
 *          - Behavior disable: PILOT_THR_BHV & ~flag
 *          
 *          Integration points:
 *          - RC input processing for throttle channel interpretation
 *          - Attitude control system for throttle-to-thrust mapping
 *          - Landing detection system for automated disarming
 *          - Flight mode implementations for mode-specific throttle behavior
 * 
 * @note These settings significantly affect pilot interface and vehicle response
 *       characteristics. Changes should be tested thoroughly in safe environments
 *       before operational use to ensure expected behavior.
 * 
 * @warning Incorrect throttle behavior configuration can lead to unexpected
 *          vehicle responses, inadvertent mode changes, or unsafe flight
 *          characteristics. Validate all changes through comprehensive testing.
 * 
 * @see RC input processing in AP_RCProtocol
 * @see Throttle control in AC_AttitudeControl
 * @see Landing detection in AP_LandDetector
 * @{
 */

/**
 * @brief Enable throttle feedback from mid-stick position
 * 
 * @details When enabled, throttle stick centered at mid-position provides
 *          neutral thrust feedback, with stick movements above/below center
 *          commanding positive/negative thrust adjustments. This provides
 *          more intuitive altitude control similar to aircraft elevator behavior.
 * 
 * @note Changes fundamental throttle stick interpretation from absolute
 *       to relative positioning. Pilots must adapt to centered-neutral behavior.
 * 
 * @warning May cause confusion for pilots accustomed to traditional throttle
 *          behavior where stick position directly controls thrust magnitude.
 *          Ensure pilot training covers changed throttle response characteristics.
 * 
 * Mathematical conversion:
 * - Traditional: thrust = throttle_stick_position (0-100%)
 * - Mid-stick: thrust = neutral_thrust + (throttle_stick_position - 50%) * scale_factor
 * 
 * @see AC_AttitudeControl for throttle-to-thrust conversion algorithms
 */
#define THR_BEHAVE_FEEDBACK_FROM_MID_STICK (1<<0)

/**
 * @brief High throttle input cancels automatic landing mode
 * 
 * @details When enabled, pilot high throttle input (typically >70%) will
 *          automatically cancel landing mode and transition to pilot-controlled
 *          flight. This provides intuitive landing abort capability when
 *          automatic landing is not proceeding safely.
 * 
 * @note Throttle threshold for landing cancellation is typically 70% stick position
 * @warning Landing cancellation requires sufficient altitude and airspace for
 *          safe recovery maneuvers. Monitor altitude and surroundings when
 *          aborting automatic landings.
 * 
 * Integration behavior:
 * - Landing mode active + high throttle → transition to previous mode or AltHold
 * - Provides immediate pilot override of automatic landing procedures
 * - Maintains landing detection active until mode transition completes
 * 
 * @see Mode_Land for landing mode implementation and cancellation logic
 * @see Flight mode state machine for automatic transition handling
 */
#define THR_BEHAVE_HIGH_THROTTLE_CANCELS_LAND (1<<1)

/**
 * @brief Automatically disarm vehicle when landing is detected
 * 
 * @details When enabled, the vehicle will automatically disarm motors when
 *          landing detection system confirms vehicle has safely touched down
 *          and reached stable ground contact. This provides automatic safety
 *          shutdown without requiring pilot intervention.
 * 
 * @note Disarming occurs after landing detection confirms stable ground contact
 * @warning Automatic disarming cannot be reversed without manual arming sequence.
 *          Ensure landing detection is properly calibrated to avoid inadvertent
 *          disarming during normal flight operations or ground effect conditions.
 * 
 * Landing detection criteria (typical):
 * - Low throttle output (<30%) for configured time period
 * - Minimal vertical acceleration indicating ground contact
 * - Low gyroscope activity indicating vehicle stability
 * - Optional: rangefinder confirmation of ground proximity
 * 
 * @see AP_LandDetector for landing detection algorithm implementation
 * @see AP_Arming for arming/disarming state management and safety checks
 * @see Flight mode implementations for landing detection integration
 */
#define THR_BEHAVE_DISARM_ON_LAND_DETECT (1<<2)

/** @} */ // End of Pilot Throttle Behavior Configuration group
