/**
 * @file defines.h
 * @brief Core system definitions and constants for AntennaTracker autopilot
 * 
 * @details This file contains fundamental system definitions, enumerations, and constants
 *          used throughout the AntennaTracker autopilot system. These definitions control
 *          servo behavior, altitude sources, logging configuration, and filter parameters.
 *          
 *          Many of these definitions have safety implications and should be modified with
 *          extreme caution. Changes to timing constants, filter parameters, or logging
 *          masks can affect system stability and diagnostic capabilities.
 * 
 * @note This file is included across multiple modules and changes here will affect
 *       the entire antenna tracking system
 * 
 * @warning Critical system parameters defined here directly impact tracking accuracy
 *          and servo safety. Improper values may cause mechanical damage or loss of
 *          tracking capability.
 */
#pragma once

/**
 * @brief Servo control type enumeration
 * 
 * @details Defines the different methods of servo control available in the antenna
 *          tracker system. This enumeration determines how the autopilot interprets
 *          and applies control commands to the servo actuators.
 * 
 * @note The servo type selection affects the control algorithm used for positioning
 *       and must match the physical servo configuration for proper operation
 * 
 * @warning Incorrect servo type configuration can lead to unstable tracking behavior
 *          or servo damage due to inappropriate control signals
 */
enum ServoType {
    /**
     * @brief Position-controlled servo mode
     * 
     * @details Standard servo mode where position commands are sent to the servo.
     *          The servo internal control loop maintains the commanded position.
     *          This is the most common mode for antenna tracking applications.
     * 
     * @note Recommended for most antenna tracking installations with standard servos
     */
    SERVO_TYPE_POSITION = 0,
    
    /**
     * @brief On/Off digital servo mode
     * 
     * @details Binary control mode for servos that only respond to on/off commands.
     *          Useful for simple pan/tilt mechanisms or relay-controlled actuators.
     * 
     * @warning Limited tracking precision compared to position control mode.
     *          Not suitable for applications requiring smooth tracking.
     */
    SERVO_TYPE_ONOFF = 1,
    
    /**
     * @brief Continuous rotation servo mode
     * 
     * @details Mode for continuous rotation servos where speed and direction are
     *          controlled rather than absolute position. Requires feedback from
     *          external position sensors for closed-loop control.
     * 
     * @note Requires external position feedback for accurate tracking
     * @warning Without proper position feedback, tracking accuracy will be severely degraded
     */
    SERVO_TYPE_CR = 2
};

/**
 * @brief Altitude data source enumeration
 * 
 * @details Specifies the primary source of altitude information for target tracking
 *          calculations. The altitude source affects elevation angle computations and
 *          tracking accuracy, particularly for aerial targets at varying altitudes.
 * 
 * @note Altitude source selection impacts tracking precision for aerial targets.
 *       GPS altitude includes terrain elevation while barometric altitude provides
 *       height above current barometric datum.
 * 
 * @warning Incorrect altitude source configuration can result in significant elevation
 *          tracking errors, especially in mountainous terrain or when tracking aircraft
 */
enum AltSource {
    /**
     * @brief Barometric altitude source
     * 
     * @details Uses barometric pressure sensor data for altitude information.
     *          Provides altitude relative to the current barometric datum, which
     *          may not correspond to sea level or terrain elevation.
     * 
     * @note Barometric altitude is affected by weather conditions and requires
     *       periodic calibration for accuracy
     * @warning Weather changes can introduce altitude errors over time
     */
    ALT_SOURCE_BARO = 0,
    
    /**
     * @brief GPS altitude source
     * 
     * @details Uses GPS altitude data which provides height above mean sea level.
     *          Generally more stable than barometric altitude but may have lower
     *          update rates and can be affected by GPS signal quality.
     * 
     * @note GPS altitude includes terrain elevation and is not affected by weather
     * @warning GPS altitude accuracy depends on satellite constellation and signal quality
     */
    ALT_SOURCE_GPS = 1,
    
    /**
     * @brief GPS vehicle-only altitude source
     * 
     * @details Uses GPS altitude data exclusively from the vehicle being tracked,
     *          ignoring antenna tracker's own altitude sensors. Useful when the
     *          tracker's altitude sensors are unreliable or when tracking cooperating
     *          vehicles with high-precision GPS.
     * 
     * @note Requires valid GPS altitude data from the target vehicle
     * @warning Tracking accuracy depends entirely on target vehicle's GPS performance
     */
    ALT_SOURCE_GPS_VEH_ONLY = 2
};

/**
 * @brief PWM output behavior when system is disarmed
 * 
 * @details Defines the PWM signal behavior sent to servos when the antenna tracker
 *          is in a disarmed state. This setting affects servo power consumption,
 *          mechanical stress, and system safety during inactive periods.
 * 
 * @note The disarmed behavior affects servo power consumption and mechanical wear.
 *       ZERO output reduces power consumption but may allow mechanical drift.
 * 
 * @warning Inappropriate disarmed settings can cause servo damage or unexpected
 *          movement when the system is powered but not actively tracking
 */
enum class PWMDisarmed {
    /**
     * @brief Zero PWM output when disarmed
     * 
     * @details Outputs zero PWM signal to servos when disarmed, effectively turning
     *          off servo power. This reduces power consumption and allows manual
     *          positioning of the antenna, but servos will not hold position.
     * 
     * @note Reduces power consumption and allows manual antenna positioning
     * @warning Antenna may drift from position due to gravity or wind forces
     */
    ZERO = 0,
    
    /**
     * @brief Trim position PWM when disarmed
     * 
     * @details Maintains PWM output at trim/neutral position when disarmed.
     *          Servos continue to hold their last commanded position, preventing
     *          drift but consuming power continuously.
     * 
     * @note Maintains antenna position but consumes continuous power
     * @warning Continuous servo power consumption may drain battery during extended disarmed periods
     */
    TRIM,
};

/**
 * @defgroup FilterConstants Filter and Timing Constants
 * @brief Critical timing and filter parameters for servo control and system operation
 * 
 * @details These constants define fundamental timing and filtering characteristics
 *          of the antenna tracker control system. They directly affect tracking
 *          smoothness, response time, and system stability.
 * 
 * @warning Modifying these values can significantly impact system performance and
 *          stability. Changes should only be made by experienced developers with
 *          thorough understanding of control system implications.
 * @{
 */

/**
 * @brief Servo output filter cutoff frequency in Hz
 * 
 * @details Low-pass filter cutoff frequency applied to servo output commands.
 *          This filter smooths rapid changes in servo positioning commands to
 *          reduce mechanical stress and improve tracking smoothness. The default
 *          value of 0.1 Hz provides very smooth operation suitable for antenna
 *          tracking applications.
 * 
 * @note Lower values increase smoothness but reduce responsiveness to rapid target movements
 * @warning Values above 1.0 Hz may cause servo oscillation or mechanical damage.
 *          Values below 0.01 Hz may result in unacceptably slow tracking response.
 * 
 * @par Range: 0.01f - 1.0f Hz (recommended: 0.05f - 0.2f Hz)
 * @par Default: 0.1f Hz
 * @par Units: Hertz (Hz)
 */
#define SERVO_OUT_FILT_HZ               0.1f

/**
 * @brief System delta time constant in seconds
 * 
 * @details Fundamental time step constant used throughout the control system for
 *          integration and differentiation operations. This value represents the
 *          expected time interval between control loop iterations and must match
 *          the actual system timing for proper operation.
 * 
 * @note This value must match the actual control loop timing. A mismatch will cause
 *       incorrect integration and differentiation calculations, leading to poor
 *       control performance.
 * 
 * @warning Incorrect G_Dt values will cause control instability and potentially
 *          dangerous servo behavior. This value should only be changed to match
 *          actual measured loop timing.
 * 
 * @par Value: 0.02f seconds (50 Hz control loop)
 * @par Units: seconds
 * @par Critical: Must match actual control loop frequency
 */
#define G_Dt                            0.02f

/** @} */ // End of FilterConstants group

/**
 * @defgroup LoggingMasks Data Logging Control Masks
 * @brief Bit mask definitions for enabling selective data logging
 * 
 * @details These bit mask constants control which types of data are logged to
 *          the onboard storage system. Logging masks can be combined using bitwise
 *          OR operations to enable multiple logging types simultaneously. Selective
 *          logging helps manage storage space and reduce system load.
 * 
 * @note Logging masks are typically combined: (MASK_LOG_ATTITUDE | MASK_LOG_GPS)
 *       to enable multiple log types. Each mask represents a single bit position.
 * 
 * @warning Excessive logging can impact system performance and quickly fill storage.
 *          Critical system operation should take priority over comprehensive logging.
 * @{
 */

/**
 * @brief Enable attitude data logging
 * 
 * @details Enables logging of vehicle attitude information including roll, pitch,
 *          yaw angles and angular rates. Critical for analyzing tracking performance
 *          and servo response characteristics.
 * 
 * @note Essential for tracking performance analysis and servo tuning
 * @par Bit Position: 0
 * @par Log Rate: Typically 10-50 Hz
 */
#define MASK_LOG_ATTITUDE               (1<<0)

/**
 * @brief Enable GPS data logging
 * 
 * @details Enables logging of GPS position, velocity, and status information.
 *          Essential for analyzing target tracking accuracy and GPS performance.
 *          Includes position accuracy estimates and satellite count.
 * 
 * @note Critical for tracking accuracy analysis and GPS health monitoring
 * @par Bit Position: 1
 * @par Log Rate: Typically 5-10 Hz (GPS update rate)
 */
#define MASK_LOG_GPS                    (1<<1)

/**
 * @brief Enable RC input data logging
 * 
 * @details Enables logging of radio control input channels including manual
 *          override commands and mode selection switches. Important for
 *          analyzing operator inputs and manual control effectiveness.
 * 
 * @note Useful for analyzing manual control inputs and operator behavior
 * @par Bit Position: 2
 * @par Log Rate: Typically 20-50 Hz
 */
#define MASK_LOG_RCIN                   (1<<2)

/**
 * @brief Enable IMU data logging
 * 
 * @details Enables logging of Inertial Measurement Unit data including
 *          accelerometer and gyroscope readings. Critical for analyzing
 *          vibration issues and system dynamics.
 * 
 * @note High-rate logging that can quickly consume storage space
 * @warning IMU logging at full rate can impact system performance
 * @par Bit Position: 3
 * @par Log Rate: Up to 400-1000 Hz (high bandwidth)
 */
#define MASK_LOG_IMU                    (1<<3)

/**
 * @brief Enable RC output data logging
 * 
 * @details Enables logging of servo output commands sent to the tracking
 *          mechanism. Essential for analyzing servo performance and
 *          control system behavior.
 * 
 * @note Critical for servo performance analysis and control system debugging
 * @par Bit Position: 4
 * @par Log Rate: Typically 20-50 Hz
 */
#define MASK_LOG_RCOUT                  (1<<4)

/**
 * @brief Enable compass/magnetometer data logging
 * 
 * @details Enables logging of compass heading data used for orientation
 *          reference. Important for analyzing compass performance and
 *          magnetic interference issues.
 * 
 * @note Useful for detecting magnetic interference and compass calibration issues
 * @par Bit Position: 5
 * @par Log Rate: Typically 10-25 Hz
 */
#define MASK_LOG_COMPASS                (1<<5)

/**
 * @brief Enable current/power data logging
 * 
 * @details Enables logging of electrical current consumption and power
 *          system status. Important for power management and battery
 *          life analysis.
 * 
 * @note Essential for power consumption analysis and battery management
 * @par Bit Position: 6
 * @par Log Rate: Typically 5-10 Hz
 */
#define MASK_LOG_CURRENT                (1<<6)

/**
 * @brief Enable all available logging types
 * 
 * @details Convenience mask that enables all defined logging types.
 *          Provides maximum diagnostic information but will consume
 *          storage rapidly and may impact system performance.
 * 
 * @warning Enabling all logging types will consume significant storage space
 *          and processing resources. Use selectively for diagnostic purposes.
 * 
 * @note Equivalent to bitwise OR of all individual logging masks
 * @par Value: 0xFFFF (all 16 bits set)
 */
#define MASK_LOG_ANY                    0xFFFF

/** @} */ // End of LoggingMasks group

/**
 * @brief Custom log message type enumeration
 * 
 * @details Defines vehicle-specific log message types for the antenna tracker.
 *          These message types are in addition to the standard ArduPilot log
 *          messages and are specific to antenna tracking functionality.
 * 
 * @note Only 32 custom message types are available to each vehicle type.
 *       These values are used as identifiers in the binary log format.
 * 
 * @warning Changing the order of these enumeration values will break
 *          compatibility with existing log files and analysis tools.
 *          New messages should be added at the end of the enumeration.
 * 
 * @par Message Limit: 32 custom messages maximum per vehicle type
 * @par Usage: Log message type identification in binary log format
 */
enum log_messages {
    /**
     * @brief Vehicle barometric data log message
     * 
     * @details Custom log message containing vehicle-specific barometric
     *          altitude and pressure information. Used for analyzing
     *          altitude tracking performance and barometric sensor health.
     * 
     * @note Contains barometric altitude, pressure, and temperature data
     * @par Log Fields: Altitude, pressure, temperature, calibration status
     * @par Update Rate: Typically 10-25 Hz
     */
    LOG_V_BAR_MSG,
    
    /**
     * @brief Vehicle position tracking log message
     * 
     * @details Custom log message containing detailed position tracking
     *          information including target coordinates, tracking errors,
     *          and servo positioning data specific to antenna tracking.
     * 
     * @note Contains comprehensive tracking performance data for analysis
     * @par Log Fields: Target position, tracking error, servo positions, signal strength
     * @par Update Rate: Typically 10-20 Hz
     */
    LOG_V_POS_MSG,
};
