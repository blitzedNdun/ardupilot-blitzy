/**
 * @file config.h
 * @brief Blimp autopilot build-time configuration definitions and default values
 * 
 * @details This file contains compile-time configuration macros and default values
 *          for the ArduPilot Blimp autopilot. These settings control hardware
 *          interfaces, safety parameters, operational defaults, and feature
 *          selection during the build process.
 *          
 *          Configuration values can be overridden by:
 *          - Board-specific configuration files (boards/*/board.h)
 *          - Build system defines (--define-macro in waf)
 *          - Custom configuration headers included before this file
 *          
 *          All values defined here represent safe defaults suitable for most
 *          blimp configurations and have been tested across multiple hardware
 *          platforms and operational scenarios.
 * 
 * @warning Modifying these values requires thorough testing as they directly
 *          affect flight safety, system behavior, and hardware integration
 * 
 * @note This file is included during firmware compilation and values cannot
 *       be changed at runtime. Use the parameter system for runtime configuration.
 * 
 * @see defines.h for feature flags and conditional compilation directives
 * @see Parameters.cpp for runtime-configurable parameters
 * 
 * Source: /Blimp/config.h
 */
#pragma once

#include "defines.h"

/**
 * @defgroup hardware_config Hardware Configuration and Connections
 * @brief Hardware abstraction layer configuration and board-specific settings
 * 
 * @details This section defines fundamental hardware interface configuration
 *          including board selection, timing parameters, and safety delays.
 *          These settings ensure proper hardware abstraction and provide
 *          consistent behavior across different flight controller platforms.
 * 
 * @{
 */

/**
 * @brief Hardware Abstraction Layer (HAL) board validation
 * 
 * @details CONFIG_HAL_BOARD must be defined by the build system to specify
 *          the target hardware platform. This ensures that board-specific
 *          drivers and configurations are properly selected during compilation.
 *          
 *          Valid values include:
 *          - HAL_BOARD_CHIBIOS (STM32-based flight controllers)
 *          - HAL_BOARD_LINUX (Linux-based companion computers)
 *          - HAL_BOARD_SITL (Software In The Loop simulation)
 * 
 * @warning Compilation will fail if CONFIG_HAL_BOARD is not defined
 * @note This value is automatically set by the build system based on board selection
 * @see libraries/AP_HAL/AP_HAL_Boards.h for available board types
 */
#ifndef CONFIG_HAL_BOARD
#error CONFIG_HAL_BOARD must be defined to build Blimp
#endif

/**
 * @brief Vehicle arming delay in seconds
 * 
 * @details Time delay between arming command acceptance and motor enablement.
 *          This safety feature provides operators time to ensure the vehicle
 *          is in a safe configuration before motors become active.
 *          
 *          During this delay period:
 *          - Pre-arm checks continue to be monitored
 *          - Vehicle can still be disarmed safely
 *          - Motors remain off but control surfaces may be active
 * 
 * @warning Reducing this value below 1.0 second may not provide adequate
 *          safety margin for operator reaction time
 * 
 * @note This is a build-time default; runtime configuration available via ARMING_DELAY parameter
 * @see libraries/AP_Arming/AP_Arming.cpp for arming state machine implementation
 */
#ifndef ARMING_DELAY_SEC
# define ARMING_DELAY_SEC 2.0f
#endif

/** @} */ // end of hardware_config group

/**
 * @defgroup pwm_communication PWM Control and Communication Configuration
 * @brief PWM output and MAVLink communication system configuration
 * 
 * @details This section configures PWM signal generation for actuator control
 *          and MAVLink communication parameters for ground control station
 *          integration and telemetry systems.
 * 
 * @{
 */

/**
 * @brief Default RC servo update frequency in Hz
 * 
 * @details PWM signal update rate for RC outputs including servos and ESCs.
 *          Higher frequencies provide smoother control response but may
 *          increase CPU load and electromagnetic interference.
 *          
 *          Typical values:
 *          - 50Hz: Standard analog servos
 *          - 490Hz: Digital servos and most ESCs
 *          - 1000Hz+: High-speed digital servos
 * 
 * @warning Some older analog servos may not respond correctly to frequencies
 *          above 60Hz and could be damaged by high-frequency signals
 * 
 * @note This is the default rate; individual channels can be configured
 *       differently via the BRD_PWM_COUNT parameter
 * @see libraries/SRV_Channel/SRV_Channel.cpp for PWM output implementation
 */
#ifndef RC_FAST_SPEED
#   define RC_FAST_SPEED 490
#endif

/**
 * @brief MAVLink system identifier for this vehicle
 * 
 * @details Unique identifier used in MAVLink protocol to distinguish this
 *          vehicle from others in multi-vehicle operations. Must be unique
 *          within the same network to prevent message routing conflicts.
 *          
 *          Valid range: 1-255
 *          - System ID 1: Primary vehicle (typical single-vehicle operations)
 *          - System ID 2-254: Additional vehicles in multi-vehicle setups
 *          - System ID 255: Reserved for ground control stations
 * 
 * @warning Duplicate system IDs in the same network will cause communication
 *          conflicts and unpredictable behavior
 * 
 * @note Runtime configuration available via SYSID_MYGCS parameter
 * @see libraries/GCS_MAVLink/GCS_Common.cpp for MAVLink protocol implementation
 */
#ifndef MAV_SYSTEM_ID
# define MAV_SYSTEM_ID          1
#endif

/** @} */ // end of pwm_communication group

/**
 * @defgroup gps_navigation GPS and Navigation Configuration
 * @brief GPS receiver configuration and navigation quality thresholds
 * 
 * @details This section defines GPS quality requirements and navigation
 *          accuracy thresholds used for pre-arm checks and flight safety
 *          validation. These values ensure adequate position accuracy
 *          before allowing autonomous operations.
 * 
 * @{
 */

/**
 * @brief GPS Horizontal Dilution of Precision (HDOP) threshold for pre-arm checks
 * 
 * @details Maximum acceptable HDOP value (×100) for GPS position accuracy
 *          during pre-arm validation. HDOP represents the geometric quality
 *          of GPS satellite constellation and directly affects position accuracy.
 *          
 *          HDOP interpretation (value ÷ 100):
 *          - <1.0: Excellent accuracy (±1-2m typical)
 *          - 1.0-2.0: Good accuracy (±2-5m typical)  
 *          - 2.0-5.0: Moderate accuracy (±5-10m typical)
 *          - >5.0: Poor accuracy (>10m typical)
 * 
 * @warning Setting this value too high (>500) may allow arming with
 *          insufficient GPS accuracy for safe autonomous flight
 * @warning This check is only active when geofencing is enabled
 * 
 * @note Value is stored as integer ×100 (140 = 1.40 HDOP)
 * @note Runtime configuration available via GPS_HDOP_GOOD parameter
 * @see libraries/AP_GPS/AP_GPS.cpp for GPS quality assessment implementation
 */
#ifndef GPS_HDOP_GOOD_DEFAULT
# define GPS_HDOP_GOOD_DEFAULT         140     // minimum hdop that represents a good position.  used during pre-arm checks if fence is enabled
#endif

/** @} */ // end of gps_navigation group

/**
 * @defgroup failsafe_config Failsafe System Configuration
 * @brief Safety system timeout and threshold configuration
 * 
 * @details This section defines critical safety timeouts and thresholds for
 *          various failsafe mechanisms. These values determine when the autopilot
 *          will trigger emergency procedures to maintain flight safety in the
 *          event of system failures or loss of external inputs.
 * 
 * @warning Modifying these values affects flight safety and should only be
 *          done with thorough understanding of failure modes and testing
 * 
 * @{
 */

/**
 * @brief Radio failsafe timeout when using RC override from ground station
 * 
 * @details Time in milliseconds before radio failsafe triggers when the
 *          ground control station is actively overriding RC inputs via
 *          MAVLink RC_CHANNELS_OVERRIDE messages.
 *          
 *          This timeout provides additional safety margin when GCS is
 *          controlling the vehicle remotely, allowing for network latency
 *          and processing delays while maintaining safety.
 * 
 * @warning Setting this value too low (<500ms) may cause false failsafe
 *          triggers due to normal network latency
 * @warning Setting this value too high (>5000ms) may delay critical failsafe
 *          response in case of actual communication failure
 * 
 * @note Runtime configuration available via FS_GCS_ENABLE parameter
 * @see libraries/AP_RCProtocol/AP_RCProtocol.cpp for RC override handling
 */
#ifndef FS_RADIO_RC_OVERRIDE_TIMEOUT_MS
# define FS_RADIO_RC_OVERRIDE_TIMEOUT_MS  1000    // RC Radio failsafe triggers after 1 second while using RC_override from ground station
#endif

/**
 * @brief Standard radio failsafe timeout in milliseconds
 * 
 * @details Time before radio failsafe triggers when no valid RC input
 *          is received from the transmitter. This is a critical safety
 *          parameter that prevents flyaways in case of RC link failure.
 *          
 *          Typical causes of RC signal loss:
 *          - Transmitter power failure or turned off
 *          - Receiver malfunction or power loss
 *          - RF interference or range exceeded
 *          - Antenna damage or disconnection
 * 
 * @warning Setting this value too low (<200ms) may cause false failsafe
 *          triggers due to normal RF interference or multi-path fading
 * @warning Setting this value too high (>2000ms) may delay critical failsafe
 *          response and allow dangerous vehicle behavior
 * 
 * @note This timeout should be longer than the RC transmitter frame rate
 * @note Runtime configuration available via FS_THR_ENABLE parameter
 * @see ArduCopter/radio.cpp for radio failsafe implementation
 */
#ifndef FS_RADIO_TIMEOUT_MS
#define FS_RADIO_TIMEOUT_MS            500     // RC Radio Failsafe triggers after 500 milliseconds with No RC Input
#endif

/**
 * @brief Terrain data availability failsafe timeout
 * 
 * @details Time in milliseconds before terrain failsafe triggers when
 *          terrain data is unavailable but required for terrain following
 *          or obstacle avoidance operations.
 *          
 *          Terrain data sources include:
 *          - Onboard terrain database (SRTM data)
 *          - Rangefinder measurements
 *          - External terrain services
 * 
 * @warning Terrain failsafe typically triggers Return-to-Launch (RTL) mode
 *          which may not be appropriate for all operational scenarios
 * 
 * @note Longer timeout allows for temporary terrain data interruptions
 * @note Runtime configuration available via TERRAIN_ENABLE parameter
 * @see libraries/AP_Terrain/AP_Terrain.cpp for terrain data management
 */
#ifndef FS_TERRAIN_TIMEOUT_MS
#define FS_TERRAIN_TIMEOUT_MS          5000     // 5 seconds of missing terrain data will trigger failsafe (RTL)
#endif

/**
 * @brief Maximum altitude disparity for pre-arm checks
 * 
 * @details Maximum allowed difference in centimeters between barometric
 *          altitude and inertial navigation altitude estimates during
 *          pre-arm validation. This check ensures sensor consistency
 *          before allowing armed flight.
 *          
 *          Large disparities may indicate:
 *          - Barometer calibration issues
 *          - EKF initialization problems  
 *          - Sensor hardware malfunctions
 *          - Environmental pressure changes
 * 
 * @warning Setting this value too high (>500cm) may allow arming with
 *          significant sensor disagreement, affecting altitude control accuracy
 * @warning Setting this value too low (<50cm) may prevent arming in
 *          normal atmospheric conditions with minor pressure variations
 * 
 * @note This check helps prevent altitude control problems during flight
 * @note Runtime configuration available via ARMING_CHECK parameter bitmask
 * @see libraries/AP_Arming/AP_Arming.cpp for pre-arm check implementation
 */
#ifndef PREARM_MAX_ALT_DISPARITY_CM
# define PREARM_MAX_ALT_DISPARITY_CM       100     // barometer and inertial nav altitude must be within this many centimeters
#endif

/**
 * @defgroup ekf_failsafe Extended Kalman Filter (EKF) Failsafe Configuration
 * @brief Navigation filter health monitoring and failsafe response
 * 
 * @details The EKF failsafe system monitors the health of the Extended Kalman
 *          Filter that provides critical navigation state estimation. When
 *          the filter exceeds variance thresholds or shows signs of divergence,
 *          failsafe actions are triggered to maintain flight safety.
 * 
 * @warning EKF failsafe activation indicates serious navigation problems
 *          that could lead to loss of position control or flyaway conditions
 * 
 * @{
 */

/**
 * @brief Default EKF failsafe action
 * 
 * @details Action to take when EKF failsafe is triggered due to poor
 *          navigation filter performance. Available actions include:
 *          - FS_EKF_ACTION_DISABLED: No action (not recommended)
 *          - FS_EKF_ACTION_WARN_ONLY: Warnings only, continue flight
 *          - FS_EKF_ACTION_LAND: Immediate emergency landing
 * 
 * @warning FS_EKF_ACTION_DISABLED should never be used in production
 *          as it disables critical navigation safety monitoring
 * @warning LAND action may not be appropriate for all flight phases
 *          (e.g., during takeoff or over unsuitable terrain)
 * 
 * @note Runtime configuration available via FS_EKF_ACTION parameter
 * @see libraries/AP_NavEKF2/AP_NavEKF2_core.cpp for EKF health monitoring
 */
#ifndef FS_EKF_ACTION_DEFAULT
# define FS_EKF_ACTION_DEFAULT         FS_EKF_ACTION_LAND  // EKF failsafe triggers land by default
#endif

/**
 * @brief EKF variance threshold for failsafe trigger
 * 
 * @details Normalized variance threshold above which EKF failsafe will
 *          be triggered. This value represents the maximum acceptable
 *          uncertainty in compass and velocity estimates before considering
 *          the navigation solution unreliable.
 *          
 *          Lower values (0.3-0.5): More sensitive, earlier detection
 *          Higher values (0.8-1.0): Less sensitive, later detection
 * 
 * @warning Setting this value too low (<0.3) may cause false failsafe
 *          triggers during normal maneuvering or turbulent conditions
 * @warning Setting this value too high (>1.0) may delay failsafe response
 *          until navigation has severely degraded
 * 
 * @note Value represents normalized variance where 1.0 indicates very poor
 *       navigation quality
 * @note Runtime configuration available via FS_EKF_THRESH parameter
 * @see libraries/AP_NavEKF3/AP_NavEKF3_core.cpp for variance calculation
 */
#ifndef FS_EKF_THRESHOLD_DEFAULT
# define FS_EKF_THRESHOLD_DEFAULT      0.8f    // EKF failsafe's default compass and velocity variance threshold above which the EKF failsafe will be triggered
#endif

/** @} */ // end of ekf_failsafe group
/** @} */ // end of failsafe_config group

/**
 * @defgroup flight_modes Default Flight Mode Configuration
 * @brief RC transmitter flight mode switch assignments
 * 
 * @details This section defines the default flight mode assignments for
 *          RC transmitter mode switch positions. These modes determine
 *          the level of automation and control authority distribution
 *          between pilot and autopilot systems.
 *          
 *          Flight modes available for blimps include:
 *          - MANUAL: Direct pilot control, no stabilization
 *          - STABILIZE: Attitude stabilization with pilot control
 *          - LOITER: Position hold with GPS assistance
 *          - AUTO: Autonomous mission execution
 *          - LAND: Autonomous landing sequence
 * 
 * @warning All modes default to MANUAL for safety, requiring explicit
 *          configuration before using autonomous modes
 * 
 * @note Runtime configuration available via FLTMODE1-6 parameters
 * @see Mode.h for complete list of available flight modes
 * 
 * @{
 */

/**
 * @brief Flight mode 1 assignment (typically mode switch position 1)
 * 
 * @details Default flight mode for RC transmitter mode switch position 1.
 *          MANUAL mode provides direct pilot control without any autopilot
 *          assistance or stabilization, ensuring safe default behavior.
 * 
 * @note MANUAL mode requires active pilot control at all times
 * @see mode_manual.cpp for MANUAL mode implementation
 */
#ifndef FLIGHT_MODE_1
# define FLIGHT_MODE_1                  Mode::Number::MANUAL
#endif

/**
 * @brief Flight mode 2 assignment (typically mode switch position 2)
 * 
 * @details Default flight mode for RC transmitter mode switch position 2.
 *          Defaults to MANUAL mode for consistent safe behavior across
 *          all switch positions until explicitly configured.
 */
#ifndef FLIGHT_MODE_2
# define FLIGHT_MODE_2                  Mode::Number::MANUAL
#endif

/**
 * @brief Flight mode 3 assignment (typically mode switch position 3)
 * 
 * @details Default flight mode for RC transmitter mode switch position 3.
 *          Defaults to MANUAL mode for consistent safe behavior across
 *          all switch positions until explicitly configured.
 */
#ifndef FLIGHT_MODE_3
# define FLIGHT_MODE_3                  Mode::Number::MANUAL
#endif

/**
 * @brief Flight mode 4 assignment (typically mode switch position 4)
 * 
 * @details Default flight mode for RC transmitter mode switch position 4.
 *          Defaults to MANUAL mode for consistent safe behavior across
 *          all switch positions until explicitly configured.
 */
#ifndef FLIGHT_MODE_4
# define FLIGHT_MODE_4                  Mode::Number::MANUAL
#endif

/**
 * @brief Flight mode 5 assignment (typically mode switch position 5)
 * 
 * @details Default flight mode for RC transmitter mode switch position 5.
 *          Defaults to MANUAL mode for consistent safe behavior across
 *          all switch positions until explicitly configured.
 */
#ifndef FLIGHT_MODE_5
# define FLIGHT_MODE_5                  Mode::Number::MANUAL
#endif

/**
 * @brief Flight mode 6 assignment (typically mode switch position 6)
 * 
 * @details Default flight mode for RC transmitter mode switch position 6.
 *          Defaults to MANUAL mode for consistent safe behavior across
 *          all switch positions until explicitly configured.
 */
#ifndef FLIGHT_MODE_6
# define FLIGHT_MODE_6                  Mode::Number::MANUAL
#endif

/** @} */ // end of flight_modes group

/**
 * @defgroup throttle_config Throttle Control and Failsafe Configuration
 * @brief Throttle input processing and safety monitoring
 * 
 * @details This section configures throttle input handling, failsafe detection,
 *          and automatic safety responses for throttle-related failures.
 *          These settings are critical for detecting pilot incapacitation
 *          or RC transmitter failures through throttle monitoring.
 * 
 * @{
 */

/**
 * @brief Throttle failsafe trigger value
 * 
 * @details PWM value below which throttle failsafe will be triggered,
 *          indicating potential RC transmitter failure or pilot emergency.
 *          This value should be set below the normal throttle idle position
 *          but above the PWM value generated during RF signal loss.
 *          
 *          Typical PWM ranges:
 *          - 1000-2000: Standard RC PWM range
 *          - 900-950: Signal loss or failsafe position
 *          - 975: Default trigger threshold
 * 
 * @warning Setting this value too high (>1100) may prevent normal low
 *          throttle operation and cause false failsafe triggers
 * @warning Setting this value too low (<900) may prevent detection of
 *          actual signal loss conditions
 * 
 * @note This failsafe only triggers when throttle failsafe is enabled
 * @note Runtime configuration available via FS_THR_VALUE parameter
 * @see libraries/AP_RCProtocol/AP_RCProtocol.cpp for PWM processing
 */
#ifndef FS_THR_VALUE_DEFAULT
# define FS_THR_VALUE_DEFAULT             975
#endif

/**
 * @brief Throttle input deadzone in PWM units
 * 
 * @details Deadzone around mid-throttle position where small throttle
 *          inputs are ignored to prevent unwanted altitude changes
 *          during position-hold flight modes (LOITER, AUTO, etc.).
 *          
 *          This deadzone helps maintain stable altitude control by:
 *          - Filtering out transmitter jitter and pilot micro-inputs
 *          - Providing clear intentional input detection
 *          - Reducing altitude hunting in autonomous modes
 * 
 * @warning Setting this value too large (>200) may make precise
 *          altitude control difficult and reduce pilot responsiveness
 * @warning Setting this value too small (<50) may cause altitude
 *          instability due to transmitter noise and pilot micro-inputs
 * 
 * @note Value represents ±deadzone around 1500µs mid-throttle position
 * @note Runtime configuration available via THR_DZ parameter
 * @see mode_loiter.cpp for deadzone implementation in position modes
 */
#ifndef THR_DZ_DEFAULT
# define THR_DZ_DEFAULT         100             // the deadzone above and below mid throttle while in althold or loiter
#endif

/**
 * @brief Automatic disarming delay in seconds
 * 
 * @details Time delay before automatic disarming occurs when the vehicle
 *          has landed and throttle is at minimum. This safety feature
 *          prevents prolonged armed state on the ground while allowing
 *          time for immediate takeoff if needed.
 *          
 *          Automatic disarming conditions:
 *          - Vehicle detected as landed
 *          - Throttle at minimum for full delay period
 *          - No pilot input detected
 *          - Motors not spinning
 * 
 * @warning Setting this value too short (<5 seconds) may cause unwanted
 *          disarming during normal ground operations or brief landings
 * @warning Setting this value too long (>30 seconds) may leave the
 *          vehicle armed unnecessarily, creating safety hazards
 * 
 * @note This feature helps prevent accidental motor activation on ground
 * @note Runtime configuration available via DISARM_DELAY parameter
 * @see libraries/AP_Arming/AP_Arming.cpp for auto-disarm logic
 */
#ifndef AUTO_DISARMING_DELAY
# define AUTO_DISARMING_DELAY  10
#endif

/** @} */ // end of throttle_config group

/**
 * @defgroup logging_config Data Logging Configuration
 * @brief Flight data logging system defaults and message selection
 * 
 * @details This section defines the default logging configuration for flight
 *          data recording. The logging system captures critical flight
 *          parameters for post-flight analysis, debugging, and performance
 *          evaluation. Each log type can be individually enabled/disabled
 *          to optimize storage usage and logging performance.
 * 
 * @{
 */

/**
 * @brief Default logging bitmask for enabled log message types
 * 
 * @details Bitmask defining which log message types are enabled by default.
 *          Each bit corresponds to a specific log message category:
 *          
 *          - MASK_LOG_ATTITUDE_MED: Vehicle attitude at medium rate
 *          - MASK_LOG_GPS: GPS position, velocity, and status
 *          - MASK_LOG_PM: Performance monitoring and system health
 *          - MASK_LOG_CTUN: Control tuning parameters and outputs
 *          - MASK_LOG_NTUN: Navigation tuning and waypoint progress
 *          - MASK_LOG_RCIN: RC receiver input channels
 *          - MASK_LOG_IMU: Inertial measurement unit data
 *          - MASK_LOG_CMD: Mission commands and mode changes
 *          - MASK_LOG_CURRENT: Battery current and power consumption
 *          - MASK_LOG_RCOUT: RC servo/motor output channels
 *          - MASK_LOG_OPTFLOW: Optical flow sensor data
 *          - MASK_LOG_COMPASS: Magnetometer readings and heading
 *          - MASK_LOG_CAMERA: Camera control and gimbal status
 *          - MASK_LOG_MOTBATT: Motor battery voltage monitoring
 * 
 * @warning Enabling all log types simultaneously may exceed storage
 *          bandwidth on slower storage media or cause buffer overflows
 * @warning Disabling critical logs (IMU, GPS, ATTITUDE) may prevent
 *          effective post-flight analysis and troubleshooting
 * 
 * @note This provides a balanced set of logs for general blimp operations
 * @note Runtime configuration available via LOG_BITMASK parameter
 * @note Additional log types can be enabled individually as needed
 * @see libraries/AP_Logger/LogStructure.h for complete log message definitions
 * @see libraries/AP_Logger/AP_Logger.cpp for logging system implementation
 */
#ifndef DEFAULT_LOG_BITMASK
# define DEFAULT_LOG_BITMASK \
    MASK_LOG_ATTITUDE_MED | \
    MASK_LOG_GPS | \
    MASK_LOG_PM | \
    MASK_LOG_CTUN | \
    MASK_LOG_NTUN | \
    MASK_LOG_RCIN | \
    MASK_LOG_IMU | \
    MASK_LOG_CMD | \
    MASK_LOG_CURRENT | \
    MASK_LOG_RCOUT | \
    MASK_LOG_OPTFLOW | \
    MASK_LOG_COMPASS | \
    MASK_LOG_CAMERA | \
    MASK_LOG_MOTBATT
#endif

/** @} */ // end of logging_config group

/**
 * @defgroup rc_vehicle_config RC Control and Vehicle Configuration
 * @brief RC channel assignments and vehicle frame type configuration
 * 
 * @details This section defines RC channel assignments for flight mode
 *          control and default vehicle frame type configuration. These
 *          settings establish the interface between pilot controls and
 *          autopilot systems.
 * 
 * @{
 */

/**
 * @brief Default RC channel for flight mode selection
 * 
 * @details RC input channel number (1-based) used for flight mode switch
 *          control. This channel typically connects to a multi-position
 *          switch on the RC transmitter allowing pilots to select between
 *          different flight modes during operation.
 *          
 *          Channel assignments:
 *          - Channel 1-4: Primary flight controls (roll, pitch, throttle, yaw)
 *          - Channel 5-6: Auxiliary functions (mode, tuning)
 *          - Channel 7+: Additional switches and controls
 * 
 * @warning Ensure the selected channel is not used for primary flight
 *          controls to prevent control conflicts
 * @warning Verify transmitter channel assignment matches this configuration
 *          before first flight to prevent unexpected mode changes
 * 
 * @note Channel 5 is commonly used for mode selection on standard RC setups
 * @note Runtime configuration available via FLTMODE_CH parameter
 * @see libraries/SRV_Channel/SRV_Channel.cpp for channel mapping
 */
#ifndef CH_MODE_DEFAULT
# define CH_MODE_DEFAULT   5
#endif

/**
 * @brief Default vehicle frame type configuration
 * 
 * @details Specifies the default motor and fin configuration for blimp
 *          vehicles. The AIRFISH frame type represents a standard blimp
 *          configuration with vectored thrust capability for full 6DOF
 *          (six degrees of freedom) control.
 *          
 *          AIRFISH configuration features:
 *          - Vectored thrust motors for horizontal movement
 *          - Vertical thrust capability for altitude control
 *          - Fin surfaces for directional stability
 *          - 6DOF control authority (X, Y, Z translation + roll, pitch, yaw)
 * 
 * @warning Frame type must match actual vehicle hardware configuration
 *          to ensure proper motor mixing and control authority
 * @warning Incorrect frame type may result in inverted controls,
 *          reduced performance, or loss of control
 * 
 * @note This setting affects motor mixing algorithms and control allocation
 * @note Runtime configuration may be available via frame-specific parameters
 * @see libraries/AP_Motors/AP_Motors.cpp for motor mixing implementation
 * @see Fins.h for available frame type definitions
 */
#ifndef HAL_FRAME_TYPE_DEFAULT
#define HAL_FRAME_TYPE_DEFAULT Fins::MOTOR_FRAME_TYPE_AIRFISH
#endif

/** @} */ // end of rc_vehicle_config group
