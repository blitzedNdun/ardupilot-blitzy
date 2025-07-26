/**
 * @file defines.h
 * @brief ArduSub constant definitions and enumerations for underwater vehicle operations
 * 
 * @details This file contains all submarine-specific constants, enumerations, and definitions
 *          used throughout the ArduSub autopilot system. These definitions control various
 *          aspects of underwater vehicle behavior including surface/bottom detection,
 *          autopilot yaw modes, failsafe configurations, and logging parameters.
 * 
 * @note All timing constants are specified in seconds unless otherwise noted
 * @warning Modifying these constants can significantly affect vehicle safety and performance
 */

#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

/**
 * @brief Bottom detector trigger time threshold in seconds
 * 
 * @details Time duration that the submarine must detect bottom contact before
 *          triggering bottom detection logic. This prevents false positives from
 *          temporary rangefinder anomalies or brief bottom contact during maneuvers.
 * 
 * @note This constant is used by the terrain following and collision avoidance systems
 * @warning Setting this value too low may cause false bottom detections and unwanted mode changes
 */
#define BOTTOM_DETECTOR_TRIGGER_SEC 1.0

/**
 * @brief Surface detector trigger time threshold in seconds
 * 
 * @details Time duration that the submarine must detect surface proximity before
 *          triggering surface detection logic. Prevents false surface detection from
 *          waves, debris, or temporary sensor readings near the water surface.
 * 
 * @note Used in automatic surfacing routines and surface-following modes
 * @warning Values below 0.5 seconds may cause erratic surface behavior in rough water conditions
 */
#define SURFACE_DETECTOR_TRIGGER_SEC 1.0

/**
 * @brief Automatic surface operation state enumeration
 * 
 * @details Defines the operational states used during automatic surfacing procedures.
 *          The submarine follows a two-phase surfacing process: first navigating to
 *          the desired surface location, then performing a controlled ascent to surface.
 * 
 * @note State transitions occur automatically based on position accuracy and depth readings
 * @warning Manual mode override is always available during automatic surfacing operations
 */
enum AutoSurfaceState {
    /**
     * @brief Navigate horizontally to target surface location
     * @details Vehicle maintains current depth while moving to the specified surface coordinates.
     *          GPS position (if available) or last known position is used as the target reference.
     */
    AUTO_SURFACE_STATE_GO_TO_LOCATION,
    
    /**
     * @brief Ascend vertically to surface
     * @details Vehicle performs controlled vertical ascent while maintaining horizontal position.
     *          Ascent rate is limited by safety parameters to prevent rapid decompression effects.
     */
    AUTO_SURFACE_STATE_ASCEND
};

/**
 * @brief Autopilot yaw control mode enumeration for underwater navigation
 * 
 * @details Defines different yaw (heading) control strategies used during autonomous
 *          and semi-autonomous underwater navigation. Each mode determines how the
 *          submarine's heading is controlled during mission execution and waypoint following.
 * 
 * @note Yaw mode transitions occur automatically based on mission commands and flight mode changes
 * @warning Some modes override manual yaw input - pilot override may require mode change
 */
enum autopilot_yaw_mode {
    /**
     * @brief Pilot maintains direct heading control
     * @details Manual yaw stick input controls submarine heading directly.
     *          Commonly used in manual, depth hold, and position hold modes.
     * @note Allows continuous pilot yaw input override
     * @warning No automatic heading correction - pilot responsible for obstacle avoidance
     */
    AUTO_YAW_HOLD = 0,
    
    /**
     * @brief Automatically point toward next mission waypoint
     * @details Submarine heading automatically tracks toward the next navigation waypoint.
     *          Yaw control is fully automated with no pilot input accepted.
     * @note Optimal for straight-line underwater navigation between waypoints
     * @warning Manual yaw input is ignored in this mode
     */
    AUTO_YAW_LOOK_AT_NEXT_WP = 1,
    
    /**
     * @brief Point toward Region of Interest (ROI) location
     * @details Submarine heading continuously tracks toward a specified ROI coordinate.
     *          Useful for camera gimbal orientation and survey operations.
     * @note ROI coordinates are stored in roi_WP global variable
     * @warning Manual yaw input is ignored - camera/sensor pointing takes priority
     */
    AUTO_YAW_ROI = 2,
    
    /**
     * @brief Maintain specific heading angle
     * @details Submarine holds a commanded heading angle in degrees (0-360).
     *          Used for specific orientation requirements or survey patterns.
     * @note Heading angle specified in mission commands or parameters
     * @warning Manual yaw input is ignored - precise heading control active
     */
    AUTO_YAW_LOOK_AT_HEADING = 3,
    
    /**
     * @brief Point in current direction of movement
     * @details Submarine heading aligns with its velocity vector direction.
     *          Useful for efficient hydrodynamic flight through water.
     * @note Heading updates dynamically based on actual movement direction
     * @warning May cause heading oscillations during slow-speed maneuvers
     */
    AUTO_YAW_LOOK_AHEAD = 4,
    
    /**
     * @brief Reset to heading at motor arming time
     * @details Submarine returns to the heading it had when motors were initially armed.
     *          Provides consistent reference point for mission planning.
     * @note Armed heading is stored during the arming sequence
     * @warning Original heading may not be suitable for current mission requirements
     */
    AUTO_YAW_RESETTOARMEDYAW = 5,
    
    /**
     * @brief Correct cross-track error during line following
     * @details Actively steers submarine to maintain planned track line between waypoints.
     *          Compensates for water currents and drift during mission execution.
     * @note Crosstrack error is calculated perpendicular to the desired flight path
     * @warning May cause aggressive heading changes in strong current conditions
     */
    AUTO_YAW_CORRECT_XTRACK = 6,
    
    /**
     * @brief Direct yaw rate control mode
     * @details Submarine heading changes at a specified rate in degrees per second.
     *          Provides smooth, predictable heading changes for survey patterns.
     * @note Yaw rate limits are enforced to prevent aggressive maneuvers
     * @warning Continuous rate input may cause unlimited rotation
     */
    AUTO_YAW_RATE = 7
};

/**
 * @brief Acrobatic flight trainer assistance levels for underwater operations
 * 
 * @details Defines different levels of flight assistance available in Acro mode.
 *          Acro trainer helps pilots learn manual control while providing safety
 *          assistance to prevent loss of control in underwater environments.
 * 
 * @note Trainer level can be adjusted via ACRO_TRAINER parameter
 * @warning Higher assistance levels may mask control deficiencies during training
 */

/**
 * @brief Acro trainer completely disabled
 * @details Pure manual control with no automated assistance or limiting.
 *          Pilot has full control authority over all axes without intervention.
 * @warning Requires experienced pilot - no safety assistance provided
 */
#define ACRO_TRAINER_DISABLED   0

/**
 * @brief Automatic attitude leveling assistance
 * @details Returns submarine to level attitude when sticks are released.
 *          Prevents uncontrolled rotations and provides recovery assistance.
 * @note Attitude leveling engages after 0.5 seconds of neutral stick input
 * @warning May interfere with intentional inverted flight operations
 */
#define ACRO_TRAINER_LEVELING   1

/**
 * @brief Limited angle trainer with automatic recovery
 * @details Restricts maximum roll/pitch angles and provides leveling assistance.
 *          Combines angle limiting with automatic attitude recovery features.
 * @note Maximum angles are configurable via ACRO_RP_P parameter (default 45°)
 * @warning Angle limits may prevent advanced acrobatic maneuvers
 */
#define ACRO_TRAINER_LIMITED    2

/**
 * @brief Yaw behavior control during autonomous missions
 * 
 * @details Defines different yaw control strategies during waypoint navigation and RTL operations.
 *          These settings control how the submarine's heading is managed during autonomous
 *          flight modes, balancing navigation efficiency with operational requirements.
 * 
 * @note Configured via WP_YAW_BEHAVIOR parameter - changes take effect immediately
 * @warning Some behaviors may override manual yaw input during autonomous modes
 */

/**
 * @brief No automatic yaw control during missions
 * @details Autopilot never controls submarine heading during missions or RTL.
 *          Manual yaw input or DO_CONDITIONAL_YAW mission commands control heading.
 * @note Provides maximum pilot control over vehicle orientation
 * @warning May result in inefficient flight paths and increased mission time
 */
#define WP_YAW_BEHAVIOR_NONE                          0

/**
 * @brief Face next waypoint during all autonomous operations
 * @details Submarine automatically points toward next mission waypoint and home during RTL.
 *          Optimizes hydrodynamic efficiency by reducing drag during underwater navigation.
 * @note Most efficient setting for straight-line underwater missions
 * @warning May cause continuous heading adjustments in complex mission patterns
 */
#define WP_YAW_BEHAVIOR_LOOK_AT_NEXT_WP               1

/**
 * @brief Face next waypoint except during RTL operations
 * @details Points toward next waypoint during missions but maintains current heading during RTL.
 *          Allows controlled heading during return-to-launch while optimizing mission efficiency.
 * @note Useful when RTL heading requirements differ from mission navigation needs
 * @warning RTL may be less efficient due to non-optimal heading alignment
 */
#define WP_YAW_BEHAVIOR_LOOK_AT_NEXT_WP_EXCEPT_RTL    2

/**
 * @brief Look ahead in direction of movement
 * @details Submarine heading aligns with its velocity vector during missions and RTL.
 *          Provides smooth flight characteristics similar to traditional aircraft behavior.
 * @note Optimized for vehicles with distinct forward/aft hydrodynamic characteristics
 * @warning May cause heading lag during rapid direction changes
 */
#define WP_YAW_BEHAVIOR_LOOK_AHEAD                    3

/**
 * @brief Correct cross-track error with yaw adjustments
 * @details Uses yaw control to maintain precise track lines between waypoints.
 *          Points toward intermediate position targets to minimize navigation errors.
 * @note Essential for precise survey patterns and scientific data collection
 * @warning May cause frequent heading adjustments in current or turbulent water
 */
#define WP_YAW_BEHAVIOR_CORRECT_XTRACK                4



/**
 * @brief Submarine-specific logging message type enumeration
 * 
 * @details Defines custom logging message types available to ArduSub for vehicle-specific
 *          data recording. These messages complement standard ArduPilot logging to provide
 *          underwater-specific telemetry and debugging information.
 * 
 * @note Only 32 total message types are available to vehicle-specific implementations
 * @warning Adding new message types requires careful memory management and storage planning
 */
enum LoggingParameters {
    /**
     * @brief Control system tuning and performance data
     * @details Logs PID controller performance, setpoints, and tuning parameters.
     *          Essential for analyzing underwater control system behavior and optimization.
     */
    LOG_CONTROL_TUNING_MSG,
    
    /**
     * @brief 16-bit signed integer data logging
     * @details Generic message type for logging signed integer values.
     *          Used for sensor readings, error codes, and discrete state information.
     */
    LOG_DATA_INT16_MSG,
    
    /**
     * @brief 16-bit unsigned integer data logging
     * @details Generic message type for logging unsigned integer values.
     *          Common for counters, flags, and positive-only measurements.
     */
    LOG_DATA_UINT16_MSG,
    
    /**
     * @brief 32-bit signed integer data logging
     * @details Generic message type for logging larger signed integer values.
     *          Used for timestamps, large sensor readings, and accumulated values.
     */
    LOG_DATA_INT32_MSG,
    
    /**
     * @brief 32-bit unsigned integer data logging
     * @details Generic message type for logging larger unsigned integer values.
     *          Common for system counters, memory usage, and large positive measurements.
     */
    LOG_DATA_UINT32_MSG,
    
    /**
     * @brief Floating-point data logging
     * @details Generic message type for logging real-number values.
     *          Used for precise measurements, calculated values, and scientific data.
     */
    LOG_DATA_FLOAT_MSG,
    
    /**
     * @brief Guided mode target position and velocity data
     * @details Logs commanded target positions and velocities in guided flight mode.
     *          Critical for analyzing autonomous navigation performance and debugging.
     */
    LOG_GUIDEDTARGET_MSG
};

/**
 * @brief Data logging control bitmasks for selective recording
 * 
 * @details These bitmask constants control which data types are recorded to onboard logs.
 *          Multiple masks can be combined using bitwise OR operations to enable
 *          selective logging based on mission requirements and storage constraints.
 * 
 * @note Bitmasks are used with LOG_BITMASK parameter to configure logging
 * @warning Enabling all logging options may exceed storage capacity during long missions
 */

/**
 * @brief High-rate attitude data logging (typically 400Hz)
 * @details Logs roll, pitch, and yaw angles at maximum control loop rate.
 *          Essential for analyzing attitude control performance and vibration effects.
 * @warning High storage usage - use only for detailed attitude analysis
 */
#define MASK_LOG_ATTITUDE_FAST          (1<<0)

/**
 * @brief Medium-rate attitude data logging (typically 25Hz)
 * @details Logs attitude data at reduced rate for general flight analysis.
 *          Good balance between detail and storage efficiency for most operations.
 * @note Recommended setting for routine underwater missions
 */
#define MASK_LOG_ATTITUDE_MED           (1<<1)

/**
 * @brief GPS position and navigation data logging
 * @details Records GPS coordinates, velocity, accuracy, and satellite information.
 *          Critical for post-flight navigation analysis and GPS performance evaluation.
 * @note Essential for surface operations and position reference when submerged
 */
#define MASK_LOG_GPS                    (1<<2)

/**
 * @brief Power management and battery monitoring data
 * @details Logs battery voltage, current draw, power consumption, and remaining capacity.
 *          Vital for analyzing power budget and predicting mission endurance.
 * @warning Power data essential for safe underwater operations - always enable
 */
#define MASK_LOG_PM                     (1<<3)

/**
 * @brief Control tuning parameters and performance metrics
 * @details Records PID gains, controller outputs, and tuning-related data.
 *          Used for control system optimization and performance analysis.
 * @note Enable during initial setup and after parameter changes
 */
#define MASK_LOG_CTUN                   (1<<4)

/**
 * @brief Navigation tuning and waypoint tracking data
 * @details Logs navigation controller performance, waypoint progress, and tracking errors.
 *          Essential for analyzing autonomous navigation accuracy and efficiency.
 * @note Critical for mission planning optimization and navigation troubleshooting
 */
#define MASK_LOG_NTUN                   (1<<5)

/**
 * @brief RC receiver input channels and pilot commands
 * @details Records all RC input values, failsafe status, and pilot control inputs.
 *          Important for analyzing pilot technique and diagnosing control issues.
 * @note Useful for training analysis and control system validation
 */
#define MASK_LOG_RCIN                   (1<<6)

/**
 * @brief Inertial Measurement Unit data at standard rate
 * @details Logs accelerometer and gyroscope readings at normal logging frequency.
 *          Provides inertial navigation data and vibration analysis capability.
 * @note Standard IMU logging sufficient for most underwater operations
 */
#define MASK_LOG_IMU                    (1<<7)

/**
 * @brief Mission command execution and waypoint data
 * @details Records mission command processing, waypoint arrivals, and autonomous actions.
 *          Essential for debugging autonomous missions and verifying command execution.
 * @warning Critical for autonomous mission validation - always enable for AUTO mode
 */
#define MASK_LOG_CMD                    (1<<8)

/**
 * @brief Current sensor and power consumption monitoring
 * @details Logs detailed current measurements from all power monitoring systems.
 *          Provides granular power analysis for system optimization.
 * @note Complements PM logging with more detailed current measurement data
 */
#define MASK_LOG_CURRENT                (1<<9)

/**
 * @brief RC output channels and motor/servo commands
 * @details Records PWM outputs sent to motors and servos.
 *          Critical for analyzing actuator commands and diagnosing control issues.
 * @note Essential for propulsion system analysis and motor mixing validation
 */
#define MASK_LOG_RCOUT                  (1<<10)

/**
 * @brief Optical flow sensor data and velocity measurements
 * @details Logs optical flow readings used for underwater velocity estimation.
 *          Important when GPS is unavailable during submerged operations.
 * @note Enable when using optical flow for navigation below surface
 */
#define MASK_LOG_OPTFLOW                (1<<11)

/**
 * @brief PID controller detailed performance data
 * @details Records detailed PID controller inputs, outputs, and error terms.
 *          Used for advanced control system tuning and performance optimization.
 * @note Enable during tuning sessions - high storage usage
 */
#define MASK_LOG_PID                    (1<<12)

/**
 * @brief Compass and magnetometer sensor data
 * @details Logs magnetic field readings and heading calculations.
 *          Important for analyzing magnetic interference and heading accuracy.
 * @note Critical underwater where GPS compass may be unavailable
 */
#define MASK_LOG_COMPASS                (1<<13)

/**
 * @brief Camera and gimbal control data
 * @details Records camera trigger events, gimbal positions, and imaging data.
 *          Essential for coordinating navigation with photography/survey missions.
 * @note Enable for scientific missions requiring photo/video correlation
 */
#define MASK_LOG_CAMERA                 (1<<15)

/**
 * @brief Motor and battery telemetry from smart components
 * @details Logs detailed telemetry from intelligent motors and battery systems.
 *          Provides component-level health monitoring and performance data.
 * @note Enable for systems with CAN bus motors or smart battery packs
 */
#define MASK_LOG_MOTBATT                (1UL<<17)

/**
 * @brief High-rate IMU data logging (typically 1kHz+)
 * @details Records inertial sensor data at maximum available rate.
 *          Used for detailed vibration analysis and high-frequency dynamics study.
 * @warning Very high storage usage - use only for specific vibration analysis
 */
#define MASK_LOG_IMU_FAST               (1UL<<18)

/**
 * @brief Raw IMU sensor readings before filtering
 * @details Logs unfiltered accelerometer and gyroscope data.
 *          Useful for sensor validation and filter algorithm development.
 * @warning Extremely high data rate - use sparingly for sensor analysis only
 */
#define MASK_LOG_IMU_RAW                (1UL<<19)

/**
 * @brief Enable all available logging options
 * @details Bitmask that activates all available logging types simultaneously.
 *          Provides complete system data recording for comprehensive analysis.
 * @warning Maximum storage usage - ensure adequate storage capacity available
 */
#define MASK_LOG_ANY                    0xFFFF

/**
 * @brief Ground Control Station (GCS) failsafe configuration
 * 
 * @details Defines failsafe behavior when communication with ground control station is lost.
 *          Critical safety system for underwater vehicles that may lose surface communication.
 * 
 * @note GCS failsafe monitors MAVLink heartbeat messages from ground station
 * @warning Loss of GCS communication underwater requires autonomous decision making
 */

/**
 * @brief GCS failsafe enable/disable flag
 * @details Controls whether GCS communication monitoring is active.
 *          Set to 0 to disable GCS failsafe, 1 to enable monitoring.
 * @note Default disabled - must be explicitly enabled for safety
 * @warning Disabling GCS failsafe removes communication loss protection
 */
#ifndef FS_GCS
# define FS_GCS                        0
#endif

/**
 * @brief GCS communication timeout threshold in seconds
 * @details Time duration without GCS heartbeat before triggering failsafe action.
 *          Longer timeouts reduce false triggers but delay emergency response.
 * @note Default 5.0 seconds balances responsiveness with communication reliability
 * @warning Values below 2.0 seconds may cause false failsafe triggers from normal communication delays
 */
#ifndef FS_GCS_TIMEOUT_S
# define FS_GCS_TIMEOUT_S             5.0
#endif

/**
 * @brief Terrain data and rangefinder failsafe configuration
 * 
 * @details Defines failsafe behavior when terrain data or rangefinder becomes unavailable.
 *          Critical for underwater navigation near bottom or in confined spaces.
 */

/**
 * @brief Terrain data timeout threshold in milliseconds
 * @details Time duration without valid terrain/rangefinder data before triggering failsafe.
 *          Used to detect loss of bottom-following capability or terrain awareness.
 * @note Default 1000ms (1 second) provides rapid response to terrain sensor loss
 * @warning Shorter timeouts may cause false triggers from temporary sensor dropouts
 */
#ifndef FS_TERRAIN_TIMEOUT_MS
#define FS_TERRAIN_TIMEOUT_MS          1000
#endif

/**
 * @brief Extended Kalman Filter (EKF) failsafe system configuration
 * 
 * @details Monitors EKF navigation filter health and triggers safety actions when
 *          position/velocity estimation becomes unreliable. Critical for preventing
 *          navigation failures that could lead to vehicle loss underwater.
 * 
 * @note EKF monitors compass variance, velocity variance, and position accuracy
 * @warning EKF failures underwater can be catastrophic - conservative thresholds recommended
 */

/**
 * @brief EKF failsafe completely disabled
 * @details No monitoring of EKF health or automatic safety actions.
 *          All navigation filter monitoring is bypassed.
 * @warning Disabling EKF monitoring removes critical navigation safety protection
 */
#define FS_EKF_ACTION_DISABLED                0

/**
 * @brief EKF failsafe warning only mode
 * @details Monitors EKF health and sends warnings to ground control station.
 *          No automatic vehicle actions taken - pilot must respond to warnings.
 * @note Provides awareness without automatic intervention
 * @warning Pilot must monitor warnings and take manual action when underwater
 */
#define FS_EKF_ACTION_WARN_ONLY               1

/**
 * @brief EKF failsafe automatic disarm action
 * @details Automatically disarms vehicle when EKF health falls below threshold.
 *          Prevents continued operation with unreliable navigation information.
 * @note Most conservative action - immediately stops all motor output
 * @warning Automatic disarm underwater will cause uncontrolled descent
 */
#define FS_EKF_ACTION_DISARM                  2

/**
 * @brief Default EKF failsafe action setting
 * @details Factory default setting for EKF failsafe behavior.
 *          Conservative disabled setting requires explicit configuration.
 * @note Disabled by default - operator must choose appropriate action for mission
 * @warning Default disabled setting provides no EKF failure protection
 */
#ifndef FS_EKF_ACTION_DEFAULT
# define FS_EKF_ACTION_DEFAULT         FS_EKF_ACTION_DISABLED
#endif

/**
 * @brief Default EKF variance threshold for failsafe trigger
 * @details Normalized variance threshold (0.0-1.0) above which EKF is considered unhealthy.
 *          Combines compass and velocity variance measurements for overall health assessment.
 * @note Default 0.8 represents 80% of maximum acceptable variance
 * @warning Lower thresholds increase sensitivity but may cause false triggers in turbulent water
 */
#ifndef FS_EKF_THRESHOLD_DEFAULT
# define FS_EKF_THRESHOLD_DEFAULT      0.8f
#endif

/**
 * @brief GCS failsafe action definitions for communication loss response
 * 
 * @details Defines available automatic responses when ground control station
 *          communication is lost. Actions range from passive monitoring to
 *          active safety maneuvers appropriate for underwater operations.
 * 
 * @note Configured via FS_GCS_ENABLE parameter - choose based on mission risk profile
 * @warning Surface action may be dangerous in confined underwater environments
 */

/**
 * @brief GCS failsafe monitoring disabled
 * @details No monitoring of GCS communication status or automatic actions.
 *          Vehicle continues current operation regardless of communication loss.
 * @warning Provides no protection against communication loss scenarios
 */
#define FS_GCS_DISABLED     0

/**
 * @brief GCS failsafe warning only mode
 * @details Monitors GCS communication and sends warnings to all connected ground stations.
 *          Useful when multiple GCS links are available for redundancy.
 * @note Assumes backup communication links are available for warning delivery
 * @warning No automatic vehicle action - relies on backup communication and pilot response
 */
#define FS_GCS_WARN_ONLY    1

/**
 * @brief GCS failsafe automatic disarm action
 * @details Immediately disarms vehicle when GCS communication is lost.
 *          Most conservative response to prevent uncontrolled operation.
 * @note Stops all motor output - vehicle will sink or drift with currents
 * @warning Automatic disarm underwater will cause uncontrolled descent to bottom
 */
#define FS_GCS_DISARM       2

/**
 * @brief GCS failsafe depth/position hold mode
 * @details Switches to depth hold mode or position hold if GPS available.
 *          Maintains current position and depth while awaiting communication recovery.
 * @note Ideal for maintaining station during temporary communication loss
 * @warning Requires functional depth control and adequate battery for extended hold
 */
#define FS_GCS_HOLD         3

/**
 * @brief GCS failsafe emergency surface mode
 * @details Automatically switches to surface mode for emergency GPS recovery.
 *          Attempts to restore communication by surfacing to GPS coverage area.
 * @note Best option for open water operations where surfacing is safe
 * @warning May be dangerous in overhead environments, confined spaces, or near obstacles
 */
#define FS_GCS_SURFACE      4

/**
 * @brief Water leak detection failsafe configuration
 * 
 * @details Defines automatic responses to water ingress detection inside vehicle compartments.
 *          Critical safety system for underwater vehicles to prevent catastrophic flooding.
 * 
 * @note Requires leak detection sensors installed in watertight compartments
 * @warning Water ingress is a critical emergency requiring immediate action
 */

/**
 * @brief Leak detection failsafe disabled
 * @details No monitoring of leak detection sensors or automatic actions.
 *          Leak detection hardware may still log data but triggers no responses.
 * @warning Disabling leak protection removes critical flood prevention safety
 */
#define FS_LEAK_DISABLED    0

/**
 * @brief Leak detection warning only mode
 * @details Monitors leak sensors and sends alerts to ground control station.
 *          No automatic vehicle actions - relies on pilot response to warnings.
 * @note Useful when pilot judgment is preferred over automatic emergency responses
 * @warning Pilot must respond immediately to leak warnings to prevent vehicle loss
 */
#define FS_LEAK_WARN_ONLY   1

/**
 * @brief Leak detection emergency surface mode
 * @details Automatically switches to surface mode when water ingress is detected.
 *          Attempts emergency surfacing to prevent total flooding and vehicle loss.
 * @note Most appropriate response - removes vehicle from pressure environment
 * @warning May surface in dangerous locations - consider mission area restrictions
 */
#define FS_LEAK_SURFACE     2

/**
 * @brief Internal pressure monitoring and failsafe system
 * 
 * @details Monitors internal compartment pressure to detect pressure vessel integrity issues.
 *          High internal pressure may indicate seal failure, thermal expansion, or equipment malfunction.
 * 
 * @note Pressure values in Pascal (Pa) - 105000 Pa = 1.05 bar = ~1.04 atmospheres
 * @warning Excessive internal pressure can damage electronics and compromise watertight seals
 */

/**
 * @brief Default maximum internal pressure threshold in Pascal
 * @details Pressure level above which internal pressure failsafe is triggered.
 *          Set to 105000 Pa (1.05 bar) to allow for thermal expansion and altitude variations.
 * @note Standard atmospheric pressure is 101325 Pa at sea level
 * @warning Lower thresholds may cause false triggers from normal thermal cycling
 */
#define FS_PRESS_MAX_DEFAULT    105000

/**
 * @brief Internal pressure monitoring disabled
 * @details No monitoring of internal pressure or automatic failsafe actions.
 *          Pressure sensor data may still be logged but triggers no responses.
 * @warning Disabling pressure monitoring removes protection against pressure vessel failures
 */
#define FS_PRESS_DISABLED       0

/**
 * @brief Internal pressure warning only mode
 * @details Monitors internal pressure and sends alerts when threshold exceeded.
 *          No automatic vehicle actions - pilot must respond to pressure warnings.
 * @note Allows pilot assessment of pressure conditions before taking action
 * @warning High pressure conditions require immediate attention to prevent equipment damage
 */
#define FS_PRESS_WARN_ONLY      1

/**
 * @brief Internal temperature monitoring and failsafe system
 * 
 * @details Monitors internal compartment temperature to prevent equipment overheating.
 *          High temperatures can damage electronics, reduce battery performance, and affect
 *          pressure vessel integrity through thermal expansion.
 * 
 * @note Temperature values in degrees Celsius - consider ambient water temperature and equipment heat generation
 * @warning Excessive temperatures can cause permanent equipment damage and safety hazards
 */

/**
 * @brief Default maximum internal temperature threshold in degrees Celsius
 * @details Temperature level above which internal temperature failsafe is triggered.
 *          Set to 62°C to protect electronics while allowing for equipment heat generation.
 * @note Most electronics rated for operation up to 70-85°C - provides safety margin
 * @warning Lower thresholds may cause false triggers during normal high-load operations
 */
#define FS_TEMP_MAX_DEFAULT     62

/**
 * @brief Internal temperature monitoring disabled
 * @details No monitoring of internal temperature or automatic failsafe actions.
 *          Temperature sensor data may still be logged but triggers no responses.
 * @warning Disabling temperature monitoring removes protection against equipment overheating
 */
#define FS_TEMP_DISABLED        0

/**
 * @brief Internal temperature warning only mode
 * @details Monitors internal temperature and sends alerts when threshold exceeded.
 *          No automatic vehicle actions - pilot must respond to temperature warnings.
 * @note Allows pilot assessment of thermal conditions and load reduction strategies
 * @warning High temperature conditions require immediate action to prevent equipment damage
 */
#define FS_TEMP_WARN_ONLY       1

/**
 * @brief Crash detection failsafe configuration
 * 
 * @details Defines responses to crash or collision detection based on accelerometer
 *          and gyroscope readings. Detects sudden impacts or uncontrolled motion
 *          that may indicate collision with obstacles or bottom impact.
 * 
 * @note Crash detection uses IMU data to identify abnormal acceleration/rotation patterns
 * @warning False crash detection may trigger inappropriate responses during aggressive maneuvers
 */

/**
 * @brief Crash detection failsafe disabled
 * @details No monitoring for crash conditions or automatic safety responses.
 *          Vehicle continues operation regardless of impact detection algorithms.
 * @warning Disabling crash detection removes protection against collision scenarios
 */
#define FS_CRASH_DISABLED  0

/**
 * @brief Crash detection warning only mode
 * @details Monitors for crash conditions and sends alerts to ground control station.
 *          No automatic vehicle actions - pilot evaluates crash warnings.
 * @note Useful for logging collision events without automatic intervention
 * @warning Pilot must respond quickly to crash warnings to prevent further damage
 */
#define FS_CRASH_WARN_ONLY 1

/**
 * @brief Crash detection automatic disarm
 * @details Immediately disarms vehicle when crash conditions are detected.
 *          Prevents continued motor operation that could worsen collision damage.
 * @note Most appropriate response to prevent propeller damage and further collision
 * @warning Automatic disarm underwater will cause uncontrolled descent after collision
 */
#define FS_CRASH_DISARM    2

/**
 * @brief Terrain failsafe actions for autonomous mode operations
 * 
 * @details Defines automatic responses when terrain following or altitude control
 *          systems detect hazardous terrain conditions or loss of terrain reference.
 * 
 * @note Terrain failsafe activates during AUTO mode when terrain data becomes unreliable
 * @warning Terrain failure underwater can lead to bottom collision or navigation loss
 */

/**
 * @brief Terrain failsafe automatic disarm action
 * @details Immediately disarms vehicle when terrain data becomes unreliable.
 *          Prevents continued autonomous flight without terrain awareness.
 * @note Most conservative response to terrain data loss
 * @warning Automatic disarm may cause uncontrolled descent in challenging terrain
 */
#define FS_TERRAIN_DISARM       0

/**
 * @brief Terrain failsafe position hold mode
 * @details Switches to position hold mode when terrain following fails.
 *          Maintains current position while awaiting terrain data recovery or pilot intervention.
 * @note Allows pilot time to assess situation and take manual control
 * @warning Position hold requires GPS and may not prevent bottom collision
 */
#define FS_TERRAIN_HOLD         1

/**
 * @brief Terrain failsafe emergency surface mode
 * @details Automatically surfaces when terrain following becomes unreliable.
 *          Removes vehicle from terrain hazard by ascending to safer depth.
 * @note Best option for open water terrain following missions
 * @warning May surface into dangerous areas or violate operational restrictions
 */
#define FS_TERRAIN_SURFACE      2

/**
 * @brief Pilot input failsafe for manual control monitoring
 * 
 * @details Monitors pilot control input for signs of pilot incapacitation or
 *          control system failure. Triggers when expected pilot inputs are absent
 *          during manual flight modes.
 * 
 * @note Detects situations where pilot should be providing input but controls are idle
 * @warning May trigger during normal hands-off flight or intentional control pauses
 */

/**
 * @brief Pilot input monitoring disabled
 * @details No monitoring of pilot control activity or automatic failsafe actions.
 *          Assumes pilot is always capable of providing appropriate control inputs.
 * @warning Provides no protection against pilot incapacitation scenarios
 */
#define FS_PILOT_INPUT_DISABLED    0

/**
 * @brief Pilot input warning only mode
 * @details Monitors pilot control activity and sends alerts during extended input absence.
 *          No automatic vehicle actions - provides awareness of potential pilot issues.
 * @note Useful for pilot monitoring without automatic intervention
 * @warning Relies on pilot or ground station response to input absence warnings
 */
#define FS_PILOT_INPUT_WARN_ONLY   1

/**
 * @brief Pilot input failsafe automatic disarm
 * @details Automatically disarms vehicle when pilot input is absent for extended periods.
 *          Prevents continued flight when pilot may be incapacitated or distracted.
 * @note Conservative response to potential pilot incapacitation
 * @warning May trigger during normal flight operations requiring minimal pilot input
 */
#define FS_PILOT_INPUT_DISARM      2

/**
 * @brief Throttle arming position requirement configuration
 * 
 * @details Controls whether throttle position must be within trim range before arming.
 *          Safety feature to prevent unexpected motor startup at high throttle positions.
 * 
 * @note Throttle trim is typically the center position for underwater vehicles
 * @warning Bypassing throttle position checks may allow dangerous high-throttle arming
 */

/**
 * @brief Require throttle within trim range for arming
 * @details Throttle stick must be positioned within acceptable range of trim before arming.
 *          Prevents arming with high throttle input that could cause immediate acceleration.
 * @note Trim range typically ±100 PWM units from center (1500μs)
 * @warning Essential safety check - prevents uncontrolled startup acceleration
 */
#define WITHIN_THR_TRIM 1

/**
 * @brief Radio control (RC) failsafe configuration for throttle channel monitoring
 * 
 * @details Defines automatic responses when RC transmitter signal is lost or degraded.
 *          Critical safety system for maintaining control when manual pilot input is unavailable.
 * 
 * @note Monitors throttle channel specifically as primary pilot intent indicator
 * @warning RC failsafe is essential for safe manual and assisted flight modes
 */

/**
 * @brief RC throttle failsafe monitoring disabled
 * @details No monitoring of RC signal quality or automatic failsafe actions.
 *          Vehicle continues current operation regardless of transmitter signal loss.
 * @warning Disabling RC monitoring removes critical manual control safety protection
 */
#define FS_THR_DISABLED                            0

/**
 * @brief RC throttle failsafe warning only mode
 * @details Monitors RC signal quality and sends alerts when signal is lost or degraded.
 *          No automatic vehicle actions - pilot or ground station must respond to warnings.
 * @note Useful when backup control methods are available (GCS, companion computer)
 * @warning No automatic safety action - relies on alternative control methods
 */
#define FS_THR_WARN                                1

/**
 * @brief RC throttle failsafe emergency surface mode
 * @details Automatically switches to surface mode when RC signal is lost.
 *          Attempts to restore communication by surfacing to improve signal reception.
 * @note Best response for open water operations where surfacing restores RC link
 * @warning May surface in dangerous areas or violate operational depth restrictions
 */
#define FS_THR_SURFACE                             2

/**
 * @brief Terrain data recovery timeout configuration
 * 
 * @details Maximum time to attempt recovery of valid rangefinder or terrain data
 *          before activating terrain failsafe actions. Balances between allowing
 *          temporary sensor recovery and preventing dangerous terrain situations.
 */

/**
 * @brief Terrain failsafe recovery timeout in milliseconds
 * @details Duration to wait for terrain sensor recovery before triggering failsafe.
 *          Set to 10 seconds to allow for temporary sensor dropouts and recalibration.
 * @note 10000ms allows multiple sensor retry cycles while maintaining safety margins
 * @warning Longer timeouts may allow vehicle to approach dangerous terrain during sensor failure
 */
#define FS_TERRAIN_RECOVER_TIMEOUT_MS 10000

/**
 * @brief MAVLink SET_POSITION_TARGET message type mask definitions
 * 
 * @details Bitmask constants used in MAVLink SET_POSITION_TARGET_LOCAL_NED and
 *          SET_POSITION_TARGET_GLOBAL_INT messages to specify which control
 *          dimensions should be ignored or actively controlled.
 * 
 * @note These masks allow selective control of position, velocity, acceleration, and yaw
 * @warning Incorrect mask usage may result in unexpected vehicle behavior or control conflicts
 */

/**
 * @brief Ignore Z-axis (depth) position control
 * @details Bitmask to ignore vertical position commands in SET_POSITION_TARGET messages.
 *          Allows X/Y position control while maintaining current depth or using other depth control.
 * @note Bit 2 - useful for horizontal-only position control underwater
 * @warning Vehicle will not respond to depth commands when this mask is active
 */
#define MAVLINK_SET_POS_TYPE_MASK_Z_IGNORE        (1<<2)

/**
 * @brief Ignore all position control commands (X, Y, Z axes)
 * @details Combined bitmask to ignore position commands on all three axes.
 *          Allows velocity or acceleration control without position override.
 * @note Bits 0, 1, 2 - enables pure velocity or acceleration control modes
 * @warning Vehicle will not respond to any position commands when this mask is active
 */
#define MAVLINK_SET_POS_TYPE_MASK_POS_IGNORE      ((1<<0) | (1<<1) | (1<<2))

/**
 * @brief Ignore all velocity control commands (X, Y, Z axes)
 * @details Combined bitmask to ignore velocity commands on all three axes.
 *          Allows position or acceleration control without velocity override.
 * @note Bits 3, 4, 5 - enables pure position or acceleration control modes
 * @warning Vehicle will not respond to any velocity commands when this mask is active
 */
#define MAVLINK_SET_POS_TYPE_MASK_VEL_IGNORE      ((1<<3) | (1<<4) | (1<<5))

/**
 * @brief Ignore all acceleration control commands (X, Y, Z axes)
 * @details Combined bitmask to ignore acceleration feedforward commands on all axes.
 *          Relies on position and velocity control without acceleration compensation.
 * @note Bits 6, 7, 8 - disables acceleration feedforward for smoother control
 * @warning May result in slower response to rapid position changes
 */
#define MAVLINK_SET_POS_TYPE_MASK_ACC_IGNORE      ((1<<6) | (1<<7) | (1<<8))

/**
 * @brief Force coordinate frame interpretation
 * @details Bitmask to enforce strict coordinate frame interpretation in position commands.
 *          Ensures consistent handling of local NED vs global coordinate systems.
 * @note Bit 9 - prevents coordinate frame ambiguity in position targets
 * @warning Incorrect coordinate frame usage may cause vehicle to move to wrong location
 */
#define MAVLINK_SET_POS_TYPE_MASK_FORCE           (1<<9)

/**
 * @brief Ignore yaw angle control commands
 * @details Bitmask to ignore yaw (heading) angle commands in position target messages.
 *          Allows position control while maintaining current heading or using other yaw control.
 * @note Bit 10 - useful for position control without heading constraints
 * @warning Vehicle will not respond to yaw angle commands when this mask is active
 */
#define MAVLINK_SET_POS_TYPE_MASK_YAW_IGNORE      (1<<10)

/**
 * @brief Ignore yaw rate control commands
 * @details Bitmask to ignore yaw rate (heading change rate) commands in position targets.
 *          Allows yaw angle control without rate limitations or uses other yaw rate control.
 * @note Bit 11 - enables yaw angle control without rate constraints
 * @warning Vehicle will not respond to yaw rate commands when this mask is active
 */
#define MAVLINK_SET_POS_TYPE_MASK_YAW_RATE_IGNORE (1<<11)

