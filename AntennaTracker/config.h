/**
 * @file config.h
 * @brief AntennaTracker compile-time configuration definitions and feature flags
 * 
 * @details This header file contains all compile-time configuration options for the 
 *          ArduPilot AntennaTracker system. These definitions control hardware-specific 
 *          settings, operational parameters, and feature availability during firmware
 *          compilation. All values can be overridden at compile-time to customize
 *          behavior for specific hardware platforms or operational requirements.
 * 
 * @warning Modifying these configuration values requires careful consideration of
 *          hardware limitations and safety implications. Incorrect values may result
 *          in erratic tracking behavior, hardware damage, or system instability.
 * 
 * @note Configuration values are processed at compile-time and cannot be changed
 *       during runtime. For runtime-configurable parameters, use the AP_Param system.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @see defines.h for additional system-wide definitions
 * @see Parameters.h for runtime-configurable parameters
 */

#pragma once

#include "defines.h"

/**
 * @defgroup MAVLink_Configuration MAVLink System Configuration
 * @{
 * @brief MAVLink protocol system identification configuration
 * 
 * These definitions control the MAVLink system identification parameters used
 * for communication with ground control stations and other vehicles in the network.
 */

/**
 * @brief Default MAVLink System ID for AntennaTracker
 * 
 * @details Defines the unique system identifier used in MAVLink communications.
 *          This ID distinguishes the antenna tracker from other systems in the
 *          MAVLink network, enabling proper message routing and system identification.
 * 
 * @note Valid range: 1-255
 *       - System ID 1 is typically reserved for the primary vehicle
 *       - System ID 2 is the default for antenna trackers
 *       - System IDs 240-255 are reserved for testing and development
 * 
 * @warning Ensure unique system IDs across all MAVLink devices in the same network
 *          to prevent communication conflicts and message routing issues.
 * 
 * @par Hardware Considerations:
 *      - Must be consistent across all communication channels
 *      - Should be documented in system deployment records
 *      - Cannot be changed during runtime without firmware recompilation
 * 
 * @par Safety Implications:
 *      - Incorrect system ID may prevent proper failsafe coordination
 *      - Duplicate IDs can cause command confusion between systems
 *      - Ground control stations rely on consistent ID for system identification
 * 
 * @see MAVLink protocol specification for system ID requirements
 * @see GCS_MAVLink.h for MAVLink communication implementation
 */
#ifndef MAV_SYSTEM_ID
 // use 2 for antenna tracker by default
 # define MAV_SYSTEM_ID          2
#endif

/** @} */ // End of MAVLink_Configuration group


/**
 * @defgroup RC_Channel_Configuration RC Channel Assignment Configuration
 * @{
 * @brief Remote control channel assignments for antenna tracker axes
 * 
 * These definitions specify which RC channels control the yaw and pitch axes
 * of the antenna tracker. The channel assignments affect both RC input processing
 * and servo output generation for manual and automatic tracking modes.
 */

/**
 * @brief RC Channel assignment for Yaw axis control
 * 
 * @details Defines which RC channel controls yaw (horizontal) rotation of the antenna tracker.
 *          This channel is used for both manual control input and servo output generation.
 *          The yaw axis typically provides 360-degree rotation capability for full azimuth tracking.
 * 
 * @note Default assignment: Channel 1 (CH_1)
 *       Channel numbering follows standard RC convention (1-based indexing)
 * 
 * @warning Ensure the assigned channel matches your RC transmitter configuration
 *          and servo connection wiring to prevent reversed or unexpected movement.
 * 
 * @par Hardware Requirements:
 *      - Must correspond to a valid RC input channel on the flight controller
 *      - Associated servo output must be connected to yaw axis actuator
 *      - Servo must be capable of the configured yaw range (typically 360°)
 * 
 * @par Safety Considerations:
 *      - Incorrect channel assignment may cause uncontrolled movement
 *      - Verify channel mapping during initial setup and calibration
 *      - Test manual control before enabling automatic tracking
 * 
 * @par Calibration Notes:
 *      - Channel requires proper min/max/trim calibration
 *      - Servo direction may need reversal depending on mechanical configuration
 *      - Dead zone settings should account for transmitter stick centering accuracy
 * 
 * @see RC_Channel.h for RC input processing implementation
 * @see SRV_Channel.h for servo output configuration
 */
#ifndef CH_YAW
 # define CH_YAW        CH_1    // RC input/output for yaw on channel 1
#endif

/**
 * @brief RC Channel assignment for Pitch axis control
 * 
 * @details Defines which RC channel controls pitch (vertical) rotation of the antenna tracker.
 *          This channel is used for both manual control input and servo output generation.
 *          The pitch axis typically provides elevation control within the configured range limits.
 * 
 * @note Default assignment: Channel 2 (CH_2)
 *       Channel numbering follows standard RC convention (1-based indexing)
 * 
 * @warning Ensure the assigned channel matches your RC transmitter configuration
 *          and servo connection wiring to prevent reversed or unexpected movement.
 * 
 * @par Hardware Requirements:
 *      - Must correspond to a valid RC input channel on the flight controller
 *      - Associated servo output must be connected to pitch axis actuator
 *      - Servo must be capable of the configured pitch range (typically ±90°)
 * 
 * @par Safety Considerations:
 *      - Incorrect channel assignment may cause uncontrolled movement
 *      - Pitch limits must be configured to prevent mechanical binding
 *      - Verify channel mapping during initial setup and calibration
 * 
 * @par Mechanical Constraints:
 *      - Physical pitch range limited by antenna tracker mechanical design
 *      - Software limits should be set conservatively within hardware capabilities
 *      - Consider cable management and rotation limitations
 * 
 * @see RC_Channel.h for RC input processing implementation
 * @see SRV_Channel.h for servo output configuration
 */
#ifndef CH_PITCH
 # define CH_PITCH      CH_2    // RC input/output for pitch on channel 2
#endif

/** @} */ // End of RC_Channel_Configuration group


/**
 * @defgroup Axis_Range_Configuration Antenna Tracker Axis Range Configuration
 * @{
 * @brief Default angular range limits for antenna tracker axes
 * 
 * These definitions establish the default operational range limits for the yaw and pitch
 * axes of the antenna tracker. These values serve as initial configuration parameters
 * and safety limits to prevent mechanical damage from over-rotation.
 */

/**
 * @brief Default yaw axis range in degrees
 * 
 * @details Defines the total range of yaw (horizontal) rotation available to the antenna tracker.
 *          This value represents the maximum angular displacement from the reference position
 *          in either direction, providing full azimuth coverage for target tracking.
 * 
 * @note Default value: 360 degrees (full rotation capability)
 *       Value represents total range, not ±range from center
 * 
 * @warning This value must not exceed the mechanical limits of the yaw actuator system.
 *          Over-rotation beyond mechanical limits may cause damage to:
 *          - Servo gears and mounting hardware
 *          - Cable management systems and slip rings
 *          - Antenna mounting brackets and support structures
 * 
 * @par Hardware Considerations:
 *      - Servo must be capable of specified range without binding
 *      - Consider cable management limitations for continuous rotation
 *      - Slip rings recommended for full 360° operation
 *      - Mechanical stops should be positioned beyond software limits
 * 
 * @par Performance Implications:
 *      - Larger range provides better tracking coverage
 *      - Full 360° rotation eliminates dead zones behind tracker
 *      - Continuous rotation systems require specialized hardware
 * 
 * @par Safety Validation:
 *      - Test full range manually before enabling automatic tracking
 *      - Verify no mechanical interference throughout entire range
 *      - Configure software limits conservatively within hardware capabilities
 * 
 * @see YAW_RANGE_DEFAULT usage in parameter initialization
 * @see Tracker.cpp for range limit enforcement
 */
#ifndef YAW_RANGE_DEFAULT
 # define YAW_RANGE_DEFAULT 360
#endif

/**
 * @brief Default minimum pitch angle in degrees
 * 
 * @details Defines the minimum (most negative) pitch angle for antenna tracker elevation control.
 *          This limit prevents the antenna from pointing below the specified angle, protecting
 *          against ground interference and mechanical constraints.
 * 
 * @note Default value: -90 degrees (pointing straight down)
 *       Negative values indicate downward pointing angles
 * 
 * @warning This limit must account for mechanical constraints and operational requirements:
 *          - Mechanical binding at extreme downward angles
 *          - Ground clearance and obstacle avoidance
 *          - Antenna pattern performance at low elevation angles
 * 
 * @par Hardware Considerations:
 *      - Servo must reach specified angle without mechanical binding
 *      - Consider antenna ground plane interactions at low angles
 *      - Mounting structure may impose additional geometric constraints
 *      - Cable management limitations at extreme positions
 * 
 * @par Operational Implications:
 *      - Very low angles may provide poor tracking performance
 *      - Ground reflections can affect antenna pattern and signal quality
 *      - Extreme downward pointing may be unnecessary for typical operations
 * 
 * @par Safety Considerations:
 *      - Set limit conservatively to prevent mechanical damage
 *      - Account for servo backlash and positioning accuracy
 *      - Consider emergency stop requirements at limit positions
 * 
 * @see PITCH_MIN_DEFAULT usage in parameter initialization
 * @see attitude control implementation for limit enforcement
 */
#ifndef PITCH_MIN_DEFAULT
 # define PITCH_MIN_DEFAULT -90
#endif

/**
 * @brief Default maximum pitch angle in degrees
 * 
 * @details Defines the maximum (most positive) pitch angle for antenna tracker elevation control.
 *          This limit prevents the antenna from pointing above the specified angle, ensuring
 *          safe operation within mechanical and operational constraints.
 * 
 * @note Default value: 90 degrees (pointing straight up)
 *       Positive values indicate upward pointing angles
 * 
 * @warning This limit must account for mechanical and operational constraints:
 *          - Mechanical binding at extreme upward angles
 *          - Antenna structural limitations under gravitational load
 *          - Potential interference with mounting structures
 * 
 * @par Hardware Considerations:
 *      - Servo must reach specified angle without mechanical binding
 *      - Antenna weight may affect servo performance at high angles
 *      - Mounting hardware must support antenna load at extreme positions
 *      - Consider wind loading effects at elevated positions
 * 
 * @par Operational Benefits:
 *      - High elevation angles enable tracking of directly overhead targets
 *      - Full ±90° range provides complete hemisphere coverage
 *      - Zenith tracking capability important for satellite communications
 * 
 * @par Safety Validation:
 *      - Verify mechanical integrity at maximum elevation
 *      - Test servo holding torque at extreme positions
 *      - Ensure antenna security under maximum operational conditions
 * 
 * @see PITCH_MAX_DEFAULT usage in parameter initialization
 * @see attitude control implementation for limit enforcement
 */
#ifndef PITCH_MAX_DEFAULT
 # define PITCH_MAX_DEFAULT 90
#endif

/** @} */ // End of Axis_Range_Configuration group

/**
 * @defgroup Tracking_Configuration Target Tracking Behavior Configuration
 * @{
 * @brief Configuration parameters for antenna tracker target tracking behavior
 * 
 * These definitions control the operational behavior of the antenna tracking system,
 * including timeout handling, distance limits, and target acquisition parameters.
 * Proper configuration ensures reliable tracking performance and safe operation.
 */

/**
 * @brief Target tracking timeout in milliseconds
 * 
 * @details Defines the maximum time interval (in milliseconds) without receiving position
 *          updates from the tracked target before considering the target lost. This value
 *          is used primarily for LED status indication and user interface feedback.
 * 
 * @note Default value: 5000 ms (5 seconds)
 *       Value must be synchronized with TRACKING_TIMEOUT_SEC for consistent behavior
 * 
 * @warning Setting this value too low may cause false timeout indications due to:
 *          - Temporary communication link interruptions
 *          - Normal variations in telemetry update rates
 *          - Processing delays in ground control station or vehicle
 * 
 * @par Communication Considerations:
 *      - Must account for normal telemetry transmission intervals
 *      - Consider radio link quality and potential packet loss
 *      - Higher latency links may require longer timeout values
 * 
 * @par Safety Implications:
 *      - Timeout detection triggers LED status change for operator awareness
 *      - Does not directly affect tracking behavior or antenna movement
 *      - Used for armed/disarmed status LED indication
 * 
 * @par Operational Impact:
 *      - Shorter timeouts provide faster loss-of-target indication
 *      - Longer timeouts reduce false alarms from temporary interruptions
 *      - Balance between responsiveness and stability required
 * 
 * @see TRACKING_TIMEOUT_SEC for floating-point version of same timeout
 * @see LED status indication code for timeout usage
 */
#ifndef TRACKING_TIMEOUT_MS
 # define TRACKING_TIMEOUT_MS               5000    // consider we've lost track of vehicle after 5 seconds with no position update.  Used to update armed/disarmed status leds
#endif

/**
 * @brief Target tracking timeout in seconds (floating-point)
 * 
 * @details Defines the maximum time interval (in seconds) without receiving position
 *          updates from the tracked target before considering tracking lost. This
 *          floating-point version provides precise timing for tracking algorithms.
 * 
 * @note Default value: 5.0 seconds
 *       Must be kept synchronized with TRACKING_TIMEOUT_MS (5.0 * 1000 = 5000)
 * 
 * @warning Inconsistency between this value and TRACKING_TIMEOUT_MS may cause
 *          unpredictable behavior in timeout detection and status reporting.
 * 
 * @par Algorithm Integration:
 *      - Used by tracking control loops for precise timing calculations
 *      - Floating-point precision enables sub-second timeout resolution
 *      - Critical for smooth tracking behavior during intermittent updates
 * 
 * @par Performance Tuning:
 *      - Shorter timeouts provide more responsive tracking behavior
 *      - Must be longer than expected telemetry update intervals
 *      - Consider computational delays in position processing
 * 
 * @par Validation Requirements:
 *      - Value must be positive and non-zero
 *      - Recommended minimum: 2.0 seconds for stable operation
 *      - Maximum practical value: 30.0 seconds
 * 
 * @see TRACKING_TIMEOUT_MS for integer millisecond version
 * @see tracking control loop implementation for usage
 */
#ifndef TRACKING_TIMEOUT_SEC
 # define TRACKING_TIMEOUT_SEC              5.0f    // consider we've lost track of vehicle after 5 seconds with no position update.
#endif

/**
 * @brief Minimum tracking distance in meters
 * 
 * @details Defines the minimum distance from the antenna tracker at which targets
 *          will be actively tracked. Targets closer than this distance are ignored
 *          to prevent erratic tracking behavior and potential mechanical stress.
 * 
 * @note Default value: 5.0 meters
 *       Distance calculated as 3D Euclidean distance from tracker position
 * 
 * @warning Setting this value too small may cause:
 *          - Rapid, erratic antenna movements for nearby targets
 *          - Mechanical stress on servo systems from high-rate corrections
 *          - Tracking instability due to position estimation noise
 *          - Potential safety hazards from unpredictable antenna movement
 * 
 * @par Mechanical Protection:
 *      - Prevents excessive servo wear from rapid direction changes
 *      - Reduces mechanical stress on antenna mounting systems
 *      - Protects against damage from high angular rate movements
 * 
 * @par Safety Considerations:
 *      - Ensures safe operation when personnel are near the tracker
 *      - Prevents dangerous antenna movements during close approach
 *      - Allows safe maintenance and inspection activities
 * 
 * @par Performance Implications:
 *      - Very close targets may exhibit rapid angular changes
 *      - Position estimation errors magnified at short distances
 *      - Radio communication may be suboptimal at very close range
 * 
 * @par Configuration Guidelines:
 *      - Consider maximum expected approach speed of tracked targets
 *      - Account for position estimation accuracy and noise
 *      - Balance between safety and operational requirements
 *      - Test with actual hardware to verify smooth behavior at limit
 * 
 * @see distance calculation implementation in tracking algorithms
 * @see safety checks in target acquisition code
 */
#ifndef DISTANCE_MIN_DEFAULT
 # define DISTANCE_MIN_DEFAULT              5.0f    // do not track targets within 5 meters
#endif

/** @} */ // End of Tracking_Configuration group

/**
 * @defgroup Logging_Configuration Data Logging Configuration
 * @{
 * @brief Default configuration for antenna tracker data logging system
 * 
 * These definitions control which data streams are logged by default when the
 * antenna tracker system initializes. The logging system provides comprehensive
 * flight data recording for analysis, debugging, and performance optimization.
 */

/**
 * @brief Default logging bitmask for antenna tracker operations
 * 
 * @details Defines which data streams are enabled for logging by default when the
 *          antenna tracker initializes. Each bit in the mask corresponds to a specific
 *          data type, allowing selective logging of relevant information while
 *          managing storage space and processing overhead.
 * 
 * @note The bitmask is constructed using bitwise OR operations of individual
 *       MASK_LOG_* definitions from the logging system.
 * 
 * @warning Enabling too many log streams simultaneously may:
 *          - Consume storage space rapidly on SD cards or flash memory
 *          - Increase CPU overhead for log processing and writing
 *          - Affect real-time performance on resource-constrained hardware
 * 
 * @par Default Enabled Log Streams:
 *      - **MASK_LOG_ATTITUDE**: Vehicle attitude and orientation data
 *        - Critical for analyzing tracking accuracy and stability
 *        - Includes roll, pitch, yaw angles and angular rates
 *        - Essential for debugging tracking control algorithms
 * 
 *      - **MASK_LOG_GPS**: GPS position and navigation data
 *        - Provides target position information and tracker location
 *        - Includes latitude, longitude, altitude, and GPS quality metrics
 *        - Fundamental for tracking performance analysis
 * 
 *      - **MASK_LOG_RCIN**: RC input channel data
 *        - Records manual control inputs from transmitter
 *        - Important for analyzing pilot commands and control mixing
 *        - Useful for debugging RC system issues and calibration
 * 
 *      - **MASK_LOG_IMU**: Inertial Measurement Unit data
 *        - Raw accelerometer and gyroscope measurements
 *        - Critical for attitude estimation and control system analysis
 *        - High-frequency data essential for vibration analysis
 * 
 *      - **MASK_LOG_RCOUT**: RC output/servo command data
 *        - Records commanded servo positions for yaw and pitch axes
 *        - Essential for analyzing control system response and mechanical performance
 *        - Enables correlation between commands and actual movement
 * 
 *      - **MASK_LOG_COMPASS**: Magnetometer and heading data
 *        - Provides magnetic compass readings and heading information
 *        - Important for yaw axis alignment and magnetic interference analysis
 *        - Critical for absolute heading reference
 * 
 *      - **MASK_LOG_CURRENT**: Power system monitoring data
 *        - Battery voltage, current consumption, and power metrics
 *        - Essential for system health monitoring and power management
 *        - Critical for predicting operational duration and maintenance needs
 * 
 * @par Storage Considerations:
 *      - Default configuration balances data coverage with storage efficiency
 *      - High-rate streams (IMU, RCOUT) consume significant storage space
 *      - Consider SD card capacity and expected operational duration
 * 
 * @par Performance Impact:
 *      - Each enabled log stream adds CPU overhead for data collection and writing
 *      - Default selection optimized for typical antenna tracker performance requirements
 *      - May need adjustment for resource-constrained hardware platforms
 * 
 * @par Customization Guidelines:
 *      - Add additional streams for specific debugging or analysis requirements
 *      - Remove streams that are not relevant to particular applications
 *      - Consider operational requirements vs. storage and performance constraints
 * 
 * @see AP_Logger.h for complete list of available MASK_LOG_* definitions
 * @see DataFlash logging system documentation for detailed stream descriptions
 * @see Parameters.h for runtime LOG_BITMASK parameter configuration
 */
#ifndef DEFAULT_LOG_BITMASK
 # define DEFAULT_LOG_BITMASK \
    MASK_LOG_ATTITUDE | \
    MASK_LOG_GPS | \
    MASK_LOG_RCIN | \
    MASK_LOG_IMU | \
    MASK_LOG_RCOUT | \
    MASK_LOG_COMPASS | \
    MASK_LOG_CURRENT
#endif

/** @} */ // End of Logging_Configuration group

/**
 * @defgroup Mission_Upload_Configuration Mission Upload Feature Configuration
 * @{
 * @brief Configuration for mission upload and home position setting features
 * 
 * These definitions control the availability of mission-related features and
 * capabilities for the antenna tracker system.
 */

/**
 * @brief Enable setting home position via mission upload
 * 
 * @details Controls whether the antenna tracker can set its home position through
 *          mission upload commands from ground control stations. When enabled,
 *          mission upload operations can include commands to establish the
 *          tracker's reference home position for navigation calculations.
 * 
 * @note Default value: 1 (enabled)
 *       Set to 0 to disable this feature and reduce code size
 * 
 * @warning Disabling this feature may affect compatibility with certain ground
 *          control stations that expect mission upload capability for initial
 *          tracker configuration and positioning.
 * 
 * @par Feature Dependencies:
 *      - Requires MAVLink mission protocol support
 *      - Depends on GPS functionality for position validation
 *      - Integrates with parameter system for position storage
 * 
 * @par Security Considerations:
 *      - Mission upload commands can modify tracker reference position
 *      - Consider implementing authentication for mission upload if security is critical
 *      - Home position affects all subsequent navigation calculations
 * 
 * @par Operational Benefits:
 *      - Enables remote configuration of tracker position
 *      - Simplifies initial setup and deployment procedures
 *      - Supports dynamic relocation of tracker systems
 * 
 * @par Code Size Impact:
 *      - Enabling this feature includes mission protocol handling code
 *      - Disabling can reduce firmware size for resource-constrained platforms
 *      - Consider build optimization requirements when configuring
 * 
 * @par Usage Guidelines:
 *      - Verify GPS lock before accepting home position commands
 *      - Validate reasonable position values to prevent configuration errors
 *      - Log home position changes for operational tracking
 * 
 * @see AP_Mission.h for mission protocol implementation
 * @see GCS_MAVLink.h for mission upload command handling
 * @see Location.h for position data structures and validation
 */
#ifndef AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED
#define AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED 1
#endif

/** @} */ // End of Mission_Upload_Configuration group
