/**
 * @file config.h
 * @brief ArduSub Submarine Configuration Constants and Build-Time Options
 * 
 * @details This header file defines all compile-time configuration constants
 *          for the ArduSub submarine autopilot system. These constants control
 *          underwater vehicle behavior, safety parameters, control gains, and
 *          hardware interface configurations.
 * 
 * The ArduSub configuration system provides build-time customization for:
 * - Real-time control loop frequencies and timing
 * - Underwater vehicle physics and buoyancy parameters
 * - Safety systems including depth limits and failsafe thresholds
 * - Sensor integration parameters for underwater environments
 * - Control authority limits for submarine actuators
 * - Navigation and positioning system configurations
 * 
 * @section config_safety Safety Considerations
 * 
 * Modifying these configuration parameters can significantly impact submarine
 * safety and operational characteristics. Key safety considerations include:
 * 
 * - Depth and pressure sensor configurations affect emergency surfacing
 * - Control gain modifications may cause instability in underwater environments
 * - Failsafe thresholds must account for underwater communication limitations
 * - Actuator limits prevent damage to thrusters and control surfaces
 * 
 * @warning Always validate configuration changes in controlled environments
 *          before deploying to operational submarines. Underwater vehicle
 *          failures can result in loss of vehicle and potential safety hazards.
 * 
 * @section config_arch Architecture Integration
 * 
 * This configuration system integrates with the ArduPilot hardware abstraction
 * layer (AP_HAL) to provide consistent behavior across different flight
 * controller platforms while accommodating submarine-specific requirements.
 * 
 * Configuration constants are processed at compile-time, enabling optimized
 * code generation and minimal runtime overhead for real-time control loops.
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @date 2024
 * 
 * @see defines.h for submarine-specific type definitions
 * @see Sub.h for main submarine control class integration
 * @see mode.h for flight mode configuration dependencies
 */

#pragma once

#include "defines.h"

//////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_hardware Hardware Configuration and Platform Settings
 * @brief Compile-time hardware configuration constants for submarine platforms
 * 
 * @details This section defines fundamental hardware configuration parameters
 *          that must be established at compile-time for proper submarine
 *          autopilot operation. These parameters control hardware abstraction
 *          layer integration and platform-specific optimizations.
 * 
 * The hardware configuration system ensures ArduSub operates correctly across
 * diverse submarine platforms while maintaining consistent control behavior
 * and safety characteristics.
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////

/**
 * @brief Hardware Abstraction Layer Board Configuration Validation
 * 
 * @details Ensures that the Hardware Abstraction Layer (HAL) board type is
 *          properly defined during the build process. This is a mandatory
 *          requirement for ArduSub compilation.
 * 
 * The CONFIG_HAL_BOARD macro must be defined to specify the target hardware
 * platform (e.g., ChibiOS, Linux, SITL) to enable proper hardware drivers
 * and real-time operating system integration.
 * 
 * @warning Build will fail if CONFIG_HAL_BOARD is not defined
 * @see AP_HAL for supported board configurations
 */
#ifndef CONFIG_HAL_BOARD
#error CONFIG_HAL_BOARD must be defined to build ArduSub
#endif

/**
 * @brief Main Control Loop Execution Frequency
 * 
 * @details Defines the primary control loop execution rate for all ArduSub
 *          systems at 400Hz (2.5ms period). This frequency provides optimal
 *          balance between control precision and computational efficiency
 *          for underwater vehicle dynamics.
 * 
 * The 400Hz rate ensures:
 * - Adequate sampling of underwater disturbances and current variations
 * - Precise attitude control for submarine stability
 * - Sufficient resolution for buoyancy control systems
 * - Compatible timing with standard ESC and thruster update rates
 * 
 * @note This rate is fixed across all submarine platforms for consistency
 * @warning Modifying this value requires extensive testing and validation
 * 
 * @see AP_Scheduler for task scheduling implementation
 * @see Sub::loop() for main control loop integration
 */
#define MAIN_LOOP_RATE    400

/**
 * @brief Surface Detection Depth Threshold
 * 
 * @details Defines the depth threshold (in centimeters below water surface)
 *          at which the submarine is considered "surfaced" for operational
 *          and safety purposes. This parameter is critical for surface
 *          operations and emergency procedures.
 * 
 * The default value of -10.0cm (10cm below surface) provides:
 * - Reliable surface detection accounting for wave action
 * - Safety margin preventing false surface indication
 * - Compatibility with pressure sensor accuracy characteristics
 * - Proper integration with surface flight modes
 * 
 * @note Negative values indicate depth below water surface
 * @warning Values too close to zero may cause surface detection oscillation
 *          in choppy water conditions
 * 
 * @param SURFACE_DEPTH_DEFAULT Default surface depth threshold in centimeters
 * @default -10.0f (10cm below surface)
 * 
 * @see ModeStabilize for surface mode integration
 * @see AP_Baro for pressure sensor depth measurement
 */
#ifndef SURFACE_DEPTH_DEFAULT
# define SURFACE_DEPTH_DEFAULT -10.0f
#endif

/** @} */ // End of config_hardware group

//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_pwm PWM Control and Actuator Configuration
 * @brief Pulse Width Modulation control parameters for submarine actuators
 * 
 * @details This section defines PWM (Pulse Width Modulation) control parameters
 *          for submarine thrusters, servos, and other actuated systems.
 *          These parameters control the update rates and timing characteristics
 *          of the actuator control signals.
 * 
 * Proper PWM configuration is essential for:
 * - Thruster response and control precision
 * - Servo positioning accuracy for control surfaces
 * - Electromagnetic compatibility with other systems
 * - Power consumption optimization
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////

/**
 * @brief Default RC (Remote Control) Signal Update Rate
 * 
 * @details Sets the default PWM update frequency for RC control signals
 *          to submarine actuators. This rate balances control responsiveness
 *          with system stability and electromagnetic interference considerations.
 * 
 * The 200Hz update rate provides:
 * - Smooth thruster control for precise maneuvering
 * - Adequate resolution for fine position adjustments
 * - Compatibility with standard marine ESCs and thrusters
 * - Reduced electrical noise compared to higher frequencies
 * 
 * @note Some high-performance thrusters may support higher update rates
 * @warning Rates above 400Hz may cause EMI issues in underwater environments
 * 
 * @param RC_SPEED_DEFAULT PWM update frequency in Hz
 * @default 200
 * 
 * @see AP_Motors for motor output implementation
 * @see SRV_Channel for servo control integration
 */
#ifndef RC_SPEED_DEFAULT
#   define RC_SPEED_DEFAULT 200
#endif

/** @} */ // End of config_pwm group

//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_navigation Navigation and Guidance System Configuration
 * @brief Navigation system parameters for autonomous submarine operations
 * 
 * @details This section configures navigation and guidance systems that enable
 *          autonomous submarine operations including waypoint navigation,
 *          circular patterns, and guided flight modes.
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////

/**
 * @brief Circle Navigation Mode Enable/Disable
 * 
 * @details Controls whether the Circle navigation mode is compiled into the
 *          ArduSub firmware. Circle mode enables the submarine to maintain
 *          circular patterns around a specified point, useful for surveillance,
 *          inspection, and station-keeping operations.
 * 
 * Circle navigation features include:
 * - Configurable radius and altitude/depth maintenance
 * - Clockwise and counter-clockwise direction control
 * - Integration with underwater current compensation
 * - Automatic transitions from other flight modes
 * 
 * @note Disabling this feature reduces firmware size and memory usage
 * @param CIRCLE_NAV_ENABLED Set to 1 to enable, 0 to disable
 * @default 1 (enabled)
 * 
 * @see ModeCircle for circle navigation implementation
 * @see AC_Circle for circle navigation algorithms
 */
#ifndef CIRCLE_NAV_ENABLED
# define CIRCLE_NAV_ENABLED 1
#endif

/** @} */ // End of config_navigation group

//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_rc Remote Control System Configuration
 * @brief Radio control system parameters and channel mapping
 * 
 * @details This section configures the remote control (RC) system for
 *          submarine pilot interfaces. RC systems provide manual control
 *          capability and failsafe backup for autonomous operations.
 * 
 * RC configuration is critical for:
 * - Manual pilot control and override capability
 * - Emergency surface and recovery procedures
 * - Failsafe activation and response
 * - Mode switching and operational control
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////

/**
 * @brief ArduSub RC System Enable/Disable
 * 
 * @details Master control for RC (Radio Control) system integration in
 *          ArduSub. When enabled, provides pilot control capabilities
 *          and RC failsafe protection for submarine operations.
 * 
 * RC system features include:
 * - Multi-channel pilot input processing
 * - Flight mode switching via RC transmitter
 * - Emergency manual override capabilities
 * - RC signal loss detection and failsafe activation
 * 
 * @note Disabling RC removes manual control capability
 * @warning Submarines without RC should have alternative emergency procedures
 * 
 * @param AP_SUB_RC_ENABLED Set to 1 to enable, 0 to disable
 * @default 1 (enabled)
 * 
 * @see RC_Channel for RC input processing
 * @see Sub::read_radio() for RC signal handling
 */
#ifndef AP_SUB_RC_ENABLED
# define AP_SUB_RC_ENABLED 1
#endif

/**
 * @brief RC Channel Mapping System Enable
 * 
 * @details Controls compilation of the RC channel mapping system that allows
 *          customization of which RC channels control specific submarine
 *          functions (roll, pitch, yaw, throttle, etc.).
 * 
 * Channel mapping enables:
 * - Custom RC transmitter compatibility
 * - Function assignment flexibility
 * - Support for different pilot preferences
 * - Integration with specialized submarine controllers
 * 
 * This parameter automatically follows AP_SUB_RC_ENABLED to maintain
 * system consistency.
 * 
 * @param RCMAP_ENABLED Follows AP_SUB_RC_ENABLED setting
 * @default 1 when RC is enabled, 0 when disabled
 * 
 * @see RCMapper for channel mapping implementation
 * @see RC_Channel for individual channel processing
 */
#ifndef RCMAP_ENABLED
# define RCMAP_ENABLED AP_SUB_RC_ENABLED
#endif

/** @} */ // End of config_rc group

//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_failsafe Throttle Failsafe Configuration
 * @brief Safety systems for throttle signal loss detection and response
 * 
 * @details Throttle failsafe systems provide critical safety protection when
 *          RC throttle signals are lost or become invalid. This is essential
 *          for submarine operations where communication links may be unreliable.
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////

/**
 * @brief Throttle Failsafe Trigger Threshold
 * 
 * @details PWM value below which throttle failsafe is triggered. When the
 *          throttle channel drops below this value, the submarine assumes
 *          RC signal loss and activates failsafe procedures.
 * 
 * The threshold of 975 microseconds provides:
 * - Reliable detection of RC signal loss
 * - Safety margin above minimum PWM noise levels
 * - Compatibility with standard RC equipment
 * - Quick response to emergency situations
 * 
 * Failsafe activation typically results in:
 * - Immediate mode change to failsafe configuration
 * - Emergency surface procedures (if enabled)
 * - Position hold or controlled ascent
 * - Alert notification to ground control systems
 * 
 * @warning Setting this value too high may cause false failsafe activation
 * @warning Setting this value too low may delay emergency response
 * 
 * @param FS_THR_VALUE_DEFAULT PWM threshold in microseconds
 * @default 975
 * 
 * @see Sub::failsafe_radio_check() for failsafe detection logic
 * @see ModeFailsafe for failsafe response implementation
 */
#ifndef FS_THR_VALUE_DEFAULT
 # define FS_THR_VALUE_DEFAULT             975
#endif

/** @} */ // End of config_failsafe group

//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_rangefinder Underwater Rangefinder Configuration
 * @brief Sonar and acoustic rangefinder parameters for underwater sensing
 * 
 * @details Rangefinder systems provide critical underwater sensing capabilities
 *          for terrain following, obstacle avoidance, and bottom tracking.
 *          These parameters configure sonar and acoustic sensor integration
 *          for reliable underwater range measurement.
 * 
 * Underwater rangefinders face unique challenges:
 * - Sound propagation variations due to water temperature and salinity
 * - Acoustic interference from thrusters and other systems
 * - Multipath reflections from complex underwater terrain
 * - Signal attenuation in turbid or debris-filled water
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////

/**
 * @brief Rangefinder Health Assessment Threshold
 * 
 * @details Number of consecutive good readings required to consider a
 *          rangefinder sensor healthy and reliable for navigation use.
 *          This helps filter out occasional spurious readings common
 *          in underwater acoustic sensing.
 * 
 * @param RANGEFINDER_HEALTH_MAX Consecutive good readings for health status
 * @default 3
 * 
 * @see RangeFinder::update() for health monitoring implementation
 */
#ifndef RANGEFINDER_HEALTH_MAX
# define RANGEFINDER_HEALTH_MAX 3
#endif

/**
 * @brief Rangefinder Data Timeout Period
 * 
 * @details Maximum time (in milliseconds) allowed between valid rangefinder
 *          readings before the system reverts to using current readings
 *          rather than desired altitude targets.
 * 
 * This timeout prevents the submarine from using stale rangefinder data
 * for navigation decisions, which could lead to collision with underwater
 * obstacles or terrain.
 * 
 * @param RANGEFINDER_TIMEOUT_MS Timeout period in milliseconds
 * @default 1000
 * 
 * @see AC_PosControl for rangefinder altitude integration
 */
#ifndef RANGEFINDER_TIMEOUT_MS
# define RANGEFINDER_TIMEOUT_MS  1000
#endif

/**
 * @brief Waypoint Navigation Rangefinder Filter Frequency
 * 
 * @details Low-pass filter frequency applied to rangefinder altitude data
 *          before providing it to the waypoint navigation system. This
 *          filtering reduces noise and prevents erratic navigation behavior
 *          from acoustic sensor variations.
 * 
 * The 0.25Hz frequency provides:
 * - Smooth altitude data for navigation calculations
 * - Removal of high-frequency acoustic noise
 * - Retention of relevant terrain-following information
 * - Stable waypoint altitude transitions
 * 
 * @param RANGEFINDER_WPNAV_FILT_HZ Filter frequency in Hz
 * @default 0.25f
 * 
 * @see AC_WPNav for waypoint navigation integration
 */
#ifndef RANGEFINDER_WPNAV_FILT_HZ
# define RANGEFINDER_WPNAV_FILT_HZ   0.25f
#endif

/**
 * @brief Rangefinder Tilt Correction Control
 * 
 * @details Controls whether rangefinder measurements are corrected for
 *          submarine attitude (roll/pitch) before use by the Extended
 *          Kalman Filter (EKF) for position estimation.
 * 
 * For submarines, tilt correction is typically disabled (0) because:
 * - Underwater terrain following often requires uncorrected readings
 * - Acoustic beam patterns may not follow simple geometric correction
 * - EKF can better handle raw sensor data with appropriate noise models
 * 
 * @param RANGEFINDER_TILT_CORRECTION Set to 1 to enable, 0 to disable
 * @default 0 (disabled)
 * 
 * @see AP_RangeFinder for tilt correction implementation
 * @see NavEKF for sensor fusion integration
 */
#ifndef RANGEFINDER_TILT_CORRECTION
# define RANGEFINDER_TILT_CORRECTION 0
#endif

/**
 * @brief Minimum Acceptable Rangefinder Signal Quality
 * 
 * @details Minimum signal quality threshold for accepting rangefinder
 *          measurements. Readings with signal quality below this value
 *          are discarded as unreliable, preventing navigation errors
 *          from weak or reflected acoustic signals.
 * 
 * Signal quality factors include:
 * - Acoustic return strength
 * - Signal-to-noise ratio
 * - Beam coherence and focus
 * - Multipath rejection capability
 * 
 * @param RANGEFINDER_SIGNAL_MIN_DEFAULT Minimum signal quality (0-100)
 * @default 90
 * 
 * @see RangeFinder::quality() for signal quality assessment
 */
#ifndef RANGEFINDER_SIGNAL_MIN_DEFAULT
# define RANGEFINDER_SIGNAL_MIN_DEFAULT 90
#endif

/**
 * @brief Surface Tracking Default Depth Target
 * 
 * @details Default depth (in centimeters below surface) that the surface
 *          tracking system attempts to maintain. Surface tracking mode
 *          uses rangefinder or pressure sensors to maintain a constant
 *          distance from the water surface or seafloor.
 * 
 * The -50.0cm default (50cm below surface) provides:
 * - Safe clearance from surface wave action
 * - Reliable rangefinder operation range
 * - Protection from surface vessel traffic
 * - Stable communication link capability
 * 
 * @warning Positive values indicate depth below reference surface
 * @note Surface tracking requires properly configured rangefinder or pressure sensors
 * 
 * @param SURFTRAK_DEPTH_DEFAULT Target depth in centimeters
 * @default -50.0f (50cm below surface)
 * 
 * @see ModeSurface for surface tracking implementation
 */
#ifndef SURFTRAK_DEPTH_DEFAULT
# define SURFTRAK_DEPTH_DEFAULT -50.0f
#endif

/** @} */ // End of config_rangefinder group

//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_avoidance Collision Avoidance System Configuration
 * @brief Obstacle detection and avoidance system parameters
 * 
 * @details The avoidance system provides autonomous collision detection and
 *          avoidance capabilities for underwater operations. This system
 *          integrates proximity sensors, sonar arrays, and fence systems
 *          to prevent collisions with underwater obstacles.
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////

/**
 * @brief Collision Avoidance System Enable
 * 
 * @details Controls whether the collision avoidance system is compiled into
 *          the ArduSub firmware. The avoidance system provides automatic
 *          obstacle detection and avoidance for autonomous underwater operations.
 * 
 * When enabled, the avoidance system provides:
 * - Real-time obstacle detection using proximity sensors
 * - Automatic path deviation around detected obstacles
 * - Integration with mission planning for safe navigation
 * - Emergency stop and backup procedures for unavoidable obstacles
 * 
 * @note The avoidance system requires proximity sensors and fence system
 * @note Currently disabled by default due to computational requirements
 * @warning Enabling avoidance increases CPU load and memory usage
 * 
 * @param AVOIDANCE_ENABLED Set to 1 to enable, 0 to disable
 * @default 0 (disabled)
 * 
 * @see AC_Avoid for avoidance implementation
 * @see AP_Proximity for proximity sensor integration
 */
#ifndef AVOIDANCE_ENABLED
# define AVOIDANCE_ENABLED 0
#endif

/**
 * @brief Automatic Fence System Activation
 * 
 * @details When avoidance is enabled, this automatically enables the fence
 *          system which provides geographical and depth boundaries for
 *          submarine operations. The fence system is required for proper
 *          avoidance system operation.
 * 
 * @see AC_Fence for fence system implementation
 */
#if AVOIDANCE_ENABLED // Avoidance Library relies on Fence
# define FENCE_ENABLED 1
#endif

/** @} */ // End of config_avoidance group

//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_communication MAVLink Communication Configuration
 * @brief Communication system parameters for external system integration
 * 
 * @details This section configures MAVLink communication parameters that
 *          enable integration with ground control stations, companion
 *          computers, and other external systems.
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////

/**
 * @brief MAVLink System Identifier
 * 
 * @details Unique system identifier for MAVLink communication protocol.
 *          This ID distinguishes this submarine from other vehicles in
 *          multi-vehicle operations and communication networks.
 * 
 * The system ID is used for:
 * - Message routing in multi-vehicle networks
 * - Ground control station vehicle identification
 * - Mission planning and coordination
 * - Telemetry data association
 * 
 * System IDs should be unique within each operational area to prevent
 * communication conflicts and mission planning errors.
 * 
 * @param MAV_SYSTEM_ID Unique system identifier (1-255)
 * @default 1
 * 
 * @see GCS_MAVLINK for MAVLink protocol implementation 
 * @see MAVLINK_MSG_ID_HEARTBEAT for system identification
 */
#ifndef MAV_SYSTEM_ID
# define MAV_SYSTEM_ID          1
#endif

/**
 * @brief External Navigation Computer Control Enable
 * 
 * @details Enables guided navigation mode that allows external navigation
 *          computers (companion computers, ground control stations) to
 *          directly control submarine movement through MAVLink commands.
 * 
 * Guided mode capabilities include:
 * - Direct position and velocity command acceptance
 * - External path planning integration
 * - Companion computer autonomous navigation
 * - Advanced mission execution with external processing
 * 
 * This mode is essential for:
 * - Computer vision-based navigation
 * - Advanced underwater mapping
 * - AI-assisted mission execution
 * - Integration with external navigation systems
 * 
 * @param NAV_GUIDED Set to 1 to enable, 0 to disable
 * @default 1 (enabled)
 * 
 * @see ModeGuided for guided navigation implementation
 * @see GCS_MAVLINK for external command processing
 */
#ifndef NAV_GUIDED
# define NAV_GUIDED    1
#endif

/** @} */ // End of config_communication group

//////////////////////////////////////////////////////////////////////////////
/**
 * @defgroup config_flight_modes Flight Mode Configuration Parameters
 * @brief Control system parameters for different submarine flight modes
 * 
 * @details This section defines configuration parameters for various submarine
 *          flight modes including manual control, stabilized flight, and
 *          autonomous navigation modes. Each mode has specific control
 *          characteristics optimized for different operational scenarios.
 * 
 * Flight mode parameters directly affect:
 * - Control responsiveness and stability
 * - Pilot control authority and feel
 * - Autonomous navigation precision
 * - Safety margins and operational limits
 * 
 * @{
 */
//////////////////////////////////////////////////////////////////////////////

/**
 * @defgroup config_acro_mode Acro Mode Configuration
 * @brief Acrobatic flight mode control parameters for manual submarine control
 * 
 * @details Acro mode provides direct rate control for experienced operators,
 *          allowing full manual control of submarine attitude rates without
 *          automatic leveling. This mode is used for precise maneuvering,
 *          training, and situations requiring maximum pilot authority.
 * 
 * @{
 */

/**
 * @brief Acro Mode Roll/Pitch Rate Control Gain
 * 
 * @details Proportional gain for roll and pitch rate control in Acro mode.
 *          This parameter determines how aggressively the submarine responds
 *          to pilot roll and pitch commands, controlling the rate of rotation
 *          around the submarine's lateral and longitudinal axes.
 * 
 * Higher values provide:
 * - More aggressive response to pilot inputs
 * - Faster attitude changes and maneuvers
 * - Greater control authority for expert pilots
 * 
 * Lower values provide:
 * - Smoother, more predictable control
 * - Better stability for novice operators
 * - Reduced risk of over-control situations
 * 
 * @warning Excessive values may cause control instability
 * @note Underwater damping characteristics differ significantly from aerial vehicles
 * 
 * @param ACRO_RP_P Proportional gain for roll/pitch rate control
 * @default 4.5f
 * 
 * @see ModeAcro for acro mode implementation
 * @see AC_AttitudeControl for attitude control integration
 */
#ifndef ACRO_RP_P
# define ACRO_RP_P                 4.5f
#endif

/**
 * @brief Acro Mode Yaw Rate Control Gain
 * 
 * @details Proportional gain for yaw rate control in Acro mode. Controls
 *          the submarine's response to pilot yaw commands, determining
 *          the rate of rotation around the vertical axis.
 * 
 * The lower default value compared to roll/pitch reflects:
 * - Different hydrodynamic characteristics for yaw motion
 * - Typically slower yaw response requirements underwater
 * - Reduced risk of disorientation during rotation
 * 
 * @param ACRO_YAW_P Proportional gain for yaw rate control
 * @default 3.375f
 * 
 * @see ModeAcro::get_pilot_desired_angle_rates() for rate command processing
 */
#ifndef ACRO_YAW_P
# define ACRO_YAW_P                3.375f
#endif

/**
 * @brief Maximum Auto-Level Angle in Acro Mode
 * 
 * @details Maximum angle (in centidegrees) for automatic leveling when
 *          pilot releases control sticks in Acro mode. This provides
 *          a safety feature to prevent excessive attitudes that could
 *          lead to loss of control or orientation.
 * 
 * The 3000 centidegree (30 degree) limit provides:
 * - Safety margin preventing extreme attitudes  
 * - Reasonable operational envelope for most maneuvers
 * - Automatic recovery assistance for novice pilots
 * - Compatibility with underwater operational requirements
 * 
 * @param ACRO_LEVEL_MAX_ANGLE Maximum auto-level angle in centidegrees  
 * @default 3000 (30 degrees)
 * 
 * @see ModeAcro::get_pilot_desired_angle_rates() for leveling implementation
 */
#ifndef ACRO_LEVEL_MAX_ANGLE
# define ACRO_LEVEL_MAX_ANGLE      3000
#endif

/**
 * @brief Acro Mode Roll Balance Factor
 * 
 * @details Balance factor for roll axis control in Acro mode. This parameter
 *          adjusts the neutral position and response characteristics for
 *          roll control to account for submarine trim and weight distribution.
 * 
 * Values other than 1.0 can compensate for:
 * - Asymmetric weight distribution
 * - Thruster placement variations
 * - Hydrodynamic imbalances
 * - Trim compensation requirements
 * 
 * @param ACRO_BALANCE_ROLL Roll axis balance factor
 * @default 1.0f (no compensation)
 */
#ifndef ACRO_BALANCE_ROLL
#define ACRO_BALANCE_ROLL          1.0f
#endif

/**
 * @brief Acro Mode Pitch Balance Factor
 * 
 * @details Balance factor for pitch axis control in Acro mode. Adjusts
 *          pitch control characteristics to compensate for submarine
 *          center of gravity and buoyancy distribution effects.
 * 
 * @param ACRO_BALANCE_PITCH Pitch axis balance factor
 * @default 1.0f (no compensation)
 * 
 * @see AC_AttitudeControl for balance factor integration
 */
#ifndef ACRO_BALANCE_PITCH
#define ACRO_BALANCE_PITCH         1.0f
#endif

/**
 * @brief Acro Mode Control Exponential Factor
 * 
 * @details Exponential curve factor applied to pilot control inputs in
 *          Acro mode. This creates a non-linear response curve that
 *          provides fine control near center stick with full authority
 *          at maximum deflection.
 * 
 * The exponential curve provides:
 * - Fine control resolution around neutral position
 * - Smooth transition to full control authority
 * - Reduced over-control tendency for small inputs
 * - Improved pilot control feel and precision
 * 
 * Values range from 0.0 (linear response) to 1.0 (maximum exponential curve).
 * 
 * @param ACRO_EXPO_DEFAULT Exponential control curve factor (0.0-1.0)
 * @default 0.3f
 * 
 * @see RC_Channel::pwm_to_angle_dz_trim() for exponential curve implementation
 */
#ifndef ACRO_EXPO_DEFAULT
#define ACRO_EXPO_DEFAULT          0.3f
#endif

/** @} */ // End of config_acro_mode group

/**
 * @defgroup config_auto_mode AUTO Mode Configuration  
 * @brief Autonomous navigation mode control parameters
 * 
 * @details AUTO mode enables autonomous waypoint navigation with automatic
 *          attitude and heading control. These parameters configure the
 *          behavior and performance characteristics of autonomous navigation.
 * 
 * @{
 */

/**
 * @brief Waypoint Yaw Behavior Configuration
 * 
 * @details Defines how the submarine manages yaw/heading during waypoint
 *          navigation in AUTO mode. The cross-track correction behavior
 *          maintains heading alignment with the desired ground track,
 *          improving navigation accuracy in underwater currents.
 * 
 * Cross-track correction provides:
 * - Automatic heading adjustment for current compensation
 * - Improved waypoint arrival accuracy
 * - Reduced navigation errors in flowing water
 * - Consistent ground track following
 * 
 * @param WP_YAW_BEHAVIOR_DEFAULT Default yaw behavior setting
 * @default WP_YAW_BEHAVIOR_CORRECT_XTRACK
 * 
 * @see ModeAuto for autonomous navigation implementation
 * @see AC_WPNav for waypoint navigation algorithms
 */
#ifndef WP_YAW_BEHAVIOR_DEFAULT
# define WP_YAW_BEHAVIOR_DEFAULT   WP_YAW_BEHAVIOR_CORRECT_XTRACK
#endif

/**
 * @brief Maximum Yaw Rate in AUTO Mode
 * 
 * @details Maximum yaw rotation rate (degrees per second) allowed during
 *          autonomous navigation. This limit prevents excessive yaw rates
 *          that could cause loss of control or navigation instability.
 * 
 * The 60 degrees/second limit provides:
 * - Reasonable heading change capability
 * - Prevention of excessive rotation rates
 * - Compatibility with underwater vehicle dynamics
 * - Smooth navigation between waypoints
 * 
 * @warning Higher rates may cause navigation instability in currents
 * 
 * @param AUTO_YAW_SLEW_RATE Maximum yaw rate in degrees/second
 * @default 60
 * 
 * @see AC_AttitudeControl for yaw rate limiting implementation
 */
#ifndef AUTO_YAW_SLEW_RATE
# define AUTO_YAW_SLEW_RATE    60
#endif

/**
 * @brief Minimum Speed for Look-Ahead Yaw Control
 * 
 * @details Minimum ground speed (cm/s) required before the submarine
 *          automatically aims toward its intended ground course. Below
 *          this speed, the submarine maintains its current heading to
 *          prevent erratic yaw behavior during slow maneuvering.
 * 
 * This threshold prevents:
 * - Excessive yaw oscillation at low speeds
 * - Navigation instability during position hold
 * - Compass hunting in minimal flow conditions
 * - Control system chattering near waypoints
 * 
 * @param YAW_LOOK_AHEAD_MIN_SPEED Minimum speed in cm/s
 * @default 100 (1 m/s)
 * 
 * @see AC_WPNav::get_bearing_to_destination() for look-ahead implementation
 */
#ifndef YAW_LOOK_AHEAD_MIN_SPEED
# define YAW_LOOK_AHEAD_MIN_SPEED  100
#endif

/** @} */ // End of config_auto_mode group

/**
 * @defgroup config_stabilize Stabilize Mode Rate Control Parameters
 * @brief Control system limits and authority for stabilized flight modes
 * 
 * @details Stabilize mode provides attitude stabilization with pilot control
 *          authority limits. These parameters define the maximum control
 *          inputs and attitude limits for safe submarine operation.
 * 
 * @{
 */

/**
 * @brief Maximum Roll/Pitch Control Input
 * 
 * @details Maximum roll and pitch control input in centidegrees that pilots
 *          can command in stabilized flight modes. This limit defines the
 *          maximum attitude authority available to pilots while maintaining
 *          automatic stabilization assistance.
 * 
 * The 4500 centidegree (45 degree) limit provides:
 * - Substantial control authority for maneuvering
 * - Safety margin preventing extreme attitudes
 * - Compatibility with underwater operational envelope
 * - Balance between control freedom and safety
 * 
 * @warning Excessive limits may compromise submarine stability
 * @note Underwater vehicles typically require smaller attitude limits than aircraft
 * 
 * @param ROLL_PITCH_INPUT_MAX Maximum control input in centidegrees
 * @default 4500 (45 degrees)
 * 
 * @see ModeStabilize for stabilized control implementation
 * @see AC_AttitudeControl for attitude limiting
 */
#ifndef ROLL_PITCH_INPUT_MAX
# define ROLL_PITCH_INPUT_MAX      4500
#endif

/**
 * @brief Default Maximum Attitude Angle Limit
 * 
 * @details Default value for ANGLE_MAX parameters that control maximum
 *          attitude angles in various flight modes. This provides a
 *          system-wide attitude limit that ensures safe operation across
 *          all stabilized modes.
 * 
 * This limit serves as:
 * - Default parameter value for attitude control
 * - Safety backup for flight mode attitude limits
 * - Consistent attitude envelope across modes
 * - Protection against parameter misconfiguration
 * 
 * @param DEFAULT_ANGLE_MAX Default maximum angle in centidegrees
 * @default 4500 (45 degrees)
 * 
 * @see AC_AttitudeControl for angle limiting implementation
 * @see AP_Param for parameter default value system
 */
#ifndef DEFAULT_ANGLE_MAX
# define DEFAULT_ANGLE_MAX         4500
#endif

/** @} */ // End of config_stabilize group

/**
 * @defgroup config_loiter Loiter Position Control Configuration
 * @brief Position hold and loiter mode control parameters
 * 
 * @details Loiter mode maintains submarine position using GPS or other
 *          position reference systems. These parameters configure the
 *          position control gains and behavior characteristics.
 * 
 * @{
 */

/**
 * @brief Horizontal Position Control Proportional Gain
 * 
 * @details Proportional gain for horizontal (X-Y plane) position control
 *          in loiter and other position-hold modes. This parameter determines
 *          how aggressively the submarine corrects position errors to
 *          maintain its desired location.
 * 
 * The gain affects:
 * - Position hold accuracy in currents and disturbances
 * - Response time to position command changes
 * - Stability margins for position control loop
 * - Power consumption during position holding
 * 
 * Higher values provide tighter position hold but may cause oscillation.
 * Lower values provide smoother operation but less precise position hold.
 * 
 * @param POS_XY_P Horizontal position control proportional gain
 * @default 1.0f
 * 
 * @see AC_PosControl for position control implementation
 * @see ModeLoiter for loiter mode integration
 */
#ifndef POS_XY_P
# define POS_XY_P               1.0f
#endif

/** @} */ // End of config_loiter group

/**
 * @defgroup config_poshold Position Hold Mode Configuration
 * @brief Advanced position hold mode parameters and capabilities
 * 
 * @details PosHold mode provides enhanced position holding with pilot
 *          override capability, allowing manual control while maintaining
 *          automatic position correction when pilot releases controls.
 * 
 * @{
 */

/**
 * @brief Position Hold Mode Enable/Disable
 * 
 * @details Controls whether PosHold flight mode is compiled into the
 *          ArduSub firmware. PosHold mode combines automatic position
 *          holding with pilot control override capability.
 * 
 * PosHold mode features:
 * - Automatic position hold when pilot releases controls
 * - Smooth transition between manual and automatic control
 * - Position drift compensation in currents
 * - Pilot override capability for maneuvering
 * 
 * @param POSHOLD_ENABLED Set to 1 to enable, 0 to disable
 * @default 1 (enabled)
 * 
 * @see ModePosHold for position hold mode implementation
 */
#ifndef POSHOLD_ENABLED
# define POSHOLD_ENABLED               1
#endif

/** @} */ // End of config_poshold group

/**
 * @defgroup config_throttle Throttle and Vertical Control Configuration
 * @brief Vertical motion control parameters for depth and altitude management
 * 
 * @details This section configures throttle control and vertical motion
 *          parameters for submarine depth control, surface operation,
 *          and pilot control authority in vertical axis.
 * 
 * @{
 */

/**
 * @brief Throttle Control Deadzone
 * 
 * @details Deadzone range (in PWM units) around mid-throttle position
 *          where no vertical movement is commanded in altitude hold
 *          and loiter modes. This deadzone prevents unwanted vertical
 *          motion from small throttle stick movements or transmitter jitter.
 * 
 * The deadzone provides:
 * - Stable depth/altitude hold without pilot input drift
 * - Elimination of transmitter noise effects
 * - Comfortable control feel for precise depth control
 * - Prevention of accidental depth changes during position hold
 * 
 * @param THR_DZ_DEFAULT Throttle deadzone in PWM units
 * @default 100
 * 
 * @see Sub::get_pilot_desired_climb_rate() for throttle processing
 */
#ifndef THR_DZ_DEFAULT
# define THR_DZ_DEFAULT         100
#endif

/**
 * @brief Maximum Pilot-Commanded Vertical Velocity
 * 
 * @details Maximum vertical velocity (cm/s) that pilots can command
 *          through throttle control in depth-hold and manual modes.
 *          This limit ensures safe vertical motion rates for submarine
 *          operations while providing adequate control authority.
 * 
 * The 500 cm/s (5 m/s) limit provides:
 * - Reasonable ascent/descent rates for operational needs
 * - Safety margin preventing excessive vertical speeds
 * - Compatibility with submarine structural limits
 * - Emergency ascent capability when required
 * 
 * @warning Excessive vertical rates may cause structural stress or control loss
 * @note Underwater ascent rates should consider decompression requirements
 * 
 * @param PILOT_VELZ_MAX Maximum vertical velocity in cm/s
 * @default 500 (5 m/s)
 * 
 * @see AC_PosControl for velocity control implementation
 */
#ifndef PILOT_VELZ_MAX
# define PILOT_VELZ_MAX    500
#endif

/**
 * @brief Default Maximum Pilot-Commanded Horizontal Speed
 * 
 * @details Maximum horizontal velocity (cm/s) that pilots can command
 *          during manual control modes. This parameter limits horizontal
 *          speed to ensure safe operation and prevent loss of control
 *          in underwater environments.
 * 
 * The 200 cm/s (2 m/s) limit provides:
 * - Safe maneuvering speeds for most underwater operations
 * - Adequate control authority for pilot maneuvering
 * - Protection against excessive speed-induced instability
 * - Reasonable power consumption characteristics
 * 
 * @param PILOT_SPEED_DEFAULT Maximum horizontal speed in cm/s
 * @default 200 (2 m/s)
 * 
 * @see Sub::get_pilot_desired_velocity() for velocity command processing
 */
#ifndef PILOT_SPEED_DEFAULT
# define PILOT_SPEED_DEFAULT 200
#endif

/**
 * @brief Default Vertical Acceleration Limit
 * 
 * @details Maximum vertical acceleration (cm/s²) allowed during pilot-
 *          controlled depth changes. This limit provides smooth depth
 *          transitions and prevents excessive acceleration that could
 *          cause loss of control or structural stress.
 * 
 * The acceleration limit ensures:
 * - Smooth depth transition profiles
 * - Prevention of excessive buoyancy changes
 * - Compatible operation with submarine dynamics
 * - Predictable control response characteristics
 * 
 * @param PILOT_ACCEL_Z_DEFAULT Maximum vertical acceleration in cm/s²
 * @default 100 (1 m/s²)
 * 
 * @see AC_PosControl for acceleration limiting implementation
 */
#ifndef PILOT_ACCEL_Z_DEFAULT
# define PILOT_ACCEL_Z_DEFAULT 100
#endif

/**
 * @brief Automatic Disarming Delay
 * 
 * @details Time delay (in seconds) before automatic disarming occurs
 *          after landing detection or motor stop conditions. For submarines,
 *          automatic disarming is typically disabled (0) to prevent
 *          inadvertent disarming during underwater operations.
 * 
 * Submarines require manual disarming because:
 * - No reliable "landing" detection underwater
 * - Continuous operation requirements for position hold
 * - Safety considerations for emergency situations
 * - Different operational patterns than aerial vehicles
 * 
 * @param AUTO_DISARMING_DELAY Disarming delay in seconds, 0 = disabled
 * @default 0 (disabled)
 * 
 * @see Sub::disarm_motors() for disarming logic
 */
#ifndef AUTO_DISARMING_DELAY
# define AUTO_DISARMING_DELAY  0
#endif

/** @} */ // End of config_throttle group

/**
 * @defgroup config_logging Data Logging System Configuration
 * @brief Flight data logging parameters and message selection
 * 
 * @details The logging system records critical flight data for analysis,
 *          debugging, and performance evaluation. These parameters configure
 *          which data streams are recorded to onboard storage systems.
 * 
 * @{
 */

/**
 * @brief Default Data Logging Bitmask
 * 
 * @details Defines the default set of data streams to be logged during
 *          submarine operations. This bitmask selects specific message
 *          types for recording, balancing data completeness with storage
 *          capacity and system performance.
 * 
 * The default logging configuration includes:
 * - MASK_LOG_ATTITUDE_MED: Medium-rate attitude data for control analysis
 * - MASK_LOG_GPS: Position and velocity data for navigation analysis  
 * - MASK_LOG_PM: Performance monitoring and CPU usage statistics
 * - MASK_LOG_CTUN: Control tuning data for attitude control analysis
 * - MASK_LOG_NTUN: Navigation tuning data for position control analysis
 * - MASK_LOG_RCIN: RC input commands for pilot action analysis
 * - MASK_LOG_IMU: Inertial measurement unit data for dynamics analysis
 * - MASK_LOG_CMD: Mission commands and mode changes
 * - MASK_LOG_CURRENT: Power consumption and battery status
 * - MASK_LOG_RCOUT: Actuator outputs for thruster performance analysis
 * - MASK_LOG_OPTFLOW: Optical flow sensor data for velocity estimation
 * - MASK_LOG_COMPASS: Compass readings for heading analysis
 * - MASK_LOG_CAMERA: Camera and gimbal control commands
 * - MASK_LOG_MOTBATT: Individual motor/battery monitoring data
 * 
 * This configuration provides comprehensive data for post-flight analysis
 * while maintaining reasonable storage requirements and logging performance.
 * 
 * @warning Enabling all logging options may impact real-time performance
 * @note Logging rates can be adjusted via LOG parameters at runtime
 * 
 * @param DEFAULT_LOG_BITMASK Bitmask selecting logged message types
 * @default Comprehensive submarine-optimized logging set
 * 
 * @see AP_Logger for logging system implementation
 * @see LogReader.cpp for log analysis tools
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

/** @} */ // End of config_logging group

/**
 * @defgroup config_default_modes Default Flight Mode Configuration
 * @brief Default flight mode assignments for submarine RC channel switching
 * 
 * @details This section defines the default flight modes assigned to the
 *          six-position flight mode switch on RC transmitters. These defaults
 *          provide a logical progression from manual to autonomous control
 *          suitable for submarine operations.
 * 
 * The default mode progression provides:
 * - Basic manual control modes for learning and emergencies
 * - Stabilized modes for assisted operation
 * - Surface modes for communication and recovery
 * - Logical skill progression from manual to assisted control
 * 
 * @{
 */

/**
 * @brief Flight Mode Switch Position 1 Default
 * 
 * @details Default flight mode for RC transmitter switch position 1.
 *          MANUAL mode provides direct thruster control without any
 *          stabilization, suitable for emergency situations and
 *          experienced operators.
 * 
 * @param FLIGHT_MODE_1 Default mode for switch position 1
 * @default Mode::Number::MANUAL
 * 
 * @see ModeManual for manual control implementation
 */
#ifndef FLIGHT_MODE_1
# define FLIGHT_MODE_1 Mode::Number::MANUAL
#endif

/**
 * @brief Flight Mode Switch Position 2 Default
 * 
 * @details Default flight mode for RC transmitter switch position 2.
 *          Second MANUAL position provides backup manual control
 *          capability for redundancy and emergency procedures.
 * 
 * @param FLIGHT_MODE_2 Default mode for switch position 2
 * @default Mode::Number::MANUAL
 */
#ifndef FLIGHT_MODE_2
# define FLIGHT_MODE_2 Mode::Number::MANUAL
#endif

/**
 * @brief Flight Mode Switch Position 3 Default
 * 
 * @details Default flight mode for RC transmitter switch position 3.
 *          STABILIZE mode provides attitude stabilization while
 *          maintaining direct pilot control authority, ideal for
 *          learning and normal operations.
 * 
 * @param FLIGHT_MODE_3 Default mode for switch position 3
 * @default Mode::Number::STABILIZE
 * 
 * @see ModeStabilize for stabilized control implementation
 */
#ifndef FLIGHT_MODE_3
# define FLIGHT_MODE_3 Mode::Number::STABILIZE
#endif

/**
 * @brief Flight Mode Switch Position 4 Default
 * 
 * @details Default flight mode for RC transmitter switch position 4.
 *          Second STABILIZE position provides backup stabilized
 *          control with consistent behavior characteristics.
 * 
 * @param FLIGHT_MODE_4 Default mode for switch position 4
 * @default Mode::Number::STABILIZE
 */
#ifndef FLIGHT_MODE_4
# define FLIGHT_MODE_4 Mode::Number::STABILIZE
#endif

/**
 * @brief Flight Mode Switch Position 5 Default
 * 
 * @details Default flight mode for RC transmitter switch position 5.
 *          SURFACE mode automatically controls depth to maintain
 *          the submarine at or near the water surface for
 *          communication and recovery operations.
 * 
 * @param FLIGHT_MODE_5 Default mode for switch position 5
 * @default Mode::Number::SURFACE
 * 
 * @see ModeSurface for surface control implementation
 */
#ifndef FLIGHT_MODE_5
# define FLIGHT_MODE_5 Mode::Number::SURFACE
#endif

/**
 * @brief Flight Mode Switch Position 6 Default
 * 
 * @details Default flight mode for RC transmitter switch position 6.
 *          Second SURFACE position provides backup surface control
 *          capability for emergency ascent and recovery procedures.
 * 
 * @param FLIGHT_MODE_6 Default mode for switch position 6
 * @default Mode::Number::SURFACE
 */
#ifndef FLIGHT_MODE_6
# define FLIGHT_MODE_6 Mode::Number::SURFACE
#endif

/** @} */ // End of config_default_modes group

/** @} */ // End of config_flight_modes group

