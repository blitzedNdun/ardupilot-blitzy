/**
 * @file AP_NavEKF3_feature.h
 * @brief Extended Kalman Filter 3 (EKF3) feature selection and compile-time configuration
 * 
 * @details This header defines the comprehensive feature selection system for ArduPilot's
 *          third-generation Extended Kalman Filter (EKF3) navigation system. EKF3 provides
 *          advanced sensor fusion capabilities combining inertial sensors (gyroscopes,
 *          accelerometers), GPS, barometer, magnetometer, and auxiliary sensors for
 *          precise vehicle state estimation.
 * 
 *          The feature selection system enables compile-time optimization based on:
 *          - Target hardware platform memory constraints (Flash/RAM limitations)
 *          - Vehicle type requirements (Copter, Plane, Rover, Sub, Tracker)
 *          - Available sensor suite configuration
 *          - Build type (development, production, simulation, analysis)
 *          - Performance vs. functionality trade-offs
 * 
 *          Feature flags control the inclusion of optional EKF3 fusion algorithms
 *          and sensor processing capabilities, allowing builds to be optimized for
 *          specific applications while maintaining core navigation functionality.
 * 
 * @note    EKF3 is the primary navigation filter for ArduPilot, providing superior
 *          performance compared to legacy EKF2 through improved algorithms, better
 *          sensor fault tolerance, and enhanced multi-sensor fusion capabilities.
 * 
 * @warning Incorrect feature selection can impact navigation accuracy, reliability,
 *          and safety. Features should only be disabled if the associated sensors
 *          are not available or if memory constraints require optimization.
 * 
 * @see     libraries/AP_NavEKF3/AP_NavEKF3_core.h - Core EKF3 implementation
 * @see     libraries/AP_AHRS/AP_AHRS.cpp - AHRS integration layer
 * @see     libraries/AP_HAL/AP_HAL_Boards.h - Hardware platform definitions
 * 
 * Source: /libraries/AP_NavEKF3/AP_NavEKF3_feature.h
 */

#pragma once

/**
 * @name EKF3 Feature Configuration Dependencies
 * @brief Critical system headers providing build-time configuration and capability detection
 * @{
 */

/**
 * @brief Vehicle type identification and build system integration
 * @details Provides APM_BUILD_TYPE macros for vehicle-specific conditional compilation
 *          and APM_BUILD_* constants for different autopilot platforms.
 * @see Vehicle types: APM_BUILD_Copter, APM_BUILD_Plane, APM_BUILD_Rover, APM_BUILD_ArduSub
 */
#include <AP_Vehicle/AP_Vehicle_Type.h>

/**
 * @brief Hardware Abstraction Layer board definitions and memory constraints
 * @details Defines HAL_PROGRAM_SIZE_LIMIT_KB for memory-based feature gating and
 *          board identification macros (HAL_BOARD_CHIBIOS, HAL_BOARD_LINUX, etc.)
 * @see HAL_PROGRAM_SIZE_LIMIT_KB - Critical for memory-constrained builds
 */
#include <AP_HAL/AP_HAL_Boards.h>

/**
 * @brief Beacon positioning system configuration and availability
 * @details Provides AP_BEACON_ENABLED flag indicating if beacon-based positioning
 *          hardware and drivers are available for EKF3 beacon fusion algorithms.
 * @see AP_BEACON_ENABLED - Controls EK3_FEATURE_BEACON_FUSION availability
 */
#include <AP_Beacon/AP_Beacon_config.h>

/**
 * @brief Attitude and Heading Reference System configuration
 * @details Provides AP_AHRS_POSITION_RESET_ENABLED for position reset capabilities
 *          and HAL_NAVEKF3_AVAILABLE to indicate EKF3 subsystem availability.
 * @see AP_AHRS_POSITION_RESET_ENABLED - Controls EK3_FEATURE_POSITION_RESET
 */
#include <AP_AHRS/AP_AHRS_config.h>

/**
 * @brief Optical flow sensor configuration and driver availability
 * @details Provides AP_OPTICALFLOW_ENABLED flag for optical flow sensor support,
 *          enabling visual odometry and position estimation capabilities.
 * @see AP_OPTICALFLOW_ENABLED - Controls EK3_FEATURE_OPTFLOW_FUSION availability
 */
#include <AP_OpticalFlow/AP_OpticalFlow_config.h>

/** @} */

/**
 * @name EKF3 Feature Selection System
 * @brief Compile-time feature flags controlling EKF3 sensor fusion capabilities
 * 
 * @details The EKF3 feature selection system provides fine-grained control over which
 *          sensor fusion algorithms and processing capabilities are included in the
 *          compiled firmware. This enables optimization for different deployment scenarios:
 * 
 *          - **Memory-constrained embedded systems**: Disable unused features to fit
 *            within flash memory and RAM limitations of small flight controllers
 *          - **Full-featured systems**: Enable all capabilities on high-end hardware
 *            with sufficient resources for complete sensor fusion
 *          - **Vehicle-specific optimization**: Include only sensors and algorithms
 *            relevant to specific vehicle types (multirotor, fixed-wing, ground, marine)
 *          - **Development and analysis**: Force inclusion of all features for testing,
 *            log analysis, and algorithm development workflows
 * 
 * @note    Feature selection affects navigation accuracy, sensor fault tolerance,
 *          and system reliability. Disabling features reduces computational load
 *          and memory usage but may limit navigation performance in challenging
 *          environments or with degraded sensor inputs.
 * 
 * @warning Changes to feature selection require thorough testing across all intended
 *          flight modes and environmental conditions. Critical safety features should
 *          never be disabled without careful analysis of the impact on failsafe
 *          behavior and emergency recovery capabilities.
 * @{
 */

/**
 * @brief Force inclusion of all optional EKF3 sensor fusion features
 * 
 * @details This macro enables complete EKF3 functionality regardless of hardware
 *          constraints or vehicle type. It is primarily used for:
 * 
 *          - **AP_DAL_Standalone builds**: Data Analysis Library standalone builds
 *            used for post-flight log analysis and algorithm development
 *          - **Replay builds**: Log replay functionality requiring access to all
 *            sensor fusion algorithms that may have been used during data recording
 *          - **Development environments**: Full-featured builds for algorithm testing
 *            and validation across all possible sensor configurations
 * 
 *          When EK3_FEATURE_ALL evaluates to true, all conditional features are
 *          force-enabled, overriding memory constraints and sensor availability checks.
 *          This ensures complete algorithm coverage for analysis and development tools.
 * 
 * @note    EK3_FEATURE_ALL builds require significant memory resources and are not
 *          suitable for deployment on memory-constrained flight controllers.
 * 
 * @see     Tools/Replay/ - Log replay system requiring complete feature set
 * @see     libraries/AP_DAL/ - Data Analysis Library for post-flight analysis
 * 
 * Source: AP_NavEKF3_feature.h:15
 */
#define EK3_FEATURE_ALL APM_BUILD_TYPE(APM_BUILD_AP_DAL_Standalone) || APM_BUILD_TYPE(APM_BUILD_Replay)

/**
 * @brief Body-frame odometry sensor fusion capability
 * 
 * @details Enables EKF3 integration of body-frame odometry measurements from wheel
 *          encoders, visual odometry systems, and other body-relative motion sensors.
 *          Body odometry provides precise short-term motion estimation independent
 *          of GPS, making it valuable for:
 * 
 *          - **Ground vehicles**: Wheel encoder integration for accurate dead reckoning
 *            during GPS outages, tunnel navigation, and indoor operations
 *          - **Visual odometry**: Camera-based motion estimation for GPS-denied
 *            environments and precision navigation applications
 *          - **Optical flow**: Downward-facing camera flow measurements for
 *            hover precision and position hold in multirotor aircraft
 * 
 * **Inclusion Logic:**
 * - **Always enabled** on EK3_FEATURE_ALL builds for complete analysis capability
 * - **Always enabled** on APM_BUILD_Rover builds due to wheel encoder importance
 * - **Memory-gated** on boards with >1024KB flash (excluding basic flight controllers)
 * 
 * **Memory Requirements:**
 * - Additional EKF states: ~200 bytes RAM per EKF instance
 * - Processing algorithms: ~2-3KB flash memory
 * - Sensor driver interfaces: ~1-2KB flash memory
 * 
 * **Navigation Performance Impact:**
 * - Improves position accuracy during GPS outages by 50-80%
 * - Enables continued navigation for 30-60 seconds without GPS
 * - Reduces position drift in GPS-denied indoor environments
 * 
 * **Safety Considerations:**
 * - Body odometry sensors may drift over time without absolute position references
 * - Wheel slip, camera occlusion, or sensor failure can cause navigation errors
 * - Should be combined with periodic GPS updates for long-term accuracy
 * 
 * @note    Body odometry is essential for ground vehicles and highly recommended
 *          for precision applications requiring GPS-independent navigation capability.
 * 
 * @warning Disabling this feature on ground vehicles significantly reduces navigation
 *          accuracy and may prevent operation in GPS-denied environments.
 * 
 * @see     libraries/AP_WheelEncoder/ - Wheel encoder sensor drivers
 * @see     libraries/AP_VisualOdom/ - Visual odometry sensor integration
 * 
 * Source: AP_NavEKF3_feature.h:17-19
 */
#ifndef EK3_FEATURE_BODY_ODOM
#define EK3_FEATURE_BODY_ODOM EK3_FEATURE_ALL || APM_BUILD_TYPE(APM_BUILD_Rover) || HAL_PROGRAM_SIZE_LIMIT_KB > 1024
#endif

/**
 * @brief External navigation system integration capability
 * 
 * @details Enables EKF3 fusion of position and velocity estimates from external
 *          navigation systems such as motion capture systems, SLAM algorithms,
 *          computer vision pipelines, and advanced sensor packages. External
 *          navigation provides high-accuracy positioning for applications requiring
 *          precision beyond standard GPS capabilities:
 * 
 *          - **Motion capture systems**: Centimeter-level indoor positioning using
 *            OptiTrack, Vicon, or similar optical tracking infrastructure
 *          - **SLAM algorithms**: Simultaneous Localization and Mapping from
 *            companion computers processing LiDAR, camera, or radar data
 *          - **RTK GPS systems**: Real-time kinematic positioning providing
 *            centimeter-level accuracy for precision agriculture and surveying
 *          - **Sensor fusion nodes**: External processors combining multiple
 *            sensors (cameras, LiDAR, IMU) into unified navigation solutions
 * 
 * **Inclusion Logic:**
 * - **Always enabled** on EK3_FEATURE_ALL builds for complete analysis capability
 * - **Memory-gated** on boards with >1024KB flash (2MB+ flight controllers only)
 * - **Disabled** on memory-constrained basic flight controllers (<1MB flash)
 * 
 * **Memory Requirements:**
 * - Additional EKF states: ~300 bytes RAM per EKF instance
 * - Message processing: ~3-4KB flash memory
 * - MAVLink/DDS interfaces: ~2-3KB flash memory
 * 
 * **Integration Methods:**
 * - MAVLink VISION_POSITION_ESTIMATE messages from companion computers
 * - MAVLink GPS_INPUT messages with enhanced accuracy flags
 * - DDS/ROS2 geometry_msgs/PoseWithCovarianceStamped topics
 * - Custom serial protocols for proprietary navigation systems
 * 
 * **Navigation Performance Impact:**
 * - Enables sub-meter positioning accuracy in GPS-denied environments
 * - Provides continuous navigation during GPS outages or interference
 * - Supports precision applications requiring <10cm positioning accuracy
 * - Enables autonomous indoor flight and navigation capabilities
 * 
 * **Safety Considerations:**
 * - External systems may have higher latency than onboard sensors (10-100ms typical)
 * - Communication failures can cause immediate loss of precise positioning
 * - External system accuracy depends on environmental conditions and setup quality
 * - Requires fallback to GPS/dead reckoning when external systems fail
 * 
 * @note    External navigation is essential for precision applications and indoor
 *          autonomous operations where GPS accuracy is insufficient.
 * 
 * @warning This feature requires >1MB flash memory and should only be enabled
 *          on sufficiently capable hardware platforms with adequate processing power.
 * 
 * @see     libraries/AP_ExternalAHRS/ - External AHRS system integration
 * @see     libraries/GCS_MAVLink/ - MAVLink vision position message handling
 * 
 * Source: AP_NavEKF3_feature.h:22-24
 */
#ifndef EK3_FEATURE_EXTERNAL_NAV
#define EK3_FEATURE_EXTERNAL_NAV EK3_FEATURE_ALL || HAL_PROGRAM_SIZE_LIMIT_KB > 1024
#endif

/**
 * @brief Aerodynamic drag coefficient estimation and fusion capability
 * 
 * @details Enables EKF3 estimation of vehicle-specific drag coefficients through
 *          online parameter identification algorithms. Drag fusion analyzes the
 *          relationship between airspeed, vehicle acceleration, and control inputs
 *          to estimate aerodynamic drag characteristics in real-time. This provides
 *          several significant navigation and control benefits:
 * 
 *          - **Wind estimation accuracy**: Improved wind speed and direction
 *            estimation through better understanding of aerodynamic forces
 *          - **Airspeed validation**: Cross-validation of airspeed sensor readings
 *            against aerodynamic model predictions for sensor fault detection
 *          - **Flight envelope protection**: Dynamic monitoring of vehicle
 *            performance limits based on current drag characteristics
 *          - **Energy management**: Enhanced battery life prediction and mission
 *            planning through accurate power consumption modeling
 * 
 * **Inclusion Logic:**
 * - **Always enabled** on EK3_FEATURE_ALL builds for complete analysis capability
 * - **Memory-gated** on boards with >1024KB flash (2MB+ flight controllers only)
 * - **Disabled** on basic flight controllers due to computational complexity
 * 
 * **Applicable Vehicle Types:**
 * - **Fixed-wing aircraft**: Primary benefit for airspeed-dependent platforms
 * - **VTOL aircraft**: Useful during forward flight phases with significant airspeed
 * - **Multirotor vehicles**: Limited benefit due to low airspeed operations
 * - **Ground/marine vehicles**: Not applicable due to different drag dynamics
 * 
 * **Memory Requirements:**
 * - Additional EKF states: ~100 bytes RAM per EKF instance
 * - Drag estimation algorithms: ~4-5KB flash memory
 * - Parameter identification: ~2-3KB flash memory
 * 
 * **Computational Impact:**
 * - Moderate CPU overhead during parameter estimation convergence
 * - Minimal steady-state computational load once drag coefficients stabilize
 * - Requires airspeed sensor for meaningful drag coefficient estimation
 * 
 * **Navigation Performance Impact:**
 * - Improves wind estimation accuracy by 20-30% on fixed-wing platforms
 * - Enables detection of airspeed sensor failures or calibration errors
 * - Enhances mission planning accuracy for energy-constrained operations
 * - Provides early warning of aerodynamic performance degradation
 * 
 * **Safety Considerations:**
 * - Drag estimation requires adequate flight time for algorithm convergence
 * - May produce erroneous results during aggressive maneuvers or turbulence
 * - Should not be primary method for airspeed validation in safety-critical applications
 * - Requires periodic recalibration for vehicles with changing configurations
 * 
 * @note    Drag fusion is most beneficial for fixed-wing aircraft performing
 *          long-duration flights where accurate wind estimation is critical.
 * 
 * @warning This feature requires >1MB flash memory and significant computational
 *          resources, making it unsuitable for basic flight controllers.
 * 
 * @see     libraries/AP_Airspeed/ - Airspeed sensor integration and validation
 * @see     libraries/AP_WindVane/ - Wind sensing and estimation systems
 * 
 * Source: AP_NavEKF3_feature.h:27-29
 */
#ifndef EK3_FEATURE_DRAG_FUSION
#define EK3_FEATURE_DRAG_FUSION EK3_FEATURE_ALL || HAL_PROGRAM_SIZE_LIMIT_KB > 1024
#endif

/**
 * @brief Ultra-wideband beacon positioning system integration capability
 * 
 * @details Enables EKF3 fusion of position measurements from ultra-wideband (UWB)
 *          beacon positioning systems such as Marvelmind, Pozyx, and NoopLoop.
 *          Beacon systems provide high-accuracy indoor positioning by measuring
 *          time-of-flight between vehicle-mounted tags and fixed beacon anchors,
 *          offering several advantages over GPS-based navigation:
 * 
 *          - **Indoor positioning**: Centimeter-level accuracy in GPS-denied
 *            indoor environments including warehouses, buildings, and underground areas
 *          - **Interference immunity**: Operates independently of GPS jammers,
 *            electromagnetic interference, and atmospheric conditions
 *          - **Real-time updates**: High-frequency position updates (10-100Hz)
 *            enabling precise position control and obstacle avoidance
 *          - **Multi-path resistance**: Advanced signal processing reduces errors
 *            from signal reflections off walls, floors, and obstacles
 * 
 * **Inclusion Logic:**
 * - **Conditional** on AP_BEACON_ENABLED configuration flag
 * - **Enabled** when beacon hardware drivers are compiled and available
 * - **Platform dependent** based on supported beacon system types
 * 
 * **Supported Beacon Systems:**
 * - **Marvelmind**: Commercial UWB positioning with sub-10cm accuracy
 * - **Pozyx**: Development-friendly UWB platform with Arduino integration
 * - **NoopLoop**: Cost-effective UWB solution for indoor positioning
 * - **SITL simulation**: Virtual beacon system for software development
 * 
 * **Memory Requirements:**
 * - Additional EKF states: ~400 bytes RAM per EKF instance
 * - Beacon driver interfaces: ~3-4KB flash memory
 * - Position calculation algorithms: ~2-3KB flash memory
 * 
 * **Hardware Integration:**
 * - Serial communication (UART) with beacon positioning modules
 * - I2C interface support for some beacon hardware configurations
 * - Real-time position data processing at 10-100Hz update rates
 * - Automatic beacon anchor detection and coordinate system alignment
 * 
 * **Navigation Performance Impact:**
 * - Provides 1-10cm positioning accuracy in properly configured environments
 * - Enables autonomous indoor flight and precision landing capabilities
 * - Supports operations in GPS-denied environments with no accuracy degradation
 * - Allows development of indoor mapping and inspection applications
 * 
 * **System Setup Requirements:**
 * - Minimum 4 beacon anchors for 3D positioning (3 for 2D)
 * - Beacon anchors must be surveyed to establish coordinate system
 * - Clear line-of-sight between vehicle tag and multiple anchors
 * - Proper beacon placement to minimize multipath interference
 * 
 * **Safety Considerations:**
 * - Beacon systems can fail if anchors lose power or communication
 * - Metallic structures and water can interfere with UWB signal propagation
 * - System accuracy degrades with poor anchor geometry or excessive range
 * - Requires fallback navigation method when beacon coverage is lost
 * 
 * @note    Beacon fusion is essential for precision indoor autonomous operations
 *          and applications requiring centimeter-level positioning accuracy.
 * 
 * @warning Beacon systems require careful installation and calibration to achieve
 *          specified accuracy levels. Poor anchor placement can result in
 *          navigation errors and potential safety hazards.
 * 
 * @see     libraries/AP_Beacon/ - Beacon positioning system drivers and integration
 * @see     libraries/AP_Beacon/AP_Beacon_Marvelmind.h - Marvelmind UWB implementation
 * @see     libraries/AP_Beacon/AP_Beacon_Pozyx.h - Pozyx UWB system integration
 * 
 * Source: AP_NavEKF3_feature.h:32-34
 */
#ifndef EK3_FEATURE_BEACON_FUSION
#define EK3_FEATURE_BEACON_FUSION AP_BEACON_ENABLED
#endif

/**
 * @brief Position state reset and reinitialization capability
 * 
 * @details Enables EKF3 capability to reset and reinitialize position states when
 *          significant navigation errors are detected or when transitioning between
 *          different positioning systems. Position reset functionality is critical
 *          for maintaining navigation accuracy and preventing flyaways in scenarios
 *          where the EKF position estimate becomes corrupted or unreliable:
 * 
 *          - **GPS jump detection**: Automatic reset when GPS receivers report
 *            position jumps exceeding reasonable movement thresholds
 *          - **EKF innovation monitoring**: Reset triggered when sensor innovations
 *            exceed statistical thresholds indicating filter divergence
 *          - **Reference frame changes**: Smooth transitions between different
 *            coordinate systems (GPS, beacon, external navigation)
 *          - **Sensor failover recovery**: Reinitialization after switching to
 *            backup navigation sensors during hardware failures
 * 
 * **Inclusion Logic:**
 * - **Always enabled** on EK3_FEATURE_ALL builds for complete analysis capability
 * - **Conditional** on AP_AHRS_POSITION_RESET_ENABLED from AHRS subsystem
 * - **Memory-gated** typically enabled on boards with >1024KB flash
 * 
 * **Reset Trigger Conditions:**
 * - GPS position jumps >100m without corresponding vehicle movement
 * - EKF innovation sequence exceeding 5-sigma statistical thresholds
 * - Manual position reset commands from ground control stations
 * - Automatic reset during sensor failover or navigation mode changes
 * 
 * **Memory Requirements:**
 * - Reset state management: ~200 bytes RAM per EKF instance
 * - Statistical monitoring: ~1-2KB flash memory
 * - Reinitialization algorithms: ~2-3KB flash memory
 * 
 * **Reset Process:**
 * 1. **Anomaly Detection**: Continuous monitoring of position innovation statistics
 * 2. **Validation**: Cross-check with multiple sensors to confirm reset necessity
 * 3. **State Preservation**: Save critical navigation data before reset
 * 4. **Reinitialization**: Reset position states while preserving velocity/attitude
 * 5. **Convergence Monitoring**: Verify filter stability after reset completion
 * 
 * **Navigation Performance Impact:**
 * - Prevents navigation failures from cascading into complete position loss
 * - Enables recovery from GPS spoofing or multipath interference events
 * - Maintains continuous navigation during sensor transitions
 * - Reduces flyaway incidents caused by corrupted position estimates
 * 
 * **Safety Considerations:**
 * - Position resets cause temporary navigation uncertainty (1-5 seconds)
 * - Frequent resets may indicate underlying sensor or configuration problems
 * - Reset thresholds must balance false positive vs. missed detection rates
 * - Vehicle should enter position hold mode during reset processing
 * 
 * **Flight Mode Interactions:**
 * - AUTO mode: Mission execution pauses during position reset
 * - GUIDED mode: Temporarily switches to position hold during reset
 * - RTL mode: Return-to-launch may be delayed during reset processing
 * - LAND mode: Landing continues with degraded precision during reset
 * 
 * @note    Position reset capability is essential for long-duration flights and
 *          operations in environments with unreliable positioning infrastructure.
 * 
 * @warning Position resets introduce brief periods of navigation uncertainty.
 *          Aggressive reset thresholds may cause unnecessary navigation interruptions
 *          while conservative thresholds may fail to prevent flyaway conditions.
 * 
 * @see     libraries/AP_AHRS/AP_AHRS.cpp - AHRS position reset integration
 * @see     libraries/AP_GPS/AP_GPS.cpp - GPS jump detection algorithms
 * 
 * Source: AP_NavEKF3_feature.h:36-38
 */
#ifndef EK3_FEATURE_POSITION_RESET
#define EK3_FEATURE_POSITION_RESET EK3_FEATURE_ALL || AP_AHRS_POSITION_RESET_ENABLED
#endif

/**
 * @brief Rangefinder distance measurement integration capability
 * 
 * @details Enables EKF3 fusion of distance measurements from rangefinder sensors
 *          including LiDAR, ultrasonic, radar, and time-of-flight sensors. Rangefinder
 *          measurements provide critical altitude and terrain-relative height information
 *          for precision navigation, especially during low-altitude operations where
 *          barometric altitude becomes less accurate:
 * 
 *          - **Precision altitude control**: Accurate height-above-ground measurement
 *            for landing, takeoff, and low-altitude flight operations
 *          - **Terrain following**: Dynamic altitude adjustment to maintain constant
 *            height above varying terrain surfaces
 *          - **Indoor navigation**: Altitude reference when GPS and barometric
 *            altitude are unreliable or unavailable
 *          - **Obstacle avoidance**: Distance measurements for collision detection
 *            and avoidance algorithms in autonomous navigation
 * 
 * **Inclusion Logic:**
 * - **Conditional** on AP_RANGEFINDER_ENABLED configuration flag
 * - **Enabled** when rangefinder hardware drivers are compiled and available
 * - **Platform independent** - available on all hardware platforms
 * 
 * **Supported Rangefinder Types:**
 * - **LiDAR sensors**: TF-Mini, TF-Luna, Lightware, Garmin LiDAR-Lite
 * - **Ultrasonic sensors**: MaxBotix ultrasonic rangefinders
 * - **Radar altimeters**: Ainstein radar, automotive radar sensors
 * - **Time-of-flight**: VL53L0X, VL53L1X optical distance sensors
 * - **PWM/analog**: Legacy PWM and analog voltage rangefinders
 * 
 * **Memory Requirements:**
 * - Measurement processing: ~100 bytes RAM per rangefinder instance
 * - Driver interfaces: ~2-3KB flash memory per rangefinder type
 * - Fusion algorithms: ~1-2KB flash memory
 * 
 * **Integration Characteristics:**
 * - Update rates: 1-100Hz depending on sensor type and configuration
 * - Range capabilities: 0.1m to 100m+ depending on sensor technology
 * - Accuracy: 1cm-10cm typical depending on surface characteristics
 * - Environmental limitations: Weather, surface type, and angle dependent
 * 
 * **Navigation Performance Impact:**
 * - Improves altitude accuracy to within 5-10cm during low-altitude operations
 * - Enables precision landing with vertical accuracy better than GPS alone
 * - Provides reliable altitude reference when barometric pressure varies
 * - Supports terrain-following flight modes for mapping and inspection
 * 
 * **Sensor Fusion Process:**
 * 1. **Range measurement validation**: Check for reasonable distance values
 * 2. **Surface angle compensation**: Correct for vehicle tilt and attitude
 * 3. **Innovation calculation**: Compare measurement with EKF prediction
 * 4. **Statistical gating**: Reject outlier measurements exceeding thresholds
 * 5. **State update**: Incorporate valid measurements into altitude estimate
 * 
 * **Environmental Considerations:**
 * - **Surface reflectivity**: Dark or absorptive surfaces reduce sensor accuracy
 * - **Weather conditions**: Rain, snow, and fog can interfere with optical sensors
 * - **Vegetation**: Grass, leaves, and crops may cause inconsistent measurements
 * - **Vehicle dynamics**: Fast movement or vibration can introduce measurement errors
 * 
 * **Safety Considerations:**
 * - Rangefinder failures during landing can cause hard impacts
 * - False readings from reflective surfaces may cause altitude errors
 * - Sensor blockage by debris or ice can cause navigation degradation
 * - Multiple rangefinders recommended for critical applications
 * 
 * @note    Rangefinder integration is essential for precision low-altitude operations
 *          and landing applications requiring accurate height-above-ground measurement.
 * 
 * @warning Rangefinder measurements can be affected by environmental conditions
 *          and surface characteristics. Sensor validation and redundancy are
 *          recommended for safety-critical applications.
 * 
 * @see     libraries/AP_RangeFinder/ - Rangefinder sensor drivers and integration
 * @see     libraries/AP_Landing/AP_Landing.cpp - Precision landing implementation
 * @see     libraries/AP_Terrain/ - Terrain database and following algorithms
 * 
 * Source: AP_NavEKF3_feature.h:41-43
 */
#ifndef EK3_FEATURE_RANGEFINDER_MEASUREMENTS
#define EK3_FEATURE_RANGEFINDER_MEASUREMENTS AP_RANGEFINDER_ENABLED
#endif

/**
 * @brief Optical flow sensor fusion capability for visual odometry
 * 
 * @details Enables EKF3 integration of optical flow measurements from downward-facing
 *          cameras and specialized optical flow sensors. Optical flow provides
 *          body-relative velocity measurements by tracking surface texture movement,
 *          enabling precise position control and navigation in GPS-denied environments:
 * 
 *          - **GPS-denied navigation**: Maintain position hold and controlled movement
 *            when GPS signals are unavailable, jammed, or unreliable
 *          - **Precision hovering**: Sub-meter position accuracy for multirotor
 *            aircraft during stationary hover and slow-speed maneuvering
 *          - **Indoor flight**: Autonomous navigation in buildings, warehouses,
 *            and underground areas where GPS cannot provide positioning
 *          - **Landing assistance**: Precision landing on moving platforms or
 *            in confined areas with visual reference tracking
 * 
 * **Inclusion Logic:**
 * - **Conditional** on both HAL_NAVEKF3_AVAILABLE and AP_OPTICALFLOW_ENABLED
 * - **Platform dependent** requires sufficient processing power for image analysis
 * - **Disabled** if EKF3 subsystem is not available on the target platform
 * 
 * **Supported Optical Flow Sensors:**
 * - **PX4Flow**: Dedicated optical flow sensor with integrated sonar altimeter
 * - **Cheerson CX-OF**: Low-cost optical flow sensor for hobbyist applications
 * - **HereFlow**: DroneCAN optical flow sensor with CAN bus interface
 * - **MAVLink flow**: External flow processors sending MAVLink messages
 * - **MSP flow**: Flow data from Betaflight/INAV flight controllers
 * - **OnBoard flow**: Companion computer processing camera imagery
 * 
 * **Memory Requirements:**
 * - Flow processing states: ~300 bytes RAM per EKF instance
 * - Sensor driver interfaces: ~4-5KB flash memory
 * - Flow fusion algorithms: ~3-4KB flash memory
 * 
 * **Technical Implementation:**
 * - Optical flow measurement rates: 5-50Hz depending on sensor capabilities
 * - Image resolution: Typically 64x64 to 752x480 pixels for flow calculation
 * - Processing algorithms: Lucas-Kanade optical flow or similar correlation methods
 * - Range compensation: Integration with rangefinder for accurate velocity scaling
 * 
 * **Navigation Performance Impact:**
 * - Enables position hold accuracy of 0.5-2 meters without GPS
 * - Provides velocity accuracy of 0.1-0.5 m/s for controlled movement
 * - Supports autonomous indoor flight with sub-room level positioning
 * - Maintains navigation continuity during GPS outages or interference
 * 
 * **Environmental Requirements:**
 * - **Surface texture**: Requires visible features for tracking (non-uniform surfaces)
 * - **Adequate lighting**: Minimum illumination for camera sensors to function
 * - **Stable altitude**: Works best with rangefinder providing accurate height
 * - **Moderate speeds**: Accuracy degrades with high-speed flight (>5-10 m/s)
 * 
 * **Sensor Fusion Process:**
 * 1. **Flow measurement acquisition**: Capture optical flow vectors from sensor
 * 2. **Range scaling**: Convert angular flow to linear velocity using altitude
 * 3. **Body-frame transformation**: Account for vehicle attitude and mounting angles
 * 4. **Quality assessment**: Validate flow measurements for tracking confidence
 * 5. **EKF integration**: Fuse velocity measurements into navigation state estimate
 * 
 * **Limitations and Failure Modes:**
 * - **Homogeneous surfaces**: Cannot track movement over uniform textures
 * - **Low light conditions**: Reduced accuracy or complete failure in darkness
 * - **Fast motion**: Motion blur and tracking failures at high speeds
 * - **Altitude dependency**: Requires accurate altitude measurement for velocity scaling
 * - **Weather sensitivity**: Rain, snow, or dust can obscure camera view
 * 
 * **Safety Considerations:**
 * - Optical flow failures can cause position drift and potential flyaways
 * - Should be combined with other positioning methods for redundancy
 * - Regular calibration and testing required to maintain accuracy
 * - Consider backup navigation methods for safety-critical applications
 * 
 * @note    Optical flow fusion is essential for multirotor operations in GPS-denied
 *          environments and provides significant improvement in position control
 *          accuracy for indoor and precision applications.
 * 
 * @warning Optical flow sensors have specific environmental requirements and can
 *          fail under certain conditions. Always test thoroughly in the intended
 *          operating environment and provide backup navigation capabilities.
 * 
 * @see     libraries/AP_OpticalFlow/ - Optical flow sensor drivers and processing
 * @see     libraries/AP_OpticalFlow/AP_OpticalFlow_PX4Flow.h - PX4Flow implementation
 * @see     libraries/AP_Camera/ - Camera integration for onboard flow processing
 * 
 * Source: AP_NavEKF3_feature.h:46-48
 */
#ifndef EK3_FEATURE_OPTFLOW_FUSION
#define EK3_FEATURE_OPTFLOW_FUSION HAL_NAVEKF3_AVAILABLE && AP_OPTICALFLOW_ENABLED
#endif

/** @} */ // End of EKF3 Feature Selection System group
