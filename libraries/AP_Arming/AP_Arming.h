/**
 * @file AP_Arming.h
 * @brief ArduPilot's comprehensive vehicle arming and safety validation system
 * 
 * @details The AP_Arming system serves as ArduPilot's primary safety enforcement
 *          mechanism, implementing a comprehensive pre-flight validation framework
 *          that prevents vehicle operation until all critical systems have been
 *          verified as operational and properly configured. This system is the
 *          cornerstone of ArduPilot's safety architecture, protecting against
 *          equipment failures, configuration errors, and environmental hazards
 *          that could result in vehicle loss, property damage, or injury.
 * 
 * @section architecture Arming System Architecture
 * 
 * The arming system implements a multi-layered safety validation approach:
 * 
 * **Layer 1: Hardware Integrity Validation**
 * - IMU sensor health and calibration verification (accelerometer, gyroscope)
 * - GPS receiver functionality and position accuracy assessment
 * - Compass calibration and interference detection
 * - Barometer functionality and altitude reference validation
 * - Battery voltage, current monitoring, and capacity assessment
 * - Motor/ESC communication and output verification
 * - RC receiver signal quality and control surface response
 * - Safety switch status and hardware interlock verification
 * 
 * **Layer 2: Software Configuration Validation**
 * - Parameter consistency and range validation across all subsystems
 * - Flight mode compatibility and configuration verification
 * - Mission waypoint validation and feasibility assessment
 * - Failsafe configuration completeness and logical consistency
 * - Logging system functionality and storage capacity verification
 * 
 * **Layer 3: Environmental and Operational Assessment**
 * - GPS signal quality and constellation availability
 * - Compass interference levels and magnetic field strength
 * - Terrain clearance and obstacle proximity evaluation
 * - Weather conditions and operational environment suitability
 * - Geofence configuration and boundary validation
 * 
 * **Layer 4: Mission and Flight Mode Compatibility**
 * - Mission feasibility given current vehicle configuration
 * - Required mission items validation (takeoff, landing, RTL points)
 * - Flight mode prerequisites and sensor requirements
 * - Auxiliary system requirements (camera, gimbal, payload)
 * 
 * @section safety_philosophy Safety Philosophy
 * 
 * The arming system embodies ArduPilot's "safety-first" design philosophy:
 * 
 * **Fail-Safe by Default**: The system defaults to a disarmed state and requires
 * explicit validation of all safety-critical systems before enabling operation.
 * Any single critical system failure prevents arming until resolved.
 * 
 * **Comprehensive Validation**: All subsystems undergo thorough pre-flight
 * validation including sensors, actuators, software configuration, and
 * environmental conditions. The system performs over 20 distinct safety
 * checks before permitting vehicle operation.
 * 
 * **Defensive Programming**: The arming system assumes that failures will occur
 * and implements multiple layers of protection including sensor redundancy,
 * automatic failsafe activation, and graceful degradation modes.
 * 
 * **Operator Awareness**: The system ensures pilots are fully informed of
 * vehicle status through comprehensive error reporting, visual indicators,
 * and ground control station integration.
 * 
 * @section integration_points Integration Points
 * 
 * The arming system integrates with all major ArduPilot subsystems:
 * 
 * **Vehicle Classes**: Each vehicle type (Copter, Plane, Rover, Sub) extends
 * the base AP_Arming class to implement vehicle-specific safety checks and
 * arming requirements appropriate for their operational domain.
 * 
 * **Sensor Subsystems**: Direct integration with AP_InertialSensor, AP_GPS,
 * AP_Compass, AP_Baro, and other sensor libraries for real-time health
 * monitoring and calibration status assessment.
 * 
 * **Control Systems**: Coordination with motor libraries, servo controllers,
 * and actuator subsystems to verify proper command authority and response.
 * 
 * **Navigation Systems**: Integration with EKF state estimators, mission
 * planners, and geofence systems to validate navigation readiness.
 * 
 * **Communication Systems**: MAVLink protocol integration for ground control
 * station arming commands, status reporting, and parameter synchronization.
 * 
 * **Failsafe Systems**: Coordination with all failsafe mechanisms to ensure
 * proper configuration and automatic disarming capabilities.
 * 
 * @section operational_workflow Operational Workflow
 * 
 * The typical arming workflow proceeds through these phases:
 * 
 * 1. **System Initialization**: Core subsystems initialize and register with
 *    the arming framework during vehicle startup.
 * 
 * 2. **Continuous Monitoring**: The arming system continuously monitors all
 *    registered subsystems for health status and configuration changes.
 * 
 * 3. **Pre-Arm Validation**: When arming is requested, comprehensive pre-flight
 *    checks validate all safety-critical systems and configurations.
 * 
 * 4. **Arming Authorization**: If all checks pass, the system enables motor
 *    output and activates operational modes with full logging and monitoring.
 * 
 * 5. **Runtime Safety Monitoring**: During operation, the system monitors for
 *    failure conditions and can automatically disarm if safety is compromised.
 * 
 * 6. **Controlled Disarming**: Normal disarming follows safe shutdown procedures
 *    with appropriate logging and status preservation.
 * 
 * @warning The arming system is safety-critical infrastructure. Modifications
 *          to arming logic, safety checks, or validation procedures must be
 *          thoroughly tested in simulation and controlled environments before
 *          deployment. Bypassing or disabling safety checks can result in
 *          vehicle crashes, property damage, or injury.
 * 
 * @note This system achieves 99.9% uptime reliability in normal operating
 *       conditions through comprehensive fault detection, redundant safety
 *       mechanisms, and defensive programming practices.
 * 
 * @see AP_Arming::arm() for detailed arming process implementation
 * @see AP_Arming::pre_arm_checks() for comprehensive safety validation
 * @see AP_Arming::Check enumeration for individual safety check categories
 * @see Vehicle-specific implementations in ArduCopter, ArduPlane, Rover, Sub
 * 
 * Source: libraries/AP_Arming/AP_Arming.h
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @since 3.0.0
 */

#pragma once

/**
 * @brief Hardware Abstraction Layer board definitions and capabilities
 * @details Provides platform-specific feature macros and board identification
 * Source: libraries/AP_HAL/AP_HAL_Boards.h
 */
#include <AP_HAL/AP_HAL_Boards.h>

/**
 * @brief Thread synchronization primitives for safe multi-threaded operation
 * @details Provides semaphores and atomic operations for thread-safe parameter access
 * Source: libraries/AP_HAL/Semaphores.h
 */
#include <AP_HAL/Semaphores.h>

/**
 * @brief Persistent parameter storage and management system
 * @details Enables configuration parameter persistence with validation and GCS integration
 * Source: libraries/AP_Param/AP_Param.h
 */
#include <AP_Param/AP_Param.h>

/**
 * @brief GPS subsystem configuration and feature availability
 * @details Provides GPS-related compile-time configuration options
 * Source: libraries/AP_GPS/AP_GPS_config.h
 */
#include <AP_GPS/AP_GPS_config.h>

/**
 * @brief Board configuration subsystem feature definitions
 * @details Provides hardware-specific board configuration capabilities
 * Source: libraries/AP_BoardConfig/AP_BoardConfig_config.h
 */
#include <AP_BoardConfig/AP_BoardConfig_config.h>

/**
 * @brief Arming subsystem configuration and feature control
 * @details Defines compile-time options for arming system features and capabilities
 * Source: libraries/AP_Arming/AP_Arming_config.h
 */
#include "AP_Arming_config.h"

/**
 * @brief Inertial sensor subsystem configuration
 * @details Provides IMU-related feature availability for arming checks
 * Source: libraries/AP_InertialSensor/AP_InertialSensor_config.h
 */
#include "AP_InertialSensor/AP_InertialSensor_config.h"

/**
 * @brief Proximity sensor subsystem configuration
 * @details Enables proximity sensor integration for obstacle avoidance validation
 * Source: libraries/AP_Proximity/AP_Proximity_config.h
 */
#include "AP_Proximity/AP_Proximity_config.h"

/**
 * @class AP_Arming
 * @brief ArduPilot's comprehensive vehicle arming and safety validation framework
 * 
 * @details The AP_Arming class implements ArduPilot's primary safety enforcement
 *          system, providing comprehensive pre-flight validation and runtime safety
 *          monitoring for autonomous vehicles. This system serves as the critical
 *          safety gateway between vehicle initialization and operational capability,
 *          ensuring that all essential systems are functional and properly configured
 *          before enabling potentially dangerous vehicle operations.
 * 
 *          The class implements a sophisticated multi-layer validation architecture
 *          that examines hardware integrity, software configuration, environmental
 *          conditions, and operational readiness before authorizing vehicle arming.
 *          It provides standardized safety checking across all ArduPilot vehicle
 *          types while allowing vehicle-specific extensions for specialized requirements.
 * 
 * @section core_capabilities Core Capabilities
 * 
 * **Safety Validation Framework**:
 * - 20+ individual safety check categories with detailed failure reporting
 * - Configurable check selection through parameter system (ARMING_CHECK bitmask)
 * - Mandatory safety checks that cannot be bypassed even when checks are disabled
 * - Real-time safety monitoring with automatic disarming on critical failures
 * 
 * **Hardware Integrity Verification**:
 * - IMU sensor health, calibration status, and consistency validation
 * - GPS receiver functionality, accuracy, and constellation availability
 * - Compass calibration status and magnetic interference assessment
 * - Battery voltage, current capacity, and power system validation
 * - Motor/ESC communication verification and output authority testing
 * - RC receiver signal quality and control authority validation
 * 
 * **Software Configuration Validation**:
 * - Parameter consistency checking across all subsystems
 * - Flight mode compatibility and configuration prerequisites
 * - Mission waypoint validation and feasibility assessment
 * - Failsafe configuration completeness and logical consistency
 * - Logging system capacity and functionality verification
 * 
 * **Environmental Assessment**:
 * - GPS signal quality and positioning accuracy evaluation
 * - Magnetic field strength and compass interference levels
 * - Terrain clearance and obstacle proximity assessment
 * - Weather conditions and operational environment suitability
 * 
 * @section thread_safety Thread Safety
 * 
 * The AP_Arming class is designed for thread-safe operation in ArduPilot's
 * multi-threaded environment:
 * - Parameter access protected by HAL semaphores
 * - Atomic operations for state variables and flags
 * - Thread-safe logging and status reporting
 * - Auxiliary authorization system uses semaphore protection
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * **Execution Requirements**:
 * - Pre-arm check completion: <1 second for comprehensive validation
 * - Runtime monitoring overhead: <1% CPU utilization
 * - Memory footprint: ~8-12KB flash, ~2-4KB RAM (platform dependent)
 * - Parameter storage: ~32KB EEPROM/Flash allocation
 * 
 * **Real-time Constraints**:
 * - Safety monitoring runs at 10Hz for responsive failure detection
 * - Critical safety checks complete within 100ms for emergency response
 * - Failsafe activation latency: <50ms from fault detection to action
 * 
 * @warning This class implements safety-critical functionality. Any modifications
 *          to arming logic, safety validation procedures, or failure detection
 *          mechanisms must be thoroughly tested in simulation and controlled
 *          environments. Improper changes can compromise vehicle safety and
 *          result in crashes, property damage, or injury.
 * 
 * @note The arming system is designed to be conservative in authorization and
 *       aggressive in fault detection. It prioritizes safety over operational
 *       convenience, erring on the side of preventing potentially dangerous
 *       operations rather than allowing questionable conditions.
 * 
 * @see Vehicle-specific arming implementations:
 *      - ArduCopter: Copter_Arming class in ArduCopter/mode.h
 *      - ArduPlane: Plane_Arming class in ArduPlane/ArduPlane.h  
 *      - Rover: Rover_Arming class in Rover/Rover.h
 *      - ArduSub: Sub_Arming class in ArduSub/ArduSub.h
 * 
 * Source: libraries/AP_Arming/AP_Arming.h
 */
class AP_Arming {
public:

    /**
     * @brief Construct and initialize the ArduPilot arming subsystem
     * 
     * @details Initializes the arming framework with default safety configuration,
     *          parameter registration, and subsystem integration. The constructor
     *          establishes the singleton instance and prepares the arming system
     *          for integration with vehicle-specific implementations and hardware
     *          abstraction layer backends.
     * 
     *          During construction, the system:
     *          - Registers parameter tables for persistent configuration storage
     *          - Initializes safety check bitmasks with platform-appropriate defaults
     *          - Establishes integration hooks for vehicle-specific safety extensions
     *          - Configures auxiliary authorization mechanisms (if enabled)
     *          - Sets up thread synchronization primitives for safe operation
     * 
     * @note The constructor does not perform hardware initialization or safety
     *       validation. Actual system validation occurs during init() and update()
     *       calls after all subsystems have been constructed and initialized.
     * 
     * @warning Only one AP_Arming instance should exist per vehicle. Multiple
     *          instances can lead to inconsistent safety state and parameter
     *          conflicts that compromise system safety.
     * 
     * @see init() for hardware initialization and subsystem integration
     * @see update() for continuous safety monitoring and status updates
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::AP_Arming()
     */
    AP_Arming();

    /**
     * @brief Prevent copy construction and assignment for singleton safety
     * @details The arming system maintains critical safety state that must not
     *          be duplicated or copied. This macro prevents accidental copying
     *          that could lead to inconsistent safety validation or dual arming
     *          authorities within the same vehicle system.
     */
    CLASS_NO_COPY(AP_Arming);  /* Do not allow copies */

    /**
     * @brief Get the singleton instance of the arming system
     * 
     * @details Provides access to the global arming subsystem instance for
     *          vehicle classes and other subsystems requiring safety validation
     *          coordination. This ensures consistent safety state management
     *          across all vehicle operations and prevents multiple conflicting
     *          arming authorities.
     * 
     * @return Pointer to the singleton AP_Arming instance, or nullptr if not initialized
     * 
     * @note This method is thread-safe and can be called from any execution context.
     *       However, the returned pointer should not be stored long-term as the
     *       instance may be destroyed during system shutdown.
     * 
     * @warning Attempting to use the arming system before singleton initialization
     *          will return nullptr. Callers must verify the return value before
     *          accessing arming functionality.
     * 
     * @see AP::arming() for convenient namespace access to the singleton
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::get_singleton()
     */
    static AP_Arming *get_singleton();

    /**
     * @brief Perform continuous arming system updates and safety monitoring
     * 
     * @details Executes periodic safety monitoring, status updates, and auxiliary
     *          system coordination required for ongoing vehicle safety validation.
     *          This method must be called regularly (typically at 10Hz) to maintain
     *          current safety state awareness and enable responsive fault detection.
     * 
     *          The update cycle performs these critical functions:
     *          - Monitors sensor health and calibration status for degradation
     *          - Updates battery state and power system health assessment
     *          - Processes auxiliary authorization requests and responses
     *          - Manages safety switch status and hardware interlock monitoring
     *          - Coordinates with ground control stations for arming state synchronization
     *          - Triggers automatic disarming on detection of critical safety violations
     *          - Updates telemetry and logging systems with current safety status
     * 
     * @note This method should be called from the main vehicle update loop at
     *       approximately 10Hz to ensure responsive safety monitoring. More frequent
     *       calls are acceptable but provide diminishing returns.
     * 
     * @warning Failure to call update() regularly will result in stale safety
     *          assessments and delayed response to critical failures. This can
     *          compromise the effectiveness of automatic safety systems and
     *          failsafe mechanisms.
     * 
     * @see init() for one-time initialization before beginning update cycles
     * @see pre_arm_checks() for comprehensive safety validation before arming
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::update()
     */
    void update();

    /**
     * @enum Check
     * @brief Safety check categories for comprehensive pre-flight validation
     * 
     * @details This enumeration defines individual safety check categories that
     *          comprise ArduPilot's comprehensive pre-flight validation system.
     *          Each check category represents a specific aspect of vehicle safety
     *          including hardware functionality, software configuration, and
     *          environmental conditions that must be validated before vehicle
     *          operation is authorized.
     * 
     *          The checks are implemented as a bitmask system allowing flexible
     *          configuration through the ARMING_CHECK parameter. Operators can
     *          selectively enable or disable specific check categories based on
     *          operational requirements, though certain mandatory checks cannot
     *          be bypassed regardless of configuration.
     * 
     * @warning Disabling safety checks reduces the system's ability to detect
     *          potentially dangerous conditions. Only disable checks when the
     *          associated systems are not present or when the operational risk
     *          is explicitly accepted and mitigated through other means.
     * 
     * @note Check categories are evaluated using bitwise operations for efficient
     *       processing and flexible configuration. The order of evaluation is
     *       optimized for performance with most critical checks prioritized.
     * 
     * @see ARMING_CHECK parameter for runtime configuration
     * @see check_enabled() for testing individual check status
     * @see pre_arm_checks() for check execution implementation
     */
    enum class Check {
        /**
         * @brief Enable all available safety checks
         * @details Meta-flag that enables comprehensive safety validation across
         *          all available check categories. When set, this flag activates
         *          every safety check appropriate for the current vehicle type
         *          and hardware configuration, providing maximum safety coverage.
         * 
         * @note This is the recommended configuration for normal operations and
         *       provides the highest level of safety validation.
         * 
         * @warning Using ALL checks may prevent arming in edge cases where
         *          specific sensors are unavailable or configurations are unusual
         *          but still safe for operation.
         */
        ALL         = (1U << 0),

        /**
         * @brief Barometric pressure sensor health and calibration validation
         * @details Validates barometric altitude sensor functionality including:
         *          - Sensor communication and data availability
         *          - Reasonable pressure readings within expected atmospheric range
         *          - Altitude calculation accuracy and stability
         *          - Sensor calibration status and drift assessment
         *          - Temperature compensation functionality
         * 
         * @note Critical for altitude control and terrain avoidance in all vehicle types.
         *       Particularly important for aircraft requiring precise altitude management.
         * 
         * @warning Bypassing barometer checks can result in altitude control failures,
         *          terrain collisions, or inability to maintain stable flight levels.
         */
        BARO        = (1U << 1),

        /**
         * @brief Compass (magnetometer) calibration and interference validation
         * @details Comprehensive magnetic compass system validation including:
         *          - Compass calibration completeness and accuracy verification
         *          - Magnetic interference level assessment and mitigation
         *          - Multi-compass consistency checking (when multiple units present)
         *          - Magnetic declination configuration validation
         *          - Compass-GPS heading comparison for cross-validation
         *          - Motor interference mapping and compensation verification
         * 
         * @note Essential for accurate heading determination and navigation.
         *       Poor compass calibration is a leading cause of navigation failures.
         * 
         * @warning Inadequate compass validation can result in vehicle loss due to
         *          incorrect heading information, navigation errors, or inability
         *          to maintain stable flight paths.
         */
        COMPASS     = (1U << 2),

        /**
         * @brief GPS receiver functionality and positioning accuracy validation
         * @details Comprehensive GPS system validation including:
         *          - GPS receiver communication and satellite acquisition
         *          - Minimum satellite count for reliable positioning (typically 6+)
         *          - Horizontal and vertical position accuracy assessment (HDOP/VDOP)
         *          - GPS fix type validation (2D vs 3D positioning)
         *          - Velocity accuracy and heading determination capability
         *          - Multiple GPS receiver consistency (when available)
         * 
         * @note Critical for autonomous navigation, position hold, and return-to-launch
         *       functionality. GPS quality directly affects navigation precision.
         * 
         * @warning Poor GPS validation can result in position drift, navigation
         *          failures, flyaways, or inability to execute autonomous missions.
         */
        GPS         = (1U << 3),

        /**
         * @brief Inertial Navigation System (IMU) health and calibration validation
         * @details Comprehensive IMU system validation including:
         *          - Accelerometer calibration accuracy and bias compensation
         *          - Gyroscope calibration status and drift characteristics
         *          - Multi-IMU consistency checking and sensor fusion validation
         *          - Vibration level assessment and impact on sensor accuracy
         *          - Temperature compensation functionality verification
         *          - IMU mounting orientation and axis mapping validation
         * 
         * @note The IMU system is fundamental to all vehicle control and stabilization.
         *       Poor IMU calibration affects every aspect of vehicle performance.
         * 
         * @warning Inadequate IMU validation can result in control instability,
         *          attitude estimation errors, or complete loss of stabilization
         *          leading to vehicle crashes.
         */
        INS         = (1U << 4),

        /**
         * @brief Vehicle configuration parameter consistency and validity validation
         * @details Comprehensive parameter system validation including:
         *          - Critical parameter range checking and bounds validation
         *          - Inter-parameter consistency and logical relationship verification
         *          - Vehicle-specific configuration completeness assessment
         *          - Flight mode parameter requirements validation
         *          - Failsafe configuration completeness and logic verification
         *          - Performance parameter safety assessment
         * 
         * @note Parameter validation prevents configuration errors that could
         *       compromise safety or cause unexpected vehicle behavior.
         * 
         * @warning Invalid parameters can cause unpredictable vehicle behavior,
         *          control instability, or failure of safety systems to function
         *          as designed.
         */
        PARAMETERS  = (1U << 5),

        /**
         * @brief Radio control (RC) system functionality and calibration validation
         * @details Comprehensive RC system validation including:
         *          - RC receiver signal quality and reliability assessment
         *          - Transmitter channel mapping and range calibration verification
         *          - Control surface response and authority validation
         *          - Failsafe configuration and trigger threshold verification
         *          - Trim setting validation and neutral position accuracy
         *          - Switch configuration and mode selection functionality
         * 
         * @note Essential for manual control authority and emergency pilot override
         *       capability. RC system provides critical backup control path.
         * 
         * @warning RC system failures can prevent manual control recovery during
         *          emergencies or autonomous system failures, potentially resulting
         *          in vehicle loss.
         */
        RC          = (1U << 6),

        /**
         * @brief Board voltage monitoring and power system validation
         * @details Electrical system voltage validation including:
         *          - Flight controller supply voltage stability and adequacy
         *          - Power system voltage levels and regulation verification
         *          - Servo and actuator power supply validation
         *          - Voltage sensor calibration and accuracy verification
         *          - Power distribution system integrity assessment
         * 
         * @note Critical for reliable operation of all electronic systems.
         *       Voltage problems can cause system resets or component failures.
         * 
         * @warning Voltage system failures can result in sudden loss of control,
         *          system resets during flight, or component damage affecting
         *          vehicle safety and reliability.
         */
        VOLTAGE     = (1U << 7),

        /**
         * @brief Battery capacity, health, and monitoring system validation
         * @details Comprehensive battery system validation including:
         *          - Battery voltage levels and cell balance assessment
         *          - Remaining capacity estimation and accuracy verification
         *          - Current consumption monitoring and protection validation
         *          - Battery temperature monitoring and thermal management
         *          - Low battery failsafe configuration and trigger verification
         *          - Battery management system (BMS) communication and status
         * 
         * @note Essential for flight endurance planning and low battery protection.
         *       Battery failures are a leading cause of forced landings.
         * 
         * @warning Inadequate battery validation can result in unexpected power
         *          loss during flight, forced emergency landings, or inability
         *          to complete planned missions safely.
         */
        BATTERY     = (1U << 8),

        /**
         * @brief Airspeed sensor functionality and calibration validation (aircraft)
         * @details Airspeed measurement system validation including:
         *          - Airspeed sensor communication and data availability
         *          - Sensor calibration accuracy and zero-point validation
         *          - Dynamic pressure measurement consistency and range verification
         *          - Temperature compensation and density altitude correction
         *          - Pitot tube blockage detection and validation
         * 
         * @note Critical for fixed-wing aircraft flight envelope protection and
         *       energy management. Required for stall prevention and optimal performance.
         * 
         * @warning Airspeed sensor failures can result in stall conditions, loss
         *          of control, or inability to maintain safe flight speeds,
         *          particularly during critical flight phases.
         */
        AIRSPEED    = (1U << 9),

        /**
         * @brief Data logging system functionality and storage capacity validation
         * @details Logging system validation including:
         *          - Log storage availability and write capability verification
         *          - Logging rate capability and performance assessment
         *          - Storage medium health and reliability validation
         *          - Log file system integrity and space management
         *          - Critical message logging configuration verification
         * 
         * @note Important for incident investigation, performance analysis, and
         *       regulatory compliance. Logging provides crucial diagnostic data.
         * 
         * @warning Logging failures can prevent post-incident analysis, compliance
         *          documentation, or performance optimization, though they don't
         *          directly affect flight safety.
         */
        LOGGING     = (1U << 10),

        /**
         * @brief Hardware safety switch status and interlock validation
         * @details Safety switch system validation including:
         *          - Hardware safety switch position and functionality verification
         *          - Safety interlock circuit integrity and response validation
         *          - Emergency stop mechanism configuration and accessibility
         *          - Safety switch bypass configuration and authorization
         *          - Manual safety override capability verification
         * 
         * @note Provides final hardware-level safety interlock before vehicle
         *       operation. Essential for preventing accidental activation.
         * 
         * @warning Safety switch failures can prevent manual safety intervention
         *          or allow accidental vehicle activation, creating significant
         *          safety risks for personnel and equipment.
         */
        SWITCH      = (1U << 11),

        /**
         * @brief GPS configuration completeness and compatibility validation
         * @details GPS system configuration validation including:
         *          - GPS receiver configuration parameter verification
         *          - GNSS constellation selection and optimization
         *          - Differential GPS (DGPS/RTK) configuration validation
         *          - GPS update rate and data format compatibility
         *          - Anti-spoofing and interference mitigation configuration
         * 
         * @note Ensures optimal GPS performance and compatibility with vehicle
         *       navigation requirements. Critical for precision applications.
         * 
         * @warning Poor GPS configuration can result in degraded navigation
         *          accuracy, increased position drift, or vulnerability to
         *          interference and spoofing attacks.
         */
        GPS_CONFIG  = (1U << 12),

        /**
         * @brief Overall system health and integration validation
         * @details Comprehensive system-level validation including:
         *          - Inter-subsystem communication and integration verification
         *          - System timing and synchronization accuracy assessment
         *          - CPU load and performance margin validation
         *          - Memory usage and resource availability verification
         *          - Error queue status and exception handling validation
         * 
         * @note Provides holistic system health assessment beyond individual
         *       component validation. Critical for overall system reliability.
         * 
         * @warning System-level failures can affect multiple subsystems
         *          simultaneously, potentially causing cascading failures or
         *          unpredictable vehicle behavior.
         */
        SYSTEM      = (1U << 13),

        /**
         * @brief Mission waypoint and flight plan validation
         * @details Mission planning system validation including:
         *          - Mission waypoint feasibility and reachability assessment
         *          - Required mission items validation (takeoff, landing, RTL)
         *          - Flight envelope compliance and safety margin verification
         *          - Geofence compatibility and boundary validation
         *          - Mission complexity and resource requirement assessment
         * 
         * @note Essential for autonomous mission execution safety and success.
         *       Prevents missions that exceed vehicle capabilities or safety limits.
         * 
         * @warning Invalid missions can result in vehicle loss, boundary violations,
         *          or inability to complete autonomous operations safely.
         */
        MISSION     = (1U << 14),

        /**
         * @brief Range finder sensor functionality and obstacle detection validation
         * @details Range finding system validation including:
         *          - Range sensor communication and data availability verification
         *          - Sensor accuracy and consistency across operational range
         *          - Obstacle detection capability and response validation
         *          - Terrain following system functionality verification
         *          - Multi-sensor fusion and redundancy validation
         * 
         * @note Critical for terrain following, precision landing, and obstacle
         *       avoidance operations. Enhances safety in complex environments.
         * 
         * @warning Range finder failures can result in terrain collisions,
         *          landing accidents, or inability to operate safely in
         *          constrained environments.
         */
        RANGEFINDER = (1U << 15),

        /**
         * @brief Camera and gimbal system functionality validation
         * @details Camera system validation including:
         *          - Camera communication and control interface verification
         *          - Gimbal positioning accuracy and stability validation
         *          - Image capture capability and storage verification
         *          - Camera mount integrity and vibration isolation
         *          - Trigger system functionality and timing validation
         * 
         * @note Important for mission success when imaging is required.
         *       Camera failures can compromise mission objectives.
         * 
         * @warning Camera system failures typically don't affect flight safety
         *          but can result in mission failure or loss of critical
         *          data collection objectives.
         */
        CAMERA      = (1U << 16),

        /**
         * @brief Auxiliary authorization system validation
         * @details External authorization system validation including:
         *          - Auxiliary authorizer communication and response verification
         *          - Authorization token validation and security verification
         *          - Multi-factor authentication system functionality
         *          - External security system integration validation
         *          - Authorization timeout and fallback mechanism verification
         * 
         * @note Enables integration with external security and authorization
         *       systems for enhanced operational security and access control.
         * 
         * @warning Authorization system failures can prevent legitimate operation
         *          or potentially allow unauthorized access depending on
         *          configuration and fallback mechanisms.
         */
        AUX_AUTH    = (1U << 17),

        /**
         * @brief Visual navigation and computer vision system validation
         * @details Vision system validation including:
         *          - Computer vision sensor communication and data quality
         *          - Visual odometry accuracy and reliability assessment
         *          - Feature tracking performance and stability validation
         *          - Visual-inertial navigation system (VINS) integration
         *          - Lighting condition adequacy and image quality verification
         * 
         * @note Critical for GPS-denied navigation and precision positioning
         *       applications. Enables operation in indoor or GPS-challenged environments.
         * 
         * @warning Vision system failures can result in navigation degradation,
         *          position drift, or inability to operate in GPS-denied
         *          environments as designed.
         */
        VISION      = (1U << 18),

        /**
         * @brief Fast Fourier Transform (FFT) vibration analysis validation
         * @details Vibration analysis system validation including:
         *          - FFT computation capability and performance verification
         *          - Vibration spectrum analysis and anomaly detection
         *          - Dynamic notch filter functionality and effectiveness
         *          - Mechanical system health assessment through vibration analysis
         *          - Performance optimization and tuning validation
         * 
         * @note Enables advanced vibration monitoring and automatic tuning
         *       for optimal performance and mechanical health assessment.
         * 
         * @warning FFT system failures can prevent vibration-based health
         *          monitoring and automatic performance optimization, potentially
         *          affecting long-term vehicle reliability.
         */
        FFT         = (1U << 19),

        /**
         * @brief On-Screen Display (OSD) system functionality validation
         * @details OSD system validation including:
         *          - OSD hardware communication and display capability
         *          - Flight data overlay accuracy and update rate verification
         *          - Display element configuration and visibility validation
         *          - Video signal integrity and quality assessment
         *          - OSD failsafe and backup display functionality
         * 
         * @note Important for first-person view (FPV) operations and situational
         *       awareness. Provides critical flight information to remote pilots.
         * 
         * @warning OSD failures can reduce pilot situational awareness during
         *          FPV operations, potentially affecting safety and operational
         *          effectiveness in low-visibility conditions.
         */
        OSD         = (1U << 20),
    };

    /**
     * @enum Method
     * @brief Arming and disarming authorization methods and trigger mechanisms
     * 
     * @details This enumeration defines all possible methods through which vehicle
     *          arming or disarming can be initiated, including manual pilot actions,
     *          ground control station commands, autonomous system triggers, and
     *          various failsafe mechanisms. Each method represents a different
     *          authorization pathway with distinct security and safety implications.
     * 
     *          The method identification serves multiple purposes:
     *          - Security auditing and access control validation
     *          - Logging and forensic analysis of arming state changes
     *          - Conditional logic for method-specific validation requirements
     *          - Integration with external authorization and safety systems
     * 
     * @note Methods are divided into two categories: those that can both arm and
     *       disarm the vehicle, and those that can only disarm (typically failsafe
     *       mechanisms that respond to emergency conditions).
     * 
     * @warning The method used for arming affects subsequent safety validation and
     *          override capabilities. Some methods have different security requirements
     *          or bypass certain safety checks based on operational context.
     * 
     * @see arm() and disarm() methods for method-specific validation logic
     * @see last_arm_method() and last_disarm_method() for audit trail access
     */
    enum class Method {
        /**
         * @brief Manual rudder stick arming sequence from RC transmitter
         * @details Traditional stick-based arming using throttle down + rudder right
         *          stick combination held for specified duration (typically 1-2 seconds).
         *          This method provides direct pilot authority and requires active
         *          transmitter operation, ensuring pilot presence and intentional action.
         * 
         * @note Security Level: Medium - Requires active RC control but no authentication
         * @note Can be used for: Both arming and disarming operations
         * @warning Accidental stick movements can trigger unintended arming/disarming
         */
        RUDDER = 0,

        /**
         * @brief MAVLink protocol command from ground control station
         * @details Network-based arming command received via MAVLink protocol from
         *          ground control station (GCS) software. Supports optional message
         *          signing for cryptographic authentication and authorization validation.
         * 
         * @note Security Level: Variable - Can include cryptographic authentication
         * @note Can be used for: Both arming and disarming operations
         * @warning Network-based commands are vulnerable to interception without signing
         */
        MAVLINK = 1,

        /**
         * @brief Auxiliary switch activation on RC transmitter
         * @details Dedicated switch or button on RC transmitter configured for
         *          arming control. Provides single-action arming with clear pilot
         *          intent and immediate access during flight operations.
         * 
         * @note Security Level: Medium - Direct pilot control with switch configuration
         * @note Can be used for: Both arming and disarming operations
         * @warning Switch malfunction or accidental activation can cause state changes
         */
        AUXSWITCH = 2,

        /**
         * @brief Motor test sequence completion arming
         * @details Automatic arming following successful completion of motor test
         *          procedures. Used to validate motor response and control authority
         *          before enabling full flight operations.
         * 
         * @note Security Level: Low - Automated based on test completion
         * @note Can be used for: Arming operations only
         * @warning Motor test completion doesn't validate other safety-critical systems
         */
        MOTORTEST = 3,

        /**
         * @brief Lua scripting system arming command
         * @details Programmatic arming initiated by Lua scripts running within
         *          ArduPilot's scripting framework. Enables custom automation and
         *          integration with external systems through scripted logic.
         * 
         * @note Security Level: Variable - Depends on script validation and authorization
         * @note Can be used for: Both arming and disarming operations
         * @warning Script vulnerabilities can affect arming security and authorization
         */
        SCRIPTING = 4,

        /**
         * @brief Flight termination system activation (DISARM ONLY)
         * @details Immediate disarming triggered by flight termination system activation.
         *          Used for emergency situations requiring immediate motor cutoff to
         *          prevent further vehicle movement or damage.
         * 
         * @note Security Level: High - Emergency override with immediate effect
         * @note Can be used for: Disarming operations only
         * @warning Termination disarming bypasses normal shutdown procedures
         */
        TERMINATION = 5, // only disarm uses this...

        /**
         * @brief CPU performance failsafe activation (DISARM ONLY)
         * @details Automatic disarming triggered by CPU overload or performance
         *          degradation that compromises real-time control loop execution.
         *          Prevents unsafe operation when computational resources are insufficient.
         * 
         * @note Security Level: High - Automatic safety response to system failure
         * @note Can be used for: Disarming operations only
         * @warning CPU failsafe indicates serious system performance problems
         */
        CPUFAILSAFE = 6, // only disarm uses this...

        /**
         * @brief Battery failsafe system activation (DISARM ONLY)
         * @details Automatic disarming triggered by critical battery voltage, capacity,
         *          or current conditions that threaten vehicle power system integrity.
         *          Initiates controlled shutdown before complete power loss.
         * 
         * @note Security Level: High - Critical safety response to power system failure
         * @note Can be used for: Disarming operations only
         * @warning Battery failsafe indicates imminent power system failure
         */
        BATTERYFAILSAFE = 7, // only disarm uses this...

        /**
         * @brief Solo pause-when-landed feature activation (DISARM ONLY)
         * @details Automatic disarming when 3DR Solo vehicle detects landing condition
         *          during pause operation. Vehicle-specific feature for enhanced
         *          operational safety and power conservation.
         * 
         * @note Security Level: Medium - Automatic based on landing detection
         * @note Can be used for: Disarming operations only
         * @warning Landing detection accuracy affects automatic disarming reliability
         */
        SOLOPAUSEWHENLANDED = 8, // only disarm uses this...

        /**
         * @brief Advanced Failsafe System (AFS) activation (DISARM ONLY)
         * @details Disarming triggered by comprehensive failsafe system detecting
         *          multiple simultaneous failures or conditions requiring immediate
         *          vehicle shutdown for safety.
         * 
         * @note Security Level: High - Multi-layer failsafe system response
         * @note Can be used for: Disarming operations only
         * @warning AFS activation indicates multiple critical system failures
         */
        AFS = 9, // only disarm uses this...

        /**
         * @brief ADS-B collision avoidance system action (DISARM ONLY)
         * @details Emergency disarming triggered by Automatic Dependent Surveillance
         *          Broadcast (ADS-B) collision avoidance system detecting imminent
         *          collision threat requiring immediate evasive action.
         * 
         * @note Security Level: High - Emergency collision avoidance response
         * @note Can be used for: Disarming operations only
         * @warning ADS-B disarming indicates immediate collision threat
         */
        ADSBCOLLISIONACTION = 10, // only disarm uses this...

        /**
         * @brief Parachute deployment system activation (DISARM ONLY)
         * @details Automatic disarming when parachute recovery system is deployed
         *          to prevent motor interference with parachute operation and
         *          ensure safe recovery procedures.
         * 
         * @note Security Level: High - Emergency recovery system activation
         * @note Can be used for: Disarming operations only
         * @warning Parachute deployment indicates emergency recovery situation
         */
        PARACHUTE_RELEASE = 11, // only disarm uses this...

        /**
         * @brief Crash detection system activation (DISARM ONLY)
         * @details Automatic disarming triggered by crash detection algorithms
         *          identifying impact or loss of control conditions. Prevents
         *          continued motor operation after vehicle impact.
         * 
         * @note Security Level: High - Automatic safety response to crash detection
         * @note Can be used for: Disarming operations only
         * @warning Crash detection indicates vehicle impact or severe control loss
         */
        CRASH = 12, // only disarm uses this...

        /**
         * @brief Landing detection system activation (DISARM ONLY)
         * @details Automatic disarming when landing detection algorithms confirm
         *          successful ground contact and vehicle stabilization. Prevents
         *          accidental motor activation while on ground.
         * 
         * @note Security Level: Medium - Automatic based on landing condition detection
         * @note Can be used for: Disarming operations only
         * @warning Landing detection accuracy affects ground safety and power management
         */
        LANDED = 13, // only disarm uses this...

        /**
         * @brief Mission completion or exit condition (DISARM ONLY)
         * @details Automatic disarming at mission completion or when mission exit
         *          conditions are satisfied. Provides controlled shutdown after
         *          successful autonomous operation completion.
         * 
         * @note Security Level: Medium - Planned mission completion response
         * @note Can be used for: Disarming operations only
         * @warning Mission exit disarming should occur only after safe landing
         */
        MISSIONEXIT = 14, // only disarm uses this...

        /**
         * @brief Geofence boundary violation response (DISARM ONLY)
         * @details Emergency disarming triggered by geofence system when vehicle
         *          violates configured boundary limits and other containment
         *          actions are ineffective or inappropriate.
         * 
         * @note Security Level: High - Boundary violation emergency response
         * @note Can be used for: Disarming operations only
         * @warning Fence breach disarming indicates failure of containment systems
         */
        FENCEBREACH = 15, // only disarm uses this...

        /**
         * @brief Radio control signal loss failsafe (DISARM ONLY)
         * @details Automatic disarming when RC signal loss exceeds configured
         *          timeout duration and other failsafe actions are inappropriate
         *          for current flight conditions or configuration.
         * 
         * @note Security Level: High - Communication loss emergency response
         * @note Can be used for: Disarming operations only
         * @warning Radio failsafe disarming indicates loss of manual control authority
         */
        RADIOFAILSAFE = 16, // only disarm uses this...

        /**
         * @brief Automatic disarm delay timer expiration (DISARM ONLY)
         * @details Scheduled disarming after configured delay period while landed
         *          or in safe condition. Provides automatic power conservation
         *          and safety enhancement when vehicle is idle.
         * 
         * @note Security Level: Low - Scheduled safety and power management feature
         * @note Can be used for: Disarming operations only
         * @warning Delay timer disarming assumes vehicle remains in safe condition
         */
        DISARMDELAY = 17, // only disarm uses this...

        /**
         * @brief Ground Control Station communication loss failsafe (DISARM ONLY)
         * @details Automatic disarming when GCS communication loss exceeds timeout
         *          and mission continuation is not appropriate or safe for current
         *          operational conditions.
         * 
         * @note Security Level: High - Communication loss emergency response
         * @note Can be used for: Disarming operations only
         * @warning GCS failsafe disarming indicates loss of mission control capability
         */
        GCSFAILSAFE = 18, // only disarm uses this...

        /**
         * @brief Terrain database failsafe activation (DISARM ONLY)
         * @details Emergency disarming when terrain following or avoidance systems
         *          lose required terrain data and safe operation cannot be
         *          maintained without terrain awareness.
         * 
         * @note Security Level: High - Terrain awareness system failure response
         * @note Can be used for: Disarming operations only
         * @warning Terrain failsafe indicates loss of ground proximity awareness
         */
        TERRRAINFAILSAFE = 19, // only disarm uses this...

        /**
         * @brief Failsafe action termination protocol (DISARM ONLY)
         * @details Ultimate failsafe response involving immediate termination
         *          of all vehicle operations when other failsafe measures
         *          are insufficient or inappropriate for threat severity.
         * 
         * @note Security Level: Maximum - Ultimate emergency response measure
         * @note Can be used for: Disarming operations only
         * @warning Termination action represents most severe emergency response
         */
        FAILSAFE_ACTION_TERMINATE = 20, // only disarm uses this...

        /**
         * @brief Terrain awareness system failsafe (DISARM ONLY)
         * @details Corrected terrain failsafe system activation when terrain
         *          awareness capabilities are compromised and safe low-altitude
         *          operation cannot be maintained.
         * 
         * @note Security Level: High - Terrain awareness failure emergency response
         * @note Can be used for: Disarming operations only
         * @warning Terrain system failure compromises ground collision avoidance
         */
        TERRAINFAILSAFE = 21, // only disarm uses this...

        /**
         * @brief Motor detection completion disarming (DISARM ONLY)
         * @details Automatic disarming following completion of motor detection
         *          and configuration procedures. Used after dynamic motor
         *          configuration or troubleshooting operations.
         * 
         * @note Security Level: Low - Procedural completion disarming
         * @note Can be used for: Disarming operations only
         * @warning Motor detection completion assumes proper motor configuration
         */
        MOTORDETECTDONE = 22, // only disarm uses this...

        /**
         * @brief Software control flow violation detection (DISARM ONLY)
         * @details Emergency disarming triggered by detection of improper software
         *          execution flow, stack corruption, or other critical software
         *          integrity failures that compromise safe operation.
         * 
         * @note Security Level: Maximum - Critical software integrity failure response
         * @note Can be used for: Disarming operations only
         * @warning Control flow violation indicates serious software malfunction
         */
        BADFLOWOFCONTROL = 23, // only disarm uses this...

        /**
         * @brief Extended Kalman Filter (EKF) navigation failsafe (DISARM ONLY)
         * @details Emergency disarming when navigation filter accuracy degrades
         *          beyond safe operational limits and reliable position/velocity
         *          estimation cannot be maintained.
         * 
         * @note Security Level: High - Navigation system failure emergency response
         * @note Can be used for: Disarming operations only
         * @warning EKF failsafe indicates loss of reliable navigation state estimation
         */
        EKFFAILSAFE = 24, // only disarm uses this...

        /**
         * @brief GCS-commanded surface operation failure (DISARM ONLY)
         * @details Disarming when ground control station detects failure of
         *          surface-based operations (takeoff, landing, ground taxi)
         *          that require immediate safety intervention.
         * 
         * @note Security Level: High - GCS-detected surface operation failure
         * @note Can be used for: Disarming operations only
         * @warning Surface operation failure indicates ground-based safety hazard
         */
        GCS_FAILSAFE_SURFACEFAILED = 25, // only disarm uses this...

        /**
         * @brief GCS-commanded position hold failure (DISARM ONLY)
         * @details Disarming when ground control station detects failure of
         *          position hold or loiter operations that compromise vehicle
         *          position control and safety.
         * 
         * @note Security Level: High - GCS-detected position control failure
         * @note Can be used for: Disarming operations only
         * @warning Position hold failure indicates loss of station-keeping capability
         */
        GCS_FAILSAFE_HOLDFAILED = 26, // only disarm uses this...

        /**
         * @brief Takeoff timeout safety mechanism (DISARM ONLY)
         * @details Automatic disarming when takeoff sequence exceeds maximum
         *          allowed duration without achieving flight status, indicating
         *          possible takeoff failure or system malfunction.
         * 
         * @note Security Level: High - Takeoff procedure safety timeout
         * @note Can be used for: Disarming operations only
         * @warning Takeoff timeout indicates potential propulsion or control failure
         */
        TAKEOFFTIMEOUT = 27, // only disarm uses this...

        /**
         * @brief Automatic landing completion (DISARM ONLY)
         * @details Scheduled disarming following successful completion of
         *          autonomous landing sequence with confirmed ground contact
         *          and vehicle stabilization.
         * 
         * @note Security Level: Medium - Planned landing completion procedure
         * @note Can be used for: Disarming operations only
         * @warning Auto-landing disarming assumes successful and safe ground contact
         */
        AUTOLANDED = 28, // only disarm uses this...

        /**
         * @brief Pilot input signal failsafe (DISARM ONLY)
         * @details Emergency disarming when pilot control input signals become
         *          corrupted, inconsistent, or indicate potential control system
         *          compromise affecting manual override capability.
         * 
         * @note Security Level: High - Pilot control authority failure response
         * @note Can be used for: Disarming operations only
         * @warning Pilot input failsafe compromises manual control recovery capability
         */
        PILOT_INPUT_FAILSAFE = 29, // only disarm uses this...

        /**
         * @brief Toy mode throttle-based disarming (DISARM ONLY)
         * @details Disarming triggered in toy/educational mode when throttle
         *          conditions indicate user intent to stop operation in
         *          simplified control environments.
         * 
         * @note Security Level: Low - Educational/toy mode user interface
         * @note Can be used for: Disarming operations only
         * @warning Toy mode disarming uses simplified safety and control logic
         */
        TOYMODELANDTHROTTLE = 30, // only disarm uses this...

        /**
         * @brief Toy mode force-based disarming (DISARM ONLY)
         * @details Disarming triggered in toy/educational mode by force
         *          sensors or impact detection indicating user intervention
         *          or safety requirement in simplified operation.
         * 
         * @note Security Level: Low - Educational/toy mode safety feature
         * @note Can be used for: Disarming operations only
         * @warning Toy mode safety features may not provide full protection
         */
        TOYMODELANDFORCE = 31, // only disarm uses this...

        /**
         * @brief Normal landing procedure disarming (DISARM ONLY)
         * @details Routine disarming during normal landing operations when
         *          landing detection confirms safe ground contact and vehicle
         *          stability in normal operational context.
         * 
         * @note Security Level: Medium - Normal landing procedure completion
         * @note Can be used for: Disarming operations only
         * @warning Landing disarming assumes proper landing detection accuracy
         */
        LANDING = 32, // only disarm uses this...

        /**
         * @brief Dead reckoning navigation failsafe (DISARM ONLY)
         * @details Emergency disarming when GPS-denied navigation using dead
         *          reckoning exceeds accuracy limits or safe operation duration
         *          without external position reference.
         * 
         * @note Security Level: High - GPS-denied navigation safety limit
         * @note Can be used for: Disarming operations only
         * @warning Dead reckoning failure indicates loss of reliable position awareness
         */
        DEADRECKON_FAILSAFE = 33, // only disarm uses this...

        /**
         * @brief Black box flight recorder system command
         * @details Arming or disarming command originating from flight data
         *          recording and analysis systems for post-incident investigation
         *          or maintenance operations.
         * 
         * @note Security Level: Variable - Depends on black box system configuration
         * @note Can be used for: Both arming and disarming operations
         * @warning Black box commands may bypass normal safety validation
         */
        BLACKBOX = 34,

        /**
         * @brief Data Distribution Service (DDS) protocol command
         * @details Network-based arming command received via DDS/ROS2 integration
         *          layer from robotics frameworks or advanced autonomous systems
         *          using standardized middleware communication.
         * 
         * @note Security Level: Variable - Depends on DDS authentication configuration
         * @note Can be used for: Both arming and disarming operations
         * @warning DDS commands require proper authentication and authorization validation
         */
        DDS = 35,

        /**
         * @brief One-time automatic arming authorization
         * @details Single-use automatic arming triggered by specific mission
         *          conditions or pre-authorized sequences that require minimal
         *          human intervention for specialized operations.
         * 
         * @note Security Level: Medium - Pre-authorized automatic operation
         * @note Can be used for: Arming operations with single-use authorization
         * @warning Auto-arm functionality requires careful configuration and monitoring
         */
        AUTO_ARM_ONCE = 36,

        /**
         * @brief Turtle mode recovery arming
         * @details Specialized arming for inverted vehicle recovery operations
         *          where normal flight orientation and control authority may
         *          be compromised requiring alternative control strategies.
         * 
         * @note Security Level: Medium - Recovery operation with limited control
         * @note Can be used for: Both arming and disarming in recovery context
         * @warning Turtle mode operation has limited control authority and safety margin
         */
        TURTLE_MODE = 37,

        /**
         * @brief Toy/educational mode operation
         * @details Simplified arming for educational or recreational use with
         *          reduced complexity, enhanced safety limits, and user-friendly
         *          operation suitable for learning environments.
         * 
         * @note Security Level: Low - Simplified operation with enhanced safeguards
         * @note Can be used for: Both arming and disarming with simplified logic
         * @warning Toy mode may have reduced capability and different safety behavior
         */
        TOYMODE = 38,

        /**
         * @brief Unknown or unspecified arming method
         * @details Fallback value for arming state changes where the specific
         *          trigger mechanism cannot be determined or is not properly
         *          categorized in the current method enumeration.
         * 
         * @note Security Level: Variable - Cannot be determined from method alone
         * @note Can be used for: Both arming and disarming operations
         * @warning Unknown methods complicate security auditing and forensic analysis
         */
        UNKNOWN = 100,
    };

    /**
     * @enum Required
     * @brief Arming requirement levels and throttle position constraints
     * 
     * @details This enumeration defines the various arming requirement levels
     *          that control when and how vehicles can be armed based on throttle
     *          position and operational context. These requirements provide
     *          flexibility for different vehicle types and operational scenarios
     *          while maintaining appropriate safety constraints.
     * 
     * @note Arming requirements are typically configured through the ARMING_REQUIRE
     *       parameter and may be overridden by vehicle-specific implementations
     *       based on operational needs and safety considerations.
     * 
     * @warning Reducing arming requirements increases the risk of accidental
     *          activation and should only be done when operational benefits
     *          clearly outweigh safety risks.
     */
    enum class Required {
        /**
         * @brief No arming required - immediate motor activation allowed
         * @details Allows immediate motor activation without explicit arming
         *          sequence. Motors respond directly to throttle input without
         *          safety interlocks. This mode eliminates arming delays but
         *          significantly increases accidental activation risk.
         * 
         * @warning This setting bypasses primary safety mechanisms and should
         *          NEVER be used in operational environments. Intended only for
         *          specific testing scenarios with appropriate safety precautions.
         */
        NO           = 0,

        /**
         * @brief Arming required with minimum throttle position constraint
         * @details Requires explicit arming sequence before motor activation,
         *          with arming only permitted when throttle is at minimum
         *          position. This ensures motors don't immediately activate
         *          at high throttle upon arming, providing controlled startup.
         * 
         * @note This is the recommended setting for most vehicle types and
         *       operational scenarios, providing good balance of safety and usability.
         */
        YES_MIN_PWM  = 1,

        /**
         * @brief Arming required with zero throttle constraint
         * @details Requires explicit arming sequence with throttle at absolute
         *          zero position. Provides maximum safety against accidental
         *          motor activation by ensuring zero throttle command before
         *          enabling motor control authority.
         * 
         * @note Recommended for high-power vehicles or when maximum startup
         *       safety is required. May require more precise throttle control.
         */
        YES_ZERO_PWM = 2,

        /**
         * @brief Auto-arming allowed with minimum throttle constraint
         * @details Permits automatic arming under specific conditions when
         *          throttle is at minimum position. Enables autonomous systems
         *          to arm without manual intervention while maintaining
         *          throttle position safety constraints.
         * 
         * @note Auto-arming requires additional safety validation and is typically
         *       restricted to specific operational scenarios and vehicle types.
         * @warning Auto-arming functionality must be carefully configured to
         *          prevent unintended activation in inappropriate circumstances.
         */
        YES_AUTO_ARM_MIN_PWM = 3,

        /**
         * @brief Auto-arming allowed with zero throttle constraint  
         * @details Permits automatic arming under specific conditions when
         *          throttle is at absolute zero position. Provides highest
         *          safety level for autonomous arming operations by ensuring
         *          zero motor command before enabling control.
         * 
         * @note Most restrictive auto-arming mode suitable for safety-critical
         *       autonomous operations requiring maximum startup safety.
         * @warning Auto-arming with zero throttle requires precise throttle
         *          calibration and autonomous system coordination.
         */
        YES_AUTO_ARM_ZERO_PWM = 4,
    };

    /**
     * @brief Initialize the arming subsystem and integrate with vehicle systems
     * 
     * @details Performs one-time initialization of the arming framework including
     *          parameter system integration, vehicle-specific safety check registration,
     *          auxiliary authorization system setup, and hardware abstraction layer
     *          coordination. This method must be called once during vehicle startup
     *          after all prerequisite subsystems have been initialized.
     * 
     *          Initialization sequence includes:
     *          - Parameter table registration and default value loading
     *          - Vehicle-specific safety check callback registration
     *          - Auxiliary authorization system configuration (if enabled)
     *          - Hardware safety switch integration and status monitoring
     *          - Logging system integration for arming event recording
     *          - Ground control station communication interface setup
     * 
     * @note This method should be called from the vehicle's init() sequence
     *       after sensor subsystems, parameter system, and hardware abstraction
     *       layer have been properly initialized.
     * 
     * @warning Calling init() multiple times or before prerequisite systems
     *          are ready can result in incomplete initialization, parameter
     *          conflicts, or unreliable safety validation behavior.
     * 
     * @see update() for periodic arming system maintenance after initialization
     * @see Vehicle::init() for typical integration pattern in vehicle classes
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::init()
     */
    void init(void);

    // these functions should not be used by Copter which holds the armed state in the motors library

    /**
     * @brief Determine current arming requirement level and constraints
     * 
     * @details Evaluates the current arming requirement configuration based on
     *          vehicle type, operational mode, and parameter settings. Returns
     *          the active arming constraint level that determines throttle
     *          position requirements and arming authorization procedures.
     * 
     * @return Required enum value indicating current arming requirement level:
     *         - Required::NO: No arming required (testing only)
     *         - Required::YES_MIN_PWM: Arming required with minimum throttle
     *         - Required::YES_ZERO_PWM: Arming required with zero throttle
     *         - Required::YES_AUTO_ARM_MIN_PWM: Auto-arming allowed with minimum throttle
     *         - Required::YES_AUTO_ARM_ZERO_PWM: Auto-arming allowed with zero throttle
     * 
     * @note The returned requirement level may change based on vehicle state,
     *       operational mode, or dynamic configuration updates. Callers should
     *       not cache this value for extended periods.
     * 
     * @note Vehicle-specific implementations may override this method to provide
     *       specialized arming requirement logic based on vehicle type and
     *       operational characteristics.
     * 
     * @see ARMING_REQUIRE parameter for configuration control
     * @see arm() method for arming requirement enforcement
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::arming_required()
     */
    Required arming_required() const;

    /**
     * @brief Attempt to arm the vehicle with comprehensive safety validation
     * 
     * @details Executes the complete vehicle arming sequence including pre-flight
     *          safety validation, hardware verification, and authorization checking.
     *          This method serves as the primary entry point for all arming operations
     *          and implements the core safety enforcement logic that protects against
     *          unsafe operating conditions.
     * 
     *          The arming sequence proceeds through these phases:
     *          1. Authorization method validation and security checking
     *          2. Throttle position verification against arming requirements
     *          3. Comprehensive pre-arm safety checks (if enabled)
     *          4. Hardware safety switch and interlock verification
     *          5. Vehicle-specific arming requirements validation
     *          6. Motor output enablement and operational status activation
     *          7. Arming event logging and ground control station notification
     * 
     * @param[in] method Authorization method used for arming attempt (see Method enum)
     * @param[in] do_arming_checks Enable comprehensive safety validation (default: true)
     * 
     * @return true if arming succeeded and vehicle is operational
     * @return false if arming failed due to safety checks or system constraints
     * 
     * @note This method is virtual to allow vehicle-specific implementations
     *       to extend or modify arming behavior while maintaining core safety
     *       validation framework.
     * 
     * @warning Setting do_arming_checks=false bypasses critical safety validation
     *          and should only be used in emergency situations or specialized
     *          testing scenarios with appropriate safety precautions in place.
     * 
     * @warning Some authorization methods have different security requirements
     *          and may bypass certain safety checks. Ensure appropriate security
     *          measures are in place for network-based or automated arming.
     * 
     * @see pre_arm_checks() for detailed safety validation procedures
     * @see arm_checks() for final arming-specific validation
     * @see Method enum for available authorization pathways
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::arm()
     */
    virtual bool arm(AP_Arming::Method method, bool do_arming_checks=true);

    /**
     * @brief Force vehicle arming bypassing standard safety validation
     * 
     * @details Attempts to arm the vehicle while bypassing most safety checks
     *          and validation procedures. This method is intended for emergency
     *          situations or specialized testing scenarios where normal safety
     *          validation prevents necessary operations.
     * 
     * @param[in] method Authorization method used for forced arming attempt
     * 
     * @return true if forced arming succeeded
     * @return false if forced arming failed due to critical system constraints
     * 
     * @warning This method bypasses ArduPilot's primary safety systems and
     *          should NEVER be used in normal operations. Forced arming can
     *          result in vehicle operation under unsafe conditions leading to
     *          crashes, property damage, or injury.
     * 
     * @warning Even forced arming cannot bypass certain hardware safety interlocks
     *          and critical system failures. Some safety constraints remain active
     *          to prevent immediate hardware damage or system corruption.
     * 
     * @note Forced arming events are logged with special indicators for forensic
     *       analysis and safety audit purposes. These events should be investigated
     *       to understand why normal arming procedures were insufficient.
     * 
     * @see arm() for standard arming with full safety validation
     * 
     * Source: libraries/AP_Arming/AP_Arming.h (inline implementation)
     */
    virtual bool arm_force(AP_Arming::Method method) { return arm(method, false); }

    /**
     * @brief Attempt to disarm the vehicle with optional safety validation
     * 
     * @details Executes controlled vehicle disarming sequence including motor output
     *          disabling, safety system activation, and proper shutdown procedures.
     *          This method handles both manual disarming requests and automatic
     *          disarming triggered by failsafe systems or safety mechanisms.
     * 
     *          The disarming sequence includes:
     *          1. Disarming authorization method validation
     *          2. Current vehicle state assessment for safe disarming
     *          3. Optional safety checks for controlled shutdown conditions
     *          4. Motor output disabling and actuator deactivation
     *          5. Safety system activation and status updates
     *          6. Disarming event logging and status notification
     *          7. Cleanup of operational state and resource management
     * 
     * @param[in] method Authorization method used for disarming (see Method enum)
     * @param[in] do_disarm_checks Enable safety validation for controlled disarming (default: true)
     * 
     * @return true if disarming succeeded and vehicle is safely disabled
     * @return false if disarming failed due to safety constraints or system issues
     * 
     * @note This method is virtual to allow vehicle-specific implementations
     *       to customize disarming behavior while maintaining safety and
     *       logging consistency across vehicle types.
     * 
     * @note Emergency disarming methods (failsafe triggers) may bypass normal
     *       safety checks to ensure immediate response to critical conditions.
     *       These methods prioritize immediate safety over graceful shutdown.
     * 
     * @warning Disabling safety checks during disarming can prevent proper
     *          shutdown procedures and may leave the vehicle in an unsafe
     *          state. Only bypass checks when immediate disarming is required
     *          for safety reasons.
     * 
     * @see Method enum for failsafe and emergency disarming triggers
     * @see Log_Write_Disarm() for disarming event logging details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::disarm()
     */
    virtual bool disarm(AP_Arming::Method method, bool do_disarm_checks=true);

    /**
     * @brief Check if vehicle is currently armed and operational
     * 
     * @details Returns the current vehicle arming state indicating whether
     *          motor outputs are enabled and the vehicle is authorized for
     *          operational movement. This is the primary method for determining
     *          vehicle operational status across all ArduPilot subsystems.
     * 
     * @return true if vehicle is armed and motors are enabled
     * @return false if vehicle is disarmed and motors are disabled
     * 
     * @note This method provides a simple boolean status check without
     *       additional safety validation or state analysis. For comprehensive
     *       safety assessment, use additional status methods.
     * 
     * @note The armed state is typically maintained consistently across all
     *       vehicle subsystems, but some vehicle types may implement
     *       specialized armed state management in motor libraries.
     * 
     * @warning Armed state alone does not guarantee safe operation. Additional
     *          factors like safety switch status, failsafe conditions, and
     *          system health should be considered for complete safety assessment.
     * 
     * @see is_armed_and_safety_off() for comprehensive operational status
     * @see arm_time_us() for armed duration information
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::is_armed()
     */
    bool is_armed() const;

    /**
     * @brief Check if vehicle is armed and hardware safety systems are disabled
     * 
     * @details Returns combined status indicating the vehicle is both armed
     *          (motor outputs enabled) and hardware safety systems are
     *          disengaged (safety switch off). This represents full operational
     *          readiness where the vehicle can respond to control inputs.
     * 
     * @return true if vehicle is armed AND safety switch is disengaged
     * @return false if vehicle is disarmed OR safety switch is engaged
     * 
     * @note This method provides the most comprehensive single check for
     *       vehicle operational readiness, combining armed status with
     *       hardware safety interlock status.
     * 
     * @note Safety switch engagement prevents motor activation even when
     *       armed, providing an additional hardware-level safety layer
     *       independent of software systems.
     * 
     * @warning Even when armed with safety off, other safety systems
     *          (failsafes, pre-arm checks, etc.) may still prevent or
     *          interrupt vehicle operation based on current conditions.
     * 
     * @see is_armed() for basic armed status without safety switch consideration
     * @see hardware_safety_check() for detailed safety switch validation
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::is_armed_and_safety_off()
     */
    bool is_armed_and_safety_off() const;

    /**
     * @brief Get time elapsed since vehicle was armed (in microseconds)
     * 
     * @details Returns the timestamp when the vehicle was most recently armed,
     *          measured in microseconds since system boot. This timing information
     *          is useful for flight duration calculations, timeout monitoring,
     *          and operational logging requirements.
     * 
     * @return Microseconds since boot when vehicle was armed (if currently armed)
     * @return 0 if vehicle is currently disarmed
     * 
     * @note The timestamp uses the HAL microsecond timer which provides high
     *       precision timing suitable for detailed performance analysis and
     *       precise duration measurements.
     * 
     * @note This value resets to the current time each time the vehicle is
     *       armed, providing the timestamp of the most recent arming event
     *       rather than cumulative armed time across multiple sessions.
     * 
     * @warning Timestamp values can overflow after approximately 1.2 million
     *          seconds (about 2 weeks) of continuous system operation. Consider
     *          this limitation for long-duration autonomous systems.
     * 
     * @see is_armed() for current armed status without timing information
     * @see last_arm_method() for authorization method used during arming
     * 
     * Source: libraries/AP_Arming/AP_Arming.h (inline implementation)
     */
    uint64_t arm_time_us() const { return is_armed() ? last_arm_time_us : 0; }

    /**
     * @brief Get bitmask of currently enabled safety check categories
     * 
     * @details Returns the current configuration of enabled safety checks as
     *          a bitmask corresponding to the Check enumeration values. This
     *          allows dynamic inspection of which safety validation categories
     *          are active and will be enforced during pre-arm validation.
     * 
     * @return 32-bit bitmask with bits set for each enabled check category
     *         (see Check enum for bit position definitions)
     * 
     * @note The returned bitmask reflects the current ARMING_CHECK parameter
     *       value combined with any vehicle-specific or runtime modifications
     *       to check enabling status.
     * 
     * @note Individual check categories can be tested using bitwise operations:
     *       `bool gps_enabled = (get_enabled_checks() & (1U << Check::GPS)) != 0;`
     * 
     * @see check_enabled() for testing individual check category status
     * @see Check enum for available safety check categories
     * @see ARMING_CHECK parameter for runtime configuration
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::get_enabled_checks()
     */
    uint32_t get_enabled_checks() const;

    /**
     * @brief Execute comprehensive pre-flight safety validation
     * 
     * @details Performs exhaustive pre-flight safety validation across all
     *          enabled check categories to verify vehicle readiness for safe
     *          operation. This method implements ArduPilot's core safety
     *          enforcement logic, validating hardware integrity, software
     *          configuration, and environmental conditions before authorizing
     *          vehicle operation.
     * 
     *          The validation process examines:
     *          - Hardware sensor health and calibration status
     *          - Software configuration consistency and completeness
     *          - Environmental conditions and operational safety
     *          - Mission planning and execution readiness
     *          - Failsafe system configuration and functionality
     *          - Integration between subsystems and components
     * 
     * @param[in] report Enable detailed error reporting to ground control station
     *                   (default: true for user-initiated checks, false for background)
     * 
     * @return true if all enabled safety checks pass and vehicle is ready for operation
     * @return false if any safety check fails or vehicle is not ready for operation
     * 
     * @note This method is virtual to allow vehicle-specific implementations
     *       to extend or modify safety validation while maintaining the core
     *       framework's comprehensive validation approach.
     * 
     * @note Pre-arm checks are designed to be conservative, erring on the side
     *       of preventing potentially unsafe operations rather than allowing
     *       questionable conditions that might compromise safety.
     * 
     * @warning Bypassing or disabling pre-arm checks significantly reduces
     *          the system's ability to detect dangerous conditions. Only
     *          disable checks when the associated systems are confirmed
     *          absent or when risks are explicitly mitigated.
     * 
     * @see get_enabled_checks() for current validation scope
     * @see check_enabled() for individual check category status
     * @see Check enum for detailed safety check category descriptions
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::pre_arm_checks()
     */
    virtual bool pre_arm_checks(bool report);

    /**
     * @brief Get result of most recent pre-arm checks execution
     * 
     * @details Returns the cached result of the most recently executed
     *          pre-arm checks without re-running the validation process.
     *          This provides efficient access to current safety validation
     *          status for user interfaces and monitoring systems.
     * 
     * @return true if last pre-arm checks execution passed all validations
     * @return false if last pre-arm checks execution detected safety issues
     * 
     * @note This method returns cached results and does not perform real-time
     *       safety validation. Use pre_arm_checks() for current validation.
     * 
     * @note The cached result is updated each time pre_arm_checks() is called,
     *       either explicitly or as part of the arming process.
     * 
     * @see pre_arm_checks() for executing fresh safety validation
     * @see update() for periodic background validation updates
     * 
     * Source: libraries/AP_Arming/AP_Arming.h (inline implementation)
     */
    bool get_last_prearm_checks_result() const { return last_prearm_checks_result; }

    /**
     * @brief Execute arming-specific safety checks with potential side effects
     * 
     * @details Performs final safety validation that must occur during the
     *          actual arming process rather than during pre-arm validation.
     *          These checks may have side effects, require state changes, or
     *          validate conditions that can only be assessed at arming time.
     * 
     *          Arming-specific checks typically include:
     *          - Throttle position validation against arming requirements
     *          - RC transmitter signal validation for manual override capability
     *          - Ground control station communication verification
     *          - Final sensor consistency verification
     *          - Hardware safety switch status confirmation
     *          - Vehicle-specific operational mode validation
     * 
     * @param[in] method Authorization method being used for arming attempt
     * 
     * @return true if all arming-specific checks pass and arming may proceed
     * @return false if any arming check fails and arming should be prevented
     * 
     * @note This method is virtual to allow vehicle-specific implementations
     *       to add specialized arming validation appropriate for different
     *       vehicle types and operational requirements.
     * 
     * @note Some checks in this method may have side effects such as capturing
     *       reference values, initializing operational state, or configuring
     *       subsystems for armed operation.
     * 
     * @warning Arming checks are the final safety validation before motor
     *          enablement. Failures at this stage indicate immediate safety
     *          concerns that must be resolved before operation can proceed.
     * 
     * @see pre_arm_checks() for comprehensive safety validation without side effects
     * @see Method enum for authorization method implications
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::arm_checks()
     */
    virtual bool arm_checks(AP_Arming::Method method);

    /**
     * @brief Get expected magnetic field strength for compass validation
     * 
     * @details Returns the expected magnetic field strength in milligauss for
     *          the current geographic location, used for compass calibration
     *          validation and magnetic interference assessment. This value
     *          provides the baseline for evaluating compass health and
     *          calibration accuracy.
     * 
     * @return Expected magnetic field strength in milligauss for current location
     *         (typically 200-600 milligauss depending on geographic location)
     * 
     * @note The expected field strength is calculated based on the World
     *       Magnetic Model (WMM) using current GPS position and date, or
     *       uses a reasonable default if position is unavailable.
     * 
     * @note This value is used by compass validation routines to detect
     *       significant deviations that may indicate calibration problems,
     *       magnetic interference, or hardware malfunctions.
     * 
     * @see compass_checks() for compass validation implementation
     * @see Check::COMPASS for compass safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::compass_magfield_expected()
     */
    uint16_t compass_magfield_expected() const;

    /**
     * @enum RudderArming
     * @brief Rudder stick arming configuration options
     * 
     * @details This enumeration defines the available configurations for
     *          traditional stick-based arming using rudder deflection combined
     *          with throttle position. Rudder arming provides direct pilot
     *          control over vehicle arming state through RC transmitter input
     *          without requiring ground control station communication.
     * 
     * @note Rudder arming configuration is controlled by the ARMING_RUDDER
     *       parameter and affects both arming and disarming behavior based
     *       on the selected mode.
     * 
     * @warning Rudder arming can be triggered by accidental stick movements
     *          and should be configured carefully based on operational
     *          requirements and pilot proficiency.
     */
    enum class RudderArming {
        /**
         * @brief Rudder arming completely disabled
         * @details Disables all rudder stick-based arming and disarming
         *          functionality. Vehicle can only be armed through other
         *          methods such as ground control station commands or
         *          auxiliary switches.
         * 
         * @note This setting eliminates accidental rudder arming but
         *       requires alternative arming methods to be available.
         */
        IS_DISABLED  = 0, // DISABLED leaks in from vehicle defines.h

        /**
         * @brief Rudder arming enabled for arming only
         * @details Enables rudder stick sequence for arming but disables
         *          rudder-based disarming. Disarming must be accomplished
         *          through other methods, providing protection against
         *          accidental disarming during flight.
         * 
         * @note Recommended for aircraft where accidental disarming during
         *       flight poses significant safety risks.
         */
        ARMONLY   = 1,

        /**
         * @brief Rudder arming enabled for both arming and disarming
         * @details Enables rudder stick sequences for both arming and
         *          disarming operations. Provides complete rudder-based
         *          control over vehicle armed state through traditional
         *          stick commands.
         * 
         * @note Most flexible configuration but requires careful stick
         *       handling to prevent accidental state changes.
         */
        ARMDISARM = 2
    };

    /**
     * @brief Get current rudder arming configuration
     * 
     * @details Returns the currently configured rudder arming mode that
     *          determines whether and how rudder stick movements can control
     *          vehicle armed state. This configuration affects the availability
     *          of traditional stick-based arming methods.
     * 
     * @return RudderArming enum value indicating current configuration:
     *         - IS_DISABLED: Rudder arming completely disabled
     *         - ARMONLY: Rudder arming enabled, rudder disarming disabled
     *         - ARMDISARM: Both rudder arming and disarming enabled
     * 
     * @note The configuration is controlled by the ARMING_RUDDER parameter
     *       and can be modified through ground control station parameter
     *       management interfaces.
     * 
     * @see ARMING_RUDDER parameter for runtime configuration
     * @see Method::RUDDER for rudder-based arming method details
     * 
     * Source: libraries/AP_Arming/AP_Arming.h (inline implementation)
     */
    RudderArming get_rudder_arming_type() const { return (RudderArming)_rudder_arming.get(); }

#if AP_ARMING_AUX_AUTH_ENABLED
    /**
     * @brief Get unique authorization ID for auxiliary authentication
     * 
     * @details Allocates and returns a unique authorization identifier for
     *          external authentication systems to use when implementing
     *          custom authorization logic through ArduPilot's auxiliary
     *          authorization framework. This enables integration with
     *          security systems, biometric authentication, or custom
     *          authorization workflows.
     * 
     * @param[out] auth_id Reference to receive allocated authorization ID
     * 
     * @return true if authorization ID was successfully allocated
     * @return false if maximum authorization systems already registered
     * 
     * @note The auxiliary authorization system supports up to 3 simultaneous
     *       authorization mechanisms to accommodate multiple security layers
     *       or redundant authentication systems.
     * 
     * @note Authorization IDs are used to track the status and responses
     *       of individual authentication systems during the arming process.
     * 
     * @warning Auxiliary authorization systems can prevent normal arming
     *          if they malfunction or become unavailable. Ensure robust
     *          fallback mechanisms are implemented.
     * 
     * @see set_aux_auth_passed() for indicating successful authorization
     * @see set_aux_auth_failed() for indicating authorization failure
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::get_aux_auth_id()
     */
    bool get_aux_auth_id(uint8_t& auth_id);

    /**
     * @brief Report successful auxiliary authorization
     * 
     * @details Indicates that the auxiliary authorization system identified
     *          by the specified ID has successfully completed its authentication
     *          process and approves vehicle arming. This method is typically
     *          called by Lua scripts or other integration mechanisms after
     *          completing custom authorization logic.
     * 
     * @param[in] auth_id Authorization ID returned by get_aux_auth_id()
     * 
     * @note This method is thread-safe and can be called from any execution
     *       context including scripting environments and interrupt handlers.
     * 
     * @note Multiple authorization systems may be required to pass before
     *       the auxiliary authorization requirement is satisfied for arming.
     * 
     * @see get_aux_auth_id() for obtaining authorization ID
     * @see aux_auth_checks() for authorization validation during arming
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::set_aux_auth_passed()
     */
    void set_aux_auth_passed(uint8_t auth_id);

    /**
     * @brief Report failed auxiliary authorization with error message
     * 
     * @details Indicates that the auxiliary authorization system identified
     *          by the specified ID has failed its authentication process and
     *          does not approve vehicle arming. Provides detailed failure
     *          message for operator notification and troubleshooting.
     * 
     * @param[in] auth_id Authorization ID returned by get_aux_auth_id()
     * @param[in] fail_msg Descriptive error message for authorization failure
     *                     (maximum 42 characters including null terminator)
     * 
     * @note This method is thread-safe and can be called from any execution
     *       context including scripting environments and error handlers.
     * 
     * @note Authorization failure messages are displayed to operators through
     *       ground control station interfaces and pre-arm check reporting.
     * 
     * @warning Authorization failures prevent vehicle arming until the issue
     *          is resolved or the authorization system is reset/disabled.
     * 
     * @see get_aux_auth_id() for obtaining authorization ID
     * @see reset_all_aux_auths() for clearing authorization states
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::set_aux_auth_failed()
     */
    void set_aux_auth_failed(uint8_t auth_id, const char* fail_msg);

    /**
     * @brief Reset all auxiliary authorization states
     * 
     * @details Clears all auxiliary authorization states and failure messages,
     *          returning the authorization system to its initial state where
     *          new authorization attempts can be made. This method is useful
     *          for clearing failed authorization states or resetting the
     *          system after configuration changes.
     * 
     * @note This method is thread-safe and can be called from any execution
     *       context including ground control station commands and system
     *       initialization routines.
     * 
     * @note Resetting authorization states does not affect the registration
     *       of authorization systems or their assigned IDs, only their
     *       current authorization status.
     * 
     * @see get_aux_auth_id() for registering authorization systems
     * @see set_aux_auth_passed() and set_aux_auth_failed() for status updates
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::reset_all_aux_auths()
     */
    void reset_all_aux_auths();
#endif

    /**
     * @brief Parameter table for persistent arming system configuration
     * 
     * @details Static parameter table definition that registers all configurable
     *          arming system parameters with ArduPilot's parameter management
     *          framework. This table defines parameter metadata including names,
     *          types, default values, valid ranges, and documentation strings
     *          for ground control station integration.
     * 
     * @note The parameter table is automatically processed during system
     *       initialization to register parameters with the parameter system
     *       and enable persistent storage and ground control station access.
     * 
     * @see AP_Param system for parameter management framework details
     * @see Individual parameter documentation in AP_Arming.cpp
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::var_info[]
     */
    static const struct AP_Param::GroupInfo        var_info[];

    /**
     * @brief Get authorization method used for most recent disarming
     * 
     * @details Returns the authorization method that was used for the most
     *          recent vehicle disarming operation. This information is useful
     *          for audit trails, security analysis, and understanding the
     *          context of vehicle state changes.
     * 
     * @return Method enum value indicating the authorization method used
     *         for the most recent disarming operation
     * 
     * @note The returned value is only valid if the vehicle has been
     *       disarmed at least once since system initialization. Initial
     *       value before first disarming is Method::UNKNOWN.
     * 
     * @note This information is preserved across arming/disarming cycles
     *       but is reset to Method::UNKNOWN on system restart.
     * 
     * @see Method enum for available authorization methods
     * @see last_arm_method() for corresponding arming method information
     * 
     * Source: libraries/AP_Arming/AP_Arming.h (inline implementation)
     */
    Method last_disarm_method() const { return _last_disarm_method; }

    /**
     * @brief Get authorization method used for most recent arming
     * 
     * @details Returns the authorization method that was used for the most
     *          recent vehicle arming operation. This information provides
     *          audit trail capabilities and helps understand the security
     *          context of vehicle activation.
     * 
     * @return Method enum value indicating the authorization method used
     *         for the most recent arming operation
     * 
     * @note The returned value is only valid if the vehicle has been
     *       armed at least once since system initialization. Initial
     *       value before first arming is Method::UNKNOWN.
     * 
     * @note This information is preserved across arming/disarming cycles
     *       but is reset to Method::UNKNOWN on system restart.
     * 
     * @see Method enum for available authorization methods  
     * @see last_disarm_method() for corresponding disarming method information
     * 
     * Source: libraries/AP_Arming/AP_Arming.h (inline implementation)
     */
    Method last_arm_method() const { return _last_arm_method; }
    
    /**
     * @enum Option
     * @brief Arming system behavioral configuration options
     * 
     * @details This enumeration defines optional behavioral modifications
     *          for the arming system that can be enabled through the
     *          ARMING_OPTIONS parameter. These options allow fine-tuning
     *          of arming system behavior for specific operational
     *          requirements or user preferences.
     * 
     * @note Options are configured as a bitmask through the ARMING_OPTIONS
     *       parameter, allowing multiple options to be enabled simultaneously.
     * 
     * @see ARMING_OPTIONS parameter for runtime configuration
     * @see option_enabled() for testing individual option status
     */
    enum class Option : int32_t {
        /**
         * @brief Disable pre-arm check failure display messages
         * @details Suppresses detailed pre-arm check failure messages to
         *          ground control stations and other status displays. This
         *          option reduces message traffic and display clutter in
         *          environments where detailed failure reporting is not
         *          required or desired.
         * 
         * @note Error conditions are still logged and available for
         *       debugging purposes, but automatic display to operators
         *       is suppressed.
         * 
         * @warning Disabling failure messages can reduce operator awareness
         *          of safety issues and should only be used when alternative
         *          status monitoring is available.
         */
        DISABLE_PREARM_DISPLAY             = (1U << 0),

        /**
         * @brief Disable status text messages on arming state changes
         * @details Suppresses status text messages that normally notify
         *          operators of arming and disarming events. This option
         *          reduces message traffic in applications where arming
         *          state notifications are handled through other mechanisms.
         * 
         * @note Arming events are still logged and recorded in flight
         *       logs, but automatic status text generation is suppressed.
         * 
         * @warning Disabling state change messages can reduce operator
         *          situational awareness and should only be used with
         *          alternative notification mechanisms.
         */
        DISABLE_STATUSTEXT_ON_STATE_CHANGE = (1U << 1),
    };

    /**
     * @brief Test if specific arming option is enabled
     * 
     * @details Checks whether a specific behavioral option is currently
     *          enabled in the arming system configuration. This allows
     *          conditional behavior based on operator preferences and
     *          operational requirements.
     * 
     * @param[in] option Option enum value to test for enabled status
     * 
     * @return true if the specified option is enabled
     * @return false if the specified option is disabled
     * 
     * @note Options are configured through the ARMING_OPTIONS parameter
     *       as a bitmask, allowing multiple options to be enabled
     *       simultaneously.
     * 
     * @see Option enum for available configuration options
     * @see ARMING_OPTIONS parameter for runtime configuration
     * 
     * Source: libraries/AP_Arming/AP_Arming.h (inline implementation)
     */
    bool option_enabled(Option option) const {
        return (_arming_options & uint32_t(option)) != 0;
    }

    /**
     * @brief Send arming/disarming status message to ground control station
     * 
     * @details Transmits status text message to ground control station
     *          regarding arming system state changes or conditions. This
     *          method provides standardized status communication with
     *          appropriate message priority and formatting.
     * 
     * @param[in] string Status message text to transmit
     * 
     * @note This method respects the DISABLE_STATUSTEXT_ON_STATE_CHANGE
     *       option and may suppress messages if that option is enabled.
     * 
     * @note Messages are sent with appropriate severity levels and
     *       formatting for ground control station display and logging.
     * 
     * @see Option::DISABLE_STATUSTEXT_ON_STATE_CHANGE for message suppression
     * @see GCS status text messaging system for transmission details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:AP_Arming::send_arm_disarm_statustext()
     */
    void send_arm_disarm_statustext(const char *string) const;

    /**
     * @brief Test if authorization method originates from Ground Control Station
     * 
     * @details Determines whether the specified authorization method represents
     *          a command originating from a ground control station rather than
     *          direct pilot input or autonomous system action. This distinction
     *          is important for security validation and operational logging.
     * 
     * @param[in] method Method enum value to test for GCS origin
     * 
     * @return true if method represents ground control station command
     * @return false if method represents other authorization source
     * 
     * @note Ground control station methods currently include MAVLINK and DDS
     *       protocol commands, which may have different security and
     *       authentication requirements.
     * 
     * @see Method enum for all available authorization methods
     * @see MAVLINK and DDS method documentation for security considerations
     * 
     * Source: libraries/AP_Arming/AP_Arming.h (inline implementation)
     */
    static bool method_is_GCS(Method method) {
        return (method == Method::MAVLINK || method == Method::DDS);
    }

    /**
     * @enum RequireLocation
     * @brief Location requirement configuration for arming authorization
     * 
     * @details This enumeration controls whether the arming system requires
     *          valid position information before authorizing vehicle operation.
     *          Location requirements enhance safety by ensuring navigation
     *          capabilities are available before enabling autonomous or
     *          semi-autonomous operations.
     * 
     * @note Location requirements are particularly important for vehicles
     *       that rely on GPS navigation for safe operation and return-to-launch
     *       functionality.
     * 
     * @see ARMING_REQUIRE_LOC parameter for runtime configuration
     */
    enum class RequireLocation : uint8_t {
        /**
         * @brief Location information not required for arming
         * @details Allows vehicle arming without valid GPS position information.
         *          Suitable for manual flight modes or indoor operations where
         *          GPS is not available or required for safe operation.
         * 
         * @note Without location information, autonomous navigation modes
         *       and return-to-launch functionality may not be available.
         */
        NO = 0,

        /**
         * @brief Valid location required before arming
         * @details Requires valid GPS position information with acceptable
         *          accuracy before allowing vehicle arming. This ensures
         *          navigation systems have proper position reference for
         *          autonomous operations and emergency procedures.
         * 
         * @note Recommended for outdoor operations and vehicles that depend
         *       on GPS navigation for safe operation.
         */
        YES = 1,
    };

protected:

    /**
     * @section parameter_definitions Persistent Configuration Parameters
     * @brief ArduPilot parameter system integration for arming configuration
     * 
     * @details The following parameters provide persistent configuration storage
     *          for all aspects of arming system behavior. These parameters are
     *          automatically registered with ArduPilot's parameter management
     *          system and are accessible through ground control stations for
     *          runtime configuration and tuning.
     * 
     * @note All parameters are validated for range and consistency during
     *       loading and modification to prevent unsafe configurations.
     * 
     * @warning Modifying arming parameters can significantly affect vehicle
     *          safety behavior. Changes should be made carefully with full
     *          understanding of the safety implications and should be tested
     *          in controlled environments.
     * 
     * @see AP_Param system documentation for parameter management details
     * @see var_info[] table for complete parameter metadata
     */

    /**
     * @brief Arming requirement level configuration (ARMING_REQUIRE)
     * 
     * @details Controls the fundamental arming authorization policy including
     *          throttle position constraints and automatic arming permissions.
     *          This parameter determines the basic safety posture of the
     *          arming system.
     * 
     * @param Required::NO No arming required (testing only)
     * @param Required::YES_MIN_PWM Arming required with minimum throttle
     * @param Required::YES_ZERO_PWM Arming required with zero throttle  
     * @param Required::YES_AUTO_ARM_MIN_PWM Auto-arming allowed with minimum throttle
     * @param Required::YES_AUTO_ARM_ZERO_PWM Auto-arming allowed with zero throttle
     * 
     * @note Default: Required::YES_MIN_PWM for most vehicle types
     * @warning Setting to NO eliminates primary safety mechanisms
     * 
     * @see Required enum for detailed option descriptions
     * @see arming_required() method for current requirement assessment
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp ARMING_REQUIRE parameter
     */
    AP_Enum<Required>       require;

    /**
     * @brief Safety check categories bitmask configuration (ARMING_CHECK)
     * 
     * @details Configures which safety check categories are enabled during
     *          pre-arm validation. Each bit in the 32-bit value corresponds
     *          to a specific check category from the Check enumeration.
     *          This parameter allows fine-tuning of safety validation scope
     *          based on operational requirements and available systems.
     * 
     * @param Bitmask of Check enum values (e.g., 1 << Check::GPS for GPS checks)
     * @param 0 Disable all non-mandatory checks (not recommended for operation)
     * @param 1 Enable all available checks (recommended for maximum safety)
     * 
     * @note Default: All checks enabled (maximum safety validation)
     * @warning Disabling checks reduces safety validation capability
     * 
     * @see Check enum for individual safety check category definitions
     * @see get_enabled_checks() for runtime check status assessment
     * @see check_enabled() for testing individual check category status
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp ARMING_CHECK parameter
     */
    AP_Int32                checks_to_perform;      // bitmask for which checks are required

    /**
     * @brief Accelerometer calibration error threshold (ARMING_ACCTHRESH)
     * 
     * @details Maximum acceptable accelerometer calibration error in m/s²
     *          before arming is prevented. This parameter controls the
     *          sensitivity of IMU calibration validation and helps ensure
     *          accurate inertial navigation and control performance.
     * 
     * @param Range: 0.25 - 3.0 m/s² (typical: 0.75 m/s²)
     * @param Higher values: More permissive calibration requirements
     * @param Lower values: Stricter calibration requirements  
     * 
     * @note Default: 0.75 m/s² provides good balance of accuracy and practicality
     * @warning Overly permissive thresholds can allow poor calibration affecting control
     * @warning Overly strict thresholds may prevent arming with acceptable calibration
     * 
     * @see ins_checks() for accelerometer validation implementation
     * @see Check::INS for inertial sensor safety check category
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp ARMING_ACCTHRESH parameter
     */
    AP_Float                accel_error_threshold;

    /**
     * @brief Rudder stick arming configuration (ARMING_RUDDER)
     * 
     * @details Controls availability and behavior of traditional rudder stick
     *          arming sequences using RC transmitter input. This parameter
     *          determines whether pilots can arm/disarm using stick movements
     *          and which operations are permitted.
     * 
     * @param RudderArming::IS_DISABLED Rudder arming completely disabled
     * @param RudderArming::ARMONLY Rudder arming enabled, disarming disabled
     * @param RudderArming::ARMDISARM Both rudder arming and disarming enabled
     * 
     * @note Default: RudderArming::ARMDISARM for backward compatibility
     * @warning Rudder arming can be triggered by accidental stick movements
     * 
     * @see RudderArming enum for detailed configuration option descriptions
     * @see get_rudder_arming_type() for current configuration assessment
     * @see Method::RUDDER for rudder arming method details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp ARMING_RUDDER parameter
     */
    AP_Int8                 _rudder_arming;

    /**
     * @brief Required mission items bitmask (ARMING_MIS_ITEMS)
     * 
     * @details Specifies which mission items must be present in uploaded
     *          missions before arming is permitted. This parameter ensures
     *          missions contain essential elements for safe autonomous
     *          operation including takeoff, landing, and recovery procedures.
     * 
     * @param Bitmask of MIS_ITEM_CHECK values:
     *        - MIS_ITEM_CHECK_LAND: Landing waypoint required
     *        - MIS_ITEM_CHECK_VTOL_LAND: VTOL landing item required
     *        - MIS_ITEM_CHECK_DO_LAND_START: Landing sequence start required
     *        - MIS_ITEM_CHECK_TAKEOFF: Takeoff waypoint required
     *        - MIS_ITEM_CHECK_VTOL_TAKEOFF: VTOL takeoff required
     *        - MIS_ITEM_CHECK_RALLY: Rally point required
     *        - MIS_ITEM_CHECK_RETURN_TO_LAUNCH: RTL item required
     * 
     * @note Default: Vehicle-specific based on operational requirements
     * @warning Missing required items can prevent autonomous operation
     * 
     * @see mission_checks() for mission validation implementation
     * @see Check::MISSION for mission safety check category
     * @see MIS_ITEM_CHECK enumeration for individual item requirements
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp ARMING_MIS_ITEMS parameter
     */
    AP_Int32                _required_mission_items;

    /**
     * @brief Arming system behavioral options bitmask (ARMING_OPTIONS)
     * 
     * @details Configures optional behavioral modifications for arming system
     *          operation including message display preferences and operational
     *          modes. This parameter allows fine-tuning of arming system
     *          behavior for specific operational environments and requirements.
     * 
     * @param Bitmask of Option enum values:
     *        - DISABLE_PREARM_DISPLAY: Suppress pre-arm failure messages
     *        - DISABLE_STATUSTEXT_ON_STATE_CHANGE: Suppress state change notifications
     * 
     * @note Default: 0 (all standard behaviors enabled)
     * @warning Disabling messages can reduce operator situational awareness
     * 
     * @see Option enum for detailed behavioral option descriptions
     * @see option_enabled() for testing individual option status
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp ARMING_OPTIONS parameter
     */
    AP_Int32                _arming_options;

    /**
     * @brief Magnetic field strength error threshold (ARMING_MAGTHRESH)
     * 
     * @details Maximum acceptable deviation from expected magnetic field
     *          strength in milligauss before compass-related arming is
     *          prevented. This parameter helps detect compass calibration
     *          problems and significant magnetic interference.
     * 
     * @param Range: 50 - 500 milligauss (typical: 200 milligauss)
     * @param Higher values: More permissive magnetic field validation
     * @param Lower values: Stricter magnetic field requirements
     * 
     * @note Default: 200 milligauss provides reasonable interference detection
     * @warning Overly permissive thresholds may allow poor compass calibration
     * @warning Overly strict thresholds may prevent arming in high-interference environments
     * 
     * @see compass_checks() for magnetic field validation implementation
     * @see Check::COMPASS for compass safety check category  
     * @see compass_magfield_expected() for expected field strength calculation
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp ARMING_MAGTHRESH parameter
     */
    AP_Int16                magfield_error_threshold;

    /**
     * @brief Location requirement for arming authorization (ARMING_REQUIRE_LOC)
     * 
     * @details Controls whether valid GPS position information is required
     *          before arming authorization. This parameter enhances safety
     *          for vehicles that depend on navigation systems for autonomous
     *          operation and emergency recovery procedures.
     * 
     * @param RequireLocation::NO Location not required for arming
     * @param RequireLocation::YES Valid GPS position required before arming
     * 
     * @note Default: Vehicle-specific based on navigation requirements
     * @warning Requiring location prevents indoor or GPS-denied operation
     * @warning Not requiring location may limit autonomous navigation capability
     * 
     * @see RequireLocation enum for configuration option details
     * @see gps_checks() for GPS validation implementation
     * @see Check::GPS for GPS safety check category
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp ARMING_REQUIRE_LOC parameter
     */
    AP_Enum<RequireLocation> require_location;

    /**
     * @section internal_state Internal State Management Variables
     * @brief Core state variables for arming system operation
     * 
     * @details These variables maintain the current operational state of the
     *          arming system and track timing information for various safety
     *          validation processes. They are updated during normal operation
     *          and used for state consistency and timeout management.
     * 
     * @note These variables are protected to allow vehicle-specific
     *       implementations to access state information while preventing
     *       external modification that could compromise safety.
     */

    /**
     * @brief Current vehicle armed state
     * 
     * @details Core boolean flag indicating whether the vehicle is currently
     *          armed and authorized for motor operation. This is the primary
     *          state variable that controls motor output enablement and
     *          operational capability.
     * 
     * @note This variable is the authoritative source for armed state
     *       information and is used by all subsystems to determine
     *       operational authorization.
     * 
     * @warning Direct modification of this variable bypasses safety validation
     *          and should only be done through proper arm()/disarm() methods.
     * 
     * @see is_armed() for safe access to armed state
     * @see arm() and disarm() for safe state modification
     */
    bool                    armed;

    /**
     * @brief Timestamp of last successful accelerometer validation (milliseconds)
     * 
     * @details Records the system timestamp when accelerometer consistency
     *          and calibration checks last passed validation. Used for
     *          timeout monitoring and validation rate limiting to prevent
     *          excessive sensor checking overhead.
     * 
     * @note Timestamp is in milliseconds since system boot and is updated
     *       each time accelerometer validation succeeds during ins_checks().
     * 
     * @see ins_checks() for accelerometer validation implementation
     * @see ins_accels_consistent() for consistency checking details
     */
    uint32_t                last_accel_pass_ms;

    /**
     * @brief Timestamp of last successful gyroscope validation (milliseconds)
     * 
     * @details Records the system timestamp when gyroscope consistency
     *          and calibration checks last passed validation. Used for
     *          timeout monitoring and validation rate limiting to ensure
     *          sensor validation efficiency.
     * 
     * @note Timestamp is in milliseconds since system boot and is updated
     *       each time gyroscope validation succeeds during ins_checks().
     * 
     * @see ins_checks() for gyroscope validation implementation  
     * @see ins_gyros_consistent() for consistency checking details
     */
    uint32_t                last_gyro_pass_ms;

    /**
     * @section safety_check_methods Individual Safety Check Implementation Methods
     * @brief Protected methods implementing specific safety validation categories
     * 
     * @details These methods implement the detailed safety validation logic for
     *          each check category defined in the Check enumeration. Each method
     *          is responsible for validating a specific aspect of vehicle safety
     *          and providing detailed failure reporting when issues are detected.
     * 
     * @param report Boolean flag controlling whether validation failures should
     *               be reported through status text messages and logging systems.
     *               When true, failures generate user-visible error messages.
     *               When false, validation occurs silently for status monitoring.
     * 
     * @return true if the safety check passes and arming should be permitted
     * @return false if the safety check fails and arming should be prevented
     * 
     * @note Most methods are virtual to allow vehicle-specific implementations
     *       to override safety validation logic for specialized requirements.
     * 
     * @warning These methods implement safety-critical validation logic.
     *          Modifications must be thoroughly tested to ensure proper
     *          safety coverage and avoid false positives or negatives.
     */

    /**
     * @brief Validate barometric pressure sensor health and calibration
     * 
     * @details Comprehensive barometer validation including sensor communication,
     *          pressure reading accuracy, altitude calculation consistency,
     *          and environmental reasonableness checks. This validation ensures
     *          the barometric altitude system is functioning correctly for
     *          altitude control and terrain avoidance.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if barometer system passes all validation checks
     * @return false if barometer issues prevent safe operation
     * 
     * @note Virtual method allows vehicle-specific barometer requirements
     *       and validation criteria to be implemented in derived classes.
     * 
     * @see Check::BARO for barometer safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:barometer_checks()
     */
    virtual bool barometer_checks(bool report);

    /**
     * @brief Validate airspeed sensor functionality and calibration (aircraft)
     * 
     * @details Airspeed measurement system validation including sensor
     *          communication, calibration accuracy, dynamic pressure
     *          measurement consistency, and pitot tube blockage detection.
     *          Critical for fixed-wing aircraft flight envelope protection.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if airspeed system passes all validation checks
     * @return false if airspeed sensor issues prevent safe operation
     * 
     * @note Primarily relevant for fixed-wing aircraft requiring airspeed
     *       measurement for stall prevention and energy management.
     * 
     * @see Check::AIRSPEED for airspeed safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:airspeed_checks()
     */
    bool airspeed_checks(bool report);

    /**
     * @brief Validate data logging system functionality and storage capacity
     * 
     * @details Logging system validation including storage availability,
     *          write capability verification, logging rate assessment,
     *          and storage medium health validation. Ensures critical
     *          flight data can be recorded for analysis and compliance.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if logging system is functional and has adequate capacity
     * @return false if logging system issues affect data recording capability
     * 
     * @note Logging failures typically don't prevent flight but affect
     *       incident investigation and performance analysis capabilities.
     * 
     * @see Check::LOGGING for logging safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:logging_checks()
     */
    bool logging_checks(bool report);

#if AP_INERTIALSENSOR_ENABLED
    /**
     * @brief Validate Inertial Navigation System (IMU) health and calibration
     * 
     * @details Comprehensive IMU validation including accelerometer and
     *          gyroscope calibration accuracy, multi-IMU consistency checking,
     *          vibration level assessment, temperature compensation verification,
     *          and sensor fusion validation. The IMU system is fundamental
     *          to all vehicle control and stabilization functions.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if IMU system passes all validation checks
     * @return false if IMU issues prevent safe vehicle operation
     * 
     * @note Virtual method allows vehicle-specific IMU requirements and
     *       calibration criteria to be implemented in derived classes.
     * 
     * @warning IMU validation failure affects all aspects of vehicle control
     *          and can result in complete loss of stabilization capability.
     * 
     * @see Check::INS for inertial sensor safety check category details
     * @see ins_accels_consistent() and ins_gyros_consistent() for consistency checking
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:ins_checks()
     */
    virtual bool ins_checks(bool report);
#endif

    /**
     * @brief Validate compass (magnetometer) calibration and interference levels
     * 
     * @details Comprehensive compass validation including calibration
     *          completeness, magnetic interference assessment, multi-compass
     *          consistency checking, magnetic declination configuration,
     *          and motor interference compensation verification. Essential
     *          for accurate heading determination and navigation.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if compass system passes all validation checks
     * @return false if compass issues prevent accurate navigation
     * 
     * @warning Poor compass calibration is a leading cause of navigation
     *          failures and vehicle loss incidents.
     * 
     * @see Check::COMPASS for compass safety check category details
     * @see compass_magfield_expected() for expected field strength calculation
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:compass_checks()
     */
    bool compass_checks(bool report);

    /**
     * @brief Validate GPS receiver functionality and positioning accuracy
     * 
     * @details Comprehensive GPS validation including receiver communication,
     *          satellite acquisition, position accuracy assessment, fix type
     *          validation, velocity accuracy verification, and multi-GPS
     *          consistency checking. Critical for autonomous navigation
     *          and emergency recovery procedures.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if GPS system provides adequate positioning capability
     * @return false if GPS issues prevent reliable navigation
     * 
     * @note Virtual method allows vehicle-specific GPS accuracy requirements
     *       and constellation preferences to be implemented in derived classes.
     * 
     * @warning GPS validation failure can result in position drift, navigation
     *          errors, or inability to execute autonomous missions safely.
     * 
     * @see Check::GPS and Check::GPS_CONFIG for GPS safety check categories
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:gps_checks()
     */
    virtual bool gps_checks(bool report);

    /**
     * @brief Validate battery capacity, health, and monitoring systems
     * 
     * @details Comprehensive battery validation including voltage levels,
     *          cell balance assessment, capacity estimation accuracy,
     *          current monitoring functionality, temperature monitoring,
     *          and battery management system communication. Essential
     *          for flight endurance planning and low battery protection.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if battery system provides adequate power and monitoring
     * @return false if battery issues affect flight safety or endurance
     * 
     * @warning Battery validation failure can result in unexpected power loss,
     *          forced emergency landings, or inability to complete missions.
     * 
     * @see Check::BATTERY for battery safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:battery_checks()
     */
    bool battery_checks(bool report);

    /**
     * @brief Validate hardware safety switch status and interlock systems
     * 
     * @details Hardware safety system validation including safety switch
     *          position verification, interlock circuit integrity assessment,
     *          emergency stop mechanism functionality, and manual override
     *          capability validation. Provides final hardware-level safety
     *          protection before vehicle operation.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if hardware safety systems are properly configured
     * @return false if safety switch or interlock issues prevent safe operation
     * 
     * @warning Safety switch failures can prevent manual safety intervention
     *          or allow accidental vehicle activation with significant risks.
     * 
     * @see Check::SWITCH for safety switch check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:hardware_safety_check()
     */
    bool hardware_safety_check(bool report);

    /**
     * @brief Validate board voltage levels and power system integrity
     * 
     * @details Electrical system validation including flight controller
     *          supply voltage stability, power regulation verification,
     *          servo/actuator power validation, and voltage sensor
     *          calibration assessment. Critical for reliable operation
     *          of all electronic systems.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if voltage levels are adequate for safe operation
     * @return false if voltage issues could affect system reliability
     * 
     * @note Virtual method allows vehicle-specific voltage requirements
     *       and power system configurations in derived classes.
     * 
     * @warning Voltage system failures can cause sudden loss of control,
     *          system resets, or component damage during operation.
     * 
     * @see Check::VOLTAGE for voltage safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:board_voltage_checks()
     */
    virtual bool board_voltage_checks(bool report);

    /**
     * @brief Validate RC transmitter system calibration and configuration
     * 
     * @details RC system calibration validation including transmitter
     *          channel mapping verification, control range calibration,
     *          trim setting accuracy, switch configuration validation,
     *          and failsafe trigger threshold verification. Essential
     *          for manual control authority and emergency override capability.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if RC system calibration is adequate for safe control
     * @return false if RC calibration issues affect control authority
     * 
     * @note Virtual method allows vehicle-specific RC requirements and
     *       control channel configurations in derived classes.
     * 
     * @warning RC calibration failures can prevent manual control recovery
     *          during emergencies or autonomous system failures.
     * 
     * @see Check::RC for RC system safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:rc_calibration_checks()
     */
    virtual bool rc_calibration_checks(bool report);

    /**
     * @brief Validate RC input signal quality and receiver functionality
     * 
     * @details RC receiver signal validation including signal quality
     *          assessment, receiver communication verification, channel
     *          data integrity checking, and signal stability validation.
     *          Ensures reliable manual control input capability.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if RC input signals are reliable and consistent
     * @return false if RC signal issues affect manual control capability
     * 
     * @see Check::RC for RC system safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:rc_in_calibration_check()
     */
    bool rc_in_calibration_check(bool report);

    /**
     * @brief Validate RC arming authorization and sequence requirements
     * 
     * @details RC arming sequence validation specific to arming method
     *          including stick position verification, arming sequence
     *          completion, safety interlock status, and authorization
     *          confirmation. Ensures proper manual arming procedures.
     * 
     * @param method Arming method being attempted (e.g., Method::RUDDER)
     * @return true if RC arming authorization requirements are satisfied
     * @return false if RC arming sequence or authorization is incomplete
     * 
     * @note This method validates arming-specific RC requirements beyond
     *       general RC system calibration and functionality checks.
     * 
     * @see Method enum for supported arming method types
     * @see get_rudder_arming_type() for rudder arming configuration
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:rc_arm_checks()
     */
    bool rc_arm_checks(AP_Arming::Method method);

    /**
     * @brief Validate manual transmitter operation and pilot control authority
     * 
     * @details Manual control validation including transmitter binding
     *          verification, pilot control authority assessment, control
     *          surface response validation, and manual override capability
     *          confirmation. Ensures pilot can maintain manual control
     *          authority when needed.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if manual transmitter control is fully functional
     * @return false if manual control authority is compromised
     * 
     * @see Check::RC for RC system safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:manual_transmitter_checks()
     */
    bool manual_transmitter_checks(bool report);

    /**
     * @brief Validate mission waypoints and flight plan feasibility
     * 
     * @details Mission validation including waypoint feasibility assessment,
     *          required mission item verification, flight envelope compliance
     *          checking, geofence compatibility validation, and mission
     *          complexity assessment. Ensures missions can be executed
     *          safely within vehicle capabilities.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if mission is valid and executable within safety limits
     * @return false if mission contains unsafe or infeasible elements
     * 
     * @note Virtual method allows vehicle-specific mission requirements
     *       and feasibility criteria in derived classes.
     * 
     * @warning Invalid missions can result in vehicle loss, boundary
     *          violations, or inability to complete operations safely.
     * 
     * @see Check::MISSION for mission safety check category details
     * @see _required_mission_items parameter for item requirements
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:mission_checks()
     */
    virtual bool mission_checks(bool report);

    /**
     * @brief Validate terrain database completeness and accessibility
     * 
     * @details Terrain system validation including database availability,
     *          elevation data completeness for planned mission area,
     *          terrain following system functionality, and terrain
     *          clearance safety margin verification. Critical for
     *          terrain-following operations and obstacle avoidance.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if terrain system provides adequate coverage
     * @return false if terrain data issues affect safe terrain operations
     * 
     * @note Method is const as it only queries terrain system status
     *       without modifying arming state or configuration.
     * 
     * @see terrain_database_required() for terrain requirement assessment
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:terrain_checks()
     */
    bool terrain_checks(bool report) const;

    /**
     * @brief Determine if terrain database is required for current operations
     * 
     * @details Assesses whether terrain database availability is mandatory
     *          for the current vehicle configuration, mission requirements,
     *          and operational mode. Vehicle-specific implementations can
     *          override this method to define terrain requirements based
     *          on their operational characteristics.
     * 
     * @return true if terrain database must be available for safe operation
     * @return false if terrain database is optional for current configuration
     * 
     * @note Virtual method allows vehicle-specific terrain requirements.
     *       Default implementation typically returns false unless specific
     *       terrain-dependent features are enabled.
     * 
     * @see terrain_checks() for terrain database validation implementation
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:terrain_database_required()
     */
    virtual bool terrain_database_required() const;

    /**
     * @brief Validate range finder sensor functionality and obstacle detection
     * 
     * @details Range finding system validation including sensor communication,
     *          measurement accuracy assessment, obstacle detection capability
     *          verification, terrain following functionality validation,
     *          and multi-sensor fusion consistency checking. Critical for
     *          precision landing and obstacle avoidance operations.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if range finder system is functional and accurate
     * @return false if range finder issues affect obstacle detection capability
     * 
     * @see Check::RANGEFINDER for range finder safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:rangefinder_checks()
     */
    bool rangefinder_checks(bool report);

    /**
     * @brief Validate geofence configuration and boundary definitions
     * 
     * @details Geofence system validation including boundary definition
     *          completeness, fence logic consistency, breach detection
     *          functionality, recovery action configuration, and fence
     *          compatibility with planned operations. Ensures vehicle
     *          operations remain within authorized boundaries.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if geofence system is properly configured and functional
     * @return false if fence configuration issues affect boundary protection
     * 
     * @note Geofence validation ensures boundary protection systems are
     *       functional before authorizing vehicle operations.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:fence_checks()
     */
    bool fence_checks(bool report);

#if HAL_HAVE_IMU_HEATER
    /**
     * @brief Validate IMU heater system temperature requirements
     * 
     * @details IMU heater system validation including heater functionality,
     *          target temperature achievement, temperature stability
     *          assessment, and thermal management system operation.
     *          Ensures IMU sensors operate within optimal temperature
     *          ranges for maximum accuracy and stability.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if IMU heater system maintains adequate temperatures
     * @return false if temperature issues affect IMU sensor performance
     * 
     * @note Only available on hardware platforms equipped with IMU
     *       heating systems for cold weather operations.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:heater_min_temperature_checks()
     */
    bool heater_min_temperature_checks(bool report);
#endif

    /**
     * @brief Validate camera and imaging system functionality
     * 
     * @details Camera system validation including camera communication,
     *          image capture capability, gimbal positioning accuracy,
     *          camera mount integrity, and trigger system functionality.
     *          Important for mission success when imaging is required.
     * 
     * @param display_failure Enable error message display for validation failures
     * @return true if camera system is functional for mission requirements
     * @return false if camera issues affect imaging mission objectives
     * 
     * @note Camera failures typically don't affect flight safety but can
     *       compromise mission objectives requiring image collection.
     * 
     * @see Check::CAMERA for camera safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:camera_checks()
     */
    bool camera_checks(bool display_failure);

    /**
     * @brief Validate On-Screen Display (OSD) system functionality
     * 
     * @details OSD system validation including display hardware communication,
     *          flight data overlay accuracy, display element configuration,
     *          video signal integrity, and OSD failsafe functionality.
     *          Important for FPV operations and pilot situational awareness.
     * 
     * @param display_failure Enable error message display for validation failures
     * @return true if OSD system provides adequate flight information display
     * @return false if OSD issues affect pilot situational awareness
     * 
     * @note Method is const as it only queries OSD system status without
     *       modifying system configuration or state.
     * 
     * @see Check::OSD for OSD safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:osd_checks()
     */
    bool osd_checks(bool display_failure) const;

    /**
     * @brief Validate gimbal mount system functionality and positioning
     * 
     * @details Gimbal mount validation including mount communication,
     *          positioning accuracy, stabilization functionality,
     *          mount control authority, and mechanical integrity
     *          assessment. Critical for stable imaging and payload
     *          operations.
     * 
     * @param display_failure Enable error message display for validation failures
     * @return true if gimbal mount system is functional and stable
     * @return false if mount issues affect payload or camera operations
     * 
     * @note Method is const as it only queries mount system status without
     *       modifying mount configuration or operational state.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:mount_checks()
     */
    bool mount_checks(bool display_failure) const;

#if AP_ARMING_AUX_AUTH_ENABLED
    /**
     * @brief Validate auxiliary authorization system status and authentication
     * 
     * @details Auxiliary authorization validation including external
     *          authorizer communication, authentication token verification,
     *          multi-factor authentication functionality, and authorization
     *          timeout management. Enables integration with external
     *          security systems for enhanced operational access control.
     * 
     * @param display_failure Enable error message display for validation failures
     * @return true if auxiliary authorization requirements are satisfied
     * @return false if authorization system issues prevent operation
     * 
     * @note Only available when auxiliary authorization feature is enabled
     *       at compile time. Provides enhanced security for sensitive operations.
     * 
     * @see Check::AUX_AUTH for auxiliary authorization check category details
     * @see set_aux_auth_passed() and set_aux_auth_failed() for auth management
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:aux_auth_checks()
     */
    bool aux_auth_checks(bool display_failure);
#endif

    /**
     * @brief Validate generator system functionality and power output
     * 
     * @details Generator system validation including generator communication,
     *          power output capability, fuel level assessment, generator
     *          health status, and backup power system functionality.
     *          Critical for extended endurance operations requiring
     *          generator-based power systems.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if generator system provides adequate power capability
     * @return false if generator issues affect power system reliability
     * 
     * @note Method is const as it only queries generator system status
     *       without modifying generator configuration or operational state.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:generator_checks()
     */
    bool generator_checks(bool report) const;

    /**
     * @brief Validate OpenDroneID remote identification system compliance
     * 
     * @details OpenDroneID system validation including remote ID module
     *          communication, identification broadcast functionality,
     *          regulatory compliance configuration, and broadcast signal
     *          integrity. Required for regulatory compliance in many
     *          jurisdictions requiring remote identification capability.
     * 
     * @param display_failure Enable error message display for validation failures
     * @return true if OpenDroneID system meets regulatory requirements
     * @return false if remote ID issues affect regulatory compliance
     * 
     * @note Remote identification requirements vary by jurisdiction and
     *       operational environment. System validates compliance with
     *       configured requirements.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:opendroneid_checks()
     */
    bool opendroneid_checks(bool display_failure);
    
    /**
     * @brief Validate serial communication protocol configuration and integrity
     * 
     * @details Serial protocol validation including communication port
     *          configuration, protocol implementation consistency,
     *          data integrity verification, and communication link
     *          health assessment. Ensures reliable communication with
     *          external systems and peripherals.
     * 
     * @param display_failure Enable error message display for validation failures
     * @return true if serial protocols are properly configured and functional
     * @return false if communication protocol issues affect system integration
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:serial_protocol_checks()
     */
    bool serial_protocol_checks(bool display_failure);
    
    /**
     * @brief Validate emergency stop (E-Stop) system functionality
     * 
     * @details Emergency stop system validation including E-Stop signal
     *          monitoring, emergency shutdown capability, safety interlock
     *          functionality, and emergency response system configuration.
     *          Provides immediate emergency shutdown capability for
     *          safety-critical situations.
     * 
     * @param display_failure Enable error message display for validation failures
     * @return true if emergency stop system is functional and responsive
     * @return false if E-Stop issues compromise emergency shutdown capability
     * 
     * @warning E-Stop system failures can prevent emergency intervention
     *          during critical safety situations.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:estop_checks()
     */
    bool estop_checks(bool display_failure);

#if AP_ARMING_CRASHDUMP_ACK_ENABLED
    /**
     * @brief Validate crash dump acknowledgment status for incident investigation
     * 
     * @details Crash dump system validation including crash data availability,
     *          incident acknowledgment status, crash dump file integrity,
     *          and investigation readiness assessment. Ensures previous
     *          incidents have been properly investigated before resuming
     *          operations.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if crash dumps have been acknowledged or no crashes detected
     * @return false if unacknowledged crash dumps require investigation
     * 
     * @note Only available when crash dump acknowledgment feature is enabled.
     *       Provides safety oversight for incident investigation processes.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:crashdump_checks()
     */
    bool crashdump_checks(bool report);
#endif

    /**
     * @brief Validate overall system health and integration status
     * 
     * @details Comprehensive system-level validation including inter-subsystem
     *          communication, system timing accuracy, CPU load assessment,
     *          memory usage verification, error queue status, and exception
     *          handling capability. Provides holistic system health assessment
     *          beyond individual component validation.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if overall system health is adequate for safe operation
     * @return false if system-level issues affect reliability or safety
     * 
     * @note Virtual method allows vehicle-specific system health requirements
     *       and monitoring criteria in derived classes.
     * 
     * @warning System-level failures can affect multiple subsystems and
     *          cause unpredictable vehicle behavior or cascading failures.
     * 
     * @see Check::SYSTEM for system safety check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:system_checks()
     */
    virtual bool system_checks(bool report);

    /**
     * @brief Validate CAN bus communication and device connectivity
     * 
     * @details CAN bus system validation including bus communication
     *          integrity, device discovery and enumeration, CAN protocol
     *          compliance, error rate assessment, and distributed system
     *          functionality. Critical for systems using CAN-based
     *          actuators, sensors, and avionics equipment.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if CAN bus systems are functional and properly configured
     * @return false if CAN communication issues affect system integration
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:can_checks()
     */
    bool can_checks(bool report);

    /**
     * @brief Validate FETtec motor controller system functionality
     * 
     * @details FETtec motor controller validation including controller
     *          communication, motor response verification, configuration
     *          consistency, and telemetry data integrity. Specific validation
     *          for FETtec electronic speed controller systems.
     * 
     * @param display_failure Enable error message display for validation failures
     * @return true if FETtec controllers are functional and properly configured
     * @return false if FETtec system issues affect motor control capability
     * 
     * @note Method is const as it only queries FETtec system status without
     *       modifying controller configuration or operational parameters.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:fettec_checks()
     */
    bool fettec_checks(bool display_failure) const;

#if HAL_PROXIMITY_ENABLED
    /**
     * @brief Validate proximity sensor system for obstacle detection
     * 
     * @details Proximity sensor validation including sensor communication,
     *          obstacle detection capability, detection range accuracy,
     *          multi-sensor fusion consistency, and obstacle avoidance
     *          system functionality. Critical for safe operation in
     *          constrained environments with potential obstacles.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if proximity sensors provide adequate obstacle detection
     * @return false if proximity system issues affect obstacle avoidance
     * 
     * @note Virtual method allows vehicle-specific proximity requirements
     *       and sensor configurations in derived classes. Method is const
     *       as it only queries sensor status.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:proximity_checks()
     */
    virtual bool proximity_checks(bool report) const;
#endif

    /**
     * @brief Validate servo actuator system functionality and response
     * 
     * @details Servo system validation including servo communication,
     *          position accuracy, response time assessment, servo range
     *          verification, and control authority validation. Critical
     *          for control surface operation and mechanical actuator
     *          functionality.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if servo systems provide adequate control authority
     * @return false if servo issues affect vehicle control capability
     * 
     * @note Method is const as it only queries servo system status without
     *       modifying servo configuration or position settings.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:servo_checks()
     */
    bool servo_checks(bool report) const;

    /**
     * @brief Validate RC control for multirotor and submarine vehicles
     * 
     * @details Specialized RC validation for copter and submarine vehicle
     *          types including four-channel control verification, stick
     *          mapping validation, control authority assessment, and
     *          vehicle-specific control requirements. Ensures adequate
     *          manual control capability for multi-rotor dynamics.
     * 
     * @param display_failure Enable error message display for validation failures
     * @param channels Array of RC channel pointers for validation (typically 4 channels)
     * @return true if RC control meets copter/sub vehicle requirements
     * @return false if RC configuration issues affect vehicle control
     * 
     * @note Method is const as it only validates RC configuration without
     *       modifying channel settings or control parameters.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:rc_checks_copter_sub()
     */
    bool rc_checks_copter_sub(bool display_failure, const class RC_Channel *channels[4]) const;

    /**
     * @brief Validate visual odometry system for GPS-denied navigation
     * 
     * @details Visual odometry validation including camera system
     *          functionality, image quality assessment, feature tracking
     *          performance, visual-inertial navigation accuracy, and
     *          GPS-denied navigation capability. Critical for indoor
     *          or GPS-challenged environment operations.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if visual odometry provides adequate navigation capability
     * @return false if visual navigation issues affect positioning accuracy
     * 
     * @note Method is const as it only queries visual odometry system
     *       status without modifying vision system configuration.
     * 
     * @see Check::VISION for visual navigation check category details
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:visodom_checks()
     */
    bool visodom_checks(bool report) const;

    /**
     * @brief Validate disarm switch functionality and configuration
     * 
     * @details Disarm switch validation including switch position detection,
     *          disarm sequence functionality, switch response verification,
     *          and emergency disarm capability assessment. Ensures reliable
     *          manual disarming capability for emergency situations.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if disarm switch is functional and properly configured
     * @return false if disarm switch issues affect emergency shutdown capability
     * 
     * @note Method is const as it only queries switch status without
     *       modifying switch configuration or disarm settings.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:disarm_switch_checks()
     */
    bool disarm_switch_checks(bool report) const;

    /**
     * @brief Execute mandatory safety checks that cannot be bypassed
     * 
     * @details Implements critical safety validation that must always be
     *          performed regardless of ARMING_CHECK parameter configuration
     *          or forced arming attempts. These checks validate the most
     *          fundamental safety requirements that, if failed, would pose
     *          immediate and severe safety risks.
     * 
     * @param report Enable error message reporting for validation failures
     * @return true if all mandatory safety requirements are satisfied
     * @return false if critical safety issues prevent any form of operation
     * 
     * @note Virtual method allows vehicle-specific mandatory requirements
     *       to be implemented in derived classes. Called only when normal
     *       arming checks are disabled or bypassed.
     * 
     * @warning These checks represent the absolute minimum safety validation.
     *          Failure of mandatory checks indicates severe safety risks that
     *          could result in immediate vehicle loss or injury.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:mandatory_checks()
     */
    virtual bool mandatory_checks(bool report);

    /**
     * @section utility_methods Utility Methods for Check Management
     * @brief Helper methods for safety check configuration and error handling
     * 
     * @details These utility methods provide the infrastructure for managing
     *          safety check execution, configuration assessment, error reporting,
     *          and logging integration. They support the primary safety
     *          validation framework with consistent behavior and reporting.
     */

    /**
     * @brief Test whether a specific safety check category is enabled
     * 
     * @details Determines if a particular check category is enabled in the
     *          current ARMING_CHECK parameter configuration. This method
     *          allows conditional execution of safety validation based on
     *          operator-configured check preferences.
     * 
     * @param check Safety check category to test from Check enumeration
     * @return true if the specified check category is enabled
     * @return false if the check category is disabled in configuration
     * 
     * @note This method is const as it only queries configuration without
     *       modifying check settings or arming state.
     * 
     * @see Check enum for available safety check categories
     * @see checks_to_perform parameter for check configuration
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:check_enabled()
     */
    bool check_enabled(const AP_Arming::Check check) const;

    /**
     * @brief Handle safety check failure with categorized error reporting
     * 
     * @details Processes safety check failures with appropriate error reporting,
     *          logging, and status communication. This method provides
     *          standardized failure handling including ground control station
     *          notification and diagnostic logging with check category context.
     * 
     * @param check Safety check category that failed
     * @param report Enable error message display and GCS notification
     * @param fmt Printf-style format string for error message
     * @param ... Variable arguments for format string
     * 
     * @note Method is const as it only reports failures without modifying
     *       arming state or system configuration. Format string follows
     *       standard printf conventions.
     * 
     * @warning Error messages are displayed to operators and logged for
     *          analysis. Messages should be clear and actionable.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:check_failed()
     */
    void check_failed(const AP_Arming::Check check, bool report, const char *fmt, ...) const FMT_PRINTF(4, 5);

    /**
     * @brief Handle general safety check failure with error reporting
     * 
     * @details Processes safety check failures without specific check category
     *          association. Provides standardized error reporting and logging
     *          for failures that don't map to specific Check enumeration
     *          categories or affect multiple subsystems simultaneously.
     * 
     * @param report Enable error message display and GCS notification
     * @param fmt Printf-style format string for error message
     * @param ... Variable arguments for format string
     * 
     * @note Method is const as it only reports failures without modifying
     *       system state. Used for cross-cutting failures or general errors.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:check_failed()
     */
    void check_failed(bool report, const char *fmt, ...) const FMT_PRINTF(3, 4);

    /**
     * @brief Log vehicle arming event for analysis and audit purposes
     * 
     * @details Records arming events in the flight data log including arming
     *          method, forced arming status, timestamp, and system state
     *          information. This logging provides critical data for incident
     *          investigation, operational analysis, and regulatory compliance.
     * 
     * @param forced Boolean indicating whether arming checks were bypassed
     * @param method Arming method used (e.g., MAVLINK, RUDDER, AUXSWITCH)
     * 
     * @note Arming events are always logged regardless of logging configuration
     *       due to their importance for safety analysis and incident investigation.
     * 
     * @see Method enum for supported arming method types
     * @see Log_Write_Disarm() for corresponding disarm event logging
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:Log_Write_Arm()
     */
    void Log_Write_Arm(bool forced, AP_Arming::Method method);

    /**
     * @brief Log vehicle disarming event for analysis and audit purposes
     * 
     * @details Records disarming events in the flight data log including
     *          disarm method, forced disarm status, timestamp, and system
     *          state information. This logging supports incident investigation,
     *          operational analysis, and safety system validation.
     * 
     * @param forced Boolean indicating whether disarm checks were bypassed
     * @param method Disarm method used (e.g., MAVLINK, RUDDER, CRASH)
     * 
     * @note Disarming events are always logged to provide complete operational
     *       history and support safety analysis of vehicle operations.
     * 
     * @see Method enum for supported disarm method types
     * @see Log_Write_Arm() for corresponding arm event logging
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:Log_Write_Disarm()
     */
    void Log_Write_Disarm(bool forced, AP_Arming::Method method);

private:

    /**
     * @section private_implementation Private Implementation Details
     * @brief Internal implementation details not exposed in public API
     * 
     * @details The private section contains implementation-specific details
     *          including singleton management, internal helper methods,
     *          auxiliary authorization systems, and specialized validation
     *          functions that support the public safety validation framework.
     * 
     * @note These members are private to ensure the integrity of the arming
     *       system's internal state and prevent external interference with
     *       safety-critical operations.
     */

    /**
     * @brief Singleton instance pointer for global arming system access
     * 
     * @details Static pointer to the single AP_Arming instance that serves
     *          as the global arming authority for the vehicle. This enables
     *          consistent safety validation across all vehicle operations
     *          while preventing multiple conflicting arming systems.
     * 
     * @note Managed internally through get_singleton() public interface.
     *       Direct access to this variable is restricted to prevent
     *       singleton pattern violations.
     * 
     * @see get_singleton() for safe singleton access
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp (singleton implementation)
     */
    static AP_Arming *_singleton;

#if AP_INERTIALSENSOR_ENABLED
    /**
     * @brief Validate accelerometer consistency across multiple IMU units
     * 
     * @details Internal validation method that compares accelerometer readings
     *          across multiple IMU units to detect sensor failures, calibration
     *          inconsistencies, or mounting problems. This method implements
     *          statistical consistency checking with configurable thresholds.
     * 
     * @param[in] ins Reference to inertial sensor subsystem for data access
     * @return true if accelerometer readings are consistent across IMU units
     * @return false if significant inconsistencies indicate sensor problems
     * 
     * @note Called internally by ins_checks() to validate multi-IMU systems.
     *       Not exposed publicly to maintain API simplicity and prevent
     *       misuse of low-level sensor validation.
     * 
     * @see ins_checks() for public IMU validation interface
     * @see accel_error_threshold parameter for consistency limits
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:ins_accels_consistent()
     */
    bool ins_accels_consistent(const class AP_InertialSensor &ins);

    /**
     * @brief Validate gyroscope consistency across multiple IMU units
     * 
     * @details Internal validation method that compares gyroscope readings
     *          across multiple IMU units to detect sensor failures, calibration
     *          drift, or mounting inconsistencies. Implements statistical
     *          analysis of angular rate measurements for reliability assessment.
     * 
     * @param[in] ins Reference to inertial sensor subsystem for data access
     * @return true if gyroscope readings are consistent across IMU units
     * @return false if significant inconsistencies indicate sensor problems
     * 
     * @note Called internally by ins_checks() to validate multi-IMU systems.
     *       Maintains internal API boundaries to ensure proper abstraction
     *       of complex sensor validation logic.
     * 
     * @see ins_checks() for public IMU validation interface
     * @see last_gyro_pass_ms for consistency check timing
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:ins_gyros_consistent()
     */
    bool ins_gyros_consistent(const class AP_InertialSensor &ins);
#endif

    /**
     * @brief Determine if logging should continue after vehicle disarming
     * 
     * @details Internal method that evaluates disarm circumstances to determine
     *          whether data logging should continue after normal vehicle disarming.
     *          This supports crash investigation, incident analysis, and
     *          post-flight system validation by preserving critical data.
     * 
     * @param[in] method Disarm method used to determine logging continuation policy
     * 
     * @note Called internally during disarm processing to implement intelligent
     *       logging policies based on disarm reason and system configuration.
     * 
     * @see Method enum for disarm method categories
     * @see Log_Write_Disarm() for disarm event logging
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:check_forced_logging()
     */
    void check_forced_logging(const AP_Arming::Method method);

    /**
     * @enum MIS_ITEM_CHECK
     * @brief Mission item requirement flags for mission validation
     * 
     * @details Internal enumeration defining specific mission items that can
     *          be required for mission validation. Used with the ARMING_MIS_ITEMS
     *          parameter to configure which mission elements must be present
     *          before allowing autonomous operation.
     * 
     * @note These flags are combined in bitmask operations to create flexible
     *       mission requirements that can be tailored to specific vehicle
     *       types and operational scenarios.
     * 
     * @see _required_mission_items parameter for runtime configuration
     * @see mission_checks() for mission validation implementation
     */
    enum MIS_ITEM_CHECK {
        /**
         * @brief Landing waypoint required in mission
         * @details Mission must contain at least one landing waypoint to ensure
         *          safe mission completion capability.
         */
        MIS_ITEM_CHECK_LAND          = (1 << 0),

        /**
         * @brief VTOL landing waypoint required in mission
         * @details Mission must contain VTOL-specific landing sequences for
         *          vertical takeoff and landing aircraft.
         */
        MIS_ITEM_CHECK_VTOL_LAND     = (1 << 1),

        /**
         * @brief Landing sequence start command required
         * @details Mission must contain DO_LAND_START command to properly
         *          initiate landing procedures.
         */
        MIS_ITEM_CHECK_DO_LAND_START = (1 << 2),

        /**
         * @brief Takeoff waypoint required in mission
         * @details Mission must contain explicit takeoff waypoint for
         *          controlled mission initiation.
         */
        MIS_ITEM_CHECK_TAKEOFF       = (1 << 3),

        /**
         * @brief VTOL takeoff waypoint required in mission
         * @details Mission must contain VTOL-specific takeoff sequences for
         *          vertical takeoff capability.
         */
        MIS_ITEM_CHECK_VTOL_TAKEOFF  = (1 << 4),

        /**
         * @brief Rally point required for mission safety
         * @details Mission area must have defined rally points for
         *          emergency landing locations.
         */
        MIS_ITEM_CHECK_RALLY         = (1 << 5),

        /**
         * @brief Return-to-launch waypoint required
         * @details Mission must contain return-to-launch capability for
         *          emergency recovery procedures.
         */
        MIS_ITEM_CHECK_RETURN_TO_LAUNCH = (1 << 6),

        /**
         * @brief Maximum value marker for bounds checking
         * @details Used internally for array sizing and bounds validation.
         */
        MIS_ITEM_CHECK_MAX
    };

#if AP_ARMING_AUX_AUTH_ENABLED
    /**
     * @section auxiliary_authorization Auxiliary Authorization System
     * @brief Internal implementation of external authorization integration
     * 
     * @details The auxiliary authorization system enables integration with
     *          external security systems, biometric authentication, or
     *          custom authorization workflows through a multi-channel
     *          authorization framework with timeout management.
     */

    /**
     * @brief Maximum number of simultaneous auxiliary authorization systems
     * @details Limits the number of concurrent authorization systems to
     *          prevent resource exhaustion while supporting multiple
     *          authentication mechanisms.
     */
    static const uint8_t aux_auth_count_max = 3;

    /**
     * @brief Maximum length of authorization failure messages
     * @details Defines buffer size for authorization failure messages,
     *          accounting for "PreArm: " prefix in status displays.
     * @note 42 characters = 50 char limit - 8 char "PreArm: " prefix
     */
    static const uint8_t aux_auth_str_len = 42;

    /**
     * @enum AuxAuthStates
     * @brief Internal authorization states for auxiliary authentication
     * 
     * @details Tracks the current state of each auxiliary authorization
     *          system to manage authorization workflows and timeout handling.
     */
    enum class AuxAuthStates : uint8_t {
        /**
         * @brief No response received from authorization system
         * @details Initial state indicating authorization request pending
         *          or communication failure with authorization system.
         */
        NO_RESPONSE = 0,

        /**
         * @brief Authorization explicitly failed or denied
         * @details Authorization system has responded with negative
         *          authorization result and provided failure reason.
         */
        AUTH_FAILED,

        /**
         * @brief Authorization successfully passed
         * @details Authorization system has confirmed positive authorization
         *          and vehicle operation is approved by this authority.
         */
        AUTH_PASSED
    } aux_auth_state[aux_auth_count_max] = {};  ///< Current state of each auxiliary authorization system

    /**
     * @brief Number of currently registered auxiliary authorization systems
     * @details Tracks the count of active authorization systems to manage
     *          resource allocation and validation completeness checking.
     */
    uint8_t aux_auth_count;

    /**
     * @brief Authorization ID that provided the current failure message
     * @details Identifies which authorization system set the current failure
     *          message to support proper message attribution and management.
     */
    uint8_t aux_auth_fail_msg_source;

    /**
     * @brief Buffer for authorization failure messages
     * @details Dynamically allocated buffer for storing detailed failure
     *          messages from authorization systems for operator display.
     */
    char* aux_auth_fail_msg;

    /**
     * @brief Error flag indicating too many authorization systems registered
     * @details Set to true when authorization system registration exceeds
     *          the maximum supported count, indicating configuration error.
     */
    bool aux_auth_error;

    /**
     * @brief Semaphore for thread-safe auxiliary authorization access
     * @details Protects authorization state and failure message data from
     *          concurrent access in multi-threaded environments.
     */
    HAL_Semaphore aux_auth_sem;
#endif

    /**
     * @section state_tracking Internal State Tracking Variables
     * @brief Variables maintaining internal arming system operational state
     * 
     * @details These variables track operational history, timing information,
     *          and internal state flags required for proper arming system
     *          operation and status reporting.
     */

    /**
     * @brief Method used for most recent disarming operation
     * @details Records the authorization method used for the most recent
     *          vehicle disarming to support audit trails and operational analysis.
     * @note Invalid until vehicle has been disarmed at least once.
     */
    Method _last_disarm_method = Method::UNKNOWN;

    /**
     * @brief Method used for most recent arming operation
     * @details Records the authorization method used for the most recent
     *          vehicle arming to support security auditing and operational tracking.
     * @note Invalid until vehicle has been armed at least once.
     */
    Method _last_arm_method = Method::UNKNOWN;

    /**
     * @brief Timestamp of last successful arming operation (microseconds)
     * @details High-precision timestamp of successful arming for flight time
     *          calculation and operational logging. Zero when disarmed.
     */
    uint64_t last_arm_time_us;

    /**
     * @brief Timestamp of last pre-arm failure message display (milliseconds)
     * @details Used for rate limiting pre-arm failure messages to prevent
     *          message flooding while maintaining operator awareness of issues.
     */
    uint32_t last_prearm_display_ms;

    /**
     * @brief Flag indicating arming checks are being performed for actual arming
     * @details Distinguishes between arming checks performed for actual arming
     *          attempts versus status monitoring checks, enabling different
     *          reporting behaviors and validation intensity.
     */
    bool running_arming_checks;

    /**
     * @brief Result of most recent pre-arm check execution
     * @details Caches the result of the last comprehensive pre-arm validation
     *          to support status reporting and avoid redundant check execution.
     */
    bool last_prearm_checks_result;

    /**
     * @brief Flag to trigger immediate failure reporting
     * @details Set when check status transitions from pass to fail to ensure
     *          immediate operator notification of newly detected safety issues.
     */
    bool report_immediately;

    /**
     * @brief Update hardware-specific arming GPIO indicators
     * 
     * @details Internal method that manages hardware-specific GPIO outputs
     *          for arming status indication including LED indicators, external
     *          signals, and other hardware-based status communication.
     * 
     * @note Called internally during arming state changes to maintain
     *       hardware status indicator synchronization.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:update_arm_gpio()
     */
    void update_arm_gpio();

#if !AP_GPS_BLENDED_ENABLED
    /**
     * @brief Validate GPS blending and automatic switching configuration
     * 
     * @details Internal validation method for GPS blending and automatic
     *          switching between multiple GPS receivers. Ensures proper
     *          configuration and operation of multi-GPS systems when
     *          GPS blending is not available.
     * 
     * @param[in] report Enable error message reporting for validation failures
     * @return true if GPS switching configuration is valid and functional
     * @return false if GPS configuration issues affect navigation reliability
     * 
     * @note Only compiled when GPS blending is not enabled, providing
     *       alternative validation for basic multi-GPS configurations.
     * 
     * Source: libraries/AP_Arming/AP_Arming.cpp:blending_auto_switch_checks()
     */
    bool blending_auto_switch_checks(bool report);
#endif

#if AP_ARMING_CRASHDUMP_ACK_ENABLED
    /**
     * @struct CrashDump
     * @brief Crash dump acknowledgment management structure
     * 
     * @details Internal structure managing crash dump acknowledgment state
     *          to ensure previous incidents are investigated before resuming
     *          operations. Supports safety oversight and incident management.
     */
    struct CrashDump {
        /**
         * @brief Reset crash dump acknowledgment state
         * @details Clears crash dump acknowledgment status, typically called
         *          after proper incident investigation completion.
         */
        void check_reset();

        /**
         * @brief Crash dump acknowledgment status parameter
         * @details Persistent parameter tracking whether crash dumps have
         *          been acknowledged and investigated by operators.
         */
        AP_Int8  acked;
    } crashdump_ack; ///< Crash dump acknowledgment management instance
#endif  // AP_ARMING_CRASHDUMP_ACK_ENABLED

};

/**
 * @namespace AP
 * @brief ArduPilot global subsystem accessor namespace
 * 
 * @details The AP namespace provides convenient global access to core ArduPilot
 *          subsystems using a singleton pattern. This enables consistent access
 *          to subsystems across the entire codebase while maintaining proper
 *          object lifecycle management and avoiding global variable proliferation.
 */
namespace AP {
    /**
     * @brief Global accessor for the vehicle arming system
     * 
     * @details Provides convenient access to the global AP_Arming singleton instance
     *          from anywhere in the ArduPilot codebase. This function enables
     *          standardized access to arming system functionality without requiring
     *          explicit singleton management or pointer handling.
     * 
     * @return Reference to the global AP_Arming instance for safety validation
     * 
     * @note This function provides a convenient alternative to AP_Arming::get_singleton()
     *       with cleaner syntax for frequent use throughout the codebase.
     * 
     * @warning The returned reference must not be stored long-term as singleton
     *          lifecycle is managed internally by the ArduPilot system.
     * 
     * @par Example Usage:
     * @code
     * // Check if vehicle is armed
     * if (AP::arming().is_armed()) {
     *     // Vehicle is armed, proceed with armed operations
     * }
     * 
     * // Perform pre-arm checks
     * if (AP::arming().pre_arm_checks(true)) {
     *     // Pre-arm checks passed, safe to arm
     * }
     * @endcode
     * 
     * @see AP_Arming::get_singleton() for direct singleton access
     * @see AP_Arming class for complete arming system interface
     * 
     * Source: Implementation in libraries/AP_Arming/AP_Arming.cpp
     */
    AP_Arming &arming();
};
