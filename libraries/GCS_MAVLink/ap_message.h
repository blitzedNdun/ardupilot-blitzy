/**
 * @file ap_message.h
 * @brief ArduPilot MAVLink Message Type Definitions and Routing Framework
 * 
 * @details This header defines the comprehensive enumeration of MAVLink message types
 *          used throughout the ArduPilot Ground Control Station (GCS) communication
 *          system. These message identifiers serve as the foundation for telemetry
 *          streaming, command processing, and real-time vehicle state reporting.
 * 
 * @section Message_Architecture Message Architecture Overview
 * 
 * The ArduPilot MAVLink messaging system is built around a priority-based streaming
 * architecture that ensures critical flight data is transmitted reliably while
 * managing bandwidth constraints across diverse communication links. Each message
 * type defined in this enumeration corresponds to a specific MAVLink message format
 * with predetermined priority levels and transmission characteristics.
 * 
 * @section Message_Categories Message Categories
 * 
 * Messages are organized into the following functional categories:
 * - **Critical Safety Messages**: Heartbeat, system status, failsafe states
 * - **Flight Control Data**: Attitude, position, navigation controller output
 * - **Sensor Telemetry**: IMU, GPS, barometer, compass, rangefinder data
 * - **Mission Management**: Waypoint requests, mission status, fence information
 * - **Vehicle Subsystems**: Camera, gimbal, ESC, battery, generator status
 * - **Diagnostic Information**: System health, performance metrics, calibration data
 * 
 * @section Routing_Patterns Message Routing and Priority Patterns
 * 
 * The GCS message routing system implements adaptive rate control based on:
 * - Link capacity and available bandwidth
 * - Message priority levels (Critical > High > Normal > Low)
 * - Destination endpoint capabilities
 * - Real-time system performance constraints
 * 
 * @warning Critical Design Constraint: To ensure we never block on sending MAVLink
 *          messages, please keep each MSG_ identifier mapped to a single MAVLink 
 *          message. If multiple messages are needed for the same data stream,
 *          create new MSG_ IDs rather than combining messages.
 * 
 * @note This enumeration is used extensively by the GCS_MAVLink subsystem for
 *       message scheduling, priority management, and telemetry stream configuration.
 *       Modifications to this enum require careful consideration of existing
 *       stream definitions and ground control station compatibility.
 * 
 * @see GCS_MAVLink.h for message handling implementation
 * @see GCS_Common.cpp for message routing and scheduling logic
 * 
 * @author ArduPilot Development Team
 * @version Compatible with MAVLink 2.0 protocol specification
 * @since ArduPilot 3.0
 */

#pragma once

#include "GCS_config.h"

#include <AP_AHRS/AP_AHRS_config.h>
#include <AP_Terrain/AP_Terrain_config.h>

/**
 * @brief ArduPilot MAVLink Message Type Enumeration
 * 
 * @details This enumeration defines all MAVLink message types supported by the
 *          ArduPilot GCS communication subsystem. Each identifier maps to a
 *          specific MAVLink message format and carries associated metadata
 *          including priority level, update rate, and routing information.
 * 
 * @section Message_Prioritization Message Priority Levels
 * 
 * Messages are implicitly prioritized based on their safety criticality:
 * - **Priority 1 (Critical)**: Safety-critical messages that must be transmitted
 *   immediately (heartbeat, system status, failsafe notifications)
 * - **Priority 2 (High)**: Flight control data essential for vehicle monitoring
 *   (attitude, position, navigation state)
 * - **Priority 3 (Normal)**: Sensor telemetry and subsystem status information
 * - **Priority 4 (Low)**: Diagnostic and configuration data
 * 
 * @section Update_Rates Typical Update Rates
 * 
 * Standard message transmission rates (configurable per stream):
 * - Critical messages: 1-4 Hz continuous
 * - Flight control: 2-50 Hz depending on flight phase
 * - Sensor data: 1-25 Hz based on sensor characteristics
 * - Diagnostic: 0.1-2 Hz for system monitoring
 * 
 * @section Conditional_Compilation Conditional Message Support
 * 
 * Many message types are conditionally compiled based on:
 * - Feature availability (AP_AHRS_ENABLED, AP_TERRAIN_AVAILABLE)
 * - Hardware capabilities (sensor presence, actuator types)
 * - Memory constraints (embedded vs companion computer deployments)
 * 
 * @warning The ordering of this enumeration affects message scheduling priority
 *          in some implementations. Critical messages should appear first.
 * 
 * @note This enumeration uses uint8_t to minimize memory footprint while
 *       supporting up to 255 distinct message types.
 * 
 * @see GCS_send_message() for message transmission implementation
 * @see MAVLink 2.0 specification for detailed message format definitions
 */
enum ap_message : uint8_t {
    // ========================================================================
    // CRITICAL SAFETY MESSAGES - Priority 1 (Must be transmitted immediately)
    // ========================================================================
    
    /**
     * @brief System heartbeat and operational status indicator
     * 
     * @details The heartbeat message serves as the primary system alive indicator
     *          and operational status beacon. This message is transmitted at regular
     *          intervals (typically 1-4Hz) to inform ground control stations and
     *          other systems that the autopilot is operational and responsive.
     * 
     * MAVLink Message: HEARTBEAT (#0)
     * Priority Level: Critical (Priority 1)
     * Typical Rate: 1-4 Hz continuous
     * 
     * @warning This is the most critical message in the MAVLink protocol. Loss of
     *          heartbeat messages for more than 5 seconds typically triggers GCS
     *          failsafe procedures and communication loss warnings.
     * 
     * @note Contains vehicle type, autopilot type, system mode, custom mode,
     *       and system status information essential for ground station integration.
     * 
     * @see MAVLink HEARTBEAT message specification
     * @see GCS failsafe implementation in failsafe.cpp
     */
    MSG_HEARTBEAT,
#if AP_AHRS_ENABLED
    // ========================================================================
    // ATTITUDE AND NAVIGATION MESSAGES - Priority 2 (High importance)
    // ========================================================================
    
    /**
     * @brief Attitude and Heading Reference System (AHRS) data
     * 
     * @details Primary AHRS solution providing vehicle attitude estimation from
     *          the Extended Kalman Filter (EKF). Contains roll, pitch, yaw angles
     *          and their derivatives for flight control monitoring.
     * 
     * MAVLink Message: AHRS (#163)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-25 Hz during flight
     * 
     * @warning Critical for flight control monitoring. Contains primary attitude
     *          reference used by ground control stations for artificial horizon
     *          display and attitude-based alerting systems.
     * 
     * @note This is the legacy AHRS message. Modern implementations should
     *       prefer MSG_ATTITUDE or MSG_ATTITUDE_QUATERNION for standardization.
     */
    MSG_AHRS,
    
    /**
     * @brief Secondary AHRS solution for redundancy
     * 
     * @details Backup AHRS data stream providing redundant attitude estimation
     *          for systems configured with multiple EKF instances or backup
     *          attitude sources.
     * 
     * MAVLink Message: AHRS2 (#178)
     * Priority Level: High (Priority 2)
     * Typical Rate: 5-10 Hz when redundancy enabled
     * 
     * @note Only transmitted when secondary AHRS sources are available and
     *       configured. Provides fault tolerance for attitude estimation systems.
     */
    MSG_AHRS2,
    
    /**
     * @brief Vehicle attitude in Euler angles
     * 
     * @details Standard MAVLink attitude message containing roll, pitch, and yaw
     *          angles in radians, plus angular velocities. This is the primary
     *          attitude message for ground control station displays.
     * 
     * MAVLink Message: ATTITUDE (#30)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz based on flight phase
     * 
     * @warning Essential for pilot situational awareness. Used by ground control
     *          stations for artificial horizon, attitude indicator, and flight
     *          director displays.
     * 
     * @note Contains roll/pitch/yaw in radians and rollspeed/pitchspeed/yawspeed
     *       in rad/s. Euler angle representation can suffer from gimbal lock
     *       at extreme attitudes.
     * 
     * @see MSG_ATTITUDE_QUATERNION for gimbal-lock-free representation
     */
    MSG_ATTITUDE,
    
    /**
     * @brief Vehicle attitude in quaternion representation
     * 
     * @details Quaternion-based attitude message providing gimbal-lock-free
     *          attitude representation. Preferred for high-precision applications
     *          and systems operating at extreme attitudes.
     * 
     * MAVLink Message: ATTITUDE_QUATERNION (#31)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz for precision applications
     * 
     * @note Quaternion representation (q1, q2, q3, q4) provides mathematically
     *       robust attitude encoding without singularities. Essential for
     *       aerobatic flight and high-precision gimbal control.
     * 
     * @see MSG_ATTITUDE for Euler angle representation (may be easier to understand)
     */
    MSG_ATTITUDE_QUATERNION,
    
    /**
     * @brief Vehicle global position and navigation state
     * 
     * @details Current vehicle position in global coordinates (latitude, longitude,
     *          altitude) with associated navigation status and accuracy metrics.
     *          Essential for mission monitoring and geofencing systems.
     * 
     * MAVLink Message: GLOBAL_POSITION_INT (#33)
     * Priority Level: High (Priority 2)
     * Typical Rate: 2-10 Hz depending on GPS update rate
     * 
     * @warning Critical for mission monitoring, geofencing, and return-to-launch
     *          functionality. Position accuracy directly affects autonomous
     *          navigation safety margins.
     * 
     * @note Contains global coordinates, relative altitude, and ground speed.
     *       Position accuracy depends on GPS constellation and correction sources
     *       (standard GPS: 2-5m, RTK: <10cm).
     */
    MSG_LOCATION,
    
    /**
     * @brief Vehicle Flight Recorder (VFR) Heads-Up Display data
     * 
     * @details Consolidated flight parameters optimized for heads-up display
     *          presentation including airspeed, ground speed, climb rate, and
     *          throttle percentage. Designed for pilot-friendly data presentation.
     * 
     * MAVLink Message: VFR_HUD (#74)
     * Priority Level: High (Priority 2)
     * Typical Rate: 5-10 Hz for cockpit displays
     * 
     * @note Provides essential flight parameters in easily digestible format
     *       for both manned and unmanned aircraft operations. Includes units
     *       appropriate for aviation displays (knots, feet/min, etc.).
     */
    MSG_VFR_HUD,
#endif
    // ========================================================================
    // SYSTEM STATUS AND HEALTH MESSAGES - Priority 1-2 (Critical to High)
    // ========================================================================
    
    /**
     * @brief System status and health monitoring data
     * 
     * @details Comprehensive system health report including sensor status,
     *          communication health, CPU load, battery state, and actuator
     *          functionality. Essential for pre-flight checks and flight safety.
     * 
     * MAVLink Message: SYS_STATUS (#1)
     * Priority Level: Critical (Priority 1)
     * Typical Rate: 1-4 Hz continuous
     * 
     * @warning Contains critical safety information including sensor health flags,
     *          battery voltage/current, and system error states. Sensor failures
     *          reported through this message may trigger automatic failsafe actions.
     * 
     * @note Sensor health is reported via bitmask fields covering GPS, gyro,
     *       accelerometer, magnetometer, barometer, and other critical sensors.
     *       CPU load reporting helps identify performance bottlenecks.
     * 
     * @see Pre-arm check implementation for sensor health validation
     */
    MSG_SYS_STATUS,
    
    /**
     * @brief Detailed power system status and metrics
     * 
     * @details Extended power system information including individual battery
     *          cell voltages, power module temperature, and advanced battery
     *          management system data when available.
     * 
     * MAVLink Message: POWER_STATUS (#125)
     * Priority Level: High (Priority 2)
     * Typical Rate: 1-5 Hz depending on battery system complexity
     * 
     * @warning Power system health is critical for flight safety. Low voltage
     *          conditions reported through this message trigger battery failsafe
     *          actions including forced return-to-launch or emergency landing.
     * 
     * @note Provides detailed power analytics beyond basic SYS_STATUS battery
     *       reporting. Essential for monitoring multi-cell LiPo batteries and
     *       advanced power management systems.
     */
    MSG_POWER_STATUS,
    
    /**
     * @brief System memory utilization and performance metrics
     * 
     * @details Memory usage statistics including heap utilization, stack high
     *          water marks, and available free memory. Critical for system
     *          performance monitoring and memory leak detection.
     * 
     * MAVLink Message: MEMINFO (#152)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 0.5-2 Hz for system monitoring
     * 
     * @note Essential for embedded system health monitoring. Memory exhaustion
     *       can lead to system instability and flight control degradation.
     *       Particularly important on resource-constrained flight controllers.
     * 
     * @warning Low memory conditions may trigger feature reduction or emergency
     *         procedures to maintain flight control stability.
     */
    MSG_MEMINFO,
    // ========================================================================
    // NAVIGATION AND CONTROL MESSAGES - Priority 2 (High importance)
    // ========================================================================
    
    /**
     * @brief Navigation controller output and guidance commands
     * 
     * @details Current navigation controller outputs including desired roll,
     *          pitch, and throttle commands from the autonomous navigation
     *          system. Essential for monitoring autonomous flight behavior.
     * 
     * MAVLink Message: NAV_CONTROLLER_OUTPUT (#62)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-25 Hz during autonomous flight
     * 
     * @warning Critical for monitoring autonomous navigation performance and
     *          detecting navigation system malfunctions. Excessive control
     *          outputs may indicate navigation system problems or external
     *          disturbances requiring intervention.
     * 
     * @note Contains nav_roll, nav_pitch, nav_bearing, target_bearing, wp_dist,
     *       alt_error, aspd_error, and xtrack_error. Essential for diagnosing
     *       waypoint navigation accuracy and control system performance.
     * 
     * @see Navigation controller implementations in AC_WPNav and APM_Control
     */
    MSG_NAV_CONTROLLER_OUTPUT,
    
    /**
     * @brief Active waypoint and mission progress information
     * 
     * @details Currently active waypoint number and mission execution status.
     *          Provides mission progress tracking and waypoint sequencing
     *          information for ground control station displays.
     * 
     * MAVLink Message: MISSION_CURRENT (#42)
     * Priority Level: High (Priority 2)
     * Typical Rate: 1-5 Hz during mission execution
     * 
     * @note Essential for mission monitoring and progress tracking. Waypoint
     *       numbers correspond to mission items uploaded via mission protocol.
     *       Changes in current waypoint indicate mission progression.
     * 
     * @see Mission planning protocol for waypoint definition and upload
     */
    MSG_CURRENT_WAYPOINT,
    // ========================================================================
    // ACTUATOR AND CONTROL INPUT MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Raw servo and motor output commands
     * 
     * @details Current PWM output values sent to servos, motors, and other
     *          actuators. Critical for monitoring control surface positions
     *          and motor throttle commands during flight operations.
     * 
     * MAVLink Message: SERVO_OUTPUT_RAW (#36)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz during active control
     * 
     * @warning Essential for diagnosing actuator problems and control system
     *          performance. Unexpected actuator outputs may indicate control
     *          system malfunctions or mechanical failures requiring immediate
     *          attention.
     * 
     * @note Contains PWM values for up to 16 servo/motor outputs (typically
     *       1000-2000 microseconds). Port assignment depends on vehicle type
     *       and configuration (motors, ailerons, elevator, rudder, etc.).
     * 
     * @see Motor mixing algorithms and servo configuration parameters
     */
    MSG_SERVO_OUTPUT_RAW,
    
    /**
     * @brief Processed RC receiver channel data
     * 
     * @details Scaled and processed radio control input values after applying
     *          trim, deadzone, and scaling parameters. Represents pilot input
     *          commands in standardized format for ground station display.
     * 
     * MAVLink Message: RC_CHANNELS (#65)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 5-25 Hz when RC active
     * 
     * @note Contains up to 18 RC channels with values typically ranging from
     *       1000-2000 (PWM microseconds) or percentage values. Channel mapping
     *       depends on transmitter configuration and vehicle type.
     * 
     * @see RC calibration procedures and channel mapping configuration
     */
    MSG_RC_CHANNELS,
    
    /**
     * @brief Raw unprocessed RC receiver channel data
     * 
     * @details Raw PWM values directly from RC receiver before processing,
     *          scaling, or trim application. Used for RC system diagnostics
     *          and receiver signal quality assessment.
     * 
     * MAVLink Message: RC_CHANNELS_RAW (#35)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 5-25 Hz during RC diagnostics
     * 
     * @warning Useful for diagnosing RC receiver problems, signal interference,
     *          or calibration issues. Significant differences between raw and
     *          processed values may indicate configuration problems.
     * 
     * @note Raw values typically range from 900-2100 microseconds depending
     *       on transmitter and receiver specifications. Essential for RC
     *       system troubleshooting and initial setup procedures.
     */
    MSG_RC_CHANNELS_RAW,
    // ========================================================================
    // INERTIAL MEASUREMENT UNIT (IMU) MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Raw inertial measurement unit sensor data
     * 
     * @details Unfiltered accelerometer, gyroscope, and magnetometer readings
     *          directly from primary IMU sensor. Contains raw sensor counts
     *          and timestamps for high-frequency analysis and vibration monitoring.
     * 
     * MAVLink Message: RAW_IMU (#27)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 10-100 Hz for sensor diagnostics
     * 
     * @note Raw sensor values in native units (typically ADC counts or
     *       sensor-specific scaling). Essential for vibration analysis,
     *       sensor calibration, and detecting mechanical issues affecting
     *       the IMU mounting or vehicle structure.
     * 
     * @warning High-frequency vibration patterns visible in raw IMU data
     *          can indicate mechanical problems that may affect flight
     *          performance and attitude estimation accuracy.
     */
    MSG_RAW_IMU,
    
    /**
     * @brief Scaled and calibrated primary IMU data
     * 
     * @details Processed accelerometer and gyroscope data from the primary IMU
     *          after applying calibration, temperature compensation, and unit
     *          conversion. Standard reference for attitude and navigation systems.
     * 
     * MAVLink Message: SCALED_IMU (#26)
     * Priority Level: High (Priority 2)
     * Typical Rate: 25-100 Hz for primary sensor monitoring
     * 
     * @warning Primary IMU data is critical for flight control system operation.
     *          Sensor failures or excessive noise in this data stream can lead
     *          to attitude estimation errors and flight control instability.
     * 
     * @note Accelerometer values in m/s² and gyroscope values in rad/s.
     *       This is the primary IMU data used by the Extended Kalman Filter
     *       for attitude and navigation state estimation.
     * 
     * @see EKF sensor fusion implementation for usage in navigation system
     */
    MSG_SCALED_IMU,
    
    /**
     * @brief Scaled secondary IMU data for redundancy
     * 
     * @details Processed data from secondary (backup) IMU sensor providing
     *          redundant inertial measurements for improved reliability and
     *          fault tolerance in critical flight applications.
     * 
     * MAVLink Message: SCALED_IMU2 (#116)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz when secondary IMU configured
     * 
     * @note Secondary IMU provides backup inertial measurements for systems
     *       requiring high reliability. Dual IMU configurations enable
     *       sensor cross-checking and automatic failover capabilities.
     * 
     * @warning Significant disagreement between primary and secondary IMU
     *          readings may indicate sensor failure or mounting issues
     *          requiring immediate attention.
     */
    MSG_SCALED_IMU2,
    
    /**
     * @brief Scaled tertiary IMU data for triple redundancy
     * 
     * @details Processed data from third IMU sensor in triple-redundant
     *          configurations. Provides maximum fault tolerance for
     *          safety-critical applications requiring voting algorithms.
     * 
     * MAVLink Message: SCALED_IMU3 (#129)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 10-25 Hz when tertiary IMU configured
     * 
     * @note Triple IMU configurations enable voting algorithms and
     *       majority-rule sensor selection for maximum reliability.
     *       Common in commercial and safety-critical applications.
     */
    MSG_SCALED_IMU3,
    // ========================================================================
    // BAROMETER AND PRESSURE SENSOR MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Primary barometer and pressure sensor data
     * 
     * @details Atmospheric pressure measurement and derived altitude from the
     *          primary barometer sensor. Essential for altitude control and
     *          vertical navigation in GPS-denied environments.
     * 
     * MAVLink Message: SCALED_PRESSURE (#29)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-25 Hz for altitude control
     * 
     * @warning Critical for altitude holding and vertical navigation. Barometer
     *          failures can significantly impact altitude control accuracy and
     *          may trigger altitude-related failsafe procedures.
     * 
     * @note Contains absolute pressure (mbar), differential pressure (if
     *       available), and temperature. Pressure altitude is calculated
     *       using standard atmospheric model (1013.25 mbar at sea level).
     * 
     * @see Altitude control algorithms and pressure-based navigation
     */
    MSG_SCALED_PRESSURE,
    
    /**
     * @brief Secondary barometer data for redundancy
     * 
     * @details Atmospheric pressure measurement from backup barometer sensor
     *          providing redundant altitude reference for improved reliability
     *          and cross-validation of primary pressure measurements.
     * 
     * MAVLink Message: SCALED_PRESSURE2 (#137)
     * Priority Level: High (Priority 2)
     * Typical Rate: 5-25 Hz when secondary barometer configured
     * 
     * @note Dual barometer configurations provide backup altitude reference
     *       and enable detection of pressure sensor malfunctions through
     *       cross-comparison of readings.
     * 
     * @warning Significant pressure differences between sensors may indicate
     *          sensor failure, blocked pressure ports, or temperature effects
     *          requiring calibration or hardware inspection.
     */
    MSG_SCALED_PRESSURE2,
    
    /**
     * @brief Tertiary barometer data for triple redundancy
     * 
     * @details Atmospheric pressure measurement from third barometer sensor
     *          in triple-redundant configurations for maximum altitude
     *          measurement reliability in safety-critical applications.
     * 
     * MAVLink Message: SCALED_PRESSURE3 (#143)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 5-15 Hz when tertiary barometer configured
     * 
     * @note Triple barometer configurations enable voting algorithms for
     *       altitude determination and improved fault tolerance in
     *       commercial or safety-critical applications.
     */
    MSG_SCALED_PRESSURE3,
    // ========================================================================
    // GPS AND POSITIONING MESSAGES - Priority 1-2 (Critical to High)
    // ========================================================================
    
    /**
     * @brief Primary GPS receiver raw positioning data
     * 
     * @details Raw GNSS positioning information from the primary GPS receiver
     *          including coordinates, accuracy metrics, satellite count, and
     *          fix type. Fundamental data for all autonomous navigation functions.
     * 
     * MAVLink Message: GPS_RAW_INT (#24)
     * Priority Level: Critical (Priority 1)
     * Typical Rate: 5-25 Hz depending on GPS receiver update rate
     * 
     * @warning GPS data is absolutely critical for autonomous navigation, RTL,
     *          and mission execution. GPS failures or poor accuracy can lead to
     *          navigation errors, geofence violations, and unsafe flight behavior.
     * 
     * @note Contains latitude/longitude (1e7 scaled), altitude (mm), GPS fix type,
     *       satellite count, and accuracy metrics (HDOP, VDOP). Fix types include:
     *       NO_GPS=0, NO_FIX=1, 2D_FIX=2, 3D_FIX=3, DGPS=4, RTK_FLOAT=5, RTK_FIX=6
     * 
     * @see GPS driver implementations and navigation EKF sensor fusion
     */
    MSG_GPS_RAW,
    
    /**
     * @brief Primary GPS RTK (Real-Time Kinematic) positioning data
     * 
     * @details High-precision RTK GPS positioning information providing
     *          centimeter-level accuracy when RTK corrections are available.
     *          Essential for precision applications and survey-grade positioning.
     * 
     * MAVLink Message: GPS_RTK (#127)
     * Priority Level: High (Priority 2)
     * Typical Rate: 5-25 Hz when RTK corrections available
     * 
     * @warning RTK GPS provides sub-10cm positioning accuracy critical for
     *          precision landing, surveying, and close-proximity operations.
     *          Loss of RTK corrections degrades to standard GPS accuracy.
     * 
     * @note Contains RTK baseline length, accuracy estimates, number of satellites
     *       used, and RTK solution status. RTK requires base station corrections
     *       transmitted via radio, NTRIP, or other correction sources.
     * 
     * @see RTK GPS configuration and correction source setup
     */
    MSG_GPS_RTK,
    
    /**
     * @brief Secondary GPS receiver raw positioning data
     * 
     * @details Raw GNSS positioning information from backup GPS receiver
     *          providing redundant positioning capability and improved accuracy
     *          through GPS blending algorithms.
     * 
     * MAVLink Message: GPS2_RAW (#124)
     * Priority Level: High (Priority 2)
     * Typical Rate: 5-25 Hz when secondary GPS configured
     * 
     * @note Dual GPS configurations provide backup positioning and enable
     *       GPS blending for improved accuracy and reliability. GPS switching
     *       occurs automatically based on signal quality and accuracy metrics.
     * 
     * @warning GPS disagreement between receivers may indicate signal interference,
     *          antenna problems, or receiver malfunction requiring investigation.
     */
    MSG_GPS2_RAW,
    
    /**
     * @brief Secondary GPS RTK positioning data
     * 
     * @details High-precision RTK positioning information from backup GPS
     *          receiver providing redundant centimeter-level positioning
     *          capability for maximum precision and reliability.
     * 
     * MAVLink Message: GPS2_RTK (#128)
     * Priority Level: High (Priority 2)
     * Typical Rate: 5-25 Hz when secondary RTK GPS configured
     * 
     * @note Dual RTK GPS configurations provide ultimate positioning redundancy
     *       for safety-critical precision applications. Both receivers can
     *       simultaneously process RTK corrections for maximum reliability.
     */
    MSG_GPS2_RTK,
    // ========================================================================
    // SYSTEM TIMING AND SERVO CONTROL MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief System time synchronization and timing information
     * 
     * @details Current system time in microseconds since Unix epoch and
     *          boot time for time synchronization between autopilot and
     *          ground control stations. Essential for log correlation.
     * 
     * MAVLink Message: SYSTEM_TIME (#2)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-10 Hz for time synchronization
     * 
     * @note Provides time_unix_usec (microseconds since Unix epoch) and
     *       time_boot_ms (milliseconds since system boot). Used for accurate
     *       timestamping of telemetry data and log correlation.
     * 
     * @see Logging system timestamp correlation and data analysis
     */
    MSG_SYSTEM_TIME,
    
    /**
     * @brief Individual servo position commands and feedback
     * 
     * @details Current servo position commands or feedback for individual
     *          servo channels. Used for precise servo control monitoring
     *          and gimbal position feedback systems.
     * 
     * MAVLink Message: SERVO_POSITION_PWM (#36) or custom implementation
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 10-50 Hz for active servo monitoring
     * 
     * @note Typically used for gimbal control, camera pointing, or other
     *       precision servo applications requiring individual channel
     *       monitoring beyond standard servo output arrays.
     */
    MSG_SERVO_OUT,
    // ========================================================================
    // MISSION MANAGEMENT AND PARAMETER MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Mission waypoint request for mission upload/download
     * 
     * @details Request for next mission waypoint during mission upload or
     *          download protocol. Part of the standard MAVLink mission
     *          protocol for transferring mission items between GCS and autopilot.
     * 
     * MAVLink Message: MISSION_REQUEST_INT (#51) or MISSION_REQUEST (#40)
     * Priority Level: High (Priority 2)
     * Typical Rate: On-demand during mission transfer
     * 
     * @warning Mission protocol integrity is critical for autonomous operations.
     *          Corrupted or incomplete mission uploads can lead to unsafe
     *          autonomous behavior or mission execution failures.
     * 
     * @note Part of the mission protocol sequence: MISSION_COUNT, MISSION_REQUEST,
     *       MISSION_ITEM, MISSION_ACK. Ensures reliable mission transfer with
     *       error detection and retry capabilities.
     * 
     * @see Mission planning protocol implementation and waypoint validation
     */
    MSG_NEXT_MISSION_REQUEST_WAYPOINTS,
    
    /**
     * @brief Rally point request for rally point management
     * 
     * @details Request for rally point data during rally point upload or
     *          download operations. Rally points provide alternative safe
     *          landing locations for return-to-launch operations.
     * 
     * MAVLink Message: RALLY_POINT (#175) protocol
     * Priority Level: High (Priority 2)
     * Typical Rate: On-demand during rally point configuration
     * 
     * @note Rally points provide backup landing locations when the original
     *       home position is not suitable for landing. Multiple rally points
     *       can be configured for different operational scenarios.
     * 
     * @warning Rally point locations must be carefully validated to ensure
     *          they provide safe landing areas accessible under all
     *          anticipated flight conditions.
     */
    MSG_NEXT_MISSION_REQUEST_RALLY,
    
    /**
     * @brief Geofence boundary request for fence configuration
     * 
     * @details Request for geofence boundary data during fence upload or
     *          download operations. Geofences provide spatial constraints
     *          for autonomous operations and safety boundary enforcement.
     * 
     * MAVLink Message: FENCE_POINT (#160) protocol
     * Priority Level: High (Priority 2)
     * Typical Rate: On-demand during geofence configuration
     * 
     * @warning Geofence configuration is critical for flight safety and
     *          regulatory compliance. Improper fence setup can either
     *          create unsafe flight conditions or prevent legitimate
     *          flight operations through false boundary violations.
     * 
     * @note Supports both circular and polygon geofences with configurable
     *       violation responses including warning, RTL, or immediate landing.
     *       Essential for maintaining operations within legal boundaries.
     * 
     * @see Geofence implementation and violation handling procedures
     */
    MSG_NEXT_MISSION_REQUEST_FENCE,
    
    /**
     * @brief Parameter request for configuration management
     * 
     * @details Request for next parameter during parameter list download
     *          or individual parameter retrieval. Part of the parameter
     *          protocol for vehicle configuration management.
     * 
     * MAVLink Message: PARAM_REQUEST_LIST (#21) or PARAM_REQUEST_READ (#20)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: On-demand during parameter operations
     * 
     * @note ArduPilot supports 1000+ configurable parameters controlling
     *       all aspects of vehicle behavior. Parameter integrity is
     *       essential for proper vehicle operation and flight safety.
     * 
     * @warning Parameter changes can significantly affect vehicle behavior.
     *          Critical parameters should only be modified by experienced
     *          users who understand their safety implications.
     * 
     * @see Parameter documentation and configuration validation
     */
    MSG_NEXT_PARAM,
    /**
     * @brief Geofence status and violation reporting
     * 
     * @details Current geofence status including breach detection, active
     *          fence boundaries, and violation response actions. Critical
     *          for monitoring spatial constraint compliance.
     * 
     * MAVLink Message: FENCE_STATUS (#162)
     * Priority Level: High (Priority 2)
     * Typical Rate: 1-5 Hz when geofencing active
     * 
     * @warning Geofence violations can trigger automatic safety responses
     *          including forced RTL or emergency landing. Fence status
     *          monitoring is essential for understanding autonomous vehicle
     *          spatial constraint compliance.
     * 
     * @note Reports breach status, breach count, breach type (min/max altitude,
     *       boundary breach), and current breach time. Essential for regulatory
     *       compliance and flight safety monitoring.
     * 
     * @see Geofence configuration and violation response procedures
     */
    MSG_FENCE_STATUS,
    
    // ========================================================================
    // SIMULATION AND HARDWARE STATUS MESSAGES - Priority 3-4 (Normal to Low)
    // ========================================================================
    
    /**
     * @brief Software-In-The-Loop (SITL) simulation state data
     * 
     * @details Current simulation state information including simulated sensor
     *          values, physics model state, and simulation environment parameters.
     *          Used for simulation debugging and validation.
     * 
     * MAVLink Message: SIMSTATE (#164) - ArduPilot custom message
     * Priority Level: Low (Priority 4)
     * Typical Rate: 10-25 Hz during simulation only
     * 
     * @note Only transmitted during SITL simulation operations. Contains
     *       simulated vehicle dynamics, sensor outputs, and environment
     *       parameters for simulation validation and debugging.
     * 
     * @see SITL simulation framework and physics model implementation
     */
    MSG_SIMSTATE,
    
    /**
     * @brief Generic simulation state information
     * 
     * @details Standard MAVLink simulation state message providing basic
     *          simulation status and vehicle dynamics information for
     *          compatibility with external simulation systems.
     * 
     * MAVLink Message: SIM_STATE (#108)
     * Priority Level: Low (Priority 4)
     * Typical Rate: 5-25 Hz during simulation
     * 
     * @note Provides standard simulation interface for integration with
     *       external simulation environments and Ground Control Stations
     *       expecting standard MAVLink simulation messages.
     */
    MSG_SIM_STATE,
    
    /**
     * @brief Hardware status and system health information
     * 
     * @details Detailed hardware status including I2C bus health, SPI
     *          communication status, UART utilization, and other low-level
     *          hardware diagnostic information.
     * 
     * MAVLink Message: HWSTATUS (#165) - ArduPilot custom message
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz for hardware monitoring
     * 
     * @note Essential for diagnosing hardware communication problems,
     *       I2C/SPI bus errors, and peripheral device malfunctions.
     *       Particularly important for troubleshooting sensor connectivity.
     * 
     * @warning Hardware communication errors can lead to sensor failures
     *          and degraded system performance. Regular monitoring helps
     *          identify intermittent hardware problems.
     */
    MSG_HWSTATUS,
    
    /**
     * @brief Wind estimation and atmospheric conditions
     * 
     * @details Estimated wind speed and direction calculated from GPS ground
     *          track, airspeed, and vehicle heading. Important for flight
     *          planning and autonomous navigation in windy conditions.
     * 
     * MAVLink Message: WIND (#168)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz for wind monitoring
     * 
     * @note Wind estimation requires both GPS and airspeed sensor data.
     *       Contains wind speed, direction, and vertical wind component.
     *       Essential for fixed-wing aircraft performance optimization.
     * 
     * @see Wind estimation algorithms and atmospheric navigation
     */
    MSG_WIND,
    // ========================================================================
    // RANGEFINDER AND DISTANCE SENSOR MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
#if AP_MAVLINK_MSG_RANGEFINDER_SENDING_ENABLED
    /**
     * @brief Rangefinder distance measurement data
     * 
     * @details Distance measurements from ultrasonic, laser, or radar rangefinder
     *          sensors. Critical for terrain following, precision landing, and
     *          obstacle avoidance applications.
     * 
     * MAVLink Message: RANGEFINDER (#173) - ArduPilot custom message
     * Priority Level: High (Priority 2)
     * Typical Range: 5-25 Hz depending on sensor update rate
     * 
     * @warning Rangefinder data is critical for low-altitude operations,
     *          precision landing, and obstacle avoidance. Sensor failures
     *          or incorrect readings can lead to ground collisions or
     *          navigation errors in GPS-denied environments.
     * 
     * @note Contains distance measurement, signal quality, and sensor health
     *       information. Multiple rangefinders can be configured for different
     *       orientations (down, forward, up, etc.) for comprehensive ranging.
     * 
     * @see Terrain following implementation and precision landing algorithms
     */
    MSG_RANGEFINDER,
#endif  // AP_MAVLINK_MSG_RANGEFINDER_SENDING_ENABLED

    /**
     * @brief Standard distance sensor measurement data
     * 
     * @details Standardized distance sensor message compatible with MAVLink
     *          specification. Provides distance measurements with sensor
     *          orientation, field of view, and accuracy information.
     * 
     * MAVLink Message: DISTANCE_SENSOR (#132)
     * Priority Level: High (Priority 2)
     * Typical Rate: 5-25 Hz based on sensor capabilities
     * 
     * @warning Distance sensor data is essential for obstacle avoidance,
     *          terrain following, and precision operations. Accurate distance
     *          measurements are critical for maintaining safe separation
     *          from obstacles and terrain.
     * 
     * @note Supports multiple sensor types (ultrasonic, laser, infrared, radar)
     *       with configurable orientation, field of view, and measurement range.
     *       Essential for automated collision avoidance systems.
     * 
     * @see Object avoidance algorithms and proximity sensor integration
     */
    MSG_DISTANCE_SENSOR,
    // ========================================================================
    // TERRAIN FOLLOWING MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
#if AP_TERRAIN_AVAILABLE
    /**
     * @brief Terrain elevation data request
     * 
     * @details Request for terrain elevation data from ground control station
     *          or terrain database server. Essential for terrain-following
     *          flight modes and obstacle avoidance in mountainous areas.
     * 
     * MAVLink Message: TERRAIN_REQUEST (#133)
     * Priority Level: High (Priority 2)
     * Typical Rate: On-demand when terrain data needed
     * 
     * @note Terrain requests are sent when the autopilot needs elevation
     *       data for upcoming waypoints or current position. Ground control
     *       stations respond with TERRAIN_DATA messages containing elevation
     *       information from digital elevation models.
     * 
     * @warning Terrain-following operations without accurate elevation data
     *          can result in ground collisions or unsafe flight altitudes.
     *          Terrain data availability is critical for mountainous operations.
     * 
     * @see Terrain following implementation and elevation database management
     */
    MSG_TERRAIN_REQUEST,
    
    /**
     * @brief Terrain elevation status and statistics
     * 
     * @details Current terrain system status including loaded terrain data,
     *          terrain height at current position, and terrain database
     *          health information. Essential for terrain-following monitoring.
     * 
     * MAVLink Message: TERRAIN_REPORT (#136)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz during terrain following operations
     * 
     * @note Reports current terrain height, pending terrain requests, and
     *       terrain database coverage statistics. Essential for validating
     *       terrain-following operations and ensuring adequate elevation
     *       data availability.
     * 
     * @warning Terrain data gaps or outdated elevation information can
     *          compromise terrain-following safety. Regular terrain status
     *          monitoring is essential for safe low-altitude operations.
     */
    MSG_TERRAIN_REPORT,
#endif  // AP_TERRAIN_AVAILABLE
    // ========================================================================
    // BATTERY AND POWER SYSTEM MESSAGES - Priority 1-2 (Critical to High)
    // ========================================================================
    
    /**
     * @brief Secondary battery status and monitoring data
     * 
     * @details Detailed status information for secondary battery pack including
     *          voltage, current, remaining capacity, and individual cell voltages
     *          when available. Critical for dual-battery configurations.
     * 
     * MAVLink Message: BATTERY_STATUS (#147) for battery ID 1
     * Priority Level: High (Priority 2)
     * Typical Rate: 1-10 Hz depending on battery system complexity
     * 
     * @warning Secondary battery monitoring is critical for redundant power
     *          systems and extended flight operations. Battery failures or
     *          imbalances can lead to sudden power loss and emergency situations.
     * 
     * @note Provides detailed battery analytics including individual cell
     *       voltages, temperature, cycle count, and capacity estimates.
     *       Essential for multi-battery configurations and backup power systems.
     * 
     * @see Battery failsafe implementation and power management algorithms
     */
    MSG_BATTERY2,
    // ========================================================================
    // CAMERA AND IMAGING SYSTEM MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Camera trigger feedback and image capture confirmation
     * 
     * @details Confirmation message sent when camera shutter is triggered,
     *          including GPS coordinates, attitude, and timestamp of image
     *          capture. Essential for photogrammetry and survey missions.
     * 
     * MAVLink Message: CAMERA_IMAGE_CAPTURED (#263)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: On-demand when images captured
     * 
     * @note Contains precise GPS coordinates, vehicle attitude, and timestamp
     *       for each captured image. Critical for geotagging images and
     *       creating accurate photogrammetric models and orthomosaics.
     * 
     * @see Camera control implementation and survey mission planning
     */
    MSG_CAMERA_FEEDBACK,
    
    /**
     * @brief Camera capability and configuration information
     * 
     * @details Static camera information including resolution, supported
     *          formats, lens characteristics, and available capture modes.
     *          Transmitted during camera discovery and initialization.
     * 
     * MAVLink Message: CAMERA_INFORMATION (#259)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: On-demand during camera initialization
     * 
     * @note Provides ground control stations with camera capabilities
     *       for optimal mission planning and capture parameter selection.
     *       Essential for automated survey and mapping applications.
     */
    MSG_CAMERA_INFORMATION,
    
    /**
     * @brief Current camera settings and configuration
     * 
     * @details Active camera configuration including exposure settings,
     *          white balance, ISO, and other capture parameters. Used
     *          for camera control and settings synchronization.
     * 
     * MAVLink Message: CAMERA_SETTINGS (#260)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: On-demand when settings change
     * 
     * @note Enables ground control stations to display and modify camera
     *       settings for optimal image quality under varying lighting
     *       and environmental conditions.
     */
    MSG_CAMERA_SETTINGS,
    
    /**
     * @brief Camera field of view and pointing information
     * 
     * @details Current camera field of view, pointing direction, and
     *          ground coverage area. Essential for real-time awareness
     *          of camera coverage during missions.
     * 
     * MAVLink Message: Camera FOV status information
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 5-10 Hz during active camera operations
     * 
     * @note Helps operators understand current camera coverage and
     *       optimize flight paths for complete area coverage in
     *       mapping and survey missions.
     */
    MSG_CAMERA_FOV_STATUS,
    
    /**
     * @brief Camera capture status and operation state
     * 
     * @details Current camera capture status including recording state,
     *          available storage space, capture intervals, and error
     *          conditions. Critical for mission monitoring.
     * 
     * MAVLink Message: CAMERA_CAPTURE_STATUS (#262)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz during capture operations
     * 
     * @warning Camera failures or storage issues can compromise mission
     *          objectives. Regular monitoring ensures successful data
     *          collection and identifies problems before mission failure.
     * 
     * @note Includes image capture count, video recording status, and
     *       storage capacity information essential for mission planning.
     */
    MSG_CAMERA_CAPTURE_STATUS,
    
    /**
     * @brief Thermal camera temperature range and calibration
     * 
     * @details Thermal imaging camera temperature measurement range,
     *          calibration parameters, and current thermal sensor status.
     *          Essential for thermal imaging and inspection missions.
     * 
     * MAVLink Message: Thermal camera range information
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz when thermal imaging active
     * 
     * @note Thermal cameras require proper calibration and temperature
     *       range configuration for accurate temperature measurements
     *       in industrial inspection and research applications.
     */
    MSG_CAMERA_THERMAL_RANGE,
    // ========================================================================
    // GIMBAL AND CAMERA STABILIZATION MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Gimbal device attitude and status information
     * 
     * @details Current gimbal attitude, angular rates, and device status
     *          from the gimbal controller. Essential for camera stabilization
     *          monitoring and precise pointing control.
     * 
     * MAVLink Message: GIMBAL_DEVICE_ATTITUDE_STATUS (#285)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 10-50 Hz during active gimbal operations
     * 
     * @note Contains gimbal attitude in quaternions, angular velocities,
     *       and status flags including calibration state and error conditions.
     *       Critical for smooth camera tracking and stabilization performance.
     * 
     * @warning Gimbal malfunctions can result in poor image quality,
     *          mission failures, and potential mechanical damage to
     *          camera equipment and vehicle structure.
     * 
     * @see Gimbal control algorithms and camera stabilization implementation
     */
    MSG_GIMBAL_DEVICE_ATTITUDE_STATUS,
    
    /**
     * @brief Gimbal manager capability and configuration information
     * 
     * @details Gimbal system capabilities including supported control modes,
     *          angle limits, rate limits, and available control interfaces.
     *          Transmitted during gimbal discovery and initialization.
     * 
     * MAVLink Message: GIMBAL_MANAGER_INFORMATION (#280)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: On-demand during gimbal initialization
     * 
     * @note Provides ground control stations with gimbal capabilities
     *       for appropriate control mode selection and limit enforcement.
     *       Essential for multi-gimbal systems and advanced stabilization.
     */
    MSG_GIMBAL_MANAGER_INFORMATION,
    
    /**
     * @brief Gimbal manager operational status and control state
     * 
     * @details Current gimbal manager operational status including active
     *          control mode, primary control source, and gimbal health
     *          information. Essential for gimbal system monitoring.
     * 
     * MAVLink Message: GIMBAL_MANAGER_STATUS (#281)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 2-10 Hz during gimbal operations
     * 
     * @note Reports which system (autopilot, GCS, RC controller) has
     *       gimbal control authority and current operational mode.
     *       Critical for understanding gimbal control arbitration.
     * 
     * @warning Control conflicts between multiple gimbal controllers
     *          can result in erratic gimbal behavior and poor
     *          stabilization performance.
     */
    MSG_GIMBAL_MANAGER_STATUS,
    /**
     * @brief Video streaming capability and status information
     * 
     * @details Video stream configuration including resolution, frame rate,
     *          codec information, and streaming endpoint details. Essential
     *          for FPV operations and real-time video transmission.
     * 
     * MAVLink Message: VIDEO_STREAM_INFORMATION (#269)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: On-demand during video system initialization
     * 
     * @note Provides ground control stations with video stream parameters
     *       for proper decoder configuration and display optimization.
     *       Supports multiple simultaneous video streams from different cameras.
     * 
     * @see Video streaming implementation and FPV system integration
     */
    MSG_VIDEO_STREAM_INFORMATION,
    
    // ========================================================================
    // OPTICAL FLOW AND VISION SENSOR MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Optical flow sensor motion tracking data
     * 
     * @details Ground-relative motion measurements from optical flow sensor
     *          including pixel displacement, surface distance, and motion
     *          quality metrics. Critical for GPS-denied navigation.
     * 
     * MAVLink Message: OPTICAL_FLOW (#100) or OPTICAL_FLOW_RAD (#106)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz depending on sensor update rate
     * 
     * @warning Optical flow data is essential for position holding and
     *          navigation in GPS-denied environments. Sensor failures or
     *          poor surface texture can lead to position drift and
     *          loss of position control.
     * 
     * @note Contains flow_x/flow_y (rad/s), integrated_x/integrated_y,
     *       distance to ground, and quality metrics. Requires adequate
     *       lighting and surface texture for reliable operation.
     * 
     * @see Position control algorithms and GPS-denied navigation modes
     */
    MSG_OPTICAL_FLOW,
    // ========================================================================
    // MAGNETOMETER AND NAVIGATION SYSTEM MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Magnetometer calibration progress information
     * 
     * @details Real-time progress of compass calibration procedure including
     *          completion percentage, required vehicle orientations, and
     *          calibration quality metrics. Essential for compass setup.
     * 
     * MAVLink Message: MAG_CAL_PROGRESS (#191)
     * Priority Level: High (Priority 2) 
     * Typical Rate: 5-10 Hz during compass calibration
     * 
     * @warning Proper compass calibration is critical for navigation accuracy
     *          and autonomous flight safety. Poor calibration can lead to
     *          significant heading errors and navigation failures.
     * 
     * @note Guides operators through required vehicle rotations and provides
     *       feedback on calibration quality. Multiple compass calibration
     *       supported for redundant magnetic sensors.
     * 
     * @see Compass calibration procedures and magnetic declination setup
     */
    MSG_MAG_CAL_PROGRESS,
    
    /**
     * @brief Magnetometer calibration results and validation data
     * 
     * @details Final compass calibration results including calibration
     *          parameters, fitness scores, and calibration validation
     *          metrics. Transmitted upon calibration completion.
     * 
     * MAVLink Message: MAG_CAL_REPORT (#192)
     * Priority Level: High (Priority 2)
     * Typical Rate: On-demand upon calibration completion
     * 
     * @note Contains calibration offsets, diagonal elements, off-diagonal
     *       elements (if supported), and fitness score indicating calibration
     *       quality. Essential for validating successful compass setup.
     * 
     * @warning Poor calibration results (low fitness scores) indicate
     *          magnetic interference or calibration procedure problems
     *          requiring recalibration in a magnetically clean environment.
     */
    MSG_MAG_CAL_REPORT,
    
    /**
     * @brief Extended Kalman Filter status and health report
     * 
     * @details Comprehensive EKF navigation filter status including solution
     *          validity, innovation statistics, and sensor health metrics.
     *          Critical for navigation system monitoring and fault detection.
     * 
     * MAVLink Message: EKF_STATUS_REPORT (#193) - ArduPilot custom message
     * Priority Level: High (Priority 2)
     * Typical Rate: 2-10 Hz for navigation monitoring
     * 
     * @warning EKF health is fundamental to autonomous navigation safety.
     *          Filter divergence, high innovation values, or sensor rejection
     *          can indicate navigation system problems requiring immediate attention.
     * 
     * @note Contains velocity variance, position variance, compass variance,
     *       terrain altitude variance, and flags indicating filter health status.
     *       Essential for pre-flight checks and navigation monitoring.
     * 
     * @see EKF implementation and navigation system health monitoring
     */
    MSG_EKF_STATUS_REPORT,
    // ========================================================================
    // LOCAL NAVIGATION AND DIAGNOSTIC MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Local coordinate position and velocity information
     * 
     * @details Vehicle position and velocity in local NED (North-East-Down)
     *          coordinate frame relative to home position. Essential for
     *          precision flight control and local area navigation.
     * 
     * MAVLink Message: LOCAL_POSITION_NED (#32)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz for precision control applications
     * 
     * @note Contains position (x, y, z) and velocity (vx, vy, vz) in meters
     *       and meters/second respectively. Local coordinates provide higher
     *       precision than global coordinates for nearby operations.
     * 
     * @warning Local position accuracy depends on home position accuracy
     *          and navigation filter performance. Essential for precise
     *          positioning and formation flight applications.
     * 
     * @see Local navigation implementation and precision control algorithms
     */
    MSG_LOCAL_POSITION,
    
    /**
     * @brief PID controller tuning and performance data
     * 
     * @details Real-time PID controller performance including setpoint,
     *          measured value, error, and output for attitude and position
     *          control loops. Essential for tuning and performance analysis.
     * 
     * MAVLink Message: PID_TUNING (#194)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 10-50 Hz during tuning operations
     * 
     * @note Contains desired value, achieved value, and PID output for
     *       specified control axis (roll, pitch, yaw, thrust, etc.).
     *       Critical for control system optimization and stability analysis.
     * 
     * @warning Poor PID tuning can result in oscillations, instability,
     *          or sluggish response. Regular monitoring helps identify
     *          control system performance issues.
     * 
     * @see PID controller implementation and auto-tuning procedures
     */
    MSG_PID_TUNING,
    
    /**
     * @brief Vehicle vibration levels and accelerometer clipping
     * 
     * @details Measured vibration levels in all three axes and accelerometer
     *          clipping detection. Critical for mechanical health monitoring
     *          and flight performance diagnostics.
     * 
     * MAVLink Message: VIBRATION (#241)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-10 Hz for vibration monitoring
     * 
     * @warning Excessive vibration can degrade sensor performance, cause
     *          attitude estimation errors, and indicate mechanical problems
     *          requiring immediate attention. Accelerometer clipping indicates
     *          vibration levels exceeding sensor measurement range.
     * 
     * @note Contains vibration_x, vibration_y, vibration_z (m/s²) and
     *       clipping counts for each accelerometer axis. Essential for
     *       diagnosing propeller imbalance, motor problems, or frame issues.
     * 
     * @see Vibration isolation techniques and mechanical system analysis
     */
    MSG_VIBRATION,
    
    /**
     * @brief Engine/motor RPM measurement data
     * 
     * @details Rotational speed measurements from engine tachometers,
     *          motor encoders, or magnetic RPM sensors. Important for
     *          engine monitoring and propeller performance analysis.
     * 
     * MAVLink Message: RPM (#226)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 2-10 Hz for engine monitoring
     * 
     * @note Contains RPM values for up to 2 sensors with quality indicators.
     *       Essential for engine health monitoring, fuel efficiency analysis,
     *       and detecting mechanical problems in rotating components.
     * 
     * @see Engine monitoring implementation and performance optimization
     */
    MSG_RPM,
    
    /**
     * @brief Wheel odometry and ground distance measurement
     * 
     * @details Cumulative distance traveled measured by wheel encoders
     *          or other odometry sensors. Essential for ground vehicle
     *          navigation and dead reckoning applications.
     * 
     * MAVLink Message: WHEEL_DISTANCE (#9000) - ArduPilot custom
     * Priority Level: High (Priority 2) for ground vehicles
     * Typical Rate: 5-25 Hz during ground vehicle operations
     * 
     * @note Provides distance measurements from multiple wheel sensors
     *       for differential odometry calculations. Critical for ground
     *       vehicle navigation in GPS-denied environments.
     * 
     * @see Ground vehicle navigation and odometry sensor integration
     */
    MSG_WHEEL_DISTANCE,
    // ========================================================================
    // MISSION EXECUTION AND TARGET TRACKING MESSAGES - Priority 2 (High)
    // ========================================================================
    
    /**
     * @brief Mission waypoint reached notification
     * 
     * @details Notification sent when vehicle reaches a mission waypoint,
     *          indicating successful waypoint navigation and mission
     *          progression. Essential for mission monitoring and validation.
     * 
     * MAVLink Message: MISSION_ITEM_REACHED (#46)
     * Priority Level: High (Priority 2)
     * Typical Rate: On-demand when waypoints reached
     * 
     * @note Contains sequence number of reached waypoint corresponding to
     *       uploaded mission items. Critical for mission progress tracking
     *       and automated mission execution validation.
     * 
     * @warning Missed waypoint notifications may indicate navigation
     *          problems, excessive waypoint tolerances, or mission
     *          execution issues requiring operator attention.
     * 
     * @see Mission execution algorithms and waypoint navigation validation
     */
    MSG_MISSION_ITEM_REACHED,
    
    /**
     * @brief Global position target for guidance systems
     * 
     * @details Target position, velocity, and acceleration in global
     *          coordinates for guidance and control systems. Used for
     *          communicating desired trajectory to external systems.
     * 
     * MAVLink Message: POSITION_TARGET_GLOBAL_INT (#87)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz during guided mode operations
     * 
     * @note Contains target latitude, longitude, altitude, velocities,
     *       and accelerations with type masks indicating which fields
     *       are valid. Essential for external guidance system integration.
     * 
     * @see Guided mode implementation and external control interfaces
     */
    MSG_POSITION_TARGET_GLOBAL_INT,
    
    /**
     * @brief Local position target for precision control
     * 
     * @details Target position, velocity, and acceleration in local NED
     *          coordinates for high-precision control applications.
     *          Essential for formation flight and precision maneuvering.
     * 
     * MAVLink Message: POSITION_TARGET_LOCAL_NED (#85)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz during precision operations
     * 
     * @note Local coordinate targets provide higher precision than global
     *       coordinates for nearby operations. Critical for formation
     *       flight and precision landing applications.
     * 
     * @warning Target coordinates must be within reasonable limits to
     *          prevent dangerous maneuvers or navigation system failures.
     */
    MSG_POSITION_TARGET_LOCAL_NED,
    
    // ========================================================================
    // TRAFFIC AWARENESS AND COLLISION AVOIDANCE - Priority 1-2 (Critical to High)
    // ========================================================================
    
    /**
     * @brief ADS-B transponder traffic information
     * 
     * @details Aircraft traffic information from ADS-B transponder including
     *          position, velocity, callsign, and aircraft type. Critical
     *          for collision avoidance and air traffic awareness.
     * 
     * MAVLink Message: ADSB_VEHICLE (#246)
     * Priority Level: Critical (Priority 1)
     * Typical Rate: 1-5 Hz per detected aircraft
     * 
     * @warning ADS-B traffic information is essential for maintaining
     *          safe separation from manned aircraft and other transponder-
     *          equipped vehicles. Traffic conflicts require immediate
     *          avoidance maneuvers to prevent mid-air collisions.
     * 
     * @note Contains ICAO address, latitude, longitude, altitude, heading,
     *       velocity, vertical rate, callsign, and emitter type. Essential
     *       for regulatory compliance and flight safety.
     * 
     * @see Collision avoidance algorithms and traffic advisory systems
     */
    MSG_ADSB_VEHICLE,
    
    // ========================================================================
    // BATTERY AND POWER MANAGEMENT MESSAGES - Priority 1-2 (Critical to High)
    // ========================================================================
    
    /**
     * @brief Comprehensive battery status and health information
     * 
     * @details Detailed battery pack status including individual cell voltages,
     *          current, remaining capacity, temperature, and battery health
     *          metrics. Critical for power management and flight safety.
     * 
     * MAVLink Message: BATTERY_STATUS (#147)
     * Priority Level: Critical (Priority 1)
     * Typical Rate: 1-10 Hz depending on battery complexity
     * 
     * @warning Battery status is critical for flight safety. Low voltage,
     *          cell imbalance, high temperature, or capacity degradation
     *          can trigger automatic failsafe procedures including forced
     *          return-to-launch or emergency landing.
     * 
     * @note Contains up to 10 individual cell voltages, total voltage,
     *       current, consumed capacity, remaining capacity, temperature,
     *       and battery health indicators. Essential for multi-cell
     *       LiPo battery monitoring and power system diagnostics.
     * 
     * @see Battery failsafe implementation and power management algorithms
     */
    MSG_BATTERY_STATUS,
    // ========================================================================
    // FLIGHT DYNAMICS AND AERODYNAMIC SENSOR MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Angle of Attack (AOA) and Side Slip Angle (SSA) measurements
     * 
     * @details Aerodynamic angle measurements from specialized sensors
     *          providing angle of attack and side slip angle data.
     *          Important for advanced flight envelope protection and
     *          performance optimization in fixed-wing aircraft.
     * 
     * MAVLink Message: AOA_SSA (#11020) - ArduPilot custom message
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 10-25 Hz for aerodynamic monitoring
     * 
     * @note Contains angle of attack (degrees), side slip angle (degrees),
     *       and associated confidence/quality metrics. Essential for
     *       stall prevention, optimal flight efficiency, and advanced
     *       flight control law implementation.
     * 
     * @warning Extreme AOA values may indicate approaching stall conditions
     *          requiring immediate corrective action to maintain flight safety.
     * 
     * @see Advanced flight control systems and stall prevention algorithms
     */
    MSG_AOA_SSA,
    
    // ========================================================================
    // AUTONOMOUS LANDING AND PRECISION APPROACH MESSAGES - Priority 2 (High)
    // ========================================================================
    
    /**
     * @brief Landing system status and approach information
     * 
     * @details Current landing system status including approach phase,
     *          runway alignment, glide slope tracking, and landing system
     *          health. Critical for autonomous and precision landing operations.
     * 
     * MAVLink Message: Landing status and approach information
     * Priority Level: High (Priority 2)
     * Typical Rate: 5-25 Hz during landing operations
     * 
     * @warning Landing operations are high-risk flight phases requiring
     *          precise navigation and system monitoring. Landing system
     *          failures can result in hard landings or ground collisions.
     * 
     * @note Contains approach type, phase of flight, distance to landing
     *       point, alignment errors, and system health indicators.
     *       Essential for precision landing and automated approach systems.
     * 
     * @see Precision landing implementation and approach guidance systems
     */
    MSG_LANDING,
    
    // ========================================================================
    // ELECTRONIC SPEED CONTROLLER (ESC) MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Electronic Speed Controller telemetry data
     * 
     * @details Comprehensive ESC telemetry including motor temperature,
     *          current, voltage, RPM, and error conditions from individual
     *          motor controllers. Essential for motor system monitoring.
     * 
     * MAVLink Message: ESC_TELEMETRY_1_TO_4 (#11030) - ArduPilot custom
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 5-25 Hz for motor monitoring
     * 
     * @note Contains temperature, voltage, current, RPM, and total consumption
     *       for up to 4 ESCs per message. Critical for detecting overheating,
     *       motor imbalances, and electrical system problems.
     * 
     * @warning ESC overheating, overcurrent, or communication failures
     *          can lead to motor shutdowns and loss of vehicle control.
     *          Regular monitoring prevents catastrophic motor failures.
     * 
     * @see Motor monitoring implementation and ESC configuration management
     */
    MSG_ESC_TELEMETRY,
    // ========================================================================
    // COORDINATE REFERENCE AND HOME POSITION MESSAGES - Priority 2 (High)
    // ========================================================================
    
    /**
     * @brief Coordinate system origin and reference point
     * 
     * @details Global coordinate system origin used for local coordinate
     *          transformations. Establishes the reference point for local
     *          NED coordinate calculations and relative positioning.
     * 
     * MAVLink Message: GPS_GLOBAL_ORIGIN (#49)
     * Priority Level: High (Priority 2)
     * Typical Rate: On-demand when origin established
     * 
     * @note Contains latitude, longitude, and altitude of the coordinate
     *       origin point. Essential for accurate local coordinate
     *       transformations and multi-vehicle coordination.
     * 
     * @warning Incorrect origin settings can cause significant position
     *          errors in local coordinate systems and affect formation
     *          flight or precision operations.
     * 
     * @see Local coordinate system implementation and origin management
     */
    MSG_ORIGIN,
    
    /**
     * @brief Home position and return-to-launch reference
     * 
     * @details Vehicle home position including takeoff location coordinates
     *          and altitude. This position serves as the default return
     *          point for RTL operations and emergency procedures.
     * 
     * MAVLink Message: HOME_POSITION (#242)
     * Priority Level: High (Priority 2)
     * Typical Rate: On-demand when home position set
     * 
     * @warning Home position is critical for return-to-launch operations
     *          and emergency procedures. Incorrect home coordinates can
     *          result in unsafe RTL behavior or landing in inappropriate
     *          locations during emergencies.
     * 
     * @note Contains home latitude, longitude, altitude, and approach
     *       vectors for precision RTL operations. Automatically set
     *       during arming or can be manually configured.
     * 
     * @see RTL implementation and emergency landing procedures
     */
    MSG_HOME,
    
    // ========================================================================
    // DEBUG AND DIAGNOSTIC MESSAGES - Priority 4 (Low)
    // ========================================================================
    
    /**
     * @brief Named floating-point debug values
     * 
     * @details Custom debug data transmission using named floating-point
     *          values for system diagnostics, algorithm debugging, and
     *          custom telemetry requirements.
     * 
     * MAVLink Message: NAMED_VALUE_FLOAT (#251)
     * Priority Level: Low (Priority 4)
     * Typical Rate: 1-10 Hz for debugging applications
     * 
     * @note Contains name string (up to 10 characters) and floating-point
     *       value for custom telemetry and debugging. Essential for
     *       algorithm development and system performance analysis.
     * 
     * @see Debug telemetry implementation and custom parameter monitoring
     */
    MSG_NAMED_FLOAT,
    
    // ========================================================================
    // EXTENDED SYSTEM STATE MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Extended system state and operational mode information
     * 
     * @details Extended vehicle state information including VTOL state,
     *          landed state detection, and other advanced state indicators
     *          beyond basic flight modes.
     * 
     * MAVLink Message: EXTENDED_SYS_STATE (#245)
     * Priority Level: High (Priority 2)
     * Typical Rate: 2-10 Hz for state monitoring
     * 
     * @note Contains vtol_state, landed_state, and other extended state
     *       flags providing detailed vehicle operational status.
     *       Essential for VTOL aircraft and advanced state management.
     * 
     * @warning State detection accuracy is critical for automated
     *          operations and safety systems. Incorrect state detection
     *          can trigger inappropriate safety responses.
     * 
     * @see State machine implementation and VTOL transition control
     */
    MSG_EXTENDED_SYS_STATE,
    
    /**
     * @brief Autopilot software version and capability information
     * 
     * @details Comprehensive autopilot version information including
     *          software version, hardware capabilities, supported protocols,
     *          and system identification data.
     * 
     * MAVLink Message: AUTOPILOT_VERSION (#148)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: On-demand during system identification
     * 
     * @note Contains flight_sw_version, middleware_sw_version, os_sw_version,
     *       board_version, flight_custom_version, and capability flags.
     *       Essential for ground control station compatibility verification.
     * 
     * @see Version management and capability negotiation protocols
     */
    MSG_AUTOPILOT_VERSION,
    // ========================================================================
    // ENGINE AND PROPULSION SYSTEM MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Electronic Fuel Injection (EFI) system status
     * 
     * @details Comprehensive EFI engine status including fuel flow,
     *          throttle position, engine temperature, RPM, and diagnostic
     *          information from fuel-injected internal combustion engines.
     * 
     * MAVLink Message: EFI_STATUS (#225)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 2-10 Hz for engine monitoring
     * 
     * @note Contains health, ECU_index, RPM, fuel_consumed, fuel_flow,
     *       engine_load, throttle_position, spark_dwell_time, and other
     *       engine parameters. Essential for fuel-injected engine health
     *       monitoring and performance optimization.
     * 
     * @warning Engine problems indicated by EFI status can lead to
     *          power loss, fuel exhaustion, or engine failure requiring
     *          immediate attention and possible emergency procedures.
     * 
     * @see Engine monitoring implementation and fuel system management
     */
    MSG_EFI_STATUS,
    
    /**
     * @brief Generator system status and power output
     * 
     * @details Generator system operational status including power output,
     *          battery charging state, fuel level, and system health for
     *          hybrid power systems and extended endurance applications.
     * 
     * MAVLink Message: GENERATOR_STATUS (#373)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz for power system monitoring
     * 
     * @note Contains generator_speed, battery_current, load_current,
     *       power_generated, bus_voltage, rectifier_temperature,
     *       bat_current_setpoint, and runtime remaining. Critical for
     *       hybrid power system management and extended flight operations.
     * 
     * @warning Generator failures can severely impact flight endurance
     *          and may require immediate power management adjustments
     *          or mission termination to preserve battery power.
     * 
     * @see Hybrid power system implementation and energy management
     */
    MSG_GENERATOR_STATUS,
    
    /**
     * @brief Winch system status and load information
     * 
     * @details Winch system operational status including line tension,
     *          line length, winch speed, and system health for cargo
     *          delivery, tethered operations, or payload deployment.
     * 
     * MAVLink Message: WINCH_STATUS (#9005) - ArduPilot custom
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 5-10 Hz during winch operations
     * 
     * @note Contains time_usec, line_length, speed, tension, voltage,
     *       current, temperature, and status flags. Essential for
     *       safe payload operations and tethered system management.
     * 
     * @warning Winch malfunctions or excessive loads can affect vehicle
     *          control and create safety hazards. Continuous monitoring
     *          is essential during payload operations.
     * 
     * @see Winch control implementation and payload management systems
     */
    MSG_WINCH_STATUS,
    
    // ========================================================================
    // MARINE AND UNDERWATER SENSOR MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Water depth measurement for marine operations
     * 
     * @details Water depth measurements from sonar or other depth sensors
     *          for marine and underwater vehicle applications. Critical
     *          for underwater navigation and obstacle avoidance.
     * 
     * MAVLink Message: Water depth sensor information
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 5-25 Hz for underwater operations
     * 
     * @note Contains depth measurement, water temperature (if available),
     *       and sensor health information. Essential for underwater
     *       vehicle depth control and marine collision avoidance.
     * 
     * @warning Depth sensor failures can compromise underwater navigation
     *          safety and may result in surface breaches or bottom
     *          collisions in autonomous underwater operations.
     * 
     * @see Underwater navigation implementation and depth control systems
     */
    MSG_WATER_DEPTH,
    // ========================================================================
    // LOW BANDWIDTH AND SATELLITE COMMUNICATION MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief High latency compressed telemetry for satellite links
     * 
     * @details Compressed telemetry message optimized for high-latency,
     *          low-bandwidth communication links such as satellite modems
     *          or long-range radio systems. Contains essential flight data
     *          in minimal packet size.
     * 
     * MAVLink Message: HIGH_LATENCY2 (#235)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 0.1-1 Hz for satellite communication
     * 
     * @note Contains timestamp, type, autopilot, lat, lon, alt, target_alt,
     *       heading, target_heading, target_distance, wp_num, failure_flags,
     *       and other compressed status information. Designed for bandwidth-
     *       constrained communication links.
     * 
     * @warning Relies on compressed data format that may not include all
     *          safety-critical information available in standard telemetry.
     *          Should be supplemented with full telemetry when bandwidth allows.
     * 
     * @see Satellite communication implementation and data compression
     */
    MSG_HIGH_LATENCY2,
    
    // ========================================================================
    // MARINE TRAFFIC AND VESSEL TRACKING MESSAGES - Priority 2 (High)
    // ========================================================================
    
    /**
     * @brief Automatic Identification System (AIS) vessel tracking data
     * 
     * @details Marine vessel position and identification information from
     *          AIS transponders. Critical for collision avoidance and
     *          maritime situational awareness in marine operations.
     * 
     * MAVLink Message: AIS_VESSEL (#301)
     * Priority Level: High (Priority 2)
     * Typical Rate: 0.1-5 Hz per tracked vessel
     * 
     * @warning AIS vessel data is essential for maritime collision avoidance
     *          and maintaining safe separation from marine traffic. Vessel
     *          position data must be continuously monitored for collision
     *          detection and avoidance maneuvers.
     * 
     * @note Contains MMSI, latitude, longitude, COG, SOG, navstat, type,
     *       dimension_bow, dimension_stern, dimension_port, dimension_starboard,
     *       callsign, and timestamp. Essential for marine operations and
     *       regulatory compliance.
     * 
     * @see Marine collision avoidance and AIS integration systems
     */
    MSG_AIS_VESSEL,
    
    // ========================================================================
    // HARDWARE HEALTH AND SYSTEM STATUS MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Microcontroller unit (MCU) status and health monitoring
     * 
     * @details Detailed MCU health information including temperature,
     *          voltage levels, clock frequencies, and other hardware
     *          health metrics from the flight controller processor.
     * 
     * MAVLink Message: MCU_STATUS (#11039) - ArduPilot custom
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz for hardware monitoring
     * 
     * @note Contains MCU temperature, oscillator health, brown-out detection
     *       status, and other processor health indicators. Essential for
     *       detecting hardware degradation and thermal management issues.
     * 
     * @warning MCU overheating or voltage irregularities can lead to
     *          system instability, processing errors, or complete system
     *          failure requiring immediate attention.
     * 
     * @see Hardware health monitoring and thermal management systems
     */
    MSG_MCU_STATUS,
    
    /**
     * @brief UAVionix ADS-B transponder output status
     * 
     * @details Status information from UAVionix ADS-B OUT transponder
     *          including transmission power, GPS health, and regulatory
     *          compliance status for manned airspace integration.
     * 
     * MAVLink Message: UAVIONIX_ADSB_OUT_STATUS (#10002)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz when ADS-B OUT active
     * 
     * @note Contains state, squawk, NIC_baro, NACp, NACv, SIL, SIL_type,
     *       GPS_offset_lat, GPS_offset_lon, and other transponder status
     *       information. Essential for regulatory compliance and integration
     *       with manned aviation systems.
     * 
     * @warning ADS-B OUT failures may violate regulatory requirements
     *          and compromise integration with air traffic control systems
     *          in controlled airspace.
     * 
     * @see ADS-B transponder integration and regulatory compliance
     */
    MSG_UAVIONIX_ADSB_OUT_STATUS,
    // ========================================================================
    // ATTITUDE CONTROL AND TARGET TRACKING MESSAGES - Priority 2 (High)
    // ========================================================================
    
    /**
     * @brief Attitude control target and setpoint information
     * 
     * @details Current attitude control targets including desired roll,
     *          pitch, yaw angles and angular rates. Essential for monitoring
     *          attitude controller performance and external guidance systems.
     * 
     * MAVLink Message: ATTITUDE_TARGET (#83)
     * Priority Level: High (Priority 2)
     * Typical Rate: 10-50 Hz during attitude control operations
     * 
     * @note Contains time_boot_ms, type_mask, q (quaternion), body_roll_rate,
     *       body_pitch_rate, body_yaw_rate, and thrust. Critical for attitude
     *       control monitoring and external guidance system integration.
     * 
     * @warning Attitude targets outside vehicle performance limits can
     *          cause control system saturation, instability, or dangerous
     *          flight attitudes requiring immediate pilot intervention.
     * 
     * @see Attitude control implementation and guidance system integration
     */
    MSG_ATTITUDE_TARGET,
    
    // ========================================================================
    // ENVIRONMENTAL SENSOR MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Humidity and atmospheric moisture measurement
     * 
     * @details Atmospheric humidity measurements from hygrometer sensors
     *          providing relative humidity, absolute humidity, and temperature
     *          data for environmental monitoring and weather analysis.
     * 
     * MAVLink Message: Hygrometer sensor data
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 0.1-2 Hz for environmental monitoring
     * 
     * @note Contains humidity percentage, temperature, and sensor health
     *       information. Important for weather monitoring, agricultural
     *       applications, and environmental research missions.
     * 
     * @see Environmental sensor integration and weather monitoring systems
     */
    MSG_HYGROMETER,
    
    // ========================================================================
    // GIMBAL INTEGRATION AND STABILIZATION MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Autopilot state information for gimbal device integration
     * 
     * @details Vehicle state information specifically formatted for gimbal
     *          device integration including attitude, angular rates, and
     *          navigation state optimized for camera stabilization systems.
     * 
     * MAVLink Message: AUTOPILOT_STATE_FOR_GIMBAL_DEVICE (#286)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 25-100 Hz for gimbal stabilization
     * 
     * @note Contains time_boot_us, q (attitude quaternion), q_estimated_delay_us,
     *       vx, vy, vz, v_estimated_delay_us, feed_forward_angular_velocity_z,
     *       and estimator_status. Optimized for low-latency gimbal control.
     * 
     * @warning High-rate transmission required for effective gimbal
     *          stabilization. Latency or jitter in this data stream
     *          can degrade stabilization performance.
     * 
     * @see Gimbal integration and camera stabilization algorithms
     */
    MSG_AUTOPILOT_STATE_FOR_GIMBAL_DEVICE,
    
    // ========================================================================
    // RELAY AND ACTUATOR CONTROL MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Relay switch status and control information
     * 
     * @details Status of electrical relay switches used for payload control,
     *          auxiliary equipment activation, and external device management.
     *          Essential for monitoring switched electrical loads.
     * 
     * MAVLink Message: RELAY_STATUS (#9003) - ArduPilot custom
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz when relays active
     * 
     * @note Contains time_boot_ms and on/off status for multiple relay
     *       channels. Used for controlling external equipment such as
     *       cameras, lights, payload release mechanisms, and other
     *       switched electrical devices.
     * 
     * @warning Relay malfunctions can affect payload operations and
     *          external equipment functionality. Status monitoring
     *          ensures proper equipment operation during missions.
     * 
     * @see Relay control implementation and payload management systems
     */
    MSG_RELAY_STATUS,
    // ========================================================================
    // HIGH-RESOLUTION SENSOR MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
#if AP_MAVLINK_MSG_HIGHRES_IMU_ENABLED
    /**
     * @brief High-resolution inertial measurement unit data
     * 
     * @details High-precision IMU data with extended resolution and additional
     *          sensor information including magnetometer data, barometer readings,
     *          and comprehensive sensor health flags in a single message.
     * 
     * MAVLink Message: HIGHRES_IMU (#105)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 10-100 Hz for high-resolution sensor monitoring
     * 
     * @note Contains time_usec, xacc, yacc, zacc, xgyro, ygyro, zgyro,
     *       xmag, ymag, zmag, abs_pressure, diff_pressure, pressure_alt,
     *       temperature, and fields_updated bitmask. Provides comprehensive
     *       sensor data in single message for reduced bandwidth usage.
     * 
     * @warning High-resolution sensor data requires careful interpretation
     *          and may include raw sensor values requiring calibration
     *          and temperature compensation for accurate measurements.
     * 
     * @see High-resolution sensor processing and multi-sensor fusion
     */
    MSG_HIGHRES_IMU,
#endif

    // ========================================================================
    // AIRSPEED AND AERODYNAMIC MEASUREMENT MESSAGES - Priority 2-3 (High to Normal)
    // ========================================================================
    
    /**
     * @brief Airspeed measurement and air data information
     * 
     * @details Current airspeed measurements from pitot-static systems or
     *          other airspeed sensors including indicated airspeed, true
     *          airspeed, and air data computer information.
     * 
     * MAVLink Message: AIRSPEED (#295)
     * Priority Level: High (Priority 2) for fixed-wing aircraft
     * Typical Rate: 5-25 Hz for airspeed monitoring
     * 
     * @warning Airspeed data is critical for fixed-wing aircraft control
     *          and stall prevention. Airspeed sensor failures can lead to
     *          loss of control, stalls, or unsafe flight conditions
     *          requiring immediate pilot intervention.
     * 
     * @note Contains indicated airspeed, true airspeed, air temperature,
     *       and press_diff (differential pressure). Essential for flight
     *       envelope protection and optimal flight performance.
     * 
     * @see Airspeed sensor integration and flight envelope protection
     */
    MSG_AIRSPEED,
    
    // ========================================================================
    // FLIGHT MODE AND CAPABILITY MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
    /**
     * @brief Available flight modes and vehicle capabilities
     * 
     * @details List of available flight modes supported by the current
     *          vehicle configuration including mode numbers, names, and
     *          availability status based on sensor health and configuration.
     * 
     * MAVLink Message: AVAILABLE_MODES (#435)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: On-demand when mode list changes
     * 
     * @note Contains number_modes, mode_names, and custom_mode values
     *       for each available flight mode. Essential for ground control
     *       station interface and operator mode selection.
     * 
     * @warning Mode availability can change based on sensor health,
     *          GPS status, and system configuration. Regular updates
     *          ensure accurate mode selection interfaces.
     * 
     * @see Flight mode implementation and mode transition logic
     */
    MSG_AVAILABLE_MODES,
    
    /**
     * @brief Flight mode availability monitoring and status
     * 
     * @details Continuous monitoring of flight mode availability including
     *          real-time updates of mode status based on changing system
     *          conditions such as GPS health, sensor status, and safety checks.
     * 
     * MAVLink Message: Available modes monitoring information
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 1-5 Hz for mode status monitoring
     * 
     * @note Provides dynamic updates of mode availability as system
     *       conditions change. Essential for maintaining accurate
     *       ground control station mode selection interfaces.
     * 
     * @warning Mode availability changes during flight can affect
     *          pilot options during emergency situations. Continuous
     *          monitoring ensures appropriate mode selections remain available.
     */
    MSG_AVAILABLE_MODES_MONITOR,
    
    // ========================================================================
    // FLIGHT INFORMATION AND LOGGING MESSAGES - Priority 3 (Normal)
    // ========================================================================
    
#if AP_MAVLINK_MSG_FLIGHT_INFORMATION_ENABLED
    /**
     * @brief Comprehensive flight information and statistics
     * 
     * @details Detailed flight information including flight time, flight
     *          statistics, vehicle performance metrics, and comprehensive
     *          operational data for flight logging and analysis.
     * 
     * MAVLink Message: FLIGHT_INFORMATION (#264)
     * Priority Level: Normal (Priority 3)
     * Typical Rate: 0.1-2 Hz for flight data logging
     * 
     * @note Contains time_boot_ms, arming_time_utc, takeoff_time_utc,
     *       flight_uuid, and other comprehensive flight tracking information.
     *       Essential for flight time logging, maintenance scheduling,
     *       and operational analysis.
     * 
     * @see Flight data logging and maintenance tracking systems
     */
    MSG_FLIGHT_INFORMATION,
#endif

    // ========================================================================
    // ENUMERATION SENTINEL - MUST BE LAST
    // ========================================================================
    
    /**
     * @brief Enumeration sentinel marker - MUST BE LAST ENTRY
     * 
     * @details Sentinel value marking the end of the message enumeration.
     *          Used for array sizing, loop bounds checking, and validation
     *          of message type ranges throughout the MAVLink subsystem.
     * 
     * @warning This MUST remain the final entry in the enumeration.
     *          Adding entries after MSG_LAST will break message counting
     *          and array indexing throughout the system.
     * 
     * @note Used internally by the GCS subsystem for message handler
     *       array allocation and bounds checking. The total number of
     *       message types is (MSG_LAST - 1).
     * 
     * @see GCS message handler initialization and array management
     */
    MSG_LAST // MSG_LAST must be the last entry in this enum
};

/**
 * @section Message_Usage_Patterns Common Message Usage Patterns
 * 
 * @subsection Critical_Message_Handling Critical Message Transmission
 * 
 * Critical messages (Priority 1) such as MSG_HEARTBEAT, MSG_SYS_STATUS, and
 * MSG_ADSB_VEHICLE must be transmitted with minimal latency and guaranteed
 * delivery characteristics. These messages are essential for flight safety
 * and must never be dropped or significantly delayed.
 * 
 * @subsection Streaming_Configuration Telemetry Stream Configuration
 * 
 * Messages are organized into predefined streams with configurable rates:
 * - **RAW_SENSORS**: IMU, GPS, barometer, compass data (1-50 Hz)
 * - **EXTENDED_STATUS**: System health, battery, navigation status (1-10 Hz)
 * - **RC_CHANNELS**: Radio control inputs and servo outputs (5-25 Hz)
 * - **POSITION**: Vehicle position and navigation data (2-10 Hz)
 * - **EXTRA1**: Attitude, PID tuning, vibration data (2-25 Hz)
 * - **EXTRA2**: VFR HUD, wind, terrain data (2-10 Hz)
 * - **EXTRA3**: AHRS, system time, distance sensors (2-10 Hz)
 * 
 * @subsection Bandwidth_Management Adaptive Bandwidth Management
 * 
 * The message prioritization system automatically adjusts transmission rates
 * based on available bandwidth:
 * 1. Critical messages maintain minimum required rates
 * 2. High-priority messages scale with available bandwidth
 * 3. Normal-priority messages are reduced under bandwidth constraints
 * 4. Low-priority messages are suspended during bandwidth limitations
 * 
 * @subsection Safety_Considerations Message Safety Considerations
 * 
 * @warning Several message types carry safety-critical information:
 * - **Navigation Messages**: GPS failures or position errors can cause crashes
 * - **Battery Messages**: Power system failures require immediate action
 * - **Sensor Messages**: IMU or compass failures affect flight control
 * - **System Status**: Health monitoring prevents cascading failures
 * - **Traffic Messages**: ADS-B data prevents mid-air collisions
 * 
 * @note Ground control stations should implement appropriate alerting and
 *       failsafe procedures based on the safety criticality of each message type.
 *       Loss of critical messages should trigger immediate operator notification
 *       and automated safety responses.
 * 
 * @section Integration_Guidelines Integration Guidelines for Developers
 * 
 * When adding new message types to this enumeration:
 * 1. **Follow Priority Guidelines**: Assign appropriate priority based on safety impact
 * 2. **Document Thoroughly**: Include comprehensive Doxygen documentation
 * 3. **Consider Bandwidth**: Evaluate impact on communication bandwidth
 * 4. **Test Extensively**: Validate message behavior under all operational conditions
 * 5. **Maintain Compatibility**: Ensure backward compatibility with existing systems
 * 
 * @see GCS_MAVLink.h for message handler implementation
 * @see GCS_Common.cpp for message routing and stream management
 * @see MAVLink 2.0 specification for protocol details
 * 
 * @author ArduPilot Development Team
 * @copyright GPLv3 License - Open Source Autopilot Project
 * @version Compatible with MAVLink 2.0 and ArduPilot 4.0+
 */
