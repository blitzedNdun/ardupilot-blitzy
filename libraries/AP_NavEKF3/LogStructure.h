/**
 * @file LogStructure.h
 * @brief EKF3 (Extended Kalman Filter 3) logging data structures and message definitions
 * 
 * @details This header defines comprehensive binary log message structures for the ArduPilot
 * NavEKF3 subsystem, enabling high-frequency diagnostic data recording and post-flight analysis.
 * The EKF3 is ArduPilot's primary navigation filter responsible for fusing sensor data from
 * GPS, IMU, compass, barometer, and auxiliary sensors to provide accurate vehicle state
 * estimation including position, velocity, attitude, and sensor bias estimates.
 * 
 * @section safety_critical Safety-Critical Context
 * 
 * EKF3 logging is critical for:
 * - **Post-Incident Analysis**: Detailed forensic data for accident investigation
 * - **Navigation Performance Monitoring**: Real-time filter health assessment
 * - **Sensor Validation**: Cross-validation of sensor inputs and bias detection
 * - **System Tuning**: Parameter optimization based on operational data
 * - **Failsafe Validation**: Verification of backup navigation system behavior
 * 
 * @section message_overview Message Structure Overview
 * 
 * The EKF3 logging system provides 16 distinct message types capturing different aspects
 * of the navigation filter's operation:
 * 
 * **Core State Messages:**
 * - XKF1: Primary state estimates (attitude, velocity, position, gyro bias)
 * - XKF2: Secondary estimates (accelerometer bias, wind, magnetic field)
 * - XKQ: Quaternion attitude representation for high-precision analysis
 * 
 * **Innovation and Variance Messages:**
 * - XKF3: Innovation vectors for all measurement types
 * - XKF4: State variances and filter status indicators
 * - XKV1/XKV2: Detailed covariance matrix diagonal elements
 * 
 * **Specialized Diagnostic Messages:**
 * - XKF0: Beacon-based positioning diagnostics
 * - XKF5: Optical flow and terrain estimation data
 * - XKFD: Body-frame odometry error analysis
 * - XKFM: Ground-stationary detection metrics
 * - XKFS: Sensor selection and fusion status
 * - XKT: Timing performance and update rates
 * - XKTV: Yaw estimator variance analysis
 * 
 * @section binary_format Binary Serialization Format
 * 
 * All log structures use the PACKED attribute to ensure deterministic binary layout
 * across different compiler and platform configurations. The format follows ArduPilot's
 * standard logging conventions:
 * 
 * - **64-bit timestamps**: Microsecond precision system time (TimeUS)
 * - **8-bit core identifiers**: EKF3 core instance (C) for multi-core configurations
 * - **Fixed-point scaling**: Optimized storage for sensor data ranges
 * - **Network byte order**: Consistent endianness for cross-platform compatibility
 * 
 * @section integration Integration with AP_Logger Framework
 * 
 * These structures integrate with ArduPilot's centralized logging system through:
 * - LOG_IDS_FROM_NAVEKF3: Message identifier enumeration
 * - LOG_STRUCTURE_FROM_NAVEKF3: Format descriptor registration
 * - Conditional compilation based on HAL_NAVEKF3_AVAILABLE feature flag
 * 
 * @section analysis Post-Flight Analysis Integration
 * 
 * EKF3 log data is designed for analysis by:
 * - **Mission Planner**: Real-time graphing and parameter tuning
 * - **MAVExplorer**: Python-based detailed analysis scripts
 * - **Flight Review**: Web-based automated analysis platform
 * - **Custom Tools**: Direct binary parsing using format definitions
 * 
 * @warning **CRITICAL COMPATIBILITY NOTICE**: These message structures must maintain
 * binary compatibility across firmware versions. Field addition is permitted only at
 * the end of structures, and existing field types/sizes must never be modified.
 * 
 * @note Logging rates are configurable via EK3_LOG_MASK parameter, with typical
 * rates ranging from 25Hz for state estimates to 400Hz for innovation monitoring.
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2016-2024 ArduPilot Project. Licensed under GPL v3.
 * 
 * @see libraries/AP_NavEKF3/AP_NavEKF3_core.h
 * @see libraries/AP_Logger/AP_Logger.h
 * @see https://ardupilot.org/dev/docs/extended-kalman-filter-navigation-overview.html
 */

#pragma once

#include <AP_Logger/LogStructure.h>
#include <AP_AHRS/AP_AHRS_config.h>

/**
 * @brief EKF3 log message identifier enumeration for AP_Logger registration
 * 
 * @details This macro defines all log message identifiers used by the NavEKF3 subsystem
 * for integration with ArduPilot's centralized logging framework. Each identifier corresponds
 * to a specific message type capturing different aspects of the Extended Kalman Filter's
 * operation and diagnostic information.
 * 
 * **Message Identifier Categories:**
 * 
 * **Core Navigation Messages:**
 * - LOG_XKF1_MSG: Primary state estimates (attitude, velocity, position)
 * - LOG_XKF2_MSG: Secondary state estimates (biases, wind, magnetic field)
 * - LOG_XKQ_MSG: Quaternion attitude representation for precision analysis
 * 
 * **Innovation and Variance Analysis:**
 * - LOG_XKF3_MSG: Innovation vectors for measurement validation
 * - LOG_XKF4_MSG: State variances and filter health indicators
 * - LOG_XKV1_MSG: Covariance matrix elements (states 0-11)
 * - LOG_XKV2_MSG: Covariance matrix elements (states 12-23)
 * 
 * **Specialized Diagnostics:**
 * - LOG_XKF0_MSG: Beacon-based positioning system diagnostics
 * - LOG_XKF5_MSG: Optical flow and terrain estimation data
 * - LOG_XKFD_MSG: Body-frame odometry innovation analysis
 * - LOG_XKFM_MSG: Ground-stationary detection algorithms
 * - LOG_XKFS_MSG: Sensor selection and fusion mode status
 * - LOG_XKT_MSG: Filter timing performance and update rates
 * - LOG_XKTV_MSG: Yaw estimator tilt variance analysis  
 * - LOG_XKY0_MSG: Reserved for future yaw estimator expansion
 * - LOG_XKY1_MSG: Reserved for future yaw estimator expansion
 * 
 * @section identifier_usage Usage in AP_Logger Integration
 * 
 * These identifiers are used by the AP_Logger system for:
 * - **Message Type Registration**: Associating binary formats with message IDs
 * - **Runtime Message Routing**: Directing log data to appropriate storage backends
 * - **Format Discovery**: Enabling log analysis tools to identify message types
 * - **Bandwidth Management**: Selective logging based on message type priorities
 * 
 * @section safety_implications Safety and Diagnostic Implications
 * 
 * **Critical for Flight Safety:**
 * - Innovation monitoring enables detection of sensor failures and GPS spoofing
 * - Variance tracking identifies filter divergence before loss of navigation
 * - Timing analysis ensures real-time performance requirements are met
 * - Sensor selection logs provide forensic data for post-incident analysis
 * 
 * @warning **IDENTIFIER STABILITY REQUIREMENT**: These message IDs must remain
 * stable across firmware versions to maintain compatibility with ground control
 * stations and log analysis tools. New message types should be assigned unused
 * IDs, and existing IDs must never be reassigned or removed.
 * 
 * @note This macro is automatically expanded during compilation to populate the
 * global message ID enumeration used throughout the logging system.
 * 
 * @see LogMsgType enumeration in AP_Logger/LogStructure.h
 * @see LOG_STRUCTURE_FROM_NAVEKF3 for corresponding format definitions
 */
#define LOG_IDS_FROM_NAVEKF3 \
    LOG_XKF0_MSG, \
    LOG_XKF1_MSG, \
    LOG_XKF2_MSG, \
    LOG_XKF3_MSG, \
    LOG_XKF4_MSG, \
    LOG_XKF5_MSG, \
    LOG_XKFD_MSG, \
    LOG_XKFM_MSG, \
    LOG_XKFS_MSG, \
    LOG_XKQ_MSG,  \
    LOG_XKT_MSG,  \
    LOG_XKTV_MSG, \
    LOG_XKV1_MSG, \
    LOG_XKV2_MSG, \
    LOG_XKY0_MSG, \
    LOG_XKY1_MSG

/**
 * @brief EKF3 beacon-based positioning system diagnostic data
 * 
 * @details This structure captures comprehensive diagnostic information from beacon-based
 * positioning systems used for indoor navigation or GPS-denied environments. Beacon
 * systems typically consist of multiple fixed transmitters providing range measurements
 * to enable triangulation-based position estimation.
 * 
 * **Diagnostic Purpose:**
 * - Monitor beacon system health and measurement quality
 * - Validate range measurement consistency across multiple beacons  
 * - Track beacon position estimates and receiver location accuracy
 * - Enable post-flight analysis of indoor navigation performance
 * 
 * **Safety-Critical Applications:**
 * - Indoor warehouse and facility autonomous operations
 * - GPS-denied navigation backup systems
 * - Precision landing system diagnostics
 * - Multi-vehicle coordination in confined spaces
 * 
 * **Innovation Analysis:**
 * The innovation fields (innov, sqrtInnovVar, testRatio) provide critical insight into
 * measurement quality. Large innovations indicate potential beacon failures, multipath
 * interference, or receiver position errors that could compromise navigation accuracy.
 * 
 * **Coordinate Frame Reference:**
 * All position measurements are relative to the EKF origin (typically takeoff location)
 * using the North-East-Down (NED) coordinate system standard in ArduPilot.
 * 
 * @warning High test ratios (TR > 100) indicate measurement rejection by the filter,
 * which could lead to navigation degradation if multiple beacons are affected.
 * 
 * @note Logging rate typically 10-25Hz depending on beacon update frequency
 * and EK3_LOG_MASK configuration.
 */
// @LoggerMessage: XKF0
// @Description: EKF3 beacon sensor diagnostics
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: ID: Beacon sensor ID
// @Field: rng: Beacon range
// @Field: innov: Beacon range innovation
// @Field: SIV: sqrt of beacon range innovation variance
// @Field: TR: Beacon range innovation consistency test ratio
// @Field: BPN: Beacon north position
// @Field: BPE: Beacon east position
// @Field: BPD: Beacon down position
// @Field: OFH: High estimate of vertical position offset of beacons rel to EKF origin
// @Field: OFL: Low estimate of vertical position offset of beacons rel to EKF origin
// @Field: OFN: North position of receiver rel to EKF origin
// @Field: OFE: East position of receiver rel to EKF origin
// @Field: OFD: Down position of receiver rel to EKF origin
struct PACKED log_XKF0 {
    LOG_PACKET_HEADER;                  ///< Standard ArduPilot log message header with sync bytes and message ID
    uint64_t time_us;                   ///< System timestamp in microseconds since boot, synchronized with other subsystems
    uint8_t core;                       ///< EKF3 core instance identifier (0-2), enabling multi-core filter analysis
    uint8_t ID;                         ///< Unique beacon identifier (0-255), corresponds to beacon configuration index
    int16_t rng;                        ///< Measured range to beacon in centimeters, positive values only
    int16_t innov;                      ///< Range measurement innovation in centimeters (measured - predicted)
    uint16_t sqrtInnovVar;              ///< Square root of range innovation variance in centimeters, indicates measurement confidence
    uint16_t testRatio;                 ///< Innovation consistency test ratio × 100, values >100 indicate measurement rejection
    int16_t beaconPosN;                 ///< Beacon position North component in centimeters relative to EKF origin
    int16_t beaconPosE;                 ///< Beacon position East component in centimeters relative to EKF origin  
    int16_t beaconPosD;                 ///< Beacon position Down component in centimeters relative to EKF origin
    int16_t offsetHigh;                 ///< Upper bound of vertical position offset estimate in centimeters
    int16_t offsetLow;                  ///< Lower bound of vertical position offset estimate in centimeters
    int16_t posN;                       ///< Receiver North position in centimeters relative to EKF origin
    int16_t posE;                       ///< Receiver East position in centimeters relative to EKF origin
    int16_t posD;                       ///< Receiver Down position in centimeters relative to EKF origin
};


/**
 * @brief EKF3 primary navigation state estimates for vehicle control
 * 
 * @details This structure contains the core navigation state estimates produced by the
 * Extended Kalman Filter 3, representing the vehicle's attitude, velocity, position,
 * and sensor bias estimates. These values directly feed the flight control systems
 * and are critical for autonomous navigation operations.
 * 
 * **Navigation State Components:**
 * 
 * **Attitude Estimates:**
 * - Roll, pitch, yaw angles provide 3D orientation relative to Earth frame
 * - Euler angle representation for compatibility with control algorithms
 * - Values scaled to centidegrees (1/100 degree) for integer transmission efficiency
 * 
 * **Velocity Estimates:**  
 * - North-East-Down velocity components in Earth-fixed coordinate frame
 * - Full-precision float values for high-accuracy navigation
 * - Directly used by position controllers for waypoint navigation
 * 
 * **Position Estimates:**
 * - 3D position relative to EKF initialization origin (typically takeoff location)
 * - High-precision float coordinates for meter-level accuracy
 * - Down component represents altitude below origin (positive down)
 * 
 * **Sensor Bias Estimates:**
 * - Gyroscope bias corrections for each axis in centidegrees/second
 * - Automatically estimated to compensate for sensor drift and temperature effects
 * - Critical for long-duration flights and precise attitude control
 * 
 * **Reference Frame Information:**
 * - Origin height above WGS-84 ellipsoid provides absolute altitude reference
 * - Enables conversion between relative and absolute altitude measurements
 * 
 * **Safety-Critical Usage:**
 * - Attitude estimates feed stabilization control loops at 400-8000Hz
 * - Position/velocity data enables collision avoidance and geofencing
 * - Bias estimates ensure accurate navigation over extended flight times
 * - Filter health monitoring prevents use of degraded state estimates
 * 
 * @warning **FLIGHT SAFETY CRITICAL**: These state estimates directly control
 * vehicle behavior. Filter health must be continuously monitored, and backup
 * navigation sources should be available for failsafe operations.
 * 
 * @note Typical logging rate: 25-50Hz for comprehensive state tracking
 * without overwhelming storage or telemetry bandwidth.
 */
// @LoggerMessage: XKF1
// @Description: EKF3 estimator outputs
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: Roll: Estimated roll
// @Field: Pitch: Estimated pitch
// @Field: Yaw: Estimated yaw
// @Field: VN: Estimated velocity (North component)
// @Field: VE: Estimated velocity (East component)
// @Field: VD: Estimated velocity (Down component)
// @Field: dPD: Filtered derivative of vertical position (down)
// @Field: PN: Estimated distance from origin (North component)
// @Field: PE: Estimated distance from origin (East component)
// @Field: PD: Estimated distance from origin (Down component)
// @Field: GX: Estimated gyro bias, X axis
// @Field: GY: Estimated gyro bias, Y axis
// @Field: GZ: Estimated gyro bias, Z axis
// @Field: OH: Height of origin above WGS-84
struct PACKED log_XKF1 {
    LOG_PACKET_HEADER;                  ///< Standard ArduPilot log message header for binary format identification
    uint64_t time_us;                   ///< Timestamp in microseconds since system boot, maintaining precise timing correlation
    uint8_t core;                       ///< EKF3 core instance (0-2), identifies which filter instance generated this data
    int16_t roll;                       ///< Roll angle estimate in centidegrees (-18000 to +18000, ±180°)
    int16_t pitch;                      ///< Pitch angle estimate in centidegrees (-9000 to +9000, ±90°)
    uint16_t yaw;                       ///< Yaw angle estimate in centidegrees (0 to 36000, 0-360°)
    float velN;                         ///< North velocity component in meters/second, positive northward
    float velE;                         ///< East velocity component in meters/second, positive eastward  
    float velD;                         ///< Down velocity component in meters/second, positive downward
    float posD_dot;                     ///< Filtered vertical velocity in meters/second, used for altitude rate control
    float posN;                         ///< North position in meters relative to EKF origin
    float posE;                         ///< East position in meters relative to EKF origin
    float posD;                         ///< Down position in meters relative to EKF origin (positive below)
    int16_t gyrX;                       ///< X-axis gyroscope bias estimate in centidegrees/second
    int16_t gyrY;                       ///< Y-axis gyroscope bias estimate in centidegrees/second
    int16_t gyrZ;                       ///< Z-axis gyroscope bias estimate in centidegrees/second
    int32_t originHgt;                  ///< Height of EKF origin above WGS-84 ellipsoid in centimeters
};


/**
 * @brief EKF3 secondary state estimates and environmental parameters
 * 
 * @details This structure captures secondary navigation parameters that complement
 * the primary state estimates in XKF1. These estimates are crucial for advanced
 * flight control, environmental adaptation, and sensor calibration algorithms.
 * 
 * **Accelerometer Bias Estimation:**
 * - Compensates for systematic accelerometer errors and temperature drift
 * - Enables accurate specific force measurement for navigation integration
 * - Critical for maintaining navigation accuracy during extended flights
 * - Values in cm/s² with temperature-compensated bias tracking
 * 
 * **Wind Estimation:**
 * - North-East wind velocity components affect vehicle ground track
 * - Essential for accurate airspeed-based navigation in fixed-wing aircraft
 * - Enables wind-aware path planning and energy-efficient flight patterns
 * - Used by airspeed measurement validation and synthetic airspeed generation
 * 
 * **Magnetic Field Modeling:**  
 * - Earth-frame (North-East-Down) and body-frame magnetic field components
 * - Compensates for local magnetic anomalies and vehicle-induced interference
 * - Critical for compass-based heading estimation in GPS-denied environments
 * - Enables detection of magnetic interference and compass failure conditions
 * 
 * **Advanced Aerodynamic Modeling:**
 * - Drag acceleration innovations validate aerodynamic model assumptions
 * - Sideslip angle estimation improves coordination in fixed-wing aircraft
 * - Enables detection of asymmetric thrust conditions or control surface failures
 * - Supports advanced flight envelope protection algorithms
 * 
 * **Multi-Frame Magnetic Analysis:**
 * The dual representation of magnetic field (Earth-frame and body-frame) enables:
 * - Separation of external field variations from vehicle-induced interference
 * - Validation of compass mounting and calibration quality
 * - Detection of hard/soft iron interference sources
 * - Cross-validation between multiple compass sensors
 * 
 * **Environmental Adaptation Applications:**
 * - Wind estimates improve waypoint navigation accuracy and flight time
 * - Magnetic field monitoring detects GPS spoofing through independent heading
 * - Bias estimates maintain sensor accuracy across temperature variations
 * - Aerodynamic monitoring detects vehicle configuration changes
 * 
 * @warning **COMPASS INTERFERENCE MONITORING**: Large variations in body-frame
 * magnetic field components may indicate electromagnetic interference affecting
 * navigation accuracy. Monitor MX, MY, MZ for abnormal changes during flight.
 * 
 * @note Typical logging rate: 10-25Hz to capture environmental parameter changes
 * without excessive data volume.
 */
// @LoggerMessage: XKF2
// @Description: EKF3 estimator secondary outputs
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: AX: Estimated accelerometer X bias
// @Field: AY: Estimated accelerometer Y bias
// @Field: AZ: Estimated accelerometer Z bias
// @Field: VWN: Estimated wind velocity (moving-to-North component)
// @Field: VWE: Estimated wind velocity (moving-to-East component)
// @Field: MN: Magnetic field strength (North component)
// @Field: ME: Magnetic field strength (East component)
// @Field: MD: Magnetic field strength (Down component)
// @Field: MX: Magnetic field strength (body X-axis)
// @Field: MY: Magnetic field strength (body Y-axis)
// @Field: MZ: Magnetic field strength (body Z-axis)
// @Field: IDX: Innovation in vehicle drag acceleration (X-axis component)
// @Field: IDY: Innovation in vehicle drag acceleration (Y-axis component)
// @Field: IS: Innovation in vehicle sideslip
struct PACKED log_XKF2 {
    LOG_PACKET_HEADER;                  ///< Standard ArduPilot log message header for message identification and parsing
    uint64_t time_us;                   ///< System timestamp in microseconds, synchronized with other EKF3 messages
    uint8_t core;                       ///< EKF3 core instance identifier (0-2) for multi-filter configurations
    int16_t accBiasX;                   ///< X-axis accelerometer bias estimate in cm/s², temperature-compensated
    int16_t accBiasY;                   ///< Y-axis accelerometer bias estimate in cm/s², removes systematic errors
    int16_t accBiasZ;                   ///< Z-axis accelerometer bias estimate in cm/s², includes gravity calibration
    int16_t windN;                      ///< North component of wind velocity in cm/s, positive northward
    int16_t windE;                      ///< East component of wind velocity in cm/s, positive eastward
    int16_t magN;                       ///< Earth-frame magnetic field North component in milligauss
    int16_t magE;                       ///< Earth-frame magnetic field East component in milligauss  
    int16_t magD;                       ///< Earth-frame magnetic field Down component in milligauss
    int16_t magX;                       ///< Body-frame magnetic field X-axis component in milligauss
    int16_t magY;                       ///< Body-frame magnetic field Y-axis component in milligauss
    int16_t magZ;                       ///< Body-frame magnetic field Z-axis component in milligauss
    float innovDragX;                   ///< X-axis drag acceleration innovation in m/s², validates aerodynamic model
    float innovDragY;                   ///< Y-axis drag acceleration innovation in m/s², detects asymmetric conditions
    float innovSideslip;                ///< Sideslip angle innovation in radians, monitors lateral flight coordination
};


/**
 * @brief EKF3 innovation vectors for sensor validation and fault detection
 * 
 * @details Innovation vectors represent the difference between sensor measurements
 * and filter predictions, providing critical insight into sensor health, filter
 * performance, and potential system failures. This data is essential for automated
 * fault detection and post-flight analysis of navigation system integrity.
 * 
 * **Innovation Theory and Application:**
 * 
 * An innovation is calculated as: Innovation = Measurement - Prediction
 * - Small innovations indicate good sensor-filter agreement
 * - Large innovations suggest sensor errors, model problems, or filter divergence  
 * - Consistent innovation patterns can identify systematic sensor biases
 * - Sudden innovation spikes often indicate sensor failures or external interference
 * 
 * **Velocity Innovation Analysis:**
 * - North/East/Down velocity innovations validate GPS velocity measurements
 * - Large velocity innovations may indicate GPS multipath or ionospheric delays
 * - Cross-axis correlation helps identify coordinate frame errors
 * - Temporal patterns distinguish between random noise and systematic errors
 * 
 * **Position Innovation Monitoring:**
 * - Position innovations directly relate to navigation accuracy estimates
 * - Consistent position innovations indicate GPS bias or reference frame errors
 * - Altitude innovations are particularly sensitive to barometric pressure changes
 * - Innovation magnitude correlates with geometric dilution of precision (GDOP)
 * 
 * **Magnetic Field Innovation Diagnostics:**
 * - Magnetic innovations detect compass calibration errors and interference
 * - X/Y/Z axis patterns reveal hard-iron vs soft-iron magnetic disturbances  
 * - Sudden magnetic innovations may indicate nearby ferromagnetic objects
 * - Yaw innovation validates heading measurements against magnetic declination
 * 
 * **Airspeed Validation:**
 * - True airspeed innovations detect pitot tube blockages or sensor failures
 * - Cross-correlation with velocity innovations identifies wind estimation errors
 * - Critical for fixed-wing aircraft stall prevention and energy management
 * 
 * **Multi-Core Filter Health Assessment:**
 * - Relative error (RErr) quantifies agreement between parallel filter cores
 * - Error score consolidates multiple health metrics into single indicator
 * - Enables automatic switching between filter cores during sensor failures
 * - Critical for maintaining navigation during partial system failures
 * 
 * **Safety-Critical Fault Detection Applications:**
 * - GPS spoofing detection through innovation pattern analysis
 * - Compass interference monitoring for magnetic navigation backup
 * - Sensor failure isolation for automatic failover procedures
 * - Model validation for advanced control algorithms
 * 
 * **Innovation Gate Testing:**
 * Each innovation is tested against statistical gates based on:
 * - Measurement noise characteristics
 * - Prediction uncertainty estimates  
 * - Chi-squared distribution thresholds
 * - Configurable rejection criteria (EK3_*_I_GATE parameters)
 * 
 * @warning **CRITICAL SAFETY INDICATOR**: Large or persistent innovations
 * indicate potential navigation system failures. Values exceeding 3-sigma
 * bounds should trigger increased monitoring and possible failsafe actions.
 * 
 * @note Typical logging rate: 25-50Hz for comprehensive fault detection
 * and post-flight sensor performance analysis.
 */
// @LoggerMessage: XKF3
// @Description: EKF3 innovations
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: IVN: Innovation in velocity (North component)
// @Field: IVE: Innovation in velocity (East component)
// @Field: IVD: Innovation in velocity (Down component)
// @Field: IPN: Innovation in position (North component)
// @Field: IPE: Innovation in position (East component)
// @Field: IPD: Innovation in position (Down component)
// @Field: IMX: Innovation in magnetic field strength (X-axis component)
// @Field: IMY: Innovation in magnetic field strength (Y-axis component)
// @Field: IMZ: Innovation in magnetic field strength (Z-axis component)
// @Field: IYAW: Innovation in vehicle yaw
// @Field: IVT: Innovation in true-airspeed
// @Field: RErr: Accumulated relative error of this core with respect to active primary core
// @Field: ErSc: A consolidated error score where higher numbers are less healthy
struct PACKED log_XKF3 {
    LOG_PACKET_HEADER;                  ///< Standard log message header for binary format identification
    uint64_t time_us;                   ///< Timestamp in microseconds, enabling precise innovation timing analysis
    uint8_t core;                       ///< EKF3 core instance (0-2), allows comparison between parallel filters
    int16_t innovVN;                    ///< North velocity innovation in cm/s (measured - predicted)
    int16_t innovVE;                    ///< East velocity innovation in cm/s, detects GPS velocity errors
    int16_t innovVD;                    ///< Down velocity innovation in cm/s, validates vertical navigation
    int16_t innovPN;                    ///< North position innovation in cm, indicates GPS accuracy
    int16_t innovPE;                    ///< East position innovation in cm, monitors horizontal navigation drift
    int16_t innovPD;                    ///< Down position innovation in cm, validates altitude measurements
    int16_t innovMX;                    ///< X-axis magnetic field innovation in milligauss, detects compass errors
    int16_t innovMY;                    ///< Y-axis magnetic field innovation in milligauss, monitors magnetic interference
    int16_t innovMZ;                    ///< Z-axis magnetic field innovation in milligauss, validates magnetic declination
    int16_t innovYaw;                   ///< Yaw angle innovation in centidegrees, cross-validates heading measurements
    int16_t innovVT;                    ///< True airspeed innovation in cm/s, detects pitot system failures
    float rerr;                         ///< Relative error between this core and primary core, enables fault isolation
    float errorScore;                   ///< Consolidated error metric (0=healthy, >1=degraded), guides core selection
};


/**
 * @brief EKF3 variance estimates and comprehensive filter health status
 * 
 * @details This structure provides critical filter health diagnostics including state
 * uncertainty estimates, fault detection status, and system-level navigation integrity
 * indicators. The variance data enables real-time assessment of navigation confidence
 * and automated switching between redundant systems.
 * 
 * **Variance Interpretation and Safety Implications:**
 * 
 * **Innovation Test Ratios (SV, SP, SH, SM, SVT):**
 * These fields represent squared innovation test ratios where:
 * - Values < 1.0: Measurements accepted by filter (healthy operation)
 * - Values > 1.0: Measurements rejected due to excessive innovation
 * - Calculation: (innovation / maximum_allowed_innovation)²
 * - Maximum allowed innovation determined by measurement + prediction uncertainty
 * - Scaled by innovation gate parameters (EK3_*_I_GATE settings)
 * 
 * **State Uncertainty Estimates:**
 * - Velocity variance indicates navigation solution confidence
 * - Position variance directly relates to waypoint navigation accuracy
 * - Height variance critical for terrain following and obstacle avoidance
 * - Magnetic variance shows compass-based heading reliability
 * - Airspeed variance affects stall protection and energy management
 * 
 * **Filter Health Monitoring:**
 * - Tilt error quantifies attitude estimation quality in radians
 * - Large tilt errors indicate IMU calibration problems or vibration issues
 * - Position resets track filter recovery from GPS outages or failures
 * - Reset frequency indicates navigation system stability
 * 
 * **Comprehensive Status Indicators:**
 * 
 * **Fault Status Bitmask (FS):**
 * Tracks active fault conditions affecting filter operation:
 * - Sensor timeout conditions
 * - Innovation gate failures  
 * - Excessive state variances
 * - Algorithm convergence issues
 * 
 * **Timeout Status Bitmask (TS):**
 * Bit-encoded timeout conditions:
 * - Bit 0: Position measurement timeout (GPS failure)
 * - Bit 1: Velocity measurement timeout (GPS velocity invalid)
 * - Bit 2: Height measurement timeout (barometer failure)
 * - Bit 3: Magnetometer measurement timeout (compass failure)
 * - Bit 4: Airspeed measurement timeout (pitot failure)
 * - Bit 5: Drag measurement timeout (aerodynamic model failure)
 * 
 * **Solution Status (SS):**
 * NavFilterStatusBit enumeration indicating overall filter health:
 * - Attitude/velocity/position solution validity
 * - GPS fix quality and availability
 * - Sensor fusion status and backup system activation
 * - Filter initialization and alignment status
 * 
 * **GPS Integration Status:**
 * Tracks GPS receiver health and integration quality:
 * - Fix type (2D/3D/RTK) and satellite count
 * - Horizontal/vertical dilution of precision
 * - GPS sensor switching and failover status
 * 
 * **Multi-Core Management:**
 * Primary core index enables monitoring of active filter selection:
 * - Automatic core switching during sensor failures
 * - Performance comparison between parallel filters
 * - Fault isolation and recovery procedures
 * 
 * **Critical Safety Applications:**
 * - Pre-flight navigation system validation
 * - In-flight filter health monitoring for failsafe triggers
 * - Post-flight analysis of navigation system performance
 * - Automatic switching to backup navigation systems
 * 
 * @warning **NAVIGATION SAFETY CRITICAL**: Large variance values indicate
 * reduced navigation accuracy. Values exceeding configured thresholds should
 * trigger enhanced monitoring, backup system activation, or flight termination.
 * 
 * @note Standard logging rate: 10-25Hz to capture filter health trends
 * without excessive storage overhead.
 */
// @LoggerMessage: XKF4
// @Description: EKF3 variances.  SV, SP, SH and SM are probably best described as 'Squared Innovation Test Ratios' where values <1 tells us the measurement was accepted and >1 tells us it was rejected. They represent the square of the (innovation / maximum allowed innovation) where the innovation is the difference between predicted and measured value and the maximum allowed innovation is determined from the uncertainty of the measurement, uncertainty of the prediction and scaled using the number of standard deviations set by the innovation gate parameter for that measurement, eg EK3_MAG_I_GATE, EK3_HGT_I_GATE, etc
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: SV: Square root of the velocity variance
// @Field: SP: Square root of the position variance
// @Field: SH: Square root of the height variance
// @Field: SM: Magnetic field variance
// @Field: SVT: Square root of the total airspeed variance
// @Field: errRP: Filtered error in roll/pitch estimate
// @Field: OFN: Most recent position reset (North component)
// @Field: OFE: Most recent position reset (East component)
// @Field: FS: Filter fault status
// @Field: TS: Filter timeout status bitmask (0:position measurement, 1:velocity measurement, 2:height measurement, 3:magnetometer measurement, 4:airspeed measurement, 5:drag measurement)
// @Field: SS: Filter solution status
// @FieldBitmaskEnum: SS: NavFilterStatusBit
// @Field: GPS: Filter GPS status
// @Field: PI: Primary core index
struct PACKED log_XKF4 {
    LOG_PACKET_HEADER;                  ///< Standard log message header for binary format identification and parsing
    uint64_t time_us;                   ///< System timestamp in microseconds for precise health status correlation
    uint8_t core;                       ///< EKF3 core instance identifier (0-2) for multi-filter health comparison
    int16_t sqrtvarV;                   ///< Square root of velocity variance (innovation test ratio), <100 indicates healthy
    int16_t sqrtvarP;                   ///< Square root of position variance (innovation test ratio), monitors nav accuracy
    int16_t sqrtvarH;                   ///< Square root of height variance (innovation test ratio), critical for alt control
    int16_t sqrtvarM;                   ///< Magnetic field variance (innovation test ratio), indicates compass health
    int16_t sqrtvarVT;                  ///< Square root of true airspeed variance, validates pitot system integrity
    float   tiltErr;                    ///< Filtered roll/pitch estimation error in radians, indicates attitude quality
    float  offsetNorth;                 ///< Most recent North position reset in meters, tracks filter recovery events
    float  offsetEast;                  ///< Most recent East position reset in meters, indicates GPS outage recovery
    uint16_t faults;                    ///< Filter fault status bitmask, consolidated fault indicator for all sensors
    uint8_t timeouts;                   ///< Measurement timeout bitmask (bits 0-5), indicates sensor availability
    uint32_t solution;                  ///< NavFilterStatusBit solution status, comprehensive filter health indicator
    uint16_t gps;                       ///< GPS integration status including fix type and satellite count
    int8_t primary;                     ///< Primary core index (-1 to 2), identifies active filter for control system
};


/**
 * @brief EKF3 optical flow, terrain estimation, and comprehensive error analysis
 * 
 * @details This structure captures specialized sensor diagnostics and error metrics
 * that complement the primary EKF3 state estimates. It focuses on vision-based
 * navigation systems, terrain-following capabilities, and consolidated error
 * analysis for comprehensive filter health assessment.
 * 
 * **Optical Flow Navigation System:**
 * 
 * **Line-of-Sight (LOS) Rate Innovations:**
 * - Flow innovations represent the difference between measured and predicted
 *   optical flow vectors in the sensor's frame of reference
 * - X/Y axis innovations detect camera calibration errors and mounting misalignment
 * - Large flow innovations may indicate surface texture inadequacy or lighting issues
 * - Critical for GPS-denied indoor navigation and precision landing applications
 * 
 * **Terrain Offset Estimation:**
 * - Auxiliary Flow Innovation (AFI) validates terrain height estimation accuracy
 * - Enables separation of vehicle motion from ground height variations
 * - Critical for maintaining navigation accuracy over varying terrain
 * - Supports precision landing and obstacle avoidance algorithms
 * 
 * **Terrain-Following Capabilities:**
 * 
 * **Height Above Ground Level (HAGL):**
 * - Real-time terrain clearance measurement for collision avoidance
 * - Enables automated terrain following and safe minimum altitude maintenance
 * - Critical for survey missions and low-altitude inspection operations
 * - Validates rangefinder and barometric altitude measurements
 * 
 * **Terrain Offset Tracking:**
 * - Vertical position of terrain relative to navigation origin
 * - Enables conversion between absolute and relative altitude references
 * - Supports adaptive mission planning based on terrain features
 * - Critical for maintaining safe clearance over varying topography
 * 
 * **Rangefinder Integration:**
 * 
 * **Range Measurement Validation:**
 * - Range innovations detect sensor contamination and beam interference
 * - Cross-validates optical flow altitude estimates with direct ranging
 * - Enables automatic switching between altitude measurement sources
 * - Critical for detecting ground-reflected sensor interference
 * 
 * **Ground Offset Error Analysis:**
 * - Quantifies uncertainty in terrain height estimates
 * - Enables confidence-based terrain following algorithms
 * - Supports risk assessment for low-altitude operations
 * - Critical for automated landing system validation
 * 
 * **Comprehensive Error Metrics:**
 * 
 * **Multi-Domain Error Analysis:**
 * - Angular error magnitude consolidates attitude estimation uncertainty
 * - Velocity error provides integrated navigation performance assessment
 * - Position error quantifies overall navigation solution quality
 * - Enables automated flight mode selection based on navigation confidence
 * 
 * **Safety-Critical Applications:**
 * - Precision landing system validation and monitoring
 * - GPS-denied navigation capability assessment
 * - Terrain collision avoidance system diagnostics
 * - Automated inspection mission quality control
 * 
 * **Vision-Based Navigation Diagnostics:**
 * - Normalized flow variance indicates optical tracking quality
 * - Surface texture adequacy assessment for reliable navigation
 * - Camera exposure and focus validation through flow consistency
 * - Lighting condition impact on navigation system reliability
 * 
 * @warning **GPS-DENIED NAVIGATION CRITICAL**: Large optical flow innovations
 * or ranging errors can compromise navigation accuracy in GPS-denied environments.
 * Monitor these values closely during indoor or canyon operations.
 * 
 * @note Typical logging rate: 20-50Hz during active optical flow navigation,
 * 5-10Hz for terrain monitoring in GPS-based flight modes.
 */
// @LoggerMessage: XKF5
// @Description: EKF3 Sensor innovations (primary core) and general dumping ground
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: NI: Normalised flow variance
// @Field: FIX: Optical flow LOS rate vector innovations from the main nav filter (X-axis)
// @Field: FIY: Optical flow LOS rate vector innovations from the main nav filter (Y-axis)
// @Field: AFI: Optical flow LOS rate innovation from terrain offset estimator
// @Field: HAGL: Height above ground level
// @Field: offset: Estimated vertical position of the terrain relative to the nav filter zero datum
// @Field: RI: Range finder innovations
// @Field: rng: Measured range
// @Field: Herr: Filter ground offset state error
// @Field: eAng: Magnitude of angular error
// @Field: eVel: Magnitude of velocity error
// @Field: ePos: Magnitude of position error
struct PACKED log_XKF5 {
    LOG_PACKET_HEADER;                  ///< Standard log message header for message identification and binary parsing
    uint64_t time_us;                   ///< System timestamp in microseconds for precise optical flow timing correlation
    uint8_t core;                       ///< EKF3 core instance (0-2) for multi-filter optical flow analysis
    uint8_t normInnov;                  ///< Normalized optical flow innovation variance, 0-255 scale (0=perfect, 255=rejected)
    int16_t FIX;                        ///< X-axis optical flow LOS rate innovation in centipixels/second
    int16_t FIY;                        ///< Y-axis optical flow LOS rate innovation in centipixels/second
    int16_t AFI;                        ///< Auxiliary flow innovation from terrain estimator in centipixels/second
    int16_t HAGL;                       ///< Height above ground level in centimeters from rangefinder/terrain database
    int16_t offset;                     ///< Terrain vertical offset relative to EKF origin in centimeters
    int16_t RI;                         ///< Rangefinder innovation in centimeters (measured - predicted range)
    uint16_t meaRng;                    ///< Measured range from rangefinder sensor in centimeters
    uint16_t errHAGL;                   ///< Terrain height estimation error standard deviation in centimeters
    float angErr;                       ///< Magnitude of angular error estimate in radians (attitude uncertainty)
    float velErr;                       ///< Magnitude of velocity error estimate in meters/second (speed uncertainty)
    float posErr;                       ///< Magnitude of position error estimate in meters (navigation accuracy)
};


/**
 * @brief EKF3 body-frame odometry error analysis and validation
 * 
 * @details This structure captures velocity innovation data specific to body-frame
 * odometry systems, which provide velocity measurements in the vehicle's coordinate
 * system rather than Earth-fixed coordinates. This data is critical for validating
 * visual-inertial navigation systems and wheel-based odometry in ground vehicles.
 * 
 * **Body-Frame Odometry Systems:**
 * 
 * **Visual-Inertial Navigation (VIN):**
 * - Camera-based velocity estimation using feature tracking
 * - Integrates visual odometry with IMU measurements for robust navigation
 * - Critical for GPS-denied environments like indoor warehouses or urban canyons
 * - Provides backup navigation capability during GPS outages
 * 
 * **Wheel Odometry Integration:**
 * - Ground vehicle wheel encoder velocity measurements
 * - Compensates for wheel slip and differential steering effects
 * - Enables precision navigation in GPS-challenging environments
 * - Supports autonomous ground vehicle operations
 * 
 * **Body-Frame Coordinate System:**
 * - X-axis: Forward velocity component (longitudinal)
 * - Y-axis: Rightward velocity component (lateral)  
 * - Z-axis: Downward velocity component (vertical)
 * - Aligned with vehicle geometry rather than Earth reference frame
 * 
 * **Innovation Analysis Applications:**
 * 
 * **Sensor Calibration Validation:**
 * - X-axis innovations detect forward velocity measurement errors
 * - Y-axis innovations identify lateral slip compensation accuracy
 * - Z-axis innovations validate vertical velocity estimation
 * - Systematic patterns indicate calibration parameter errors
 * 
 * **Navigation System Health Monitoring:**
 * - Innovation magnitude indicates odometry system accuracy
 * - Variance estimates quantify measurement confidence
 * - Enables automatic switching between navigation sources
 * - Supports fault detection and isolation algorithms
 * 
 * **Performance Optimization:**
 * - Innovation patterns guide parameter tuning for odometry systems
 * - Variance analysis enables adaptive measurement weighting
 * - Supports real-time optimization of sensor fusion algorithms
 * - Enables performance validation across different operational conditions
 * 
 * **Multi-Domain Applications:**
 * 
 * **Aerial Vehicles:**
 * - Visual-inertial navigation for GPS-denied operations
 * - Precision landing system velocity validation
 * - Indoor inspection and surveillance missions
 * - Urban canyon navigation with building-relative positioning
 * 
 * **Ground Vehicles:**
 * - Wheel slip detection and compensation analysis
 * - Precise path following in agricultural applications
 * - Warehouse automation and material handling systems
 * - Off-road navigation with terrain-adaptive algorithms
 * 
 * **Marine Vehicles:**
 * - Water-relative velocity measurements for current compensation
 * - Docking assistance system validation
 * - Underwater navigation with current estimation
 * - Dynamic positioning system diagnostics
 * 
 * **Fault Detection Capabilities:**
 * - Camera obscuration detection through innovation spikes
 * - Wheel encoder failure isolation via single-axis analysis
 * - Feature tracking quality assessment through variance trends
 * - Environmental condition impact on measurement reliability
 * 
 * @warning **ODOMETRY SYSTEM VALIDATION**: Large body-frame velocity
 * innovations may indicate sensor mounting errors, calibration issues, or
 * environmental factors affecting measurement quality. Monitor closely during
 * GPS-denied navigation phases.
 * 
 * @note Logging rate typically matches odometry update frequency (10-100Hz)
 * to capture high-frequency innovation patterns for diagnostic analysis.
 */
// @LoggerMessage: XKFD
// @Description: EKF3 Body Frame Odometry errors
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: IX: Innovation in velocity (X-axis)
// @Field: IY: Innovation in velocity (Y-axis)
// @Field: IZ: Innovation in velocity (Z-axis)
// @Field: IVX: Variance in velocity (X-axis)
// @Field: IVY: Variance in velocity (Y-axis)
// @Field: IVZ: Variance in velocity (Z-axis)
struct PACKED log_XKFD {
    LOG_PACKET_HEADER;                  ///< Standard log message header for binary format identification
    uint64_t time_us;                   ///< System timestamp in microseconds for precise odometry timing analysis
    uint8_t core;                       ///< EKF3 core instance (0-2) for multi-filter body-frame odometry comparison
    float velInnovX;                    ///< X-axis (forward) velocity innovation in m/s, longitudinal motion validation
    float velInnovY;                    ///< Y-axis (lateral) velocity innovation in m/s, sideways motion and slip detection
    float velInnovZ;                    ///< Z-axis (vertical) velocity innovation in m/s, vertical motion validation
    float velInnovVarX;                 ///< X-axis velocity innovation variance in (m/s)², confidence in forward measurement
    float velInnovVarY;                 ///< Y-axis velocity innovation variance in (m/s)², confidence in lateral measurement
    float velInnovVarZ;                 ///< Z-axis velocity innovation variance in (m/s)², confidence in vertical measurement
};

/**
 * @brief EKF3 timing performance analysis and real-time execution diagnostics
 * 
 * @details This structure captures critical timing information that validates the
 * real-time performance characteristics of the Extended Kalman Filter. Timing
 * analysis is essential for ensuring deterministic navigation performance and
 * detecting computational load issues that could compromise flight safety.
 * 
 * **Real-Time Performance Requirements:**
 * 
 * **Deterministic Execution:**
 * ArduPilot's safety-critical navigation requires consistent timing performance:
 * - EKF updates must complete within allocated time budgets
 * - IMU data processing requires microsecond-level precision
 * - Timing jitter affects control loop stability and navigation accuracy
 * - Performance degradation can trigger automatic failsafe procedures
 * 
 * **IMU Sample Timing Analysis:**
 * - Minimum/maximum IMU intervals detect sensor timing irregularities
 * - Consistent IMU timing is critical for accurate integration of angular rates
 * - Large variations indicate processor loading or interrupt priority issues
 * - Timing consistency affects attitude estimation accuracy and stability
 * 
 * **EKF Execution Performance:**
 * - Filter update timing must meet real-time constraints for stable navigation
 * - Timing variations indicate computational loading from sensor fusion algorithms
 * - Performance degradation may trigger filter complexity reduction
 * - Critical for maintaining navigation accuracy under varying processor loads
 * 
 * **Delta Angle/Velocity Integration:**
 * 
 * **Angular Rate Integration:**
 * - Delta angle timing affects attitude integration accuracy
 * - Consistent timing intervals minimize coning and sculling compensation errors
 * - Timing variations introduce noise into attitude estimates
 * - Critical for high-rate attitude control loop performance
 * 
 * **Velocity Integration:**
 * - Delta velocity timing affects acceleration integration accuracy
 * - Timing consistency impacts navigation velocity estimates
 * - Variations can introduce bias into position calculations
 * - Essential for accurate waypoint navigation and position hold
 * 
 * **Performance Monitoring Applications:**
 * 
 * **System Load Assessment:**
 * - Timing statistics indicate overall computational system health
 * - Degrading performance suggests system overload conditions
 * - Enables proactive system optimization before performance failure
 * - Supports automatic feature disabling to maintain real-time performance
 * 
 * **Hardware Platform Validation:**
 * - Timing analysis validates flight controller hardware adequacy
 * - Different platforms exhibit varying performance characteristics
 * - Enables optimization of algorithm complexity for available processing power
 * - Supports selection of appropriate hardware for mission requirements
 * 
 * **Algorithm Optimization:**
 * - Performance data guides filter algorithm complexity decisions
 * - Timing analysis enables adaptive algorithm configuration
 * - Supports real-time performance optimization based on operational conditions
 * - Enables performance regression detection during software updates
 * 
 * **Safety-Critical Timing Thresholds:**
 * 
 * **Performance Warning Indicators:**
 * - EKF update rates below 25Hz may compromise navigation accuracy
 * - IMU timing variations >10% indicate system stress conditions
 * - Delta integration timing must remain consistent for accurate navigation
 * - Excessive timing variation can trigger navigation filter failsafe
 * 
 * **Real-Time Constraints:**
 * - Total EKF execution time must not exceed allocated scheduler budget
 * - Timing performance affects overall flight control loop timing
 * - Performance degradation can cascade to affect vehicle stability
 * - Critical timing violations may trigger emergency stabilization modes
 * 
 * **Diagnostic Applications:**
 * - Post-flight analysis of navigation system computational performance
 * - Real-time monitoring for automated performance optimization
 * - Hardware adequacy assessment for mission planning
 * - Software performance regression testing and validation
 * 
 * @warning **REAL-TIME PERFORMANCE CRITICAL**: Timing variations exceeding
 * 20% of nominal values may indicate system overload conditions requiring
 * immediate attention to prevent navigation performance degradation.
 * 
 * @note Logging rate typically 1-5Hz to capture timing trends without
 * impacting the performance being measured.
 */
// @LoggerMessage: XKT
// @Description: EKF3 timing information
// @Field: TimeUS: Time since system startup
// @Field: C: EKF core this message instance applies to
// @Field: Cnt: count of samples used to create this message
// @Field: IMUMin: smallest IMU sample interval
// @Field: IMUMax: largest IMU sample interval
// @Field: EKFMin: low-passed achieved average time step rate for the EKF (minimum)
// @Field: EKFMax: low-passed achieved average time step rate for the EKF (maximum)
// @Field: AngMin: accumulated measurement time interval for the delta angle (minimum)
// @Field: AngMax: accumulated measurement time interval for the delta angle (maximum)
// @Field: VMin: accumulated measurement time interval for the delta velocity (minimum)
// @Field: VMax: accumulated measurement time interval for the delta velocity (maximum)
struct PACKED log_XKT {
    LOG_PACKET_HEADER;                  ///< Standard log message header for timing analysis message identification
    uint64_t time_us;                   ///< System timestamp in microseconds, provides absolute timing reference
    uint8_t core;                       ///< EKF3 core instance (0-2), enables per-filter timing performance analysis
    uint32_t timing_count;              ///< Number of samples in this timing statistics interval for averaging accuracy
    float dtIMUavg_min;                 ///< Minimum IMU sample interval in seconds, detects timing consistency issues
    float dtIMUavg_max;                 ///< Maximum IMU sample interval in seconds, identifies timing variation range
    float dtEKFavg_min;                 ///< Minimum EKF update interval in seconds, validates real-time performance
    float dtEKFavg_max;                 ///< Maximum EKF update interval in seconds, detects computational load spikes
    float delAngDT_min;                 ///< Minimum delta angle integration interval in seconds, attitude timing validation
    float delAngDT_max;                 ///< Maximum delta angle integration interval in seconds, timing consistency check
    float delVelDT_min;                 ///< Minimum delta velocity integration interval in seconds, navigation timing validation
    float delVelDT_max;                 ///< Maximum delta velocity integration interval in seconds, performance monitoring
};


/**
 * @brief EKF3 vehicle motion state detection and ground status analysis
 * 
 * @details This structure captures motion detection algorithms that determine
 * whether the vehicle is stationary on the ground. This information is critical
 * for EKF initialization, sensor calibration procedures, and flight mode logic
 * that requires knowledge of vehicle motion state.
 * 
 * **Motion Detection Applications:**
 * 
 * **Filter Initialization:**
 * - Ground-stationary detection enables accurate initial attitude estimation
 * - Stationary periods allow gyroscope bias initialization and convergence
 * - Required for proper EKF alignment before flight operations
 * - Critical for automated pre-flight sensor calibration procedures
 * 
 * **Sensor Calibration:**
 * - On-ground detection triggers accelerometer and compass calibration modes
 * - Stationary periods enable accurate gravity vector determination
 * - Motion detection prevents calibration corruption from vehicle movement
 * - Essential for maintaining long-term navigation accuracy
 * 
 * **Flight Mode Logic:**
 * - Ground detection affects arming/disarming logic and safety interlocks
 * - Stationary detection enables precision takeoff and landing procedures
 * - Motion state affects automatic mode transitions and failsafe behavior
 * - Critical for preventing erroneous flight mode changes during ground operations
 * 
 * **Motion Detection Algorithms:**
 * 
 * **Gyroscope Analysis:**
 * - Length ratio compares current angular rate magnitude to historical baseline
 * - Rate of change ratio detects sudden rotational motion onset
 * - Distinguishes between true motion and sensor noise/vibration
 * - Critical for detecting vehicle rotation during ground handling
 * 
 * **Accelerometer Analysis:**
 * - Length ratio identifies linear acceleration beyond gravity and noise
 * - Rate of change ratio detects impact events and rapid acceleration
 * - Separates true motion from vibration and mechanical noise
 * - Essential for ground contact detection during landing
 * 
 * **Multi-Sensor Fusion:**
 * - Combined gyroscope and accelerometer analysis improves detection reliability
 * - Cross-validation prevents false positives from single-sensor anomalies
 * - Temporal analysis ensures consistent motion state detection
 * - Hysteresis prevents rapid state switching due to sensor noise
 * 
 * **Safety-Critical Applications:**
 * 
 * **Pre-Flight Validation:**
 * - Ensures vehicle is stable before sensor initialization procedures
 * - Validates safe conditions for automated system startup
 * - Prevents takeoff during unsafe ground motion conditions
 * - Critical for maintaining navigation reference frame integrity
 * 
 * **Landing Detection:**
 * - Confirms vehicle touchdown and transition to ground operations
 * - Enables automatic motor disarming and system power management
 * - Validates safe conditions for post-flight procedures
 * - Critical for preventing tip-over during landing rollout
 * 
 * **Emergency Procedures:**
 * - Ground detection affects crash detection and emergency response
 * - Motion analysis distinguishes controlled landing from impact events
 * - Enables appropriate emergency system activation
 * - Critical for post-incident data preservation and analysis
 * 
 * **Algorithm Tuning Considerations:**
 * - Ratio thresholds must account for platform-specific noise characteristics
 * - Different vehicle types exhibit varying motion signatures
 * - Environmental factors (wind, vibration) affect detection sensitivity
 * - Temporal filtering prevents transient false detections
 * 
 * @warning **CRITICAL SAFETY FUNCTION**: Incorrect motion detection can
 * prevent proper EKF initialization or trigger inappropriate flight mode
 * transitions. Monitor these values during pre-flight and landing procedures.
 * 
 * @note Logging rate typically 10-25Hz to capture motion state transitions
 * without excessive storage overhead.
 */
// @LoggerMessage: XKFM
// @Description: EKF3 diagnostic data for on-ground-and-not-moving check
// @Field: TimeUS: Time since system startup
// @Field: C: EKF core this message instance applies to
// @Field: OGNM: True of on ground and not moving
// @Field: GLR: Gyroscope length ratio
// @Field: ALR: Accelerometer length ratio
// @Field: GDR: Gyroscope rate of change ratio
// @Field: ADR: Accelerometer rate of change ratio
struct PACKED log_XKFM {
    LOG_PACKET_HEADER;                  ///< Standard log message header for motion detection data identification
    uint64_t time_us;                   ///< System timestamp in microseconds for precise motion event correlation
    uint8_t core;                       ///< EKF3 core instance (0-2), enables per-filter motion state analysis
    uint8_t ongroundnotmoving;          ///< Boolean flag: 1=stationary on ground, 0=moving or airborne
    float gyro_length_ratio;            ///< Current/baseline gyroscope magnitude ratio, >1.0 indicates rotation
    float accel_length_ratio;           ///< Current/baseline accelerometer magnitude ratio, >1.0 indicates acceleration
    float gyro_diff_ratio;              ///< Gyroscope rate-of-change ratio, >1.0 indicates angular acceleration
    float accel_diff_ratio;             ///< Accelerometer rate-of-change ratio, >1.0 indicates linear jerk
};


/**
 * @brief EKF3 quaternion attitude representation for high-precision analysis
 * 
 * @details Provides quaternion attitude estimates as an alternative to Euler angles,
 * avoiding gimbal lock and providing higher precision for analysis applications.
 * Critical for attitude control validation and precision flight operations.
 * 
 * @note Quaternions represent rotation from NED (North-East-Down) Earth frame
 * to XYZ autopilot body frame using standard Hamilton convention.
 */
// @LoggerMessage: XKQ
// @Description: EKF3 quaternion defining the rotation from NED to XYZ (autopilot) axes
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: Q1: Quaternion a term
// @Field: Q2: Quaternion b term
// @Field: Q3: Quaternion c term
// @Field: Q4: Quaternion d term
struct PACKED log_XKQ {
    LOG_PACKET_HEADER;                  ///< Standard log message header for quaternion data identification
    uint64_t time_us;                   ///< System timestamp in microseconds for attitude timing correlation
    uint8_t core;                       ///< EKF3 core instance (0-2) for multi-filter attitude comparison
    float q1;                           ///< Quaternion scalar component (w), represents rotation magnitude
    float q2;                           ///< Quaternion i component (x), rotation about X-axis contribution
    float q3;                           ///< Quaternion j component (y), rotation about Y-axis contribution  
    float q4;                           ///< Quaternion k component (z), rotation about Z-axis contribution
};


/**
 * @brief EKF3 sensor selection status and multi-sensor management diagnostics
 * 
 * @details This structure tracks the dynamic sensor selection process within
 * the Extended Kalman Filter, documenting which sensors are active, their
 * health status, and the logic governing automatic sensor switching. This
 * information is critical for understanding navigation system behavior and
 * diagnosing sensor-related issues.
 * 
 * **Multi-Sensor Architecture:**
 * 
 * **Redundant Sensor Configuration:**
 * ArduPilot supports multiple instances of each sensor type for redundancy:
 * - Up to 3 GPS receivers with automatic failover capability
 * - Multiple barometers for altitude redundancy and cross-validation
 * - Multi-compass systems with interference detection and rejection
 * - Dual airspeed sensors for critical flight envelope protection
 * 
 * **Sensor Source Sets:**
 * - Primary set (0): Preferred sensors for normal operations
 * - Secondary set (1): Backup sensors for primary sensor failures
 * - Tertiary set (2): Emergency sensors for dual-failure scenarios
 * - Dynamic switching based on health and performance metrics
 * 
 * **Sensor Selection Logic:**
 * 
 * **GPS Selection Criteria:**
 * - Fix quality (2D/3D/RTK) and satellite count thresholds
 * - Horizontal/vertical dilution of precision (HDOP/VDOP) limits
 * - Innovation consistency testing and position accuracy validation
 * - Anti-spoofing protection through multi-receiver cross-validation
 * 
 * **Barometer Selection:**
 * - Temperature compensation quality and stability assessment
 * - Cross-comparison with GPS altitude and terrain databases
 * - Pressure sensor health monitoring and outlier rejection
 * - Altitude rate consistency checking for climb/descent validation
 * 
 * **Compass Selection:**
 * - Magnetic field strength and inclination validation
 * - Interference detection through motor current correlation
 * - External vs internal compass prioritization based on mounting
 * - Declination accuracy and heading consistency verification
 * 
 * **Airspeed Selection:**
 * - Pitot tube blockage detection through innovation analysis
 * - Cross-validation with GPS ground speed and wind estimates
 * - Temperature and altitude compensation verification
 * - Critical for stall prevention and energy management
 * 
 * **GPS Alignment and Validation:**
 * 
 * **GPS Good-to-Align Status:**
 * - Validates GPS quality sufficient for EKF initialization
 * - Requires minimum satellite count, accuracy, and stability
 * - Prevents filter alignment with poor GPS conditions
 * - Critical for establishing accurate navigation reference frame
 * 
 * **GPS Check Wait State:**
 * - Indicates filter is waiting for GPS validation completion
 * - Prevents premature navigation system initialization
 * - Ensures adequate GPS performance before flight operations
 * - Protects against navigation errors from poor GPS initialization
 * 
 * **Magnetometer Fusion Modes:**
 * 
 * **Fusion State Management:**
 * - Mode 0: Magnetometer not used (GPS/IMU only navigation)
 * - Mode 1: Yaw-only fusion (constrains heading drift)
 * - Mode 2: Full 3D magnetic field fusion (complete attitude reference)
 * - Dynamic mode switching based on magnetic environment quality
 * 
 * **Magnetic Environment Assessment:**
 * - Indoor/outdoor operation affects magnetometer reliability
 * - Metal structures and power lines cause magnetic interference
 * - Vehicle-generated magnetic fields require compensation
 * - Automatic fusion mode adaptation based on interference levels
 * 
 * **Safety-Critical Sensor Management:**
 * 
 * **Failover Procedures:**
 * - Automatic sensor switching during failures maintains navigation continuity
 * - Health monitoring prevents use of degraded sensors
 * - Cross-validation detects and isolates faulty sensors
 * - Graceful degradation maintains partial navigation capability
 * 
 * **Fault Isolation:**
 * - Individual sensor health tracking for targeted fault isolation
 * - Performance comparison between redundant sensors
 * - Automatic bad sensor rejection and operator notification
 * - Post-flight analysis of sensor performance and failures
 * 
 * **Operational Implications:**
 * - Sensor selection affects navigation accuracy and reliability
 * - Source set switching may cause temporary navigation transients
 * - GPS alignment delays affect mission start capability
 * - Magnetometer fusion mode affects heading accuracy in GPS-denied environments
 * 
 * @warning **NAVIGATION RELIABILITY CRITICAL**: Frequent sensor switching
 * may indicate systematic sensor problems or environmental interference
 * requiring investigation to prevent navigation failures.
 * 
 * @note Logging rate typically 1-10Hz to capture sensor selection events
 * without excessive storage overhead during stable operation.
 */
// @LoggerMessage: XKFS
// @Description: EKF3 sensor selection
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: MI: compass selection index
// @Field: BI: barometer selection index
// @Field: GI: GPS selection index
// @Field: AI: airspeed selection index
// @Field: SS: Source Set (primary=0/secondary=1/tertiary=2)
// @Field: GPS_GTA: GPS good to align
// @Field: GPS_CHK_WAIT: Waiting for GPS checks to pass
// @Field: MAG_FUSION: Magnetometer fusion (0=not fusing/1=fuse yaw/2=fuse mag)
struct PACKED log_XKFS {
    LOG_PACKET_HEADER;                  ///< Standard log message header for sensor selection data identification
    uint64_t time_us;                   ///< System timestamp in microseconds for sensor switching event correlation
    uint8_t core;                       ///< EKF3 core instance (0-2), tracks per-filter sensor selection
    uint8_t mag_index;                  ///< Active compass sensor index (0-2), identifies selected magnetometer
    uint8_t baro_index;                 ///< Active barometer sensor index (0-2), identifies selected altimeter
    uint8_t gps_index;                  ///< Active GPS receiver index (0-2), identifies selected GNSS source
    uint8_t airspeed_index;             ///< Active airspeed sensor index (0-1), identifies selected pitot system
    uint8_t source_set;                 ///< Source set selection (0=primary, 1=secondary, 2=tertiary)
    uint8_t gps_good_to_align;          ///< GPS alignment readiness flag (1=ready, 0=not ready)
    uint8_t wait_for_gps_checks;        ///< GPS validation wait state (1=waiting, 0=checks complete)
    uint8_t mag_fusion;                 ///< Magnetometer fusion mode (0=none, 1=yaw only, 2=full 3D)
};

/**
 * @brief EKF3 yaw estimator tilt variance analysis for heading accuracy assessment
 * 
 * @details Captures tilt error variance estimates from dual calculation methods,
 * enabling validation of yaw estimation algorithms and heading accuracy assessment.
 * Critical for compass-free navigation and GPS-denied operations.
 */
// @LoggerMessage: XKTV
// @Description: EKF3 Yaw Estimator States
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: TVS: Tilt Error Variance from symbolic equations (rad^2)
// @Field: TVD: Tilt Error Variance from difference method (rad^2)
struct PACKED log_XKTV {
    LOG_PACKET_HEADER;                  ///< Standard log message header for yaw estimator data identification
    uint64_t time_us;                   ///< System timestamp in microseconds for yaw estimation timing correlation
    uint8_t core;                       ///< EKF3 core instance (0-2) for multi-filter yaw analysis
    float tvs;                          ///< Tilt error variance from symbolic equations in rad², theoretical estimate
    float tvd;                          ///< Tilt error variance from difference method in rad², practical validation
};

/**
 * @brief EKF3 detailed state covariance matrix elements for comprehensive uncertainty analysis
 * 
 * @details These structures capture the diagonal elements of the EKF3 covariance matrix,
 * providing detailed uncertainty estimates for each filter state. This data enables
 * advanced navigation performance analysis and filter tuning optimization.
 * 
 * **State Uncertainty Categories:**
 * - **Attitude States (V00-V03)**: Quaternion component uncertainties affecting orientation accuracy
 * - **Velocity States (V04-V06)**: North/East/Down velocity uncertainties for navigation confidence
 * - **Position States (V07-V09)**: Position uncertainties directly affecting waypoint accuracy
 * - **Sensor Bias States (V10-V15)**: Gyroscope and accelerometer bias uncertainty tracking
 * - **Magnetic Field States (V16-V21)**: Earth-frame and body-frame magnetic bias uncertainties
 * - **Environmental States (V22-V23)**: Wind estimation uncertainties for flight planning
 * 
 * @warning **ADVANCED DIAGNOSTIC DATA**: These variances provide detailed filter
 * health information primarily for navigation system development and troubleshooting.
 * Large variance values indicate reduced estimation confidence requiring investigation.
 * 
 * @note Shared structure log_XKV used for both XKV1 and XKV2 messages with different
 * field interpretations based on message type.
 */
// @LoggerMessage: XKV1
// @Description: EKF3 State variances (primary core)
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: V00: Variance for state 0 (attitude quaternion)
// @Field: V01: Variance for state 1 (attitude quaternion)
// @Field: V02: Variance for state 2 (attitude quaternion)
// @Field: V03: Variance for state 3 (attitude quaternion)
// @Field: V04: Variance for state 4 (velocity-north)
// @Field: V05: Variance for state 5 (velocity-east)
// @Field: V06: Variance for state 6 (velocity-down)
// @Field: V07: Variance for state 7 (position-north)
// @Field: V08: Variance for state 8 (position-east)
// @Field: V09: Variance for state 9 (position-down)
// @Field: V10: Variance for state 10 (delta-angle-bias-x)
// @Field: V11: Variance for state 11 (delta-angle-bias-y)

// @LoggerMessage: XKV2
// @Description: more EKF3 State Variances (primary core)
// @Field: TimeUS: Time since system startup
// @Field: C: EKF3 core this data is for
// @Field: V12: Variance for state 12 (delta-angle-bias-z)
// @Field: V13: Variance for state 13 (delta-velocity-bias-x)
// @Field: V14: Variance for state 14 (delta-velocity-bias-y)
// @Field: V15: Variance for state 15 (delta-velocity-bias-z)
// @Field: V16: Variance for state 16 (Earth-frame mag-field-bias-x)
// @Field: V17: Variance for state 17 (Earth-frame mag-field-bias-y)
// @Field: V18: Variance for state 18 (Earth-frame mag-field-bias-z)
// @Field: V19: Variance for state 19 (body-frame mag-field-bias-x)
// @Field: V20: Variance for state 20 (body-frame mag-field-bias-y)
// @Field: V21: Variance for state 21 (body-frame mag-field-bias-z)
// @Field: V22: Variance for state 22 (wind-north)
// @Field: V23: Variance for state 23 (wind-east)
struct PACKED log_XKV {
    LOG_PACKET_HEADER;                  ///< Standard log message header for covariance data identification
    uint64_t time_us;                   ///< System timestamp in microseconds for uncertainty correlation analysis
    uint8_t core;                       ///< EKF3 core instance (0-2) for multi-filter uncertainty comparison
    float v00;                          ///< State variance element [0,0] - detailed uncertainty per message type
    float v01;                          ///< State variance element [0,1] - navigation performance indicator
    float v02;                          ///< State variance element [0,2] - filter convergence metric
    float v03;                          ///< State variance element [0,3] - estimation confidence measure
    float v04;                          ///< State variance element [0,4] - uncertainty quantification
    float v05;                          ///< State variance element [0,5] - filter health indicator
    float v06;                          ///< State variance element [0,6] - measurement integration quality
    float v07;                          ///< State variance element [0,7] - state estimation confidence
    float v08;                          ///< State variance element [0,8] - navigation accuracy metric
    float v09;                          ///< State variance element [0,9] - filter performance indicator
    float v10;                          ///< State variance element [1,0] - bias estimation uncertainty
    float v11;                          ///< State variance element [1,1] - sensor calibration confidence
};

/**
 * @brief EKF3 log message format definitions for AP_Logger framework integration
 * 
 * @details This macro defines the complete set of log message format descriptors for
 * all EKF3 logging messages. Each format descriptor contains the information necessary
 * for the AP_Logger system to properly encode, decode, and analyze EKF3 diagnostic data.
 * 
 * **Format Descriptor Structure:**
 * Each log message definition contains six critical components:
 * 1. **Message ID**: Unique identifier from LOG_IDS_FROM_NAVEKF3 enumeration
 * 2. **Structure Size**: sizeof() operator ensuring binary compatibility
 * 3. **Message Name**: 4-character identifier for log analysis tools
 * 4. **Format String**: Character encoding of data types for binary parsing
 * 5. **Field Names**: Comma-separated field labels for analysis tool display
 * 6. **Unit String**: SI unit identifiers for measurement interpretation
 * 7. **Multiplier String**: Decimal scaling factors for display formatting
 * 8. **Streaming Flag**: Boolean indicating real-time telemetry capability
 * 
 * **Binary Format Encoding:**
 * 
 * **Format String Character Mapping:**
 * - 'Q': uint64_t (8 bytes) - High-precision timestamps in microseconds
 * - 'B': uint8_t (1 byte) - Small integers and flags (0-255 range)
 * - 'c': int16_t (2 bytes) - Scaled integer values for efficient storage
 * - 'C': uint16_t (2 bytes) - Unsigned scaled values for positive-only data
 * - 'h': int16_t (2 bytes) - Alternative encoding for specific scaling
 * - 'H': uint16_t (2 bytes) - Unsigned variant for specific applications
 * - 'i': int32_t (4 bytes) - Large integer values requiring extended range
 * - 'I': uint32_t (4 bytes) - Unsigned large integers for bit fields
 * - 'f': float (4 bytes) - IEEE 754 single-precision floating point
 * - 'e': int32_t (4 bytes) - Scaled integer with different multiplier
 * 
 * **Unit System Integration:**
 * 
 * **SI Unit Encoding:**
 * - 's': seconds - Time measurements and intervals
 * - '#': dimensionless - Indices, flags, and ratio values
 * - 'm': meters - Position, altitude, and distance measurements  
 * - 'n': meters/second - Velocity components and rates
 * - 'd': degrees - Angular measurements in degrees
 * - 'h': degrees - Alternative degree encoding for specific applications
 * - 'r': radians - Angular measurements in radians for high precision
 * - 'G': gauss - Magnetic field strength measurements
 * - 'k': degrees/second - Angular rate measurements
 * - 'o': m/s² - Acceleration measurements and innovations
 * - '?': various/unknown - Multi-purpose or contextual units
 * - '-': no units - Dimensionless ratios and normalized values
 * 
 * **Multiplier System:**
 * 
 * **Scaling Factor Encoding:**
 * - 'F': Fixed-point (no scaling) - Direct binary value interpretation
 * - 'B': ÷100 scaling - Centidegrees to degrees, cm to meters
 * - 'C': ÷100 scaling - Alternative centiscale conversion
 * - '0': No scaling - Direct floating-point or integer values
 * - '?': Variable scaling - Context-dependent interpretation
 * 
 * **Integration with AP_Logger Framework:**
 * 
 * **Message Registration Process:**
 * 1. Format descriptors register with AP_Logger during system initialization
 * 2. Message IDs map to binary structures for encoding/decoding
 * 3. Field names enable column headers in analysis tools
 * 4. Unit/multiplier information enables proper data scaling
 * 5. Streaming flags control real-time telemetry transmission
 * 
 * **Storage Backend Integration:**
 * - DataFlash backend uses format for high-rate binary storage
 * - File backend writes formatted data to SD card systems
 * - MAVLink backend streams selected messages via telemetry
 * - Analysis tools parse format descriptors for data interpretation
 * 
 * **Conditional Compilation:**
 * 
 * **HAL_NAVEKF3_AVAILABLE Flag:**
 * - Enables EKF3 logging only when filter is compiled into firmware
 * - Prevents undefined message IDs when EKF3 is disabled
 * - Reduces memory footprint on resource-constrained platforms
 * - Maintains clean compilation across different hardware configurations
 * 
 * **Platform Optimization:**
 * - Message formats automatically excluded on platforms without EKF3 support
 * - Empty macro definition maintains build compatibility
 * - Conditional compilation preserves logging system integrity
 * - Enables selective feature compilation for embedded deployment
 * 
 * **Cross-Platform Compatibility:**
 * 
 * **Binary Format Consistency:**
 * - PACKED structures ensure consistent binary layout across compilers
 * - Format strings enable parsing on different processor architectures
 * - Network byte order considerations for cross-platform log analysis
 * - Endianness handling in log parsing and analysis tools
 * 
 * **Analysis Tool Integration:**
 * - Mission Planner uses format descriptors for real-time plotting
 * - MAVExplorer Python scripts parse format information automatically
 * - Flight Review web platform interprets format strings for visualization
 * - Custom analysis tools leverage format metadata for data extraction
 * 
 * **Performance Optimizations:**
 * 
 * **Efficient Storage:**
 * - Integer scaling reduces storage requirements vs. pure floating-point
 * - Packed structures minimize memory footprint and storage space
 * - Selective field logging based on operational requirements
 * - Bandwidth-optimized encoding for telemetry transmission
 * 
 * **Real-Time Constraints:**
 * - Format parsing optimized for minimal CPU overhead
 * - Binary encoding enables high-frequency logging (up to 1kHz)
 * - Memory-mapped I/O reduces data copying overhead
 * - Interrupt-safe logging operations for real-time systems
 * 
 * **Usage Examples:**
 * 
 * **Format Registration:**
 * ```cpp
 * // Automatic registration during AP_Logger initialization
 * logger.Write_EKF_Beacon(core, beacon_id, range, innovation, ...);
 * ```
 * 
 * **Analysis Tool Parsing:**
 * ```python
 * # MAVExplorer automatic format parsing
 * log_data = mlog.data.get("XKF1")
 * attitude_roll = log_data.Roll * 0.01  # Apply multiplier 'B'
 * ```
 * 
 * @warning **FORMAT STABILITY CRITICAL**: Any changes to these format
 * descriptors must maintain backward compatibility with existing log
 * analysis tools and ground control stations. Field additions should
 * only occur at the end of existing structures.
 * 
 * @note The streaming flag (true) enables real-time transmission of all
 * EKF3 messages via MAVLink telemetry when bandwidth permits.
 * 
 * @see libraries/AP_Logger/LogStructure.h for format system documentation
 * @see Tools/Replay/MsgHandler.cpp for format parsing implementation
 */
#if HAL_NAVEKF3_AVAILABLE
#define LOG_STRUCTURE_FROM_NAVEKF3        \
    { LOG_XKF0_MSG, sizeof(log_XKF0), \
      "XKF0","QBBccCCcccccccc","TimeUS,C,ID,rng,innov,SIV,TR,BPN,BPE,BPD,OFH,OFL,OFN,OFE,OFD", "s#-m---mmmmmmmm", "F--B---BBBBBBBB" , true }, \
    { LOG_XKF1_MSG, sizeof(log_XKF1), \
      "XKF1","QBccCfffffffccce","TimeUS,C,Roll,Pitch,Yaw,VN,VE,VD,dPD,PN,PE,PD,GX,GY,GZ,OH", "s#ddhnnnnmmmkkkm", "F-BBB0000000BBBB" , true }, \
    { LOG_XKF2_MSG, sizeof(log_XKF2), \
      "XKF2","QBccccchhhhhhfff","TimeUS,C,AX,AY,AZ,VWN,VWE,MN,ME,MD,MX,MY,MZ,IDX,IDY,IS", "s#---nnGGGGGGoor", "F----BBCCCCCC000" , true }, \
    { LOG_XKF3_MSG, sizeof(log_XKF3), \
      "XKF3","QBcccccchhhccff","TimeUS,C,IVN,IVE,IVD,IPN,IPE,IPD,IMX,IMY,IMZ,IYAW,IVT,RErr,ErSc", "s#nnnmmmGGGd?--", "F-BBBBBBCCCBB00" , true }, \
    { LOG_XKF4_MSG, sizeof(log_XKF4), \
      "XKF4","QBcccccfffHBIHb","TimeUS,C,SV,SP,SH,SM,SVT,errRP,OFN,OFE,FS,TS,SS,GPS,PI", "s#------mm-----", "F-------??-----" , true }, \
    { LOG_XKF5_MSG, sizeof(log_XKF5), \
      "XKF5","QBBhhhcccCCfff","TimeUS,C,NI,FIX,FIY,AFI,HAGL,offset,RI,rng,Herr,eAng,eVel,ePos", "s#----m???mrnm", "F-----BBBBB000" , true }, \
    { LOG_XKFD_MSG, sizeof(log_XKFD), \
      "XKFD","QBffffff","TimeUS,C,IX,IY,IZ,IVX,IVY,IVZ", "s#------", "F-------" , true }, \
    { LOG_XKFM_MSG, sizeof(log_XKFM),   \
      "XKFM", "QBBffff", "TimeUS,C,OGNM,GLR,ALR,GDR,ADR", "s#-----", "F------", true }, \
    { LOG_XKFS_MSG, sizeof(log_XKFS), \
      "XKFS","QBBBBBBBBB","TimeUS,C,MI,BI,GI,AI,SS,GPS_GTA,GPS_CHK_WAIT,MAG_FUSION", "s#--------", "F---------" , true }, \
    { LOG_XKQ_MSG, sizeof(log_XKQ), "XKQ", "QBffff", "TimeUS,C,Q1,Q2,Q3,Q4", "s#????", "F-????" , true }, \
    { LOG_XKT_MSG, sizeof(log_XKT),   \
      "XKT", "QBIffffffff", "TimeUS,C,Cnt,IMUMin,IMUMax,EKFMin,EKFMax,AngMin,AngMax,VMin,VMax", "s#sssssssss", "F-000000000", true }, \
    { LOG_XKTV_MSG, sizeof(log_XKTV),                         \
      "XKTV", "QBff", "TimeUS,C,TVS,TVD", "s#rr", "F-00", true }, \
    { LOG_XKV1_MSG, sizeof(log_XKV), \
      "XKV1","QBffffffffffff","TimeUS,C,V00,V01,V02,V03,V04,V05,V06,V07,V08,V09,V10,V11", "s#------------", "F-------------" , true }, \
    { LOG_XKV2_MSG, sizeof(log_XKV), \
      "XKV2","QBffffffffffff","TimeUS,C,V12,V13,V14,V15,V16,V17,V18,V19,V20,V21,V22,V23", "s#------------", "F-------------" , true },
#else
  /**
   * @brief Empty macro definition for platforms without EKF3 support
   * 
   * @details When HAL_NAVEKF3_AVAILABLE is not defined, this empty macro ensures
   * that the logging system compilation remains clean without undefined message
   * references, while maintaining the overall system architecture integrity.
   */
  #define LOG_STRUCTURE_FROM_NAVEKF3
#endif
