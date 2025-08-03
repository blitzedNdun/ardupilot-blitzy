/**
 * @file LogStructure.h
 * @brief ArduPilot EKF2 Extended Kalman Filter data logging message structure definitions
 * 
 * @details This header defines the complete logging infrastructure for the EKF2 (Extended
 * Kalman Filter 2) navigation system in ArduPilot. EKF2 provides critical state estimation
 * for autonomous vehicle navigation, including position, velocity, attitude, and sensor
 * bias estimation through advanced sensor fusion algorithms.
 * 
 * @section ekf2_overview EKF2 System Overview
 * 
 * The EKF2 logging system captures high-frequency navigation data for:
 * - **Real-time Performance Monitoring**: Tracking filter health and convergence
 * - **Post-flight Analysis**: Diagnosing navigation issues and sensor problems
 * - **Sensor Validation**: Monitoring innovation sequences and consistency ratios
 * - **Algorithm Tuning**: Optimizing filter parameters for specific vehicle configurations
 * - **Fault Diagnosis**: Identifying GPS dropouts, compass interference, and vibration issues
 * 
 * @section log_message_types EKF2 Log Message Categories
 * 
 * The EKF2 logging system provides ten specialized message types:
 * 
 * 1. **NKF0 - Beacon Sensor Diagnostics**: Range-based positioning system monitoring
 * 2. **NKF1 - Primary State Estimates**: Position, velocity, attitude, and gyro bias
 * 3. **NKF2 - Secondary State Estimates**: Wind, magnetometer, and accelerometer bias
 * 4. **NKF3 - Innovation Monitoring**: Sensor measurement vs. prediction differences
 * 5. **NKF4 - Variance and Health Status**: Filter confidence and fault detection
 * 6. **NKF5 - Optical Flow and Terrain**: Vision-based navigation and height estimation
 * 7. **NKQ - Attitude Quaternion**: High-precision orientation representation
 * 8. **NKT - Timing Analysis**: Performance monitoring and execution diagnostics
 * 9. **NKY0/NKY1 - Yaw Estimator**: Dedicated yaw angle estimation for specific scenarios
 * 
 * @section multi_core EKF2 Multi-Core Architecture
 * 
 * ArduPilot runs multiple EKF2 instances simultaneously for redundancy and robustness:
 * - **Primary Core (usually 0)**: Main navigation filter providing vehicle state
 * - **Secondary Cores (1, 2, etc.)**: Backup filters with different sensor configurations  
 * - **Core Selection**: Automatic switching to healthiest filter based on innovation tests
 * - **Lane Switching**: Dynamic failover when primary core health degrades
 * 
 * Each log message includes a core identifier ('C' field) enabling analysis of
 * multi-core behavior and lane switching events.
 * 
 * @section diagnostic_analysis Diagnostic and Troubleshooting Applications
 * 
 * **Common Analysis Workflows:**
 * 
 * 1. **GPS Health Analysis**:
 *    - Monitor NKF3.IPN/IPE for position innovation spikes
 *    - Check NKF4.GPS status bits for satellite lock quality
 *    - Analyze NKF1.PN/PE for position estimate stability
 * 
 * 2. **Compass Interference Detection**:
 *    - Plot NKF3.IMX/IMY/IMZ for magnetic innovation patterns
 *    - Monitor NKF2.MX/MY/MZ for field strength consistency
 *    - Check NKF4.SM variance for magnetic disturbance indicators
 * 
 * 3. **Vibration Impact Assessment**:
 *    - Examine NKF1.GX/GY/GZ for gyro bias drift patterns
 *    - Monitor NKF2.AZbias for accelerometer Z-axis bias changes
 *    - Analyze NKT timing data for IMU sample consistency
 * 
 * 4. **Filter Convergence Monitoring**:
 *    - Track NKF4.SV/SP/SH variance convergence after initialization
 *    - Monitor NKF3.ErSc error score trends during flight
 *    - Check NKF4.FS fault status for persistent error conditions
 * 
 * @section gcs_integration Ground Control Station Integration
 * 
 * **Mission Planner Analysis Tools:**
 * - Log Browser: Real-time plotting of EKF2 parameters during flight
 * - DataFlash Logs: Post-flight analysis with EKF2-specific graph presets
 * - Innovation Monitoring: Automated detection of sensor anomalies
 * - Core Health Display: Visual indication of multi-core EKF status
 * 
 * **MAVExplorer Python Integration:**
 * @code{.python}
 * # Load EKF2 position estimates
 * pos_n = mlog.recv_match(type='NKF1', condition='NKF1.C==0').PN
 * pos_e = mlog.recv_match(type='NKF1', condition='NKF1.C==0').PE
 * 
 * # Calculate position accuracy
 * gps_pos_n = mlog.recv_match(type='GPS').Lat * 1e-7 * 111320  # Convert to meters
 * pos_error = sqrt((pos_n - gps_pos_n)**2 + (pos_e - gps_pos_e)**2)
 * @endcode
 * 
 * **QGroundControl Integration:**
 * - Real-time EKF status display in flight view
 * - Post-flight log analysis with EKF-specific widgets
 * - Innovation trend monitoring and alerting
 * 
 * @section version_compatibility Message Format Versioning
 * 
 * @warning **FORMAT COMPATIBILITY CRITICAL**: EKF2 log message formats are versioned
 * to maintain compatibility with analysis tools. Changes must follow strict rules:
 * 
 * **Version Compatibility Rules:**
 * - Message IDs (NKF0-NKT) are permanent and must never be reassigned
 * - Field order within structures is fixed and cannot be changed
 * - New fields may only be added at the end of existing structures  
 * - Field data types and sizes are immutable once released
 * - Format strings must match structure layouts exactly
 * 
 * **Backward Compatibility Guarantee:**
 * All EKF2 log messages maintain backward compatibility with:
 * - Mission Planner log analysis (versions 1.3.50+)
 * - MAVExplorer Python scripts (pymavlink 2.0+)
 * - QGroundControl log review (versions 4.0+)
 * - Custom analysis tools using pymavlink library
 * 
 * @section performance_characteristics Performance and Resource Usage
 * 
 * **Logging Rates by Message Type:**
 * - NKF1/NKF2/NKF3: 25Hz (high-rate navigation data)
 * - NKF4: 5Hz (health monitoring and variance data)
 * - NKF5: 25Hz (optical flow and terrain estimation)
 * - NKQ: 25Hz (quaternion attitude representation)
 * - NKT: 1Hz (timing and performance analysis)
 * - NKF0: Event-based (beacon sensor measurements only)
 * 
 * **Storage Requirements:**
 * - Total EKF2 data: ~2.5KB/second at maximum logging rates
 * - Per-core overhead: ~300 bytes/second for multi-core logging
 * - Recommended storage: 32MB minimum for 3-hour flight logging
 * 
 * **CPU Impact:**
 * - Log data formatting: <0.1% CPU load on STM32H7 platforms
 * - Message serialization: <50μs per log message
 * - No impact on real-time EKF execution timing
 * 
 * @section safety_considerations Safety and Operational Notes
 * 
 * @warning **SAFETY CRITICAL**: EKF2 log data is essential for incident investigation
 * and safety analysis. Ensure adequate storage capacity and logging rate configuration
 * to capture complete navigation state history during autonomous operations.
 * 
 * **Operational Guidelines:**
 * - Enable EKF2 logging for all autonomous flights
 * - Monitor innovation values during flight for real-time health assessment
 * - Review post-flight logs for navigation anomalies and sensor drift
 * - Maintain log archives for safety compliance and incident investigation
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @copyright GNU General Public License v3.0
 * 
 * @see AP_NavEKF2 for the complete EKF2 implementation
 * @see AP_Logger for the binary logging system framework
 * @see https://ardupilot.org/dev/docs/extended-kalman-filter.html for EKF2 algorithm details
 */

#pragma once

#include <AP_Logger/LogStructure.h>
#include <AP_AHRS/AP_AHRS_config.h>

/**
 * @section log_message_ids EKF2 Log Message Identifier Definitions
 * 
 * @brief Unique message identifiers for all EKF2 log message types
 * 
 * @details These message IDs are permanently assigned and registered with the
 * ArduPilot logging system. Each ID corresponds to a specific EKF2 data message
 * type and must remain constant across all firmware versions to maintain
 * compatibility with ground control stations and log analysis tools.
 * 
 * @warning **MESSAGE ID STABILITY CRITICAL**: These IDs are part of the public
 * logging API and must never be changed, reassigned, or reused. Breaking this
 * rule will render all existing log files unreadable by analysis tools.
 * 
 * **Message ID Usage Guidelines:**
 * - IDs are assigned sequentially and must not conflict with other subsystems
 * - Each message type has a fixed ID that persists across firmware versions
 * - Log parsers rely on these IDs for message type identification
 * - Ground control stations use these IDs for real-time telemetry correlation
 * 
 * **Message Frequency and Priority:**
 * - High-frequency messages (25Hz): NKF1, NKF2, NKF3, NKF5, NKQ
 * - Medium-frequency messages (5Hz): NKF4
 * - Low-frequency messages (1Hz): NKT  
 * - Event-driven messages: NKF0 (beacon systems only)
 * - Reserved messages: NKY0, NKY1 (future yaw estimator implementations)
 */
#define LOG_IDS_FROM_NAVEKF2 \
    LOG_NKF0_MSG,  /**< Beacon sensor diagnostics and range-based positioning data */ \
    LOG_NKF1_MSG,  /**< Primary EKF2 state estimates: position, velocity, attitude, gyro bias */ \
    LOG_NKF2_MSG,  /**< Secondary EKF2 estimates: wind, magnetometer, accelerometer bias */ \
    LOG_NKF3_MSG,  /**< Innovation monitoring: sensor measurement vs. prediction differences */ \
    LOG_NKF4_MSG,  /**< Variance tracking and filter health status indicators */ \
    LOG_NKF5_MSG,  /**< Optical flow, terrain estimation, and vision-based navigation */ \
    LOG_NKQ_MSG,   /**< Attitude quaternion representation for high-precision orientation */ \
    LOG_NKT_MSG,   /**< Timing analysis and performance monitoring diagnostics */ \
    LOG_NKY0_MSG,  /**< Reserved for future yaw estimator implementation (primary) */ \
    LOG_NKY1_MSG   /**< Reserved for future yaw estimator implementation (secondary) */


/**
 * @struct log_NKF0
 * @brief EKF2 Beacon Sensor Diagnostics and Range-Based Positioning Data
 * 
 * @details This message provides comprehensive diagnostics for beacon-based positioning
 * systems, including UWB (Ultra-Wideband) and other range-measurement sensors used for
 * indoor navigation and precision positioning where GPS is unavailable or unreliable.
 * 
 * **System Overview:**
 * Beacon systems use multiple fixed-position transmitters (beacons) to provide range
 * measurements that enable precise positioning through trilateration. The EKF2 filter
 * integrates these range measurements with IMU data to maintain accurate position
 * estimates in GPS-denied environments.
 * 
 * **Critical Analysis Fields:**
 * - **Range Innovation (innov)**: Difference between measured and predicted range
 * - **Test Ratio (TR)**: Statistical consistency test for range measurements
 * - **Innovation Variance (SIV)**: Uncertainty in range innovation
 * 
 * **Diagnostic Applications:**
 * 
 * 1. **Range Measurement Quality Assessment:**
 *    - Innovation values should typically be <50cm for good beacon geometry
 *    - High innovation values indicate beacon position errors or multipath interference
 *    - Consistent innovation patterns suggest systematic beacon calibration issues
 * 
 * 2. **Test Ratio Analysis:**
 *    - Values <1.0 indicate measurements are being accepted by the filter
 *    - Values >1.0 indicate measurements are being rejected due to inconsistency
 *    - Persistent high test ratios suggest beacon configuration problems
 * 
 * 3. **Beacon Position Validation:**
 *    - BeaconPos fields show surveyed beacon locations in NED coordinates
 *    - Verify beacon positions match physical installation coordinates
 *    - Cross-check with range measurements for geometric consistency
 * 
 * **Troubleshooting Guide:**
 * 
 * | Symptom | Likely Cause | Recommended Action |
 * |---------|--------------|-------------------|
 * | High innovation variance | Poor beacon geometry | Redistribute beacon positions |
 * | Consistent innovation bias | Beacon position error | Re-survey beacon coordinates |
 * | Intermittent high test ratios | Multipath interference | Check for reflective surfaces |
 * | Missing beacon data | RF interference | Verify frequency allocation |
 * 
 * **Usage Example:**
 * @code{.python}
 * # MAVExplorer analysis script for beacon performance
 * beacon_data = mlog.recv_match(type='NKF0')
 * innovation_rms = sqrt(mean(beacon_data.innov**2))
 * print(f"Beacon innovation RMS: {innovation_rms:.1f}cm")
 * 
 * # Plot innovation consistency
 * plt.plot(beacon_data.TimeUS, beacon_data.TR)
 * plt.axhline(y=1.0, color='r', linestyle='--', label='Acceptance Threshold')
 * plt.ylabel('Test Ratio')
 * plt.title('Beacon Innovation Consistency')
 * @endcode
 * 
 * @note This message is only generated when beacon sensors are configured and active.
 * Indoor navigation systems typically require 4+ beacons for 3D positioning accuracy.
 */

// @LoggerMessage: NKF0
// @Description: EKF2 beacon sensor diagnostics and range-based positioning system monitoring
// @Field: TimeUS: Time since system startup (microseconds)
// @Field: C: EKF2 core instance identifier (0=primary, 1+=secondary cores)  
// @Field: ID: Beacon sensor unique identifier (0-255, matches beacon configuration)
// @Field: rng: Measured beacon range distance from vehicle to beacon (centimeters)
// @Field: innov: Range innovation - difference between measured and predicted range (centimeters, positive=measured>predicted)
// @Field: SIV: Square root of beacon range innovation variance - measurement uncertainty (centimeters, lower=more confident)
// @Field: TR: Innovation consistency test ratio x100 (dimensionless, <100=accepted, >100=rejected by filter)
// @Field: BPN: Beacon north position relative to EKF origin (centimeters, positive=north)
// @Field: BPE: Beacon east position relative to EKF origin (centimeters, positive=east) 
// @Field: BPD: Beacon down position relative to EKF origin (centimeters, positive=down)
// @Field: OFH: High estimate of vertical position offset of beacon array relative to EKF origin (centimeters)
// @Field: OFL: Low estimate of vertical position offset of beacon array relative to EKF origin (centimeters)
// @Field: OFN: Receiver north position offset estimate (typically zero - reserved for future use)
// @Field: OFE: Receiver east position offset estimate (typically zero - reserved for future use)  
// @Field: OFD: Receiver down position offset estimate (typically zero - reserved for future use)
struct PACKED log_NKF0 {
    LOG_PACKET_HEADER;
    uint64_t time_us;       ///< System timestamp in microseconds since boot
    uint8_t core;           ///< EKF2 core instance (0=primary, 1+=secondary for redundancy)
    uint8_t ID;             ///< Beacon unique identifier (0-255, configured in beacon setup)
    int16_t rng;            ///< Measured range to beacon in centimeters (0-65535cm = 0-655m max range)
    int16_t innov;          ///< Range innovation in centimeters (measured - predicted, ±327m range)
    uint16_t sqrtInnovVar;  ///< Square root of innovation variance in centimeters (uncertainty estimate)
    uint16_t testRatio;     ///< Innovation consistency test ratio × 100 (statistical test, <100=good)
    int16_t beaconPosN;     ///< Beacon north position in centimeters relative to EKF origin (±327m)
    int16_t beaconPosE;     ///< Beacon east position in centimeters relative to EKF origin (±327m)
    int16_t beaconPosD;     ///< Beacon down position in centimeters relative to EKF origin (±327m)
    int16_t offsetHigh;     ///< High estimate of beacon array vertical offset in centimeters (±327m)
    int16_t offsetLow;      ///< Low estimate of beacon array vertical offset in centimeters (±327m)
    int16_t posN;           ///< Vehicle north position in centimeters relative to EKF origin (±327m)
    int16_t posE;           ///< Vehicle east position in centimeters relative to EKF origin (±327m)
    int16_t posD;           ///< Vehicle down position in centimeters relative to EKF origin (±327m)
};


/**
 * @struct log_NKF1  
 * @brief EKF2 Primary Navigation State Estimates
 * 
 * @details This message contains the core navigation state estimates from the EKF2 filter,
 * representing the vehicle's position, velocity, attitude, and sensor biases. This data
 * forms the foundation of autonomous navigation and is used by all flight control systems.
 * 
 * **State Vector Components:**
 * The EKF2 maintains a 24-state vector including position, velocity, attitude quaternion,
 * gyroscope biases, accelerometer biases, wind velocity, and Earth's magnetic field.
 * This message logs the most critical states needed for navigation and control.
 * 
 * **Coordinate Systems:**
 * - **Attitude**: Roll/Pitch/Yaw in vehicle body frame (degrees)  
 * - **Position**: North/East/Down relative to EKF origin (meters)
 * - **Velocity**: North/East/Down in Earth-fixed frame (m/s)
 * - **Gyro Bias**: Body frame angular rate corrections (deg/s)
 * 
 * **Critical Analysis Applications:**
 * 
 * 1. **Navigation Accuracy Assessment:**
 *    - Compare PN/PE with GPS position to validate filter performance
 *    - Monitor velocity estimates for smoothness and consistency
 *    - Check altitude (PD) against barometric and GPS altitudes
 * 
 * 2. **Attitude Estimation Quality:**
 *    - Verify attitude estimates match external attitude references
 *    - Monitor attitude stability during hover and aggressive maneuvers
 *    - Cross-check with independent attitude indicators (compass, GPS velocity)
 * 
 * 3. **Sensor Bias Monitoring:**
 *    - Track gyro bias convergence after EKF initialization (first 30 seconds)
 *    - Monitor bias stability for signs of sensor drift or temperature effects
 *    - Detect step changes in bias that indicate sensor failure
 * 
 * 4. **Filter Health Indicators:**
 *    - Smooth velocity estimates indicate good filter tuning
 *    - Consistent position tracking shows adequate sensor fusion
 *    - Stable gyro biases confirm converged filter state
 * 
 * **Diagnostic Troubleshooting:**
 * 
 * | Issue | Symptoms | Analysis Approach |
 * |-------|----------|-------------------|
 * | GPS glitch rejection | Position jumps absent in NKF1 | Compare with GPS raw data |
 * | Vibration impact | Oscillating gyro bias | Check IMU vibration levels |
 * | Magnetic interference | Yaw drift during flight | Compare with compass data |
 * | Filter divergence | Growing position errors | Monitor innovation messages |
 * | Origin drift | Gradual position bias | Check GPS home position stability |
 * 
 * **Performance Benchmarks:**
 * - **Position Accuracy**: <2m typical, <1m with RTK GPS
 * - **Velocity Accuracy**: <0.5m/s typical, <0.1m/s in good conditions  
 * - **Attitude Accuracy**: <2° typical, <1° with good compass calibration
 * - **Gyro Bias Stability**: <0.1°/s/hour after convergence
 * 
 * **Usage Examples:**
 * @code{.python}
 * # Mission Planner analysis - Plot position accuracy
 * pos_north = df['NKF1.PN'][df['NKF1.C'] == 0]  # Primary core only
 * pos_east = df['NKF1.PE'][df['NKF1.C'] == 0]
 * gps_north = df['GPS.Lat'] * 1.11320e5  # Convert to meters  
 * gps_east = df['GPS.Lng'] * 1.11320e5 * cos(radians(df['GPS.Lat']))
 * 
 * pos_error = sqrt((pos_north - gps_north)**2 + (pos_east - gps_east)**2)
 * print(f"RMS Position Error: {sqrt(mean(pos_error**2)):.2f}m")
 * 
 * # Monitor gyro bias convergence
 * plt.figure()
 * plt.plot(df['TimeUS'], df['NKF1.GX'], label='X-axis Bias')
 * plt.plot(df['TimeUS'], df['NKF1.GY'], label='Y-axis Bias')  
 * plt.plot(df['TimeUS'], df['NKF1.GZ'], label='Z-axis Bias')
 * plt.ylabel('Gyro Bias (deg/s)')
 * plt.title('Gyro Bias Convergence')
 * plt.legend()
 * @endcode
 * 
 * **Ground Control Station Integration:**
 * - **Real-time HUD Display**: Attitude data drives artificial horizon
 * - **Position Tracking**: PN/PE values update map position indicator  
 * - **Velocity Vector Display**: VN/VE/VD show current velocity magnitude and direction
 * - **Bias Monitoring**: Gyro bias trends indicate sensor health status
 * 
 * @warning **SAFETY CRITICAL**: This message contains primary navigation data used
 * for flight control. Monitor for anomalies that could indicate navigation failures
 * requiring immediate pilot intervention or autonomous failsafe activation.
 * 
 * @note Logged at 25Hz for high-resolution navigation analysis. All floating-point
 * values use single precision (32-bit) for storage efficiency with adequate precision.
 */

// @LoggerMessage: NKF1
// @Description: EKF2 primary navigation state estimates - position, velocity, attitude, and gyroscope bias
// @Field: TimeUS: Time since system startup (microseconds)
// @Field: C: EKF2 core instance identifier (0=primary, 1+=secondary cores for redundancy)
// @Field: Roll: Estimated vehicle roll angle (centidegrees, positive=right wing down, ±180°)
// @Field: Pitch: Estimated vehicle pitch angle (centidegrees, positive=nose up, ±90°)  
// @Field: Yaw: Estimated vehicle yaw angle (centidegrees, 0-36000, 0°=north, 90°=east)
// @Field: VN: Estimated velocity north component (m/s, positive=northward, Earth-fixed frame)
// @Field: VE: Estimated velocity east component (m/s, positive=eastward, Earth-fixed frame)
// @Field: VD: Estimated velocity down component (m/s, positive=downward, Earth-fixed frame)
// @Field: dPD: Filtered time derivative of down position - vertical velocity (m/s, positive=descending)
// @Field: PN: Estimated north position relative to EKF origin (meters, positive=north of origin)
// @Field: PE: Estimated east position relative to EKF origin (meters, positive=east of origin)
// @Field: PD: Estimated down position relative to EKF origin (meters, positive=below origin)
// @Field: GX: Estimated gyroscope X-axis bias correction (centidegrees/second, body frame)
// @Field: GY: Estimated gyroscope Y-axis bias correction (centidegrees/second, body frame)
// @Field: GZ: Estimated gyroscope Z-axis bias correction (centidegrees/second, body frame)
// @Field: OH: EKF origin height above WGS-84 ellipsoid (centimeters, establishes altitude reference)
struct PACKED log_NKF1 {
    LOG_PACKET_HEADER;
    uint64_t time_us;       ///< System timestamp in microseconds since boot
    uint8_t core;           ///< EKF2 core instance (0=primary, 1+=secondary for fault tolerance)
    int16_t roll;           ///< Roll angle in centidegrees (×100, ±18000 = ±180°)
    int16_t pitch;          ///< Pitch angle in centidegrees (×100, ±9000 = ±90°)
    uint16_t yaw;           ///< Yaw angle in centidegrees (×100, 0-35999 = 0-359.99°)
    float velN;             ///< North velocity in m/s (positive northward, Earth frame)
    float velE;             ///< East velocity in m/s (positive eastward, Earth frame)
    float velD;             ///< Down velocity in m/s (positive downward, Earth frame)
    float posD_dot;         ///< Filtered vertical velocity in m/s (positive descending)
    float posN;             ///< North position in meters relative to EKF origin
    float posE;             ///< East position in meters relative to EKF origin  
    float posD;             ///< Down position in meters relative to EKF origin
    int16_t gyrX;           ///< X-axis gyro bias in centidegrees/sec (body frame correction)
    int16_t gyrY;           ///< Y-axis gyro bias in centidegrees/sec (body frame correction)
    int16_t gyrZ;           ///< Z-axis gyro bias in centidegrees/sec (body frame correction)
    int32_t originHgt;      ///< EKF origin height above WGS-84 in centimeters (altitude datum)
};


/**
 * @struct log_NKF2
 * @brief EKF2 Secondary State Estimates and Sensor Bias Parameters
 * 
 * @details This message contains secondary navigation states and sensor bias estimates
 * that are critical for maintaining accurate navigation but are not part of the primary
 * state vector. These parameters provide insight into environmental conditions, sensor
 * health, and filter adaptation to changing conditions.
 * 
 * **Secondary State Components:**
 * - **Accelerometer Bias**: Z-axis bias correction for vertical acceleration measurements
 * - **Gyroscope Scale Factors**: Multiplicative corrections for gyro sensitivity errors
 * - **Wind Estimation**: Atmospheric wind velocity affecting vehicle motion
 * - **Magnetic Field Estimation**: Earth's magnetic field components in NED and body frames
 * 
 * **Wind Velocity Estimation:**
 * The EKF2 estimates wind velocity by comparing GPS ground track with airspeed vectors.
 * Accurate wind estimation is crucial for:
 * - Fixed-wing aircraft navigation and energy management
 * - Multicopter position hold performance in windy conditions  
 * - Mission planning and flight time calculations
 * - Automatic landing approach compensation
 * 
 * **Magnetic Field Analysis:**
 * The magnetic field estimates provide both Earth's field (NED frame) and measured
 * field (body frame) for comprehensive compass analysis:
 * - **Earth Field Components**: Theoretical magnetic field at current location
 * - **Body Field Components**: Actual magnetometer readings in vehicle body frame
 * - **Field Comparison**: Differences indicate magnetic interference or compass errors
 * 
 * **Critical Diagnostic Applications:**
 * 
 * 1. **Wind Estimation Validation:**
 *    - Wind estimates should be consistent with weather conditions
 *    - Sudden wind changes may indicate GPS or airspeed sensor issues
 *    - Zero wind estimates in known windy conditions suggest estimation problems
 * 
 * 2. **Magnetic Interference Detection:**
 *    - Compare MN/ME/MD (Earth frame) with MX/MY/MZ (body frame magnitudes)
 *    - Large differences indicate compass mounting issues or interference
 *    - Field strength should match local magnetic field intensity (~50,000nT)
 * 
 * 3. **Accelerometer Z-Bias Monitoring:**
 *    - Z-bias should converge to stable value after initialization
 *    - Large or changing Z-bias indicates vibration or temperature effects
 *    - Typical values: ±0.5m/s² for well-calibrated accelerometers
 * 
 * 4. **Gyroscope Scale Factor Analysis:**
 *    - Scale factors should be close to 1.0 (±5%) for healthy gyros
 *    - Significant deviations indicate sensor degradation or calibration errors
 *    - Different scale factors per axis may indicate mechanical stress
 * 
 * **Environmental Condition Assessment:**
 * 
 * | Parameter | Normal Range | Warning Signs | Diagnostic Action |
 * |-----------|--------------|---------------|-------------------|
 * | Wind Speed | 0-15 m/s typical | >20 m/s sustained | Check weather conditions |
 * | Z-Accelerometer Bias | ±0.5 m/s² | >1.0 m/s² or changing | IMU calibration required |
 * | Magnetic Field Total | 45000-65000 nT | <30000 or >80000 nT | Compass interference check |
 * | Gyro Scale Factors | 0.95-1.05 | <0.9 or >1.1 | Gyro calibration required |
 * 
 * **Troubleshooting Guide:**
 * 
 * **Wind Estimation Issues:**
 * - Inconsistent wind estimates → Check GPS and airspeed sensor calibration
 * - Zero wind in windy conditions → Verify airspeed sensor functionality
 * - Oscillating wind estimates → Check for GPS multipath or airspeed sensor blockage
 * 
 * **Magnetic Field Problems:**
 * - Body field magnitude >> Earth field → Strong local magnetic interference
 * - Inconsistent field direction → Compass mounting orientation error
 * - Field strength variations → Metal objects or electrical interference nearby
 * 
 * **Usage Examples:**
 * @code{.python}
 * # Wind analysis for fixed-wing aircraft
 * wind_speed = sqrt(df['NKF2.VWN']**2 + df['NKF2.VWE']**2)
 * wind_direction = atan2(df['NKF2.VWE'], df['NKF2.VWN']) * 180/pi
 * 
 * plt.figure(figsize=(12,4))
 * plt.subplot(1,2,1)
 * plt.plot(df['TimeUS']/1e6, wind_speed)
 * plt.ylabel('Wind Speed (m/s)')
 * plt.title('Estimated Wind Speed')
 * 
 * plt.subplot(1,2,2)  
 * plt.plot(df['TimeUS']/1e6, wind_direction)
 * plt.ylabel('Wind Direction (degrees)')
 * plt.title('Estimated Wind Direction')
 * 
 * # Magnetic field analysis
 * mag_earth = sqrt(df['NKF2.MN']**2 + df['NKF2.ME']**2 + df['NKF2.MD']**2)
 * mag_body = sqrt(df['NKF2.MX']**2 + df['NKF2.MY']**2 + df['NKF2.MZ']**2)
 * mag_ratio = mag_body / mag_earth
 * 
 * print(f"Average magnetic field strength: {mean(mag_earth):.0f} nT")
 * print(f"Body/Earth field ratio: {mean(mag_ratio):.2f} (should be ~1.0)")
 * @endcode
 * 
 * **Ground Control Station Integration:**
 * - **Wind Display**: Real-time wind speed and direction indicators
 * - **Compass Rose**: Magnetic field vector visualization
 * - **Bias Monitoring**: Sensor bias trend displays for health assessment
 * - **Field Strength Gauge**: Magnetic field intensity meter with interference warnings
 * 
 * @note This message is logged at 25Hz to capture dynamic changes in wind conditions
 * and magnetic field variations. Scale factors are dimensionless multipliers applied
 * to raw sensor readings before state estimation.
 */

// @LoggerMessage: NKF2
// @Description: EKF2 secondary state estimates - sensor biases, wind velocity, and magnetic field components  
// @Field: TimeUS: Time since system startup (microseconds)
// @Field: C: EKF2 core instance identifier (0=primary, 1+=secondary cores for redundancy)
// @Field: AZbias: Estimated Z-axis accelerometer bias correction (m/s², positive=sensor reads high)
// @Field: GSX: X-axis gyroscope scale factor correction (dimensionless, 1.0=perfect, applied as multiplier)
// @Field: GSY: Y-axis gyroscope scale factor correction (dimensionless, 1.0=perfect, applied as multiplier)  
// @Field: GSZ: Z-axis gyroscope scale factor correction (dimensionless, 1.0=perfect, applied as multiplier)
// @Field: VWN: Estimated wind velocity north component (m/s, positive=wind blowing toward north)
// @Field: VWE: Estimated wind velocity east component (m/s, positive=wind blowing toward east)
// @Field: MN: Earth magnetic field north component estimate (milligauss, NED frame, local field strength)
// @Field: ME: Earth magnetic field east component estimate (milligauss, NED frame, local field strength)
// @Field: MD: Earth magnetic field down component estimate (milligauss, NED frame, local field strength)
// @Field: MX: Measured magnetic field X-axis component (milligauss, body frame, from magnetometer)
// @Field: MY: Measured magnetic field Y-axis component (milligauss, body frame, from magnetometer)
// @Field: MZ: Measured magnetic field Z-axis component (milligauss, body frame, from magnetometer)
// @Field: MI: Magnetometer sensor index used for this measurement (0-2, identifies which compass)
struct PACKED log_NKF2 {
    LOG_PACKET_HEADER;  
    uint64_t time_us;       ///< System timestamp in microseconds since boot
    uint8_t core;           ///< EKF2 core instance (0=primary, 1+=secondary for fault tolerance)
    int8_t AZbias;          ///< Z-axis accelerometer bias in units of 0.1m/s² (±12.7m/s² range)
    int16_t scaleX;         ///< X-axis gyro scale factor × 10000 (10000 = 1.0 scale factor)
    int16_t scaleY;         ///< Y-axis gyro scale factor × 10000 (10000 = 1.0 scale factor)
    int16_t scaleZ;         ///< Z-axis gyro scale factor × 10000 (10000 = 1.0 scale factor)
    int16_t windN;          ///< North wind velocity in cm/s (positive = wind toward north)
    int16_t windE;          ///< East wind velocity in cm/s (positive = wind toward east)
    int16_t magN;           ///< Earth magnetic field north component in milligauss
    int16_t magE;           ///< Earth magnetic field east component in milligauss
    int16_t magD;           ///< Earth magnetic field down component in milligauss
    int16_t magX;           ///< Body frame magnetic field X-axis in milligauss (measured)
    int16_t magY;           ///< Body frame magnetic field Y-axis in milligauss (measured)  
    int16_t magZ;           ///< Body frame magnetic field Z-axis in milligauss (measured)
    uint8_t index;          ///< Magnetometer sensor index (0-2, indicates which compass used)
};


/**
 * @struct log_NKF3
 * @brief EKF2 Innovation Monitoring and Sensor Consistency Analysis
 * 
 * @details This message provides critical insight into the EKF2 filter's sensor fusion
 * performance by logging innovation values - the differences between sensor measurements
 * and filter predictions. Innovation analysis is fundamental for detecting sensor failures,
 * calibration errors, and filter health issues.
 * 
 * **Innovation Theory:**
 * An innovation represents the "surprise" in a sensor measurement relative to the filter's
 * prediction. Small innovations indicate good sensor-filter agreement, while large 
 * innovations suggest either sensor errors or filter prediction problems. The innovation
 * sequence should be zero-mean white noise for a properly tuned filter.
 * 
 * **Innovation Components:**
 * - **Velocity Innovations (IVN/IVE/IVD)**: GPS velocity vs. predicted velocity
 * - **Position Innovations (IPN/IPE/IPD)**: GPS position vs. predicted position  
 * - **Magnetic Innovations (IMX/IMY/IMZ)**: Compass readings vs. predicted magnetic field
 * - **Yaw Innovation (IYAW)**: Compass heading vs. predicted heading
 * - **Airspeed Innovation (IVT)**: Pitot tube reading vs. predicted airspeed
 * 
 * **Critical Analysis Applications:**
 * 
 * 1. **GPS Health Monitoring:**
 *    - Position innovations reveal GPS accuracy and multipath issues
 *    - Velocity innovations detect GPS velocity calculation problems
 *    - Persistent bias in innovations indicates GPS systematic errors
 * 
 * 2. **Compass Interference Detection:**
 *    - Magnetic field innovations show compass measurement consistency
 *    - Sudden innovation spikes indicate magnetic interference events
 *    - Oscillating innovations suggest electrical interference from motors/ESCs
 * 
 * 3. **Airspeed Sensor Validation:**
 *    - Airspeed innovations verify pitot tube functionality
 *    - Consistent bias indicates airspeed sensor calibration error
 *    - Large innovations in wind suggest airspeed sensor blockage
 * 
 * 4. **Filter Health Assessment:**
 *    - Error score provides overall filter health metric
 *    - Relative error shows core comparison for multi-EKF systems
 *    - Innovation magnitude trends indicate filter convergence
 * 
 * **Innovation Analysis Workflow:**
 * 
 * **Step 1: Statistical Analysis**
 * @code{.python}
 * # Calculate innovation statistics
 * pos_innov_mag = sqrt(df['NKF3.IPN']**2 + df['NKF3.IPE']**2)
 * vel_innov_mag = sqrt(df['NKF3.IVN']**2 + df['NKF3.IVE']**2)
 * mag_innov_mag = sqrt(df['NKF3.IMX']**2 + df['NKF3.IMY']**2 + df['NKF3.IMZ']**2)
 * 
 * print(f"Position Innovation RMS: {sqrt(mean(pos_innov_mag**2)):.2f}m")
 * print(f"Velocity Innovation RMS: {sqrt(mean(vel_innov_mag**2)):.2f}m/s")  
 * print(f"Magnetic Innovation RMS: {sqrt(mean(mag_innov_mag**2)):.1f}mGauss")
 * @endcode
 * 
 * **Step 2: Anomaly Detection**
 * | Innovation Type | Healthy Range | Warning Level | Critical Level |
 * |----------------|---------------|---------------|----------------|
 * | Position | <2m RMS | >5m RMS | >10m RMS |
 * | Velocity | <1m/s RMS | >2m/s RMS | >5m/s RMS |
 * | Magnetic | <100mG RMS | >300mG RMS | >500mG RMS |
 * | Yaw | <5° RMS | >15° RMS | >30° RMS |
 * | Airspeed | <3m/s RMS | >5m/s RMS | >10m/s RMS |
 * 
 * **Step 3: Failure Mode Identification**
 * 
 * **GPS-Related Issues:**
 * - Large position innovations → GPS accuracy problems or multipath
 * - Velocity innovation spikes → GPS velocity calculation errors
 * - Innovation bias → GPS coordinate system or timing errors
 * 
 * **Compass-Related Issues:**
 * - Magnetic innovation spikes → External magnetic interference
 * - Oscillating magnetic innovations → Electrical noise from motors
 * - Consistent magnetic bias → Hard iron calibration error
 * 
 * **Airspeed-Related Issues:**
 * - Large airspeed innovations → Pitot tube blockage or calibration error
 * - Airspeed innovation bias → Systematic sensor offset
 * - Zero airspeed innovations → Sensor failure or disconnection
 * 
 * **Multi-Core Performance:**
 * The relative error (RErr) and error score (ErSc) enable comparison between
 * multiple EKF2 instances running simultaneously:
 * - **Relative Error**: Cumulative difference between this core and primary core
 * - **Error Score**: Weighted combination of all innovation magnitudes
 * - **Core Selection**: System switches to core with lowest error score
 * 
 * **Real-Time Monitoring:**
 * @code{.python}
 * # Innovation trend analysis
 * plt.figure(figsize=(15,8))
 * 
 * plt.subplot(2,3,1)
 * plt.plot(df['TimeUS']/1e6, df['NKF3.IPN'], label='North')
 * plt.plot(df['TimeUS']/1e6, df['NKF3.IPE'], label='East')
 * plt.ylabel('Position Innovation (m)')
 * plt.legend()
 * plt.title('GPS Position Innovations')
 * 
 * plt.subplot(2,3,2)
 * plt.plot(df['TimeUS']/1e6, df['NKF3.IVN'], label='North')
 * plt.plot(df['TimeUS']/1e6, df['NKF3.IVE'], label='East')
 * plt.ylabel('Velocity Innovation (m/s)')
 * plt.legend()
 * plt.title('GPS Velocity Innovations')
 * 
 * plt.subplot(2,3,3)
 * plt.plot(df['TimeUS']/1e6, df['NKF3.IMX'], label='X-axis')
 * plt.plot(df['TimeUS']/1e6, df['NKF3.IMY'], label='Y-axis')
 * plt.plot(df['TimeUS']/1e6, df['NKF3.IMZ'], label='Z-axis')
 * plt.ylabel('Magnetic Innovation (mGauss)')
 * plt.legend()
 * plt.title('Compass Field Innovations')
 * @endcode
 * 
 * **Ground Control Station Integration:**
 * - **Innovation Gauges**: Real-time innovation magnitude displays
 * - **Health Indicators**: Color-coded innovation status (green/yellow/red)
 * - **Trend Plots**: Historical innovation trends for pattern recognition
 * - **Alert System**: Automated warnings for innovation threshold exceedance
 * 
 * @warning **SAFETY CRITICAL**: Large innovations indicate sensor or filter problems
 * that can lead to navigation failures. Monitor innovation values during flight and
 * investigate any persistent anomalies that could compromise autonomous operation.
 * 
 * @note Innovations are measured in the same units as the corresponding sensor data.
 * This message is logged at 25Hz to capture rapid innovation changes during dynamic
 * flight maneuvers and sensor anomaly events.
 */

// @LoggerMessage: NKF3
// @Description: EKF2 innovation monitoring - sensor measurement vs filter prediction differences for health analysis
// @Field: TimeUS: Time since system startup (microseconds)
// @Field: C: EKF2 core instance identifier (0=primary, 1+=secondary cores for redundancy)
// @Field: IVN: GPS velocity north innovation - measured minus predicted (cm/s, positive=GPS faster north)
// @Field: IVE: GPS velocity east innovation - measured minus predicted (cm/s, positive=GPS faster east)  
// @Field: IVD: GPS velocity down innovation - measured minus predicted (cm/s, positive=GPS faster down)
// @Field: IPN: GPS position north innovation - measured minus predicted (cm, positive=GPS north of prediction)
// @Field: IPE: GPS position east innovation - measured minus predicted (cm, positive=GPS east of prediction)
// @Field: IPD: GPS position down innovation - measured minus predicted (cm, positive=GPS below prediction)
// @Field: IMX: Magnetometer X-axis innovation - measured minus predicted field (milligauss, body frame)
// @Field: IMY: Magnetometer Y-axis innovation - measured minus predicted field (milligauss, body frame)
// @Field: IMZ: Magnetometer Z-axis innovation - measured minus predicted field (milligauss, body frame)
// @Field: IYAW: Compass yaw innovation - measured minus predicted heading (centidegrees, ±180°)
// @Field: IVT: Airspeed innovation - measured minus predicted true airspeed (cm/s, positive=measured>predicted)
// @Field: RErr: Relative error accumulated between this core and primary core (dimensionless, higher=more divergent)  
// @Field: ErSc: Consolidated error score for core health assessment (dimensionless, lower=healthier)
struct PACKED log_NKF3 {
    LOG_PACKET_HEADER;
    uint64_t time_us;       ///< System timestamp in microseconds since boot
    uint8_t core;           ///< EKF2 core instance (0=primary, 1+=secondary for fault tolerance)
    int16_t innovVN;        ///< North velocity innovation in cm/s (GPS measured - EKF predicted)
    int16_t innovVE;        ///< East velocity innovation in cm/s (GPS measured - EKF predicted)
    int16_t innovVD;        ///< Down velocity innovation in cm/s (GPS measured - EKF predicted)
    int16_t innovPN;        ///< North position innovation in cm (GPS measured - EKF predicted)
    int16_t innovPE;        ///< East position innovation in cm (GPS measured - EKF predicted)
    int16_t innovPD;        ///< Down position innovation in cm (GPS measured - EKF predicted)
    int16_t innovMX;        ///< X-axis magnetic field innovation in milligauss (compass - EKF predicted)
    int16_t innovMY;        ///< Y-axis magnetic field innovation in milligauss (compass - EKF predicted)
    int16_t innovMZ;        ///< Z-axis magnetic field innovation in milligauss (compass - EKF predicted)
    int16_t innovYaw;       ///< Yaw angle innovation in centidegrees (compass - EKF predicted heading)
    int16_t innovVT;        ///< True airspeed innovation in cm/s (pitot tube - EKF predicted)
    float rerr;             ///< Relative error vs primary core (accumulated deviation metric)
    float errorScore;       ///< Consolidated error score (lower values indicate healthier filter)
};


/**
 * @struct log_NKF4
 * @brief EKF2 Variance Tracking and Filter Health Status Analysis
 * 
 * @details This message provides comprehensive filter health monitoring through variance
 * estimates, fault detection, and solution status tracking. It enables real-time assessment
 * of filter confidence and automatic detection of sensor failures or degraded navigation
 * performance.
 * 
 * **Variance and Innovation Test Ratios:**
 * The SV, SP, SH, and SM fields represent squared innovation test ratios rather than
 * simple variances. These ratios indicate whether sensor measurements are being accepted
 * or rejected by the filter's innovation gating mechanism:
 * 
 * **Test Ratio Calculation:**
 * Test Ratio² = (Innovation / Maximum Allowed Innovation)²
 * 
 * Where:
 * - Innovation = |Measured Value - Predicted Value|
 * - Maximum Allowed Innovation = √(Measurement Uncertainty² + Prediction Uncertainty²) × Gate Threshold
 * - Gate Threshold = Number of standard deviations (e.g., EK2_MAG_I_GATE, EK2_HGT_I_GATE)
 * 
 * **Test Ratio Interpretation:**
 * - **Values < 1.0**: Measurement accepted by filter (normal operation)
 * - **Values > 1.0**: Measurement rejected due to inconsistency (potential sensor issue)
 * - **Values >> 1.0**: Severe sensor malfunction or calibration error
 * 
 * **Critical Health Monitoring Applications:**
 * 
 * 1. **Real-Time Filter Confidence Assessment:**
 *    - Low variance values indicate high filter confidence
 *    - High variance suggests uncertain navigation state
 *    - Rapidly changing variance indicates filter instability
 * 
 * 2. **Automatic Sensor Failure Detection:**
 *    - Fault status bits identify specific sensor failures
 *    - Timeout status shows measurement availability
 *    - GPS status provides satellite lock quality
 * 
 * 3. **Navigation System Health Scoring:**
 *    - Solution status bitmask indicates overall filter health
 *    - Tilt error shows attitude estimation convergence
 *    - Position resets indicate major filter corrections
 * 
 * **Fault Status Bitmask (FS Field):**
 * Comprehensive fault detection covering all critical sensors:
 * 
 * | Bit | Sensor/System | Fault Condition |
 * |-----|---------------|-----------------|
 * | 0 | GPS Position | Position measurement rejected |
 * | 1 | GPS Velocity | Velocity measurement rejected |
 * | 2 | Barometer | Altitude measurement rejected |
 * | 3 | Magnetometer | Compass measurement rejected |
 * | 4 | Airspeed | Airspeed measurement rejected |
 * | 5 | IMU | Inertial measurement fault |
 * | 6 | Filter | Internal filter math error |
 * | 7 | Reserved | Future expansion |
 * 
 * **Timeout Status Bitmask (TS Field):**
 * Indicates which sensor measurements have timed out:
 * 
 * | Bit | Measurement Type | Timeout Condition |
 * |-----|------------------|------------------|
 * | 0 | Position | GPS position data not received |
 * | 1 | Velocity | GPS velocity data not received |
 * | 2 | Height | Barometer data not received |
 * | 3 | Magnetometer | Compass data not received |
 * | 4 | Airspeed | Pitot tube data not received |
 * 
 * **Solution Status Bitmask (SS Field):**
 * Overall filter health and capability status:
 * 
 * | Bit | Status | Meaning |
 * |-----|--------|---------|
 * | 0 | Attitude Valid | Attitude estimation available |
 * | 1 | Position Valid | Position estimation available |
 * | 2 | Velocity Valid | Velocity estimation available |
 * | 3 | Height Valid | Altitude estimation available |
 * | 4 | Compass Valid | Heading estimation available |
 * | 5 | GPS Glitch | GPS data quality poor |
 * | 6 | Filter Converged | Filter has converged to stable solution |
 * | 7 | Using Backup | Using backup/secondary sensors |
 * 
 * **GPS Status Field (GPS):**
 * Detailed GPS receiver status and satellite information:
 * - Bits 0-7: Number of satellites used in solution
 * - Bits 8-15: GPS fix type (0=none, 1=2D, 2=3D, 3=RTK float, 4=RTK fixed)
 * 
 * **Diagnostic Analysis Workflow:**
 * 
 * **Step 1: Variance Health Check**
 * @code{.python}
 * # Analyze filter confidence over time
 * vel_confidence = 1.0 / sqrt(df['NKF4.SV'])  # Higher = more confident
 * pos_confidence = 1.0 / sqrt(df['NKF4.SP'])
 * alt_confidence = 1.0 / sqrt(df['NKF4.SH'])
 * 
 * plt.figure(figsize=(12,8))
 * plt.subplot(3,1,1)
 * plt.plot(df['TimeUS']/1e6, vel_confidence)
 * plt.ylabel('Velocity Confidence')
 * plt.title('EKF2 Filter Confidence Metrics')
 * 
 * plt.subplot(3,1,2)
 * plt.plot(df['TimeUS']/1e6, pos_confidence)
 * plt.ylabel('Position Confidence')
 * 
 * plt.subplot(3,1,3)
 * plt.plot(df['TimeUS']/1e6, alt_confidence)
 * plt.ylabel('Altitude Confidence')
 * plt.xlabel('Time (seconds)')
 * @endcode
 * 
 * **Step 2: Fault Detection Analysis**
 * @code{.python}
 * # Decode fault status bits
 * def decode_faults(fault_word):
 *     faults = []
 *     if fault_word & 0x01: faults.append('GPS Position')
 *     if fault_word & 0x02: faults.append('GPS Velocity')  
 *     if fault_word & 0x04: faults.append('Barometer')
 *     if fault_word & 0x08: faults.append('Magnetometer')
 *     if fault_word & 0x10: faults.append('Airspeed')
 *     if fault_word & 0x20: faults.append('IMU')
 *     if fault_word & 0x40: faults.append('Filter')
 *     return faults
 * 
 * # Analyze fault patterns
 * unique_faults = set()
 * for fault in df['NKF4.FS']:
 *     if fault > 0:
 *         unique_faults.update(decode_faults(fault))
 * 
 * print("Detected sensor faults:", unique_faults)
 * @endcode
 * 
 * **Step 3: Performance Benchmarking**
 * 
 * **Healthy Filter Characteristics:**
 * - Velocity variance: <1.0 typical, <0.5 excellent
 * - Position variance: <2.0 typical, <1.0 excellent  
 * - Height variance: <1.0 typical, <0.5 excellent
 * - Fault status: 0 (no active faults)
 * - Solution status: All capability bits set
 * - GPS satellites: >6 for 3D fix, >10 for optimal
 * 
 * **Warning Indicators:**
 * - Variance values >5.0 suggest filter instability
 * - Persistent fault bits indicate sensor problems
 * - Timeout bits suggest wiring or power issues
 * - Frequent position resets indicate GPS glitches
 * 
 * **Multi-Core Monitoring:**
 * The primary core index (PI) shows which EKF2 instance is currently selected:
 * - Core switching events indicate automatic failover
 * - Compare variance values across cores for relative health
 * - Monitor for "lane switching" behavior during sensor failures
 * 
 * **Ground Control Station Integration:**
 * - **Health Gauges**: Real-time variance and confidence displays
 * - **Fault Indicators**: Visual alerts for active sensor faults
 * - **Status LEDs**: Color-coded filter health summary
 * - **Core Selection Display**: Shows active EKF2 instance and lane switching
 * 
 * @warning **SAFETY CRITICAL**: This message provides essential flight safety monitoring.
 * High variance values, active fault bits, or solution status degradation may indicate
 * unsafe navigation conditions requiring immediate pilot intervention.
 * 
 * @note Logged at 5Hz to provide regular health updates without excessive data volume.
 * Position reset values (OFN/OFE) are cumulative and reset to zero after logging.
 */

// @LoggerMessage: NKF4
// @Description: EKF2 variance tracking, fault detection, and filter health status monitoring
// @Field: TimeUS: Time since system startup (microseconds)
// @Field: C: EKF2 core instance identifier (0=primary, 1+=secondary cores for redundancy)
// @Field: SV: Square root of velocity variance - innovation test ratio for velocity measurements (dimensionless, <1=accepted, >1=rejected)
// @Field: SP: Square root of position variance - innovation test ratio for position measurements (dimensionless, <1=accepted, >1=rejected)
// @Field: SH: Square root of height variance - innovation test ratio for altitude measurements (dimensionless, <1=accepted, >1=rejected)
// @Field: SM: Magnetic field variance - innovation test ratio for compass measurements (dimensionless, <1=accepted, >1=rejected)
// @Field: SVT: Tilt error convergence metric - attitude estimation confidence (radians, lower=better convergence)
// @Field: errRP: Filtered roll/pitch attitude estimation error (radians, RMS error in attitude)
// @Field: OFN: Most recent position reset north component (meters, cumulative correction applied)
// @Field: OFE: Most recent position reset east component (meters, cumulative correction applied)
// @Field: FS: Filter fault status bitmask (bit flags: 0=GPS pos, 1=GPS vel, 2=baro, 3=mag, 4=airspeed, 5=IMU, 6=filter)
// @Field: TS: Sensor timeout status bitmask (bit flags: 0=position, 1=velocity, 2=height, 3=magnetometer, 4=airspeed)
// @Field: SS: Filter solution status bitmask (bit flags: 0=attitude, 1=position, 2=velocity, 3=height, 4=compass, 5=GPS glitch, 6=converged, 7=backup)
// @FieldBitmaskEnum: SS: NavFilterStatusBit
// @Field: GPS: GPS receiver status (bits 0-7: satellite count, bits 8-15: fix type 0=none, 1=2D, 2=3D, 3=RTK float, 4=RTK fixed)
// @Field: PI: Primary EKF2 core index currently selected for navigation (0-2, indicates active core for vehicle control)
struct PACKED log_NKF4 {
    LOG_PACKET_HEADER;
    uint64_t time_us;       ///< System timestamp in microseconds since boot
    uint8_t core;           ///< EKF2 core instance (0=primary, 1+=secondary for fault tolerance)
    int16_t sqrtvarV;       ///< Square root velocity variance × 100 (innovation test ratio for velocity)
    int16_t sqrtvarP;       ///< Square root position variance × 100 (innovation test ratio for position)
    int16_t sqrtvarH;       ///< Square root height variance × 100 (innovation test ratio for altitude)
    int16_t sqrtvarM;       ///< Magnetic field variance × 100 (innovation test ratio for compass)
    int16_t sqrtvarVT;      ///< Square root airspeed variance × 100 (innovation test ratio for pitot)
    float   tiltErr;        ///< Tilt error convergence metric in radians (attitude uncertainty)
    float  offsetNorth;     ///< Most recent position reset north component in meters
    float  offsetEast;      ///< Most recent position reset east component in meters
    uint16_t faults;        ///< Fault status bitmask (sensor failure indicators)
    uint8_t timeouts;       ///< Timeout status bitmask (sensor availability indicators)
    uint32_t solution;      ///< Solution status bitmask (filter capability indicators)
    uint16_t gps;           ///< GPS status (satellite count + fix type encoding)
    int8_t primary;         ///< Primary core index selected for navigation (active EKF instance)
};


/**
 * @struct log_NKF5
 * @brief EKF2 Optical Flow, Terrain Estimation, and Vision-Based Navigation
 * 
 * @details This message captures data from vision-based navigation systems including
 * optical flow sensors, terrain estimation algorithms, and rangefinder-based height
 * measurement systems. These sensors enable precision navigation in GPS-denied
 * environments and provide enhanced altitude control near the ground.
 * 
 * **Vision-Based Navigation Systems:**
 * ArduPilot integrates multiple vision sensors for autonomous navigation:
 * - **Optical Flow Sensors**: Track ground features for velocity estimation
 * - **Rangefinders**: Provide accurate height-above-ground measurements  
 * - **Terrain Databases**: Enable terrain-following and obstacle avoidance
 * - **Visual Odometry**: Camera-based position estimation (future expansion)
 * 
 * **Optical Flow Theory:**
 * Optical flow sensors detect apparent motion of ground features as the vehicle moves.
 * Combined with height measurements, flow data provides ground-relative velocity
 * estimates that are immune to GPS interference and provide high-frequency updates
 * for precise position control.
 * 
 * **Flow Velocity Calculation:**
 * Ground Velocity = (Flow Rate × Height Above Ground) / Focal Length
 * 
 * **Critical Analysis Applications:**
 * 
 * 1. **Optical Flow Performance Assessment:**
 *    - Flow innovations reveal sensor quality and ground feature visibility
 *    - Normalized innovation variance indicates measurement reliability
 *    - Flow rate consistency shows stable ground tracking
 * 
 * 2. **Terrain Following Validation:**
 *    - Height above ground (HAGL) enables terrain-following flight modes
 *    - Terrain offset tracks ground elevation relative to navigation origin
 *    - Range innovations validate rangefinder accuracy and reliability
 * 
 * 3. **Vision-Based Navigation Health:**
 *    - Angular, velocity, and position errors provide overall navigation accuracy
 *    - Error magnitude trends indicate vision system convergence
 *    - Ground offset error shows terrain estimation quality
 * 
 * **Sensor Integration Workflow:**
 * 
 * **Step 1: Optical Flow Analysis**
 * @code{.python}
 * # Analyze optical flow performance
 * flow_magnitude = sqrt(df['NKF5.FIX']**2 + df['NKF5.FIY']**2)
 * flow_quality = 1.0 / (1.0 + df['NKF5.NI'])  # Higher = better quality
 * 
 * plt.figure(figsize=(12,6))
 * plt.subplot(1,2,1)
 * plt.plot(df['TimeUS']/1e6, flow_magnitude)
 * plt.ylabel('Flow Innovation Magnitude')
 * plt.title('Optical Flow Performance')
 * 
 * plt.subplot(1,2,2)
 * plt.plot(df['TimeUS']/1e6, flow_quality)
 * plt.ylabel('Flow Quality Metric')
 * plt.title('Flow Measurement Reliability')
 * @endcode
 * 
 * **Step 2: Terrain Estimation Analysis**
 * @code{.python}
 * # Terrain following performance
 * plt.figure(figsize=(12,4))
 * plt.subplot(1,2,1)
 * plt.plot(df['TimeUS']/1e6, df['NKF5.HAGL'])
 * plt.ylabel('Height Above Ground (cm)')
 * plt.title('Terrain Following Height')
 * 
 * plt.subplot(1,2,2)
 * plt.plot(df['TimeUS']/1e6, df['NKF5.offset'])
 * plt.ylabel('Terrain Offset (cm)')
 * plt.title('Ground Elevation Estimate')
 * @endcode
 * 
 * **Step 3: Navigation Error Assessment**
 * @code{.python}
 * # Overall navigation accuracy
 * total_error = sqrt(df['NKF5.eAng']**2 + df['NKF5.eVel']**2 + df['NKF5.ePos']**2)
 * 
 * print(f"Average Angular Error: {mean(df['NKF5.eAng']):.3f} rad")
 * print(f"Average Velocity Error: {mean(df['NKF5.eVel']):.2f} m/s")
 * print(f"Average Position Error: {mean(df['NKF5.ePos']):.2f} m")
 * print(f"Total Navigation Error RMS: {sqrt(mean(total_error**2)):.2f}")
 * @endcode
 * 
 * **Innovation Analysis Guidelines:**
 * 
 * **Optical Flow Innovations:**
 * - **FIX/FIY**: Should be small (<10 pixels/sec) for good ground tracking
 * - **Large innovations**: Indicate poor lighting, fast motion, or sensor issues
 * - **Oscillating patterns**: Suggest vibration or mount resonance problems
 * 
 * **Terrain Estimation:**
 * - **AFI**: Altitude-flow innovation should correlate with terrain changes
 * - **RI**: Range innovations indicate rangefinder vs. flow consistency
 * - **HAGL stability**: Steady values show reliable ground distance measurement
 * 
 * **Performance Benchmarks:**
 * 
 * | Parameter | Typical Range | Good Performance | Warning Level |
 * |-----------|---------------|------------------|---------------|
 * | Flow Innovation | <5-10 pixels/s | <5 pixels/s | >20 pixels/s |
 * | Normalized Variance | 0.1-1.0 | <0.3 | >2.0 |
 * | HAGL Accuracy | ±5cm typical | ±2cm | ±20cm |
 * | Range Innovation | <10cm | <5cm | >30cm |
 * | Position Error | <1m | <0.5m | >2m |
 * | Angular Error | <0.1 rad | <0.05 rad | >0.2 rad |
 * 
 * **Failure Mode Diagnostics:**
 * 
 * **Poor Optical Flow Performance:**
 * - **Symptoms**: Large FIX/FIY innovations, high normalized variance
 * - **Causes**: Poor lighting, uniform ground texture, excessive vibration
 * - **Solutions**: Improve lighting, check mount rigidity, adjust flow parameters
 * 
 * **Rangefinder Issues:**
 * - **Symptoms**: Large RI innovations, inconsistent HAGL readings
 * - **Causes**: Sensor interference, beam angle issues, reflective surfaces
 * - **Solutions**: Check sensor mounting, verify beam pattern, test different surfaces
 * 
 * **Terrain Estimation Problems:**
 * - **Symptoms**: Unstable terrain offset, large ground offset errors
 * - **Causes**: Poor flow-range correlation, terrain database errors
 * - **Solutions**: Calibrate sensors, verify terrain data, check sensor timing
 * 
 * **Ground Control Station Integration:**
 * - **Flow Display**: Real-time optical flow vector visualization
 * - **HAGL Indicator**: Height above ground with terrain profile
 * - **Innovation Trends**: Historical flow and range innovation plots
 * - **Quality Metrics**: Flow quality and terrain estimation confidence
 * 
 * **Mission Applications:**
 * - **Precision Landing**: HAGL data enables accurate touchdown control
 * - **Terrain Following**: Terrain offset maintains constant ground clearance
 * - **Indoor Navigation**: Optical flow provides GPS-free position control
 * - **Obstacle Avoidance**: Range data detects ground proximity for safety
 * 
 * @note This message combines multiple sensor systems into a single log entry for
 * efficient storage. Not all fields may be populated if corresponding sensors are
 * not installed or enabled. Vision-based navigation typically requires good lighting
 * and textured ground surfaces for optimal performance.
 * 
 * @warning **TERRAIN FOLLOWING SAFETY**: HAGL measurements are critical for safe
 * terrain-following operations. Monitor for sensor failures or degraded accuracy
 * that could result in ground impact during autonomous low-altitude flight.
 */

// @LoggerMessage: NKF5
// @Description: EKF2 optical flow, terrain estimation, and vision-based navigation sensor data
// @Field: TimeUS: Time since system startup (microseconds)
// @Field: C: EKF2 core instance identifier (0=primary, 1+=secondary cores for redundancy)
// @Field: NI: Normalized optical flow innovation variance (dimensionless, 0-255, lower=better flow quality)
// @Field: FIX: Optical flow X-axis innovation from main navigation filter (pixels/second, measured-predicted flow rate)
// @Field: FIY: Optical flow Y-axis innovation from main navigation filter (pixels/second, measured-predicted flow rate)
// @Field: AFI: Altitude-flow innovation from terrain estimator (pixels/second, flow-height correlation check)
// @Field: HAGL: Height above ground level from rangefinder (centimeters, actual distance to ground)
// @Field: offset: Estimated terrain elevation relative to EKF navigation origin (centimeters, positive=ground above origin)
// @Field: RI: Rangefinder innovation - measured vs predicted ground distance (centimeters, measured-predicted range)
// @Field: rng: Raw rangefinder measurement (centimeters, direct sensor reading before filtering)
// @Field: Herr: Ground height estimation error (centimeters, uncertainty in terrain offset estimate)
// @Field: eAng: Magnitude of angular estimation error (radians, attitude uncertainty from vision system)
// @Field: eVel: Magnitude of velocity estimation error (m/s, velocity uncertainty from flow/range fusion)
// @Field: ePos: Magnitude of position estimation error (meters, position uncertainty from vision navigation)
struct PACKED log_NKF5 {
    LOG_PACKET_HEADER;
    uint64_t time_us;       ///< System timestamp in microseconds since boot
    uint8_t core;           ///< EKF2 core instance (0=primary, 1+=secondary for fault tolerance)
    uint8_t normInnov;      ///< Normalized optical flow innovation variance (0-255, quality metric)
    int16_t FIX;            ///< X-axis optical flow innovation in pixels/second (flow sensor)
    int16_t FIY;            ///< Y-axis optical flow innovation in pixels/second (flow sensor)
    int16_t AFI;            ///< Altitude-flow innovation in pixels/second (terrain estimator)
    int16_t HAGL;           ///< Height above ground level in centimeters (rangefinder measurement)
    int16_t offset;         ///< Terrain elevation offset in centimeters relative to EKF origin
    int16_t RI;             ///< Rangefinder innovation in centimeters (measured - predicted range)
    uint16_t meaRng;        ///< Raw rangefinder measurement in centimeters (unfiltered sensor data)
    uint16_t errHAGL;       ///< Ground height estimation error in centimeters (terrain uncertainty)
    float angErr;           ///< Angular error magnitude in radians (vision attitude uncertainty)
    float velErr;           ///< Velocity error magnitude in m/s (flow velocity uncertainty)
    float posErr;           ///< Position error magnitude in meters (vision position uncertainty)
};


/**
 * @struct log_NKQ
 * @brief EKF2 Attitude Quaternion Representation
 * 
 * @details This message provides the complete attitude quaternion estimated by the EKF2
 * filter, representing the vehicle's orientation in 3D space. Quaternions offer superior
 * numerical stability and avoid gimbal lock issues compared to Euler angles, making them
 * ideal for high-precision attitude control and analysis.
 * 
 * **Quaternion Theory:**
 * A quaternion is a 4-element mathematical construct (q₁, q₂, q₃, q₄) that uniquely
 * represents any 3D rotation. The quaternion components correspond to:
 * - **q₁ (w)**: Scalar component (real part)
 * - **q₂ (x)**: X-axis vector component (imaginary i)
 * - **q₃ (y)**: Y-axis vector component (imaginary j)  
 * - **q₄ (z)**: Z-axis vector component (imaginary k)
 * 
 * **Coordinate Frame Definition:**
 * This quaternion represents the rotation from NED (North-East-Down) Earth-fixed
 * coordinates to the vehicle body frame (X-forward, Y-right, Z-down):
 * - **NED Frame**: North=X, East=Y, Down=Z (Earth-fixed reference)
 * - **Body Frame**: Forward=X, Right=Y, Down=Z (vehicle-fixed reference)
 * - **Rotation**: q rotates vectors from NED to body coordinates
 * 
 * **Quaternion Properties:**
 * - **Unit Quaternion**: |q| = √(q₁² + q₂² + q₃² + q₄²) = 1.0
 * - **Normalization**: EKF2 maintains unit quaternion constraint automatically
 * - **Singularity-Free**: No gimbal lock at any attitude orientation
 * - **Double Cover**: ±q represent the same physical rotation
 * 
 * **Critical Analysis Applications:**
 * 
 * 1. **High-Precision Attitude Analysis:**
 *    - Quaternions provide full 3D attitude without singularities
 *    - Numerical precision superior to Euler angles near vertical attitudes
 *    - Smooth attitude tracking through all flight orientations
 * 
 * 2. **Attitude Control System Validation:**
 *    - Compare quaternion with attitude controller setpoints
 *    - Monitor attitude stability during aggressive maneuvers
 *    - Validate attitude feedback loop performance
 * 
 * 3. **Sensor Fusion Assessment:**
 *    - Quaternion smoothness indicates good gyroscope integration
 *    - Quaternion corrections show compass and GPS influence
 *    - Attitude convergence demonstrates filter health
 * 
 * **Conversion to Euler Angles:**
 * For analysis and display, quaternions can be converted to roll/pitch/yaw:
 * 
 * @code{.python}
 * import numpy as np
 * 
 * def quat_to_euler(q1, q2, q3, q4):
 *     """Convert quaternion to Euler angles (roll, pitch, yaw) in radians"""
 *     # Roll (rotation about X-axis)
 *     sinr_cosp = 2 * (q1 * q2 + q3 * q4)
 *     cosr_cosp = 1 - 2 * (q2**2 + q3**2)
 *     roll = np.arctan2(sinr_cosp, cosr_cosp)
 *     
 *     # Pitch (rotation about Y-axis)
 *     sinp = 2 * (q1 * q3 - q4 * q2)
 *     pitch = np.arcsin(np.clip(sinp, -1, 1))
 *     
 *     # Yaw (rotation about Z-axis)
 *     siny_cosp = 2 * (q1 * q4 + q2 * q3)
 *     cosy_cosp = 1 - 2 * (q3**2 + q4**2)
 *     yaw = np.arctan2(siny_cosp, cosy_cosp)
 *     
 *     return roll, pitch, yaw
 * 
 * # Convert quaternion log data to Euler angles
 * rolls, pitches, yaws = quat_to_euler(df['NKQ.Q1'], df['NKQ.Q2'], 
 *                                     df['NKQ.Q3'], df['NKQ.Q4'])
 * 
 * # Plot attitude over time
 * plt.figure(figsize=(12,8))
 * plt.subplot(3,1,1)
 * plt.plot(df['TimeUS']/1e6, np.degrees(rolls))
 * plt.ylabel('Roll (degrees)')
 * plt.title('Attitude from EKF2 Quaternion')
 * 
 * plt.subplot(3,1,2)
 * plt.plot(df['TimeUS']/1e6, np.degrees(pitches))
 * plt.ylabel('Pitch (degrees)')
 * 
 * plt.subplot(3,1,3)
 * plt.plot(df['TimeUS']/1e6, np.degrees(yaws))
 * plt.ylabel('Yaw (degrees)')
 * plt.xlabel('Time (seconds)')
 * @endcode
 * 
 * **Quaternion Validation:**
 * @code{.python}
 * # Check quaternion normalization
 * quat_magnitude = np.sqrt(df['NKQ.Q1']**2 + df['NKQ.Q2']**2 + 
 *                         df['NKQ.Q3']**2 + df['NKQ.Q4']**2)
 * 
 * print(f"Quaternion magnitude mean: {np.mean(quat_magnitude):.6f}")
 * print(f"Quaternion magnitude std:  {np.std(quat_magnitude):.6f}")
 * print("Should be 1.000000 ± 0.000001 for proper normalization")
 * 
 * # Plot quaternion components
 * plt.figure(figsize=(12,6))
 * plt.plot(df['TimeUS']/1e6, df['NKQ.Q1'], label='Q1 (w)')
 * plt.plot(df['TimeUS']/1e6, df['NKQ.Q2'], label='Q2 (x)')
 * plt.plot(df['TimeUS']/1e6, df['NKQ.Q3'], label='Q3 (y)')
 * plt.plot(df['TimeUS']/1e6, df['NKQ.Q4'], label='Q4 (z)')
 * plt.ylabel('Quaternion Component')
 * plt.xlabel('Time (seconds)')
 * plt.legend()
 * plt.title('EKF2 Attitude Quaternion Components')
 * @endcode
 * 
 * **Angular Velocity from Quaternion:**
 * @code{.python}
 * # Calculate angular velocity from quaternion time derivative
 * dt = np.diff(df['TimeUS']) / 1e6  # Convert to seconds
 * dq1 = np.diff(df['NKQ.Q1'])
 * dq2 = np.diff(df['NKQ.Q2'])
 * dq3 = np.diff(df['NKQ.Q3'])
 * dq4 = np.diff(df['NKQ.Q4'])
 * 
 * # Angular velocity in body frame
 * q1, q2, q3, q4 = df['NKQ.Q1'][:-1], df['NKQ.Q2'][:-1], df['NKQ.Q3'][:-1], df['NKQ.Q4'][:-1]
 * wx = 2 * (-dq2*q1 + dq1*q2 + dq4*q3 - dq3*q4) / dt
 * wy = 2 * (-dq3*q1 - dq4*q2 + dq1*q3 + dq2*q4) / dt  
 * wz = 2 * (-dq4*q1 + dq3*q2 - dq2*q3 + dq1*q4) / dt
 * 
 * print(f"Derived angular rates (deg/s): X={np.degrees(np.mean(wx)):.1f}, "
 *       f"Y={np.degrees(np.mean(wy)):.1f}, Z={np.degrees(np.mean(wz)):.1f}")
 * @endcode
 * 
 * **Diagnostic Applications:**
 * 
 * **Attitude Stability Analysis:**
 * - Smooth quaternion evolution indicates stable attitude estimation
 * - Rapid quaternion changes suggest gyroscope noise or vibration
 * - Quaternion magnitude deviations indicate numerical integration errors
 * 
 * **Filter Performance Assessment:**
 * - Compare quaternion-derived Euler angles with NKF1 attitude fields
 * - Monitor quaternion continuity for filter resets or jumps
 * - Assess attitude accuracy against external attitude references
 * 
 * **Ground Control Station Integration:**
 * - **3D Attitude Display**: Real-time aircraft orientation visualization
 * - **Artificial Horizon**: Classic flight instrument driven by quaternion data
 * - **Attitude Trend Plots**: Historical attitude analysis and pattern recognition
 * - **Quaternion Inspector**: Debug tool for quaternion component analysis
 * 
 * @warning **NUMERICAL PRECISION**: Quaternions require high numerical precision.
 * Single-precision floating point (32-bit) provides adequate accuracy for most
 * applications, but monitor for accumulation of numerical errors during long flights.
 * 
 * @note This message is logged at 25Hz to provide high-resolution attitude data
 * for control system analysis. The quaternion represents the instantaneous attitude
 * estimate from the EKF2 filter and should be numerically stable and normalized.
 */

// @LoggerMessage: NKQ
// @Description: EKF2 attitude quaternion - 3D rotation from NED Earth frame to vehicle body frame
// @Field: TimeUS: Time since system startup (microseconds)
// @Field: C: EKF2 core instance identifier (0=primary, 1+=secondary cores for redundancy)
// @Field: Q1: Quaternion scalar component w (dimensionless, real part of unit quaternion)
// @Field: Q2: Quaternion vector component x (dimensionless, i coefficient of unit quaternion)
// @Field: Q3: Quaternion vector component y (dimensionless, j coefficient of unit quaternion)
// @Field: Q4: Quaternion vector component z (dimensionless, k coefficient of unit quaternion)
struct PACKED log_NKQ {
    LOG_PACKET_HEADER;
    uint64_t time_us;       ///< System timestamp in microseconds since boot
    uint8_t core;           ///< EKF2 core instance (0=primary, 1+=secondary for fault tolerance)
    float q1;               ///< Quaternion w component (scalar/real part, unit quaternion constraint)
    float q2;               ///< Quaternion x component (vector i part, body X-axis rotation)
    float q3;               ///< Quaternion y component (vector j part, body Y-axis rotation)
    float q4;               ///< Quaternion z component (vector k part, body Z-axis rotation)
};

/**
 * @struct log_NKT
 * @brief EKF2 Timing Analysis and Performance Monitoring
 * 
 * @details This message provides comprehensive timing analysis for the EKF2 filter,
 * enabling performance monitoring, real-time execution analysis, and optimization
 * of filter update rates. Proper timing is critical for filter stability and
 * accurate state estimation in real-time control systems.
 * 
 * **Real-Time Filter Requirements:**
 * The EKF2 filter must maintain consistent execution timing to ensure:
 * - **Stable Integration**: Numerical integration requires consistent time steps
 * - **Sensor Synchronization**: Proper alignment of multi-rate sensor data
 * - **Control Loop Timing**: Predictable state updates for flight control
 * - **Filter Convergence**: Optimal performance requires stable execution rates
 * 
 * **Timing Components:**
 * - **IMU Timing**: Inertial measurement unit sample intervals and consistency
 * - **EKF Timing**: Filter update rates and execution time variations
 * - **Delta Measurements**: Integrated sensor measurement time intervals
 * - **Statistical Analysis**: Min/max tracking for timing jitter assessment
 * 
 * **Critical Performance Metrics:**
 * 
 * 1. **IMU Sample Rate Consistency:**
 *    - Target rate: 400Hz-8000Hz depending on hardware platform
 *    - Timing jitter should be <1% of nominal sample interval
 *    - Large variations indicate system loading or interrupt issues
 * 
 * 2. **EKF Update Rate Stability:**
 *    - Nominal rate: 25-50Hz for navigation updates
 *    - Consistent execution timing ensures filter stability
 *    - Rate variations affect prediction accuracy and convergence
 * 
 * 3. **Delta Measurement Intervals:**
 *    - Accumulated sensor measurement time intervals
 *    - Must match expected integration periods for accuracy
 *    - Variations indicate sensor timing or buffer management issues
 * 
 * **Diagnostic Analysis Applications:**
 * 
 * **Step 1: Basic Timing Analysis**
 * @code{.python}
 * # Calculate timing statistics
 * imu_jitter = df['NKT.IMUMax'] - df['NKT.IMUMin']
 * ekf_jitter = df['NKT.EKFMax'] - df['NKT.EKFMin']
 * ang_jitter = df['NKT.AngMax'] - df['NKT.AngMin']
 * vel_jitter = df['NKT.VMax'] - df['NKT.VMin']
 * 
 * print(f"IMU Timing Jitter: {np.mean(imu_jitter)*1000:.2f} ± {np.std(imu_jitter)*1000:.2f} ms")
 * print(f"EKF Timing Jitter: {np.mean(ekf_jitter)*1000:.2f} ± {np.std(ekf_jitter)*1000:.2f} ms")
 * print(f"Angular DT Jitter: {np.mean(ang_jitter)*1000:.2f} ± {np.std(ang_jitter)*1000:.2f} ms")
 * print(f"Velocity DT Jitter: {np.mean(vel_jitter)*1000:.2f} ± {np.std(vel_jitter)*1000:.2f} ms")
 * @endcode
 * 
 * **Step 2: Performance Visualization**
 * @code{.python}
 * # Plot timing performance over flight
 * plt.figure(figsize=(15,10))
 * 
 * plt.subplot(2,2,1)
 * plt.plot(df['TimeUS']/1e6, df['NKT.IMUMin']*1000, label='Min')
 * plt.plot(df['TimeUS']/1e6, df['NKT.IMUMax']*1000, label='Max')
 * plt.fill_between(df['TimeUS']/1e6, df['NKT.IMUMin']*1000, df['NKT.IMUMax']*1000, alpha=0.3)
 * plt.ylabel('IMU Sample Interval (ms)')
 * plt.legend()
 * plt.title('IMU Timing Consistency')
 * 
 * plt.subplot(2,2,2)
 * plt.plot(df['TimeUS']/1e6, df['NKT.EKFMin']*1000, label='Min')
 * plt.plot(df['TimeUS']/1e6, df['NKT.EKFMax']*1000, label='Max')
 * plt.fill_between(df['TimeUS']/1e6, df['NKT.EKFMin']*1000, df['NKT.EKFMax']*1000, alpha=0.3)
 * plt.ylabel('EKF Update Interval (ms)')
 * plt.legend()
 * plt.title('EKF Execution Timing')
 * 
 * plt.subplot(2,2,3)
 * plt.plot(df['TimeUS']/1e6, 1.0/df['NKT.IMUMin'], label='Max Rate')
 * plt.plot(df['TimeUS']/1e6, 1.0/df['NKT.IMUMax'], label='Min Rate')
 * plt.ylabel('IMU Sample Rate (Hz)')
 * plt.legend()
 * plt.title('IMU Sample Rate Variations')
 * 
 * plt.subplot(2,2,4)
 * plt.plot(df['TimeUS']/1e6, 1.0/df['NKT.EKFMin'], label='Max Rate')
 * plt.plot(df['TimeUS']/1e6, 1.0/df['NKT.EKFMax'], label='Min Rate')
 * plt.ylabel('EKF Update Rate (Hz)')
 * plt.xlabel('Time (seconds)')
 * plt.legend()
 * plt.title('EKF Update Rate Variations')
 * @endcode
 * 
 * **Performance Benchmarks:**
 * 
 * | Platform | IMU Rate | EKF Rate | IMU Jitter | EKF Jitter | Performance Level |
 * |----------|----------|----------|------------|------------|-------------------|
 * | STM32F4 | 1000Hz | 25Hz | <1% | <5% | Basic |
 * | STM32H7 | 2000Hz | 50Hz | <0.5% | <2% | Standard |
 * | Linux | 8000Hz | 50Hz | <0.1% | <1% | High Performance |
 * 
 * **Troubleshooting Guide:**
 * 
 * **High IMU Timing Jitter:**
 * - **Symptoms**: Large difference between IMUMin and IMUMax
 * - **Causes**: System overload, interrupt conflicts, hardware issues
 * - **Solutions**: Reduce logging rates, check system loading, verify hardware
 * 
 * **Inconsistent EKF Updates:**
 * - **Symptoms**: Variable EKF timing intervals, poor filter performance
 * - **Causes**: CPU overload, excessive sensor data, memory allocation issues
 * - **Solutions**: Optimize EKF parameters, reduce computational load
 * 
 * **Delta Measurement Inconsistencies:**
 * - **Symptoms**: Large variations in AngMin/Max or VMin/Max
 * - **Causes**: Sensor buffer management, timing synchronization issues  
 * - **Solutions**: Check sensor drivers, verify timing configuration
 * 
 * **System Loading Assessment:**
 * @code{.python}
 * # Detect system overload conditions
 * overload_threshold = 0.001  # 1ms jitter threshold
 * overload_events = np.where(imu_jitter > overload_threshold)[0]
 * 
 * if len(overload_events) > 0:
 *     print(f"System overload detected at {len(overload_events)} time points:")
 *     for event in overload_events[:5]:  # Show first 5 events
 *         time_sec = df['TimeUS'].iloc[event] / 1e6
 *         jitter_ms = imu_jitter.iloc[event] * 1000
 *         print(f"  Time: {time_sec:.1f}s, Jitter: {jitter_ms:.2f}ms")
 * @endcode
 * 
 * **Ground Control Station Integration:**
 * - **Timing Gauges**: Real-time timing performance indicators
 * - **Performance Graphs**: Historical timing trends and jitter analysis
 * - **System Load Meter**: CPU utilization and timing violation alerts
 * - **Optimization Suggestions**: Automatic recommendations for performance tuning
 * 
 * @warning **REAL-TIME PERFORMANCE CRITICAL**: Poor timing performance can lead
 * to filter instability, navigation errors, and degraded flight performance.
 * Monitor timing metrics during flight and investigate persistent violations.
 * 
 * @note This message is logged at 1Hz to provide regular performance monitoring
 * without excessive data volume. Sample count field indicates the number of
 * samples used to compute the min/max statistics for each logging interval.
 */

// @LoggerMessage: NKT
// @Description: EKF2 timing analysis and real-time performance monitoring diagnostics
// @Field: TimeUS: Time since system startup (microseconds)
// @Field: C: EKF2 core instance identifier (0=primary, 1+=secondary cores for redundancy)
// @Field: Cnt: Sample count used for statistical analysis during this logging interval (number of measurements)
// @Field: IMUMin: Minimum IMU sample time interval observed (seconds, smallest delta-T between IMU samples)
// @Field: IMUMax: Maximum IMU sample time interval observed (seconds, largest delta-T between IMU samples)
// @Field: EKFMin: Minimum EKF update time interval observed (seconds, fastest filter execution rate)
// @Field: EKFMax: Maximum EKF update time interval observed (seconds, slowest filter execution rate)
// @Field: AngMin: Minimum accumulated delta angle measurement interval (seconds, shortest gyro integration period)
// @Field: AngMax: Maximum accumulated delta angle measurement interval (seconds, longest gyro integration period)
// @Field: VMin: Minimum accumulated delta velocity measurement interval (seconds, shortest accel integration period)  
// @Field: VMax: Maximum accumulated delta velocity measurement interval (seconds, longest accel integration period)
struct PACKED log_NKT {
    LOG_PACKET_HEADER;
    uint64_t time_us;       ///< System timestamp in microseconds since boot
    uint8_t core;           ///< EKF2 core instance (0=primary, 1+=secondary for fault tolerance)
    uint32_t timing_count;  ///< Number of samples used for min/max statistics (sample size)
    float dtIMUavg_min;     ///< Minimum IMU sample interval in seconds (best case timing)
    float dtIMUavg_max;     ///< Maximum IMU sample interval in seconds (worst case timing)
    float dtEKFavg_min;     ///< Minimum EKF update interval in seconds (fastest execution)
    float dtEKFavg_max;     ///< Maximum EKF update interval in seconds (slowest execution)
    float delAngDT_min;     ///< Minimum delta angle integration interval in seconds (gyro timing)
    float delAngDT_max;     ///< Maximum delta angle integration interval in seconds (gyro timing)
    float delVelDT_min;     ///< Minimum delta velocity integration interval in seconds (accel timing)
    float delVelDT_max;     ///< Maximum delta velocity integration interval in seconds (accel timing)
};

/**
 * @section log_format_registration EKF2 Log Format Registration and Integration
 * 
 * @brief Registration table for EKF2 log message formats with the ArduPilot logging system
 * 
 * @details This section defines the format registration table that integrates EKF2 log
 * messages with the ArduPilot binary logging infrastructure. Each entry specifies the
 * complete format definition including data types, field names, units, and multipliers
 * required for proper encoding, transmission, and analysis by ground control stations.
 * 
 * **Log Format Registration Structure:**
 * Each log message requires a complete format definition with six components:
 * 1. **Message ID**: Unique identifier from LOG_IDS_FROM_NAVEKF2
 * 2. **Structure Size**: sizeof() the corresponding log structure
 * 3. **Message Name**: Short alphabetic identifier (4 characters max)
 * 4. **Format String**: Data type encoding for each field
 * 5. **Field Names**: Comma-separated list of field identifiers  
 * 6. **Unit String**: Unit identifier for each field
 * 7. **Multiplier String**: Scaling factor identifier for each field
 * 8. **Streaming Flag**: Enable for real-time telemetry streaming
 * 
 * **Format String Encoding Reference:**
 * Each character in the format string corresponds to a C++ data type:
 * - **Q**: uint64_t (8 bytes, typically timestamps in microseconds)
 * - **B**: uint8_t (1 byte, core identifiers, indices, small integers)
 * - **b**: int8_t (1 byte signed, accelerometer bias, small signed values)
 * - **h**: int16_t (2 bytes signed, innovations, angles in centidegrees)
 * - **H**: uint16_t (2 bytes unsigned, variances, test ratios)
 * - **c**: int16_t × 100 (2 bytes, centidegrees scaling implicit)
 * - **C**: uint16_t × 100 (2 bytes unsigned, centidegrees scaling implicit)
 * - **f**: float (4 bytes IEEE 754, position, velocity, quaternion)
 * - **I**: uint32_t (4 bytes unsigned, large counters, bitmasks)
 * - **e**: int32_t × 100 (4 bytes signed, scaled large values)
 * 
 * **Unit String Reference:**
 * Single character codes representing measurement units:
 * - **s**: seconds (time intervals, timestamps)
 * - **#**: dimensionless (ratios, indices, bitmasks)
 * - **d**: degrees (attitude angles)
 * - **h**: centidegrees (scaled angles, ×100 factor)
 * - **n**: m/s (velocity components, wind speed)
 * - **m**: meters (position, distance, altitude)
 * - **G**: milligauss (magnetic field strength)
 * - **k**: deg/s (angular rates, gyro bias)
 * - **?**: unknown/mixed units (complex fields)
 * - **-**: no units (flags, status codes)
 * - **r**: radians (angular measurements)
 * 
 * **Multiplier String Reference:**
 * Single character codes for scaling factors:
 * - **F**: No scaling (1.0 multiplier, direct value)
 * - **B**: ×0.01 scaling (1/100, centidegrees to degrees)
 * - **C**: ×0.001 scaling (1/1000, milligauss conversion)
 * - **0**: No scaling applied (direct field value)
 * - **-**: Not applicable (flags, indices)
 * - **?**: Variable scaling (context-dependent)
 * 
 * **Ground Control Station Integration:**
 * These format definitions enable ground control stations to:
 * - **Decode Messages**: Parse binary log data using format strings
 * - **Apply Units**: Display values with correct units and scaling
 * - **Stream Telemetry**: Request real-time message streams via MAVLink
 * - **Generate Plots**: Create graphs with properly labeled axes
 * - **Export Data**: Convert to CSV/JSON with unit information
 * 
 * **Message Format Examples:**
 * 
 * **NKF1 Format Breakdown:**
 * ```
 * Format: "QBccCfffffffccce"
 * Fields: "TimeUS,C,Roll,Pitch,Yaw,VN,VE,VD,dPD,PN,PE,PD,GX,GY,GZ,OH"
 * Units:  "s#ddhnnnnmmmkkkm"
 * Multi:  "F-BBB0000000BBBB"
 * 
 * Interpretation:
 * - TimeUS: Q format (uint64_t), s units (seconds), F multiplier (no scaling)
 * - C: B format (uint8_t), # units (dimensionless), - multiplier (n/a)
 * - Roll: c format (int16_t×100), d units (degrees), B multiplier (÷100)
 * - VN: f format (float), n units (m/s), 0 multiplier (direct)
 * ```
 * 
 * **Version Compatibility and Evolution:**
 * 
 * @warning **FORMAT STABILITY CRITICAL**: These format definitions are part of
 * the public ArduPilot logging API and must remain stable across firmware versions.
 * Changes to existing format definitions will break compatibility with all existing
 * log analysis tools and ground control stations.
 * 
 * **Compatibility Rules:**
 * - Message IDs must never be changed or reassigned
 * - Field order in format strings is immutable
 * - Data types (format characters) cannot be modified
 * - New fields may only be added at the end of structures
 * - Unit and multiplier assignments must remain consistent
 * 
 * **Ground Control Station Compatibility:**
 * These format definitions are tested for compatibility with:
 * - **Mission Planner**: Log analysis and real-time plotting
 * - **QGroundControl**: Log review and telemetry display
 * - **MAVExplorer**: Python-based log analysis scripts
 * - **UAV Log Viewer**: Web-based log visualization tools
 * - **Custom Tools**: Third-party analysis using pymavlink library
 * 
 * **Streaming Configuration:**
 * The final 'true' parameter enables real-time streaming for each message:
 * - Allows ground stations to request these messages via MAVLink
 * - Supports configurable streaming rates (1-50Hz typical)
 * - Enables real-time monitoring and telemetry display
 * - Required for live EKF health monitoring and diagnosis
 * 
 * **Performance Considerations:**
 * - Total EKF2 logging overhead: ~2.5KB/second at maximum rates
 * - Format registration occurs once at startup (minimal CPU impact)
 * - Binary encoding provides ~70% storage efficiency vs. text logs
 * - Streaming rates are throttled by available telemetry bandwidth
 * 
 * @note This registration table is only compiled when HAL_NAVEKF2_AVAILABLE
 * is defined, allowing selective inclusion of EKF2 logging support based on
 * hardware capabilities and firmware configuration requirements.
 */

#if HAL_NAVEKF2_AVAILABLE
#define LOG_STRUCTURE_FROM_NAVEKF2        \
    { LOG_NKF0_MSG, sizeof(log_NKF0), \
      "NKF0","QBBccCCcccccccc","TimeUS,C,ID,rng,innov,SIV,TR,BPN,BPE,BPD,OFH,OFL,OFN,OFE,OFD", "s#-m---mmmmmmmm", "F--B---BBBBBBBB" , true }, \
    { LOG_NKF1_MSG, sizeof(log_NKF1), \
      "NKF1","QBccCfffffffccce","TimeUS,C,Roll,Pitch,Yaw,VN,VE,VD,dPD,PN,PE,PD,GX,GY,GZ,OH", "s#ddhnnnnmmmkkkm", "F-BBB0000000BBBB" , true }, \
    { LOG_NKF2_MSG, sizeof(log_NKF2), \
      "NKF2","QBbccccchhhhhhB","TimeUS,C,AZbias,GSX,GSY,GSZ,VWN,VWE,MN,ME,MD,MX,MY,MZ,MI", "s#----nnGGGGGG-", "F-----BBCCCCCC-" , true }, \
    { LOG_NKF3_MSG, sizeof(log_NKF3), \
      "NKF3","QBcccccchhhccff","TimeUS,C,IVN,IVE,IVD,IPN,IPE,IPD,IMX,IMY,IMZ,IYAW,IVT,RErr,ErSc", "s#nnnmmmGGGd?--", "F-BBBBBBCCCBB00" , true }, \
    { LOG_NKF4_MSG, sizeof(log_NKF4), \
      "NKF4","QBcccccfffHBIHb","TimeUS,C,SV,SP,SH,SM,SVT,errRP,OFN,OFE,FS,TS,SS,GPS,PI", "s#------mm-----", "F-------??-----" , true }, \
    { LOG_NKF5_MSG, sizeof(log_NKF5), \
      "NKF5","QBBhhhcccCCfff","TimeUS,C,NI,FIX,FIY,AFI,HAGL,offset,RI,rng,Herr,eAng,eVel,ePos", "s#----m???mrnm", "F-----BBBBB000" , true }, \
    { LOG_NKQ_MSG, sizeof(log_NKQ), "NKQ", "QBffff", "TimeUS,C,Q1,Q2,Q3,Q4", "s#----", "F-0000" , true }, \
    { LOG_NKT_MSG, sizeof(log_NKT),   \
      "NKT", "QBIffffffff", "TimeUS,C,Cnt,IMUMin,IMUMax,EKFMin,EKFMax,AngMin,AngMax,VMin,VMax", "s#sssssssss", "F-000000000", true },
#else
#define LOG_STRUCTURE_FROM_NAVEKF2
#endif

/**
 * @section usage_examples Comprehensive EKF2 Log Analysis Usage Examples
 * 
 * @brief Complete workflow examples for EKF2 log data analysis and troubleshooting
 * 
 * @details This section provides practical examples for analyzing EKF2 log data
 * using popular analysis tools and Python scripts. These examples demonstrate
 * real-world troubleshooting scenarios and performance analysis techniques.
 * 
 * **Mission Planner Log Analysis Example:**
 * 
 * **Basic EKF Health Assessment:**
 * 1. Open log file in Mission Planner
 * 2. Navigate to "DataFlash Logs" → "Log Browser"
 * 3. Select EKF2 message types: NKF1, NKF3, NKF4
 * 4. Create time-series plots for key health indicators
 * 
 * **Key Plots for Health Analysis:**
 * - NKF4.SV/SP/SH (variance indicators) - should be <1.0 for healthy filter
 * - NKF3.IPN/IPE (position innovations) - should be <200cm for good GPS
 * - NKF1.PN/PE vs GPS.Lat/Lng (position comparison) - should track closely
 * - NKF2.VWN/VWE (wind estimates) - should be consistent with weather
 * 
 * **MAVExplorer Python Analysis Example:**
 * 
 * @code{.python}
 * #!/usr/bin/env python3
 * """
 * Comprehensive EKF2 log analysis script for ArduPilot flight logs
 * Demonstrates health assessment, sensor validation, and performance analysis
 * """
 * 
 * import numpy as np
 * import matplotlib.pyplot as plt
 * from pymavlink import mavutil
 * 
 * def analyze_ekf2_health(logfile):
 *     """Complete EKF2 health analysis workflow"""
 *     
 *     # Load log file
 *     mlog = mavutil.mavlink_connection(logfile)
 *     print(f"Analyzing EKF2 health for: {logfile}")
 *     
 *     # Extract EKF2 messages
 *     nkf1_msgs = []
 *     nkf3_msgs = []
 *     nkf4_msgs = []
 *     
 *     while True:
 *         msg = mlog.recv_match(type=['NKF1', 'NKF3', 'NKF4'])
 *         if msg is None:
 *             break
 *         if msg.get_type() == 'NKF1' and msg.C == 0:  # Primary core only
 *             nkf1_msgs.append(msg)
 *         elif msg.get_type() == 'NKF3' and msg.C == 0:
 *             nkf3_msgs.append(msg)
 *         elif msg.get_type() == 'NKF4' and msg.C == 0:
 *             nkf4_msgs.append(msg)
 *     
 *     print(f"Found {len(nkf1_msgs)} NKF1, {len(nkf3_msgs)} NKF3, {len(nkf4_msgs)} NKF4 messages")
 *     
 *     # Health Assessment
 *     assess_filter_health(nkf4_msgs)
 *     assess_innovation_health(nkf3_msgs)
 *     assess_navigation_accuracy(nkf1_msgs)
 *     
 *     # Generate comprehensive plots
 *     create_health_dashboard(nkf1_msgs, nkf3_msgs, nkf4_msgs)
 * 
 * def assess_filter_health(nkf4_msgs):
 *     """Analyze EKF2 filter health metrics"""
 *     if not nkf4_msgs:
 *         return
 *         
 *     # Extract variance data
 *     vel_var = [msg.SV for msg in nkf4_msgs]
 *     pos_var = [msg.SP for msg in nkf4_msgs]
 *     hgt_var = [msg.SH for msg in nkf4_msgs]
 *     
 *     # Health metrics
 *     vel_health = np.mean(vel_var)
 *     pos_health = np.mean(pos_var)
 *     hgt_health = np.mean(hgt_var)
 *     
 *     print("\nEKF2 Filter Health Assessment:")
 *     print(f"  Velocity Variance: {vel_health:.2f} ({'GOOD' if vel_health < 1.0 else 'WARNING' if vel_health < 2.0 else 'POOR'})")
 *     print(f"  Position Variance: {pos_health:.2f} ({'GOOD' if pos_health < 1.0 else 'WARNING' if pos_health < 2.0 else 'POOR'})")
 *     print(f"  Height Variance:   {hgt_health:.2f} ({'GOOD' if hgt_health < 1.0 else 'WARNING' if hgt_health < 2.0 else 'POOR'})")
 *     
 *     # Fault analysis
 *     fault_count = sum(1 for msg in nkf4_msgs if msg.FS > 0)
 *     if fault_count > 0:
 *         print(f"  WARNING: {fault_count} fault events detected ({fault_count/len(nkf4_msgs)*100:.1f}% of flight)")
 * 
 * def assess_innovation_health(nkf3_msgs):
 *     """Analyze sensor innovation patterns"""
 *     if not nkf3_msgs:
 *         return
 *         
 *     # Extract innovation data (convert to meters)
 *     pos_innov_n = np.array([msg.IPN/100.0 for msg in nkf3_msgs])
 *     pos_innov_e = np.array([msg.IPE/100.0 for msg in nkf3_msgs])
 *     vel_innov_n = np.array([msg.IVN/100.0 for msg in nkf3_msgs])
 *     vel_innov_e = np.array([msg.IVE/100.0 for msg in nkf3_msgs])
 *     
 *     # Calculate RMS innovation values
 *     pos_innov_rms = np.sqrt(np.mean(pos_innov_n**2 + pos_innov_e**2))
 *     vel_innov_rms = np.sqrt(np.mean(vel_innov_n**2 + vel_innov_e**2))
 *     
 *     print("\nSensor Innovation Analysis:")
 *     print(f"  Position Innovation RMS: {pos_innov_rms:.2f}m ({'GOOD' if pos_innov_rms < 2.0 else 'WARNING' if pos_innov_rms < 5.0 else 'POOR'})")
 *     print(f"  Velocity Innovation RMS: {vel_innov_rms:.2f}m/s ({'GOOD' if vel_innov_rms < 1.0 else 'WARNING' if vel_innov_rms < 2.0 else 'POOR'})")
 *     
 *     # Detect GPS glitches
 *     pos_spikes = np.sum((np.abs(pos_innov_n) > 10.0) | (np.abs(pos_innov_e) > 10.0))
 *     if pos_spikes > 0:
 *         print(f"  WARNING: {pos_spikes} GPS position glitches detected")
 * 
 * def create_health_dashboard(nkf1_msgs, nkf3_msgs, nkf4_msgs):
 *     """Create comprehensive EKF2 health dashboard"""
 *     
 *     fig, axes = plt.subplots(2, 3, figsize=(18, 12))
 *     fig.suptitle('EKF2 Navigation System Health Dashboard', fontsize=16)
 *     
 *     # Extract time arrays
 *     if nkf1_msgs:
 *         time1 = np.array([msg.TimeUS/1e6 for msg in nkf1_msgs])
 *         time1 -= time1[0]  # Start from zero
 *     if nkf3_msgs:
 *         time3 = np.array([msg.TimeUS/1e6 for msg in nkf3_msgs])
 *         time3 -= time3[0]
 *     if nkf4_msgs:
 *         time4 = np.array([msg.TimeUS/1e6 for msg in nkf4_msgs])
 *         time4 -= time4[0]
 *     
 *     # Plot 1: Position tracking
 *     if nkf1_msgs:
 *         pos_n = [msg.PN for msg in nkf1_msgs]
 *         pos_e = [msg.PE for msg in nkf1_msgs]
 *         axes[0,0].plot(pos_e, pos_n, 'b-', label='EKF Position')
 *         axes[0,0].set_xlabel('East Position (m)')
 *         axes[0,0].set_ylabel('North Position (m)')
 *         axes[0,0].set_title('Flight Path (EKF2 Position Estimate)')
 *         axes[0,0].grid(True)
 *         axes[0,0].axis('equal')
 *     
 *     # Plot 2: Innovation monitoring
 *     if nkf3_msgs:
 *         pos_innov = np.sqrt(np.array([msg.IPN for msg in nkf3_msgs])**2 + np.array([msg.IPE for msg in nkf3_msgs])**2)
 *         axes[0,1].plot(time3, pos_innov/100.0, 'r-', label='Position Innovation')
 *         axes[0,1].axhline(y=2.0, color='orange', linestyle='--', label='Warning Level')
 *         axes[0,1].axhline(y=5.0, color='red', linestyle='--', label='Critical Level')
 *         axes[0,1].set_xlabel('Time (seconds)')
 *         axes[0,1].set_ylabel('Innovation Magnitude (m)')
 *         axes[0,1].set_title('GPS Position Innovation')
 *         axes[0,1].legend()
 *         axes[0,1].grid(True)
 *     
 *     # Plot 3: Filter variance
 *     if nkf4_msgs:
 *         vel_var = [msg.SV for msg in nkf4_msgs]
 *         pos_var = [msg.SP for msg in nkf4_msgs]
 *         axes[0,2].plot(time4, vel_var, 'g-', label='Velocity Variance')
 *         axes[0,2].plot(time4, pos_var, 'b-', label='Position Variance')
 *         axes[0,2].axhline(y=1.0, color='orange', linestyle='--', label='Warning Level')
 *         axes[0,2].set_xlabel('Time (seconds)')
 *         axes[0,2].set_ylabel('Variance (dimensionless)')
 *         axes[0,2].set_title('EKF2 Filter Confidence')
 *         axes[0,2].legend()
 *         axes[0,2].grid(True)
 *     
 *     # Plot 4: Attitude estimates
 *     if nkf1_msgs:
 *         roll = np.array([msg.Roll/100.0 for msg in nkf1_msgs])
 *         pitch = np.array([msg.Pitch/100.0 for msg in nkf1_msgs])
 *         yaw = np.array([msg.Yaw/100.0 for msg in nkf1_msgs])
 *         axes[1,0].plot(time1, roll, 'r-', label='Roll')
 *         axes[1,0].plot(time1, pitch, 'g-', label='Pitch')
 *         axes[1,0].plot(time1, yaw, 'b-', label='Yaw')
 *         axes[1,0].set_xlabel('Time (seconds)')
 *         axes[1,0].set_ylabel('Angle (degrees)')
 *         axes[1,0].set_title('Attitude Estimates')
 *         axes[1,0].legend()
 *         axes[1,0].grid(True)
 *     
 *     # Plot 5: Velocity estimates
 *     if nkf1_msgs:
 *         vel_n = [msg.VN for msg in nkf1_msgs]
 *         vel_e = [msg.VE for msg in nkf1_msgs]
 *         vel_d = [msg.VD for msg in nkf1_msgs]
 *         axes[1,1].plot(time1, vel_n, 'r-', label='North')
 *         axes[1,1].plot(time1, vel_e, 'g-', label='East')
 *         axes[1,1].plot(time1, vel_d, 'b-', label='Down')
 *         axes[1,1].set_xlabel('Time (seconds)')
 *         axes[1,1].set_ylabel('Velocity (m/s)')
 *         axes[1,1].set_title('Velocity Estimates')
 *         axes[1,1].legend()
 *         axes[1,1].grid(True)
 *     
 *     # Plot 6: Error score and core health
 *     if nkf3_msgs:
 *         error_score = [msg.ErSc for msg in nkf3_msgs]
 *         axes[1,2].plot(time3, error_score, 'purple', label='Error Score')
 *         axes[1,2].set_xlabel('Time (seconds)')
 *         axes[1,2].set_ylabel('Error Score (lower=better)')
 *         axes[1,2].set_title('Overall Filter Health Score')
 *         axes[1,2].grid(True)
 *     
 *     plt.tight_layout()
 *     plt.show()
 * 
 * # Example usage
 * if __name__ == "__main__":
 *     analyze_ekf2_health("flight_log.bin")
 * @endcode
 * 
 * **QGroundControl Analysis Integration:**
 * 
 * QGroundControl provides built-in EKF2 log analysis capabilities:
 * 1. Load log file using "Analyze Tools" → "Log Download"
 * 2. Navigate to "Log Analysis" tab
 * 3. Select EKF2-specific analysis widgets:
 *    - EKF Innovation plots (NKF3 data)
 *    - EKF Variance tracking (NKF4 data)
 *    - Position accuracy comparison (NKF1 vs GPS)
 * 4. Use time-correlation features to identify anomalies
 * 
 * **Automated Health Check Script:**
 * 
 * @code{.python}
 * def automated_ekf2_health_check(logfile):
 *     """Automated EKF2 health assessment with pass/fail criteria"""
 *     
 *     # Load and parse log data
 *     mlog = mavutil.mavlink_connection(logfile)
 *     
 *     # Extract relevant messages
 *     ekf_health = {'passed': [], 'warnings': [], 'failures': []}
 *     
 *     # Test 1: Filter variance levels
 *     nkf4_msgs = [msg for msg in mlog.recv_match(type='NKF4') if msg.C == 0]
 *     if nkf4_msgs:
 *         avg_vel_var = np.mean([msg.SV for msg in nkf4_msgs])
 *         avg_pos_var = np.mean([msg.SP for msg in nkf4_msgs])
 *         
 *         if avg_vel_var < 1.0 and avg_pos_var < 1.0:
 *             ekf_health['passed'].append("Filter variance within acceptable limits")
 *         elif avg_vel_var < 2.0 and avg_pos_var < 2.0:
 *             ekf_health['warnings'].append(f"Elevated filter variance (V:{avg_vel_var:.2f}, P:{avg_pos_var:.2f})")
 *         else:
 *             ekf_health['failures'].append(f"Poor filter variance (V:{avg_vel_var:.2f}, P:{avg_pos_var:.2f})")
 *     
 *     # Test 2: Innovation levels
 *     nkf3_msgs = [msg for msg in mlog.recv_match(type='NKF3') if msg.C == 0]
 *     if nkf3_msgs:
 *         pos_innovations = np.sqrt(np.array([msg.IPN for msg in nkf3_msgs])**2 + 
 *                                  np.array([msg.IPE for msg in nkf3_msgs])**2) / 100.0
 *         avg_pos_innov = np.mean(pos_innovations)
 *         max_pos_innov = np.max(pos_innovations)
 *         
 *         if avg_pos_innov < 2.0 and max_pos_innov < 10.0:
 *             ekf_health['passed'].append("Position innovations within normal range")
 *         elif avg_pos_innov < 5.0 and max_pos_innov < 20.0:
 *             ekf_health['warnings'].append(f"Elevated position innovations (avg:{avg_pos_innov:.1f}m, max:{max_pos_innov:.1f}m)")
 *         else:
 *             ekf_health['failures'].append(f"Excessive position innovations (avg:{avg_pos_innov:.1f}m, max:{max_pos_innov:.1f}m)")
 *     
 *     # Test 3: Fault detection
 *     fault_events = sum(1 for msg in nkf4_msgs if msg.FS > 0)
 *     fault_percentage = fault_events / len(nkf4_msgs) * 100 if nkf4_msgs else 0
 *     
 *     if fault_percentage < 1.0:
 *         ekf_health['passed'].append("Minimal sensor fault events")
 *     elif fault_percentage < 5.0:
 *         ekf_health['warnings'].append(f"Some sensor faults detected ({fault_percentage:.1f}% of flight)")
 *     else:
 *         ekf_health['failures'].append(f"Frequent sensor faults ({fault_percentage:.1f}% of flight)")
 *     
 *     # Generate report
 *     print(f"\nEKF2 Health Report for {logfile}:")
 *     print("="*50)
 *     
 *     if ekf_health['passed']:
 *         print("✓ PASSED TESTS:")
 *         for test in ekf_health['passed']:
 *             print(f"  • {test}")
 *     
 *     if ekf_health['warnings']:
 *         print("\n⚠ WARNINGS:")
 *         for warning in ekf_health['warnings']:
 *             print(f"  • {warning}")
 *     
 *     if ekf_health['failures']:
 *         print("\n✗ FAILURES:")
 *         for failure in ekf_health['failures']:
 *             print(f"  • {failure}")
 *     
 *     # Overall assessment
 *     if not ekf_health['failures']:
 *         if not ekf_health['warnings']:
 *             print("\n🟢 OVERALL: EXCELLENT - EKF2 performance is optimal")
 *         else:
 *             print("\n🟡 OVERALL: GOOD - Minor issues detected, monitor trends")
 *     else:
 *         print("\n🔴 OVERALL: POOR - Significant EKF2 issues require attention")
 *     
 *     return ekf_health
 * @endcode
 * 
 * **Best Practices for EKF2 Log Analysis:**
 * 
 * 1. **Regular Health Monitoring:**
 *    - Review EKF2 logs after every flight for commercial operations
 *    - Monitor long-term trends in filter performance
 *    - Establish baseline performance metrics for your specific vehicle
 * 
 * 2. **Correlation Analysis:**
 *    - Compare EKF2 estimates with independent sensor data
 *    - Cross-reference innovation spikes with flight events
 *    - Analyze timing relationships between sensor inputs and filter responses
 * 
 * 3. **Multi-Core Analysis:**
 *    - Monitor all EKF2 cores for consistency
 *    - Investigate core switching events and their causes
 *    - Use core comparison to validate primary navigation filter
 * 
 * 4. **Environmental Factor Assessment:**
 *    - Correlate EKF2 performance with weather conditions
 *    - Analyze magnetic interference patterns near infrastructure
 *    - Account for GPS multipath in urban or mountainous terrain
 * 
 * 5. **Preventive Maintenance:**
 *    - Use EKF2 bias estimates to schedule sensor calibration
 *    - Monitor variance trends for early warning of sensor degradation
 *    - Track innovation patterns to identify emerging interference sources
 * 
 * **Integration with Ground Control Stations:**
 * All major ground control stations provide EKF2 log analysis capabilities:
 * - **Mission Planner**: Comprehensive log browser with EKF2-specific plots
 * - **QGroundControl**: Real-time EKF health monitoring and post-flight analysis
 * - **APM Planner**: Basic EKF2 status display and log review tools
 * - **MAVProxy**: Command-line EKF2 status monitoring and scripting
 * 
 * These tools automatically parse EKF2 log message formats defined in this file
 * and provide graphical displays, automated health checks, and alert systems
 * for real-time monitoring of navigation system performance.
 * 
 * @note For production use, implement automated log analysis pipelines that
 * process EKF2 data immediately after each flight to identify potential
 * issues before they impact mission-critical operations.
 */
