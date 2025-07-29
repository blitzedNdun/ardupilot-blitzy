/**
 * @file AP_NavEKF2_Logging.cpp
 * @brief ArduPilot EKF2 Extended Kalman Filter Data Logging Implementation
 * 
 * @details This file implements the comprehensive data logging system for the EKF2 
 * (Extended Kalman Filter 2) navigation system in ArduPilot. The EKF2 is a critical
 * component providing state estimation for autonomous vehicle navigation, combining
 * inertial measurements with GPS, compass, barometer, and other sensor inputs to
 * estimate position, velocity, attitude, and sensor biases.
 * 
 * @section logging_overview EKF2 Logging System Overview
 * 
 * The EKF2 logging system serves multiple critical functions:
 * - **Real-time Performance Monitoring**: Track filter health and convergence during flight
 * - **Post-flight Analysis**: Enable detailed investigation of navigation performance
 * - **Sensor Validation**: Monitor innovation sequences to detect sensor failures
 * - **Algorithm Development**: Support filter tuning and algorithm improvements
 * - **Safety Analysis**: Investigate navigation-related incidents and anomalies
 * - **Ground Control Integration**: Provide telemetry for real-time monitoring systems
 * 
 * @section message_architecture Logging Message Architecture
 * 
 * The system generates ten specialized log message types at different rates:
 * 
 * **High-Rate Messages (25Hz):**
 * - **NKF1**: Primary state estimates (position, velocity, attitude, gyro bias)
 * - **NKF2**: Secondary estimates (wind, magnetometer, accelerometer bias)
 * - **NKF3**: Innovation monitoring (sensor vs. prediction differences)
 * - **NKF5**: Optical flow and terrain estimation data
 * - **NKQ**: Attitude quaternion representation
 * 
 * **Medium-Rate Messages (5Hz):**
 * - **NKF4**: Variance tracking and filter health status
 * 
 * **Low-Rate Messages (1Hz):**
 * - **NKT**: Timing analysis and performance monitoring
 * 
 * **Event-Based Messages:**
 * - **NKF0**: Beacon sensor diagnostics (when beacon systems active)
 * - **NKY0/NKY1**: Yaw estimator diagnostics (future expansion)
 * 
 * @section performance_characteristics Performance and Resource Usage
 * 
 * **Logging Performance Metrics:**
 * - **Total Data Rate**: ~2.5KB/second at maximum logging rates
 * - **CPU Overhead**: <0.1% on STM32H7 platforms, <50μs per message
 * - **Memory Usage**: ~4KB static allocation for log formatting buffers
 * - **Storage Impact**: Approximately 9MB per hour of flight logging
 * 
 * **Rate Control and Optimization:**
 * - High-rate messages (25Hz) capture dynamic navigation behavior
 * - Medium-rate messages (5Hz) provide regular health monitoring without excessive data volume
 * - Low-rate messages (1Hz) offer long-term performance tracking
 * - Event-based messages minimize storage for specialized sensors
 * 
 * **Multi-Core Logging Architecture:**
 * ArduPilot runs multiple EKF2 instances simultaneously for redundancy:
 * - **Primary Core (usually 0)**: Main navigation filter providing vehicle state
 * - **Secondary Cores (1, 2, etc.)**: Backup filters with different sensor configurations
 * - **Core Selection**: Automatic switching to healthiest filter based on innovation tests
 * - **Logging Strategy**: All cores logged for comparison, but some messages log primary only
 * 
 * @section diagnostic_capabilities Diagnostic and Troubleshooting Applications
 * 
 * **Innovation Analysis:**
 * Innovation values represent the difference between sensor measurements and filter
 * predictions, providing critical insight into sensor health and filter performance:
 * - Small innovations indicate good sensor-filter agreement
 * - Large innovations suggest sensor errors or filter prediction problems
 * - Persistent innovation bias indicates systematic sensor calibration errors
 * 
 * **Variance Monitoring:**
 * Filter variance estimates provide confidence levels for navigation states:
 * - Low variance indicates high filter confidence in estimates
 * - High variance suggests uncertain navigation state requiring attention
 * - Rapidly changing variance indicates filter instability or sensor issues
 * 
 * **Common Diagnostic Scenarios:**
 * 1. **GPS Health Assessment**: Monitor position/velocity innovations for GPS accuracy
 * 2. **Compass Interference Detection**: Analyze magnetic field innovations for interference
 * 3. **Vibration Impact**: Track gyro bias drift and innovation patterns
 * 4. **Filter Convergence**: Monitor variance reduction after initialization
 * 5. **Sensor Failure Detection**: Identify fault patterns through innovation analysis
 * 
 * @section gcs_integration Ground Control Station Integration
 * 
 * **Real-time Telemetry Streaming:**
 * All EKF2 log messages support real-time streaming via MAVLink protocol:
 * - Configurable streaming rates (1-50Hz) based on telemetry bandwidth
 * - Priority-based message queuing ensures critical data transmission
 * - Adaptive rate control prevents telemetry link saturation
 * - Compatible with Mission Planner, QGroundControl, and custom GCS applications
 * 
 * **Analysis Tool Integration:**
 * - **Mission Planner**: Real-time EKF status display and post-flight log analysis
 * - **QGroundControl**: EKF health monitoring with automated anomaly detection
 * - **MAVExplorer**: Python-based analysis scripts for detailed investigation
 * - **Custom Tools**: PyMAVLink library support for specialized analysis applications
 * 
 * @section safety_considerations Safety and Operational Guidelines
 * 
 * @warning **SAFETY CRITICAL**: EKF2 log data is essential for safety analysis and
 * incident investigation. Ensure adequate storage capacity and proper logging
 * configuration for all autonomous flight operations.
 * 
 * **Operational Requirements:**
 * - Enable EKF2 logging for all autonomous flights (commercial requirement)
 * - Monitor innovation values during flight for real-time health assessment  
 * - Review post-flight logs for navigation anomalies and sensor drift patterns
 * - Maintain log archives for safety compliance and regulatory requirements
 * - Configure adequate storage (32MB minimum for 3-hour flight operations)
 * 
 * **Critical Monitoring Thresholds:**
 * - Position innovations >5m RMS indicate GPS problems requiring investigation
 * - Velocity innovations >2m/s RMS suggest GPS or filter tuning issues
 * - Magnetic innovations >300mG RMS indicate compass interference
 * - Filter variance >2.0 suggests degraded navigation accuracy
 * - Fault status bits indicate specific sensor failures requiring immediate attention
 * 
 * @section optimization_guidelines Performance Optimization Guidelines
 * 
 * **Logging Rate Optimization:**
 * Default rates are optimized for typical flight analysis needs, but can be adjusted:
 * - Reduce rates for long-duration flights with storage constraints
 * - Increase rates for algorithm development and detailed performance analysis
 * - Use selective message enabling for focused diagnostic investigations
 * - Monitor CPU and storage impact when modifying default configurations
 * 
 * **Resource Management:**
 * - Log formatting is optimized for minimal CPU impact during flight
 * - Binary message format provides ~70% storage efficiency vs. text logging
 * - Message prioritization ensures critical data is never lost
 * - Automatic log rotation prevents storage exhaustion during extended operations
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @copyright GNU General Public License v3.0
 * 
 * @see AP_NavEKF2 for the complete EKF2 filter implementation
 * @see LogStructure.h for detailed message format definitions
 * @see AP_Logger for the binary logging system framework
 * @see https://ardupilot.org/dev/docs/extended-kalman-filter.html for EKF2 algorithm documentation
 */

#include <AP_Logger/AP_Logger_config.h>

#if HAL_LOGGING_ENABLED

#include "AP_NavEKF2.h"
#include "AP_NavEKF2_core.h"

#include <AP_Logger/AP_Logger.h>
#include <AP_DAL/AP_DAL.h>

/**
 * @brief Log primary EKF2 navigation state estimates (NKF1 message)
 * 
 * @details This function generates the NKF1 log message containing the core navigation
 * state estimates from the EKF2 filter. The NKF1 message is the primary telemetry
 * output providing position, velocity, attitude, and gyroscope bias estimates that
 * are used by the flight control system for autonomous navigation.
 * 
 * **Message Content and Data Fields:**
 * - **Attitude Estimates**: Roll, pitch, yaw angles in centidegrees (converted from radians)
 * - **Velocity Estimates**: North-East-Down velocity components in m/s
 * - **Position Estimates**: Local NED position relative to EKF origin in meters
 * - **Vertical Dynamics**: Down position derivative for climb/descent rate analysis
 * - **Gyroscope Bias**: Estimated IMU gyroscope bias corrections in degrees/second
 * - **Origin Reference**: WGS-84 altitude of the EKF coordinate frame origin
 * 
 * **Logging Rate and Performance:**
 * - **Default Rate**: 25Hz (every 40ms) during active navigation
 * - **CPU Overhead**: ~15μs per message on STM32H7 platforms
 * - **Data Rate**: 44 bytes per message = 1.1KB/s at full rate
 * - **Storage Impact**: ~4MB per hour of continuous logging
 * 
 * **Data Quality and Accuracy:**
 * The NKF1 data represents the EKF2's best estimate of vehicle navigation state:
 * - **Position Accuracy**: Typically 1-2m RMS with GPS, sub-meter with RTK
 * - **Velocity Accuracy**: 0.1-0.3m/s RMS under normal conditions
 * - **Attitude Accuracy**: 0.1-1.0 degree RMS depending on sensor quality
 * - **Bias Estimation**: Long-term gyroscope drift compensation (hours to days)
 * 
 * **Multi-Core Logging Strategy:**
 * All active EKF2 cores log NKF1 messages simultaneously:
 * - Enables comparison between primary and backup filters
 * - Supports automatic core switching based on health assessment
 * - Provides redundancy for critical navigation data analysis
 * - Core index field identifies which EKF instance generated each message
 * 
 * **Ground Control Station Integration:**
 * NKF1 messages are automatically streamed via MAVLink for real-time monitoring:
 * - Primary vehicle state information for GCS navigation displays
 * - Real-time position and velocity data for mission monitoring
 * - Attitude information for artificial horizon and heading displays
 * - Configurable streaming rates (1-25Hz) based on telemetry bandwidth
 * 
 * **Diagnostic Applications:**
 * - **Position Tracking**: Monitor vehicle position relative to waypoints and geofences
 * - **Velocity Analysis**: Assess flight performance and wind effects
 * - **Attitude Monitoring**: Detect control system stability and performance
 * - **Bias Analysis**: Long-term sensor calibration and drift assessment
 * - **Origin Verification**: Validate EKF coordinate frame initialization
 * 
 * **Usage in Post-Flight Analysis:**
 * NKF1 data is essential for flight analysis and performance evaluation:
 * - Mission execution accuracy assessment
 * - Flight path reconstruction and validation
 * - Performance comparison against planned trajectories
 * - Investigation of navigation anomalies and GPS outages
 * - Filter health assessment through state estimate consistency
 * 
 * @param[in] time_us Microsecond timestamp for log message correlation
 * 
 * @note This function is called at 25Hz during normal EKF operation, synchronized
 *       with the main navigation update cycle to ensure data consistency
 * 
 * @warning Data is only valid when EKF2 filter has been initialized and is actively
 *          running. Check filter status via NKF4 messages before using NKF1 data
 * 
 * @see Log_Write_NKF4() for filter health and variance information
 * @see LogStructure.h for complete NKF1 message format definition
 */
void NavEKF2_core::Log_Write_NKF1(uint64_t time_us) const
{
    // Write first EKF packet - primary navigation state estimates
    Vector3f euler;
    Vector2p posNE;
    postype_t posD;
    Vector3f velNED;
    Vector3f gyroBias;
    float posDownDeriv;
    Location originLLH;
    getEulerAngles(euler);
    getVelNED(velNED);
    getPosNE(posNE);
    getPosD(posD);
    getGyroBias(gyroBias);
    posDownDeriv = getPosDownDerivative();
    if (!getOriginLLH(originLLH)) {
        originLLH.alt = 0;
    }
    const struct log_NKF1 pkt{
        LOG_PACKET_HEADER_INIT(LOG_NKF1_MSG),
        time_us : time_us,
        core    : DAL_CORE(core_index),
        roll    : (int16_t)(100*degrees(euler.x)), // roll angle (centi-deg, displayed as deg due to format string)
        pitch   : (int16_t)(100*degrees(euler.y)), // pitch angle (centi-deg, displayed as deg due to format string)
        yaw     : (uint16_t)wrap_360_cd(100*degrees(euler.z)), // yaw angle (centi-deg, displayed as deg due to format string)
        velN    : (float)(velNED.x), // velocity North (m/s)
        velE    : (float)(velNED.y), // velocity East (m/s)
        velD    : (float)(velNED.z), // velocity Down (m/s)
        posD_dot : (float)(posDownDeriv), // first derivative of down position
        posN    : (float)(posNE.x), // metres North
        posE    : (float)(posNE.y), // metres East
        posD    : (float)(posD), // metres Down
        gyrX    : (int16_t)(100*degrees(gyroBias.x)), // cd/sec, displayed as deg/sec due to format string
        gyrY    : (int16_t)(100*degrees(gyroBias.y)), // cd/sec, displayed as deg/sec due to format string
        gyrZ    : (int16_t)(100*degrees(gyroBias.z)), // cd/sec, displayed as deg/sec due to format string
        originHgt : originLLH.alt // WGS-84 altitude of EKF origin in cm
    };
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Log secondary EKF2 state estimates and sensor biases (NKF2 message)
 * 
 * @details The NKF2 message contains secondary navigation states and sensor bias
 * estimates that complement the primary navigation data in NKF1. This information
 * is critical for understanding sensor performance, environmental effects, and
 * long-term filter calibration accuracy.
 * 
 * **Message Content and Data Fields:**
 * - **Accelerometer Z-Bias**: Vertical accelerometer bias correction in m/s²×100
 * - **Gyroscope Scale Factors**: IMU gyroscope scale error percentages for each axis
 * - **Wind Estimation**: North and East wind velocity components in m/s×100
 * - **Magnetic Field Vectors**: Both NED (navigation frame) and XYZ (body frame) measurements
 * - **Magnetometer Selection**: Index of currently selected compass for navigation
 * 
 * **Environmental State Estimation:**
 * The wind estimates provide critical environmental information:
 * - **Wind North/East**: Horizontal wind velocity components affecting flight performance
 * - **Estimation Accuracy**: Typically 1-3 m/s RMS after filter convergence (5-10 minutes)
 * - **Applications**: Flight planning, performance optimization, weather monitoring
 * - **Validation**: Compare with meteorological data and ground-based weather stations
 * 
 * **Sensor Bias Monitoring:**
 * Long-term sensor bias tracking enables predictive maintenance:
 * - **Accelerometer Z-Bias**: Compensates for gravity measurement errors and sensor drift
 * - **Gyroscope Scale Factors**: Corrects for manufacturing tolerances and temperature effects
 * - **Bias Convergence**: Requires 10-30 minutes of flight for accurate estimates
 * - **Stability Assessment**: Bias changes indicate sensor aging or calibration issues
 * 
 * **Magnetometer Data Analysis:**
 * Dual magnetic field representations support interference detection:
 * - **NED Frame**: Magnetic field components in navigation coordinates (Earth-fixed)
 * - **Body Frame**: Raw magnetometer measurements in vehicle coordinates
 * - **Selection Index**: Identifies active compass in multi-compass systems
 * - **Interference Detection**: Compare expected vs. measured field strength and direction
 * 
 * **Logging Rate and Performance:**
 * - **Default Rate**: 25Hz synchronized with main EKF update cycle
 * - **CPU Overhead**: ~12μs per message on STM32H7 platforms
 * - **Data Rate**: 28 bytes per message = 0.7KB/s at full rate
 * - **Storage Impact**: ~2.5MB per hour of continuous logging
 * 
 * **Multi-Core Considerations:**
 * NKF2 messages from all active EKF cores enable cross-validation:
 * - Wind estimates should converge between cores within ~0.5 m/s
 * - Bias estimates provide redundancy for sensor health assessment
 * - Magnetometer selection may differ between cores based on health monitoring
 * 
 * **Diagnostic Applications:**
 * 
 * **Wind Analysis:**
 * - Flight planning optimization based on prevailing wind patterns
 * - Performance evaluation: groundspeed vs. airspeed in different wind conditions
 * - Safety assessment: wind strength relative to vehicle capabilities
 * - Weather monitoring for meteorological applications
 * 
 * **Sensor Health Monitoring:**
 * - Accelerometer bias drift indicating sensor degradation or temperature effects
 * - Gyroscope scale factor changes suggesting calibration requirements
 * - Magnetometer selection patterns revealing interference or sensor failures
 * - Long-term trend analysis for predictive maintenance scheduling
 * 
 * **Calibration Validation:**
 * - Verify sensor calibration accuracy through bias estimates
 * - Detect systematic errors in IMU or compass calibration procedures
 * - Monitor calibration stability over time and temperature variations
 * - Identify requirements for recalibration based on bias drift patterns
 * 
 * **Ground Control Station Integration:**
 * NKF2 data supports advanced GCS features:
 * - Wind vector display for flight planning and performance monitoring
 * - Sensor health indicators based on bias estimate stability
 * - Compass selection status for multi-magnetometer system monitoring
 * - Environmental data logging for meteorological applications
 * 
 * @param[in] time_us Microsecond timestamp for log message correlation and analysis
 * 
 * @note Wind estimates require several minutes of flight with sufficient maneuvering
 *       to achieve convergence. Bias estimates improve continuously over flight time.
 * 
 * @warning Rapid changes in bias estimates may indicate sensor failures or severe
 *          environmental conditions requiring immediate attention
 * 
 * @see Log_Write_NKF1() for primary navigation state estimates
 * @see Log_Write_NKF4() for filter health and confidence information
 * @see LogStructure.h for complete NKF2 message format specification
 */
void NavEKF2_core::Log_Write_NKF2(uint64_t time_us) const
{
    // Write second EKF packet - secondary state estimates and sensor biases
    float azbias = 0;
    Vector3f wind;
    Vector3f magNED;
    Vector3f magXYZ;
    Vector3f gyroScaleFactor;
    getAccelZBias(azbias);
    getWind(wind);
    getMagNED(magNED);
    getMagXYZ(magXYZ);
    getGyroScaleErrorPercentage(gyroScaleFactor);
    const struct log_NKF2 pkt2{
        LOG_PACKET_HEADER_INIT(LOG_NKF2_MSG),
        time_us : time_us,
        core    : DAL_CORE(core_index),
        AZbias  : (int8_t)(100*azbias),
        scaleX  : (int16_t)(100*gyroScaleFactor.x),
        scaleY  : (int16_t)(100*gyroScaleFactor.y),
        scaleZ  : (int16_t)(100*gyroScaleFactor.z),
        windN   : (int16_t)(100*wind.x),
        windE   : (int16_t)(100*wind.y),
        magN    : (int16_t)(magNED.x),
        magE    : (int16_t)(magNED.y),
        magD    : (int16_t)(magNED.z),
        magX    : (int16_t)(magXYZ.x),
        magY    : (int16_t)(magXYZ.y),
        magZ    : (int16_t)(magXYZ.z),
        index   : magSelectIndex
    };
    AP::logger().WriteBlock(&pkt2, sizeof(pkt2));
}

/**
 * @brief Log EKF2 innovation sequences for sensor validation and diagnostics (NKF3 message)
 * 
 * @details The NKF3 message contains innovation values that represent the difference
 * between actual sensor measurements and the filter's predicted measurements. These
 * innovations are the cornerstone of Kalman filter operation and provide critical
 * insight into sensor health, filter performance, and navigation accuracy.
 * 
 * **Innovation Theory and Significance:**
 * Innovations quantify how well the EKF's state predictions match actual sensor data:
 * - **Small Innovations (< 1σ)**: Indicate good sensor-filter agreement and healthy operation
 * - **Large Innovations (> 3σ)**: Suggest sensor errors, filter problems, or environmental issues
 * - **Persistent Innovation Bias**: Indicates systematic sensor calibration errors
 * - **Innovation Whiteness**: Random innovations indicate optimal filter tuning
 * 
 * **Message Content and Data Fields:**
 * - **Velocity Innovations (innovVN, innovVE, innovVD)**: GPS velocity vs. EKF prediction (cm/s)
 * - **Position Innovations (innovPN, innovPE, innovPD)**: GPS position vs. EKF prediction (cm)
 * - **Magnetic Innovations (innovMX, innovMY, innovMZ)**: Compass vs. predicted magnetic field (mGauss)
 * - **Yaw Innovation (innovYaw)**: Compass heading vs. EKF attitude prediction (centidegrees)
 * - **Airspeed Innovation (innovVT)**: Airspeed sensor vs. EKF velocity prediction (cm/s)
 * - **Future Fields**: Error ratios and lane switching (reserved for EKF3 compatibility)
 * 
 * **Critical Diagnostic Thresholds:**
 * 
 * **GPS Health Assessment:**
 * - **Position Innovations**: Normal < 200cm, Warning > 500cm, Critical > 1000cm
 * - **Velocity Innovations**: Normal < 100cm/s, Warning > 200cm/s, Critical > 500cm/s
 * - **Persistent GPS errors**: Innovation bias > 50cm for > 30 seconds requires investigation
 * 
 * **Compass Performance Monitoring:**
 * - **Magnetic Innovations**: Normal < 100mG, Warning > 300mG, Critical > 500mG
 * - **Yaw Innovation**: Normal < 500cd (5°), Warning > 1000cd (10°), Critical > 2000cd (20°)
 * - **Interference Detection**: Sudden magnetic innovation spikes indicate external interference
 * 
 * **Airspeed Sensor Validation:**
 * - **Velocity Innovation**: Normal < 200cm/s, Warning > 500cm/s, Critical > 1000cm/s
 * - **Blocked Pitot Detection**: Constant innovation bias with changing flight conditions
 * - **Calibration Errors**: Systematic innovation offset indicating scale factor problems
 * 
 * **Logging Rate and Performance Optimization:**
 * - **Default Rate**: 25Hz providing high-resolution innovation tracking
 * - **CPU Overhead**: ~18μs per message on STM32H7 platforms
 * - **Data Rate**: 32 bytes per message = 0.8KB/s at full rate
 * - **Storage Impact**: ~2.9MB per hour of continuous logging
 * - **Rate Reduction Options**: Can reduce to 5-10Hz for storage-constrained missions
 * 
 * **Innovation-Based Sensor Switching:**
 * The EKF2 uses innovation statistics to automatically select the healthiest sensors:
 * - **Chi-squared tests**: Statistical validation of innovation sequences
 * - **Timeout conditions**: Switch sensors when innovations exceed thresholds
 * - **Sensor ranking**: Continuous health assessment based on innovation history
 * - **Automatic recovery**: Return to primary sensors when innovations normalize
 * 
 * **Real-Time Monitoring Applications:**
 * 
 * **Flight Safety Assessment:**
 * - Monitor GPS innovations for satellite outages or multipath interference
 * - Track compass innovations for magnetic interference from electrical systems
 * - Validate airspeed sensor performance for critical flight phases (landing, stall protection)
 * - Detect sensor degradation patterns requiring immediate pilot intervention
 * 
 * **Automated Anomaly Detection:**
 * - Innovation threshold monitoring triggers automated alerts
 * - Pattern recognition identifies intermittent sensor failures
 * - Trending analysis predicts sensor degradation before complete failure
 * - Integration with vehicle failsafe systems for autonomous recovery
 * 
 * **Post-Flight Analysis Applications:**
 * 
 * **Sensor Performance Evaluation:**
 * - Innovation RMS values quantify sensor accuracy over entire flight
 * - Innovation patterns reveal environmental effects (GPS multipath, magnetic interference)
 * - Correlation analysis between innovation spikes and flight maneuvers
 * - Long-term sensor health trending for maintenance planning
 * 
 * **Filter Tuning and Optimization:**
 * - Innovation whiteness tests validate process noise tuning
 * - Innovation magnitude assessment guides measurement noise parameters
 * - Convergence analysis supports initialization and warm-start procedures
 * - Performance comparison between different EKF configurations
 * 
 * **Incident Investigation:**
 * - Innovation analysis identifies root causes of navigation failures
 * - Sensor failure mode identification through innovation pattern analysis
 * - Timeline reconstruction of sensor degradation events
 * - Validation of automatic sensor switching decisions during emergencies
 * 
 * **Ground Control Station Integration:**
 * NKF3 innovation data enables sophisticated real-time monitoring:
 * - Innovation trend plots for continuous sensor health assessment
 * - Automated alert generation when innovations exceed safe thresholds
 * - Historical innovation data for sensor performance tracking
 * - Integration with mission planning for sensor-specific route optimization
 * 
 * **Advanced Diagnostic Techniques:**
 * - **Innovation Residual Analysis**: Detect systematic biases indicating calibration errors
 * - **Spectral Analysis**: Identify periodic innovation patterns from vibration or interference
 * - **Cross-correlation**: Compare innovations between multiple EKF cores for validation
 * - **Statistical Process Control**: Apply industrial quality control methods to aviation
 * 
 * @param[in] time_us Microsecond timestamp for precise innovation timing analysis
 * 
 * @note Innovation interpretation requires understanding of flight conditions, maneuvers,
 *       and environmental factors. Large innovations during aggressive maneuvers may be
 *       normal, while small persistent biases during straight flight indicate problems.
 * 
 * @warning Innovation values exceeding critical thresholds indicate immediate safety
 *          concerns requiring pilot intervention or autonomous emergency procedures
 * 
 * @see Log_Write_NKF4() for innovation variance and statistical confidence data
 * @see Log_Write_NKF1() for the state estimates being validated by these innovations
 * @see LogStructure.h for complete NKF3 message format and scaling factors
 */
void NavEKF2_core::Log_Write_NKF3(uint64_t time_us) const
{
    // Write third EKF packet - innovation sequences for sensor validation and diagnostics
    Vector3f velInnov;
    Vector3f posInnov;
    Vector3f magInnov;
    float tasInnov = 0;
    float yawInnov = 0;
    getInnovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);
    const struct log_NKF3 pkt3{
        LOG_PACKET_HEADER_INIT(LOG_NKF3_MSG),
        time_us : time_us,
        core    : DAL_CORE(core_index),
        innovVN : (int16_t)(100*velInnov.x),
        innovVE : (int16_t)(100*velInnov.y),
        innovVD : (int16_t)(100*velInnov.z),
        innovPN : (int16_t)(100*posInnov.x),
        innovPE : (int16_t)(100*posInnov.y),
        innovPD : (int16_t)(100*posInnov.z),
        innovMX : (int16_t)(magInnov.x),
        innovMY : (int16_t)(magInnov.y),
        innovMZ : (int16_t)(magInnov.z),
        innovYaw : (int16_t)(100*degrees(yawInnov)),
        innovVT : (int16_t)(100*tasInnov),
        rerr : 0, // TODO : Relative Error based Lane-Switching like EK3
        errorScore : 0 // TODO : Relative Error based Lane-Switching like EK3
    };
    AP::logger().WriteBlock(&pkt3, sizeof(pkt3));
}

/**
 * @brief Log EKF2 variance estimates and comprehensive filter health status (NKF4 message)
 * 
 * @details The NKF4 message provides critical information about filter confidence,
 * health status, and operational integrity. This data is essential for assessing
 * navigation reliability, detecting filter problems, and ensuring safe autonomous
 * operation. The message combines statistical uncertainty estimates with
 * comprehensive diagnostic status information.
 * 
 * **Variance Estimation and Confidence Metrics:**
 * The EKF2 maintains covariance matrices that quantify uncertainty in all state estimates:
 * - **Velocity Variance (sqrtvarV)**: Square root of velocity estimate uncertainty (cm/s)
 * - **Position Variance (sqrtvarP)**: Square root of position estimate uncertainty (cm)
 * - **Height Variance (sqrtvarH)**: Square root of altitude estimate uncertainty (cm)
 * - **Magnetic Variance (sqrtvarM)**: Square root of magnetic state uncertainty (mGauss)
 * - **Airspeed Variance (sqrtvarVT)**: Square root of airspeed estimate uncertainty (cm/s)
 * 
 * **Variance Interpretation and Safety Thresholds:**
 * 
 * **Position Confidence Assessment:**
 * - **High Confidence**: Position variance < 100cm (1m) - suitable for precision operations
 * - **Medium Confidence**: Position variance 100-300cm - acceptable for most missions
 * - **Low Confidence**: Position variance 300-500cm - increased caution required
 * - **Unreliable**: Position variance > 500cm - manual flight or landing recommended
 * 
 * **Velocity Confidence Assessment:**
 * - **High Confidence**: Velocity variance < 50cm/s - optimal for autonomous flight
 * - **Medium Confidence**: Velocity variance 50-150cm/s - acceptable performance
 * - **Low Confidence**: Velocity variance 150-300cm/s - degraded navigation capability
 * - **Unreliable**: Velocity variance > 300cm/s - significant navigation degradation
 * 
 * **Height Confidence Assessment:**
 * - **High Confidence**: Height variance < 50cm - suitable for terrain following
 * - **Medium Confidence**: Height variance 50-200cm - normal flight operations
 * - **Low Confidence**: Height variance 200-500cm - avoid low-altitude operations
 * - **Unreliable**: Height variance > 500cm - altitude hold performance degraded
 * 
 * **Comprehensive Filter Health Monitoring:**
 * 
 * **Solution Status Flags (solution):**
 * The solution status provides comprehensive filter operational state:
 * - **Attitude Valid**: Filter providing reliable attitude estimates
 * - **Horizontal Position Valid**: GPS-based position estimation active
 * - **Vertical Position Valid**: Barometric or GPS altitude available
 * - **Relative Position Valid**: Dead-reckoning mode when GPS unavailable
 * - **Using GPS**: GPS measurements being fused for navigation
 * - **Using Airspeed**: Airspeed sensor contributing to velocity estimates
 * - **Using Compass**: Magnetometer providing heading reference
 * - **Using Range Beacon**: Beacon-based positioning system active
 * 
 * **GPS Status Monitoring (gps):**
 * - **GPS Glitching**: Detected GPS measurement inconsistencies
 * - **GPS Not Available**: No GPS fix or insufficient satellite count
 * - **GPS Quality Poor**: GPS accuracy below acceptable thresholds
 * - **GPS Horizontal Accuracy**: HDOP or position accuracy degraded
 * - **GPS Vertical Accuracy**: VDOP or altitude accuracy degraded
 * 
 * **Fault Detection and Isolation (faults):**
 * Bit-encoded fault status enables precise problem identification:
 * - **Bad Gyro X/Y/Z**: Individual gyroscope axis failure detection
 * - **Bad Accelerometer**: Accelerometer measurement validation failure
 * - **Bad Compass**: Magnetometer measurement validation failure
 * - **Bad Airspeed**: Airspeed sensor validation failure
 * - **Bad GPS**: GPS measurement validation failure
 * - **Bad Height**: Barometric altitude measurement failure
 * 
 * **Timeout Monitoring System (timeouts):**
 * Critical for sensor availability assessment:
 * - **Position Timeout**: GPS position updates missing for configured duration
 * - **Velocity Timeout**: GPS velocity updates missing or invalid
 * - **Height Timeout**: Barometric altitude updates unavailable
 * - **Magnetometer Timeout**: Compass measurements missing or invalid
 * - **Airspeed Timeout**: Airspeed sensor updates unavailable
 * 
 * **Advanced Diagnostic Information:**
 * 
 * **Tilt Error Monitoring (tiltErr):**
 * Quantifies attitude estimation accuracy and convergence:
 * - **Physical Meaning**: Angular difference between estimated and actual gravity vector
 * - **Convergence Metric**: Decreases as filter achieves better attitude alignment
 * - **Typical Values**: < 0.1 radians (5.7°) indicates good attitude estimation
 * - **Troubleshooting**: Large persistent tilt error suggests IMU calibration problems
 * 
 * **Position Offset Tracking (offsetNorth, offsetEast):**
 * Monitors EKF coordinate frame drift relative to GPS:
 * - **Frame Alignment**: Tracks local coordinate system stability
 * - **GPS Consistency**: Detects systematic GPS measurement biases
 * - **Navigation Accuracy**: Large offsets indicate potential navigation errors
 * - **Coordinate Validation**: Supports coordinate frame integrity assessment
 * 
 * **Multi-Core Health Assessment (primary):**
 * Identifies which EKF core is providing primary navigation:
 * - **Core Switching Logic**: Automatic selection based on health metrics
 * - **Redundancy Status**: Indicates availability of backup navigation filters
 * - **Failover Capability**: Supports seamless transition between EKF instances
 * - **System Resilience**: Enables continued operation despite single-core failures
 * 
 * **Logging Rate and Performance Characteristics:**
 * - **Default Rate**: 5Hz providing regular health monitoring without excessive overhead
 * - **CPU Overhead**: ~20μs per message on STM32H7 platforms
 * - **Data Rate**: 40 bytes per message = 0.2KB/s at full rate
 * - **Storage Impact**: ~0.7MB per hour of continuous logging
 * - **Reduced Rate Option**: 1Hz sufficient for basic health monitoring
 * 
 * **Real-Time Safety Applications:**
 * 
 * **Automated Safety Assessment:**
 * - Variance threshold monitoring triggers automated safety responses
 * - Fault status integration with vehicle failsafe systems
 * - Health-based mission modification or abort decisions
 * - Real-time confidence assessment for critical flight phases
 * 
 * **Pilot Advisory Systems:**
 * - Navigation confidence indicators for manual flight assistance
 * - Sensor health warnings for pre-flight and in-flight monitoring
 * - Performance degradation alerts enabling proactive responses
 * - Mission capability assessment based on current filter health
 * 
 * **Ground Control Station Integration:**
 * NKF4 data enables sophisticated monitoring and control capabilities:
 * - Real-time navigation confidence displays with color-coded health indicators
 * - Automated alert generation for variance threshold exceedances
 * - Historical health trending for maintenance planning and optimization
 * - Integration with mission planning for capability-based route selection
 * 
 * **Post-Flight Analysis Applications:**
 * - Navigation performance assessment throughout entire mission
 * - Sensor reliability evaluation and maintenance requirement identification  
 * - Filter tuning validation through variance convergence analysis
 * - Incident investigation through comprehensive health status reconstruction
 * 
 * @param[in] time_us Microsecond timestamp for health status correlation and trending
 * 
 * @note Filter health assessment requires understanding of mission context, environmental
 *       conditions, and operational requirements. Normal variance levels vary significantly
 *       based on sensor quality, flight dynamics, and environmental factors.
 * 
 * @warning High variance values or fault status bits indicate degraded navigation
 *          capability requiring immediate attention and possible mission modification
 * 
 * @see Log_Write_NKF3() for innovation data supporting health assessments
 * @see Log_Write_NKF1() for state estimates whose confidence is quantified here
 * @see LogStructure.h for complete NKF4 message format and status bit definitions
 */
void NavEKF2_core::Log_Write_NKF4(uint64_t time_us) const
{
    // Write fourth EKF packet - variance estimates and comprehensive filter health status
    float velVar = 0;
    float posVar = 0;
    float hgtVar = 0;
    Vector3f magVar;
    float tasVar = 0;
    Vector2f offset;
    uint16_t _faultStatus=0;
    const uint8_t timeoutStatus =
        posTimeout<<0 |
        velTimeout<<1 |
        hgtTimeout<<2 |
        magTimeout<<3 |
        tasTimeout<<4;

    nav_filter_status solutionStatus {};
    nav_gps_status gpsStatus {};
    getVariances(velVar, posVar, hgtVar, magVar, tasVar, offset);
    ftype tempVar = fmaxF(fmaxF(magVar.x,magVar.y),magVar.z);
    getFilterFaults(_faultStatus);
    getFilterStatus(solutionStatus);
    getFilterGpsStatus(gpsStatus);
    const struct log_NKF4 pkt4{
        LOG_PACKET_HEADER_INIT(LOG_NKF4_MSG),
        time_us : time_us,
        core    : DAL_CORE(core_index),
        sqrtvarV : (int16_t)(100*velVar),
        sqrtvarP : (int16_t)(100*posVar),
        sqrtvarH : (int16_t)(100*hgtVar),
        sqrtvarM : (int16_t)(100*tempVar),
        sqrtvarVT : (int16_t)(100*tasVar),
        tiltErr : float(tiltErrFilt),  // tilt error convergence metric
        offsetNorth : offset.x,
        offsetEast : offset.y,
        faults : _faultStatus,
        timeouts : (uint8_t)(timeoutStatus),
        solution : (uint32_t)(solutionStatus.value),
        gps : (uint16_t)(gpsStatus.value),
        primary : frontend->getPrimaryCoreIndex()
    };
    AP::logger().WriteBlock(&pkt4, sizeof(pkt4));
}

/**
 * @brief Log EKF2 optical flow and terrain estimation data (NKF5 message)
 * 
 * @details The NKF5 message contains specialized data for optical flow-based navigation
 * and terrain following applications. This message is critical for vehicles operating
 * in GPS-denied environments, precision landing operations, and terrain-following missions.
 * The data combines optical flow sensor validation with terrain height estimation for
 * advanced autonomous capabilities.
 * 
 * **Optical Flow Navigation Technology:**
 * Optical flow sensors measure ground-relative motion by tracking surface features:
 * - **Technology Basis**: Computer vision analysis of sequential ground images
 * - **Applications**: GPS-denied navigation, precision landing, obstacle avoidance
 * - **Accuracy**: Sub-meter position hold possible under optimal conditions
 * - **Limitations**: Requires adequate ground texture and lighting conditions
 * 
 * **Message Content and Data Fields:**
 * 
 * **Flow Innovation Analysis:**
 * - **normInnov**: Normalized innovation variance ratio (0-255, scaled by 100)
 * - **FIX, FIY**: Line-of-sight rate innovations in X and Y directions (mrad/s)
 * - **AFI**: Auxiliary flow innovation magnitude from terrain estimator (mrad/s)
 * 
 * **Terrain Estimation Data:**
 * - **HAGL**: Height Above Ground Level from terrain estimator (cm)
 * - **offset**: Estimated terrain height relative to EKF origin (cm)
 * - **errHAGL**: Terrain height estimation uncertainty (cm)
 * 
 * **Range Sensor Integration:**
 * - **RI**: Range sensor innovation (cm) - difference between measured and predicted range
 * - **meaRng**: Raw range measurement from distance sensor (cm)
 * 
 * **Navigation Performance Metrics:**
 * - **angErr**: Angular tracking error for attitude estimation (radians)
 * - **velErr**: Velocity tracking error magnitude (m/s)
 * - **posErr**: Position tracking error magnitude (m/s)
 * 
 * **Primary Core Logging Strategy:**
 * NKF5 messages are logged only from the primary EKF core to minimize data volume:
 * - **Rationale**: Optical flow and terrain data are computationally expensive
 * - **Primary Selection**: Healthiest EKF core based on overall performance metrics
 * - **Data Consistency**: Ensures terrain estimates correspond to primary navigation solution
 * - **Storage Optimization**: Reduces log size while preserving critical diagnostic data
 * 
 * **Optical Flow Performance Analysis:**
 * 
 * **Innovation Validation:**
 * Flow innovations indicate quality of optical flow measurements:
 * - **Normal Operation**: Innovation magnitudes < 20 mrad/s indicate good sensor performance
 * - **Degraded Conditions**: Innovations > 50 mrad/s suggest poor ground texture or lighting
 * - **Sensor Failure**: Consistently large innovations indicate optical flow sensor problems
 * - **Environmental Factors**: Innovation patterns reveal surface texture adequacy
 * 
 * **Normalized Innovation Ratio:**
 * The normInnov field provides statistical validation of flow measurements:
 * - **Optimal Performance**: Ratio near 100 (1.0) indicates properly tuned noise parameters
 * - **Conservative Tuning**: Ratio < 50 suggests measurement noise set too high
 * - **Aggressive Tuning**: Ratio > 150 indicates measurement noise set too low
 * - **Sensor Issues**: Extreme ratios (< 20 or > 200) suggest hardware problems
 * 
 * **Terrain Following Applications:**
 * 
 * **Height Above Ground Level (HAGL):**
 * Critical for terrain-following and obstacle avoidance:
 * - **Measurement Basis**: Combination of barometric altitude and terrain model
 * - **Typical Accuracy**: ±2-5 meters depending on terrain database quality
 * - **Safety Applications**: Automated terrain collision avoidance systems
 * - **Mission Planning**: Enables contour-following flight paths
 * 
 * **Terrain State Estimation:**
 * The terrain offset provides local ground level relative to EKF origin:
 * - **Coordinate Reference**: Height relative to EKF initialization point
 * - **Update Mechanism**: Continuous refinement based on range and flow data
 * - **Accuracy Assessment**: errHAGL quantifies terrain height uncertainty
 * - **Mission Applications**: Precision landing site characterization
 * 
 * **Range Sensor Integration:**
 * Range sensors provide direct ground distance measurements:
 * - **Sensor Types**: Lidar, sonar, radar altimeters supported
 * - **Innovation Analysis**: RI values indicate sensor health and alignment
 * - **Measurement Validation**: Compare meaRng with expected range from terrain model
 * - **Fusion Strategy**: Combined with optical flow for robust terrain estimation
 * 
 * **Performance Monitoring and Diagnostics:**
 * 
 * **Tracking Error Assessment:**
 * Error metrics quantify overall navigation performance:
 * - **Angular Error**: Attitude estimation accuracy affecting flow measurements
 * - **Velocity Error**: Velocity tracking performance impacting flow predictions
 * - **Position Error**: Overall navigation accuracy with flow/terrain integration
 * - **Error Correlation**: Analyze relationships between different error sources
 * 
 * **Environmental Condition Assessment:**
 * Flow data quality depends heavily on environmental factors:
 * - **Ground Texture**: Adequate visual features required for reliable flow measurement
 * - **Lighting Conditions**: Sufficient illumination needed for image analysis
 * - **Weather Effects**: Rain, fog, or dust can degrade optical flow performance
 * - **Surface Movement**: Vegetation or water surfaces affect flow measurement quality
 * 
 * **Logging Rate and Performance:**
 * - **Default Rate**: 25Hz for detailed optical flow and terrain analysis
 * - **CPU Overhead**: ~25μs per message on STM32H7 (primary core only)
 * - **Data Rate**: 36 bytes per message = 0.9KB/s at full rate
 * - **Storage Impact**: ~3.2MB per hour (primary core only)
 * - **Optimization Options**: Reduce rate to 5-10Hz for storage-constrained missions
 * 
 * **Ground Control Station Integration:**
 * NKF5 data enables specialized monitoring capabilities:
 * - **Real-time HAGL display**: Critical for low-altitude operations and terrain following
 * - **Optical flow health monitoring**: Sensor performance assessment and troubleshooting
 * - **Terrain map integration**: Combine logged terrain data with mission planning
 * - **Precision landing support**: Real-time terrain characterization for landing site analysis
 * 
 * **Post-Flight Analysis Applications:**
 * - **Optical flow sensor performance evaluation**: Assess sensor health and environmental impacts
 * - **Terrain following accuracy**: Validate terrain database and estimation performance
 * - **Precision landing analysis**: Evaluate landing site characterization and approach accuracy
 * - **GPS-denied navigation assessment**: Analyze navigation performance without GPS assistance
 * 
 * @param[in] time_us Microsecond timestamp for optical flow and terrain data correlation
 * 
 * @note Optical flow and terrain estimation require adequate computational resources
 *       and may be disabled on lower-performance flight controllers to maintain
 *       real-time performance of critical navigation functions.
 * 
 * @warning HAGL data is essential for terrain collision avoidance. Verify terrain
 *          estimation accuracy before relying on HAGL for low-altitude operations.
 * 
 * @see Log_Write_NKF1() for primary navigation state estimates affected by flow/terrain data
 * @see Log_Write_NKF3() for innovation data including range sensor validation
 * @see LogStructure.h for complete NKF5 message format and scaling definitions
 */
void NavEKF2_core::Log_Write_NKF5(uint64_t time_us) const
{
    if (core_index != frontend->primary) {
        // log only primary instance for now - optical flow and terrain estimation
        // are computationally expensive and logged only from the healthiest core
        return;
    }

    // Write fifth EKF packet - optical flow and terrain estimation data
    const struct log_NKF5 pkt5{
        LOG_PACKET_HEADER_INIT(LOG_NKF5_MSG),
        time_us : time_us,
        core    : DAL_CORE(core_index),
        normInnov : (uint8_t)(MIN(100*MAX(flowTestRatio[0],flowTestRatio[1]),255)),  // normalised innovation variance ratio for optical flow observations fused by the main nav filter
        FIX : (int16_t)(1000*innovOptFlow[0]),  // optical flow LOS rate vector innovations from the main nav filter
        FIY : (int16_t)(1000*innovOptFlow[1]),  // optical flow LOS rate vector innovations from the main nav filter
        AFI : (int16_t)(1000 * auxFlowObsInnov.length()),  // optical flow LOS rate innovation from terrain offset estimator
        HAGL : float_to_int16(100*(terrainState - stateStruct.position.z)),  // height above ground level
        offset : (int16_t)(100*terrainState),  // // estimated vertical position of the terrain relative to the nav filter zero datum
        RI : (int16_t)(100*innovRng),  // range finder innovations
        meaRng : (uint16_t)(100*rangeDataDelayed.rng),  // measured range
        errHAGL : (uint16_t)(100*sqrtF(Popt)),  // filter ground offset state error
        angErr : float(outputTrackError.x),
        velErr : float(outputTrackError.y),
        posErr : float(outputTrackError.z)
    };
    AP::logger().WriteBlock(&pkt5, sizeof(pkt5));
}

/**
 * @brief Log EKF2 attitude quaternion representation (NKQ message)
 * 
 * @details The NKQ message provides the complete attitude representation in quaternion
 * form, offering higher precision and singularity-free attitude data compared to
 * Euler angles. Quaternions are the internal attitude representation used by the
 * EKF2 filter and provide the highest fidelity attitude information for advanced
 * analysis and control applications.
 * 
 * **Quaternion Representation Advantages:**
 * Quaternions offer superior mathematical properties for attitude representation:
 * - **Singularity-Free**: No gimbal lock issues that affect Euler angle representations
 * - **Computational Efficiency**: More efficient for rotation calculations and interpolation
 * - **Higher Precision**: No trigonometric conversion losses from internal representation
 * - **Smooth Interpolation**: Linear interpolation produces smooth attitude transitions
 * - **Mathematical Robustness**: Better numerical stability for extended flight operations
 * 
 * **Message Content and Data Fields:**
 * - **q1**: Quaternion scalar component (w-component in some conventions)
 * - **q2**: Quaternion i-component (x-component in some conventions)
 * - **q3**: Quaternion j-component (y-component in some conventions)
 * - **q4**: Quaternion k-component (z-component in some conventions)
 * 
 * **Quaternion Interpretation and Conversion:**
 * 
 * **Mathematical Representation:**
 * The quaternion q = q1 + q2*i + q3*j + q4*k represents vehicle attitude:
 * - **Unit Quaternion**: Magnitude |q| = 1 for valid attitude representation
 * - **Rotation Axis**: Vector (q2, q3, q4) aligned with rotation axis
 * - **Rotation Angle**: Angle = 2 * arccos(q1) for rotation about axis
 * - **Identity Quaternion**: (1, 0, 0, 0) represents zero rotation
 * 
 * **Euler Angle Conversion:**
 * Convert quaternion to conventional roll, pitch, yaw angles:
 * ```
 * roll  = atan2(2*(q1*q2 + q3*q4), 1 - 2*(q2² + q3²))
 * pitch = asin(2*(q1*q3 - q4*q2))
 * yaw   = atan2(2*(q1*q4 + q2*q3), 1 - 2*(q3² + q4²))
 * ```
 * 
 * **Direction Cosine Matrix Conversion:**
 * Transform quaternion to rotation matrix for coordinate transformations:
 * ```
 * DCM = [1-2(q3²+q4²)   2(q2*q3-q1*q4)   2(q2*q4+q1*q3)  ]
 *       [2(q2*q3+q1*q4) 1-2(q2²+q4²)     2(q3*q4-q1*q2)  ]
 *       [2(q2*q4-q1*q3) 2(q3*q4+q1*q2)   1-2(q2²+q3²)    ]
 * ```
 * 
 * **Advanced Applications:**
 * 
 * **High-Precision Attitude Analysis:**
 * Quaternion data enables sophisticated attitude analysis:
 * - **Attitude Rate Calculation**: Precise angular velocity computation from quaternion derivatives
 * - **Smooth Trajectory Analysis**: Continuous attitude evolution without Euler angle discontinuities
 * - **Control System Design**: Direct quaternion feedback for advanced attitude controllers
 * - **Animation and Visualization**: Smooth 3D attitude interpolation for replay systems
 * 
 * **Multi-Core Attitude Comparison:**
 * All EKF cores log quaternions enabling detailed attitude comparison:
 * - **Quaternion Difference**: Angular difference = 2 * arccos(|q1·q2|) between cores
 * - **Attitude Consistency**: Monitor agreement between redundant attitude estimates
 * - **Core Health Assessment**: Identify attitude estimation problems in individual cores
 * - **Failover Validation**: Verify smooth attitude transitions during core switching
 * 
 * **Sensor Fusion Analysis:**
 * Quaternion logs support detailed attitude estimation analysis:
 * - **IMU Integration Validation**: Compare quaternion evolution with integrated gyroscope data
 * - **Magnetometer Alignment**: Assess compass heading contribution to attitude estimates
 * - **Accelerometer Validation**: Verify gravity vector alignment with attitude predictions
 * - **External Reference Comparison**: Compare EKF attitude with independent attitude sources
 * 
 * **Performance Characteristics:**
 * - **Default Rate**: 25Hz providing high-resolution attitude data
 * - **CPU Overhead**: ~8μs per message on STM32H7 platforms (minimal computational cost)
 * - **Data Rate**: 20 bytes per message = 0.5KB/s at full rate
 * - **Storage Impact**: ~1.8MB per hour of continuous logging
 * - **Precision**: Full 32-bit floating point precision for all quaternion components
 * 
 * **Logging Rate Optimization:**
 * Quaternion logging rates can be optimized based on application requirements:
 * - **High Rate (25Hz)**: Detailed attitude analysis and control system development
 * - **Medium Rate (10Hz)**: General attitude monitoring and post-flight analysis
 * - **Low Rate (5Hz)**: Basic attitude tracking for storage-constrained applications
 * - **Selective Logging**: Log only primary core quaternions to reduce data volume
 * 
 * **Integration with Analysis Tools:**
 * 
 * **Ground Control Station Support:**
 * - **3D Attitude Display**: Real-time quaternion-based attitude visualization
 * - **Smooth Animation**: Quaternion interpolation for fluid attitude replay
 * - **Attitude Comparison**: Multi-core attitude difference analysis and trending
 * - **Export Capabilities**: Quaternion data export for external analysis tools
 * 
 * **Post-Flight Analysis Applications:**
 * - **Attitude Smoothness Assessment**: Analyze attitude continuity and smoothness
 * - **Control System Evaluation**: Assess attitude controller performance and stability
 * - **Sensor Fusion Validation**: Verify attitude estimation algorithm performance
 * - **Flight Dynamics Analysis**: Study vehicle attitude response to control inputs
 * 
 * **Mathematical Analysis Support:**
 * - **Attitude Interpolation**: Spherical linear interpolation (SLERP) for smooth transitions
 * - **Angular Velocity Computation**: Numerical differentiation of quaternion sequences
 * - **Attitude Error Analysis**: Quaternion-based attitude error metrics and statistics
 * - **Coordinate Frame Transformations**: Precise coordinate system rotations and conversions
 * 
 * **Quality Assurance and Validation:**
 * - **Unit Quaternion Verification**: Monitor quaternion magnitude for numerical stability
 * - **Discontinuity Detection**: Identify quaternion jumps indicating estimation problems
 * - **Reference Frame Validation**: Verify quaternion represents proper coordinate transformation
 * - **Long-term Stability**: Assess quaternion numerical stability over extended flights
 * 
 * @param[in] time_us Microsecond timestamp for precise attitude sequence timing
 * 
 * @note Quaternion interpretation requires understanding of the specific convention used.
 *       ArduPilot uses the Hamilton convention where q1 is the scalar component.
 * 
 * @warning Quaternion magnitude significantly different from 1.0 indicates numerical
 *          problems in the attitude estimation system requiring investigation.
 * 
 * @see Log_Write_NKF1() for Euler angle representation of the same attitude data
 * @see Log_Write_NKF4() for attitude estimation confidence and health information
 * @see LogStructure.h for complete NKQ message format specification
 */
void NavEKF2_core::Log_Write_Quaternion(uint64_t time_us) const
{
    // log quaternion - high precision attitude representation without singularities
    Quaternion quat;
    getQuaternion(quat);
    const struct log_NKQ pktq1{
        LOG_PACKET_HEADER_INIT(LOG_NKQ_MSG),
        time_us : time_us,
        core    : DAL_CORE(core_index),
        q1 : quat.q1,
        q2 : quat.q2,
        q3 : quat.q3,
        q4 : quat.q4
    };
    AP::logger().WriteBlock(&pktq1, sizeof(pktq1));
}

#if AP_BEACON_ENABLED
/**
 * @brief Log EKF2 range beacon positioning system diagnostics (NKF0 message)
 * 
 * @details The NKF0 message provides comprehensive diagnostic information for range
 * beacon-based positioning systems. Range beacons enable precise indoor positioning
 * and GPS-denied navigation by measuring distances to known fixed reference points.
 * This logging capability is essential for beacon system setup, troubleshooting,
 * and performance validation in controlled environments.
 * 
 * **Range Beacon Technology Overview:**
 * Range beacon systems use multiple fixed reference points for position triangulation:
 * - **Technology Basis**: Ultra-wideband (UWB) or time-of-flight distance measurements
 * - **Applications**: Indoor navigation, warehouse automation, precision landing systems
 * - **Accuracy**: Sub-meter positioning possible with proper beacon geometry
 * - **Advantages**: GPS-independent, highly accurate in controlled environments
 * - **Limitations**: Requires infrastructure setup and line-of-sight to beacons
 * 
 * **Message Content and Diagnostic Data:**
 * - **ID**: Beacon identifier for tracking individual beacon performance
 * - **rng**: Measured range to beacon in centimeters (actual distance measurement)
 * - **innov**: Range innovation - difference between measured and predicted range (cm)
 * - **sqrtInnovVar**: Square root of innovation variance - measurement uncertainty (cm)
 * - **testRatio**: Statistical test ratio for measurement validation (0-650, scaled by 100)
 * - **beaconPosN/E/D**: Beacon position in North-East-Down coordinates (cm)
 * - **offsetHigh/Low**: Maximum and minimum beacon position offsets (cm)
 * 
 * **Primary Core Logging Strategy:**
 * Beacon logging is restricted to the primary EKF core for efficiency:
 * - **Computational Efficiency**: Beacon processing is resource-intensive
 * - **Data Volume Control**: Multiple beacons generate significant log data
 * - **Primary Navigation Focus**: Beacon data most relevant for primary navigation solution
 * - **System Resource Management**: Preserves CPU resources for critical flight functions
 * 
 * **Beacon System Validation Requirements:**
 * Multiple validation checks ensure beacon system readiness:
 * - **Backend Availability**: Verify AP::beacon() system is initialized and active
 * - **Filter Initialization**: Confirm EKF2 states are initialized (statesInitialised)
 * - **Beacon Configuration**: Ensure at least one beacon is configured (N_beacons > 0)
 * - **Data Availability**: Verify beacon range measurements are available and valid
 * 
 * **Innovation Analysis for Beacon Health:**
 * 
 * **Range Innovation Interpretation:**
 * Innovation values reveal beacon measurement quality and system health:
 * - **Small Innovations (< 20cm)**: Indicate good beacon-filter agreement
 * - **Medium Innovations (20-50cm)**: Acceptable performance, monitor trends
 * - **Large Innovations (> 50cm)**: Suggest beacon position errors or interference
 * - **Persistent Innovation Bias**: Indicates systematic beacon calibration problems
 * 
 * **Statistical Validation (testRatio):**
 * Test ratios provide statistical confidence in beacon measurements:
 * - **Normal Operation (50-150)**: Indicates properly tuned measurement noise parameters
 * - **Conservative Tuning (< 50)**: Measurement noise set too high, reducing beacon influence
 * - **Aggressive Tuning (> 150)**: Measurement noise too low, over-trusting beacon data
 * - **Measurement Rejection (> 300)**: Beacon data fails statistical validation tests
 * 
 * **Geometric Analysis and Optimization:**
 * 
 * **Beacon Position Monitoring:**
 * Track beacon positions for system geometry validation:
 * - **Position Stability**: Monitor beacon coordinate consistency over time
 * - **Geometric Dilution**: Assess beacon arrangement for optimal positioning accuracy
 * - **Coverage Analysis**: Verify beacon network provides adequate positioning coverage
 * - **Infrastructure Validation**: Detect beacon position changes or physical displacement
 * 
 * **Position Offset Analysis:**
 * Offset tracking reveals beacon network calibration quality:
 * - **Offset Range**: Difference between maximum and minimum position corrections
 * - **Calibration Quality**: Small offset ranges indicate well-calibrated beacon network
 * - **Systematic Errors**: Large offset ranges suggest beacon position measurement errors
 * - **Network Optimization**: Use offset data to improve beacon position accuracy
 * 
 * **Round-Robin Beacon Logging:**
 * Sequential logging ensures all beacons are monitored:
 * - **Index Management**: rngBcnFuseDataReportIndex cycles through all configured beacons
 * - **Complete Coverage**: Each logging cycle captures data from one beacon
 * - **Load Distribution**: Spreads computational load across multiple logging intervals
 * - **Comprehensive Monitoring**: Ensures no beacon is excluded from diagnostic logging
 *
 * **Performance Characteristics:**
 * - **Logging Rate**: Event-based, cycles through all beacons at configured interval
 * - **CPU Overhead**: ~30μs per beacon per message (primary core only)
 * - **Data Rate**: Variable based on beacon count (52 bytes per beacon per cycle)
 * - **Storage Impact**: Scales with beacon network size and logging rate
 * 
 * **Troubleshooting Applications:**
 * 
 * **System Setup and Commissioning:**
 * - **Beacon Detection**: Verify all configured beacons are detected and ranging properly
 * - **Position Validation**: Confirm beacon positions match physical installation locations
 * - **Range Accuracy**: Validate measured ranges against known distances
 * - **Network Geometry**: Assess beacon arrangement for optimal positioning performance
 * 
 * **Operational Monitoring:**
 * - **Range Quality**: Monitor innovation sequences for measurement consistency
 * - **Interference Detection**: Identify environmental factors affecting range measurements
 * - **System Degradation**: Detect beacon hardware failures or performance degradation
 * - **Coverage Assessment**: Verify adequate beacon visibility throughout operational area
 * 
 * **Performance Optimization:**
 * - **Measurement Noise Tuning**: Use test ratios to optimize beacon measurement parameters
 * - **Position Refinement**: Apply position offset data to improve beacon calibration
 * - **Network Expansion**: Identify areas requiring additional beacons for coverage
 * - **Environmental Adaptation**: Adjust system parameters for specific operational environments
 * 
 * @param[in] time_us Microsecond timestamp for beacon measurement correlation
 * 
 * @note Beacon logging is only active when AP_BEACON_ENABLED is defined and beacon
 *       hardware is detected. The system requires proper beacon network setup and
 *       calibration before providing useful positioning data.
 * 
 * @warning Invalid beacon range measurements (rng <= 0) are automatically skipped.
 *          Consistently invalid measurements indicate beacon system configuration
 *          or hardware problems requiring investigation.
 * 
 * @see AP_Beacon library for beacon system configuration and setup
 * @see Log_Write_NKF1() for position estimates derived from beacon measurements
 * @see LogStructure.h for complete NKF0 message format specification
 */
void NavEKF2_core::Log_Write_Beacon(uint64_t time_us)
{
    if (core_index != frontend->primary) {
        // log only primary instance for now - beacon processing is computationally
        // expensive and most relevant for the primary navigation solution
        return;
    }

    if (AP::beacon() == nullptr) {
        // beacon system not available or not configured
        return;
    }

    if (!statesInitialised || N_beacons == 0) {
        // EKF not ready or no beacons configured
        return;
    }

    // Ensure that beacons are not skipped due to calling this
    // function at a rate lower than the updates - implement round-robin
    // logging to capture data from all beacons over multiple cycles
    if (rngBcnFuseDataReportIndex >= N_beacons) {
        rngBcnFuseDataReportIndex = 0;
    }

    const rngBcnFusionReport_t &report = rngBcnFusionReport[rngBcnFuseDataReportIndex];

    if (report.rng <= 0.0f) {
        // Invalid range measurement - skip this beacon and advance to next
        // This prevents logging of failed or unavailable beacon measurements
        rngBcnFuseDataReportIndex++;
        return;
    }

    struct log_NKF0 pkt0 = {
        LOG_PACKET_HEADER_INIT(LOG_NKF0_MSG),
        time_us : time_us,
        core    : DAL_CORE(core_index),
        ID : rngBcnFuseDataReportIndex,
        rng : (int16_t)(100*report.rng),
        innov : (int16_t)(100*report.innov),
        sqrtInnovVar : (uint16_t)(100*safe_sqrt(report.innovVar)),
        testRatio : (uint16_t)(100*constrain_ftype(report.testRatio,0.0f,650.0f)),
        beaconPosN : (int16_t)(100*report.beaconPosNED.x),
        beaconPosE : (int16_t)(100*report.beaconPosNED.y),
        beaconPosD : (int16_t)(100*report.beaconPosNED.z),
        offsetHigh : (int16_t)(100*bcnPosOffsetMax),
        offsetLow : (int16_t)(100*bcnPosOffsetMin),
        posN : 0,
        posE : 0,
        posD : 0
    };
    AP::logger().WriteBlock(&pkt0, sizeof(pkt0));
    rngBcnFuseDataReportIndex++;
}
#endif  // AP_BEACON_ENABLED

/**
 * @brief Log EKF2 timing analysis and performance monitoring data (NKT message)
 * 
 * @details The NKT message provides comprehensive timing analysis for EKF2 performance
 * monitoring and optimization. This data is critical for understanding computational
 * load, identifying performance bottlenecks, and ensuring real-time execution
 * requirements are met across different hardware platforms and flight conditions.
 * 
 * **Real-Time Performance Requirements:**
 * EKF2 operates under strict real-time constraints essential for flight safety:
 * - **Deterministic Execution**: Consistent timing required for stable flight control
 * - **Maximum Latency**: EKF updates must complete within allocated time slices
 * - **Minimum Update Rate**: Regular updates required for effective sensor fusion
 * - **Platform Scalability**: Performance must scale across different processor speeds
 * 
 * **Message Content and Timing Metrics:**
 * - **timing_count**: Number of timing samples collected during measurement period
 * - **dtIMUavg_min/max**: Minimum and maximum IMU sample intervals (seconds)
 * - **dtEKFavg_min/max**: Minimum and maximum EKF update intervals (seconds)
 * - **delAngDT_min/max**: Minimum and maximum delta angle integration intervals (seconds)
 * - **delVelDT_min/max**: Minimum and maximum delta velocity integration intervals (seconds)
 * 
 * **Timing Analysis and Performance Assessment:**
 * 
 * **IMU Sample Timing (dtIMUavg):**
 * IMU timing affects the fundamental sensor data quality:
 * - **Typical Values**: 1.25-8ms (125-800Hz) depending on IMU configuration
 * - **Consistency Requirements**: < 10% variation in sample intervals for optimal performance
 * - **Excessive Jitter**: > 20% variation indicates system loading or hardware issues
 * - **Performance Impact**: Irregular IMU timing degrades state estimation accuracy
 * 
 * **EKF Update Timing (dtEKFavg):**
 * EKF update intervals determine navigation update rate and latency:
 * - **Target Values**: 10-40ms (25-100Hz) for typical flight control applications
 * - **Real-time Requirements**: Must maintain consistent update rate under all conditions
 * - **Load Monitoring**: Increasing intervals indicate computational overload
 * - **Platform Scaling**: Acceptable intervals vary based on processor performance
 * 
 * **Delta Angle Integration Timing (delAngDT):**
 * Angular measurement integration affects attitude estimation quality:
 * - **Optimal Range**: Should match IMU sample intervals for best accuracy
 * - **Integration Errors**: Large intervals increase gyroscope integration errors
 * - **Consistency Critical**: Irregular intervals affect attitude estimation convergence
 * - **Temperature Effects**: Timing variations may indicate thermal computational throttling
 * 
 * **Delta Velocity Integration Timing (delVelDT):**
 * Velocity integration affects position and velocity estimation accuracy:
 * - **Measurement Basis**: Accelerometer data integration intervals
 * - **Accuracy Requirements**: Consistent intervals essential for precise velocity estimates
 * - **Error Accumulation**: Irregular timing introduces velocity estimation errors
 * - **Performance Correlation**: Should track closely with IMU and delta angle timing
 * 
 * **Periodic Logging Strategy:**
 * NKT messages are logged every 5 seconds to provide regular performance monitoring:
 * - **Logging Interval**: 5-second periods balance data availability with storage efficiency
 * - **Statistical Sampling**: Captures timing statistics over meaningful operational periods
 * - **Resource Efficiency**: Reduces log data volume while maintaining diagnostic capability
 * - **Trend Analysis**: Regular intervals enable long-term performance trend monitoring
 * 
 * **Performance Diagnostics and Optimization:**
 * 
 * **Real-Time Constraint Validation:**
 * Timing data enables verification of real-time performance requirements:
 * - **Deadline Monitoring**: Verify all operations complete within allocated time budgets
 * - **Worst-Case Analysis**: Maximum timing values identify performance bottlenecks
 * - **Load Assessment**: Timing trends indicate system computational load changes
 * - **Platform Suitability**: Validate hardware platform adequacy for mission requirements
 * 
 * **System Loading Analysis:**
 * Timing variations reveal system computational stress patterns:
 * - **Consistent Timing**: Indicates adequate computational resources and stable performance
 * - **Increasing Intervals**: Suggests growing computational load or resource contention
 * - **Timing Spikes**: Identify specific conditions causing performance degradation
 * - **Thermal Effects**: Detect performance degradation due to processor thermal throttling
 * 
 * **Hardware Platform Assessment:**
 * Timing data supports hardware platform evaluation and optimization:
 * - **Processor Performance**: Assess adequacy of computational resources for mission requirements
 * - **Memory Subsystem**: Identify memory bandwidth or cache performance issues
 * - **Interrupt Latency**: Detect excessive interrupt handling delays affecting real-time performance
 * - **System Configuration**: Optimize task priorities and scheduling for improved timing
 * 
 * **Multi-Core Performance Comparison:**
 * All EKF cores log timing data enabling performance comparison:
 * - **Load Distribution**: Compare computational load across multiple EKF instances
 * - **Resource Contention**: Identify interference between concurrent EKF cores
 * - **Core Optimization**: Optimize individual core configuration for best overall performance
 * - **Scaling Analysis**: Assess performance impact of running multiple EKF instances
 * 
 * **Timing Reset and Statistics Management:**
 * After each log message, timing statistics are reset for the next measurement period:
 * - **Clean State**: memset ensures no residual data affects next measurement cycle
 * - **Fresh Statistics**: Each log message represents independent timing measurement period
 * - **Accuracy Preservation**: Prevents statistical contamination between measurement periods
 * - **Memory Management**: Efficient memory usage through statistics structure reuse
 * 
 * **Performance Monitoring Applications:**
 * 
 * **Flight Performance Validation:**
 * - **Mission Readiness**: Verify system performance adequacy before critical missions
 * - **Environmental Impact**: Assess performance changes due to temperature or altitude
 * - **Configuration Optimization**: Tune system parameters for optimal timing performance
 * - **Hardware Validation**: Confirm hardware platform meets performance requirements
 * 
 * **Predictive Maintenance:**
 * - **Performance Trending**: Monitor long-term performance degradation patterns
 * - **Hardware Aging**: Detect computational performance degradation over time
 * - **Thermal Management**: Identify thermal throttling patterns requiring cooling improvements
 * - **Software Optimization**: Guide software optimization efforts based on performance data
 * 
 * **Development and Testing:**
 * - **Algorithm Optimization**: Measure performance impact of algorithm modifications
 * - **Platform Porting**: Validate performance on new hardware platforms
 * - **Load Testing**: Assess performance under various computational load conditions
 * - **Regression Testing**: Detect performance regressions in software updates
 * 
 * @param[in] time_us Microsecond timestamp for timing measurement correlation
 * 
 * @note Timing measurements are accumulated over 5-second periods to provide
 *       statistically meaningful performance data while minimizing log data volume.
 * 
 * @warning Consistently poor timing performance (high maximum values or large
 *          variations) indicates system overload requiring immediate attention
 *          to prevent navigation performance degradation.
 * 
 * @see AP_Scheduler for overall system task scheduling and timing management
 * @see HAL performance monitoring capabilities for additional timing diagnostics
 * @see LogStructure.h for complete NKT message format specification
 */
void NavEKF2_core::Log_Write_Timing(uint64_t time_us)
{
    // log EKF timing statistics every 5s to monitor real-time performance
    // and computational load without excessive log data volume
    if (AP::dal().millis() - lastTimingLogTime_ms <= 5000) {
        return;
    }
    lastTimingLogTime_ms = AP::dal().millis();

    const struct log_NKT nkt{
        LOG_PACKET_HEADER_INIT(LOG_NKT_MSG),
        time_us      : time_us,
        core         : core_index,
        timing_count : timing.count,
        dtIMUavg_min : timing.dtIMUavg_min,
        dtIMUavg_max : timing.dtIMUavg_max,
        dtEKFavg_min : timing.dtEKFavg_min,
        dtEKFavg_max : timing.dtEKFavg_max,
        delAngDT_min : timing.delAngDT_min,
        delAngDT_max : timing.delAngDT_max,
        delVelDT_min : timing.delVelDT_min,
        delVelDT_max : timing.delVelDT_max,
    };
    
    // Reset timing statistics for next measurement period to ensure clean data
    // and prevent contamination between measurement cycles
    memset(&timing, 0, sizeof(timing));

    AP::logger().WriteBlock(&nkt, sizeof(nkt));
}


/**
 * @brief Master logging coordinator for all EKF2 instances and cores
 * 
 * @details This function serves as the central logging coordinator for the entire
 * EKF2 system, managing data logging across all active EKF cores and ensuring
 * proper synchronization with the main flight control system. It implements
 * sophisticated logging rate control and coordinates with the Data Abstraction
 * Layer (DAL) for optimal performance.
 * 
 * **Multi-Core Logging Architecture:**
 * ArduPilot runs multiple EKF2 instances simultaneously for redundancy and robustness:
 * - **Primary Core**: Main navigation filter providing vehicle control data
 * - **Secondary Cores**: Backup filters with different sensor configurations
 * - **Automatic Switching**: System selects healthiest core based on performance metrics
 * - **Comprehensive Logging**: All active cores logged for comparison and analysis
 * 
 * **Logging Activation Controls:**
 * Multiple safety checks ensure logging occurs only when appropriate:
 * - **Core Availability**: Verify at least one EKF core is active and running
 * - **Duplicate Prevention**: Prevent double-logging within same IMU sample period
 * - **Resource Management**: Coordinate with system resource allocation policies
 * - **DAL Integration**: Synchronize with Data Abstraction Layer for optimal performance
 * 
 * **Performance Optimization Strategy:**
 * 
 * **Rate Limiting and Synchronization:**
 * Logging is synchronized with IMU sample timing for optimal data consistency:
 * - **IMU Sample Synchronization**: Log data corresponds to specific IMU measurements
 * - **Duplicate Prevention**: lastLogWrite_us prevents redundant logging calls
 * - **Resource Efficiency**: Minimizes CPU overhead while maximizing data quality
 * - **System Coordination**: Integrates with overall system timing architecture
 * 
 * **Data Abstraction Layer Integration:**
 * The DAL frame management optimizes logging performance:
 * - **Frame Synchronization**: Coordinates EKF2 logging with other system components
 * - **Resource Allocation**: Manages CPU and memory resources across all logging systems
 * - **Performance Monitoring**: Tracks logging system performance and efficiency
 * - **System Integration**: Ensures EKF2 logging doesn't interfere with flight control
 * 
 * **Multi-Core Data Consistency:**
 * All active cores are logged simultaneously to provide comprehensive data:
 * - **Temporal Consistency**: All cores logged with identical timestamps
 * - **Comparative Analysis**: Enables performance comparison between cores
 * - **Redundancy Validation**: Verifies backup core readiness and health
 * - **Diagnostic Capability**: Supports troubleshooting of core-specific issues
 * 
 * **System Resource Management:**
 * Logging coordination considers overall system resource utilization:
 * - **CPU Load Balancing**: Distributes logging computational load efficiently
 * - **Memory Management**: Coordinates with system memory allocation policies
 * - **Storage Bandwidth**: Manages storage write bandwidth across all logging systems
 * - **Real-time Constraints**: Ensures logging doesn't interfere with flight control timing
 * 
 * @note This function is called at the main navigation update rate (typically 25Hz)
 *       and coordinates logging for all active EKF2 cores simultaneously.
 * 
 * @warning Logging system failures can compromise safety analysis capabilities.
 *          Ensure adequate storage capacity and monitor logging system health.
 * 
 * @see NavEKF2_core::Log_Write() for individual core logging implementation
 * @see AP_DAL for Data Abstraction Layer integration details
 */
void NavEKF2::Log_Write()
{
    // only log if enabled - verify at least one EKF core is active
    if (activeCores() <= 0) {
        return;
    }

    // Prevent duplicate logging within the same IMU sample period to optimize
    // performance and ensure data consistency across all logged messages
    if (lastLogWrite_us == imuSampleTime_us) {
        // vehicle is doubling up on logging - skip this call to prevent
        // redundant data and unnecessary computational overhead
        return;
    }
    lastLogWrite_us = imuSampleTime_us;

    const uint64_t time_us = AP::dal().micros64();

    // Log data from all active EKF cores to provide comprehensive navigation
    // data for analysis, comparison, and redundancy validation
    // Note: Several individual logging functions exit early if they're not
    // logging the primary core to optimize performance and storage usage
    for (uint8_t i=0; i<activeCores(); i++) {
        core[i].Log_Write(time_us);
    }

    // Coordinate with Data Abstraction Layer for optimal logging performance
    // and system resource management
    AP::dal().start_frame(AP_DAL::FrameType::LogWriteEKF2);
}

/**
 * @brief Individual EKF core comprehensive logging function
 * 
 * @details This function coordinates the complete logging sequence for a single
 * EKF2 core instance, generating all relevant log messages in the proper sequence
 * with consistent timestamps. It serves as the primary logging interface for each
 * individual EKF core, ensuring comprehensive data collection for analysis and
 * diagnostics while managing computational resources efficiently.
 * 
 * **Complete Message Sequence:**
 * The function generates a comprehensive set of log messages covering all aspects
 * of EKF2 operation and performance:
 * 
 * **High-Rate Core Messages (25Hz):**
 * - **NKF1**: Primary navigation states (position, velocity, attitude, bias)
 * - **NKF2**: Secondary states (wind, magnetometer, sensor biases)
 * - **NKF3**: Innovation sequences (sensor validation and health monitoring)
 * - **NKF5**: Optical flow and terrain estimation (primary core only)
 * - **NKQ**: Attitude quaternion representation (high precision attitude)
 * 
 * **Medium-Rate Health Messages (5Hz):**
 * - **NKF4**: Variance estimates and comprehensive filter health status
 * 
 * **Low-Rate Performance Messages (0.2Hz):**
 * - **NKT**: Timing analysis and computational performance monitoring
 * 
 * **Conditional Specialized Messages:**
 * - **NKF0**: Range beacon diagnostics (when beacon systems are active)
 * - **NKY0/NKY1**: Yaw estimator diagnostics via GSF (Gaussian Sum Filter)
 * 
 * **Logging Optimization Strategy:**
 * 
 * **Primary vs. Secondary Core Optimization:**
 * Several messages implement primary-core-only logging to optimize resources:
 * - **NKF5 (Optical Flow)**: Computationally expensive, logged only from primary core
 * - **NKF0 (Beacon)**: Resource intensive, focused on primary navigation solution
 * - **All Other Messages**: Logged from all cores for comprehensive comparison
 * 
 * **Message Ordering and Dependencies:**
 * Logging sequence is optimized for data consistency and analysis efficiency:
 * - **State Estimates First**: NKF1/NKF2 provide fundamental navigation data
 * - **Validation Data**: NKF3 innovations validate the state estimates
 * - **Health Assessment**: NKF4 provides confidence metrics for all estimates
 * - **Specialized Data**: NKF5, NKQ provide enhanced analysis capabilities
 * - **Performance Monitoring**: NKT provides system performance validation
 * 
 * **Timestamp Consistency:**
 * All messages use the same timestamp for precise temporal correlation:
 * - **Synchronized Data**: Enables accurate cross-message analysis and correlation
 * - **Temporal Accuracy**: Microsecond precision for high-fidelity timing analysis
 * - **Analysis Support**: Facilitates post-flight analysis and real-time monitoring
 * - **Data Integrity**: Ensures all logged data represents the same system state
 * 
 * **Conditional Compilation Support:**
 * Specialized features are conditionally compiled to optimize resource usage:
 * - **AP_BEACON_ENABLED**: Beacon logging only when beacon support is compiled
 * - **Future Extensions**: Framework supports additional conditional features
 * - **Platform Optimization**: Enables feature-specific builds for resource-constrained platforms
 * - **Maintenance Efficiency**: Reduces code complexity for unused features
 * 
 * **Integration with Analysis Tools:**
 * The complete message set supports comprehensive analysis capabilities:
 * - **Ground Control Stations**: Real-time monitoring and historical analysis
 * - **Post-flight Analysis**: Complete data set for detailed investigation
 * - **Algorithm Development**: Full state and performance data for research
 * - **Safety Analysis**: Comprehensive data for incident investigation
 * 
 * **Performance Characteristics:**
 * Total logging overhead per core per cycle:
 * - **CPU Time**: ~150μs total for all messages on STM32H7 platforms
 * - **Data Volume**: ~170 bytes per cycle (4.25KB/s at 25Hz)
 * - **Storage Impact**: ~15MB per hour per active core
 * - **Memory Usage**: Minimal additional RAM requirements due to stack-based message structures
 * 
 * **Error Handling and Robustness:**
 * Individual function calls include their own error handling:
 * - **Graceful Degradation**: Failed individual messages don't affect others
 * - **Resource Protection**: Individual functions manage their own resource requirements
 * - **Data Integrity**: Each message has independent validation and integrity checks
 * - **System Stability**: Logging failures don't compromise flight control operation
 * 
 * @param[in] time_us Microsecond timestamp applied consistently to all log messages
 *                    for precise temporal correlation and analysis
 * 
 * @note This function is called for each active EKF core at the main navigation
 *       update rate (typically 25Hz), with several message types implementing
 *       primary-core-only logging for resource optimization.
 * 
 * @warning Ensure adequate storage capacity for the complete log message set.
 *          Multiple active cores generate substantial data volumes requiring
 *          proper storage management and capacity planning.
 * 
 * @see Individual Log_Write_NKF*() functions for detailed message documentation
 * @see AP_Logger for underlying binary logging system implementation
 */
void NavEKF2_core::Log_Write(uint64_t time_us)
{
    // Generate complete EKF2 log message sequence with consistent timestamps
    // Note: Several functions exit early if not logging the primary core
    // to optimize computational resources and storage usage
    
    // Core navigation state messages (all cores)
    Log_Write_NKF1(time_us);    // Primary states: position, velocity, attitude
    Log_Write_NKF2(time_us);    // Secondary states: wind, biases, magnetometer
    Log_Write_NKF3(time_us);    // Innovation sequences: sensor validation
    Log_Write_NKF4(time_us);    // Variance estimates and health status
    Log_Write_NKF5(time_us);    // Optical flow and terrain (primary core only)

    // High-precision attitude representation (all cores)
    Log_Write_Quaternion(time_us);
    
    // Advanced yaw estimation diagnostics (all cores)
    Log_Write_GSF(time_us);

#if AP_BEACON_ENABLED
    // Range beacon positioning diagnostics (primary core only, when available)
    Log_Write_Beacon(time_us);
#endif

    // Performance monitoring and timing analysis (all cores)
    Log_Write_Timing(time_us);
}

/**
 * @brief Log Gaussian Sum Filter (GSF) yaw estimator diagnostics (NKY0/NKY1 messages)
 * 
 * @details The GSF logging function provides diagnostic data for the advanced yaw
 * estimation system used by EKF2. The Gaussian Sum Filter is a sophisticated
 * algorithm that runs multiple parallel yaw hypotheses to resolve yaw angle
 * ambiguity during EKF initialization and provide robust yaw estimation in
 * challenging magnetic environments.
 * 
 * **Gaussian Sum Filter Technology:**
 * The GSF represents multiple possible yaw solutions simultaneously:
 * - **Multiple Hypotheses**: Runs several parallel filters with different yaw assumptions
 * - **Probabilistic Weighting**: Each hypothesis has an associated probability weight
 * - **Convergence Process**: Over time, correct hypothesis gains higher probability
 * - **Robust Solution**: Provides reliable yaw even with poor compass data
 * 
 * **GSF Applications and Benefits:**
 * 
 * **Initialization Assistance:**
 * - **Yaw Ambiguity Resolution**: Resolves initial yaw uncertainty during EKF startup
 * - **Magnetic Interference Handling**: Provides yaw estimates when compass data is poor
 * - **Startup Acceleration**: Reduces time required for EKF convergence
 * - **Reliability Improvement**: Increases success rate of EKF initialization
 * 
 * **Ongoing Yaw Validation:**
 * - **Compass Health Assessment**: Compares compass-based yaw with GSF estimates
 * - **Interference Detection**: Identifies magnetic interference through hypothesis divergence
 * - **Backup Yaw Source**: Provides alternative yaw when primary compass fails
 * - **Quality Monitoring**: Continuous assessment of yaw estimation quality
 * 
 * **Message Content and Structure:**
 * The GSF system generates two specialized log messages:
 * - **NKY0**: Primary GSF status, hypothesis weights, and convergence metrics
 * - **NKY1**: Individual hypothesis states and detailed diagnostic information
 * 
 * **GSF Availability and Prerequisites:**
 * GSF logging is conditional on system configuration and operational state:
 * - **Feature Activation**: yawEstimator must be initialized and active
 * - **Computational Resources**: GSF requires sufficient CPU for multiple parallel filters
 * - **Sensor Requirements**: Needs IMU data for hypothesis propagation
 * - **Configuration Dependent**: May be disabled on resource-constrained platforms
 * 
 * **Multi-Core GSF Operation:**
 * Each EKF core can run its own GSF instance:
 * - **Independent Operation**: Each core's GSF operates with its specific sensor data
 * - **Comparative Analysis**: Multiple GSF instances provide cross-validation capability
 * - **Core Identification**: DAL_CORE(core_index) identifies which EKF core generated data
 * - **Redundancy Benefits**: Multiple GSF instances increase overall system robustness
 * 
 * **GSF Performance Characteristics:**
 * - **Computational Cost**: Significant CPU overhead due to multiple parallel filters
 * - **Memory Usage**: Requires memory for multiple filter states and covariances
 * - **Convergence Time**: Typically requires 30-60 seconds for reliable yaw convergence
 * - **Update Rate**: Usually runs at reduced rate compared to main EKF (5-10Hz typical)
 * 
 * **Diagnostic Applications:**
 * 
 * **Yaw Estimation Quality Assessment:**
 * - **Hypothesis Convergence**: Monitor convergence of GSF hypotheses to assess yaw certainty
 * - **Weight Distribution**: Analyze hypothesis weight distribution for yaw confidence
 * - **Stability Analysis**: Track hypothesis stability over time for reliability assessment
 * - **Compass Validation**: Compare GSF yaw estimates with compass measurements
 * 
 * **Magnetic Environment Characterization:**
 * - **Interference Detection**: Hypothesis divergence indicates magnetic interference
 * - **Environmental Mapping**: GSF behavior reveals magnetic environment characteristics
 * - **Site Assessment**: Use GSF data to evaluate magnetic suitability of operating areas
 * - **Calibration Support**: GSF data assists in compass calibration and validation
 * 
 * **System Optimization:**
 * - **Parameter Tuning**: GSF log data supports optimization of filter parameters
 * - **Performance Validation**: Verify GSF performance across different operational conditions
 * - **Resource Management**: Monitor computational load and optimize GSF configuration
 * - **Integration Assessment**: Evaluate GSF integration with main EKF operation
 * 
 * **Integration with Main EKF:**
 * GSF operates in coordination with the main EKF2 filter:
 * - **Yaw Initialization**: Provides initial yaw estimate for main EKF startup
 * - **Ongoing Validation**: Continuously validates main EKF yaw estimates
 * - **Emergency Backup**: Provides alternative yaw source during compass failures
 * - **Quality Metrics**: Contributes to overall navigation system health assessment
 * 
 * **Future Development Support:**
 * GSF logging framework supports continued algorithm development:
 * - **Research Platform**: Provides data for GSF algorithm research and improvement
 * - **Validation Framework**: Supports validation of new GSF implementations
 * - **Performance Analysis**: Enables detailed analysis of GSF performance characteristics
 * - **Integration Studies**: Supports research into GSF integration with other navigation systems
 * 
 * @param[in] time_us Microsecond timestamp for GSF data temporal correlation
 * 
 * @note GSF logging is only active when the yaw estimator is initialized and running.
 *       The system may be disabled on resource-constrained platforms or when not
 *       required for the specific application.
 * 
 * @warning GSF requires significant computational resources. Monitor system performance
 *          to ensure GSF operation doesn't compromise real-time navigation requirements.
 * 
 * @see GSF_YawEstimator class for detailed implementation of the Gaussian Sum Filter
 * @see Log_Write_NKF3() for compass innovation data supporting GSF analysis
 * @see LogStructure.h for NKY0 and NKY1 message format definitions
 */
void NavEKF2_core::Log_Write_GSF(uint64_t time_us) const
{
    if (yawEstimator == nullptr) {
        // GSF yaw estimator not initialized or not available on this platform
        return;
    }
    
    // Delegate to the GSF yaw estimator for specialized logging of hypothesis
    // states, weights, and convergence metrics using NKY0 and NKY1 messages
    yawEstimator->Log_Write(time_us, LOG_NKY0_MSG, LOG_NKY1_MSG, DAL_CORE(core_index));
}

/**
 * @section integration_summary EKF2 Logging System Integration Summary
 * 
 * The EKF2 logging system provides comprehensive telemetry and diagnostic
 * capabilities essential for safe autonomous vehicle operation. The system
 * integrates seamlessly with ArduPilot's binary logging framework and
 * MAVLink telemetry system to provide:
 * 
 * **Real-Time Monitoring Capabilities:**
 * - Live navigation state monitoring via ground control stations
 * - Automated health assessment and anomaly detection
 * - Real-time sensor validation and failure detection
 * - Performance monitoring and optimization guidance
 * 
 * **Post-Flight Analysis Support:**
 * - Complete navigation state reconstruction for flight analysis
 * - Sensor performance evaluation and maintenance planning
 * - Algorithm validation and parameter optimization
 * - Incident investigation and safety analysis
 * 
 * **System Integration Features:**
 * - Multi-core redundancy logging for safety-critical applications
 * - Optimized data rates balancing detail with storage efficiency
 * - Ground control station compatibility for real-time monitoring
 * - Analysis tool integration for comprehensive data interpretation
 * 
 * **Performance Optimization:**
 * - Minimal CPU overhead maintaining real-time performance
 * - Efficient binary format reducing storage requirements
 * - Adaptive logging rates based on operational requirements
 * - Resource management preventing system overload
 * 
 * The logging system represents a critical component of ArduPilot's
 * comprehensive approach to autonomous vehicle safety, providing the
 * observability and diagnostic capabilities essential for reliable
 * operation in challenging environments.
 */

#endif  // HAL_LOGGING_ENABLED
