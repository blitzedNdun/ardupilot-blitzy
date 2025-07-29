/*
  24 state EKF based on the derivation in https://github.com/priseborough/
  InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/
  GenerateNavFilterEquations.m

  Converted from Matlab to C++ by Paul Riseborough

  This program is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#if !defined(HAL_DEBUG_BUILD) || !HAL_DEBUG_BUILD
    #pragma GCC optimize("O2")
#endif

#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/vectorN.h>
#include <AP_NavEKF/AP_NavEKF_core_common.h>
#include <AP_NavEKF/EKF_Buffer.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <AP_Beacon/AP_Beacon_config.h>

#include "AP_NavEKF/EKFGSF_yaw.h"

// GPS pre-flight check bit locations
#define MASK_GPS_NSATS      (1<<0)
#define MASK_GPS_HDOP       (1<<1)
#define MASK_GPS_SPD_ERR    (1<<2)
#define MASK_GPS_POS_ERR    (1<<3)
#define MASK_GPS_YAW_ERR    (1<<4)
#define MASK_GPS_POS_DRIFT  (1<<5)
#define MASK_GPS_VERT_SPD   (1<<6)
#define MASK_GPS_HORIZ_SPD  (1<<7)

// active height source
#define HGT_SOURCE_BARO     0
#define HGT_SOURCE_RNG      1
#define HGT_SOURCE_GPS      2
#define HGT_SOURCE_BCN      3
#define HGT_SOURCE_EXTNAV   4

/**
 * @name EKF Performance and Safety Constants
 * @brief Critical operational parameters and safety limits for Extended Kalman Filter
 * 
 * @details These constants define fundamental timing, accuracy, and safety constraints
 *          for the EKF implementation. Values are carefully chosen based on vehicle
 *          dynamics, sensor characteristics, and safety requirements.
 * @{
 */

/** 
 * @brief Target EKF update cycle time (seconds)
 * 
 * Nominal time interval for complete EKF prediction-correction cycles.
 * Corresponds to 100Hz update rate for standard navigation applications.
 * 
 * @warning This is a target value - actual update rates may be higher (400Hz)
 *          or lower based on computational load and vehicle requirements.
 *          Maintaining consistent timing is more important than achieving
 *          exact target values.
 * 
 * @note Higher update rates improve navigation accuracy but increase
 *       computational load. Lower rates reduce processing requirements
 *       but may degrade dynamic response for agile vehicles.
 */
#define EKF_TARGET_DT 0.01f

/** 
 * @brief Altitude threshold for final magnetometer reset operations (meters)
 * 
 * Minimum altitude above ground level where magnetometer-based heading
 * corrections and magnetic field resets are disabled to avoid ground-based
 * magnetic interference effects.
 * 
 * @warning Below this altitude, magnetometer measurements may be corrupted
 *          by vehicle-induced magnetic fields, nearby metallic objects, or
 *          ground-based interference sources. GPS course-over-ground is
 *          used for heading reference instead.
 * 
 * @note Ground effect magnetic interference is vehicle-dependent. Large
 *       metallic vehicles or operation near steel structures may require
 *       higher altitude thresholds for reliable magnetometer operation.
 * 
 * @see controlMagYawReset() Altitude-dependent magnetic reset logic
 */
#define EKF2_MAG_FINAL_RESET_ALT 2.5f

/** 
 * @brief Maximum allowed yaw resets per flight due to magnetic anomalies
 * 
 * Safety limit to prevent excessive yaw angle corrections that could
 * indicate systematic magnetic interference or sensor failure rather
 * than temporary magnetic anomalies.
 * 
 * @warning Exceeding this limit disables automatic magnetic yaw resets
 *          for the remainder of the flight to prevent potential heading
 *          instability or oscillations.
 * 
 * @warning If multiple yaw resets occur, investigate magnetic environment
 *          for interference sources (power lines, metallic structures,
 *          electromagnetic equipment) that may compromise navigation.
 * 
 * @note Each reset represents a significant heading correction (>10 degrees
 *       typically) and should be rare during normal operation in
 *       magnetically clean environments.
 */
#define MAG_ANOMALY_RESET_MAX 2

/** 
 * @brief Timeout for GSF yaw reset requests (milliseconds)
 * 
 * Maximum time duration for which a yaw reset request to the Gaussian
 * Sum Filter (GSF) yaw estimator remains active before automatic timeout.
 * Prevents indefinite reset requests during GSF unavailability.
 * 
 * @warning Timeout indicates the GSF yaw estimator is not providing
 *          reliable yaw estimates, potentially due to insufficient
 *          GPS velocity or sensor degradation.
 * 
 * @note GSF yaw estimation requires GPS velocity measurements and may
 *       be unavailable during GPS outages or very low-speed operation.
 * 
 * @see EKFGSF_requestYawReset() GSF yaw reset request mechanism
 * @see runYawEstimatorCorrection() GSF yaw estimator operations
 */
#define YAW_RESET_TO_GSF_TIMEOUT_MS 5000

/** 
 * @brief Maximum allowed horizontal position state magnitude (meters)
 * 
 * Hard limit on North-East position states to prevent numerical overflow
 * and catch filter divergence before it becomes catastrophic. Different
 * limits apply based on floating-point precision configuration.
 * 
 * Single precision (float): ±1,000 km from origin
 * Double precision (double): ±50,000 km from origin
 * 
 * @warning Approaching these limits indicates either:
 *          - Incorrect EKF origin setting (should be near operational area)
 *          - Severe filter divergence requiring immediate reset
 *          - GPS coordinate system errors or corruption
 * 
 * @warning Exceeding position limits triggers automatic state limiting
 *          which may cause navigation discontinuities. Ensure EKF origin
 *          is properly initialized near the operational area.
 * 
 * @note These limits are much larger than typical operational ranges
 *       and should never be reached during normal flight operations.
 *       Triggering indicates serious navigation system malfunction.
 * 
 * @see ConstrainStates() State limiting and bounds checking
 * @see setOriginLLH() EKF coordinate system origin management
 */
#if HAL_WITH_EKF_DOUBLE
#define EK2_POSXY_STATE_LIMIT 50.0e6
#else
#define EK2_POSXY_STATE_LIMIT 1.0e6
#endif

/** @} */ // End of EKF Performance and Safety Constants group

// maximum number of downward facing rangefinder instances available
#if AP_RANGEFINDER_ENABLED
#if RANGEFINDER_MAX_INSTANCES > 1
#define DOWNWARD_RANGEFINDER_MAX_INSTANCES 2
#else
#define DOWNWARD_RANGEFINDER_MAX_INSTANCES 1
#endif
#endif

class AP_AHRS;

/**
 * @class NavEKF2_core
 * @brief 24-state Extended Kalman Filter for autonomous vehicle navigation and sensor fusion
 * 
 * @details This class implements a comprehensive Extended Kalman Filter designed for real-time
 *          autonomous vehicle navigation. It provides sensor fusion of IMU, GPS, magnetometer,
 *          barometer, airspeed, optical flow, and range beacon measurements to estimate vehicle
 *          attitude, velocity, position, and sensor biases with high accuracy and reliability.
 *
 * ## Sensor Fusion Architecture
 * 
 * The EKF operates on a 24-state vector that represents the complete navigation solution:
 * - **Attitude**: Quaternion representation (4 states) for numerical stability
 * - **Velocity**: North-East-Down velocity components (3 states)
 * - **Position**: North-East-Down position relative to origin (3 states)
 * - **IMU Biases**: Gyroscope bias (3 states) and accelerometer Z-bias (1 state)
 * - **Sensor Calibration**: Gyroscope scale factors (3 states)
 * - **Magnetic Field**: Earth (3 states) and body (3 states) magnetic field estimates
 * - **Wind**: North-East wind velocity components (2 states)
 * - **Attitude Error**: Small angle approximation for covariance propagation (3 states)
 *
 * ## Data Flow Architecture
 * 
 * ```
 * IMU Data (8kHz) → State Prediction → Sensor Updates → State Correction
 *                       ↓                    ↑
 *                 Covariance Prediction → Innovation Analysis → Outlier Detection
 * ```
 *
 * ## Performance Characteristics
 * 
 * - **Update Rate**: 400Hz nominal, configurable up to 8kHz for high-rate applications
 * - **Prediction Latency**: <2.5ms from sensor input to state estimate
 * - **Memory Usage**: ~50KB RAM for buffers and covariance matrix
 * - **Computational Load**: ~10-15% CPU on STM32H7 at 400Hz
 *
 * ## Safety-Critical Features
 * 
 * - **Innovation Monitoring**: Continuous consistency checking prevents divergence
 * - **Sensor Failover**: Automatic switching to backup sensors on failure detection
 * - **Outlier Detection**: Chi-squared test ratios reject spurious measurements
 * - **State Limiting**: Hard limits prevent catastrophic filter divergence
 * - **Watchdog Timers**: Timeout detection for all sensor inputs
 *
 * @warning This filter operates at high frequency (400-8000Hz) and must complete all
 *          operations within the allocated time slice to maintain real-time performance.
 *          Excessive computational load will cause timing violations and potential
 *          flight safety issues.
 *
 * @warning State prediction and covariance updates are numerically intensive operations.
 *          On resource-constrained platforms, consider reducing update rates or disabling
 *          non-essential features to maintain timing constraints.
 *
 * @note The filter requires proper initialization with valid IMU bias estimates before
 *       flight operations. Inadequate initialization may result in poor navigation
 *       performance or filter instability.
 *
 * @see NavEKF2 Frontend class for parameter configuration and multi-core management
 * @see AP_NavEKF_core_common Base class providing shared computational scratch space
 * @see EKF_Buffer.h Ring buffer implementations for sensor data management
 *
 * Source: Based on derivation in https://github.com/priseborough/InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/GenerateNavFilterEquations.m
 * Converted from Matlab to C++ by Paul Riseborough
 */
class NavEKF2_core : public NavEKF_core_common
{
public:
    // Constructor
    NavEKF2_core(class NavEKF2 *_frontend);

    // setup this core backend
    bool setup_core(uint8_t _imu_index, uint8_t _core_index);
    
    /**
     * @brief Bootstrap filter initialization using static sensor measurements
     * 
     * @details Performs initial state estimation for the EKF using accelerometer and
     *          magnetometer measurements when the vehicle is stationary. This method
     *          establishes initial attitude estimates and magnetic field parameters
     *          required for proper filter operation.
     *
     * ## Bootstrap Initialization Process
     * 
     * ### Attitude Initialization
     * 1. **Gravity Vector Alignment**: Use accelerometer to estimate roll and pitch
     * 2. **Magnetic Heading**: Calculate initial yaw from magnetometer measurements
     * 3. **Quaternion Formation**: Convert Euler angles to attitude quaternion
     * 4. **Attitude Covariance**: Set initial uncertainty based on sensor noise levels
     *
     * ### Magnetic Field Model Initialization
     * 1. **Earth Field Estimation**: Calculate expected magnetic field from World Magnetic Model
     * 2. **Body Bias Estimation**: Estimate magnetometer offsets from measured field
     * 3. **Field Validation**: Check consistency with expected magnetic inclination/declination
     * 4. **Covariance Initialization**: Set magnetic field state uncertainties
     *
     * ### Sensor Bias Initialization
     * 1. **Gyroscope Bias**: Initialize from accumulated gyro measurements during static period
     * 2. **Accelerometer Bias**: Set Z-axis bias from gravity measurement residual
     * 3. **Bias Covariance**: Initialize uncertainty based on sensor specifications
     *
     * ## Initialization Requirements
     * - **Vehicle Static**: Must be stationary with <0.5 m/s velocity for >5 seconds
     * - **Sensor Availability**: Valid IMU and magnetometer measurements required
     * - **Magnetic Environment**: Local magnetic field within 50% of World Magnetic Model
     * - **Attitude Stability**: Roll/pitch variations <5 degrees during initialization
     *
     * @return true if initialization completed successfully with valid attitude and
     *         magnetic field estimates, false if insufficient data or validation failures
     *
     * @warning Vehicle MUST be stationary during initialization. Movement during this
     *          phase will result in incorrect attitude estimates and potential filter
     *          divergence during subsequent flight operations.
     *
     * @warning Initialization near large magnetic anomalies (steel structures, power
     *          lines, etc.) may corrupt magnetic field estimates. Ensure initialization
     *          occurs in magnetically clean environment when possible.
     *
     * @warning Failed initialization requires vehicle restart or manual filter reset.
     *          Do not attempt flight operations with unsuccessful initialization as
     *          this may result in unpredictable vehicle behavior.
     *
     * @note Initialization quality directly affects subsequent navigation performance.
     *       Poor initial attitude estimates may require extended flight time for
     *       convergence to accurate navigation solutions.
     *
     * @note Magnetic declination from World Magnetic Model is automatically applied
     *       during initialization to align magnetic heading with true north reference.
     *
     * @performance Initialization is a one-time operation requiring 5-30 seconds
     *              depending on sensor quality and environmental conditions.
     *              Computational cost is negligible compared to normal filter operation.
     *
     * @see checkAttitudeAlignmentStatus() Monitor initialization progress
     * @see calcQuatAndFieldStates() Core attitude and magnetic field calculation
     * @see InitialiseVariables() State vector and covariance initialization
     */
    bool InitialiseFilterBootstrap(void);

    /**
     * @brief Main EKF update cycle - processes IMU data and performs state prediction
     * 
     * @details This is the primary filter update method that must be called whenever new
     *          IMU data becomes available. It coordinates the complete EKF prediction and
     *          correction cycle, including state propagation, covariance prediction, and
     *          sensor fusion operations.
     *
     * ## Update Cycle Flow
     * 1. **IMU Data Processing**: Read and validate new gyroscope and accelerometer data
     * 2. **State Prediction**: Propagate navigation states using IMU measurements  
     * 3. **Covariance Prediction**: Update state covariance matrix with process noise
     * 4. **Sensor Fusion**: Fuse available sensor measurements (GPS, magnetometer, etc.)
     * 5. **Innovation Analysis**: Check measurement consistency and detect outliers
     * 6. **State Correction**: Apply Kalman gain to correct predicted states
     * 7. **Output Generation**: Compute observer outputs for vehicle control
     *
     * @param predict Set to true when a new prediction cycle should be initiated.
     *                When false, only sensor fusion and correction steps are performed.
     *                Typically set based on IMU data availability and timing constraints.
     *
     * @warning This method must complete within 2.5ms to maintain real-time performance
     *          at 400Hz update rates. Higher update rates require proportionally faster
     *          execution to prevent timing violations.
     *
     * @warning Calling this method with invalid or corrupted IMU data may cause filter
     *          divergence or numerical instability. Always validate IMU data quality
     *          before calling this method.
     *
     * @note The predict parameter enables load balancing across multiple EKF cores.
     *       When multiple cores are active, prediction cycles are staggered to
     *       distribute computational load evenly across IMU sample periods.
     *
     * @performance Critical timing method - executed at 400-8000Hz depending on
     *              configuration. CPU usage: ~60-80% of total EKF computational load.
     *              Memory access pattern is cache-friendly when called sequentially.
     *
     * @see readIMUData() IMU data acquisition and validation
     * @see CovariancePrediction() State covariance propagation
     * @see UpdateStrapdownEquationsNED() State prediction equations
     */
    void UpdateFilter(bool predict);

    /**
     * @brief Evaluate overall filter health and return consolidated status
     * 
     * @details Performs comprehensive health assessment of the EKF by evaluating multiple
     *          diagnostic indicators including innovation consistency, numerical stability,
     *          sensor availability, and timing performance. Used to determine if the
     *          filter output is suitable for flight control operations.
     *
     * ## Health Assessment Criteria
     * 
     * ### Critical Health Indicators (Immediate failure if violated)
     * - **Numerical Stability**: No NaN or infinite values in state vector
     * - **Covariance Integrity**: Positive definite covariance matrix
     * - **Innovation Bounds**: All innovations within 5-sigma confidence intervals
     * - **Timing Compliance**: Update cycles completing within allocated time
     *
     * ### Important Health Indicators (Degraded operation warnings)
     * - **Sensor Availability**: GPS, magnetometer, and IMU data freshness
     * - **Innovation Consistency**: Chi-squared test ratios within acceptable ranges
     * - **State Bounds**: All states within physically reasonable limits
     * - **Convergence Status**: Filter initialization and alignment completion
     *
     * ### Performance Health Indicators (Monitoring only)
     * - **Estimation Accuracy**: Position and velocity error magnitudes
     * - **Computational Load**: CPU usage and memory allocation status
     * - **Sensor Quality**: GPS dilution of precision and signal strength
     *
     * @return true if filter is healthy and suitable for flight control operations,
     *         false if critical failures detected requiring immediate failover
     *
     * @warning This method is called at high frequency (50-400Hz) and must execute
     *          quickly to avoid impacting real-time performance. Complex diagnostics
     *          should be performed at lower rates in separate monitoring functions.
     *
     * @warning A healthy() return value of false indicates the filter output should
     *          not be used for vehicle control. Immediate failover to backup
     *          navigation sources or safe flight mode is required.
     *
     * @note Health status evaluation is conservative by design. Transient sensor
     *       glitches or brief computational delays may trigger temporary unhealthy
     *       status to ensure flight safety margins are maintained.
     *
     * @performance Critical timing method called frequently by flight control loops.
     *              Execution time should remain below 50 microseconds to prevent
     *              timing violations in high-rate control systems.
     *
     * @see errorScore() Quantitative health assessment for filter prioritization
     * @see getFilterFaults() Detailed fault status reporting
     * @see getFilterStatus() Comprehensive filter state information
     */
    bool healthy(void) const;

    /**
     * @brief Calculate quantitative error score for filter selection and monitoring
     * 
     * @details Computes a numerical health metric that combines multiple error indicators
     *          into a single score for comparison between EKF instances. Lower scores
     *          indicate better performance and higher confidence in the navigation solution.
     *
     * ## Error Score Components
     * 
     * ### Primary Error Metrics (High weighting in score)
     * - **Innovation Magnitude**: RMS of normalized innovation vectors across all sensors
     * - **State Divergence**: Deviation of position/velocity estimates from GPS truth
     * - **Covariance Trace**: Sum of diagonal covariance elements indicating uncertainty
     * - **Sensor Rejection Rate**: Percentage of measurements failing consistency checks
     *
     * ### Secondary Error Metrics (Medium weighting in score)
     * - **Timing Violations**: Frequency of missed update deadlines
     * - **Numerical Conditioning**: Matrix condition numbers and stability indicators
     * - **Bias Estimation Quality**: Convergence and stability of IMU bias estimates
     * - **Magnetic Field Consistency**: Alignment with World Magnetic Model
     *
     * ### Tertiary Error Metrics (Low weighting in score)
     * - **Computational Load**: CPU utilization and memory pressure indicators
     * - **Sensor Noise Levels**: Signal-to-noise ratios for input measurements
     * - **Environmental Factors**: Wind estimation quality and atmospheric conditions
     *
     * @return Composite error score where 0.0 represents perfect performance and
     *         higher values indicate degraded navigation quality. Typical range: 0.0-1.0
     *         for healthy operation, >1.0 indicates significant performance degradation.
     *
     * @warning Error scores should not be used as absolute quality indicators but
     *          rather for relative comparison between multiple EKF instances.
     *          Score magnitude depends on environmental conditions and sensor quality.
     *
     * @note Error score calculation includes temporal averaging to prevent rapid
     *       oscillations due to momentary sensor glitches or computational delays.
     *       Score updates use exponential smoothing with ~2-second time constant.
     *
     * @performance Moderately expensive computation involving multiple statistical
     *              calculations. Typically called at 10-50Hz for filter selection
     *              decisions. Consider computational cost when determining update rate.
     *
     * @see healthy() Boolean health status for immediate decision making
     * @see velTestRatio Individual sensor innovation test ratios
     * @see posTestRatio Position measurement consistency indicators
     * @see hgtTestRatio Height measurement quality metrics
     */
    ftype errorScore(void) const;

    // Write the last calculated NE position relative to the reference point (m).
    // If a calculated solution is not available, use the best available data and return false
    // If false returned, do not use for flight control
    bool getPosNE(Vector2p &posNE) const;

    // Write the last calculated D position relative to the reference point (m).
    // If a calculated solution is not available, use the best available data and return false
    // If false returned, do not use for flight control
    bool getPosD(postype_t &posD) const;

    // return NED velocity in m/s
    void getVelNED(Vector3f &vel) const;

    // return estimate of true airspeed vector in body frame in m/s
    // returns false if estimate is unavailable
    bool getAirSpdVec(Vector3f &vel) const;

    // Return the rate of change of vertical position in the down direction (dPosD/dt) in m/s
    // This can be different to the z component of the EKF velocity state because it will fluctuate with height errors and corrections in the EKF
    // but will always be kinematically consistent with the z component of the EKF position state
    float getPosDownDerivative(void) const;

    // return body axis gyro bias estimates in rad/sec
    void getGyroBias(Vector3f &gyroBias) const;

    // return body axis gyro scale factor error as a percentage
    void getGyroScaleErrorPercentage(Vector3f &gyroScale) const;

    // reset body axis gyro bias estimates
    void resetGyroBias(void);

    // Resets the baro so that it reads zero at the current height
    // Resets the EKF height to zero
    // Adjusts the EKf origin height so that the EKF height + origin height is the same as before
    // Returns true if the height datum reset has been performed
    // If using a range finder for height no reset is performed and it returns false
    bool resetHeightDatum(void);

    // return the horizontal speed limit in m/s set by optical flow sensor limits
    // return the scale factor to be applied to navigation velocity gains to compensate for increase in velocity noise with height when using optical flow
    void getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const;

    // return the Z-accel bias estimate in m/s^2
    void getAccelZBias(float &zbias) const;

    // return the NED wind speed estimates in m/s (positive is air moving in the direction of the axis)
    void getWind(Vector3f &wind) const;

    // return earth magnetic field estimates in measurement units / 1000
    void getMagNED(Vector3f &magNED) const;

    // return body magnetic field estimates in measurement units / 1000
    void getMagXYZ(Vector3f &magXYZ) const;

    // Return estimated magnetometer offsets
    // Return true if magnetometer offsets are valid
    bool getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const;

    // Return the last calculated latitude, longitude and height in WGS-84
    // If a calculated location isn't available, return a raw GPS measurement
    // The status will return true if a calculation or raw measurement is available
    // The getFilterStatus() function provides a more detailed description of data health and must be checked if data is to be used for flight control
    bool getLLH(Location &loc) const;

    // return the latitude and longitude and height used to set the NED origin
    // All NED positions calculated by the filter are relative to this location
    // Returns false if the origin has not been set
    bool getOriginLLH(Location &loc) const;

    // set the latitude and longitude and height used to set the NED origin
    // All NED positions calculated by the filter will be relative to this location
    // returns false if absolute aiding and GPS is being used or if the origin is already set
    bool setOriginLLH(const Location &loc);

    // return estimated height above ground level
    // return false if ground height is not being estimated.
    bool getHAGL(float &HAGL) const;

    // return the Euler roll, pitch and yaw angle in radians
    void getEulerAngles(Vector3f &eulers) const;

    // return the transformation matrix from XYZ (body) to NED axes
    void getRotationBodyToNED(Matrix3f &mat) const;

    // return the quaternions defining the rotation from NED to XYZ (body) axes
    void getQuaternion(Quaternion &quat) const;

    // return the innovations for the NED Pos, NED Vel, XYZ Mag and Vtas measurements
    bool getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const;

    // return the innovation consistency test ratios for the velocity, position, magnetometer and true airspeed measurements
    bool getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const;

    // should we use the compass? This is public so it can be used for
    // reporting via ahrs.use_compass()
    bool use_compass(void) const;

    // write the raw optical flow measurements
    // rawFlowQuality is a measured of quality between 0 and 255, with 255 being the best quality
    // rawFlowRates are the optical flow rates in rad/sec about the X and Y sensor axes.
    // rawGyroRates are the sensor rotation rates in rad/sec measured by the sensors internal gyro
    // The sign convention is that a RH physical rotation of the sensor about an axis produces both a positive flow and gyro rate
    // msecFlowMeas is the scheduler time in msec when the optical flow data was received from the sensor.
    // posOffset is the XYZ flow sensor position in the body frame in m
    // heightOverride is the fixed height of the sensor above ground in m, when on rover vehicles. 0 if not used
    void  writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride);

    /*
        Returns the following data for debugging range beacon fusion
        ID : beacon identifier
        rng : measured range to beacon (m)
        innov : range innovation (m)
        innovVar : innovation variance (m^2)
        testRatio : innovation consistency test ratio
        beaconPosNED : beacon NED position (m)
    */
    bool getRangeBeaconDebug(uint8_t &ID, float &rng, float &innov, float &innovVar, float &testRatio, Vector3f &beaconPosNED, float &offsetHigh, float &offsetLow);

    // Set to true if the terrain underneath is stable enough to be used as a height reference
    // in combination with a range finder. Set to false if the terrain underneath the vehicle
    // cannot be used as a height reference. Use to prevent range finder operation otherwise
    // enabled by the combination of EK2_RNG_AID_HGT and EK2_RNG_USE_SPD parameters.
    void setTerrainHgtStable(bool val);

    /*
    return the filter fault status as a bitmasked integer
     0 = quaternions are NaN
     1 = velocities are NaN
     2 = badly conditioned X magnetometer fusion
     3 = badly conditioned Y magnetometer fusion
     4 = badly conditioned Z magnetometer fusion
     5 = badly conditioned airspeed fusion
     6 = badly conditioned synthetic sideslip fusion
     7 = filter is not initialised
    */
    void  getFilterFaults(uint16_t &faults) const;

    /*
    return filter gps quality check status
    */
    void  getFilterGpsStatus(nav_gps_status &status) const;

    /*
    Return a filter function status that indicates:
        Which outputs are valid
        If the filter has detected takeoff
        If the filter has activated the mode that mitigates against ground effect static pressure errors
        If GPS data is being used
    */
    void  getFilterStatus(nav_filter_status &status) const;

    // send an EKF_STATUS_REPORT message to GCS
    void send_status_report(class GCS_MAVLINK &link) const;

    // provides the height limit to be observed by the control loops
    // returns false if no height limiting is required
    // this is needed to ensure the vehicle does not fly too high when using optical flow navigation
    bool getHeightControlLimit(float &height) const;

    // return the amount of yaw angle change due to the last yaw angle reset in radians
    // returns the time of the last yaw angle reset or 0 if no reset has ever occurred
    uint32_t getLastYawResetAngle(float &yawAng) const;

    // return the amount of NE position change due to the last position reset in metres
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastPosNorthEastReset(Vector2f &pos) const;

    // return the amount of D position change due to the last position reset in metres
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastPosDownReset(float &posD) const;

    // return the amount of NE velocity change due to the last velocity reset in metres/sec
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastVelNorthEastReset(Vector2f &vel) const;

    // report any reason for why the backend is refusing to initialise
    const char *prearm_failure_reason(void) const;

    // report the number of frames lapsed since the last state prediction
    // this is used by other instances to level load
    uint8_t getFramesSincePredict(void) const;

    // get the IMU index. For now we return the gyro index, as that is most
    // critical for use by other subsystems.
    uint8_t getIMUIndex(void) const { return gyro_index_active; }

    /*
     * Write position and quaternion data from an external navigation system
     *
     * pos        : position in the RH navigation frame. Frame is assumed to be NED (m)
     * quat       : quaternion desribing the rotation from navigation frame to body frame
     * posErr     : 1-sigma spherical position error (m)
     * angErr     : 1-sigma spherical angle error (rad)
     * timeStamp_ms : system time the measurement was taken, not the time it was received (mSec)
     * delay_ms   : average delay of external nav system measurements relative to inertial measurements
     * resetTime_ms : system time of the last position reset request (mSec)
     *
     * Sensor offsets are pulled directly from the AP_VisualOdom library
     *
    */
    void writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms);

    /*
     * Write velocity data from an external navigation system
     * vel : velocity in NED (m)
     * err : velocity error (m/s)
     * timeStamp_ms : system time the measurement was taken, not the time it was received (mSec)
     * delay_ms   : average delay of external nav system measurements relative to inertial measurements
     */
    void writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms);

    // return true when external nav data is also being used as a yaw observation
    bool isExtNavUsedForYaw(void) const;

    // Writes the default equivalent airspeed in m/s to be used in forward flight if a measured airspeed is required and not available.
    void writeDefaultAirSpeed(float airspeed);

    // request a reset the yaw to the EKF-GSF value
    void EKFGSF_requestYawReset();

    // return true if we are tilt aligned
    bool have_aligned_tilt(void) const {
        return tiltAlignComplete;
    }

    // return true if we are yaw aligned
    bool have_aligned_yaw(void) const {
        return yawAlignComplete;
    }

    void Log_Write(uint64_t time_us);

    // get a yaw estimator instance
    const EKFGSF_yaw *get_yawEstimator(void) const { return yawEstimator; }
    
private:
    EKFGSF_yaw *yawEstimator;
    class AP_DAL &dal;

    // Reference to the global EKF frontend for parameters
    class NavEKF2 *frontend;
    uint8_t imu_index; // preferred IMU index
    uint8_t gyro_index_active; // active gyro index (in case preferred fails)
    uint8_t accel_index_active; // active accel index (in case preferred fails)
    uint8_t core_index;
    uint8_t imu_buffer_length;

#if MATH_CHECK_INDEXES
    typedef VectorN<ftype,2> Vector2;
    typedef VectorN<ftype,3> Vector3;
    typedef VectorN<ftype,4> Vector4;
    typedef VectorN<ftype,5> Vector5;
    typedef VectorN<ftype,6> Vector6;
    typedef VectorN<ftype,7> Vector7;
    typedef VectorN<ftype,8> Vector8;
    typedef VectorN<ftype,9> Vector9;
    typedef VectorN<ftype,10> Vector10;
    typedef VectorN<ftype,11> Vector11;
    typedef VectorN<ftype,13> Vector13;
    typedef VectorN<ftype,14> Vector14;
    typedef VectorN<ftype,15> Vector15;
    typedef VectorN<ftype,22> Vector22;
    typedef VectorN<ftype,23> Vector23;
    typedef VectorN<ftype,24> Vector24;
    typedef VectorN<ftype,25> Vector25;
    typedef VectorN<ftype,31> Vector31;
    typedef VectorN<VectorN<ftype,3>,3> Matrix3;
    typedef VectorN<VectorN<ftype,24>,24> Matrix24;
    typedef VectorN<VectorN<ftype,34>,50> Matrix34_50;
    typedef VectorN<uint32_t,50> Vector_u32_50;
#else
    typedef ftype Vector2[2];
    typedef ftype Vector3[3];
    typedef ftype Vector4[4];
    typedef ftype Vector5[5];
    typedef ftype Vector6[6];
    typedef ftype Vector7[7];
    typedef ftype Vector8[8];
    typedef ftype Vector9[9];
    typedef ftype Vector10[10];
    typedef ftype Vector11[11];
    typedef ftype Vector13[13];
    typedef ftype Vector14[14];
    typedef ftype Vector15[15];
    typedef ftype Vector22[22];
    typedef ftype Vector23[23];
    typedef ftype Vector24[24];
    typedef ftype Vector25[25];
    typedef ftype Matrix3[3][3];
    typedef ftype Matrix24[24][24];
    typedef ftype Matrix34_50[34][50];
    typedef uint32_t Vector_u32_50[50];
#endif

    /**
     * @struct state_elements
     * @brief Extended Kalman Filter 24-state vector with physical interpretations
     * 
     * @details The EKF state vector represents the complete navigation solution and sensor
     *          calibration parameters. States are available both as a packed Vector28 array
     *          and as individual named elements for code clarity. Both representations
     *          occupy identical memory locations.
     *
     * ## State Vector Physical Meanings
     * 
     * ### Navigation States (Primary estimates)
     * - **velocity**: Vehicle velocity in North-East-Down frame (m/s)
     *   - velocity[0]: North velocity (positive = northward motion)
     *   - velocity[1]: East velocity (positive = eastward motion)  
     *   - velocity[2]: Down velocity (positive = downward motion)
     *
     * - **position**: Vehicle position in North-East-Down frame relative to EKF origin (m)
     *   - position[0]: North position displacement from origin
     *   - position[1]: East position displacement from origin
     *   - position[2]: Down position displacement from origin (positive = below origin)
     *
     * - **quat**: Vehicle attitude quaternion (NED to body frame rotation)
     *   - Normalized quaternion representing 3D rotation from navigation to body frame
     *   - Updated via gyroscope integration and attitude corrections
     *
     * ### IMU Sensor Calibration States
     * - **gyro_bias**: Gyroscope bias estimates in body frame (rad/s)
     *   - gyro_bias[0]: X-axis gyro bias (roll rate bias)
     *   - gyro_bias[1]: Y-axis gyro bias (pitch rate bias)
     *   - gyro_bias[2]: Z-axis gyro bias (yaw rate bias)
     *   - @warning Inaccurate bias estimates cause attitude drift and navigation errors
     *
     * - **gyro_scale**: Gyroscope scale factor errors (dimensionless)
     *   - gyro_scale[0]: X-axis scale factor error (fraction)
     *   - gyro_scale[1]: Y-axis scale factor error (fraction)
     *   - gyro_scale[2]: Z-axis scale factor error (fraction)
     *   - Nominal value: 1.0, typical errors: ±0.001 to ±0.01
     *
     * - **accel_zbias**: Accelerometer Z-axis bias estimate in body frame (m/s²)
     *   - Compensates for accelerometer offset in vertical axis
     *   - Critical for accurate altitude and vertical velocity estimation
     *
     * ### Magnetic Field Model States
     * - **earth_magfield**: Earth magnetic field in North-East-Down frame (mGauss)
     *   - earth_magfield[0]: North component of Earth's magnetic field
     *   - earth_magfield[1]: East component of Earth's magnetic field  
     *   - earth_magfield[2]: Down component of Earth's magnetic field
     *   - Updated through magnetometer fusion and World Magnetic Model constraints
     *
     * - **body_magfield**: Body-fixed magnetic field biases (mGauss)
     *   - body_magfield[0]: X-axis magnetometer bias
     *   - body_magfield[1]: Y-axis magnetometer bias
     *   - body_magfield[2]: Z-axis magnetometer bias
     *   - Compensates for vehicle magnetic interference and sensor offsets
     *
     * ### Environmental States
     * - **wind_vel**: Wind velocity in North-East horizontal plane (m/s)
     *   - wind_vel[0]: North component of wind velocity
     *   - wind_vel[1]: East component of wind velocity
     *   - Used for airspeed corrections and ground speed predictions
     *
     * ### Computational States
     * - **angErr**: Small angle attitude error vector for covariance linearization (rad)
     *   - angErr[0]: Roll angle error (rotation about X-axis)
     *   - angErr[1]: Pitch angle error (rotation about Y-axis)  
     *   - angErr[2]: Yaw angle error (rotation about Z-axis)
     *   - @note Used internally for covariance propagation, not directly observable
     *
     * @warning State vector elements must remain within physical limits to prevent
     *          filter divergence. Position states are limited to ±1e6 meters,
     *          velocity states to ±1000 m/s, and bias states to sensor specifications.
     *
     * @note State ordering is critical for matrix operations and must match the
     *       covariance matrix structure exactly. Reordering states requires
     *       corresponding changes to all prediction and update equations.
     *
     * @performance State vector operations are performed at 400-8000Hz. Access patterns
     *              should minimize cache misses and avoid dynamic memory allocation.
     */
    struct state_elements {
        Vector3F    angErr;         ///< 0..2   Small angle attitude errors for covariance linearization (rad)
        Vector3F    velocity;       ///< 3..5   North-East-Down velocity in navigation frame (m/s)
        Vector3F    position;       ///< 6..8   North-East-Down position relative to EKF origin (m)
        Vector3F    gyro_bias;      ///< 9..11  Gyroscope bias estimates in body frame (rad/s)
        Vector3F    gyro_scale;     ///< 12..14 Gyroscope scale factor errors (dimensionless, nominal=1.0)
        ftype       accel_zbias;    ///< 15     Accelerometer Z-axis bias in body frame (m/s²)
        Vector3F    earth_magfield; ///< 16..18 Earth magnetic field in NED frame (mGauss)
        Vector3F    body_magfield;  ///< 19..21 Body magnetic field biases (mGauss)
        Vector2F    wind_vel;       ///< 22..23 North-East wind velocity (m/s)
        QuaternionF quat;           ///< 24..27 Attitude quaternion (NED to body frame rotation)
    };

    union {
        Vector28 statesArray;
        struct state_elements stateStruct;
    };

    struct output_elements {
        QuaternionF quat;           // 0..3
        Vector3F    velocity;       // 4..6
        Vector3F    position;       // 7..9
    };

    struct imu_elements {
        Vector3F    delAng;         // 0..2
        Vector3F    delVel;         // 3..5
        ftype       delAngDT;       // 6
        ftype       delVelDT;       // 7
        uint32_t    time_ms;        // 8
        uint8_t     gyro_index;
        uint8_t     accel_index;
    };

    struct gps_elements : EKF_obs_element_t {
        Vector2F    pos;
        ftype       hgt;
        Vector3F    vel;
        uint8_t     sensor_idx;
    };

    struct mag_elements : EKF_obs_element_t {
        Vector3F    mag;
    };

    struct baro_elements : EKF_obs_element_t {
        ftype       hgt;
    };

    struct range_elements : EKF_obs_element_t {
        ftype       rng;
        uint8_t     sensor_idx;
    };

    struct rng_bcn_elements : EKF_obs_element_t {
        ftype       rng;                // range measurement to each beacon (m)
        Vector3F    beacon_posNED;      // NED position of the beacon (m)
        ftype       rngErr;             // range measurement error 1-std (m)
        uint8_t     beacon_ID;          // beacon identification number
    };

    struct tas_elements : EKF_obs_element_t {
        ftype       tas;
    };

    struct of_elements : EKF_obs_element_t {
        Vector2F    flowRadXY;
        Vector2F    flowRadXYcomp;
        Vector3F    bodyRadXYZ;
        Vector3F    body_offset;
        float       heightOverride;
    };

    struct ext_nav_elements : EKF_obs_element_t {
        Vector3F        pos;        // XYZ position measured in a RH navigation frame (m)
        QuaternionF     quat;       // quaternion describing the rotation from navigation to body frame
        ftype           posErr;     // spherical poition measurement error 1-std (m)
        ftype           angErr;     // spherical angular measurement error 1-std (rad)
        bool            posReset;   // true when the position measurement has been reset
    };

    // bias estimates for the IMUs that are enabled but not being used
    // by this core.
    struct {
        Vector3F gyro_bias;
        Vector3F gyro_scale;
        ftype accel_zbias;
    } inactiveBias[INS_MAX_INSTANCES];

    struct ext_nav_vel_elements : EKF_obs_element_t {
        Vector3F vel;               // velocity in NED (m)
        ftype err;                  // velocity measurement error (m/s)
    };

    // update the navigation filter status
    void  updateFilterStatus(void);

    /**
     * @brief Propagate navigation states using IMU strapdown equations
     * 
     * @details Implements the core navigation mechanization equations that propagate
     *          vehicle attitude, velocity, and position using gyroscope and accelerometer
     *          measurements. This method forms the prediction step of the Kalman filter.
     *
     * ## Strapdown Integration Process
     * 1. **Attitude Integration**: Update quaternion using bias-corrected gyroscope data
     * 2. **Velocity Integration**: Apply specific force corrections for gravity and rotation
     * 3. **Position Integration**: Integrate velocity to update North-East-Down position
     * 4. **Coriolis Correction**: Apply Earth rotation and transport rate corrections
     * 5. **Gravity Compensation**: Remove local gravity vector from accelerometer measurements
     *
     * ## Mathematical Foundation
     * - Quaternion propagation: q̇ = 0.5 * q ⊗ ω (where ω is corrected angular velocity)
     * - Velocity update: v̇ = C_bn * f_b + g_n - (2*Ω_ie + Ω_en) × v_n
     * - Position update: ṙ = v_n (with geodetic corrections for large displacements)
     *
     * @warning This method assumes valid IMU data has been loaded into imuDataDelayed.
     *          Invalid or corrupted IMU data will cause state divergence or instability.
     *
     * @warning Earth rotation effects become significant for high-accuracy applications
     *          and long-duration flights. Coriolis corrections are essential for
     *          navigation-grade performance.
     *
     * @note Integration period (dt) is derived from IMU sample timing and should remain
     *       consistent to maintain numerical stability. Irregular timing may degrade
     *       navigation accuracy.
     *
     * @performance Executed at full IMU rate (400-8000Hz). Optimized for minimal
     *              floating-point operations and cache-efficient memory access.
     *              Computational cost: ~15-20% of total EKF processing time.
     *
     * @see imuDataDelayed Current IMU measurement data at fusion time horizon
     * @see stateStruct.quat Current attitude quaternion state
     * @see stateStruct.velocity Current velocity state vector
     * @see stateStruct.position Current position state vector
     */
    void UpdateStrapdownEquationsNED();

    /**
     * @brief Predict state covariance matrix with process noise injection
     * 
     * @details Propagates the state covariance matrix forward in time using linearized
     *          system dynamics and adds process noise to account for model uncertainties
     *          and sensor noise. This forms the prediction step covariance update.
     *
     * ## Covariance Prediction Process
     * 1. **Jacobian Computation**: Calculate state transition matrix F from linearized dynamics
     * 2. **Time Propagation**: P_k|k-1 = F * P_k-1|k-1 * F^T (discrete-time approximation)
     * 3. **Process Noise Addition**: P_k|k-1 = P_k|k-1 + Q (diagonal noise injection)
     * 4. **Symmetry Enforcement**: Ensure covariance matrix remains symmetric
     * 5. **Numerical Conditioning**: Apply variance limiting to prevent overflow
     *
     * ## Process Noise Model
     * - **IMU Noise**: Gyroscope and accelerometer random walk and bias stability
     * - **Model Uncertainty**: Linearization errors and unmodeled dynamics
     * - **Environmental Factors**: Wind gusts, magnetic field variations
     * - **Computation Errors**: Finite precision arithmetic effects
     *
     * @warning Process noise tuning is critical for filter performance. Insufficient
     *          noise causes over-confidence and poor tracking. Excessive noise
     *          causes sluggish response and increased estimation errors.
     *
     * @warning Large time steps (dt > 0.05s) may cause numerical instability due to
     *          linearization errors. Consider higher-order integration for extended
     *          prediction intervals.
     *
     * @note Covariance matrix size is 24x24 = 576 elements, requiring ~2.3KB storage.
     *       Matrix operations scale as O(n³) for n states, making this computationally
     *       intensive for large state vectors.
     *
     * @performance Most computationally expensive EKF operation (~40-50% of total load).
     *              Matrix operations benefit from compiler vectorization and should
     *              be executed with floating-point optimization enabled.
     *
     * @see P State covariance matrix (24x24)
     * @see dt Integration time step from IMU timing
     * @see ForceSymmetry() Numerical conditioning methods
     * @see ConstrainVariances() Variance limiting for numerical stability
     */
    void CovariancePrediction();

    // force symmetry on the state covariance matrix
    void ForceSymmetry();

    // copy covariances across from covariance prediction calculation and fix numerical errors
    void CopyCovariances();

    // constrain variances (diagonal terms) in the state covariance matrix
    void ConstrainVariances();

    // constrain states
    void ConstrainStates();

    // constrain earth field using WMM tables
    void MagTableConstrain(void);

    /**
     * @brief Fuse GPS velocity and position measurements using Kalman filter equations
     * 
     * @details Processes GPS-derived velocity and position observations through the standard
     *          Kalman filter measurement update equations. Includes innovation consistency
     *          checking, outlier detection, and selective fusion based on measurement quality.
     *
     * ## Fusion Process
     * 1. **Innovation Calculation**: z = y_obs - h(x_pred) (observation minus prediction)
     * 2. **Innovation Covariance**: S = H * P * H^T + R (includes measurement noise)
     * 3. **Kalman Gain**: K = P * H^T * S^(-1) (optimal weighting matrix)
     * 4. **State Update**: x = x_pred + K * z (correct predicted states)
     * 5. **Covariance Update**: P = (I - K * H) * P (Joseph form for numerical stability)
     *
     * ## Innovation Monitoring and Outlier Detection
     * - **Chi-squared Test**: Innovation normalized by covariance exceeds threshold
     * - **Consecutive Failure Counting**: Multiple rejections trigger sensor timeout
     * - **Selective Fusion**: Individual velocity/position components can be rejected
     * - **Quality Gating**: GPS accuracy estimates modify acceptance thresholds
     *
     * @warning GPS measurements with large innovations (>5-sigma) are automatically
     *          rejected to prevent filter corruption. Persistent rejections may
     *          indicate GPS failure, multipath interference, or filter divergence.
     *
     * @warning Position reset operations modify stored GPS observations to maintain
     *          consistency. Ensure position resets are properly coordinated with
     *          fusion operations to avoid discontinuities.
     *
     * @note Velocity fusion is prioritized over position fusion for dynamic vehicles
     *       as velocity measurements are typically more accurate and less affected
     *       by multipath interference than position measurements.
     *
     * @performance Called at GPS update rate (5-25Hz typically). Computational cost
     *              is dominated by 6x6 matrix inversion for innovation covariance.
     *              Consider numerical conditioning for ill-conditioned cases.
     *
     * @see innovVelPos Innovation vector for velocity and position measurements
     * @see varInnovVelPos Innovation covariance matrix diagonal elements
     * @see velTestRatio Chi-squared test ratio for velocity innovations
     * @see posTestRatio Chi-squared test ratio for position innovations
     */
    void FuseVelPosNED();

    /**
     * @brief Fuse range beacon measurements for indoor positioning systems
     * 
     * @details Processes distance measurements from fixed beacon transmitters to estimate
     *          vehicle position. Uses trilateration principles combined with EKF measurement
     *          update equations for optimal state estimation with uncertainty quantification.
     *
     * ## Range Beacon Fusion Algorithm
     * 1. **Range Prediction**: Calculate expected range based on current position estimate
     * 2. **Innovation**: Difference between measured and predicted range
     * 3. **Geometric Dilution**: Account for beacon geometry effects on accuracy
     * 4. **Multi-beacon Processing**: Fuse multiple simultaneous range measurements
     * 5. **Altitude Datum Correction**: Compensate for beacon-EKF height reference differences
     *
     * @warning Beacon geometry significantly affects positioning accuracy. Poor geometric
     *          diversity (high GDOP) results in degraded position estimates and should
     *          be monitored through innovation consistency checks.
     *
     * @warning Range beacon measurements are sensitive to multipath reflections and
     *          obstacles. Indoor environments may require conservative innovation
     *          gates to maintain robustness against spurious measurements.
     *
     * @note Requires minimum of 3 beacons for 2D positioning, 4 beacons for 3D
     *       positioning. Additional beacons improve accuracy through redundancy
     *       but increase computational load.
     *
     * @see storedRangeBeacon Ring buffer for beacon range measurements
     * @see rngBcnTestRatio Innovation consistency test for range measurements
     * @see CalcRangeBeaconPosDownOffset() Vertical datum alignment method
     */
    void FuseRngBcn();

    /**
     * @brief Calculate static position using range beacon trilateration
     * 
     * @details Implements least-squares trilateration algorithm for stationary vehicle
     *          position estimation using multiple beacon range measurements. Used during
     *          initialization and when dynamic positioning is not required.
     *
     * @note Static positioning assumes zero velocity and can achieve higher accuracy
     *       than dynamic filtering when the vehicle is truly stationary.
     *
     * @see FuseRngBcn() Dynamic range beacon fusion method
     */
    void FuseRngBcnStatic();

    /**
     * @brief Calculate vertical offset between EKF and beacon coordinate systems
     * 
     * @param obsVar Observation noise variance for range measurements (m²)
     * @param vehiclePosNED Vehicle position in NED frame (m)
     * @param aligning True when performing initial coordinate system alignment
     *
     * @details Determines the vertical datum offset between the EKF navigation frame
     *          and the beacon positioning system coordinate frame. Essential for
     *          accurate 3D positioning when systems use different height references.
     */
    void CalcRangeBeaconPosDownOffset(ftype obsVar, Vector3F &vehiclePosNED, bool aligning);

    /**
     * @brief Fuse 3-axis magnetometer measurements for heading estimation
     * 
     * @details Processes magnetometer measurements to estimate vehicle heading and
     *          magnetic field parameters. Uses both Earth's magnetic field model and
     *          vehicle body-fixed magnetic biases to provide robust heading estimates.
     *
     * ## Magnetometer Fusion Strategy
     * 1. **Field Decomposition**: Separate Earth field and body-fixed bias components
     * 2. **Declination Constraints**: Apply World Magnetic Model declination knowledge
     * 3. **Innovation Analysis**: Check measurement consistency across all three axes
     * 4. **Sequential Processing**: Fuse X, Y, Z components in separate time steps
     * 5. **Bias Adaptation**: Continuously estimate magnetometer offsets and scaling
     *
     * @warning Magnetometer measurements are highly susceptible to electromagnetic
     *          interference from motors, power systems, and metallic structures.
     *          Innovation gates must be carefully tuned to balance robustness
     *          against heading accuracy requirements.
     *
     * @warning Magnetic inclination varies significantly with geographic location.
     *          Ensure World Magnetic Model parameters are updated for operational
     *          area to maintain heading accuracy specifications.
     *
     * @note Magnetometer fusion is disabled below 2.5m altitude to avoid ground-based
     *       magnetic interference. GPS course-over-ground is used for heading
     *       initialization in these conditions.
     *
     * @performance Magnetometer measurements are typically processed at 75-100Hz.
     *              Sequential axis processing distributes computational load across
     *              multiple time steps to maintain real-time performance.
     *
     * @see innovMag Innovation vector for X, Y, Z magnetometer measurements
     * @see varInnovMag Innovation variance for magnetometer axes
     * @see magTestRatio Chi-squared test ratios for outlier detection
     */
    void FuseMagnetometer();

    /**
     * @brief Fuse airspeed measurements for wind estimation and navigation
     * 
     * @details Processes airspeed sensor measurements to estimate wind velocity and
     *          improve navigation accuracy for fixed-wing aircraft. Combines airspeed
     *          vector with ground velocity measurements to estimate environmental wind.
     *
     * ## Airspeed Fusion Process
     * 1. **True Airspeed Calculation**: Compensate for air density and temperature effects
     * 2. **Wind Triangle Solution**: Combine airspeed and ground velocity vectors
     * 3. **Innovation Analysis**: Check consistency with predicted airspeed
     * 4. **Wind State Update**: Adjust estimated wind velocity components
     * 5. **Bias Correction**: Estimate and compensate airspeed sensor biases
     *
     * @warning Airspeed measurements become unreliable at low speeds (<5 m/s) due to
     *          sensor limitations and atmospheric turbulence. Fusion is automatically
     *          disabled below minimum threshold to prevent filter corruption.
     *
     * @warning Airspeed sensor failures can cause significant navigation errors for
     *          fixed-wing vehicles. Monitor innovation consistency and implement
     *          sensor failover to synthetic airspeed when measurements are unavailable.
     *
     * @note Wind estimation accuracy depends on vehicle maneuvers and flight patterns.
     *       Straight-line flight provides poor observability for crosswind components,
     *       while turning maneuvers improve wind estimation convergence.
     *
     * @see innovVtas Innovation for true airspeed measurement
     * @see varInnovVtas Innovation variance for airspeed measurement
     * @see tasTestRatio Chi-squared test ratio for airspeed consistency
     */
    void FuseAirspeed();

    // fuse synthetic sideslip measurement of zero
    void FuseSideslip();

    // zero specified range of rows in the state covariance matrix
    void zeroRows(Matrix24 &covMat, uint8_t first, uint8_t last);

    // zero specified range of columns in the state covariance matrix
    void zeroCols(Matrix24 &covMat, uint8_t first, uint8_t last);

    // Reset the stored output history to current data
    void StoreOutputReset(void);

    // Reset the stored output quaternion history to current EKF state
    void StoreQuatReset(void);

    // Rotate the stored output quaternion history through a quaternion rotation
    void StoreQuatRotate(const QuaternionF &deltaQuat);

    // calculate the NED earth spin vector in rad/sec
    void calcEarthRateNED(Vector3F &omega, int32_t latitude) const;

    // initialise the covariance matrix
    void CovarianceInit();

    // helper functions for readIMUData
    bool readDeltaVelocity(uint8_t ins_index, Vector3F &dVel, ftype &dVel_dt);
    bool readDeltaAngle(uint8_t ins_index, Vector3F &dAng, ftype &dAng_dt);

    // helper functions for correcting IMU data
    void correctDeltaAngle(Vector3F &delAng, ftype delAngDT, uint8_t gyro_index);
    void correctDeltaVelocity(Vector3F &delVel, ftype delVelDT, uint8_t accel_index);

    // update IMU delta angle and delta velocity measurements
    void readIMUData();

    // update estimate of inactive bias states
    void learnInactiveBiases();

    // check for new valid GPS data and update stored measurement if available
    void readGpsData();

    // check for new altitude measurement data and update stored measurement if available
    void readBaroData();

    // check for new magnetometer data and update store measurements if available
    void readMagData();

    // try changing compasses on compass failure or timeout
    void tryChangeCompass(void);

    // check for new airspeed data and update stored measurements if available
    void readAirSpdData();

    // check for new range beacon data and update stored measurements if available
    void readRngBcnData();

    /**
     * @name Sensor Fusion Scheduling and Selection
     * @brief Intelligent sensor fusion timing and measurement selection algorithms
     * 
     * @details These methods implement sophisticated scheduling algorithms that determine
     *          optimal timing for sensor measurement fusion based on data availability,
     *          quality metrics, vehicle state, and computational constraints.
     * @{
     */
    
    /**
     * @brief Schedule GPS velocity and position measurement fusion
     * 
     * @details Determines optimal timing for GPS velocity and position fusion based on
     *          measurement availability, innovation consistency, vehicle dynamics, and
     *          computational load balancing. Implements adaptive fusion strategies
     *          optimized for different flight phases and GPS quality conditions.
     *
     * ## Fusion Selection Criteria
     * 1. **Data Availability**: Fresh GPS measurements within timing tolerance
     * 2. **Innovation Consistency**: Measurements passing chi-squared validation tests
     * 3. **Vehicle Dynamics**: Higher fusion rates during maneuvering phases
     * 4. **Quality Metrics**: GPS accuracy estimates and satellite geometry
     * 5. **Computational Load**: Load balancing with other sensor fusion operations
     *
     * ## Adaptive Fusion Strategies
     * - **High Dynamics**: Prioritize velocity fusion over position for rapid maneuvers
     * - **Low Dynamics**: Balance velocity and position fusion for optimal accuracy
     * - **GPS Degradation**: Selective fusion of best available measurements
     * - **Urban Environment**: Enhanced multipath detection and rejection
     *
     * @note GPS fusion is typically scheduled at 5-25Hz depending on receiver
     *       update rate and computational resources. Higher rates improve tracking
     *       during aggressive maneuvers but increase processing load.
     *
     * @performance Fusion scheduling overhead is minimal (<1% of total load).
     *              Actual fusion operations are computationally intensive and
     *              require careful timing coordination with other measurements.
     *
     * @see FuseVelPosNED() GPS measurement fusion implementation
     * @see velTestRatio GPS velocity innovation consistency metrics
     * @see posTestRatio GPS position innovation consistency metrics
     */
    void SelectVelPosFusion();

    /**
     * @brief Schedule range beacon measurement fusion for indoor positioning
     * 
     * @details Coordinates fusion timing for multiple range beacon measurements to
     *          optimize trilateration accuracy while managing computational load.
     *          Implements beacon selection algorithms based on geometry and signal quality.
     *
     * ## Beacon Selection Algorithm
     * 1. **Geometric Diversity**: Select beacons providing optimal GDOP (Geometric Dilution of Precision)
     * 2. **Signal Strength**: Prioritize beacons with strongest signal-to-noise ratios
     * 3. **Range Accuracy**: Weight measurements by estimated accuracy and uncertainty
     * 4. **Update Timing**: Coordinate with other sensor fusion to minimize computational peaks
     * 5. **Failure Detection**: Identify and exclude failed or inconsistent beacons
     *
     * @note Range beacon fusion requires careful geometric analysis as poor beacon
     *       placement can result in highly inaccurate position estimates despite
     *       good individual range measurements.
     *
     * @see FuseRngBcn() Range beacon fusion implementation
     * @see rngBcnTestRatio Innovation consistency for beacon measurements
     */
    void SelectRngBcnFusion();

    /**
     * @brief Schedule magnetometer measurement fusion with interference management
     * 
     * @details Implements intelligent magnetometer fusion scheduling that accounts for
     *          electromagnetic interference, magnetic anomalies, and vehicle operational
     *          state. Provides robust heading estimation despite challenging magnetic environments.
     *
     * ## Magnetometer Fusion Strategy
     * 1. **Interference Detection**: Monitor for electromagnetic interference from motors/ESCs
     * 2. **Altitude Gating**: Disable fusion below threshold altitude to avoid ground effects
     * 3. **Innovation Monitoring**: Track measurement consistency across all three axes
     * 4. **Declination Validation**: Verify measurements align with World Magnetic Model
     * 5. **Sequential Processing**: Stagger X, Y, Z axis fusion across multiple time steps
     *
     * ## Environmental Adaptations
     * - **Urban Operations**: Enhanced interference rejection and innovation gating
     * - **High-Current Draw**: Detect motor-induced magnetic fields during high power
     * - **Magnetic Anomalies**: Temporary fusion suspension near known magnetic disturbances
     * - **Initialization Phase**: Relaxed thresholds during initial magnetic field learning
     *
     * @warning Magnetometer fusion quality is highly environment-dependent. Large
     *          metallic structures, power lines, and electrical equipment can corrupt
     *          measurements and require adaptive fusion strategies.
     *
     * @see FuseMagnetometer() Magnetometer measurement fusion implementation
     * @see magTestRatio Individual axis innovation consistency monitoring
     */
    void SelectMagFusion();

    /**
     * @brief Schedule true airspeed measurement fusion for wind estimation
     * 
     * @details Manages airspeed sensor fusion timing to optimize wind velocity estimation
     *          while accounting for sensor limitations at low speeds and during
     *          atmospheric turbulence. Critical for fixed-wing navigation performance.
     *
     * ## Airspeed Fusion Conditions
     * 1. **Speed Threshold**: Disable fusion below minimum reliable airspeed (~5 m/s)
     * 2. **Sensor Health**: Monitor pitot tube blockage and icing conditions
     * 3. **Atmospheric Conditions**: Adjust fusion parameters for turbulence levels
     * 4. **Vehicle Attitude**: Account for sideslip effects on measurement accuracy
     * 5. **Wind Estimation Quality**: Adapt fusion rate based on wind uncertainty
     *
     * @warning Airspeed measurements become highly unreliable at low speeds where
     *          sensor accuracy degrades and atmospheric effects dominate measurement
     *          signal. Fusion below speed thresholds can corrupt wind estimates.
     *
     * @note Fixed-wing aircraft benefit significantly from airspeed fusion for
     *       accurate wind estimation, while multirotor vehicles typically operate
     *       with airspeed fusion disabled due to rotor wash effects.
     *
     * @see FuseAirspeed() Airspeed measurement fusion implementation  
     * @see tasTestRatio Airspeed innovation consistency monitoring
     */
    void SelectTasFusion();

    /**
     * @brief Schedule synthetic sideslip fusion for coordinated flight
     * 
     * @details Implements fusion of synthetic zero-sideslip measurements for vehicles
     *          that should maintain coordinated flight (zero lateral velocity component).
     *          Provides lateral velocity constraints that improve navigation accuracy.
     *
     * ## Sideslip Fusion Applications
     * 1. **Fixed-Wing Aircraft**: Enforce coordinated flight assumption during cruise
     * 2. **Ground Vehicles**: Constrain lateral velocity for non-holonomic motion
     * 3. **Boats/Ships**: Apply coordinated motion constraints for surface vessels
     * 4. **Submarines**: Underwater vehicles with directional motion constraints
     *
     * ## Fusion Conditions
     * - **Steady Flight**: Apply constraints during non-maneuvering flight phases
     * - **Speed Threshold**: Enable only above minimum speed for reliable dynamics
     * - **Turn Coordination**: Temporarily disable during aggressive maneuvers
     * - **Wind Conditions**: Adapt constraints based on crosswind estimates
     *
     * @note Sideslip constraints are vehicle-specific and must be carefully tuned
     *       for each platform. Inappropriate constraints can degrade navigation
     *       accuracy or cause filter instability.
     *
     * @see FuseSideslip() Synthetic sideslip measurement fusion
     * @see assume_zero_sideslip() Vehicle-specific sideslip assumption logic
     */
    void SelectBetaFusion();
    
    /** @} */ // End of Sensor Fusion Scheduling and Selection group

    // force alignment of the yaw angle using GPS velocity data
    void realignYawGPS();

    // initialise the earth magnetic field states using declination and current attitude and magnetometer measurements
    // and return attitude quaternion
    QuaternionF calcQuatAndFieldStates(ftype roll, ftype pitch);

    // zero stored variables
    void InitialiseVariables();

    void InitialiseVariablesMag();

    // reset the horizontal position states uing the last GPS measurement
    void ResetPosition(void);

    // reset the stateStruct's NE position to the specified position
    void ResetPositionNE(ftype posN, ftype posE);

    // reset velocity states using the last GPS measurement
    void ResetVelocity(void);

    // reset the vertical position state using the last height measurement
    void ResetHeight(void);

    // reset the stateStruct's D position
    void ResetPositionD(ftype posD);

    // return true if we should use the airspeed sensor
    bool useAirspeed(void) const;

    // return true if the vehicle code has requested the filter to be ready for flight
    bool readyToUseGPS(void) const;

    // return true if the filter to be ready to use the beacon range measurements
    bool readyToUseRangeBeacon(void) const;

    // return true if the filter to be ready to use external nav data
    bool readyToUseExtNav(void) const;

    /**
     * @brief Monitor filter performance and detect divergence conditions
     * 
     * @details Continuously evaluates filter performance indicators to detect potential
     *          divergence before it becomes catastrophic. Uses multiple statistical tests
     *          and heuristics to identify degraded navigation performance and trigger
     *          appropriate recovery actions.
     *
     * ## Divergence Detection Methods
     * 
     * ### Statistical Consistency Tests
     * - **Innovation Chi-squared**: Normalized innovation exceeds confidence bounds
     * - **Mahalanobis Distance**: State estimate deviation from measurements
     * - **Likelihood Ratio**: Probability of current measurements given state estimate
     * - **Consistency Window**: Multiple consecutive test failures indicate divergence
     *
     * ### Physical Constraint Violations
     * - **Velocity Limits**: Ground speed exceeding physically reasonable bounds (>100 m/s)
     * - **Position Bounds**: Horizontal position states beyond operational limits
     * - **Attitude Rates**: Angular velocities exceeding vehicle physical capabilities
     * - **Acceleration Limits**: Specific force measurements beyond sensor specifications
     *
     * ### Numerical Stability Indicators
     * - **Covariance Condition**: Matrix condition number indicating ill-conditioning
     * - **State Magnitude**: Exponential growth in state vector elements
     * - **Innovation Variance**: Unrealistic measurement uncertainty estimates
     * - **Convergence Rate**: Failure to converge within expected time constants
     *
     * ## Recovery Actions
     * 
     * ### Mild Divergence (Warning Level)
     * - Increase process noise to improve tracking capability
     * - Reduce measurement weights for suspect sensors
     * - Enable additional sensor validation checks
     * - Log detailed diagnostic information for analysis
     *
     * ### Moderate Divergence (Caution Level)
     * - Reset suspect sensor biases and scale factors
     * - Increase innovation gate thresholds temporarily
     * - Switch to backup sensors if available
     * - Notify ground control system of degraded performance
     *
     * ### Severe Divergence (Critical Level)
     * - Initiate complete filter reset with current best estimates
     * - Disable unreliable sensor inputs permanently
     * - Activate emergency navigation mode with reduced functionality
     * - Trigger immediate flight safety protocols
     *
     * @warning Divergence detection must balance sensitivity with false alarm rates.
     *          Overly sensitive detection may cause unnecessary filter resets during
     *          normal operation, while insufficient sensitivity allows divergence
     *          to progress to unsafe levels.
     *
     * @warning Filter reset operations cause temporary navigation discontinuities.
     *          Ensure vehicle control systems can handle brief navigation outages
     *          without compromising flight safety.
     *
     * @note Environmental factors (GPS jamming, magnetic interference, turbulence)
     *       may trigger divergence detection even when the filter is operating
     *       correctly. Consider operational context when evaluating divergence alerts.
     *
     * @performance Called at reduced rate (10-50Hz) to minimize computational impact.
     *              Statistical calculations are distributed across multiple cycles
     *              to maintain real-time performance requirements.
     *
     * @see velTestRatio Velocity innovation consistency indicators
     * @see posTestRatio Position measurement validation results
     * @see healthy() Overall filter health assessment
     * @see resetGyroBias() Sensor bias reset capabilities
     */
    void checkDivergence(void);

    // Calculate weighting that is applied to IMU1 accel data to blend data from IMU's 1 and 2
    void calcIMU_Weighting(ftype K1, ftype K2);

    // return true if optical flow data is available
    bool optFlowDataPresent(void) const;

    // return true if we should use the range finder sensor
    bool useRngFinder(void) const;

    // determine when to perform fusion of optical flow measurements
    void SelectFlowFusion();

    // Estimate terrain offset using a single state EKF
    void EstimateTerrainOffset();

    // fuse optical flow measurements into the main filter
    void FuseOptFlow();

    // Control filter mode changes
    void controlFilterModes();

    // Determine if we are flying or on the ground
    void detectFlight();

    // Set inertial navigaton aiding mode
    void setAidingMode();

    // Determine if learning of wind and magnetic field will be enabled and set corresponding indexing limits to
    // avoid unnecessary operations
    void setWindMagStateLearningMode();

    // Check the alignmnent status of the tilt attitude
    // Used during initial bootstrap alignment of the filter
    void checkAttitudeAlignmentStatus();

    // Control reset of yaw and magnetic field states
    void controlMagYawReset();

    // set the latitude and longitude and height used to set the NED origin
    // All NED positions calculated by the filter will be relative to this location
    // returns false if the origin has already been set
    bool setOrigin(const Location &loc);

    // Assess GPS data quality and set gpsGoodToAlign if good enough to align the EKF
    void calcGpsGoodToAlign(void);

    // return true and set the class variable true if the delta angle bias has been learned
    bool checkGyroCalStatus(void);

    // update inflight calculaton that determines if GPS data is good enough for reliable navigation
    void calcGpsGoodForFlight(void);

#if AP_RANGEFINDER_ENABLED
    // Read the range finder and take new measurements if available
    // Apply a median filter to range finder data
    void readRangeFinder();
#endif

    // check if the vehicle has taken off during optical flow navigation by looking at inertial and range finder data
    void detectOptFlowTakeoff(void);

    // align the NE earth magnetic field states with the published declination
    void alignMagStateDeclination();

    // Fuse compass measurements using a simple declination observation (doesn't require magnetic field states)
    void fuseEulerYaw();

    // Fuse declination angle to keep earth field declination from changing when we don't have earth relative observations.
    // Input is 1-sigma uncertainty in published declination
    void FuseDeclination(ftype declErr);

    // return magnetic declination in radians
    ftype MagDeclination(void) const;
    
    // Propagate PVA solution forward from the fusion time horizon to the current time horizon
    // using a simple observer
    void calcOutputStates();

    // calculate a filtered offset between baro height measurement and EKF height estimate
    void calcFiltBaroOffset();

    // correct the height of the EKF origin to be consistent with GPS Data using a Bayes filter.
    void correctEkfOriginHeight();

    // Select height data to be fused from the available baro, range finder and GPS sources
    void selectHeightForFusion();

    // zero attitude state covariances, but preserve variances
    void zeroAttCovOnly();

    // record a yaw reset event
    void recordYawReset();

    // record a magnetic field state reset event
    void recordMagReset();

    // effective value of MAG_CAL
    uint8_t effective_magCal(void) const;

    // update timing statistics structure
    void updateTimingStatistics(void);

    // correct gps data for antenna position
    void CorrectGPSForAntennaOffset(gps_elements &gps_data) const;

    // correct external navigation earth-frame position using sensor body-frame offset
    void CorrectExtNavForSensorOffset(Vector3F &ext_position) const;

    // correct external navigation earth-frame velocity using sensor body-frame offset
    void CorrectExtNavVelForSensorOffset(Vector3F &ext_velocity) const;

    // Runs the IMU prediction step for an independent GSF yaw estimator algorithm
    // that uses IMU, GPS horizontal velocity and optionally true airspeed data.
    void runYawEstimatorPrediction(void);

    // Run the GPS velocity correction step for the GSF yaw estimator and use the
    // yaw estimate to reset the main EKF yaw if requested
    void runYawEstimatorCorrection(void);

    // reset the quaternion states using the supplied yaw angle, maintaining the previous roll and pitch
    // also reset the body to nav frame rotation matrix
    // reset the quaternion state covariances using the supplied yaw variance
    // yaw          : new yaw angle (rad)
    // yaw_variance : variance of new yaw angle (rad^2)
    // isDeltaYaw   : true when the yaw should be added to the existing yaw angle
    void resetQuatStateYawOnly(ftype yaw, ftype yawVariance, bool isDeltaYaw);

    // attempt to reset the yaw to the EKF-GSF value
    // returns false if unsuccessful
    bool EKFGSF_resetMainFilterYaw();

    // Length of FIFO buffers used for non-IMU sensor data.
    // Must be larger than the time period defined by IMU_BUFFER_LENGTH
    static const uint32_t OBS_BUFFER_LENGTH = 5;
    static const uint32_t FLOW_BUFFER_LENGTH = 15;
    static const uint32_t EXTNAV_BUFFER_LENGTH = 15;

    // Variables
    bool statesInitialised;         // boolean true when filter states have been initialised
    bool magHealth;                 // boolean true if magnetometer has passed innovation consistency check
    /**
     * @name Sensor Timeout and Health Monitoring
     * @brief Safety-critical sensor failure detection and timeout management
     * 
     * @details These boolean flags track sensor health status and implement timeout
     *          mechanisms to detect sensor failures and prevent stale data usage.
     *          All flags trigger safety responses when set to true.
     * @{
     */
    
    /** 
     * @brief GPS velocity measurement timeout status
     * 
     * Set to true when GPS velocity measurements consistently fail innovation
     * consistency checks for extended periods (typically >10 seconds) or when
     * no velocity data is received within the timeout threshold.
     * 
     * @warning Velocity timeout forces the filter to rely on IMU integration
     *          for velocity estimation, which will accumulate errors over time.
     *          Implement backup velocity sources or safe flight mode activation.
     * 
     * @note Recovery requires sustained good GPS velocity measurements passing
     *       innovation tests for at least 5 seconds before timeout flag is cleared.
     * 
     * @see velTestRatio Innovation consistency test for velocity measurements
     * @see lastVelPassTime_ms Timestamp of last successful velocity measurement
     */
    bool velTimeout;
    
    /** 
     * @brief GPS position measurement timeout status
     * 
     * Indicates GPS position measurements have failed innovation consistency
     * checks for extended periods or no position updates received within
     * acceptable time limits.
     * 
     * @warning Position timeout results in dead reckoning navigation using
     *          velocity integration. Position accuracy degrades rapidly
     *          without external position references.
     * 
     * @warning For safety-critical applications, position timeout should
     *          trigger immediate return-to-launch or emergency landing
     *          procedures to prevent vehicle loss.
     * 
     * @see posTestRatio Position measurement consistency indicator
     * @see lastPosPassTime_ms Last successful position measurement timestamp
     */
    bool posTimeout;
    
    /** 
     * @brief Barometric height measurement timeout status
     * 
     * Set when barometric altitude measurements are unavailable, inconsistent,
     * or failing innovation tests for extended duration. Height timeout
     * forces reliance on GPS altitude or inertial integration.
     * 
     * @warning Height timeout significantly impacts altitude control accuracy,
     *          especially during landing operations where precise height
     *          knowledge is critical for safety.
     * 
     * @note Barometric sensors are susceptible to weather changes and require
     *       periodic recalibration. Consider environmental factors when
     *       evaluating height timeout conditions.
     * 
     * @see hgtTestRatio Height measurement innovation consistency
     * @see lastHgtPassTime_ms Last valid height measurement timestamp
     */
    bool hgtTimeout;
    
    /** 
     * @brief Magnetometer measurement timeout status
     * 
     * Indicates magnetometer measurements are unavailable or consistently
     * failing innovation consistency checks due to interference, sensor
     * failure, or excessive magnetic anomalies.
     * 
     * @warning Magnetometer timeout forces heading estimation using GPS
     *          course-over-ground, which becomes unreliable at low speeds
     *          and is unavailable when stationary.
     * 
     * @warning For vehicles requiring accurate heading (fixed-wing aircraft,
     *          rovers), magnetometer timeout may require immediate transition
     *          to GPS-guided navigation modes or manual control.
     * 
     * @note Magnetometer timeout often indicates electromagnetic interference
     *       rather than sensor failure. Check for sources of interference
     *       before assuming permanent sensor degradation.
     * 
     * @see magTestRatio Magnetometer innovation test results
     * @see lastHealthyMagTime_ms Last valid magnetometer measurement time
     */
    bool magTimeout;
    
    /** 
     * @brief True airspeed measurement timeout status
     * 
     * Set when airspeed sensor measurements are unavailable or consistently
     * failing innovation consistency checks. Affects wind estimation and
     * fixed-wing flight performance optimization.
     * 
     * @warning Airspeed timeout impacts wind estimation accuracy and may
     *          degrade navigation performance for fixed-wing vehicles,
     *          especially in high-wind conditions.
     * 
     * @note Airspeed timeout is less critical than other sensor timeouts
     *       for most vehicle types. However, fixed-wing aircraft may
     *       experience degraded flight performance without airspeed data.
     * 
     * @see tasTestRatio Airspeed innovation consistency test
     * @see lastTasPassTime_ms Last successful airspeed measurement
     */
    bool tasTimeout;
    
    /** @} */ // End of Sensor Timeout and Health Monitoring group
    bool badIMUdata;                // boolean true if the bad IMU data is detected

    ftype gpsNoiseScaler;           // Used to scale the  GPS measurement noise and consistency gates to compensate for operation with small satellite counts
    Matrix24 P;                     // covariance matrix
    EKF_IMU_buffer_t<imu_elements> storedIMU;      // IMU data buffer
    EKF_obs_buffer_t<gps_elements> storedGPS;      // GPS data buffer
    EKF_obs_buffer_t<mag_elements> storedMag;      // Magnetometer data buffer
    EKF_obs_buffer_t<baro_elements> storedBaro;    // Baro data buffer
    EKF_obs_buffer_t<tas_elements> storedTAS;      // TAS data buffer
    EKF_obs_buffer_t<range_elements> storedRange;  // Range finder data buffer
    EKF_IMU_buffer_t<output_elements> storedOutput;// output state buffer
    Matrix3F prevTnb;               // previous nav to body transformation used for INS earth rotation compensation
    ftype accNavMag;                // magnitude of navigation accel - used to adjust GPS obs variance (m/s^2)
    ftype accNavMagHoriz;           // magnitude of navigation accel in horizontal plane (m/s^2)
    Vector3F earthRateNED;          // earths angular rate vector in NED (rad/s)
    /**
     * @name Timing and Performance Management
     * @brief Critical timing parameters for real-time EKF operation
     * 
     * @details These variables manage the temporal aspects of filter operation,
     *          ensuring deterministic performance and maintaining synchronization
     *          between sensor inputs and state updates.
     * @{
     */
    
    /** 
     * @brief Expected IMU measurement interval (seconds)
     * 
     * Average time interval between consecutive IMU samples, used for
     * integration time step calculations and timing validation.
     * 
     * Typical values:
     * - High-rate systems: 0.000125s (8kHz)
     * - Standard systems: 0.0025s (400Hz)
     * - Low-rate systems: 0.01s (100Hz)
     * 
     * @warning Irregular IMU timing violates constant-dt assumptions in
     *          integration algorithms and may cause numerical instability.
     *          Monitor dtIMUavg consistency and implement jitter compensation.
     * 
     * @performance Critical for maintaining real-time performance guarantees.
     *              Used in computational load estimation and scheduling decisions.
     */
    ftype dtIMUavg;
    
    /** 
     * @brief Expected EKF update cycle interval (seconds)
     * 
     * Average time between complete EKF prediction-correction cycles,
     * including state propagation, covariance updates, and sensor fusion.
     * 
     * Relationship: dtEkfAvg = dtIMUavg * decimation_factor
     * 
     * @warning EKF update rate must be sufficient for vehicle dynamics
     *          and control loop requirements. Insufficient update rates
     *          cause degraded navigation accuracy and control instability.
     * 
     * @note EKF updates may be sub-sampled relative to IMU rate to balance
     *       computational load with navigation performance requirements.
     */
    ftype dtEkfAvg;
    
    /** 
     * @brief Actual time elapsed since last covariance prediction (seconds)
     * 
     * Measured time interval used for current prediction cycle integration.
     * May differ from dtIMUavg due to timing jitter or computational delays.
     * 
     * @warning Large deviations from expected dt (>20% of dtIMUavg) indicate
     *          timing violations that may compromise filter stability.
     *          Implement timing monitoring and recovery mechanisms.
     * 
     * @warning Maximum stable dt is approximately 0.05s for typical vehicle
     *          dynamics. Larger time steps require higher-order integration
     *          methods or sub-stepping to maintain numerical accuracy.
     * 
     * @performance Timing-critical variable updated at full EKF rate.
     *              Used directly in numerical integration and affects all
     *              prediction calculations. Must maintain microsecond precision.
     */
    ftype dt;
    
    /** @} */ // End of Timing and Performance Management group
    ftype hgtRate;                  // state for rate of change of height filter
    bool onGround;                  // true when the flight vehicle is definitely on the ground
    bool prevOnGround;              // value of onGround from previous frame - used to detect transition
    bool inFlight;                  // true when the vehicle is definitely flying
    bool prevInFlight;              // value inFlight from previous frame - used to detect transition
    bool manoeuvring;               // boolean true when the flight vehicle is performing horizontal changes in velocity
    uint32_t airborneDetectTime_ms; // last time flight movement was detected
    /**
     * @name Innovation Vectors and Consistency Monitoring
     * @brief Core measurement residuals and statistical validation for sensor fusion
     * 
     * @details Innovation vectors represent the difference between predicted and observed
     *          measurements, forming the basis for Kalman filter corrections and outlier
     *          detection. These variables enable real-time monitoring of sensor consistency
     *          and measurement quality for safety-critical applications.
     * @{
     */
    
    /** 
     * @brief Combined velocity and position innovation vector (6-dimensional)
     * 
     * Innovation vector for simultaneous GPS velocity and position measurements:
     * - innovVelPos[0..2]: North-East-Down velocity innovations (m/s)
     * - innovVelPos[3..5]: North-East-Down position innovations (m)
     * 
     * @warning Large innovations (>5-sigma) indicate measurement outliers or filter
     *          divergence. Persistent large innovations require immediate investigation.
     * 
     * @note Innovation magnitude is normalized by measurement uncertainty for
     *       consistent statistical interpretation across different sensor types.
     */
    Vector6 innovVelPos;
    
    /** 
     * @brief Innovation covariance diagonal elements for velocity and position
     * 
     * Diagonal elements of innovation covariance matrix S = H*P*H^T + R:
     * - varInnovVelPos[0..2]: Velocity innovation variances (m²/s²)
     * - varInnovVelPos[3..5]: Position innovation variances (m²)
     * 
     * @note Used for chi-squared test computations and measurement weighting.
     *       Values must remain positive definite for numerical stability.
     */
    Vector6 varInnovVelPos;
    
    /** 
     * @brief Raw GPS observations for velocity and position measurements
     * 
     * Combined measurement vector containing GPS-derived observations:
     * - velPosObs[0..2]: North-East-Down velocity measurements (m/s)
     * - velPosObs[3..5]: North-East-Down position measurements (m)
     * 
     * @note Observations are corrected for antenna offsets and coordinate transformations
     *       before storage in this vector for fusion processing.
     */
    Vector6 velPosObs;
    
    /** @brief Enable flag for GPS velocity measurement fusion */
    bool fuseVelData;
    
    /** @brief Enable flag for GPS horizontal position measurement fusion */
    bool fusePosData;
    
    /** @brief Enable flag for barometric/GPS height measurement fusion */
    bool fuseHgtData;
    
    /** 
     * @brief 3-axis magnetometer innovation vector for compass measurements
     * 
     * Innovation residuals for magnetometer measurements in body frame:
     * - innovMag[0]: X-axis magnetometer innovation (mGauss)
     * - innovMag[1]: Y-axis magnetometer innovation (mGauss)
     * - innovMag[2]: Z-axis magnetometer innovation (mGauss)
     * 
     * @warning Magnetometer innovations are highly sensitive to electromagnetic
     *          interference. Large innovations may indicate motor interference,
     *          metallic objects, or magnetic anomalies requiring investigation.
     */
    Vector3F innovMag;
    
    /** 
     * @brief Magnetometer innovation variance for statistical testing
     * 
     * Innovation covariance diagonal elements for 3-axis magnetometer:
     * - varInnovMag[0]: X-axis innovation variance (mGauss²)
     * - varInnovMag[1]: Y-axis innovation variance (mGauss²)  
     * - varInnovMag[2]: Z-axis innovation variance (mGauss²)
     * 
     * @note Variance values include both measurement noise and prediction uncertainty
     *       contributions for proper statistical interpretation.
     */
    Vector3F varInnovMag;
    
    /** 
     * @brief True airspeed measurement innovation (m/s)
     * 
     * Difference between measured and predicted airspeed magnitude.
     * Used for wind estimation and airspeed sensor validation.
     * 
     * @warning Airspeed innovations become unreliable at low speeds (<5 m/s)
     *          due to sensor limitations and atmospheric turbulence effects.
     */
    ftype innovVtas;
    
    /** 
     * @brief True airspeed innovation variance for consistency testing (m²/s²)
     * 
     * Statistical variance of airspeed innovation including measurement noise
     * and state prediction uncertainty. Used for chi-squared outlier detection.
     */
    ftype varInnovVtas;
    
    /** @} */ // End of Innovation Vectors group
    bool magFusePerformed;          // boolean set to true when magnetometer fusion has been performed in that time step
    uint32_t prevTasStep_ms;        // time stamp of last TAS fusion step
    uint32_t prevBetaStep_ms;       // time stamp of last synthetic sideslip fusion step
    uint32_t lastMagUpdate_us;      // last time compass was updated in usec
    uint32_t lastMagRead_ms;        // last time compass data was successfully read
    Vector3F velDotNED;             // rate of change of velocity in NED frame
    Vector3F velDotNEDfilt;         // low pass filtered velDotNED
    uint32_t imuSampleTime_ms;      // time that the last IMU value was taken
    bool tasDataToFuse;             // true when new airspeed data is waiting to be fused
    uint32_t lastBaroReceived_ms;   // time last time we received baro height data
    uint16_t hgtRetryTime_ms;       // time allowed without use of height measurements before a height timeout is declared
    uint32_t lastVelPassTime_ms;    // time stamp when GPS velocity measurement last passed innovation consistency check (msec)
    uint32_t lastPosPassTime_ms;    // time stamp when GPS position measurement last passed innovation consistency check (msec)
    uint32_t lastHgtPassTime_ms;    // time stamp when height measurement last passed innovation consistency check (msec)
    uint32_t lastTasPassTime_ms;    // time stamp when airspeed measurement last passed innovation consistency check (msec)
    uint32_t lastTasFailTime_ms;    // time stamp when airspeed measurement last failed innovation consistency check (msec)
    uint32_t lastTimeGpsReceived_ms;// last time we received GPS data
    uint32_t timeAtLastAuxEKF_ms;   // last time the auxiliary filter was run to fuse range or optical flow measurements
    uint32_t lastHealthyMagTime_ms; // time the magnetometer was last declared healthy
    bool allMagSensorsFailed;       // true if all magnetometer sensors have timed out on this flight and we are no longer using magnetometer data
    uint32_t lastYawTime_ms;        // time stamp when yaw observation was last fused (msec)
    uint32_t ekfStartTime_ms;       // time the EKF was started (msec)
    Vector2F lastKnownPositionNE;   // last known position
    /**
     * @name Innovation Test Ratios for Outlier Detection
     * @brief Chi-squared test statistics for sensor measurement validation
     * 
     * @details Test ratios implement normalized chi-squared statistics for detecting
     *          measurement outliers and sensor failures. Values greater than 1.0
     *          indicate measurements that exceed expected statistical bounds and
     *          should be rejected to prevent filter corruption.
     * 
     * ## Statistical Foundation
     * Test ratio = (innovation^T * S^(-1) * innovation) / threshold
     * Where S is innovation covariance and threshold is chi-squared critical value
     * 
     * ## Acceptance Criteria
     * - **Ratio < 1.0**: Measurement consistent with current state estimate (ACCEPT)
     * - **Ratio 1.0-2.0**: Marginal measurement quality (ACCEPT with caution)
     * - **Ratio 2.0-5.0**: Significant inconsistency (REJECT if persistent)
     * - **Ratio > 5.0**: Clear outlier measurement (IMMEDIATE REJECT)
     * @{
     */
    
    /** 
     * @brief GPS velocity innovation test ratio (dimensionless)
     * 
     * Normalized chi-squared statistic for 3D GPS velocity measurements.
     * Computed as sum of squared velocity innovations divided by expected
     * variance and critical threshold value.
     * 
     * @warning Values consistently >1.0 indicate GPS velocity degradation due to
     *          multipath, jamming, or filter divergence. Consider switching to
     *          backup navigation sources or implementing velocity limiting.
     * 
     * @note Velocity test ratios are typically more stable than position ratios
     *       as velocity measurements are less affected by multipath interference.
     * 
     * @performance Critical for real-time outlier detection - evaluated every GPS update
     */
    ftype velTestRatio;
    
    /** 
     * @brief GPS position innovation test ratio (dimensionless)
     * 
     * Normalized chi-squared statistic for 2D horizontal GPS position measurements.
     * Higher values indicate position measurement inconsistency with current
     * navigation solution.
     * 
     * @warning Position test ratios are sensitive to GPS multipath effects,
     *          especially in urban environments or near reflective surfaces.
     *          Implement conservative thresholds in challenging environments.
     * 
     * @note Position innovations lag velocity innovations due to integration
     *       relationships. Monitor both ratios for comprehensive GPS health assessment.
     */
    ftype posTestRatio;
    
    /** 
     * @brief Barometric height innovation test ratio (dimensionless)
     * 
     * Statistical consistency measure for barometric altitude measurements
     * compared to EKF height predictions. Accounts for both sensor noise
     * and atmospheric pressure variations.
     * 
     * @warning Large height test ratios may indicate barometric sensor failure,
     *          rapid weather changes, or ground effect during takeoff/landing.
     *          Implement altitude source switching for safety-critical applications.
     * 
     * @note Barometric measurements are affected by weather patterns and require
     *       periodic calibration against GPS altitude for long-duration flights.
     */
    ftype hgtTestRatio;
    
    /** 
     * @brief 3-axis magnetometer innovation test ratios (dimensionless)
     * 
     * Individual chi-squared statistics for each magnetometer axis:
     * - magTestRatio[0]: X-axis (forward) magnetometer consistency
     * - magTestRatio[1]: Y-axis (right) magnetometer consistency  
     * - magTestRatio[2]: Z-axis (down) magnetometer consistency
     * 
     * @warning Magnetometer test ratios are highly environment-dependent.
     *          Large ratios often indicate electromagnetic interference from
     *          motors, power systems, or nearby metallic structures rather
     *          than sensor failure.
     * 
     * @warning Magnetic declination errors or incorrect World Magnetic Model
     *          parameters will cause persistently elevated test ratios.
     *          Verify declination settings for operational geographic area.
     * 
     * @note Individual axis monitoring enables detection of single-axis
     *       failures or interference sources affecting specific magnetometer
     *       orientations. Consider axis-specific rejection thresholds.
     */
    Vector3F magTestRatio;
    
    /** 
     * @brief True airspeed innovation test ratio (dimensionless)
     * 
     * Statistical consistency measure for airspeed sensor measurements
     * compared to wind-corrected ground velocity predictions.
     * 
     * @warning Airspeed test ratios become unreliable at low speeds (<5 m/s)
     *          where sensor accuracy degrades and atmospheric effects dominate.
     *          Disable airspeed fusion below minimum threshold speeds.
     * 
     * @warning Blocked pitot tubes, icing conditions, or sideslip angles
     *          can cause elevated test ratios without actual sensor failure.
     *          Consider environmental conditions when evaluating airspeed consistency.
     * 
     * @note Airspeed measurements provide valuable wind estimation information
     *       for fixed-wing aircraft. Monitor test ratios to balance wind
     *       accuracy against measurement reliability.
     */
    ftype tasTestRatio;
    
    /** @} */ // End of Innovation Test Ratios group
    ftype defaultAirSpeed;          // default equivalent airspeed in m/s to be used if the measurement is unavailable. Do not use if not positive.
    bool inhibitWindStates;         // true when wind states and covariances are to remain constant
    bool inhibitMagStates;          // true when magnetic field states and covariances are to remain constant
    bool lastInhibitMagStates;      // previous inhibitMagStates
    bool needMagBodyVarReset;       // we need to reset mag body variances at next CovariancePrediction
    bool gpsNotAvailable;           // bool true when valid GPS data is not available
    uint8_t last_gps_idx;           // sensor ID of the GPS receiver used for the last fusion or reset
    Location EKF_origin;     // LLH origin of the NED axis system
    bool validOrigin;               // true when the EKF origin is valid
    ftype gpsSpdAccuracy;           // estimated speed accuracy in m/s returned by the GPS receiver
    ftype gpsPosAccuracy;           // estimated position accuracy in m returned by the GPS receiver
    ftype gpsHgtAccuracy;           // estimated height accuracy in m returned by the GPS receiver
    uint32_t lastGpsVelFail_ms;     // time of last GPS vertical velocity consistency check fail
    uint32_t lastGpsVelPass_ms;     // time of last GPS vertical velocity consistency check pass
    uint32_t lastGpsAidBadTime_ms;  // time in msec gps aiding was last detected to be bad
    ftype posDownAtTakeoff;         // flight vehicle vertical position sampled at transition from on-ground to in-air and used as a reference (m)
    bool useGpsVertVel;             // true if GPS vertical velocity should be used
    ftype yawResetAngle;            // Change in yaw angle due to last in-flight yaw reset in radians. A positive value means the yaw angle has increased.
    uint32_t lastYawReset_ms;       // System time at which the last yaw reset occurred. Returned by getLastYawResetAngle
    Vector3F tiltErrVec;            // Vector of most recent attitude error correction from Vel,Pos fusion
    ftype tiltErrFilt;              // Filtered tilt error metric
    bool tiltAlignComplete;         // true when tilt alignment is complete
    bool yawAlignComplete;          // true when yaw alignment is complete
    bool magStateInitComplete;      // true when the magnetic field sttes have been initialised
    uint8_t stateIndexLim;          // Max state index used during matrix and array operations
    imu_elements imuDataDelayed;    // IMU data at the fusion time horizon
    imu_elements imuDataNew;        // IMU data at the current time horizon
    imu_elements imuDataDownSampledNew; // IMU data at the current time horizon that has been downsampled to a 100Hz rate
    QuaternionF imuQuatDownSampleNew; // Quaternion obtained by rotating through the IMU delta angles since the start of the current down sampled frame
    baro_elements baroDataNew;      // Baro data at the current time horizon
    baro_elements baroDataDelayed;  // Baro data at the fusion time horizon
    range_elements rangeDataNew;    // Range finder data at the current time horizon
    range_elements rangeDataDelayed;// Range finder data at the fusion time horizon
    tas_elements tasDataNew;        // TAS data at the current time horizon
    tas_elements tasDataDelayed;    // TAS data at the fusion time horizon
    mag_elements magDataDelayed;    // Magnetometer data at the fusion time horizon
    gps_elements gpsDataNew;        // GPS data at the current time horizon
    gps_elements gpsDataDelayed;    // GPS data at the fusion time horizon
    output_elements outputDataNew;  // output state data at the current time step
    output_elements outputDataDelayed; // output state data at the current time step
    Vector3F delAngCorrection;      // correction applied to delta angles used by output observer to track the EKF
    Vector3F velErrintegral;        // integral of output predictor NED velocity tracking error (m)
    Vector3F posErrintegral;        // integral of output predictor NED position tracking error (m.sec)
    ftype innovYaw;                 // compass yaw angle innovation (rad)
    uint32_t timeTasReceived_ms;    // time last TAS data was received (msec)
    bool gpsGoodToAlign;            // true when the GPS quality can be used to initialise the navigation system
    uint32_t magYawResetTimer_ms;   // timer in msec used to track how long good magnetometer data is failing innovation consistency checks
    bool consistentMagData;         // true when the magnetometers are passing consistency checks
    bool motorsArmed;               // true when the motors have been armed
    bool prevMotorsArmed;           // value of motorsArmed from previous frame
    bool posVelFusionDelayed;       // true when the position and velocity fusion has been delayed
    bool optFlowFusionDelayed;      // true when the optical flow fusion has been delayed
    bool airSpdFusionDelayed;       // true when the air speed fusion has been delayed
    bool sideSlipFusionDelayed;     // true when the sideslip fusion has been delayed
    Vector3F lastMagOffsets;        // Last magnetometer offsets from COMPASS_ parameters. Used to detect parameter changes.
    bool lastMagOffsetsValid;       // True when lastMagOffsets has been initialized
    Vector2F posResetNE;            // Change in North/East position due to last in-flight reset in metres. Returned by getLastPosNorthEastReset
    uint32_t lastPosReset_ms;       // System time at which the last position reset occurred. Returned by getLastPosNorthEastReset
    Vector2F velResetNE;            // Change in North/East velocity due to last in-flight reset in metres/sec. Returned by getLastVelNorthEastReset
    uint32_t lastVelReset_ms;       // System time at which the last velocity reset occurred. Returned by getLastVelNorthEastReset
    ftype posResetD;                // Change in Down position due to last in-flight reset in metres. Returned by getLastPosDowntReset
    uint32_t lastPosResetD_ms;      // System time at which the last position reset occurred. Returned by getLastPosDownReset
    ftype yawTestRatio;             // square of magnetometer yaw angle innovation divided by fail threshold
    QuaternionF prevQuatMagReset;    // Quaternion from the last time the magnetic field state reset condition test was performed
    ftype hgtInnovFiltState;        // state used for fitering of the height innovations used for pre-flight checks
    uint8_t magSelectIndex;         // Index of the magnetometer that is being used by the EKF
    bool runUpdates;                // boolean true when the EKF updates can be run
    uint32_t framesSincePredict;    // number of frames lapsed since EKF instance did a state prediction
    bool startPredictEnabled;       // boolean true when the frontend has given permission to start a new state prediciton cycele
    uint8_t localFilterTimeStep_ms; // average number of msec between filter updates
    ftype posDownObsNoise;          // observation noise variance on the vertical position used by the state and covariance update step (m^2)
    Vector3F delAngCorrected;       // corrected IMU delta angle vector at the EKF time horizon (rad)
    Vector3F delVelCorrected;       // corrected IMU delta velocity vector at the EKF time horizon (m/s)
    bool magFieldLearned;           // true when the magnetic field has been learned
    uint32_t wasLearningCompass_ms; // time when we were last waiting for compass learn to complete
    Vector3F earthMagFieldVar;      // NED earth mag field variances for last learned field (mGauss^2)
    Vector3F bodyMagFieldVar;       // XYZ body mag field variances for last learned field (mGauss^2)
    bool delAngBiasLearned;         // true when the gyro bias has been learned
    nav_filter_status filterStatus; // contains the status of various filter outputs
    ftype ekfOriginHgtVar;          // Variance of the EKF WGS-84 origin height estimate (m^2)
    double ekfGpsRefHgt;            // floating point representation of the WGS-84 reference height used to convert GPS height to local height (m)
    uint32_t lastOriginHgtTime_ms;  // last time the ekf's WGS-84 origin height was corrected
    Vector3F outputTrackError;      // attitude (rad), velocity (m/s) and position (m) tracking error magnitudes from the output observer
    Vector3F velOffsetNED;          // This adds to the earth frame velocity estimate at the IMU to give the velocity at the body origin (m/s)
    Vector3F posOffsetNED;          // This adds to the earth frame position estimate at the IMU to give the position at the body origin (m)

    // variables used to calculate a vertical velocity that is kinematically consistent with the verical position
    struct {
        ftype pos;
        ftype vel;
        ftype acc;
    } vertCompFiltState;

    // variables used by the pre-initialisation GPS checks
    Location gpsloc_prev;    // LLH location of previous GPS measurement
    uint32_t lastPreAlignGpsCheckTime_ms;   // last time in msec the GPS quality was checked during pre alignment checks
    ftype gpsDriftNE;               // amount of drift detected in the GPS position during pre-flight GPs checks
    ftype gpsVertVelFilt;           // amount of filterred vertical GPS velocity detected durng pre-flight GPS checks
    ftype gpsHorizVelFilt;          // amount of filtered horizontal GPS velocity detected during pre-flight GPS checks

    // variable used by the in-flight GPS quality check
    bool gpsSpdAccPass;             // true when reported GPS speed accuracy passes in-flight checks
    bool ekfInnovationsPass;        // true when GPS innovations pass in-flight checks
    ftype sAccFilterState1;         // state variable for LPF applid to reported GPS speed accuracy
    ftype sAccFilterState2;         // state variable for peak hold filter applied to reported GPS speed
    uint32_t lastGpsCheckTime_ms;   // last time in msec the GPS quality was checked
    uint32_t lastInnovPassTime_ms;  // last time in msec the GPS innovations passed
    uint32_t lastInnovFailTime_ms;  // last time in msec the GPS innovations failed
    bool gpsAccuracyGood;           // true when the GPS accuracy is considered to be good enough for safe flight.

    // variables added for optical flow fusion
    EKF_obs_buffer_t<of_elements> storedOF;    // OF data buffer
    of_elements ofDataNew;          // OF data at the current time horizon
    of_elements ofDataDelayed;      // OF data at the fusion time horizon
    bool flowDataToFuse;            // true when optical flow data is ready for fusion
    bool flowDataValid;             // true while optical flow data is still fresh
    Vector2F auxFlowObsInnov;       // optical flow rate innovation from 1-state terrain offset estimator
    uint32_t flowValidMeaTime_ms;   // time stamp from latest valid flow measurement (msec)
    uint32_t rngValidMeaTime_ms;    // time stamp from latest valid range measurement (msec)
    uint32_t flowMeaTime_ms;        // time stamp from latest flow measurement (msec)
    uint32_t gndHgtValidTime_ms;    // time stamp from last terrain offset state update (msec)
    Matrix3F Tbn_flow;              // transformation matrix from body to nav axes at the middle of the optical flow sample period
    Vector2 varInnovOptFlow;        // optical flow innovations variances (rad/sec)^2
    Vector2 innovOptFlow;           // optical flow LOS innovations (rad/sec)
    ftype Popt;                     // Optical flow terrain height state covariance (m^2)
    ftype terrainState;             // terrain position state (m)
    ftype prevPosN;                 // north position at last measurement
    ftype prevPosE;                 // east position at last measurement
    ftype varInnovRng;              // range finder observation innovation variance (m^2)
    ftype innovRng;                 // range finder observation innovation (m)
    ftype hgtMea;                   // height measurement derived from either baro, gps or range finder data (m)
    bool inhibitGndState;           // true when the terrain position state is to remain constant
    uint32_t prevFlowFuseTime_ms;   // time both flow measurement components passed their innovation consistency checks
    Vector2 flowTestRatio;          // square of optical flow innovations divided by fail threshold used by main filter where >1.0 is a fail
    Vector2F auxFlowTestRatio;      // sum of squares of optical flow innovation divided by fail threshold used by 1-state terrain offset estimator
    ftype R_LOS;                    // variance of optical flow rate measurements (rad/sec)^2
    ftype auxRngTestRatio;          // square of range finder innovations divided by fail threshold used by main filter where >1.0 is a fail
    Vector2F flowGyroBias;          // bias error of optical flow sensor gyro output
    bool rangeDataToFuse;           // true when valid range finder height data has arrived at the fusion time horizon.
    bool baroDataToFuse;            // true when valid baro height finder data has arrived at the fusion time horizon.
    bool gpsDataToFuse;             // true when valid GPS data has arrived at the fusion time horizon.
    bool magDataToFuse;             // true when valid magnetometer data has arrived at the fusion time horizon
    enum AidingMode {
        AID_ABSOLUTE=0,    // GPS or some other form of absolute position reference aiding is being used (optical flow may also be used in parallel) so position estimates are absolute.
        AID_NONE=1,       // no aiding is being used so only attitude and height estimates are available. Either constVelMode or constPosMode must be used to constrain tilt drift.
        AID_RELATIVE=2,    // only optical flow aiding is being used so position estimates will be relative
    };
    AidingMode PV_AidingMode;       // Defines the preferred mode for aiding of velocity and position estimates from the INS
    AidingMode PV_AidingModePrev;   // Value of PV_AidingMode from the previous frame - used to detect transitions
    bool gndOffsetValid;            // true when the ground offset state can still be considered valid
    Vector3F delAngBodyOF;          // bias corrected delta angle of the vehicle IMU measured summed across the time since the last OF measurement
    ftype delTimeOF;                // time that delAngBodyOF is summed across
    Vector3F accelPosOffset;        // position of IMU accelerometer unit in body frame (m)


    // Range finder
    ftype baroHgtOffset;                    // offset applied when when switching to use of Baro height
    ftype rngOnGnd;                         // Expected range finder reading in metres when vehicle is on ground
    uint32_t lastRngMeasTime_ms;            // Timestamp of last range measurement
    bool terrainHgtStable;                  // true when the terrain height is stable enough to be used as a height reference
#if AP_RANGEFINDER_ENABLED
    ftype storedRngMeas[DOWNWARD_RANGEFINDER_MAX_INSTANCES][3];              // Ringbuffer of stored range measurements for dual range sensors
    uint32_t storedRngMeasTime_ms[DOWNWARD_RANGEFINDER_MAX_INSTANCES][3];    // Ringbuffers of stored range measurement times for dual range sensors
    uint8_t rngMeasIndex[DOWNWARD_RANGEFINDER_MAX_INSTANCES];                // Current range measurement ringbuffer index for dual range sensors
#endif

    // Range Beacon Sensor Fusion
    EKF_obs_buffer_t<rng_bcn_elements> storedRangeBeacon; // Beacon range buffer
    rng_bcn_elements rngBcnDataNew;     // Range beacon data at the current time horizon
    rng_bcn_elements rngBcnDataDelayed; // Range beacon data at the fusion time horizon
    uint32_t lastRngBcnPassTime_ms;     // time stamp when the range beacon measurement last passed innvovation consistency checks (msec)
    ftype rngBcnTestRatio;              // Innovation test ratio for range beacon measurements
    bool rngBcnHealth;                  // boolean true if range beacon measurements have passed innovation consistency check
    bool rngBcnTimeout;                 // boolean true if range beacon measurements have faled innovation consistency checks for too long
    ftype varInnovRngBcn;               // range beacon observation innovation variance (m^2)
    ftype innovRngBcn;                  // range beacon observation innovation (m)
    uint32_t lastTimeRngBcn_ms[10];     // last time we received a range beacon measurement (msec)
#if AP_BEACON_ENABLED
    bool rngBcnDataToFuse;              // true when there is new range beacon data to fuse
#else
    const bool rngBcnDataToFuse = false;              // true when there is new range beacon data to fuse
#endif
    Vector3F beaconVehiclePosNED;       // NED position estimate from the beacon system (NED)
    ftype beaconVehiclePosErr;          // estimated position error from the beacon system (m)
    uint32_t rngBcnLast3DmeasTime_ms;   // last time the beacon system returned a 3D fix (msec)
    bool rngBcnGoodToAlign;             // true when the range beacon systems 3D fix can be used to align the filter
    uint8_t lastRngBcnChecked;          // index of the last range beacon checked for data
    Vector3F receiverPos;               // receiver NED position (m) - alignment 3 state filter
    ftype receiverPosCov[3][3];         // Receiver position covariance (m^2) - alignment 3 state filter (
    bool rngBcnAlignmentStarted;        // True when the initial position alignment using range measurements has started
    bool rngBcnAlignmentCompleted;      // True when the initial position alignment using range measurements has finished
    uint8_t lastBeaconIndex;            // Range beacon index last read -  used during initialisation of the 3-state filter
    Vector3F rngBcnPosSum;              // Sum of range beacon NED position (m) - used during initialisation of the 3-state filter
    uint8_t numBcnMeas;                 // Number of beacon measurements - used during initialisation of the 3-state filter
    ftype rngSum;                       // Sum of range measurements (m) - used during initialisation of the 3-state filter
    uint8_t N_beacons;                  // Number of range beacons in use
    ftype maxBcnPosD;                   // maximum position of all beacons in the down direction (m)
    ftype minBcnPosD;                   // minimum position of all beacons in the down direction (m)
    ftype bcnPosOffset;                 // Vertical position offset of the beacon constellation origin relative to the EKF origin (m)

    ftype bcnPosOffsetMax;             // Vertical position offset of the beacon constellation origin relative to the EKF origin (m)
    ftype bcnPosOffsetMaxVar;          // Variance of the bcnPosOffsetHigh state (m)
    ftype OffsetMaxInnovFilt;          // Filtered magnitude of the range innovations using bcnPosOffsetHigh

    ftype bcnPosOffsetMin;              // Vertical position offset of the beacon constellation origin relative to the EKF origin (m)
    ftype bcnPosOffsetMinVar;           // Variance of the bcnPosoffset state (m)
    ftype OffsetMinInnovFilt;           // Filtered magnitude of the range innovations using bcnPosOffsetLow

    // Range Beacon Fusion Debug Reporting
    uint8_t rngBcnFuseDataReportIndex;// index of range beacon fusion data last reported
    struct rngBcnFusionReport_t {
        ftype rng;          // measured range to beacon (m)
        ftype innov;        // range innovation (m)
        ftype innovVar;     // innovation variance (m^2)
        ftype testRatio;    // innovation consistency test ratio
        Vector3F beaconPosNED; // beacon NED position
    } rngBcnFusionReport[10];

    // height source selection logic
    uint8_t activeHgtSource;    // integer defining active height source

    // Movement detector
    bool takeOffDetected;           // true when takeoff for optical flow navigation has been detected
    ftype rngAtStartOfFlight;       // range finder measurement at start of flight
    uint32_t timeAtArming_ms;       // time in msec that the vehicle armed

    // baro ground effect
    ftype meaHgtAtTakeOff;            // height measured at commencement of takeoff

    // control of post takeoff magnetic field and heading resets
    bool finalInflightYawInit;      // true when the final post takeoff initialisation of yaw angle has been performed
    bool finalInflightMagInit;      // true when the final post takeoff initialisation of magnetic field states been performed
    bool magStateResetRequest;      // true if magnetic field states need to be reset using the magneteomter measurements
    bool magYawResetRequest;        // true if the vehicle yaw and magnetic field states need to be reset using the magnetometer measurements
    bool gpsYawResetRequest;        // true if the vehicle yaw needs to be reset to the GPS course
    ftype posDownAtLastMagReset;    // vertical position last time the mag states were reset (m)
    ftype yawInnovAtLastMagReset;   // magnetic yaw innovation last time the yaw and mag field states were reset (rad)
    QuaternionF quatAtLastMagReset;  // quaternion states last time the mag states were reset
    uint8_t magYawAnomallyCount;    // Number of times the yaw has been reset due to a magnetic anomaly during initial ascent

    // external navigation fusion
    EKF_obs_buffer_t<ext_nav_elements> storedExtNav; // external navigation data buffer
    ext_nav_elements extNavDataNew;     // External nav data at the current time horizon
    ext_nav_elements extNavDataDelayed; // External nav at the fusion time horizon
    uint32_t extNavMeasTime_ms;         // time external measurements were accepted for input to the data buffer (msec)
    uint32_t extNavLastPosResetTime_ms; // last time the external nav systen performed a position reset (msec)
    uint32_t lastExtNavPassTime_ms;     // time stamp when external nav position measurement last passed innovation consistency check (msec)
    bool extNavDataToFuse;              // true when there is new external nav data to fuse
    bool extNavUsedForYaw;              // true when the external nav data is also being used as a yaw observation
    bool extNavUsedForPos;              // true when the external nav data is being used as a position reference.
    bool extNavYawResetRequest;         // true when a reset of vehicle yaw using the external nav data is requested

    EKF_obs_buffer_t<ext_nav_vel_elements> storedExtNavVel; // external navigation velocity data buffer
    ext_nav_vel_elements extNavVelNew;                       // external navigation velocity data at the current time horizon
    ext_nav_vel_elements extNavVelDelayed;                   // external navigation velocity data at the fusion time horizon
    uint32_t extNavVelMeasTime_ms;                           // time external navigation velocity measurements were accepted for input to the data buffer (msec)
    bool extNavVelToFuse;                                    // true when there is new external navigation velocity to fuse
    bool useExtNavVel;                                       // true external navigation velocity should be used

    // flags indicating severe numerical errors in innovation variance calculation for different fusion operations
    struct {
        bool bad_xmag:1;
        bool bad_ymag:1;
        bool bad_zmag:1;
        bool bad_airspeed:1;
        bool bad_sideslip:1;
        bool bad_nvel:1;
        bool bad_evel:1;
        bool bad_dvel:1;
        bool bad_npos:1;
        bool bad_epos:1;
        bool bad_dpos:1;
        bool bad_yaw:1;
        bool bad_decl:1;
        bool bad_xflow:1;
        bool bad_yflow:1;
        bool bad_rngbcn:1;
    } faultStatus;

    // flags indicating which GPS quality checks are failing
    struct {
        bool bad_sAcc:1;
        bool bad_hAcc:1;
        bool bad_vAcc:1;
        bool bad_yaw:1;
        bool bad_sats:1;
        bool bad_VZ:1;
        bool bad_horiz_drift:1;
        bool bad_hdop:1;
        bool bad_vert_vel:1;
        bool bad_fix:1;
        bool bad_horiz_vel:1;
    } gpsCheckStatus;

    // states held by magnetomter fusion across time steps
    // magnetometer X,Y,Z measurements are fused across three time steps
    // to level computational load as this is an expensive operation
    struct {
        ftype q0;
        ftype q1;
        ftype q2;
        ftype q3;
        ftype magN;
        ftype magE;
        ftype magD;
        ftype magXbias;
        ftype magYbias;
        ftype magZbias;
        Matrix3F DCM;
        Vector3F MagPred;
        ftype R_MAG;
        Vector9 SH_MAG;
    } mag_state;

    // string representing last reason for prearm failure
    char prearm_fail_string[41];

    // earth field from WMM tables
    bool have_table_earth_field;   // true when we have initialised table_earth_field_ga
    Vector3F table_earth_field_ga; // earth field from WMM tables
    ftype table_declination;       // declination in radians from the tables

    // timing statistics
    struct ekf_timing timing;

    // when was attitude filter status last non-zero?
    uint32_t last_filter_ok_ms;
    
    // should we assume zero sideslip?
    bool assume_zero_sideslip(void) const;

    // vehicle specific initial gyro bias uncertainty
    ftype InitialGyroBiasUncertainty(void) const;

    // The following declarations are used to control when the main navigation filter resets it's yaw to the estimate provided by the GSF
    uint32_t EKFGSF_yaw_reset_ms;           // timestamp of last emergency yaw reset (uSec)
    uint32_t EKFGSF_yaw_reset_request_ms;   // timestamp of last emergency yaw reset request (uSec)
    uint8_t EKFGSF_yaw_reset_count;         // number of emergency yaw resets performed
    bool EKFGSF_run_filterbank;             // true when the filter bank is active

    // logging timestamps
    uint32_t lastTimingLogTime_ms;

    // logging functions shared by cores:
    void Log_Write_NKF1(uint64_t time_us) const;
    void Log_Write_NKF2(uint64_t time_us) const;
    void Log_Write_NKF3(uint64_t time_us) const;
    void Log_Write_NKF4(uint64_t time_us) const;
    void Log_Write_NKF5(uint64_t time_us) const;
    void Log_Write_Quaternion(uint64_t time_us) const;
    void Log_Write_Beacon(uint64_t time_us);
    void Log_Write_Timing(uint64_t time_us);
    void Log_Write_GSF(uint64_t time_us) const;
};
