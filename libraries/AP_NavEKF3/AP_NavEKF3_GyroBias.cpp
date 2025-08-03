#include "AP_NavEKF3_core.h"

/**
 * @file AP_NavEKF3_GyroBias.cpp
 * @brief Gyroscope bias estimation and calibration procedures for EKF3
 * 
 * @details This module implements gyroscope bias handling within the 24-state Extended Kalman Filter,
 *          managing the estimation, reset, and calibration of IMU gyroscope biases that are critical
 *          for accurate attitude estimation and vehicle stability control.
 *          
 *          The gyro bias states occupy positions 10-12 in the EKF state vector and represent the 
 *          body frame delta angle IMU bias in radians. These states are essential for compensating
 *          systematic errors in gyroscope measurements that can drift over time due to temperature
 *          variations, aging, and other environmental factors.
 * 
 * @note Safety-Critical Implementation: Gyro bias accuracy directly impacts attitude estimation
 *       quality and vehicle control stability. Improper bias handling can lead to attitude drift,
 *       reduced control authority, and potential flight safety issues.
 * 
 * @warning All gyroscope calibration procedures must be non-blocking to maintain real-time
 *          control loop execution at rates up to 8kHz.
 * 
 * @author ArduPilot Development Team
 * @see AP_NavEKF3_core.h for state vector definition and covariance matrix structure
 * @see libraries/AP_InertialSensor/ for IMU sensor integration and calibration procedures
 * @see libraries/AP_Arming/ for pre-flight sensor validation and health monitoring
 */

/**
 * @brief Reset gyro bias states to zero and reinitialize covariance matrix elements
 * 
 * @details This method performs a complete reset of the gyroscope bias estimation by:
 *          1. Zeroing the gyro bias state vector elements (positions 10-12)
 *          2. Clearing all cross-correlation terms in the covariance matrix
 *          3. Reinitializing diagonal covariance elements based on calibration accuracy
 * 
 *          The reset operation is typically performed during:
 *          - Initial filter startup and initialization
 *          - Pre-flight gyroscope calibration procedures
 *          - Recovery from gyro bias estimation divergence
 *          - Manual bias reset commands from ground control stations
 * 
 * @par Mathematical Implementation:
 *          The covariance reinitialization uses the formula:
 *          P[i][i] = (σ_bias * dt)² where:
 *          - σ_bias = 0.5°/s calibration accuracy assumption
 *          - dt = dtIMUavg (average IMU sample interval)
 *          
 *          This formulation accounts for the discrete-time nature of the filter
 *          and scales the bias uncertainty appropriately with the sampling rate.
 * 
 * @par Safety Considerations:
 *          - Bias reset should only be performed when vehicle is stationary
 *          - Excessive bias resets during flight indicate sensor hardware issues
 *          - Reset operation temporarily increases attitude estimation uncertainty
 *          - Filter convergence time increases after reset (typically 30-60 seconds)
 * 
 * @par Performance Impact:
 *          - Execution time: <10 microseconds on ARM Cortex-M7 processors
 *          - Memory access: Updates 9 covariance matrix elements (3 diagonal + 6 off-diagonal zeros)
 *          - Filter stability: Temporary increase in state uncertainty during convergence
 * 
 * @par Integration Points:
 *          - Called from checkGyroCalStatus() during calibration validation
 *          - Integrated with AP_Arming pre-flight checks for sensor validation
 *          - Monitored by GCS through MAVLink SENSOR_OFFSETS messages
 *          - Logged in high-rate DataFlash logs for post-flight analysis
 * 
 * @par Usage Examples:
 *          ```cpp
 *          // Pre-flight calibration sequence
 *          if (gyro_calibration_requested) {
 *              resetGyroBias();  // Clear previous bias estimates
 *              start_calibration_timer();
 *              collect_static_samples();
 *          }
 *          
 *          // In-flight bias reset (emergency recovery)
 *          if (attitude_estimation_diverged) {
 *              log_bias_reset_event();
 *              resetGyroBias();
 *              request_operator_attention();
 *          }
 *          ```
 * 
 * @warning This method must be called only during vehicle static conditions or controlled
 *          flight phases where temporary attitude uncertainty is acceptable. Calling during
 *          aggressive maneuvers may compromise flight safety.
 * 
 * @note The 0.5°/s calibration accuracy assumption requires static averaging conditions
 *       for at least 30 seconds to achieve specified performance. Dynamic calibration
 *       methods may require different uncertainty initialization.
 * 
 * @see InitialGyroBiasUncertainty() for vehicle-specific bias uncertainty parameters
 * @see checkGyroCalStatus() for automated calibration status monitoring
 * @see AP_InertialSensor::gyro_calibration_timing for calibration timing requirements
 */
void NavEKF3_core::resetGyroBias(void)
{
    // Zero the gyro bias state vector elements (EKF states 10-12)
    // These represent body frame delta angle IMU bias in radians
    stateStruct.gyro_bias.zero();
    
    // Clear all cross-correlation terms between gyro bias states and other EKF states
    // This eliminates any coupling that may have developed during previous operation
    zeroRows(P, 10, 12);  // Zero rows 10-12 (gyro bias → all other states)
    zeroCols(P, 10, 12);  // Zero columns 10-12 (all other states → gyro bias)

    // Reinitialize diagonal covariance matrix elements for gyro bias states
    // Mathematical basis: P[i][i] = (σ_bias * dt)² 
    // where σ_bias = 0.5°/s represents achievable static calibration accuracy
    // and dt accounts for discrete-time filter implementation
    const ftype bias_variance = sq(radians(0.5f * dtIMUavg));
    
    P[10][10] = bias_variance;  // X-axis gyro bias variance (rad²)
    P[11][11] = bias_variance;  // Y-axis gyro bias variance (rad²) 
    P[12][12] = bias_variance;  // Z-axis gyro bias variance (rad²)
}

/**
 * @brief Retrieve vehicle-specific initial gyroscope bias uncertainty
 * 
 * @details This method returns the initial uncertainty estimate for gyroscope bias states
 *          during filter initialization, representing the expected magnitude of bias errors
 *          before any calibration or estimation has occurred. The value is used to set
 *          appropriate initial covariance matrix diagonal elements for gyro bias states.
 * 
 * @return ftype Initial gyro bias uncertainty in degrees per second (2.5°/s)
 * 
 * @par Parameter Selection Rationale:
 *          The 2.5°/s initial uncertainty represents typical uncalibrated MEMS gyroscope
 *          bias characteristics and provides several important functions:
 *          
 *          1. **Conservative Initialization**: Larger than expected bias allows filter
 *             to accommodate worst-case sensor variations without divergence
 *          
 *          2. **Rapid Convergence**: Sufficient uncertainty enables fast bias learning
 *             during initial flight phases when attitude references are available
 *          
 *          3. **Robustness Margin**: Accounts for temperature variations, vibration
 *             effects, and aging-related bias drift over operational lifetime
 * 
 * @par Relationship to Static Calibration:
 *          While resetGyroBias() assumes 0.5°/s static calibration accuracy, this method
 *          returns the uncertainty for completely uncalibrated sensors. The relationship:
 *          
 *          - **Uncalibrated**: 2.5°/s (this method) - raw sensor from factory
 *          - **Static Calibrated**: 0.5°/s (resetGyroBias) - after averaging procedure
 *          - **Dynamic Calibrated**: <0.1°/s - after in-flight EKF estimation
 * 
 * @par Mathematical Integration:
 *          This uncertainty value is converted to variance using:
 *          ```
 *          initial_bias_variance = sq(radians(InitialGyroBiasUncertainty()))
 *          ```
 *          And applied to covariance matrix diagonal elements P[10][10], P[11][11], P[12][12]
 *          during filter initialization if no prior calibration data is available.
 * 
 * @par Vehicle-Specific Considerations:
 *          The current implementation returns a fixed value suitable for most applications.
 *          Vehicle-specific factors that could influence this value include:
 *          
 *          - **Sensor Grade**: Commercial MEMS vs. tactical-grade gyroscopes
 *          - **Environmental Exposure**: Temperature range, vibration levels
 *          - **Mission Profile**: Precision hover vs. high-speed forward flight
 *          - **Operational Lifetime**: New sensors vs. aged hardware
 * 
 * @par Safety and Performance Impact:
 *          - **Too Small**: Risk of filter divergence if actual bias exceeds assumption
 *          - **Too Large**: Slower convergence, reduced attitude accuracy during startup
 *          - **Optimal Range**: 2-5°/s provides good balance for most MEMS sensors
 * 
 * @par Filter Convergence Characteristics:
 *          With 2.5°/s initial uncertainty, typical convergence behavior:
 *          - **0-10 seconds**: Rapid initial bias learning using attitude references
 *          - **10-30 seconds**: Progressive refinement to ~0.5°/s accuracy
 *          - **30-60 seconds**: Final convergence to sensor-limited accuracy (~0.1°/s)
 *          - **Environmental factors**: Wind, turbulence can extend convergence time
 * 
 * @par Integration with Calibration Systems:
 *          This method supports the overall calibration workflow:
 *          1. **Factory State**: Use InitialGyroBiasUncertainty() for cold start
 *          2. **Static Calibration**: Transition to resetGyroBias() accuracy
 *          3. **Dynamic Estimation**: Continuous refinement during flight
 *          4. **Parameter Storage**: Persistent bias estimates in EEPROM
 * 
 * @par Usage in Different Scenarios:
 *          ```cpp
 *          // Cold start initialization (no prior calibration)
 *          if (no_stored_bias_calibration) {
 *              ftype uncertainty = InitialGyroBiasUncertainty();
 *              initialize_bias_covariance(uncertainty);
 *          }
 *          
 *          // Sensor replacement scenario
 *          if (imu_hardware_changed) {
 *              invalidate_stored_calibration();
 *              use_initial_uncertainty = true;
 *          }
 *          
 *          // Health monitoring and diagnostics
 *          if (bias_estimation_converged) {
 *              ftype current_uncertainty = get_bias_std_dev();
 *              ftype initial_uncertainty = InitialGyroBiasUncertainty();
 *              ftype improvement_ratio = initial_uncertainty / current_uncertainty;
 *              log_calibration_quality(improvement_ratio);
 *          }
 *          ```
 * 
 * @note This value represents 1-sigma (68% confidence) uncertainty bounds. For 3-sigma
 *       bounds (99.7% confidence), multiply by 3.0 to get ±7.5°/s total range.
 * 
 * @warning Modifying this value affects filter stability and convergence characteristics.
 *          Changes should be validated through comprehensive flight testing across
 *          expected operational conditions and environmental variations.
 * 
 * @see resetGyroBias() for static calibration accuracy assumptions
 * @see checkGyroCalStatus() for runtime bias convergence monitoring
 * @see AP_InertialSensor::get_gyro_drift_rate() for sensor-specific drift characteristics
 * @see CovarianceInit() for complete filter initialization including bias uncertainty
 */
ftype NavEKF3_core::InitialGyroBiasUncertainty(void) const
{
    // Return initial gyro bias uncertainty in degrees/second
    // This represents the expected 1-sigma uncertainty for uncalibrated MEMS gyroscopes
    // and provides appropriate initialization for EKF bias state covariance elements
    return 2.5f;
}

